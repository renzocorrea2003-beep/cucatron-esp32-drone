/*
 * Cucatron — DIY quadcopter firmware for ESP32
 *
 * Author:  Renzo Correa
 * Target:  ESP32 WROOM-32, ESP-IDF v6.1
 * License: MIT (see LICENSE)
 *
 * This firmware implements a closed-loop PWM controller with
 * attitude stabilization for a quadcopter built on top of the
 * E88 chassis. See README.md for full details, hardware wiring
 * and known limitations.
 */

#include <stdio.h>
#include <stdbool.h>
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_spp_api.h"
#include "nvs_flash.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "driver/i2c_master.h"
#include "math.h"
#include "esp_timer.h"

// ---------- LEDC speed mode and motor channels ----------
#define SPEED_MODE       LEDC_LOW_SPEED_MODE
#define CH_FRONT_LEFT    LEDC_CHANNEL_0
#define CH_FRONT_RIGHT   LEDC_CHANNEL_1
#define CH_REAR_LEFT     LEDC_CHANNEL_2
#define CH_REAR_RIGHT    LEDC_CHANNEL_3

// Sample period for the stabilization loop (seconds)
float dt = 0;

// ---------- MPU6050 globals ----------
i2c_master_dev_handle_t dev_handle;
uint8_t mpu_data[14];            // raw burst read buffer (ACCEL + TEMP + GYRO)
uint8_t mpu_reg_accel = 0x3B;    // starting register for a full burst read
int64_t last_timer_us = 0;       // esp_timer_get_time() value from previous iteration

// Angular rates (deg/s) and their calibration offsets
volatile float gyro_x = 0;
volatile float gyro_y = 0;
volatile float gyro_z = 0;
float gyro_offset_x = 0;
float gyro_offset_y = 0;
float gyro_offset_z = 0;

// Complementary-filter estimated angles (degrees)
float angle_pitch = 0;
float angle_roll  = 0;

// Accelerometer-derived angle offsets (so level chassis reads zero)
float accel_offset_x = 0;
float accel_offset_y = 0;
float accel_offset_z = 0;

// Shared, filtered estimated angles exposed to the PID
volatile float angles[2];        // [0] = roll, [1] = pitch

// ---------- PID state ----------
float kp = 1.4f;                 // proportional gain  (roll / pitch)
float kd = 0.27f;                // derivative gain    (roll / pitch)
float ki = 0.23f;                // integral gain      (roll / pitch)

float integral_roll  = 0;
float integral_pitch = 0;
float integral_yaw   = 0;

volatile float kp_yaw = 1.3f;    // proportional gain for yaw-rate controller
volatile float ki_yaw = 0.3f;    // integral gain for yaw-rate controller

volatile float corr_roll  = 0;   // PID output for roll
volatile float corr_pitch = 0;   // PID output for pitch
volatile float corr_yaw   = 0;   // PID output for yaw

// ---------- Remote control (Dabble gamepad over Bluetooth SPP) ----------
volatile uint8_t bt_signal[8];   // last received frame buffer

volatile float target_roll  = 0; // angle setpoints (degrees)
volatile float target_pitch = 0;
volatile float target_yaw   = 0; // yaw is a *rate* setpoint (deg/s)
volatile int   duty         = 0; // throttle base (0..180)
volatile float battery_mv   = 4000;  // smoothed battery voltage, millivolts

// -----------------------------------------------------------------------------
// Bluetooth: GAP callback (pairing / confirmation)
// -----------------------------------------------------------------------------
void bt_gap_callback(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
            printf("Pairing OK with %.*s\n",
                   ESP_BT_GAP_MAX_BDNAME_LEN,
                   param->auth_cmpl.device_name);
        } else {
            printf("Pairing failed: %d\n", param->auth_cmpl.stat);
        }
        break;
    case ESP_BT_GAP_CFM_REQ_EVT:
        // Accept the Secure Simple Pairing numeric confirmation automatically
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;
    default:
        break;
    }
}

// -----------------------------------------------------------------------------
// Bluetooth: SPP callback (incoming data + link state)
// -----------------------------------------------------------------------------
// Dabble sends a small binary frame over SPP; we just copy it into bt_signal[]
// and decode it periodically from the controls_task.
// If the SPP link drops, we zero the throttle as a failsafe so the quad will
// fall rather than fly away out of range.
// -----------------------------------------------------------------------------
void spp_callback(esp_spp_cb_event_t event, esp_spp_cb_param_t *param)
{
    switch (event) {
    case ESP_SPP_INIT_EVT:
        esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
        esp_spp_start_srv(ESP_SPP_SEC_NONE, ESP_SPP_ROLE_SLAVE, 0, "DronSPP");
        break;

    case ESP_SPP_DATA_IND_EVT:
        for (int i = 0; i < param->data_ind.len; i++) {
            bt_signal[i] = param->data_ind.data[i];
        }
        break;

    case ESP_SPP_CLOSE_EVT:
        // Link lost — kill the motors immediately
        duty = 0;
        break;

    default:
        break;
    }
}

// -----------------------------------------------------------------------------
// Push duty values to the four LEDC channels at once
// -----------------------------------------------------------------------------
void set_motor_duty(uint32_t duty_fl, uint32_t duty_fr,
                    uint32_t duty_rl, uint32_t duty_rr)
{
    ledc_set_duty(SPEED_MODE, CH_FRONT_LEFT,  duty_fl);
    ledc_set_duty(SPEED_MODE, CH_FRONT_RIGHT, duty_fr);
    ledc_set_duty(SPEED_MODE, CH_REAR_LEFT,   duty_rl);
    ledc_set_duty(SPEED_MODE, CH_REAR_RIGHT,  duty_rr);

    ledc_update_duty(SPEED_MODE, CH_FRONT_LEFT);
    ledc_update_duty(SPEED_MODE, CH_FRONT_RIGHT);
    ledc_update_duty(SPEED_MODE, CH_REAR_LEFT);
    ledc_update_duty(SPEED_MODE, CH_REAR_RIGHT);
}

// Clamp a floating-point duty to the valid 8-bit LEDC range
uint32_t clamp_duty(float value)
{
    if (value > 255) return 255;
    if (value <= 0)  return 0;
    return (uint32_t) value;
}

// -----------------------------------------------------------------------------
// Read the MPU6050 and update the complementary-filter angle estimates
// -----------------------------------------------------------------------------
// Burst-reads 14 bytes starting at register 0x3B (accel, temperature, gyro)
// in a single I2C transaction so the samples are coherent.
// Then subtracts the calibration offsets measured at boot, computes the
// acceleration-derived tilt with atan2, and feeds everything into the
// complementary filter (α = 0.99 on gyro, 0.01 on accelerometer).
// -----------------------------------------------------------------------------
void read_angles(volatile float out_angles[2])
{
    int64_t now_us = esp_timer_get_time();
    dt = (now_us - last_timer_us) / 1000000.0f;

    i2c_master_transmit_receive(dev_handle, &mpu_reg_accel, 1, mpu_data, 14, 10);

    int16_t acc_x = -((mpu_data[0] << 8) | mpu_data[1]);
    int16_t acc_y = -((mpu_data[2] << 8) | mpu_data[3]);
    int16_t acc_z =  ((mpu_data[4] << 8) | mpu_data[5]) + 2900;  // Z bias offset

    int16_t gyr_x = -((mpu_data[8]  << 8) | mpu_data[9]);
    int16_t gyr_y = -((mpu_data[10] << 8) | mpu_data[11]);
    int16_t gyr_z =  ((mpu_data[12] << 8) | mpu_data[13]);

    float roll_acc  = (atan2(acc_x, acc_z) * 180.0f / M_PI) - accel_offset_x;
    float pitch_acc = (atan2(acc_y, acc_z) * 180.0f / M_PI) - accel_offset_y;

    // 131 LSB per deg/s at the ±250 °/s full-scale range
    gyro_x =   (gyr_x / 131.0f) - gyro_offset_x;
    gyro_y = -((gyr_y / 131.0f) - gyro_offset_y);
    gyro_z =   (gyr_z / 131.0f) - gyro_offset_z;

    angle_roll  = (angle_roll  + gyro_y * dt) * 0.99f + 0.01f * roll_acc;
    angle_pitch = (angle_pitch + gyro_x * dt) * 0.99f + 0.01f * pitch_acc;

    out_angles[0] = angle_roll;
    out_angles[1] = angle_pitch;

    last_timer_us = now_us;
}

// -----------------------------------------------------------------------------
// PID controllers
// -----------------------------------------------------------------------------
// Roll / pitch: setpoint is an angle; D term uses the gyro rate directly
// instead of the numerical derivative of the error, to avoid amplifying noise.
// -----------------------------------------------------------------------------
float pid(float target, float current_angle, float rate, float *integral)
{
    float error = target - current_angle;

    *integral += error * dt;
    if (*integral >  35) *integral =  35;
    if (*integral < -35) *integral = -35;

    return kp * error + ki * (*integral) - kd * rate;
}

// Yaw: setpoint is an angular *rate*, not an angle (no magnetometer reference).
// Output is clamped so a collision cannot produce a huge recovery burst.
float pid_yaw(float target_rate, float rate, float *integral)
{
    float error = target_rate - rate;

    *integral += error * dt;
    if (*integral >  20) *integral =  20;
    if (*integral < -20) *integral = -20;

    float out = kp_yaw * error + ki_yaw * (*integral);
    if (out >  30) out =  30;
    if (out < -30) out = -30;
    return out;
}

// -----------------------------------------------------------------------------
// Stabilization task — core 1, 200 Hz
// -----------------------------------------------------------------------------
// Reads the sensor, runs the three PIDs, applies the X-mixer and the battery-
// voltage compensation, and writes the final duty to the four LEDC channels.
// Runs at the highest priority and is kept as lean as possible.
// -----------------------------------------------------------------------------
void stabilization_task(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();
    last_timer_us = esp_timer_get_time();

    while (1) {
        read_angles(angles);

        // Reset integrals when the throttle is below the minimum spin-up level
        if (duty < 50) {
            integral_pitch = 0;
            integral_roll  = 0;
            integral_yaw   = 0;
        }

        if (duty > 0) {
            corr_roll  = pid(target_roll,  angles[0], gyro_y, &integral_roll);
            corr_pitch = pid(target_pitch, angles[1], gyro_x, &integral_pitch);
            corr_yaw   = pid_yaw(target_yaw, gyro_z, &integral_yaw);
        } else {
            corr_roll = corr_pitch = corr_yaw = 0;
        }

        // Battery-voltage compensation: every duty value in the rest of the
        // firmware is expressed as if the battery were at 4.0 V. We scale the
        // final output so it produces the same physical thrust at any voltage.
        float factor = 4000.0f / battery_mv;

        // X configuration mixer (front/rear and left/right propellers rotate
        // in opposite senses; see README for the full table)
        set_motor_duty(
            clamp_duty((duty + corr_pitch - corr_roll + corr_yaw) * factor),  // FL
            clamp_duty((duty + corr_pitch + corr_roll - corr_yaw) * factor),  // FR
            clamp_duty((duty - corr_pitch - corr_roll - corr_yaw) * factor),  // RL
            clamp_duty((duty - corr_pitch + corr_roll + corr_yaw) * factor)); // RR

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(5));
    }
}

// -----------------------------------------------------------------------------
// Controls task — core 0, 50 Hz
// -----------------------------------------------------------------------------
// Decodes the latest Dabble frame into throttle / angle / yaw-rate setpoints.
// Bit layout follows the Dabble GamePad module (see README).
// -----------------------------------------------------------------------------
void controls_task(void *pvParameters)
{
    while (1) {
        // Throttle up / down / stop (Start button on byte 5 = emergency)
        if ((bt_signal[6] & 0x01) && duty < 180) duty++;
        if ((bt_signal[6] & 0x02) && duty > 0)   duty--;
        if  (bt_signal[5] & 0x01)                duty = 0;

        // Roll left / right  (bit 0x20 = right, 0x08 = left)
        if      (bt_signal[5] & 0x20) target_roll =  10;
        else if (bt_signal[5] & 0x08) target_roll = -10;
        else                          target_roll =   0;

        // Pitch forward / backward  (bit 0x04 = up, 0x10 = down)
        if      (bt_signal[5] & 0x04) target_pitch = -10;
        else if (bt_signal[5] & 0x10) target_pitch =  10;
        else                          target_pitch =   0;

        // Yaw rate left / right  (bits 0x04 and 0x08 of byte 6)
        if      (bt_signal[6] & 0x04) target_yaw =  120;
        else if (bt_signal[6] & 0x08) target_yaw = -120;
        else                          target_yaw =    0;

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// =============================================================================
// Setup
// =============================================================================
void app_main(void)
{
    // --- NVS (required by Bluedroid) ---
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // --- Bluetooth classic controller + Bluedroid host ---
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BTDM));

    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    ESP_ERROR_CHECK(esp_bt_gap_register_callback(bt_gap_callback));

    // --- SPP (serial port profile) setup ---
    ESP_ERROR_CHECK(esp_spp_register_callback(spp_callback));
    esp_spp_cfg_t spp_cfg = {
        .mode              = ESP_SPP_MODE_CB,
        .enable_l2cap_ertm = false,
        .tx_buffer_size    = 0,
    };
    ESP_ERROR_CHECK(esp_spp_enhanced_init(&spp_cfg));

    ESP_ERROR_CHECK(esp_bt_gap_set_device_name("DronEsp32"));

    // No PIN pairing — accept Secure Simple Pairing silently
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_NONE;
    esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &iocap, sizeof(uint8_t));

    // --- I2C master bus for the MPU6050 ---
    i2c_master_bus_handle_t bus_handle;
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port                     = I2C_NUM_0,
        .sda_io_num                   = GPIO_NUM_21,
        .scl_io_num                   = GPIO_NUM_22,
        .clk_source                   = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt            = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus_handle));

    i2c_device_config_t mpu_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_7,
        .device_address  = 0x68,
        .scl_speed_hz    = 400000,
    };
    i2c_master_bus_add_device(bus_handle, &mpu_cfg, &dev_handle);

    // Wake up the MPU6050 (write 0x00 to PWR_MGMT_1)
    uint8_t mpu_wake[2]   = { 0x6B, 0x00 };
    ESP_ERROR_CHECK(i2c_master_transmit(dev_handle, mpu_wake, 2, 1000));

    // Enable the MPU internal DLPF at level 4 to pre-filter vibrations
    uint8_t mpu_dlpf[2]   = { 0x1A, 0x04 };
    ESP_ERROR_CHECK(i2c_master_transmit(dev_handle, mpu_dlpf, 2, 1000));

    // --- LEDC PWM (20 kHz, 8-bit, four channels with phase-shifted hpoint) ---
    ledc_timer_config_t motor_timer_cfg = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .timer_num       = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .freq_hz         = 20000,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ledc_channel_config_t motor_fl_cfg = {
        .gpio_num   = GPIO_NUM_33,
        .speed_mode = SPEED_MODE,
        .channel    = CH_FRONT_LEFT,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = 0,
        .hpoint     = 0,
    };
    ledc_channel_config_t motor_fr_cfg = {
        .gpio_num   = GPIO_NUM_32,
        .speed_mode = SPEED_MODE,
        .channel    = CH_FRONT_RIGHT,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = 0,
        .hpoint     = 64,
    };
    ledc_channel_config_t motor_rl_cfg = {
        .gpio_num   = GPIO_NUM_13,
        .speed_mode = SPEED_MODE,
        .channel    = CH_REAR_LEFT,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = 0,
        .hpoint     = 128,
    };
    ledc_channel_config_t motor_rr_cfg = {
        .gpio_num   = GPIO_NUM_14,
        .speed_mode = SPEED_MODE,
        .channel    = CH_REAR_RIGHT,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = 0,
        .hpoint     = 192,
    };
    ledc_timer_config(&motor_timer_cfg);
    ledc_channel_config(&motor_fl_cfg);
    ledc_channel_config(&motor_fr_cfg);
    ledc_channel_config(&motor_rl_cfg);
    ledc_channel_config(&motor_rr_cfg);

    // --- Battery voltage monitor (ADC1 channel 6 == GPIO34, 1:2 divider) ---
    adc_oneshot_unit_handle_t adc_handle;
    adc_oneshot_unit_init_cfg_t adc_unit_cfg = { .unit_id = ADC_UNIT_1 };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&adc_unit_cfg, &adc_handle));

    adc_oneshot_chan_cfg_t adc_chan_cfg = {
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, ADC_CHANNEL_6, &adc_chan_cfg));

    adc_cali_handle_t adc_cali_handle;
    adc_cali_line_fitting_config_t adc_cali_cfg = {
        .unit_id  = ADC_UNIT_1,
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_cali_create_scheme_line_fitting(&adc_cali_cfg, &adc_cali_handle));

    // --- Sensor calibration: average 500 samples with the drone at rest -----
    vTaskDelay(pdMS_TO_TICKS(1000));

    float sum_gx = 0, sum_gy = 0, sum_gz = 0;
    float sum_ax = 0, sum_ay = 0, sum_az = 0;

    for (int i = 0; i < 500; i++) {
        i2c_master_transmit_receive(dev_handle, &mpu_reg_accel, 1, mpu_data, 14, 10);

        int16_t acc_x = -((mpu_data[0] << 8) | mpu_data[1]);
        int16_t acc_y = -((mpu_data[2] << 8) | mpu_data[3]);
        int16_t acc_z =  ((mpu_data[4] << 8) | mpu_data[5]) + 2900;

        int16_t gyr_x = -((mpu_data[8]  << 8) | mpu_data[9]);
        int16_t gyr_y = -((mpu_data[10] << 8) | mpu_data[11]);
        int16_t gyr_z =  ((mpu_data[12] << 8) | mpu_data[13]);

        sum_ax += acc_x;
        sum_ay += acc_y;
        sum_az += acc_z;

        sum_gx += gyr_x / 131.0f;
        sum_gy += gyr_y / 131.0f;
        sum_gz += gyr_z / 131.0f;
    }

    gyro_offset_x = sum_gx / 500.0f;
    gyro_offset_y = sum_gy / 500.0f;
    gyro_offset_z = sum_gz / 500.0f;

    accel_offset_z = sum_az / 500.0f;
    accel_offset_x = atan2(sum_ax / 500.0f, accel_offset_z) * 180.0f / M_PI;
    accel_offset_y = atan2(sum_ay / 500.0f, accel_offset_z) * 180.0f / M_PI;

    angle_pitch = 0;
    angle_roll  = 0;

    // --- Spawn the two application tasks on separate cores ---
    xTaskCreatePinnedToCore(controls_task,      "controls",      4096, NULL, 3,  NULL, 0);
    xTaskCreatePinnedToCore(stabilization_task, "stabilization", 4096, NULL, 10, NULL, 1);

    // --- Main loop: just update the smoothed battery voltage ---
    int   raw_adc     = 0;
    int   voltage_mv  = 0;
    int32_t counter   = 0;

    while (1) {
        adc_oneshot_read(adc_handle, ADC_CHANNEL_6, &raw_adc);
        adc_cali_raw_to_voltage(adc_cali_handle, raw_adc, &voltage_mv);

        // Exponential smoothing — factor 2 reverses the 1:2 resistor divider
        battery_mv = battery_mv * 0.98f + (voltage_mv * 2) * 0.02f;

        counter++;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
