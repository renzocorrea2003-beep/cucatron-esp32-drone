# Cucatron ESP32 Drone

**DIY quadcopter on a salvaged chassis — ESP32 firmware with closed-loop PWM and on-board attitude stabilization.**

![Cucatrón quadcopter](docs/images/drone.jpg)

> **About the name.** *Cucatrón* is a Spanish portmanteau of **cucaracha**
> (cockroach) and the robot-ish suffix **‑trón**. It is the nickname this
> quadcopter earned during development: it crashed, bounced off walls,
> lost rotors, had its chassis cracked and rebuilt — and kept flying every
> single time. Like a cockroach: ugly, cheap, and genuinely hard to kill.

Cucatron is a from-scratch flight controller firmware written in C on top of
ESP-IDF v6.1 and FreeRTOS. It runs a complete attitude-stabilization loop on
a bare ESP32-WROOM-32, drives four brushed DC motors through N-channel MOSFETs
and takes its setpoints from a phone acting as a Bluetooth gamepad.

The project was built on top of a **reused E88-style quadcopter chassis**:
the plastic frame, arms and motors come from a commercial toy drone — but
the original flight board was discarded and replaced by a custom perfboard
with an ESP32, an MPU6050 and a hand-built MOSFET power stage. Everything
from the electronics on up (schematic, PCB layout, firmware) was designed
from scratch for this project.

The project started as my final work for the **Microprocessors** course of the
Tecnicatura Superior en Robótica. It was designed as a hands-on exercise in
*closed-loop PWM with on-board autocorrection* — not as a feature-complete
hobby autopilot (see [Known limitations](#known-limitations) for what it can
and cannot do).

> ⚠ **This firmware is hardware-specific.** It is tuned for the E88 chassis
> listed below. Pinout, PID gains, PWM parameters and the mixer formula will
> not carry over cleanly to a different airframe without re-calibration.

---

## Table of contents

- [What this firmware actually does](#what-this-firmware-actually-does)
- [Hardware](#hardware)
- [Circuit overview](#circuit-overview)
- [Pinout](#pinout)
- [Firmware architecture](#firmware-architecture)
  - [Sensor read + complementary filter](#sensor-read--complementary-filter)
  - [PID controllers](#pid-controllers)
  - [X mixer](#x-mixer)
  - [Phase-shifted PWM](#phase-shifted-pwm)
  - [Battery-voltage compensation](#battery-voltage-compensation)
  - [Bluetooth control + failsafe](#bluetooth-control--failsafe)
- [Controls (Dabble GamePad)](#controls-dabble-gamepad)
- [Tuning values](#tuning-values)
- [Build and flash](#build-and-flash)
- [Known limitations](#known-limitations)
- [Gallery](#gallery)
- [Author and license](#author-and-license)

---

## What this firmware actually does

- Reads the raw accelerometer and gyroscope of an MPU6050 at 200 Hz.
- Fuses both measurements with a complementary filter to estimate roll and
  pitch.
- Runs three independent PID controllers:
  - roll and pitch on the estimated **angle** (with derivative on the gyro
    rate, not on the numerical derivative of the error).
  - yaw on the gyro **rate** itself (there is no magnetometer to anchor an
    absolute heading).
- Combines the three corrections and a base throttle through an X-configuration
  mixer, and writes the result as PWM to four MOSFET gates.
- Compensates for battery sag so the control loop keeps the same physical
  behaviour as the LiPo discharges (details below).
- Dispatches all four PWM channels on phase-shifted slots of the LEDC period
  so the four MOSFETs never switch simultaneously, which smooths the current
  drawn from the battery.
- Accepts commands from a phone running the **GamePad module of [Dabble]**
  (the one with the directional arrows + action buttons) over Bluetooth
  classic (SPP).
- Cuts the throttle immediately on a Bluetooth link-close event (failsafe) or
  when the Start button is pressed (emergency stop).

[Dabble]: https://thestempedia.com/product/dabble/

What this firmware **does not** do is hold altitude or horizontal position.
It has no barometer, no optical flow sensor and no GPS — see the
[Known limitations](#known-limitations) section.

---

## Hardware

| Part | Qty | Role |
|---|---|---|
| ESP32-WROOM-32 (DevKitC-32D) | 1 | Microcontroller — runs the whole firmware |
| MPU6050 | 1 | 6-axis IMU (gyro + accelerometer) over I²C |
| Brushed DC motor, 820-size with gearbox | 4 | Propulsion (E88 chassis) |
| AO3400A N-channel MOSFET (SOT-23) | 4 | Low-side motor switches |
| 1N5819 Schottky diode (DO-41) | 4 | Flyback across each motor |
| TLV70233DBVR 3.3 V LDO (SOT-23-5) | 1 | Generates the 3.3 V rail |
| 1 µF ceramic capacitor | 2 | LDO input/output bypass |
| 10 kΩ resistor | 6 | 4× MOSFET gate pull-down + 2× battery divider |
| 220 Ω resistor | 4 | Gate series resistor, one per MOSFET |
| LiPo battery 1S, 600 mAh, 25 C | 1 | Power |
| 5×7 cm perfboard | 1 | Build board |

### Why these specific parts

- The **AO3400A** has a logic-level threshold (`V_GS(th)` ~0.7 V) so the
  ESP32's 3.3 V GPIOs drive it directly, and its `R_DS(on)` is well under
  40 mΩ at 4.5 V, which keeps switching losses tiny on a brushed motor that
  pulls under 1 A.
- A **Schottky** diode (1N5819) was chosen over a regular silicon rectifier
  for two reasons: a very low forward drop (~0.45 V) reduces the energy
  dissipated during flyback, and the near-zero recovery time captures the
  nanosecond-scale back-EMF spikes a MOSFET sees when it turns off an
  inductive load.
- The **TLV70233** is a 3.3 V fixed LDO with only ~260 mV dropout at 300 mA;
  it keeps the 3.3 V rail alive almost down to the LiPo's cut-off voltage,
  rather than tapping the ESP32's internal regulator and running close to
  its lower limit from day one.
- The **1 S 25 C LiPo** is chosen for its discharge rating, not its capacity.
  An earlier 1 S battery of the same mAh with a lower C rating sagged badly
  under the simultaneous current spikes of the four motors.

---

## Circuit overview

The full schematic as drawn in EasyEDA:

![Cucatrón schematic](docs/images/schematic.png)

A compact ASCII walk-through of the three functional blocks (power, battery
sense, one motor branch):

```
 Power rail:

 Vbat(+) ----->[ TLV70233 LDO ]-----> 3.3 V ---> ESP32 (3V3) & MPU6050 (VCC)
                   ^   ^    ^
                   |   |    +--- EN tied to VIN (always enabled), NC floating
                   |   +--- 1 µF cap on VOUT to GND
                   +--- 1 µF cap on VIN  to GND

 Battery voltage sense (1:2 divider feeding GPIO34):

 Vbat(+) ---[10 kΩ]---+---[10 kΩ]--- GND
                      |
                      +---> GPIO34 (×2 in software to recover Vbat)

 One motor branch (same circuit x4, only the gate GPIO changes):

                                             +--- Motor(+)
                                             |
 Vbat(+) --+----------------+-- (cathode) ---+
           |                |
           |              [1N5819]        (flyback diode, in antiparallel
           |                |              with the motor; K at Vbat+, A at Drain)
           |                +-- (anode) ----+
           |                                |
           |                                +--- Motor(-)
           |                                            |
           |                                            +--- D | AO3400A
           |                                                  | N-MOSFET
           |                                             S ---+
           |                                             |
           +-------- GND ------------------------------- +
                                                             G ---[220 Ω]---- GPIO
                                                             G ---[10 kΩ]---- GND

 MPU6050 I2C:  VCC -> 3.3 V,  GND -> GND,  SDA -> GPIO21,  SCL -> GPIO22
```

The four motor branches are identical; only the gate GPIO (33 / 32 / 13 / 14)
changes. The 1N5819 sits in antiparallel with the motor — cathode on the
Vbat side, anode on the Drain of the MOSFET — so when the MOSFET opens, the
inductive kick of the motor finds a safe path back to Vbat through the diode
instead of destroying the MOSFET.

### Why the 220 Ω gate resistor

Without a series resistor, only the resistance of the PCB trace and the wire
would limit the current between the ESP32 GPIO and the MOSFET gate. The gate
behaves as a small capacitor that has to be charged/discharged on every
switching edge, so the peak transient current can be very high and damage the
gate oxide over time. The 220 Ω series resistor caps that transient at a few
tens of milliamps without slowing the edges enough to matter at 20 kHz.

### Why the 10 kΩ gate pull-down

During the ESP32's boot sequence the GPIOs are high-impedance before the
firmware configures them. Without the pull-down, the gate capacitance could
float to an intermediate voltage and partially turn the MOSFET on, spinning
up the motors uncontrollably at power-on. The pull-down pins the gate to
ground until the firmware explicitly drives it.

---

## Pinout

| ESP32 pin | Role | Notes |
|---|---|---|
| `GPIO21` | I²C SDA | MPU6050 |
| `GPIO22` | I²C SCL | MPU6050 (400 kHz, internal pull-ups enabled) |
| `GPIO33` | PWM — front left motor | LEDC ch0, hpoint 0 |
| `GPIO32` | PWM — front right motor | LEDC ch1, hpoint 64 |
| `GPIO13` | PWM — rear left motor | LEDC ch2, hpoint 128 |
| `GPIO14` | PWM — rear right motor | LEDC ch3, hpoint 192 |
| `GPIO34` | ADC — battery voltage | ADC1 ch6, 1:2 divider → ×2 in software |
| `3V3` | Power in | Fed from TLV70233 (not the USB regulator) |
| `GND` | Ground | Shared with the motor return |

---

## Firmware architecture

The firmware is split across the two cores of the ESP32 with two FreeRTOS
tasks, and the main loop only handles battery-voltage smoothing.

| Task | Core | Priority | Period | Responsibilities |
|---|---|---|---|---|
| `stabilization_task` | 1 | 10 | 5 ms (200 Hz) | IMU read → complementary filter → PID → mixer → PWM |
| `controls_task`      | 0 |  3 | 20 ms (50 Hz) | Decode the latest Dabble frame into setpoints |
| `app_main` loop      | 0 | — | 10 ms | ADC read, exponentially-smoothed battery voltage |

The stabilization loop is intentionally kept short and allocation-free so its
period is tight. All variables shared between tasks are declared `volatile`.

### Sensor read + complementary filter

`read_angles()` performs **one** burst I²C read of 14 bytes starting at
register 0x3B, so accelerometer and gyroscope samples are guaranteed to be
coherent. Each axis is scaled by the ±250 °/s full-scale factor (131 LSB/°/s),
the per-boot offsets are subtracted, and the result is fed to a classic
complementary filter:

```
angle = α · (angle + gyro_rate · dt) + (1 − α) · atan2(accel_axes)
```

with α = 0.99 (high-pass on the gyro, low-pass on the accelerometer).

The MPU's internal DLPF is set to level 4 to pre-filter rotor-induced
vibration. The module itself is mounted on double-sided foam tape directly
underneath the ESP32 and the lower pin header is **not** soldered to the
board — the foam acts as a mechanical damper and the free pins keep the
sensor from coupling vibration through its own leads.

### PID controllers

- `pid()` for roll and pitch: operates on **angle** error, with the derivative
  term taken directly from the gyro rate (not from a numerical derivative of
  the error, which would amplify noise). The integral is clamped to ±35.
- `pid_yaw()`: operates on **angular rate** error, since without a
  magnetometer there is no absolute heading reference. The integral is
  clamped to ±20 and the final output is clamped to ±30 so a collision does
  not translate into an uncontrollable recovery burst.

### X mixer

The X-configuration mixer combines the base throttle and the three
corrections:

```
Front-Left   = throttle + pitch − roll + yaw
Front-Right  = throttle + pitch + roll − yaw
Rear-Left    = throttle − pitch − roll − yaw
Rear-Right   = throttle − pitch + roll + yaw
```

Each channel is multiplied by the battery-compensation factor and clamped to
the 8-bit LEDC range before being written.

### Phase-shifted PWM

The four LEDC channels share the same 20 kHz timer but use different `hpoint`
values (0, 64, 128, 192 over a period of 256). The four rising edges are
therefore evenly spread across the period: the battery sees four smaller
current steps instead of one big simultaneous one, which reduces the voltage
dip under load.

### Battery-voltage compensation

A brushed motor's thrust is roughly proportional to the voltage across it.
As the LiPo discharges, the same raw duty value produces less physical
thrust, so the "meaning" of every number the PID uses (gains, integral
limits, throttle target, trims) silently drifts.

The main loop measures Vbat through the ADC, smooths it with a one-pole
IIR (`V = 0.98·V + 0.02·V_new`), and the stabilization task multiplies the
final mixed duty by `4000 mV / Vbat` just before writing the LEDC registers.
Every PID gain, integral clamp and throttle target in the rest of the code
is therefore expressed *as if the battery were always at 4.0 V*, which keeps
the loop behaving identically for the whole flight.

Note: this compensation keeps the control **behaviour** constant. It does
*not* produce altitude hold — that would require an actual altitude sensor.

### Bluetooth control + failsafe

A phone runs [Dabble] in GamePad mode and connects over Bluetooth Classic
(SPP). The `spp_callback` writes incoming frames into a shared buffer, which
`controls_task` decodes at 50 Hz with bitmasks.

Two layers of safety are in place:

1. **Emergency stop** — pressing Start on the gamepad sets the throttle to 0
   immediately, bypassing the PID.
2. **Link failsafe** — if the SPP link closes (phone out of range, app
   killed, Bluetooth turned off), the `ESP_SPP_CLOSE_EVT` handler sets the
   throttle to 0 immediately. A dead-stick fall is far preferable to a
   drone that keeps flying after it has stopped receiving commands.

---

## Controls (Dabble — GamePad module)

Install **Dabble** on an Android phone, pair with the `DronEsp32` device, and
open the **GamePad** module (the on-screen controller with a D-pad of four
arrows on the left and the ○ ✕ △ □ action buttons on the right — not the
"Terminal" or "Sensor" modules).

The mapping is:

| Button | Effect |
|---|---|
| ▲ | Throttle up (while connected) |
| ▼ | Throttle down |
| Start | Emergency stop — throttle to 0 |
| ◄ | Roll left (target roll −10°) |
| ► | Roll right (target roll +10°) |
| △ | Pitch forward (target pitch −10°) |
| ✕ | Pitch backward (target pitch +10°) |
| ○ | Yaw right (target rate +120 °/s) |
| □ | Yaw left (target rate −120 °/s) |

The exact bitmasks for each byte are documented inline in `controls_task`.

---

## Tuning values

These are the values the airframe currently flies with. They are chassis-
and prop-specific — treat them as a starting point, not a universal recipe.

| Parameter | Value |
|---|---|
| `kp` (roll / pitch) | 1.40 |
| `ki` (roll / pitch) | 0.23  (integral clamp ±35) |
| `kd` (roll / pitch) | 0.27  (acts on the gyro rate) |
| `kp_yaw` | 1.30 |
| `ki_yaw` | 0.30  (integral clamp ±20, output clamp ±30) |
| Complementary filter α | 0.99 |
| Loop frequency | 200 Hz (5 ms) |
| PWM frequency | 20 kHz, 8-bit |
| PWM phase offsets | 0 / 64 / 128 / 192 |
| Battery voltage reference | 4000 mV |
| Battery filter | `V = 0.98·V + 0.02·V_new` |
| Throttle range | 0 – 180 (hard-capped) |
| Minimum throttle for PID | 50 (below this, integrals are reset) |

---

## Build and flash

Standard ESP-IDF project. From the root of this repository:

```sh
idf.py set-target esp32
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

Tested on ESP-IDF v6.1. On first boot:

1. Keep the drone **still and level** for about a second — the firmware is
   running the IMU calibration (500-sample average of the accelerometer and
   gyroscope offsets).
2. Open Dabble on an Android phone, connect to the Bluetooth device named
   `DronEsp32`, and open the GamePad module.
3. Throttle up slowly with the ▲ button and verify that the four motors
   spin before anything leaves the ground.

---

## Known limitations

This firmware intentionally scopes itself to a closed-loop **attitude**
controller. It does **not** control position in space. That means:

- **No altitude hold.** There is no barometer, no rangefinder, no air-pressure
  reference of any kind. The throttle number you set is a motor-power number,
  not an altitude number. A battery discharging, a payload change or a draft
  will make the drone climb or sink until you compensate manually.
- **No horizontal position hold.** Without a downward-facing optical flow
  sensor (or a GPS outdoors), the controller has no way to know that the
  drone is drifting sideways. The PID keeps the drone *level*, but if a puff
  of air tilts it momentarily and then it returns to level, it is now level
  at a different point in space — and will stay there, drifting with whatever
  initial velocity it picked up, until something stops it.
- **Yaw drift.** Without a magnetometer, the yaw controller works on rate,
  not absolute heading. The actual compass heading will drift slowly over
  time.

These are architectural choices for this specific build. All three are first-
class candidates for future work on the next iteration of the chassis.

---

## Gallery

### The board — side view

The whole electronics fit on a 5×7 cm perfboard. The ESP32 DevKit plugs into
a female header strip on top of the board; the white strip you can see
underneath is the double-sided foam tape that attaches the perfboard to the
chassis and also damps rotor vibration.

![Close-up side view of the board](docs/images/board.jpg)

### The board — top view, ESP32 removed

Lifting the ESP32 off its header exposes the rest of the electronics: the
**MPU6050 breakout** is glued in the geometric centre of the board (so the
IMU reads motion as close to the drone's centre of mass as possible), the
four axial **Schottky diodes** sit on the corners, and the small SMD
transistors are the four **AO3400A** MOSFETs that switch the motors. The
blue through-hole parts are the 10 kΩ and 220 Ω resistors; the two orange
components at the top are the 1 µF ceramic capacitors that bypass the
TLV70233 LDO.

![Top view of the board with the ESP32 removed](docs/images/board-top.jpg)

### Dabble GamePad module

This is the exact Dabble module the firmware expects: D-pad on the left,
action buttons on the right, `Start` as the emergency stop.

![Dabble GamePad module](docs/images/gamepad.png)

### Connecting

The ESP32 is advertised over Bluetooth classic as `DronEsp32`. Pair once from
Android settings, then pick it from Dabble's device picker inside the GamePad
module.

![Dabble device picker showing DronEsp32](docs/images/connect.png)

---

## Author and license

- **Author:** Renzo Correa
- **Project:** Final work — Microprocessors course, Tecnicatura Superior en Robótica
- **License:** MIT (see `LICENSE`)
