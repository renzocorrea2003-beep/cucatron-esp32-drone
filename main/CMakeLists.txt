idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        bt
        nvs_flash
        driver
        esp_adc
        esp_timer
)
