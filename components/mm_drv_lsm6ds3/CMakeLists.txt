# ==============================================================================
# Componente mm_drv_lsm6ds3 — Driver da IMU LSM6DS3 e task I2C0 (400 Hz)
# ==============================================================================
# Gerencia a leitura da IMU LSM6DS3 (0x6A/0x6B) em 400 Hz no referencial nativo
# do chip e dispara leituras do APDS-9960 frontal em ciclos alternados (200 Hz).

idf_component_register(
    SRCS "src/drv_lsm6ds3.c"
    INCLUDE_DIRS "include"
    REQUIRES mm_hal_i2c mm_drv_apds9960 mm_topic_bus mm_config esp_timer freertos log
)

target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu17 -Wall -Wextra)
