# ==============================================================================
# Componente mm_hal_i2c — Camada HAL I2C0 / I2C1 com SDA-Mux via GPIO Matrix
# ==============================================================================
# Gerencia os dois controladores I2C mestres do ESP32 em ESP-IDF v6.1.0:
# - I2C_NUM_0 (400 kHz): APDS-9960 frontal (0x39) + IMU LSM6DS3 (0x6A/0x6B)
# - I2C_NUM_1 (400 kHz): APDS-9960 esquerdo (GPIO5) e direito (GPIO15) em 0x39

idf_component_register(
    SRCS "src/hal_i2c_bus.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_i2c esp_driver_gpio esp_rom soc freertos log mm_config
)

# Força padrão C17 (GNU17) e ativa avisos estritos de compilação.
target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu17 -Wall -Wextra)
