# ==============================================================================
# Componente mm_drv_apds9960 — Driver dos 3 sensores IR APDS-9960 (0x39)
# ==============================================================================
# Gerencia APDS9960_FRONT (I2C0) e APDS9960_LEFT / APDS9960_RIGHT (I2C1 SDA-Mux)
# com pipeline anti-outliers (mediana-3, PGSAT, rejeicao 0x00/0xFF e gate cinematico).

idf_component_register(
    SRCS "src/drv_apds9960.c"
    INCLUDE_DIRS "include"
    REQUIRES mm_hal_i2c mm_topic_bus mm_config esp_timer freertos log
)

target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu17 -Wall -Wextra)
