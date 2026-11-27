# ==============================================================================
# Componente mm_drv_motors — Drivers de Atuação (DRV8833/MCPWM) e Odometria (PCNT)
# ==============================================================================
# - drv_drv8833: MCPWM Grupo 0 @ 25 kHz (Slow Decay / Brake) e controle seguro de nSLEEP.
# - drv_encoder_pcnt: Decodificação em quadratura 4x por hardware (PCNT Units 0 e 1).

idf_component_register(
    SRCS "src/drv_drv8833.c" "src/drv_encoder_pcnt.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_mcpwm esp_driver_pcnt esp_driver_gpio esp_timer freertos log mm_config mm_topic_bus
)

target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu17 -Wall -Wextra)
