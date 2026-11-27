# ==============================================================================
# Componente mm_hmi — Interface Homem-Máquina (WS2812B RMT + Botão Key1 GPIO0)
# ==============================================================================
# - drv_ws2812_rmt: LED XL-0807RGBC-WS2812B em GPIO27 via RMT TX (10 MHz, GRB, max 25%).
# - hmi_manager: tarefa task_hmi_led_btn (Core 0, Prio 4) com debounce 25ms, multiclique
#   (380ms), pressão longa (1000ms) e feedback RGB reativo ao TOPIC_SYSTEM_STATE.

idf_component_register(
    SRCS "src/drv_ws2812_rmt.c" "src/hmi_manager.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_rmt esp_driver_gpio esp_timer freertos log mm_config mm_topic_bus
)

target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu17 -Wall -Wextra)
