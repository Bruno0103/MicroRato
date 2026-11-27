# ==============================================================================
# Componente principal (main) do firmware Micromouse MicroRato (X TUR 2026)
# ==============================================================================
# Orquestra o boot determinístico de todos os drivers, barramento de tópicos,
# estimador EKF, controle ML/PID, mapeamento Bayesiano, visualizador ANSI e
# máquina de estados supervisora nos dois núcleos do ESP32-WROVER-E (ESP-IDF v6.1).

idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        freertos
        esp_timer
        esp_psram
        nvs_flash
        log
        mm_config
        mm_topic_bus
        mm_storage
        mm_hal_i2c
        mm_drv_apds9960
        mm_drv_lsm6ds3
        mm_drv_motors
        mm_hmi
        mm_kinematics
        mm_ml_adaptive
        mm_motion_ctrl
        mm_maze_map
        mm_maze_solver
        mm_trajectory
        mm_console_viz
        mm_supervisor
)

# Força padrão C17 (GNU17) e avisos rigorosos de compilação
target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu17 -Wall -Wextra)
