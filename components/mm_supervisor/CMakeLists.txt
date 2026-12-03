# ==============================================================================
# Componente mm_supervisor — Máquina de Estados (FSM) e Planejador de Navegação
# ==============================================================================
# Orquestra a operação completa do Micromouse X-TUR (task_supervisor @ 50 Hz e
# task_nav_planner no Core 0), gerenciando calibração, IHM, aceno frontal,
# exploração adaptativa, retorno, Fast Run, budget de 10 min, recuperação de
# stall e persistência em NVS sem alocação de grandes estruturas na stack.

idf_component_register(
    SRCS "src/supervisor.c"
    INCLUDE_DIRS "include"
    REQUIRES
        freertos
        esp_driver_gpio
        esp_rom
        esp_timer
        log
        mm_config
        mm_topic_bus
        mm_storage
        mm_drv_apds9960
        mm_drv_motors
        mm_hmi
        mm_kinematics
        mm_ml_adaptive
        mm_motion_ctrl
        mm_maze_map
        mm_maze_solver
        mm_trajectory
        mm_console_viz
)

# Força padrão C17 (GNU17) e habilita avisos rigorosos sem código legado
target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu17 -Wall -Wextra)
