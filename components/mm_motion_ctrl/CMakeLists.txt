# ==============================================================================
# Componente mm_motion_ctrl — Controlador Unificado de Movimento em Malha 1 kHz
# ==============================================================================
# Executa perfis trapezoidais / S-curve indexados por distância `s` para todas as
# primitivas (EXPLORE e FAST_RUN), PID cascata com derivada apenas na medição
# (LPF 40 Hz) + anti-windup back-calculation, feedforward RLS, centralização
# Fuzzy-PID tolerante a +-30 mm, trava frontal IR e detecção de stall.

idf_component_register(
    SRCS "src/motion_ctrl.c"
    INCLUDE_DIRS "include"
    REQUIRES freertos esp_timer log mm_config mm_topic_bus mm_drv_motors mm_ml_adaptive mm_kinematics
)

# Exige padrão C17 (GNU17) estrito e habilita avisos rigorosos do compilador
target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu17 -Wall -Wextra)
