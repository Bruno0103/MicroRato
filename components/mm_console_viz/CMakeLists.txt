# ==============================================================================
# Componente mm_console_viz — Telemetria visual ANSI VT100 em tempo real
# ==============================================================================
# Renderiza a grade do labirinto (6x6, 8x8 ou 16x16), pose do robô, métricas do
# planejador (T_known/T_opt), ganhos RLS e estado da FSM em um único buffer
# estático em BSS (8 KB) para escrita atômica sem flicker na UART @ 921600 bps.

idf_component_register(
    SRCS "src/console_viz.c"
    INCLUDE_DIRS "include"
    REQUIRES freertos esp_timer log mm_config mm_topic_bus
)

# Força padrão C17 (GNU17) e habilita avisos rigorosos de compilação
target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu17 -Wall -Wextra)
