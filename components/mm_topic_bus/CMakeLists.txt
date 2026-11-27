# ==============================================================================
# Componente mm_topic_bus — Barramento estático de tópicos pub/sub e mapa central
# ==============================================================================
# Utiliza filas estáticas FreeRTOS (xQueueCreateStatic), semáforos mutex
# estáticos e spinlocks SMP (portMUX_TYPE) sem alocação dinâmica em heap.

idf_component_register(
    SRCS "src/topic_bus.c"
    INCLUDE_DIRS "include"
    REQUIRES freertos esp_timer mm_config
)

# Força padrão C17 (GNU17) estrito neste componente conforme diretriz do projeto
# (ESP-IDF v6.1 usa -std=gnu23 por padrão se não especificado).
target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu17)
