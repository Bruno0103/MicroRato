# ==============================================================================
# Componente mm_maze_solver — Flood Fill, Dijkstra/A* Temporal e Otimalidade
# ==============================================================================
# Utiliza exclusivamente buffers estáticos em seção BSS protegidos por mutex
# FreeRTOS (zero alocação dinâmica e zero alocação de structs grandes na stack).

idf_component_register(
    SRCS "src/maze_solver.c"
    INCLUDE_DIRS "include"
    REQUIRES log mm_config mm_maze_map
    PRIV_REQUIRES freertos
)

# Força padrão C17 (GNU17) estrito e verificação rigorosa de warnings.
target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu17 -Wall -Wextra)
