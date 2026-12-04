# ==============================================================================
# Componente mm_maze_map — Mapeamento topológico Bayesiano, quiralidade e geometria
# ==============================================================================
# Gerencia o mapa central estático do labirinto (maze_map_t em BSS via mm_topic_bus),
# atualização Bayesiana simétrica em log-odds, resolução de lateralidade (quiralidade)
# com translação atômica de coluna, medição de desvios geométricos reais (±30 mm)
# e detecção de salas abertas 2x2.

idf_component_register(
    SRCS "src/maze_map.c" "src/maze_reloc.c"
    INCLUDE_DIRS "include"
    REQUIRES freertos esp_timer log mm_config mm_topic_bus
)

# Força padrão C17 (GNU17) estrito e verificação rigorosa de warnings.
target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu17 -Wall -Wextra)
