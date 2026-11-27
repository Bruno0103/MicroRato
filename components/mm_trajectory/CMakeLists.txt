# ==============================================================================
# Componente mm_trajectory — Compilador de trajetórias, clotoide e perfil V(s)
# ==============================================================================
# Converte caminhos discretos (maze_path_t) + desvios geométricos reais de
# cada célula em primitivas contínuas motion_segment_t com Forward-Backward Pass.

idf_component_register(
    SRCS "src/trajectory_planner.c"
    INCLUDE_DIRS "include"
    REQUIRES log mm_config mm_maze_map mm_maze_solver
)

# Força padrão C17 (GNU17) estrito e verificação rigorosa de warnings.
target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu17 -Wall -Wextra)
