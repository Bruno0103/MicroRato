/**
 * @file maze_types.h
 * @brief Contratos de dados de topologia Bayesiana, geometria real medida e
 *        planejamento de trajetórias no labirinto para o robô MicroRato.
 *
 * @details
 * Convenção global de coordenadas do labirinto:
 * - Origem `(0, 0)` no canto Sudoeste externo da célula `(0, 0)`.
 * - Eixo `+X` cresce para Leste (`DIR_EAST`), índice `x in [0, size - 1]`.
 * - Eixo `+Y` cresce para Norte (`DIR_NORTH`), índice `y in [0, size - 1]`.
 * - Centro nominal da célula `(x, y)` em mm:
 *   `((float)x + 0.5f) * 180.0f`, `((float)y + 0.5f) * 180.0f`.
 * - Indexação na matriz: `grid[x][y]`.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "robot_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Comprimento máximo de um caminho em células (grade 16x16 = 256 células). */
#define MAZE_MAX_PATH_LEN   (MAZE_MAX_SIZE * MAZE_MAX_SIZE)

/**
 * @brief Direções cardeais absolutas no referencial global do labirinto.
 */
typedef enum {
    DIR_NORTH = 0, /**< +Y global (ângulo +pi/2 rad) */
    DIR_EAST  = 1, /**< +X global (ângulo 0 rad) */
    DIR_SOUTH = 2, /**< -Y global (ângulo -pi/2 rad) */
    DIR_WEST  = 3  /**< -X global (ângulo pi rad) */
} maze_dir_t;

/** @name Máscaras de bits para presença/conhecimento de paredes por célula */
/** @{ */
#define WALL_N      (1U << DIR_NORTH)
#define WALL_E      (1U << DIR_EAST)
#define WALL_S      (1U << DIR_SOUTH)
#define WALL_W      (1U << DIR_WEST)
#define WALL_ALL    (WALL_N | WALL_E | WALL_S | WALL_W)
/** @} */

/** @name Bits de estado estrutural e semântico em `maze_cell_t::flags` */
/** @{ */
#define CELL_FLAG_GOAL          (1U << 0) /**< Célula pertence à zona alvo (chegada) */
#define CELL_FLAG_START         (1U << 1) /**< Célula inicial da largada */
#define CELL_FLAG_DEAD_END      (1U << 2) /**< Beco sem saída podado pelo Flood Fill */
#define CELL_FLAG_DIM_ANOMALY   (1U << 3) /**< Vão livre ou passo fora da tolerância nominal */
/** @} */

/**
 * @brief Lateralidade (handedness) detectada na saída ou contorno do labirinto.
 * @details Útil no desempate de simetrias e heurísticas de exploração no X TUR.
 */
typedef enum {
    HANDEDNESS_UNKNOWN = 0, /**< Ainda não identificada */
    HANDEDNESS_RIGHT   = 1, /**< Preferência ou saída inicial pela direita */
    HANDEDNESS_LEFT    = 2  /**< Preferência ou saída inicial pela esquerda */
} maze_handedness_t;

/**
 * @brief Modo de posicionamento do objetivo (goal) conforme variante da prova.
 */
typedef enum {
    GOAL_MODE_CENTER          = 0, /**< Meta no centro do labirinto (2x2 ou 1x1 conforme paridade) */
    GOAL_MODE_OPPOSITE_CORNER = 1, /**< Meta no canto diagonalmente oposto ao início */
    GOAL_MODE_AUTO_2X2        = 2  /**< Descoberta autônoma de sala aberta 2x2 em qualquer posição (X TUR) */
} maze_goal_mode_t;

/**
 * @brief Representação híbrida (topologia Bayesiana + geometria local + limites dinâmicos)
 *        de uma célula individual do labirinto.
 */
typedef struct {
    /* --- Topologia Bayesiana --- */
    float wall_logodds[4];  /**< Log-odds das paredes [N, E, S, W]: >0 parede, <0 livre, 0 desconhecido */
    uint8_t walls_mask;     /**< Máscara consolidada de paredes (bits `WALL_N/E/S/W`) */
    uint8_t known_mask;     /**< Máscara de arestas já observadas com confiança (`WALL_N/E/S/W`) */
    uint8_t flags;          /**< Flags semânticas (`CELL_FLAG_GOAL`, `START`, `DEAD_END`, `DIM_ANOMALY`) */
    uint16_t visited_count; /**< Número de visitas confirmadas ao centro desta célula */

    /* --- Geometria real medida (compensação de tolerância construtiva até 30 mm) --- */
    float center_x_mm;      /**< Coordenada X real estimada do centro da célula em mm */
    float center_y_mm;      /**< Coordenada Y real estimada do centro da célula em mm */
    float width_x_mm;       /**< Largura passo-a-passo medida ao longo de X em mm */
    float length_y_mm;      /**< Comprimento passo-a-passo medido ao longo de Y em mm */
    float free_gap_x_mm;    /**< Vão livre útil estimado no eixo X em mm */
    float free_gap_y_mm;    /**< Vão livre útil estimado no eixo Y em mm */

    /* --- Parâmetros dinâmicos locais --- */
    float max_safe_v_mm_s;  /**< Teto local de velocidade segura considerando `free_gap` e anomalias */
    float ir_ref_left_mm;   /**< Distância lateral esquerda esperada/observada para alinhamento rápido */
    float ir_ref_right_mm;  /**< Distância lateral direita esperada/observada para alinhamento rápido */
} maze_cell_t;

/**
 * @brief Estado completo e centralizado do mapa do labirinto.
 *
 * @note Mantido estaticamente em BSS dentro do `mm_topic_bus` e acessado via
 *       mutex (`topic_bus_maze_acquire_read` / `topic_bus_maze_acquire_write`)
 *       para evitar cópias de múltiplos kilobytes em filas FreeRTOS.
 * @note O campo `crc32` DEVE ser o último membro para compatibilidade com a
 *       persistência em NVS via `offsetof(maze_map_t, crc32)`.
 */
typedef struct {
    uint8_t size;                                   /**< Dimensão ativa do labirinto (ex.: 6, 8 ou 16) */
    maze_goal_mode_t goal_mode;                     /**< Regra de objetivo da rodada */
    maze_handedness_t handedness;                   /**< Lateralidade inferida na exploração */
    uint8_t start_x;                                /**< Coordenada X da célula de largada */
    uint8_t start_y;                                /**< Coordenada Y da célula de largada */
    uint8_t goal_cells[4][2];                       /**< Lista de pares [x, y] da zona objetivo (até 4 células) */
    uint8_t goal_count;                             /**< Quantidade de células válidas em `goal_cells` (1..4) */
    bool goal_confirmed;                            /**< `true` após confirmação física do objetivo na exploração */
    bool fast_run_ready;                            /**< `true` quando o caminho conhecido iguala o ótimo (`t_known == t_opt`) */
    maze_cell_t grid[MAZE_MAX_SIZE][MAZE_MAX_SIZE]; /**< Matriz completa indexada como `grid[x][y]` */
    uint32_t crc32;                                 /**< CRC-32 little-endian para validação em NVS */
} maze_map_t;

/**
 * @brief Trajetória discreta gerada pelo planejador (Flood Fill / Dijkstra por custo temporal).
 */
typedef struct {
    uint16_t length;                       /**< Número de células válidas na sequência (`0..MAZE_MAX_PATH_LEN`) */
    uint8_t cells[MAZE_MAX_PATH_LEN][2];   /**< Sequência ordenada de coordenadas `[x, y]` */
    maze_dir_t dirs[MAZE_MAX_PATH_LEN];    /**< Direção cardeal de transição de `cells[i]` para `cells[i+1]` */
    uint32_t t_known_ms;                   /**< Tempo estimado considerando apenas arestas conhecidas (ms) */
    uint32_t t_opt_ms;                     /**< Tempo estimado otimista considerando não-exploradas abertas (ms) */
} maze_path_t;

#ifdef __cplusplus
}
#endif
