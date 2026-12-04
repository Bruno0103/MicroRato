/**
 * @file maze_solver.c
 * @brief Implementação de Flood Fill (fila circular 256), Dijkstra/A* em 1024 estados
 *        `(x, y, dir)` com min-heap binário estático e prova de otimalidade Fast Run.
 */

#include "maze_solver.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

/* ============================================================================
 * Constantes do Grafo e Modelo Físico de Custos (ms)
 * ========================================================================== */

#define SOLVER_CELL_COUNT       (MAZE_MAX_SIZE * MAZE_MAX_SIZE)        /* 256 células */
#define SOLVER_STATE_COUNT      (SOLVER_CELL_COUNT * 4U)               /* 1024 estados (x,y,dir) */
#define SOLVER_INVALID_STATE    0xFFFFU
#define SOLVER_INF_DIST         0xFFFFU
#define SOLVER_INF_COST_MS      1.0e9f

/** @brief Frações de velocidade para progressão de aceleração em retas consecutivas (`c1 > c2 > c_cruise`). */
#define SOLVER_STRAIGHT_F1      0.55f
#define SOLVER_STRAIGHT_F2      0.78f
#define SOLVER_STRAIGHT_F3      1.00f

/** @brief Overhead temporal (ms) de desaceleração pré-curva + pivô suave S-curve 90° (+60 ms settle) e 180° (2x90°). */
#define SOLVER_TURN90_OVERHEAD_MS   680.0f
#define SOLVER_UTURN180_PENALTY_MS  1400.0f

/** @brief Custo mínimo admissível por passo Manhattan (ms) calculado dinamicamente para heurística A*.
 *  @note  Como toda trajetória utiliza apenas retas ortogonais e pivôs de 90° (zero diagonais),
 *         o passo mínimo físico é `(180 - MAZE_CONSTRUCT_TOL_MM = 175 mm) / FAST_V_MAX_MM_S`,
 *         multiplicado por `0,95` para garantir admissibilidade rigorosa do A*. */
#define SOLVER_MIN_STEP_LEN_MM      (MAZE_CELL_SIZE_MM - MAZE_CONSTRUCT_TOL_MM)
#define SOLVER_A_STAR_MIN_STEP_MS   (0.95f * ((1000.0f * SOLVER_MIN_STEP_LEN_MM) / FAST_V_MAX_MM_S))

/* ============================================================================
 * Buffers Estáticos em PSRAM (.ext_ram.bss) Protegidos por Mutex em DRAM
 * ========================================================================== */

/* Primitivas de sincronização e escalares críticos permanecem na DRAM interna. */
static portMUX_TYPE s_solver_init_mux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_solver_mutex = NULL;
static StaticSemaphore_t s_solver_mutex_buf;

/* Buffers pesados de planejamento no Core 0 (não acessados por ISR nem DMA) são
 * alocados na PSRAM via EXT_RAM_BSS_ATTR, economizando ~22,5 KB de DRAM estática. */
static EXT_RAM_BSS_ATTR uint16_t s_ff_dist[MAZE_MAX_SIZE][MAZE_MAX_SIZE];
static EXT_RAM_BSS_ATTR uint16_t s_ff_dist_aux[MAZE_MAX_SIZE][MAZE_MAX_SIZE];
static EXT_RAM_BSS_ATTR uint8_t s_ff_queue[SOLVER_CELL_COUNT][2];
static EXT_RAM_BSS_ATTR uint8_t s_unvis_seeds[SOLVER_CELL_COUNT][2];

/* Buffers estáticos do Dijkstra/A* em 1024 estados (x, y, dir) */
typedef struct {
    float f_ms;
    uint16_t state;
} solver_heap_node_t;

static EXT_RAM_BSS_ATTR solver_heap_node_t s_heap[SOLVER_STATE_COUNT];
static uint16_t s_heap_size = 0U;
static EXT_RAM_BSS_ATTR uint16_t s_heap_pos[SOLVER_STATE_COUNT];
static EXT_RAM_BSS_ATTR float s_g_cost[SOLVER_STATE_COUNT];
static EXT_RAM_BSS_ATTR uint16_t s_parent_state[SOLVER_STATE_COUNT];
static EXT_RAM_BSS_ATTR uint8_t s_closed[SOLVER_STATE_COUNT];
static EXT_RAM_BSS_ATTR uint16_t s_rev_states[MAZE_MAX_PATH_LEN];

/* Buffers estáticos temporários para `solver_check_optimality` (evita `maze_path_t` na stack!) */
static EXT_RAM_BSS_ATTR maze_path_t s_opt_path_buf;
static EXT_RAM_BSS_ATTR maze_path_t s_known_path_buf;

/* ============================================================================
 * Helpers de Sincronização, Direções e Topologia
 * ========================================================================== */

static esp_err_t prv_acquire_solver_lock(void)
{
    if (s_solver_mutex == NULL) {
        portENTER_CRITICAL(&s_solver_init_mux);
        if (s_solver_mutex == NULL) {
            s_solver_mutex = xSemaphoreCreateMutexStatic(&s_solver_mutex_buf);
        }
        portEXIT_CRITICAL(&s_solver_init_mux);
        if (s_solver_mutex == NULL) {
            return ESP_ERR_INVALID_STATE;
        }
    }

    if (xSemaphoreTake(s_solver_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

static inline void prv_release_solver_lock(void)
{
    if (s_solver_mutex != NULL) {
        (void)xSemaphoreGive(s_solver_mutex);
    }
}

static inline int8_t prv_dx(maze_dir_t d)
{
    static const int8_t k_dx[4] = { 0, 1, 0, -1 };
    return k_dx[(uint8_t)d & 0x03U];
}

static inline int8_t prv_dy(maze_dir_t d)
{
    static const int8_t k_dy[4] = { 1, 0, -1, 0 };
    return k_dy[(uint8_t)d & 0x03U];
}

static inline uint16_t prv_encode_state(uint8_t x, uint8_t y, maze_dir_t dir)
{
    return (uint16_t)((((uint16_t)x * MAZE_MAX_SIZE + (uint16_t)y) << 2U) | ((uint16_t)dir & 0x03U));
}

static inline void prv_decode_state(uint16_t state, uint8_t *x, uint8_t *y, maze_dir_t *dir)
{
    *dir = (maze_dir_t)(state & 0x03U);
    const uint16_t cell = state >> 2U;
    *x = (uint8_t)(cell / MAZE_MAX_SIZE);
    *y = (uint8_t)(cell % MAZE_MAX_SIZE);
}

/**
 * @brief Verifica se a aresta `(x, y, dir)` está aberta para travessia segundo o modo.
 * @param optimistic `true` aceita arestas desconhecidas; `false` exige confirmação livre.
 */
static bool prv_can_traverse(const maze_map_t *map, uint8_t x, uint8_t y,
                             maze_dir_t dir, bool optimistic,
                             uint8_t *out_nx, uint8_t *out_ny)
{
    const int16_t nx = (int16_t)x + prv_dx(dir);
    const int16_t ny = (int16_t)y + prv_dy(dir);
    if ((nx < 0) || (nx >= (int16_t)map->size) || (ny < 0) || (ny >= (int16_t)map->size)) {
        return false;
    }

    const uint8_t bit = (uint8_t)(1U << (uint8_t)dir);
    const maze_cell_t *c = &map->grid[x][y];
    const bool known = (c->known_mask & bit) != 0U;
    const bool wall = (c->walls_mask & bit) != 0U;

    /* Também consulta a face espelhada do vizinho por segurança contra estados transitórios */
    const uint8_t opp_bit = (uint8_t)(1U << (((uint8_t)dir + 2U) & 0x03U));
    const maze_cell_t *nb = &map->grid[nx][ny];
    const bool nb_known = (nb->known_mask & opp_bit) != 0U;
    const bool nb_wall = (nb->walls_mask & opp_bit) != 0U;

    if (optimistic) {
        if ((known && wall) || (nb_known && nb_wall)) {
            return false;
        }
    } else {
        if (!known || wall || (nb_known && nb_wall)) {
            return false;
        }
    }

    if (out_nx != NULL) {
        *out_nx = (uint8_t)nx;
    }
    if (out_ny != NULL) {
        *out_ny = (uint8_t)ny;
    }
    return true;
}

/* ============================================================================
 * Implementação Flood Fill (Fila Circular Estática 256)
 * ========================================================================== */

/**
 * @brief Preenche matriz de distâncias `dist_grid[16][16]` via BFS com fila circular de 256 posições.
 */
static void prv_compute_flood_field(const maze_map_t *map,
                                    const uint8_t seeds[][2], uint16_t seed_count,
                                    uint16_t dist_grid[MAZE_MAX_SIZE][MAZE_MAX_SIZE])
{
    const uint8_t sz = map->size;
    for (uint8_t x = 0U; x < sz; x++) {
        for (uint8_t y = 0U; y < sz; y++) {
            dist_grid[x][y] = SOLVER_INF_DIST;
        }
    }

    uint16_t head = 0U;
    uint16_t tail = 0U;
    uint16_t count = 0U;

    for (uint16_t i = 0U; i < seed_count; i++) {
        const uint8_t sx = seeds[i][0];
        const uint8_t sy = seeds[i][1];
        if ((sx < sz) && (sy < sz) && (dist_grid[sx][sy] == SOLVER_INF_DIST)) {
            dist_grid[sx][sy] = 0U;
            s_ff_queue[tail][0] = sx;
            s_ff_queue[tail][1] = sy;
            tail = (uint16_t)((tail + 1U) % SOLVER_CELL_COUNT);
            count++;
        }
    }

    while (count > 0U) {
        const uint8_t cx = s_ff_queue[head][0];
        const uint8_t cy = s_ff_queue[head][1];
        head = (uint16_t)((head + 1U) % SOLVER_CELL_COUNT);
        count--;

        const uint16_t next_d = (uint16_t)(dist_grid[cx][cy] + 1U);
        for (uint8_t d = 0U; d < 4U; d++) {
            uint8_t nx = 0U;
            uint8_t ny = 0U;
            if (!prv_can_traverse(map, cx, cy, (maze_dir_t)d, true, &nx, &ny)) {
                continue;
            }
            if (dist_grid[nx][ny] > next_d) {
                dist_grid[nx][ny] = next_d;
                s_ff_queue[tail][0] = nx;
                s_ff_queue[tail][1] = ny;
                tail = (uint16_t)((tail + 1U) % SOLVER_CELL_COUNT);
                count++;
            }
        }
    }
}

/**
 * @brief Calcula pontuação de desempate entre vizinhos de Flood Fill (menor = melhor).
 *
 * @details
 * Prioridades:
 * 1. Manter `cur_dir` (`rank 0` vs `rank 1`);
 * 2. Célula ainda não visitada (`visited_count == 0` -> `rank 0` vs `1`);
 * 3. Curva de 90° (`rank 0`) antes de meia-volta de 180° (`rank 1`);
 * 4. Desempate lateral conforme `handedness` (`HANDEDNESS_LEFT` prioriza esquerda).
 */
static uint16_t prv_flood_tiebreak_score(const maze_map_t *map,
                                         uint8_t nx, uint8_t ny,
                                         maze_dir_t cur_dir, maze_dir_t cand_dir)
{
    const uint8_t keep_dir_pen = (cand_dir == cur_dir) ? 0U : 1U;
    const uint8_t visited_pen = (map->grid[nx][ny].visited_count == 0U) ? 0U : 1U;
    const maze_dir_t rev_dir = (maze_dir_t)(((uint8_t)cur_dir + 2U) & 0x03U);
    const uint8_t uturn_pen = (cand_dir == rev_dir) ? 1U : 0U;

    uint8_t hand_pen = 1U;
    const maze_dir_t left_dir = (maze_dir_t)(((uint8_t)cur_dir + 3U) & 0x03U);
    const maze_dir_t right_dir = (maze_dir_t)(((uint8_t)cur_dir + 1U) & 0x03U);
    if (map->handedness == HANDEDNESS_LEFT) {
        hand_pen = (cand_dir == left_dir) ? 0U : ((cand_dir == right_dir) ? 1U : 2U);
    } else {
        hand_pen = (cand_dir == right_dir) ? 0U : ((cand_dir == left_dir) ? 1U : 2U);
    }

    return (uint16_t)((keep_dir_pen << 4U) | (visited_pen << 3U) | (uturn_pen << 2U) | hand_pen);
}

/**
 * @brief Escolhe melhor vizinho de menor distância no campo `dist_grid` já calculado.
 */
static esp_err_t prv_pick_flood_neighbor(const maze_map_t *map,
                                         const uint16_t dist_grid[MAZE_MAX_SIZE][MAZE_MAX_SIZE],
                                         uint8_t cur_x, uint8_t cur_y, maze_dir_t cur_dir,
                                         uint8_t *out_next_x, uint8_t *out_next_y,
                                         maze_dir_t *out_next_dir)
{
    if (dist_grid[cur_x][cur_y] == SOLVER_INF_DIST) {
        return ESP_ERR_NOT_FOUND;
    }

    /* Já está sobre uma célula semente (distância 0) */
    if (dist_grid[cur_x][cur_y] == 0U) {
        *out_next_x = cur_x;
        *out_next_y = cur_y;
        *out_next_dir = cur_dir;
        return ESP_OK;
    }

    uint16_t best_dist = SOLVER_INF_DIST;
    uint16_t best_score = 0xFFFFU;
    uint8_t best_x = cur_x;
    uint8_t best_y = cur_y;
    maze_dir_t best_dir = cur_dir;
    bool found = false;

    for (uint8_t d = 0U; d < 4U; d++) {
        uint8_t nx = 0U;
        uint8_t ny = 0U;
        const maze_dir_t dir = (maze_dir_t)d;
        if (!prv_can_traverse(map, cur_x, cur_y, dir, true, &nx, &ny)) {
            continue;
        }
        const uint16_t nd = dist_grid[nx][ny];
        if (nd == SOLVER_INF_DIST) {
            continue;
        }
        const uint16_t score = prv_flood_tiebreak_score(map, nx, ny, cur_dir, dir);
        if (!found || (nd < best_dist) || ((nd == best_dist) && (score < best_score))) {
            found = true;
            best_dist = nd;
            best_score = score;
            best_x = nx;
            best_y = ny;
            best_dir = dir;
        }
    }

    if (!found) {
        return ESP_ERR_NOT_FOUND;
    }

    *out_next_x = best_x;
    *out_next_y = best_y;
    *out_next_dir = best_dir;
    return ESP_OK;
}

static esp_err_t prv_validate_ff_args(const maze_map_t *map, uint8_t cur_x, uint8_t cur_y,
                                      maze_dir_t cur_dir, const uint8_t *out_x,
                                      const uint8_t *out_y, const maze_dir_t *out_d)
{
    if ((map == NULL) || (out_x == NULL) || (out_y == NULL) || (out_d == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }
    if ((map->size < 2U) || (map->size > MAZE_MAX_SIZE) ||
        (cur_x >= map->size) || (cur_y >= map->size) || ((uint8_t)cur_dir >= 4U)) {
        return ESP_ERR_INVALID_ARG;
    }
    return ESP_OK;
}

esp_err_t solver_flood_fill(const maze_map_t *map,
                            uint8_t cur_x, uint8_t cur_y, maze_dir_t cur_dir,
                            bool to_goal,
                            uint8_t *out_next_x, uint8_t *out_next_y,
                            maze_dir_t *out_next_dir)
{
    esp_err_t err = prv_validate_ff_args(map, cur_x, cur_y, cur_dir,
                                         out_next_x, out_next_y, out_next_dir);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t start_seed[1][2] = { { map->start_x, map->start_y } };
    const uint8_t (*seeds)[2] = to_goal ? map->goal_cells : start_seed;
    const uint8_t seed_cnt = to_goal ? map->goal_count : 1U;
    if (seed_cnt == 0U) {
        return ESP_ERR_INVALID_STATE;
    }

    err = prv_acquire_solver_lock();
    if (err != ESP_OK) {
        return err;
    }

    prv_compute_flood_field(map, seeds, seed_cnt, s_ff_dist);
    err = prv_pick_flood_neighbor(map, s_ff_dist, cur_x, cur_y, cur_dir,
                                  out_next_x, out_next_y, out_next_dir);

    prv_release_solver_lock();
    return err;
}

esp_err_t solver_flood_fill_to_target(const maze_map_t *map,
                                      uint8_t cur_x, uint8_t cur_y, maze_dir_t cur_dir,
                                      uint8_t target_x, uint8_t target_y,
                                      uint8_t *out_next_x, uint8_t *out_next_y,
                                      maze_dir_t *out_next_dir)
{
    esp_err_t err = prv_validate_ff_args(map, cur_x, cur_y, cur_dir,
                                         out_next_x, out_next_y, out_next_dir);
    if (err != ESP_OK) {
        return err;
    }
    if ((target_x >= map->size) || (target_y >= map->size)) {
        return ESP_ERR_INVALID_ARG;
    }

    err = prv_acquire_solver_lock();
    if (err != ESP_OK) {
        return err;
    }

    const uint8_t seed[1][2] = { { target_x, target_y } };
    prv_compute_flood_field(map, seed, 1U, s_ff_dist);
    err = prv_pick_flood_neighbor(map, s_ff_dist, cur_x, cur_y, cur_dir,
                                  out_next_x, out_next_y, out_next_dir);

    prv_release_solver_lock();
    return err;
}

esp_err_t solver_flood_fill_nearest_unvisited(const maze_map_t *map,
                                              uint8_t cur_x, uint8_t cur_y,
                                              maze_dir_t cur_dir,
                                              uint8_t *out_next_x, uint8_t *out_next_y,
                                              maze_dir_t *out_next_dir)
{
    esp_err_t err = prv_validate_ff_args(map, cur_x, cur_y, cur_dir,
                                         out_next_x, out_next_y, out_next_dir);
    if (err != ESP_OK) {
        return err;
    }

    err = prv_acquire_solver_lock();
    if (err != ESP_OK) {
        return err;
    }

    /* Coleta em PSRAM todas as células não visitadas fora de becos fechados como sementes 0 */
    uint16_t seed_count = 0U;
    for (uint8_t x = 0U; x < map->size; x++) {
        for (uint8_t y = 0U; y < map->size; y++) {
            const maze_cell_t *c = &map->grid[x][y];
            if ((c->visited_count == 0U) && ((c->flags & CELL_FLAG_DEAD_END) == 0U)) {
                s_unvis_seeds[seed_count][0] = x;
                s_unvis_seeds[seed_count][1] = y;
                seed_count++;
            }
        }
    }

    if (seed_count == 0U) {
        prv_release_solver_lock();
        return ESP_ERR_NOT_FOUND;
    }

    prv_compute_flood_field(map, (const uint8_t (*)[2])s_unvis_seeds, seed_count, s_ff_dist);
    err = prv_pick_flood_neighbor(map, s_ff_dist, cur_x, cur_y, cur_dir,
                                  out_next_x, out_next_y, out_next_dir);

    prv_release_solver_lock();
    return err;
}

/* ============================================================================
 * Min-Heap Binário Estático (1024 estados) e Modelo de Custos Dijkstra/A*
 * ========================================================================== */

static void prv_heap_swap(uint16_t a, uint16_t b)
{
    const solver_heap_node_t tmp = s_heap[a];
    s_heap[a] = s_heap[b];
    s_heap[b] = tmp;
    s_heap_pos[s_heap[a].state] = a;
    s_heap_pos[s_heap[b].state] = b;
}

static void prv_heap_sift_up(uint16_t idx)
{
    while (idx > 0U) {
        const uint16_t parent = (uint16_t)((idx - 1U) >> 1U);
        if (s_heap[parent].f_ms <= s_heap[idx].f_ms) {
            break;
        }
        prv_heap_swap(parent, idx);
        idx = parent;
    }
}

static void prv_heap_sift_down(uint16_t idx)
{
    for (;;) {
        const uint16_t left = (uint16_t)((idx << 1U) + 1U);
        const uint16_t right = (uint16_t)(left + 1U);
        uint16_t smallest = idx;

        if ((left < s_heap_size) && (s_heap[left].f_ms < s_heap[smallest].f_ms)) {
            smallest = left;
        }
        if ((right < s_heap_size) && (s_heap[right].f_ms < s_heap[smallest].f_ms)) {
            smallest = right;
        }
        if (smallest == idx) {
            break;
        }
        prv_heap_swap(idx, smallest);
        idx = smallest;
    }
}

static void prv_heap_push_or_decrease(uint16_t state, float f_ms)
{
    uint16_t pos = s_heap_pos[state];
    if (pos == SOLVER_INVALID_STATE) {
        pos = s_heap_size++;
        s_heap[pos].state = state;
        s_heap[pos].f_ms = f_ms;
        s_heap_pos[state] = pos;
        prv_heap_sift_up(pos);
    } else if (f_ms < s_heap[pos].f_ms) {
        s_heap[pos].f_ms = f_ms;
        prv_heap_sift_up(pos);
    }
}

static uint16_t prv_heap_pop(void)
{
    const uint16_t top_state = s_heap[0U].state;
    s_heap_pos[top_state] = SOLVER_INVALID_STATE;
    s_heap_size--;
    if (s_heap_size > 0U) {
        s_heap[0U] = s_heap[s_heap_size];
        s_heap_pos[s_heap[0U].state] = 0U;
        prv_heap_sift_down(0U);
    }
    return top_state;
}

/** @brief Heurística A* admissível baseada na menor distância Manhattan até os alvos. */
static float prv_heuristic_ms(uint8_t x, uint8_t y,
                              const uint8_t targets[][2], uint8_t target_count)
{
    uint16_t min_manh = 0xFFFFU;
    for (uint8_t i = 0U; i < target_count; i++) {
        const uint16_t dx = (uint16_t)abs((int)x - (int)targets[i][0]);
        const uint16_t dy = (uint16_t)abs((int)y - (int)targets[i][1]);
        const uint16_t d = (uint16_t)(dx + dy);
        if (d < min_manh) {
            min_manh = d;
        }
    }
    return (float)min_manh * SOLVER_A_STAR_MIN_STEP_MS;
}

/**
 * @brief Calcula o custo físico em milissegundos da transição ortogonal `(x, y, cur_dir) -> (nx, ny, next_dir)`.
 *
 * @details
 * Considera:
 * - Comprimentos reais `width_x_mm` / `length_y_mm` e `max_safe_v_mm_s`;
 * - Aceleração progressiva em retas consecutivas (`c1 > c2 > c_cruise`) lendo a
 *   sequência de ancestrais em `s_parent_state`;
 * - Curvas por pivô estrito de 90° no próprio eixo (`SOLVER_TURN90_OVERHEAD_MS`);
 * - Meia-volta de 180° via dois pivôs consecutivos de 90° (`SOLVER_UTURN180_PENALTY_MS`).
 */
static float prv_edge_cost_ms(const maze_map_t *map,
                              uint16_t u_state,
                              uint8_t x, uint8_t y, maze_dir_t cur_dir,
                              uint8_t nx, uint8_t ny, maze_dir_t next_dir)
{
    const maze_cell_t *ca = &map->grid[x][y];
    const maze_cell_t *cb = &map->grid[nx][ny];

    const bool along_x = (next_dir == DIR_EAST) || (next_dir == DIR_WEST);
    const float step_a = along_x ? ca->width_x_mm : ca->length_y_mm;
    const float step_b = along_x ? cb->width_x_mm : cb->length_y_mm;
    const float step_mm = 0.5f * (step_a + step_b);

    const float v_cap = fminf(FAST_V_MAX_MM_S, fminf(ca->max_safe_v_mm_s, cb->max_safe_v_mm_s));
    const uint8_t turn_delta = (uint8_t)(((uint8_t)next_dir - (uint8_t)cur_dir) & 0x03U);

    if (turn_delta == 0U) {
        /* Passo em linha reta: conta quantas retas consecutivas antecederam `u_state` */
        uint8_t streak = 0U;
        uint16_t p = s_parent_state[u_state];
        while ((p != SOLVER_INVALID_STATE) && (streak < 2U)) {
            const maze_dir_t p_dir = (maze_dir_t)(p & 0x03U);
            if (p_dir != cur_dir) {
                break;
            }
            streak++;
            p = s_parent_state[p];
        }

        float factor = SOLVER_STRAIGHT_F1;
        if (streak == 1U) {
            factor = SOLVER_STRAIGHT_F2;
        } else if (streak >= 2U) {
            factor = SOLVER_STRAIGHT_F3;
        }

        const float v_eff = fmaxf(120.0f, fminf(v_cap, FAST_V_MAX_MM_S * factor));
        return (1000.0f * step_mm) / v_eff;
    }

    if (turn_delta == 2U) {
        /* Meia-volta de 180° via dois pivôs estritos de 90° no próprio eixo */
        return SOLVER_UTURN180_PENALTY_MS + ((1000.0f * step_mm) / fmaxf(120.0f, v_cap * 0.8f));
    }

    /* Curva por pivô estrito de 90° no próprio eixo (zero arcos, minimiza erros de orientação) */
    const float v_after_pivot = fmaxf(120.0f, fminf(v_cap, FAST_V_MAX_MM_S * SOLVER_STRAIGHT_F1));
    return SOLVER_TURN90_OVERHEAD_MS + ((1000.0f * step_mm) / v_after_pivot);
}

/**
 * @brief Núcleo interno do Dijkstra/A* (deve ser chamado com `s_solver_mutex` adquirido).
 */
static esp_err_t prv_dijkstra_unlocked(const maze_map_t *map,
                                       uint8_t start_x, uint8_t start_y,
                                       maze_dir_t start_dir,
                                       const uint8_t targets[][2],
                                       uint8_t target_count,
                                       bool optimistic_unknown_open,
                                       maze_path_t *out_path)
{
    memset(out_path, 0, sizeof(*out_path));
    out_path->t_known_ms = UINT32_MAX;
    out_path->t_opt_ms = UINT32_MAX;

    /* Verifica se a origem já é uma célula alvo */
    for (uint8_t i = 0U; i < target_count; i++) {
        if ((start_x == targets[i][0]) && (start_y == targets[i][1])) {
            out_path->length = 1U;
            out_path->cells[0][0] = start_x;
            out_path->cells[0][1] = start_y;
            out_path->dirs[0] = start_dir;
            if (optimistic_unknown_open) {
                out_path->t_opt_ms = 0U;
            } else {
                out_path->t_known_ms = 0U;
            }
            return ESP_OK;
        }
    }

    for (uint16_t s = 0U; s < SOLVER_STATE_COUNT; s++) {
        s_g_cost[s] = SOLVER_INF_COST_MS;
        s_parent_state[s] = SOLVER_INVALID_STATE;
        s_heap_pos[s] = SOLVER_INVALID_STATE;
        s_closed[s] = 0U;
    }
    s_heap_size = 0U;

    const uint16_t start_state = prv_encode_state(start_x, start_y, start_dir);
    s_g_cost[start_state] = 0.0f;
    prv_heap_push_or_decrease(start_state, prv_heuristic_ms(start_x, start_y, targets, target_count));

    uint16_t goal_state = SOLVER_INVALID_STATE;

    while (s_heap_size > 0U) {
        const uint16_t u = prv_heap_pop();
        if (s_closed[u] != 0U) {
            continue;
        }
        s_closed[u] = 1U;

        uint8_t ux = 0U;
        uint8_t uy = 0U;
        maze_dir_t udir = DIR_NORTH;
        prv_decode_state(u, &ux, &uy, &udir);

        bool is_target = false;
        for (uint8_t i = 0U; i < target_count; i++) {
            if ((ux == targets[i][0]) && (uy == targets[i][1])) {
                is_target = true;
                break;
            }
        }
        if (is_target) {
            goal_state = u;
            break;
        }

        const float g_u = s_g_cost[u];
        for (uint8_t d = 0U; d < 4U; d++) {
            uint8_t nx = 0U;
            uint8_t ny = 0U;
            const maze_dir_t ndir = (maze_dir_t)d;
            if (!prv_can_traverse(map, ux, uy, ndir, optimistic_unknown_open, &nx, &ny)) {
                continue;
            }

            const uint16_t v = prv_encode_state(nx, ny, ndir);
            if (s_closed[v] != 0U) {
                continue;
            }

            const float step_ms = prv_edge_cost_ms(map, u, ux, uy, udir, nx, ny, ndir);
            const float cand_g = g_u + step_ms;
            if (cand_g < s_g_cost[v]) {
                s_g_cost[v] = cand_g;
                s_parent_state[v] = u;
                const float f_v = cand_g + prv_heuristic_ms(nx, ny, targets, target_count);
                prv_heap_push_or_decrease(v, f_v);
            }
        }
    }

    if (goal_state == SOLVER_INVALID_STATE) {
        return ESP_ERR_NOT_FOUND;
    }

    /* Reconstrói trajetória do estado final até a origem sem exceder MAZE_MAX_PATH_LEN */
    uint16_t rev_len = 0U;
    uint16_t cur = goal_state;
    while ((cur != SOLVER_INVALID_STATE) && (rev_len < MAZE_MAX_PATH_LEN)) {
        s_rev_states[rev_len++] = cur;
        cur = s_parent_state[cur];
    }

    if (cur != SOLVER_INVALID_STATE) {
        return ESP_ERR_NO_MEM;
    }

    out_path->length = rev_len;
    for (uint16_t i = 0U; i < rev_len; i++) {
        uint8_t cx = 0U;
        uint8_t cy = 0U;
        maze_dir_t cdir = DIR_NORTH;
        prv_decode_state(s_rev_states[rev_len - 1U - i], &cx, &cy, &cdir);
        out_path->cells[i][0] = cx;
        out_path->cells[i][1] = cy;
    }

    /* `dirs[i]` representa a direção de transição de `cells[i]` para `cells[i + 1]` */
    for (uint16_t i = 0U; (i + 1U) < rev_len; i++) {
        uint8_t dummy_x = 0U;
        uint8_t dummy_y = 0U;
        maze_dir_t step_dir = DIR_NORTH;
        prv_decode_state(s_rev_states[rev_len - 2U - i], &dummy_x, &dummy_y, &step_dir);
        out_path->dirs[i] = step_dir;
    }
    if (rev_len >= 2U) {
        out_path->dirs[rev_len - 1U] = out_path->dirs[rev_len - 2U];
    } else {
        out_path->dirs[0U] = start_dir;
    }

    const uint32_t total_ms = (uint32_t)(s_g_cost[goal_state] + 0.5f);
    if (optimistic_unknown_open) {
        out_path->t_opt_ms = total_ms;
    } else {
        out_path->t_known_ms = total_ms;
    }
    return ESP_OK;
}

esp_err_t solver_dijkstra_weighted(const maze_map_t *map,
                                   uint8_t start_x, uint8_t start_y,
                                   maze_dir_t start_dir,
                                   const uint8_t targets[][2],
                                   uint8_t target_count,
                                   bool optimistic_unknown_open,
                                   maze_path_t *out_path)
{
    if ((map == NULL) || (targets == NULL) || (out_path == NULL) || (target_count == 0U)) {
        return ESP_ERR_INVALID_ARG;
    }
    if ((map->size < 2U) || (map->size > MAZE_MAX_SIZE) ||
        (start_x >= map->size) || (start_y >= map->size) || ((uint8_t)start_dir >= 4U)) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = prv_acquire_solver_lock();
    if (err != ESP_OK) {
        return err;
    }

    err = prv_dijkstra_unlocked(map, start_x, start_y, start_dir,
                                targets, target_count, optimistic_unknown_open, out_path);

    prv_release_solver_lock();
    return err;
}

/* ============================================================================
 * Verificação de Otimalidade Global (Fast Run vs Atalho Desconhecido)
 * ========================================================================== */

/**
 * @brief Verifica se todas as transições de `path` já estão confirmadas como livres (`!optimistic`).
 */
static bool prv_path_is_fully_known(const maze_map_t *map, const maze_path_t *path)
{
    if ((map == NULL) || (path == NULL) || (path->length == 0U) || (path->length > MAZE_MAX_PATH_LEN)) {
        return false;
    }
    if (path->length == 1U) {
        return true;
    }
    for (uint16_t i = 0U; (i + 1U) < path->length; i++) {
        const uint8_t cx = path->cells[i][0];
        const uint8_t cy = path->cells[i][1];
        if (!prv_can_traverse(map, cx, cy, path->dirs[i], false, NULL, NULL)) {
            return false;
        }
    }
    return true;
}

/**
 * @brief Localiza a primeira célula/aresta desconhecida ao longo da rota otimista
 *        para direcionar investigação de atalho oculto.
 */
static void prv_find_first_unknown_on_path(const maze_map_t *map, const maze_path_t *opt_path,
                                           uint8_t *out_tx, uint8_t *out_ty)
{
    if ((opt_path == NULL) || (opt_path->length == 0U)) {
        *out_tx = map->start_x;
        *out_ty = map->start_y;
        return;
    }

    /* Prioridade 1: primeira aresta ainda não confirmada (`known_mask`) ao longo do caminho,
     * apontando para a célula de destino dessa transição para forçar varredura. */
    for (uint16_t i = 0U; (i + 1U) < opt_path->length; i++) {
        const uint8_t cx = opt_path->cells[i][0];
        const uint8_t cy = opt_path->cells[i][1];
        const uint8_t bit = (uint8_t)(1U << (uint8_t)opt_path->dirs[i]);
        if ((map->grid[cx][cy].known_mask & bit) == 0U) {
            *out_tx = opt_path->cells[i + 1U][0];
            *out_ty = opt_path->cells[i + 1U][1];
            return;
        }
    }

    /* Prioridade 2: primeira célula ainda não visitada na rota otimista */
    for (uint16_t i = 0U; i < opt_path->length; i++) {
        const uint8_t cx = opt_path->cells[i][0];
        const uint8_t cy = opt_path->cells[i][1];
        if (map->grid[cx][cy].visited_count == 0U) {
            *out_tx = cx;
            *out_ty = cy;
            return;
        }
    }

    /* Fallback: última célula do caminho otimista */
    *out_tx = opt_path->cells[opt_path->length - 1U][0];
    *out_ty = opt_path->cells[opt_path->length - 1U][1];
}

esp_err_t solver_check_optimality(const maze_map_t *map,
                                  uint8_t cur_x, uint8_t cur_y, maze_dir_t cur_dir,
                                  maze_path_t *out_best_known,
                                  uint8_t *out_explore_target_x,
                                  uint8_t *out_explore_target_y,
                                  bool *out_ready_fast_run)
{
    if ((map == NULL) || (out_ready_fast_run == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }
    if ((map->size < 2U) || (map->size > MAZE_MAX_SIZE) ||
        (cur_x >= map->size) || (cur_y >= map->size) ||
        ((uint8_t)cur_dir >= 4U) || (map->goal_count == 0U)) {
        return ESP_ERR_INVALID_ARG;
    }

    *out_ready_fast_run = false;

    esp_err_t err = prv_acquire_solver_lock();
    if (err != ESP_OK) {
        return err;
    }

    maze_path_t *known_dst = (out_best_known != NULL) ? out_best_known : &s_known_path_buf;

    const esp_err_t opt_err = prv_dijkstra_unlocked(map, cur_x, cur_y, cur_dir,
                                                    map->goal_cells, map->goal_count,
                                                    true, &s_opt_path_buf);
    if (opt_err != ESP_OK) {
        memset(known_dst, 0, sizeof(*known_dst));
        known_dst->t_known_ms = UINT32_MAX;
        known_dst->t_opt_ms = UINT32_MAX;
        if (out_explore_target_x != NULL) {
            *out_explore_target_x = cur_x;
        }
        if (out_explore_target_y != NULL) {
            *out_explore_target_y = cur_y;
        }
        prv_release_solver_lock();
        return opt_err;
    }

    const esp_err_t known_err = prv_dijkstra_unlocked(map, cur_x, cur_y, cur_dir,
                                                      map->goal_cells, map->goal_count,
                                                      false, known_dst);
    known_dst->t_opt_ms = s_opt_path_buf.t_opt_ms;

    uint8_t tx = cur_x;
    uint8_t ty = cur_y;
    bool ready = false;

    if (known_err == ESP_OK) {
        /* Critério de otimalidade X TUR: rota conhecida dentro de 2% do ótimo teórico,
         * OU a própria rota otimista já tem 100% de suas arestas confirmadas como livres. */
        if (prv_path_is_fully_known(map, &s_opt_path_buf) ||
            ((float)s_opt_path_buf.t_opt_ms >= 0.98f * (float)known_dst->t_known_ms)) {
            ready = true;
            if (prv_path_is_fully_known(map, &s_opt_path_buf) &&
                (s_opt_path_buf.t_opt_ms <= known_dst->t_known_ms)) {
                const uint32_t t_opt_saved = s_opt_path_buf.t_opt_ms;
                *known_dst = s_opt_path_buf;
                known_dst->t_known_ms = t_opt_saved;
                known_dst->t_opt_ms = t_opt_saved;
            }
            tx = map->start_x;
            ty = map->start_y;
        } else {
            prv_find_first_unknown_on_path(map, &s_opt_path_buf, &tx, &ty);
        }
    } else if (prv_path_is_fully_known(map, &s_opt_path_buf)) {
        const uint32_t t_opt_saved = s_opt_path_buf.t_opt_ms;
        *known_dst = s_opt_path_buf;
        known_dst->t_known_ms = t_opt_saved;
        known_dst->t_opt_ms = t_opt_saved;
        ready = true;
        tx = map->start_x;
        ty = map->start_y;
    } else {
        known_dst->t_known_ms = UINT32_MAX;
        prv_find_first_unknown_on_path(map, &s_opt_path_buf, &tx, &ty);
    }

    *out_ready_fast_run = ready;
    if (out_explore_target_x != NULL) {
        *out_explore_target_x = tx;
    }
    if (out_explore_target_y != NULL) {
        *out_explore_target_y = ty;
    }

    prv_release_solver_lock();
    return ESP_OK;
}

esp_err_t solver_find_nearest_unknown_on_opt_path(const maze_map_t *map,
                                                  uint8_t start_x, uint8_t start_y,
                                                  maze_dir_t start_dir,
                                                  uint8_t robot_x, uint8_t robot_y,
                                                  uint8_t *out_tx, uint8_t *out_ty)
{
    if ((map == NULL) || (out_tx == NULL) || (out_ty == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }
    if ((map->size < 2U) || (map->size > MAZE_MAX_SIZE) ||
        (start_x >= map->size) || (start_y >= map->size) ||
        (robot_x >= map->size) || (robot_y >= map->size) ||
        ((uint8_t)start_dir >= 4U) || (map->goal_count == 0U)) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = prv_acquire_solver_lock();
    if (err != ESP_OK) {
        return err;
    }

    const esp_err_t opt_err = prv_dijkstra_unlocked(map, start_x, start_y, start_dir,
                                                    map->goal_cells, map->goal_count,
                                                    true, &s_opt_path_buf);
    if ((opt_err != ESP_OK) || (s_opt_path_buf.length == 0U)) {
        prv_release_solver_lock();
        return (opt_err != ESP_OK) ? opt_err : ESP_ERR_NOT_FOUND;
    }

    const uint8_t r_seed[1][2] = { { robot_x, robot_y } };
    prv_compute_flood_field(map, r_seed, 1U, s_ff_dist);

    uint16_t best_d = SOLVER_INF_DIST;
    uint8_t best_x = robot_x;
    uint8_t best_y = robot_y;
    bool found = false;

    /* Prioridade 1: ponta desconhecida da rota otimista com menor distância até o robô */
    for (uint16_t i = 0U; (i + 1U) < s_opt_path_buf.length; i++) {
        const uint8_t cx = s_opt_path_buf.cells[i][0];
        const uint8_t cy = s_opt_path_buf.cells[i][1];
        const uint8_t bit = (uint8_t)(1U << (uint8_t)s_opt_path_buf.dirs[i]);
        if ((map->grid[cx][cy].known_mask & bit) != 0U) {
            continue;
        }
        const uint8_t nx = s_opt_path_buf.cells[i + 1U][0];
        const uint8_t ny = s_opt_path_buf.cells[i + 1U][1];

        /* Se o robô já está em (cx, cy), aponta diretamente para (nx, ny) para cruzar e confirmar */
        const uint8_t cand_x = ((cx == robot_x) && (cy == robot_y)) ? nx : cx;
        const uint8_t cand_y = ((cx == robot_x) && (cy == robot_y)) ? ny : cy;
        const uint16_t d = s_ff_dist[cand_x][cand_y];
        if ((d < SOLVER_INF_DIST) && (!found || (d < best_d))) {
            found = true;
            best_d = d;
            best_x = cand_x;
            best_y = cand_y;
        }
    }

    /* Prioridade 2: célula ainda não visitada sobre a rota otimista */
    if (!found) {
        for (uint16_t i = 0U; i < s_opt_path_buf.length; i++) {
            const uint8_t cx = s_opt_path_buf.cells[i][0];
            const uint8_t cy = s_opt_path_buf.cells[i][1];
            if (map->grid[cx][cy].visited_count == 0U) {
                const uint16_t d = s_ff_dist[cx][cy];
                if ((d < SOLVER_INF_DIST) && (!found || (d < best_d))) {
                    found = true;
                    best_d = d;
                    best_x = cx;
                    best_y = cy;
                }
            }
        }
    }

    if (!found) {
        prv_find_first_unknown_on_path(map, &s_opt_path_buf, &best_x, &best_y);
    }

    *out_tx = best_x;
    *out_ty = best_y;
    prv_release_solver_lock();
    return ESP_OK;
}

esp_err_t solver_plan_return_path(const maze_map_t *map,
                                  const maze_path_t *best_fwd_path,
                                  uint8_t cur_x, uint8_t cur_y, maze_dir_t cur_dir,
                                  maze_path_t *out_return_path)
{
    if ((map == NULL) || (out_return_path == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }
    if ((map->size < 2U) || (map->size > MAZE_MAX_SIZE) ||
        (cur_x >= map->size) || (cur_y >= map->size) || ((uint8_t)cur_dir >= 4U)) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(out_return_path, 0, sizeof(*out_return_path));
    out_return_path->t_known_ms = UINT32_MAX;
    out_return_path->t_opt_ms = UINT32_MAX;

    /* 1. Tenta inverter exatamente a melhor rota encontrada (`best_fwd_path`) até `start` */
    if ((best_fwd_path != NULL) && (best_fwd_path->length >= 2U) &&
        (best_fwd_path->length <= MAZE_MAX_PATH_LEN)) {
        int32_t match_idx = -1;
        for (int32_t i = (int32_t)best_fwd_path->length - 1; i >= 0; i--) {
            if ((best_fwd_path->cells[i][0] == cur_x) && (best_fwd_path->cells[i][1] == cur_y)) {
                match_idx = i;
                break;
            }
        }

        if (match_idx == 0) {
            out_return_path->length = 1U;
            out_return_path->cells[0][0] = cur_x;
            out_return_path->cells[0][1] = cur_y;
            out_return_path->dirs[0] = cur_dir;
            out_return_path->t_known_ms = 0U;
            out_return_path->t_opt_ms = 0U;
            return ESP_OK;
        }

        if (match_idx > 0) {
            bool valid_rev = true;
            for (uint16_t k = 0U; k <= (uint16_t)match_idx; k++) {
                const uint16_t src = (uint16_t)match_idx - k;
                out_return_path->cells[k][0] = best_fwd_path->cells[src][0];
                out_return_path->cells[k][1] = best_fwd_path->cells[src][1];
            }
            for (uint16_t k = 0U; k < (uint16_t)match_idx; k++) {
                const int dx = (int)out_return_path->cells[k + 1U][0] - (int)out_return_path->cells[k][0];
                const int dy = (int)out_return_path->cells[k + 1U][1] - (int)out_return_path->cells[k][1];
                maze_dir_t step_d = DIR_NORTH;
                if (dx == 1)       { step_d = DIR_EAST; }
                else if (dx == -1) { step_d = DIR_WEST; }
                else if (dy == 1)  { step_d = DIR_NORTH; }
                else if (dy == -1) { step_d = DIR_SOUTH; }
                else {
                    valid_rev = false;
                    break;
                }
                if (!prv_can_traverse(map, out_return_path->cells[k][0], out_return_path->cells[k][1],
                                      step_d, true, NULL, NULL)) {
                    valid_rev = false;
                    break;
                }
                out_return_path->dirs[k] = step_d;
            }
            if (valid_rev) {
                out_return_path->length = (uint16_t)match_idx + 1U;
                out_return_path->dirs[out_return_path->length - 1U] =
                    out_return_path->dirs[out_return_path->length - 2U];
                out_return_path->t_known_ms = best_fwd_path->t_known_ms;
                out_return_path->t_opt_ms = best_fwd_path->t_opt_ms;
                return ESP_OK;
            }
            memset(out_return_path, 0, sizeof(*out_return_path));
        }
    }

    /* 2. Fora da melhor rota de ida: calcula retorno direto ótimo pelas arestas conhecidas */
    esp_err_t err = prv_acquire_solver_lock();
    if (err != ESP_OK) {
        return err;
    }

    const uint8_t start_seed[1][2] = { { map->start_x, map->start_y } };
    err = prv_dijkstra_unlocked(map, cur_x, cur_y, cur_dir, start_seed, 1U, false, out_return_path);
    if (err != ESP_OK) {
        /* Fallback otimista caso falte confirmação formal em alguma célula do retorno */
        err = prv_dijkstra_unlocked(map, cur_x, cur_y, cur_dir, start_seed, 1U, true, out_return_path);
    }

    prv_release_solver_lock();
    return err;
}

/* ============================================================================
 * Retorno Inteligente ao Início (`d_start` estrito após convergência)
 * ========================================================================== */

esp_err_t solver_return_explore_step(const maze_map_t *map,
                                     uint8_t cur_x, uint8_t cur_y, maze_dir_t cur_dir,
                                     uint8_t *out_next_x, uint8_t *out_next_y,
                                     maze_dir_t *out_next_dir)
{
    esp_err_t err = prv_validate_ff_args(map, cur_x, cur_y, cur_dir,
                                         out_next_x, out_next_y, out_next_dir);
    if (err != ESP_OK) {
        return err;
    }
    if (map->goal_count == 0U) {
        return ESP_ERR_INVALID_STATE;
    }

    err = prv_acquire_solver_lock();
    if (err != ESP_OK) {
        return err;
    }

    const uint8_t start_seed[1][2] = { { map->start_x, map->start_y } };
    prv_compute_flood_field(map, start_seed, 1U, s_ff_dist);

    const uint16_t d_cur_start = s_ff_dist[cur_x][cur_y];
    if (d_cur_start == SOLVER_INF_DIST) {
        prv_release_solver_lock();
        return ESP_ERR_NOT_FOUND;
    }
    if (d_cur_start == 0U) {
        *out_next_x = cur_x;
        *out_next_y = cur_y;
        *out_next_dir = cur_dir;
        prv_release_solver_lock();
        return ESP_OK;
    }

    /* Se a melhor rota para Fast Run já está pronta, proíbe desvios exploratórios na volta */
    if (!map->fast_run_ready) {
        prv_compute_flood_field(map, map->goal_cells, map->goal_count, s_ff_dist_aux);
        const uint16_t l_opt = s_ff_dist_aux[map->start_x][map->start_y];

        /* Avalia se existe de fato potencial atalho em rota otimista vs conhecida antes de desviar */
        bool need_shortcut_probe = false;
        const esp_err_t opt_e = prv_dijkstra_unlocked(map, map->start_x, map->start_y, DIR_NORTH,
                                                      map->goal_cells, map->goal_count, true, &s_opt_path_buf);
        const esp_err_t knw_e = prv_dijkstra_unlocked(map, map->start_x, map->start_y, DIR_NORTH,
                                                      map->goal_cells, map->goal_count, false, &s_known_path_buf);
        if ((opt_e == ESP_OK) && ((knw_e != ESP_OK) || ((float)s_opt_path_buf.t_opt_ms < 0.98f * (float)s_known_path_buf.t_known_ms))) {
            need_shortcut_probe = true;
        }

        if (need_shortcut_probe) {
            uint16_t best_metric = 0xFFFFU;
            uint16_t best_tie = 0xFFFFU;
            uint8_t cand_x = cur_x;
            uint8_t cand_y = cur_y;
            maze_dir_t cand_dir = cur_dir;
            bool found_unvisited_detour = false;

            for (uint8_t d = 0U; d < 4U; d++) {
                uint8_t nx = 0U;
                uint8_t ny = 0U;
                const maze_dir_t dir = (maze_dir_t)d;
                if (!prv_can_traverse(map, cur_x, cur_y, dir, true, &nx, &ny)) {
                    continue;
                }
                const uint16_t ds = s_ff_dist[nx][ny];
                const uint16_t dg = s_ff_dist_aux[nx][ny];
                if ((ds == SOLVER_INF_DIST) || (dg == SOLVER_INF_DIST)) {
                    continue;
                }
                const maze_cell_t *nb = &map->grid[nx][ny];
                if ((nb->visited_count > 0U) || ((nb->flags & CELL_FLAG_DEAD_END) != 0U)) {
                    continue;
                }

                const uint16_t sum_sg = (uint16_t)(ds + dg);
                const bool competitive = (l_opt == SOLVER_INF_DIST) || (sum_sg <= (uint16_t)(l_opt + 2U));
                /* Jamais se afasta da largada (`ds <= d_cur_start`, nunca `+ 1`) */
                const bool monotonic_return = (ds <= d_cur_start);
                if (!competitive || !monotonic_return) {
                    continue;
                }

                const uint16_t tie = prv_flood_tiebreak_score(map, nx, ny, cur_dir, dir);
                if (!found_unvisited_detour || (sum_sg < best_metric) ||
                    ((sum_sg == best_metric) && (tie < best_tie))) {
                    found_unvisited_detour = true;
                    best_metric = sum_sg;
                    best_tie = tie;
                    cand_x = nx;
                    cand_y = ny;
                    cand_dir = dir;
                }
            }

            if (found_unvisited_detour) {
                *out_next_x = cand_x;
                *out_next_y = cand_y;
                *out_next_dir = cand_dir;
                prv_release_solver_lock();
                return ESP_OK;
            }
        }
    }

    /* Segue gradiente decrescente direto até (start_x, start_y) */
    err = prv_pick_flood_neighbor(map, s_ff_dist, cur_x, cur_y, cur_dir,
                                  out_next_x, out_next_y, out_next_dir);

    prv_release_solver_lock();
    return err;
}
