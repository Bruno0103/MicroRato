/**
 * @file maze_map.c
 * @brief Implementação do mapeamento topológico Bayesiano, resolução de quiralidade,
 *        medição geométrica real (±30 mm) e tarefa `task_mapper` (ESP-IDF v6.1.0).
 */

#include "maze_map.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "maze_reloc.h"
#include "topic_bus.h"

static const char *TAG = "mm_maze_map";

/* ============================================================================
 * Constantes Matemáticas e Internas
 * ========================================================================== */

#define MAZE_PI_F               3.14159265f
#define MAZE_PI_2_F             1.57079633f

/** @brief Ângulo máximo de desalinhamento do robô (rad) para aceitar projeção ortogonal de IR (~9°). */
#define MAPPER_MAX_HEADING_ERR_RAD  0.16f
/** @brief Faixa longitudinal ao redor do centro da célula (mm) para evitar postes intercelulares nas leituras laterais.
 *  @note  Com L_SIDE_MM=50,1 mm (CAD), +/-68 mm no centro deixa >=14,5 mm de folga antes dos postes (82,5..90 mm). */
#define MAPPER_SIDE_TANG_MAX_MM     68.0f
/** @brief Coeficiente de filtro exponencial (EMA) para convergência suave da geometria medida. */
#define MAPPER_GEOM_EMA_ALPHA       0.35f
/** @brief Diferença máxima de timestamp (us) aceita entre `ROBOT_POSE` e `IR_DIST` (50 ms). */
#define MAPPER_POSE_IR_MAX_SKEW_US  50000LL
/** @brief Stack estática em bytes para `task_mapper` (mapa central fica em BSS, nunca na stack). */
#define MAPPER_TASK_STACK_BYTES     4096U

/* ============================================================================
 * Estado Estático Interno do Mapeador
 * ========================================================================== */

static TaskHandle_t s_mapper_task_handle = NULL;
static StaticTask_t s_mapper_tcb;
static StackType_t s_mapper_stack[MAPPER_TASK_STACK_BYTES / sizeof(StackType_t)];

static portMUX_TYPE s_shift_mux = portMUX_INITIALIZER_UNLOCKED;
static maze_pose_shift_cb_t s_pose_shift_cb = NULL;
static void *s_pose_shift_ctx = NULL;
static maze_pose_correct_cb_t s_pose_correct_cb = NULL;
static void *s_pose_correct_ctx = NULL;
static float s_pending_shift_x_mm = 0.0f;
static float s_pending_shift_y_mm = 0.0f;
static int64_t s_handedness_resolve_ts_us = 0LL;

/* Relocalizador topológico Bayesiano em BSS + mutex estático dedicado (evita hold longo em spinlock) */
static maze_reloc_t s_reloc;
static SemaphoreHandle_t s_reloc_mutex = NULL;
static StaticSemaphore_t s_reloc_mutex_buf;
static int64_t s_last_reloc_ir_us = 0LL;

static void prv_ensure_reloc_mutex(void)
{
    if (s_reloc_mutex == NULL) {
        portENTER_CRITICAL(&s_shift_mux);
        if (s_reloc_mutex == NULL) {
            s_reloc_mutex = xSemaphoreCreateMutexStatic(&s_reloc_mutex_buf);
        }
        portEXIT_CRITICAL(&s_shift_mux);
    }
}

/* Rastreio da última célula efetivamente visitada para contabilizar `visited_count` sem duplicação. */
static uint8_t s_last_visit_x = 0xFFU;
static uint8_t s_last_visit_y = 0xFFU;

/* ============================================================================
 * Helpers de Direção Cardeal e Invariantes Topológicos
 * ========================================================================== */

/** @brief Retorna incremento discreto em X para uma direção cardeal. */
static inline int8_t prv_dir_dx(maze_dir_t dir)
{
    static const int8_t k_dx[4] = { 0, 1, 0, -1 };
    return k_dx[(uint8_t)dir & 0x03U];
}

/** @brief Retorna incremento discreto em Y para uma direção cardeal. */
static inline int8_t prv_dir_dy(maze_dir_t dir)
{
    static const int8_t k_dy[4] = { 1, 0, -1, 0 };
    return k_dy[(uint8_t)dir & 0x03U];
}

/** @brief Retorna ângulo em radianos associado a uma direção cardeal no referencial global. */
static inline float prv_dir_to_rad(maze_dir_t dir)
{
    static const float k_rad[4] = { MAZE_PI_2_F, 0.0f, -MAZE_PI_2_F, MAZE_PI_F };
    return k_rad[(uint8_t)dir & 0x03U];
}

/** @brief Normaliza ângulo para o intervalo `[-pi, +pi]`. */
static float prv_wrap_pi(float angle_rad)
{
    while (angle_rad > MAZE_PI_F) {
        angle_rad -= 2.0f * MAZE_PI_F;
    }
    while (angle_rad < -MAZE_PI_F) {
        angle_rad += 2.0f * MAZE_PI_F;
    }
    return angle_rad;
}

/** @brief Limita valor float ao intervalo `[lo, hi]`. */
static inline float prv_clampf(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

/**
 * @brief Inicializa uma única célula `(x, y)` com valores nominais do regulamento X TUR.
 */
static void prv_init_cell_nominal(maze_cell_t *cell, uint8_t x, uint8_t y)
{
    memset(cell, 0, sizeof(*cell));
    cell->center_x_mm = ((float)x + 0.5f) * MAZE_CELL_SIZE_MM;
    cell->center_y_mm = ((float)y + 0.5f) * MAZE_CELL_SIZE_MM;
    cell->width_x_mm = MAZE_CELL_SIZE_MM;
    cell->length_y_mm = MAZE_CELL_SIZE_MM;
    cell->free_gap_x_mm = MAZE_FREE_GAP_NOMINAL_MM;
    cell->free_gap_y_mm = MAZE_FREE_GAP_NOMINAL_MM;
    cell->max_safe_v_mm_s = FAST_V_MAX_MM_S;

    /* Distância lateral nominal esperada da face do sensor até a parede (82,5 - 44,0 = 38,5 mm). */
    const float nom_side_ref = fmaxf(0.0f, 0.5f * MAZE_FREE_GAP_NOMINAL_MM - SENSOR_IR_W_SIDE_MM);
    cell->ir_ref_left_mm = nom_side_ref;
    cell->ir_ref_right_mm = nom_side_ref;
}

/**
 * @brief Consolida `walls_mask`, `known_mask` e `CELL_FLAG_DEAD_END` de uma célula
 *        a partir dos valores atuais de `wall_logodds[0..3]`.
 */
static void prv_consolidate_cell_flags(maze_cell_t *cell)
{
    uint8_t walls = 0U;
    uint8_t known = 0U;
    uint8_t wall_count = 0U;

    for (uint8_t d = 0U; d < 4U; d++) {
        const float llr = cell->wall_logodds[d];
        const uint8_t bit = (uint8_t)(1U << d);
        if (llr >= MAZE_LOGODDS_CONF_THRESH) {
            known |= bit;
            walls |= bit;
            wall_count++;
        } else if (llr <= -MAZE_LOGODDS_CONF_THRESH) {
            known |= bit;
        }
    }

    cell->walls_mask = walls;
    cell->known_mask = known;

    /* Beco sem saída estrutural: 3+ paredes confirmadas e não pertence à largada nem à meta. */
    if ((wall_count >= 3U) && ((cell->flags & (CELL_FLAG_START | CELL_FLAG_GOAL)) == 0U)) {
        cell->flags |= CELL_FLAG_DEAD_END;
    } else {
        cell->flags &= (uint8_t)~CELL_FLAG_DEAD_END;
    }
}

/**
 * @brief Indica se a aresta `(x, y, dir)` é uma borda externa imutável da arena.
 *
 * @note Quando `handedness == HANDEDNESS_UNKNOWN`, a aresta Oeste de `x == 0`
 *       permanece provisória (não imutável) para que uma abertura detectada pelo
 *       sensor lateral esquerdo possa disparar a resolução de `HANDEDNESS_LEFT`.
 */
static bool prv_is_immutable_border(const maze_map_t *map, uint8_t x, uint8_t y, maze_dir_t dir)
{
    const uint8_t sz = map->size;
    if ((y == 0U) && (dir == DIR_SOUTH)) {
        return true;
    }
    if ((y == (uint8_t)(sz - 1U)) && (dir == DIR_NORTH)) {
        return true;
    }
    if ((x == (uint8_t)(sz - 1U)) && (dir == DIR_EAST)) {
        return true;
    }
    if ((x == 0U) && (dir == DIR_WEST)) {
        return (map->handedness != HANDEDNESS_UNKNOWN);
    }
    return false;
}

/**
 * @brief Atualiza de forma atômica a verdade estrutural local `TOPIC_CELL_TRUTH` para o EKF.
 */
static void prv_publish_cell_truth_snapshot(const maze_map_t *map, uint8_t cx, uint8_t cy, bool has_walls)
{
    if ((map == NULL) || (map->size < 2U) || (cx >= map->size) || (cy >= map->size)) {
        return;
    }

    const maze_cell_t *c = &map->grid[cx][cy];
    msg_cell_truth_t truth;
    memset(&truth, 0, sizeof(truth));
    truth.timestamp_us = esp_timer_get_time();
    truth.grid_size = map->size;
    truth.cell_x = cx;
    truth.cell_y = cy;
    truth.walls_mask = c->walls_mask;
    truth.known_mask = c->known_mask;
    truth.center_x_mm = c->center_x_mm;
    truth.center_y_mm = c->center_y_mm;
    truth.width_x_mm = c->width_x_mm;
    truth.length_y_mm = c->length_y_mm;
    truth.free_gap_x_mm = c->free_gap_x_mm;
    truth.free_gap_y_mm = c->free_gap_y_mm;
    truth.has_any_walls = has_walls;

    for (uint8_t d = 0U; d < 4U; d++) {
        const int16_t nx = (int16_t)cx + prv_dir_dx((maze_dir_t)d);
        const int16_t ny = (int16_t)cy + prv_dir_dy((maze_dir_t)d);
        if ((nx >= 0) && (nx < (int16_t)map->size) && (ny >= 0) && (ny < (int16_t)map->size)) {
            truth.nbr_walls_mask[d] = map->grid[nx][ny].walls_mask;
            truth.nbr_known_mask[d] = map->grid[nx][ny].known_mask;
        } else {
            truth.nbr_walls_mask[d] = WALL_ALL;
            truth.nbr_known_mask[d] = WALL_ALL;
        }
    }
    (void)topic_bus_pub_cell_truth(&truth);
}

/**
 * @brief Retorna `true` se já houve confirmação física de alguma parede interna no labirinto.
 * @note  Ignora as paredes artificiais de borda externa para distinguir labirinto real
 *        de ambiente aberto sem paredes (onde o robô deve navegar direto até a meta).
 */
static bool prv_map_has_observed_walls(const maze_map_t *map)
{
    if ((map == NULL) || (map->size < 2U)) {
        return false;
    }
    const uint8_t sz = map->size;
    for (uint8_t x = 0U; x < sz; x++) {
        for (uint8_t y = 0U; y < sz; y++) {
            const maze_cell_t *c = &map->grid[x][y];
            for (uint8_t d = 0U; d < 4U; d++) {
                if (prv_is_immutable_border(map, x, y, (maze_dir_t)d)) {
                    continue;
                }
                if ((x == 0U) && (d == DIR_WEST) && (map->handedness == HANDEDNESS_UNKNOWN)) {
                    continue;
                }
                if (c->wall_logodds[d] >= MAZE_LOGODDS_CONF_THRESH) {
                    return true;
                }
            }
        }
    }
    return false;
}

/**
 * @brief Aplica as paredes de borda externa na matriz ativa `[0..size-1][0..size-1]`.
 */
static void prv_apply_outer_borders(maze_map_t *map)
{
    const uint8_t sz = map->size;
    for (uint8_t i = 0U; i < sz; i++) {
        /* Borda Sul (y = 0) */
        map->grid[i][0U].wall_logodds[DIR_SOUTH] = MAZE_LOGODDS_BORDER;
        prv_consolidate_cell_flags(&map->grid[i][0U]);

        /* Borda Norte (y = size - 1) */
        map->grid[i][sz - 1U].wall_logodds[DIR_NORTH] = MAZE_LOGODDS_BORDER;
        prv_consolidate_cell_flags(&map->grid[i][sz - 1U]);

        /* Borda Leste (x = size - 1) */
        map->grid[sz - 1U][i].wall_logodds[DIR_EAST] = MAZE_LOGODDS_BORDER;
        prv_consolidate_cell_flags(&map->grid[sz - 1U][i]);

        /* Borda Oeste (x = 0): visualmente marcada em `walls_mask` no reset, mas com
         * log-odds moderado enquanto HANDEDNESS_UNKNOWN para permitir inversão rápida
         * caso a primeira abertura lateral surja à esquerda (DIR_WEST). */
        if (map->handedness == HANDEDNESS_UNKNOWN) {
            if (map->grid[0U][i].wall_logodds[DIR_WEST] == 0.0f) {
                map->grid[0U][i].walls_mask |= WALL_W;
                map->grid[0U][i].known_mask |= WALL_W;
            }
        } else {
            map->grid[0U][i].wall_logodds[DIR_WEST] = MAZE_LOGODDS_BORDER;
            prv_consolidate_cell_flags(&map->grid[0U][i]);
        }
    }
}

/**
 * @brief Recalcula `goal_cells`, `goal_count` e os bits `CELL_FLAG_START`/`CELL_FLAG_GOAL`
 *        respeitando `map->goal_mode` e `map->handedness`.
 */
static void prv_recompute_start_and_goals(maze_map_t *map)
{
    const uint8_t sz = map->size;

    /* Limpa flags antigas de início e meta em toda a grade ativa */
    for (uint8_t x = 0U; x < sz; x++) {
        for (uint8_t y = 0U; y < sz; y++) {
            map->grid[x][y].flags &= (uint8_t)~(CELL_FLAG_GOAL | CELL_FLAG_START);
        }
    }

    /* Atualiza célula de largada segundo quiralidade */
    if (map->handedness == HANDEDNESS_LEFT) {
        map->start_x = (uint8_t)(sz - 1U);
        map->start_y = 0U;
    } else {
        map->start_x = 0U;
        map->start_y = 0U;
    }
    map->grid[map->start_x][map->start_y].flags |= CELL_FLAG_START;

    /* Atualiza células da zona objetivo (limpa flag anterior antes de aplicar novo modo) */
    for (uint8_t x = 0U; x < sz; x++) {
        for (uint8_t y = 0U; y < sz; y++) {
            map->grid[x][y].flags &= (uint8_t)~CELL_FLAG_GOAL;
        }
    }
    memset(map->goal_cells, 0, sizeof(map->goal_cells));
    if (map->goal_mode == GOAL_MODE_CENTER) {
        if ((sz % 2U) == 0U) {
            const uint8_t lo = (uint8_t)(sz / 2U - 1U);
            const uint8_t hi = (uint8_t)(sz / 2U);
            map->goal_cells[0][0] = lo; map->goal_cells[0][1] = lo;
            map->goal_cells[1][0] = hi; map->goal_cells[1][1] = lo;
            map->goal_cells[2][0] = lo; map->goal_cells[2][1] = hi;
            map->goal_cells[3][0] = hi; map->goal_cells[3][1] = hi;
            map->goal_count = 4U;
        } else {
            const uint8_t mid = (uint8_t)(sz / 2U);
            map->goal_cells[0][0] = mid;
            map->goal_cells[0][1] = mid;
            map->goal_count = 1U;
        }
    } else if (map->goal_mode == GOAL_MODE_OPPOSITE_CORNER) {
        /* GOAL_MODE_OPPOSITE_CORNER: canto diagonalmente oposto à largada */
        const uint8_t gx = (map->handedness == HANDEDNESS_LEFT) ? 0U : (uint8_t)(sz - 1U);
        const uint8_t gy = (uint8_t)(sz - 1U);
        map->goal_cells[0][0] = gx;
        map->goal_cells[0][1] = gy;
        map->goal_count = 1U;
    } else {
        /* GOAL_MODE_AUTO_2X2: se uma sala 2x2 já foi mapeada, fixa-a como meta; caso contrário
         * utiliza o centro geométrico apenas como semente exploratória sem marcar confirmação. */
        uint8_t bx = 0U, by = 0U;
        if (maze_map_find_open_2x2(map, &bx, &by)) {
            map->goal_cells[0][0] = bx;               map->goal_cells[0][1] = by;
            map->goal_cells[1][0] = (uint8_t)(bx + 1U); map->goal_cells[1][1] = by;
            map->goal_cells[2][0] = bx;               map->goal_cells[2][1] = (uint8_t)(by + 1U);
            map->goal_cells[3][0] = (uint8_t)(bx + 1U); map->goal_cells[3][1] = (uint8_t)(by + 1U);
            map->goal_count = 4U;
        } else {
            const uint8_t lo = (uint8_t)((sz >= 2U) ? ((sz / 2U) - 1U) : 0U);
            const uint8_t hi = (uint8_t)((lo + 1U < sz) ? (lo + 1U) : lo);
            map->goal_cells[0][0] = lo; map->goal_cells[0][1] = lo;
            map->goal_cells[1][0] = hi; map->goal_cells[1][1] = lo;
            map->goal_cells[2][0] = lo; map->goal_cells[2][1] = hi;
            map->goal_cells[3][0] = hi; map->goal_cells[3][1] = hi;
            map->goal_count = (lo != hi) ? 4U : 1U;
        }
    }

    for (uint8_t i = 0U; i < map->goal_count; i++) {
        const uint8_t gx = map->goal_cells[i][0];
        const uint8_t gy = map->goal_cells[i][1];
        if ((gx < sz) && (gy < sz)) {
            map->grid[gx][gy].flags |= CELL_FLAG_GOAL;
            map->grid[gx][gy].flags &= (uint8_t)~CELL_FLAG_DEAD_END;
        }
    }
    map->grid[map->start_x][map->start_y].flags &= (uint8_t)~CELL_FLAG_DEAD_END;
}

/**
 * @brief Recalcula `CELL_FLAG_DIM_ANOMALY` e o teto local `max_safe_v_mm_s` de uma célula.
 */
static void prv_update_cell_dynamic_limits(maze_cell_t *cell, uint8_t x, uint8_t y)
{
    const float nom_cx = ((float)x + 0.5f) * MAZE_CELL_SIZE_MM;
    const float nom_cy = ((float)y + 0.5f) * MAZE_CELL_SIZE_MM;

    const float dev_w = fabsf(cell->width_x_mm - MAZE_CELL_SIZE_MM);
    const float dev_l = fabsf(cell->length_y_mm - MAZE_CELL_SIZE_MM);
    const float dev_gx = fabsf(cell->free_gap_x_mm - MAZE_FREE_GAP_NOMINAL_MM);
    const float dev_gy = fabsf(cell->free_gap_y_mm - MAZE_FREE_GAP_NOMINAL_MM);
    const float dev_cx = fabsf(cell->center_x_mm - nom_cx);
    const float dev_cy = fabsf(cell->center_y_mm - nom_cy);

    const float max_dev = fmaxf(fmaxf(dev_w, dev_l),
                                fmaxf(fmaxf(dev_gx, dev_gy), fmaxf(dev_cx, dev_cy)));

    if (max_dev > MAZE_DIM_ANOMALY_THRESH_MM) {
        cell->flags |= CELL_FLAG_DIM_ANOMALY;
    } else {
        cell->flags &= (uint8_t)~CELL_FLAG_DIM_ANOMALY;
    }

    /* Fator proporcional de redução de velocidade baseado na folga útil real do robô.
     * Folga nominal para pneus externos = (165 - 136,2) = 28,8 mm totais (14,4 mm/lado).
     * Se o vão encolher em células com tolerância negativa, evita superestimar a folga. */
    const float min_gap = fminf(cell->free_gap_x_mm, cell->free_gap_y_mm);
    const float nom_clearance = fmaxf(1.0f, MAZE_FREE_GAP_NOMINAL_MM - ROBOT_WIDTH_MM);
    const float cur_clearance = fmaxf(2.0f, min_gap - ROBOT_WIDTH_MM);
    float gap_scale = prv_clampf(cur_clearance / nom_clearance, 0.35f, 1.0f);
    float dev_scale = 1.0f;

    if (max_dev > MAZE_DIM_ANOMALY_THRESH_MM) {
        const float excess = prv_clampf((max_dev - MAZE_DIM_ANOMALY_THRESH_MM) /
                                        MAZE_DIM_ANOMALY_THRESH_MM, 0.0f, 1.0f);
        dev_scale = 1.0f - 0.35f * excess;
    }

    const float v_limit = FAST_V_MAX_MM_S * fminf(gap_scale, dev_scale);
    cell->max_safe_v_mm_s = prv_clampf(v_limit, EXPLORE_V_TURN_MM_S, FAST_V_MAX_MM_S);
}

/* ============================================================================
 * API Pública de Topologia, Quiralidade e Geometria
 * ========================================================================== */

esp_err_t maze_map_reset(uint8_t size, maze_goal_mode_t goal_mode)
{
    if ((size < 2U) || (size > MAZE_MAX_SIZE)) {
        return ESP_ERR_INVALID_ARG;
    }

    maze_map_t *map = NULL;
    esp_err_t err = topic_bus_maze_acquire_write(&map);
    if (err != ESP_OK) {
        return err;
    }

    memset(map, 0, sizeof(*map));
    map->size = size;
    map->goal_mode = goal_mode;
    map->handedness = HANDEDNESS_UNKNOWN;
    map->goal_confirmed = false;
    map->fast_run_ready = false;

    for (uint8_t x = 0U; x < MAZE_MAX_SIZE; x++) {
        for (uint8_t y = 0U; y < MAZE_MAX_SIZE; y++) {
            prv_init_cell_nominal(&map->grid[x][y], x, y);
        }
    }

    prv_recompute_start_and_goals(map);
    prv_apply_outer_borders(map);

    portENTER_CRITICAL(&s_shift_mux);
    s_pending_shift_x_mm = 0.0f;
    s_pending_shift_y_mm = 0.0f;
    s_handedness_resolve_ts_us = 0LL;
    portEXIT_CRITICAL(&s_shift_mux);

    s_last_visit_x = 0xFFU;
    s_last_visit_y = 0xFFU;

    prv_ensure_reloc_mutex();
    if ((s_reloc_mutex != NULL) && (xSemaphoreTake(s_reloc_mutex, portMAX_DELAY) == pdTRUE)) {
        maze_reloc_reset(&s_reloc, size, map->start_x, map->start_y);
        s_last_reloc_ir_us = 0LL;
        (void)xSemaphoreGive(s_reloc_mutex);
    }

    topic_bus_maze_release_write(true);
    prv_publish_cell_truth_snapshot(map, map->start_x, map->start_y, false);
    const char *mode_str = (goal_mode == GOAL_MODE_CENTER) ? "CENTRO"
                         : ((goal_mode == GOAL_MODE_OPPOSITE_CORNER) ? "QUINA_OPOSTA" : "AUTO_2X2");
    ESP_LOGI(TAG, "Mapa reiniciado: %ux%u, modo=%s, quiralidade=UNKNOWN",
             (unsigned)size, (unsigned)size, mode_str);
    return ESP_OK;
}

esp_err_t maze_map_set_goal_mode(maze_goal_mode_t mode)
{
    maze_map_t *map = NULL;
    esp_err_t err = topic_bus_maze_acquire_write(&map);
    if (err != ESP_OK) {
        return err;
    }

    if ((map->size < 2U) || (map->size > MAZE_MAX_SIZE)) {
        topic_bus_maze_release_write(false);
        return ESP_ERR_INVALID_STATE;
    }

    map->goal_mode = mode;
    map->goal_confirmed = false;
    map->fast_run_ready = false;

    /* Reavalia se alguma célula da nova zona objetivo já foi visitada anteriormente */
    prv_recompute_start_and_goals(map);
    for (uint8_t i = 0U; i < map->goal_count; i++) {
        const uint8_t gx = map->goal_cells[i][0];
        const uint8_t gy = map->goal_cells[i][1];
        if (map->grid[gx][gy].visited_count > 0U) {
            map->goal_confirmed = true;
        }
    }

    topic_bus_maze_release_write(true);
    const char *mode_str = (mode == GOAL_MODE_CENTER) ? "CENTRO"
                         : ((mode == GOAL_MODE_OPPOSITE_CORNER) ? "QUINA_OPOSTA" : "AUTO_2X2");
    ESP_LOGI(TAG, "Modo de meta atualizado para %s (quiralidade=%u)",
             mode_str,
             (unsigned)map->handedness);
    return ESP_OK;
}

esp_err_t maze_map_update_wall_bayes(maze_map_t *map,
                                     uint8_t x, uint8_t y,
                                     maze_dir_t dir,
                                     bool wall_observed,
                                     float llr_magnitude)
{
    if ((map == NULL) || ((uint8_t)dir >= 4U)) {
        return ESP_ERR_INVALID_ARG;
    }
    if ((map->size < 2U) || (map->size > MAZE_MAX_SIZE) ||
        (x >= map->size) || (y >= map->size)) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Bordas externas definitivas da arena não são alteradas por ruído de sensor */
    if (prv_is_immutable_border(map, x, y, dir)) {
        return ESP_OK;
    }

    const float mag = (llr_magnitude > 0.0f) ? llr_magnitude : MAZE_LOGODDS_OBS_EVENT;
    const float delta = wall_observed ? mag : -mag;

    maze_cell_t *cell = &map->grid[x][y];
    cell->wall_logodds[dir] = prv_clampf(cell->wall_logodds[dir] + delta,
                                         -MAZE_LOGODDS_MAX, MAZE_LOGODDS_MAX);
    prv_consolidate_cell_flags(cell);

    /* Mantém borda visual de x=0 enquanto HANDEDNESS_UNKNOWN ainda não caiu abaixo do limiar */
    if ((map->handedness == HANDEDNESS_UNKNOWN) && (x == 0U) && (dir == DIR_WEST) &&
        (cell->wall_logodds[DIR_WEST] > -MAZE_LOGODDS_CONF_THRESH)) {
        cell->walls_mask |= WALL_W;
        cell->known_mask |= WALL_W;
    }

    /* Atualização simétrica obrigatória na célula adjacente (nx, ny) na direção oposta */
    const int16_t nx = (int16_t)x + prv_dir_dx(dir);
    const int16_t ny = (int16_t)y + prv_dir_dy(dir);
    if ((nx >= 0) && (nx < (int16_t)map->size) && (ny >= 0) && (ny < (int16_t)map->size)) {
        const maze_dir_t opp_dir = (maze_dir_t)(((uint8_t)dir + 2U) & 0x03U);
        maze_cell_t *neighbor = &map->grid[nx][ny];
        neighbor->wall_logodds[opp_dir] = cell->wall_logodds[dir];
        prv_consolidate_cell_flags(neighbor);
    }

    return ESP_OK;
}

esp_err_t maze_map_resolve_handedness(maze_map_t *map,
                                      maze_dir_t opening_dir,
                                      float *out_pose_shift_x_mm)
{
    if (map == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if ((opening_dir != DIR_EAST) && (opening_dir != DIR_WEST)) {
        return ESP_ERR_INVALID_ARG;
    }
    if ((map->size < 2U) || (map->size > MAZE_MAX_SIZE)) {
        return ESP_ERR_INVALID_STATE;
    }

    if (out_pose_shift_x_mm != NULL) {
        *out_pose_shift_x_mm = 0.0f;
    }

    /* Idempotente se a quiralidade já estiver resolvida */
    if (map->handedness != HANDEDNESS_UNKNOWN) {
        return ESP_OK;
    }

    const uint8_t sz = map->size;

    if (opening_dir == DIR_EAST) {
        /* 1ª abertura lateral para Leste (+X): largada realmente em (0, 0). */
        map->handedness = HANDEDNESS_RIGHT;
        prv_recompute_start_and_goals(map);
        prv_apply_outer_borders(map);

        ESP_LOGI(TAG, "Quiralidade resolvida: HANDEDNESS_RIGHT (start=(0,0), shift_x=0.0 mm)");
        return ESP_OK;
    }

    /* 1ª abertura lateral para Oeste (-X): largada física estava no canto Sudeste (size-1, 0).
     * Translação atômica da coluna x=0 para x=size-1! */
    const float shift_x_mm = (float)(sz - 1U) * MAZE_CELL_SIZE_MM;
    const uint8_t dst_x = (uint8_t)(sz - 1U);

    for (uint8_t y = 0U; y < sz; y++) {
        maze_cell_t moved = map->grid[0U][y];

        /* Translada coordenada física X do centro da célula */
        moved.center_x_mm += shift_x_mm;

        /* Na coluna x=size-1, a face Leste é a borda externa imutável da arena */
        moved.wall_logodds[DIR_EAST] = MAZE_LOGODDS_BORDER;

        /* A face Oeste carrega a evidência real observada pelo sensor esquerdo enquanto
         * o robô subia a coluna provisória x=0 (ou aberta na célula da abertura). */
        if (moved.wall_logodds[DIR_WEST] >= 0.0f) {
            /* Se ainda não houve evidência negativa forte nesta linha, mantém desconhecida
             * caso nunca tenha sido observada positivamente pelo sensor. */
            if ((moved.known_mask & WALL_W) == 0U) {
                moved.wall_logodds[DIR_WEST] = 0.0f;
            }
        }
        prv_consolidate_cell_flags(&moved);

        map->grid[dst_x][y] = moved;

        /* Espelha a aresta Oeste de (size-1, y) com a aresta Leste de (size-2, y) */
        if (sz >= 2U) {
            map->grid[dst_x - 1U][y].wall_logodds[DIR_EAST] = moved.wall_logodds[DIR_WEST];
            prv_consolidate_cell_flags(&map->grid[dst_x - 1U][y]);
        }

        /* Restaura a célula provisória original (0, y) ao estado nominal não visitado */
        prv_init_cell_nominal(&map->grid[0U][y], 0U, y);
        if (sz >= 2U) {
            map->grid[1U][y].wall_logodds[DIR_WEST] = 0.0f;
            prv_consolidate_cell_flags(&map->grid[1U][y]);
        }
    }

    /* Atualiza meta/início e trava todas as bordas externas definitivas */
    map->handedness = HANDEDNESS_LEFT;
    prv_recompute_start_and_goals(map);
    prv_apply_outer_borders(map);

    /* Atualiza rastreio interno de última visita caso o robô estivesse na coluna 0 */
    if (s_last_visit_x == 0U) {
        s_last_visit_x = dst_x;
    }

    prv_ensure_reloc_mutex();
    if ((s_reloc_mutex != NULL) && (xSemaphoreTake(s_reloc_mutex, portMAX_DELAY) == pdTRUE)) {
        maze_reloc_apply_shift(&s_reloc, (int8_t)dst_x, 0);
        (void)xSemaphoreGive(s_reloc_mutex);
    }

    portENTER_CRITICAL(&s_shift_mux);
    s_handedness_resolve_ts_us = esp_timer_get_time();
    s_pending_shift_x_mm += shift_x_mm;
    portEXIT_CRITICAL(&s_shift_mux);

    if (out_pose_shift_x_mm != NULL) {
        *out_pose_shift_x_mm = shift_x_mm;
    }

    ESP_LOGI(TAG, "Quiralidade resolvida: HANDEDNESS_LEFT -> coluna 0->%u (shift_x=+%.1f mm)",
             (unsigned)dst_x, (double)shift_x_mm);
    return ESP_OK;
}

esp_err_t maze_map_update_geometry(maze_map_t *map,
                                   uint8_t x, uint8_t y,
                                   const maze_geom_obs_t *obs)
{
    if ((map == NULL) || (obs == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }
    if ((map->size < 2U) || (map->size > MAZE_MAX_SIZE) ||
        (x >= map->size) || (y >= map->size)) {
        return ESP_ERR_INVALID_ARG;
    }

    maze_cell_t *cell = &map->grid[x][y];
    const float nom_cx = ((float)x + 0.5f) * MAZE_CELL_SIZE_MM;
    const float nom_cy = ((float)y + 0.5f) * MAZE_CELL_SIZE_MM;
    const float half_gap_nom = 0.5f * MAZE_FREE_GAP_NOMINAL_MM; /* 82,5 mm */
    const float min_step = MAZE_CELL_SIZE_MM - MAZE_CONSTRUCT_TOL_MM;
    const float max_step = MAZE_CELL_SIZE_MM + MAZE_CONSTRUCT_TOL_MM;
    const float min_gap = MAZE_FREE_GAP_NOMINAL_MM - MAZE_CONSTRUCT_TOL_MM;
    const float max_gap = MAZE_FREE_GAP_NOMINAL_MM + MAZE_CONSTRUCT_TOL_MM;

    /* 1. Passo longitudinal/transversal medido diretamente (ex.: borda-a-borda espacial) */
    if (obs->has_step_x) {
        const float clamped_sx = prv_clampf(obs->step_x_mm, min_step, max_step);
        cell->width_x_mm += MAPPER_GEOM_EMA_ALPHA * (clamped_sx - cell->width_x_mm);
    }
    if (obs->has_step_y) {
        const float clamped_sy = prv_clampf(obs->step_y_mm, min_step, max_step);
        cell->length_y_mm += MAPPER_GEOM_EMA_ALPHA * (clamped_sy - cell->length_y_mm);
    }

    /* 2. Faces internas observadas pelos sensores IR no eixo X (E/W) */
    const bool has_w = obs->has_wall_face[DIR_WEST] && ((cell->walls_mask & WALL_W) != 0U);
    const bool has_e = obs->has_wall_face[DIR_EAST] && ((cell->walls_mask & WALL_E) != 0U);
    if (has_w && has_e) {
        const float gap_x = prv_clampf(obs->wall_face_global_mm[DIR_EAST] -
                                       obs->wall_face_global_mm[DIR_WEST], min_gap, max_gap);
        const float cx_meas = prv_clampf(0.5f * (obs->wall_face_global_mm[DIR_WEST] +
                                                 obs->wall_face_global_mm[DIR_EAST]),
                                         nom_cx - MAZE_CONSTRUCT_TOL_MM,
                                         nom_cx + MAZE_CONSTRUCT_TOL_MM);
        cell->free_gap_x_mm += MAPPER_GEOM_EMA_ALPHA * (gap_x - cell->free_gap_x_mm);
        cell->center_x_mm += MAPPER_GEOM_EMA_ALPHA * (cx_meas - cell->center_x_mm);
        if (!obs->has_step_x) {
            cell->width_x_mm = prv_clampf(cell->free_gap_x_mm + MAZE_WALL_THICKNESS_MM,
                                          min_step, max_step);
        }
    } else if (has_w) {
        const float dev_w = prv_clampf(obs->wall_face_global_mm[DIR_WEST] - (nom_cx - half_gap_nom),
                                       -MAZE_CONSTRUCT_TOL_MM, MAZE_CONSTRUCT_TOL_MM);
        const float gap_est = prv_clampf(MAZE_FREE_GAP_NOMINAL_MM - dev_w, min_gap, max_gap);
        const float cx_est = nom_cx + 0.5f * dev_w;
        cell->free_gap_x_mm += MAPPER_GEOM_EMA_ALPHA * (gap_est - cell->free_gap_x_mm);
        cell->center_x_mm += MAPPER_GEOM_EMA_ALPHA * (cx_est - cell->center_x_mm);
    } else if (has_e) {
        const float dev_e = prv_clampf(obs->wall_face_global_mm[DIR_EAST] - (nom_cx + half_gap_nom),
                                       -MAZE_CONSTRUCT_TOL_MM, MAZE_CONSTRUCT_TOL_MM);
        const float gap_est = prv_clampf(MAZE_FREE_GAP_NOMINAL_MM + dev_e, min_gap, max_gap);
        const float cx_est = nom_cx + 0.5f * dev_e;
        cell->free_gap_x_mm += MAPPER_GEOM_EMA_ALPHA * (gap_est - cell->free_gap_x_mm);
        cell->center_x_mm += MAPPER_GEOM_EMA_ALPHA * (cx_est - cell->center_x_mm);
    }

    /* 3. Faces internas observadas pelos sensores IR no eixo Y (N/S) */
    const bool has_s = obs->has_wall_face[DIR_SOUTH] && ((cell->walls_mask & WALL_S) != 0U);
    const bool has_n = obs->has_wall_face[DIR_NORTH] && ((cell->walls_mask & WALL_N) != 0U);
    if (has_s && has_n) {
        const float gap_y = prv_clampf(obs->wall_face_global_mm[DIR_NORTH] -
                                       obs->wall_face_global_mm[DIR_SOUTH], min_gap, max_gap);
        const float cy_meas = prv_clampf(0.5f * (obs->wall_face_global_mm[DIR_SOUTH] +
                                                 obs->wall_face_global_mm[DIR_NORTH]),
                                         nom_cy - MAZE_CONSTRUCT_TOL_MM,
                                         nom_cy + MAZE_CONSTRUCT_TOL_MM);
        cell->free_gap_y_mm += MAPPER_GEOM_EMA_ALPHA * (gap_y - cell->free_gap_y_mm);
        cell->center_y_mm += MAPPER_GEOM_EMA_ALPHA * (cy_meas - cell->center_y_mm);
        if (!obs->has_step_y) {
            cell->length_y_mm = prv_clampf(cell->free_gap_y_mm + MAZE_WALL_THICKNESS_MM,
                                           min_step, max_step);
        }
    } else if (has_s) {
        const float dev_s = prv_clampf(obs->wall_face_global_mm[DIR_SOUTH] - (nom_cy - half_gap_nom),
                                       -MAZE_CONSTRUCT_TOL_MM, MAZE_CONSTRUCT_TOL_MM);
        const float gap_est = prv_clampf(MAZE_FREE_GAP_NOMINAL_MM - dev_s, min_gap, max_gap);
        const float cy_est = nom_cy + 0.5f * dev_s;
        cell->free_gap_y_mm += MAPPER_GEOM_EMA_ALPHA * (gap_est - cell->free_gap_y_mm);
        cell->center_y_mm += MAPPER_GEOM_EMA_ALPHA * (cy_est - cell->center_y_mm);
    } else if (has_n) {
        const float dev_n = prv_clampf(obs->wall_face_global_mm[DIR_NORTH] - (nom_cy + half_gap_nom),
                                       -MAZE_CONSTRUCT_TOL_MM, MAZE_CONSTRUCT_TOL_MM);
        const float gap_est = prv_clampf(MAZE_FREE_GAP_NOMINAL_MM + dev_n, min_gap, max_gap);
        const float cy_est = nom_cy + 0.5f * dev_n;
        cell->free_gap_y_mm += MAPPER_GEOM_EMA_ALPHA * (gap_est - cell->free_gap_y_mm);
        cell->center_y_mm += MAPPER_GEOM_EMA_ALPHA * (cy_est - cell->center_y_mm);
    }

    /* 4. Referências rápidas laterais para centralização em alta velocidade */
    if (obs->has_ir_ref_left) {
        const float ref_l = prv_clampf(obs->ir_ref_left_mm, SENSOR_IR_MIN_VALID_MM,
                                       MAZE_FREE_GAP_NOMINAL_MM);
        cell->ir_ref_left_mm += MAPPER_GEOM_EMA_ALPHA * (ref_l - cell->ir_ref_left_mm);
    }
    if (obs->has_ir_ref_right) {
        const float ref_r = prv_clampf(obs->ir_ref_right_mm, SENSOR_IR_MIN_VALID_MM,
                                       MAZE_FREE_GAP_NOMINAL_MM);
        cell->ir_ref_right_mm += MAPPER_GEOM_EMA_ALPHA * (ref_r - cell->ir_ref_right_mm);
    }

    prv_update_cell_dynamic_limits(cell, x, y);
    return ESP_OK;
}

bool maze_map_is_open_2x2(const maze_map_t *map, uint8_t base_x, uint8_t base_y)
{
    if (map == NULL) {
        return false;
    }
    if ((map->size < 2U) || (map->size > MAZE_MAX_SIZE)) {
        return false;
    }
    if ((base_x >= (uint8_t)(map->size - 1U)) || (base_y >= (uint8_t)(map->size - 1U))) {
        return false;
    }

    const maze_cell_t *bl = &map->grid[base_x][base_y];
    const maze_cell_t *tr = &map->grid[base_x + 1U][base_y + 1U];

    /* Verifica todas as 4 arestas internas do bloco 2x2:
     * (base_x, base_y) -> N e E; (base_x+1, base_y+1) -> S e W. */
    const bool bl_open = ((bl->known_mask & (WALL_N | WALL_E)) == (WALL_N | WALL_E)) &&
                         ((bl->walls_mask & (WALL_N | WALL_E)) == 0U);
    const bool tr_open = ((tr->known_mask & (WALL_S | WALL_W)) == (WALL_S | WALL_W)) &&
                         ((tr->walls_mask & (WALL_S | WALL_W)) == 0U);
    return bl_open && tr_open;
}

bool maze_map_find_open_2x2(const maze_map_t *map, uint8_t *out_base_x, uint8_t *out_base_y)
{
    if ((map == NULL) || (map->size < 2U) || (map->size > MAZE_MAX_SIZE)) {
        return false;
    }

    /* Em área totalmente aberta sem paredes físicas observadas, não há sala 2x2 construída:
     * retorna false para manter o alvo geométrico até a chegada sem falso positivo em (0,0). */
    if (!prv_map_has_observed_walls(map)) {
        return false;
    }

    for (uint8_t x = 0U; x < (uint8_t)(map->size - 1U); x++) {
        for (uint8_t y = 0U; y < (uint8_t)(map->size - 1U); y++) {
            /* A zona 2x2 da meta nunca pode coincidir com o canto da largada */
            const bool touches_start =
                ((map->start_x == x) || (map->start_x == (uint8_t)(x + 1U))) &&
                ((map->start_y == y) || (map->start_y == (uint8_t)(y + 1U)));
            if (touches_start) {
                continue;
            }
            if (maze_map_is_open_2x2(map, x, y)) {
                if (out_base_x != NULL) {
                    *out_base_x = x;
                }
                if (out_base_y != NULL) {
                    *out_base_y = y;
                }
                return true;
            }
        }
    }
    return false;
}

esp_err_t maze_map_register_pose_shift_cb(maze_pose_shift_cb_t cb, void *user_ctx)
{
    portENTER_CRITICAL(&s_shift_mux);
    s_pose_shift_cb = cb;
    s_pose_shift_ctx = user_ctx;
    portEXIT_CRITICAL(&s_shift_mux);
    return ESP_OK;
}

esp_err_t maze_map_register_pose_correct_cb(maze_pose_correct_cb_t cb, void *user_ctx)
{
    portENTER_CRITICAL(&s_shift_mux);
    s_pose_correct_cb = cb;
    s_pose_correct_ctx = user_ctx;
    portEXIT_CRITICAL(&s_shift_mux);
    return ESP_OK;
}

bool maze_map_try_relocalize(const msg_robot_pose_t *pose,
                             float d_front_c_mm, bool f_wall,
                             float d_left_c_mm, bool l_wall,
                             float d_right_c_mm, bool r_wall,
                             bool force_recover,
                             float *out_x_mm, float *out_y_mm,
                             uint8_t *out_cx, uint8_t *out_cy)
{
    if (pose == NULL) {
        return false;
    }

    const maze_map_t *map = NULL;
    if (topic_bus_maze_acquire_read(&map) != ESP_OK) {
        return false;
    }

    if ((map->size < 2U) || (map->size > MAZE_MAX_SIZE)) {
        topic_bus_maze_release_read();
        return false;
    }

    const uint8_t est_x = (pose->cell_x < map->size) ? pose->cell_x : (uint8_t)(map->size - 1U);
    const uint8_t est_y = (pose->cell_y < map->size) ? pose->cell_y : (uint8_t)(map->size - 1U);
    const bool f_valid = (pose->sensor_health_mask & SENSOR_HEALTH_IR_FRONT) != 0U;
    const bool l_valid = (pose->sensor_health_mask & SENSOR_HEALTH_IR_LEFT) != 0U;
    const bool r_valid = (pose->sensor_health_mask & SENSOR_HEALTH_IR_RIGHT) != 0U;

    prv_ensure_reloc_mutex();
    maze_reloc_result_t res;
    memset(&res, 0, sizeof(res));

    if ((s_reloc_mutex != NULL) && (xSemaphoreTake(s_reloc_mutex, portMAX_DELAY) == pdTRUE)) {
        if (force_recover) {
            maze_reloc_predict_move(&s_reloc, map, pose->heading_dir, true);
        }
        maze_reloc_update_ir(&s_reloc, map, pose->heading_dir,
                             f_valid, f_wall, l_valid, l_wall, r_valid, r_wall);
        (void)maze_reloc_evaluate(&s_reloc, map, est_x, est_y, pose->heading_dir,
                                  d_front_c_mm, f_wall, d_left_c_mm, l_wall,
                                  d_right_c_mm, r_wall, force_recover, &res);
        (void)xSemaphoreGive(s_reloc_mutex);
    }

    topic_bus_maze_release_read();

    if (!res.pose_corrected) {
        return false;
    }

    if (out_x_mm != NULL) { *out_x_mm = res.fix_x_mm; }
    if (out_y_mm != NULL) { *out_y_mm = res.fix_y_mm; }
    if (out_cx != NULL)   { *out_cx = res.best_x; }
    if (out_cy != NULL)   { *out_cy = res.best_y; }

    s_last_visit_x = res.best_x;
    s_last_visit_y = res.best_y;
    ESP_LOGW(TAG, "Relocalizacao topologica: est=(%u,%u) -> real=(%u,%u) pos=(%.1f,%.1f)mm conf=%.2f marg=%.2f",
             (unsigned)est_x, (unsigned)est_y, (unsigned)res.best_x, (unsigned)res.best_y,
             (double)res.fix_x_mm, (double)res.fix_y_mm, (double)res.confidence, (double)res.margin);
    return true;
}

bool maze_map_consume_pending_pose_shift(float *out_dx_mm, float *out_dy_mm)
{
    float dx = 0.0f;
    float dy = 0.0f;

    portENTER_CRITICAL(&s_shift_mux);
    dx = s_pending_shift_x_mm;
    dy = s_pending_shift_y_mm;
    s_pending_shift_x_mm = 0.0f;
    s_pending_shift_y_mm = 0.0f;
    portEXIT_CRITICAL(&s_shift_mux);

    if (out_dx_mm != NULL) {
        *out_dx_mm = dx;
    }
    if (out_dy_mm != NULL) {
        *out_dy_mm = dy;
    }
    return (fabsf(dx) > 1e-3f) || (fabsf(dy) > 1e-3f);
}

/* ============================================================================
 * Pipeline Interno da Tarefa de Mapeamento (`task_mapper`)
 * ========================================================================== */

/**
 * @brief Processa um snapshot coerente de pose + 3 canais IR para atualizar paredes
 *        Bayesianas, geometria real, quiralidade e confirmação da zona objetivo.
 */
static bool prv_process_sensor_snapshot(maze_map_t *map,
                                        uint8_t cx, uint8_t cy,
                                        maze_dir_t heading_dir,
                                        float pose_x_mm, float pose_y_mm, float pose_theta_rad,
                                        bool front_valid, float dist_front_mm,
                                        bool left_valid, float dist_left_mm,
                                        bool right_valid, float dist_right_mm,
                                        float llr_weight,
                                        bool count_visit,
                                        bool turn_gating,
                                        float *out_shift_x_mm)
{
    if ((cx >= map->size) || (cy >= map->size)) {
        return false;
    }

    bool modified = false;

    /* 1. Contabiliza visita e confirmação de chegada (independente de paredes/IR).
     *    Também confirma topologicamente a passagem física entre a célula anterior
     *    e a atual caso sejam vizinhas diretas — essencial quando sem APDS-9960. */
    if (count_visit && ((cx != s_last_visit_x) || (cy != s_last_visit_y))) {
        if ((s_last_visit_x < map->size) && (s_last_visit_y < map->size)) {
            const int dx_v = (int)cx - (int)s_last_visit_x;
            const int dy_v = (int)cy - (int)s_last_visit_y;
            if ((abs(dx_v) + abs(dy_v)) == 1) {
                maze_dir_t step_d = DIR_NORTH;
                if (dx_v == 1) { step_d = DIR_EAST; }
                else if (dx_v == -1) { step_d = DIR_WEST; }
                else if (dy_v == -1) { step_d = DIR_SOUTH; }
                (void)maze_map_update_wall_bayes(map, s_last_visit_x, s_last_visit_y,
                                                 step_d, false, 2.0f * MAZE_LOGODDS_OBS_EVENT);
            }
        }
        map->grid[cx][cy].visited_count++;
        s_last_visit_x = cx;
        s_last_visit_y = cy;
        modified = true;

        if ((map->grid[cx][cy].flags & CELL_FLAG_GOAL) != 0U) {
            map->goal_confirmed = true;
        }
    }

    /* Em área aberta ou sem APDS-9960: ao sair de (0,0), fixa quiralidade direita para
     * manter sistema de coordenadas bem-definido e permitir roteamento direto até a chegada. */
    if ((map->handedness == HANDEDNESS_UNKNOWN) && ((cx > 0U) || (cy >= 1U)) &&
        !front_valid && !left_valid && !right_valid) {
        float sx = 0.0f;
        if (maze_map_resolve_handedness(map, DIR_EAST, &sx) == ESP_OK) {
            *out_shift_x_mm += sx;
            modified = true;
        }
    }

    /* PROTEÇÃO ESTRITA EM CURVAS: durante pivô 90° ou desalinhamento angular, NÃO ingere
     * leituras de sensores IR para não registrar paredes falsas nem corromper geometria. */
    const float heading_err = fabsf(prv_wrap_pi(pose_theta_rad - prv_dir_to_rad(heading_dir)));
    if (turn_gating || (heading_err > MAPPER_MAX_HEADING_ERR_RAD)) {
        return modified;
    }

    const float cos_th = cosf(pose_theta_rad);
    const float sin_th = sinf(pose_theta_rad);
    const float nom_cx = ((float)cx + 0.5f) * MAZE_CELL_SIZE_MM;
    const float nom_cy = ((float)cy + 0.5f) * MAZE_CELL_SIZE_MM;

    const float fx_card = (float)prv_dir_dx(heading_dir);
    const float fy_card = (float)prv_dir_dy(heading_dir);
    const float offset_along = (pose_x_mm - nom_cx) * fx_card + (pose_y_mm - nom_cy) * fy_card;

    maze_geom_obs_t geom_obs;
    memset(&geom_obs, 0, sizeof(geom_obs));
    bool has_geom = false;

    /* 2. Canal Frontal (aresta `heading_dir` quando robô está antes/no centro da célula) */
    if (front_valid && (offset_along <= 25.0f)) {
        const float hx = pose_x_mm + (SENSOR_IR_L_FRONT_MM + dist_front_mm) * cos_th;
        const float hy = pose_y_mm + (SENSOR_IR_L_FRONT_MM + dist_front_mm) * sin_th;
        const float d_front_cell = (hx - nom_cx) * fx_card + (hy - nom_cy) * fy_card;
        const bool wall_front = (d_front_cell < WALL_DETECT_FRONT_THRESH_MM);

        if (maze_map_update_wall_bayes(map, cx, cy, heading_dir, wall_front, llr_weight) == ESP_OK) {
            modified = true;
        }
        if (wall_front && (heading_err <= 0.25f) && (d_front_cell >= 40.0f)) {
            const float face_global = (fx_card != 0.0f) ? hx : hy;
            geom_obs.has_wall_face[heading_dir] = true;
            geom_obs.wall_face_global_mm[heading_dir] = face_global;
            has_geom = true;
        }
    }

    /* 3. Canais Laterais (Esquerdo e Direito com compensação cinemática completa) */
    struct {
        bool valid;
        float dist_mm;
        float sign_lat; /* +1.0f esquerdo (+Y corpo), -1.0f direito (-Y corpo) */
        maze_dir_t dir;
    } sides[2] = {
        { left_valid,  dist_left_mm,  +1.0f, (maze_dir_t)(((uint8_t)heading_dir + 3U) & 0x03U) },
        { right_valid, dist_right_mm, -1.0f, (maze_dir_t)(((uint8_t)heading_dir + 1U) & 0x03U) }
    };

    for (uint8_t s = 0U; s < 2U; s++) {
        if (!sides[s].valid) {
            continue;
        }

        /* Ponto global de impacto do feixe lateral considerando L_SIDE e W_SIDE */
        const float lat_total = sides[s].sign_lat * (SENSOR_IR_W_SIDE_MM + sides[s].dist_mm);
        const float hx = pose_x_mm + SENSOR_IR_L_SIDE_MM * cos_th - lat_total * sin_th;
        const float hy = pose_y_mm + SENSOR_IR_L_SIDE_MM * sin_th + lat_total * cos_th;

        const float nx_card = (float)prv_dir_dx(sides[s].dir);
        const float ny_card = (float)prv_dir_dy(sides[s].dir);

        /* Deslocamento tangencial (ao longo do corredor): descarta leituras perto dos postes */
        const float d_tang = (hx - nom_cx) * fx_card + (hy - nom_cy) * fy_card;
        if (fabsf(d_tang) > MAPPER_SIDE_TANG_MAX_MM) {
            continue;
        }

        const float d_perp = (hx - nom_cx) * nx_card + (hy - nom_cy) * ny_card;
        const bool wall_side = (d_perp < WALL_DETECT_SIDE_THRESH_MM);

        if (maze_map_update_wall_bayes(map, cx, cy, sides[s].dir, wall_side, llr_weight) == ESP_OK) {
            modified = true;
        }

        if (wall_side && (heading_err <= 0.25f) && (d_perp >= 40.0f)) {
            const float face_global = (nx_card != 0.0f) ? hx : hy;
            geom_obs.has_wall_face[sides[s].dir] = true;
            geom_obs.wall_face_global_mm[sides[s].dir] = face_global;
            has_geom = true;

            if (s == 0U) {
                geom_obs.has_ir_ref_left = true;
                geom_obs.ir_ref_left_mm = sides[s].dist_mm;
            } else {
                geom_obs.has_ir_ref_right = true;
                geom_obs.ir_ref_right_mm = sides[s].dist_mm;
            }
        }
    }

    if (has_geom) {
        (void)maze_map_update_geometry(map, cx, cy, &geom_obs);
    }

    /* 4. Resolução automática da quiralidade na primeira abertura lateral (coluna x=0) */
    if ((map->handedness == HANDEDNESS_UNKNOWN) && (cx == 0U)) {
        const maze_cell_t *c0 = &map->grid[0U][cy];
        if (c0->wall_logodds[DIR_EAST] <= -MAZE_LOGODDS_CONF_THRESH) {
            float sx = 0.0f;
            if (maze_map_resolve_handedness(map, DIR_EAST, &sx) == ESP_OK) {
                *out_shift_x_mm += sx;
                modified = true;
            }
        } else if (c0->wall_logodds[DIR_WEST] <= -MAZE_LOGODDS_CONF_THRESH) {
            float sx = 0.0f;
            if (maze_map_resolve_handedness(map, DIR_WEST, &sx) == ESP_OK) {
                *out_shift_x_mm += sx;
                modified = true;
            }
        }
    }

    /* 5. Detecta sala aberta 2x2 e atualiza confirmação para GOAL_MODE_CENTER ou GOAL_MODE_AUTO_2X2 */
    if (!map->goal_confirmed) {
        if ((map->goal_mode == GOAL_MODE_CENTER) && ((map->size % 2U) == 0U)) {
            const uint8_t c_lo = (uint8_t)(map->size / 2U - 1U);
            if (maze_map_is_open_2x2(map, c_lo, c_lo)) {
                for (uint8_t i = 0U; i < map->goal_count; i++) {
                    if (map->grid[map->goal_cells[i][0]][map->goal_cells[i][1]].visited_count > 0U) {
                        map->goal_confirmed = true;
                        modified = true;
                        break;
                    }
                }
            }
        } else if (map->goal_mode == GOAL_MODE_AUTO_2X2) {
            uint8_t bx = 0U, by = 0U;
            if (maze_map_find_open_2x2(map, &bx, &by)) {
                /* Atualiza dinamicamente goal_cells e CELL_FLAG_GOAL para a sala 2x2 descoberta */
                for (uint8_t gx = 0U; gx < map->size; gx++) {
                    for (uint8_t gy = 0U; gy < map->size; gy++) {
                        map->grid[gx][gy].flags &= (uint8_t)~CELL_FLAG_GOAL;
                    }
                }
                map->goal_cells[0][0] = bx;               map->goal_cells[0][1] = by;
                map->goal_cells[1][0] = (uint8_t)(bx + 1U); map->goal_cells[1][1] = by;
                map->goal_cells[2][0] = bx;               map->goal_cells[2][1] = (uint8_t)(by + 1U);
                map->goal_cells[3][0] = (uint8_t)(bx + 1U); map->goal_cells[3][1] = (uint8_t)(by + 1U);
                map->goal_count = 4U;

                bool visited_any = false;
                for (uint8_t i = 0U; i < 4U; i++) {
                    const uint8_t gx = map->goal_cells[i][0];
                    const uint8_t gy = map->goal_cells[i][1];
                    map->grid[gx][gy].flags |= CELL_FLAG_GOAL;
                    map->grid[gx][gy].flags &= (uint8_t)~CELL_FLAG_DEAD_END;
                    if (map->grid[gx][gy].visited_count > 0U) {
                        visited_any = true;
                    }
                }
                if (visited_any) {
                    map->goal_confirmed = true;
                }
                modified = true;
            }
        }
    }

    return modified;
}

/**
 * @brief Loop principal da tarefa `task_mapper` em Core 0 @ 100 Hz (`TASK_NAV_PERIOD_MS`).
 */
static void prv_task_mapper(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(TASK_NAV_PERIOD_MS);

    for (;;) {
        (void)xTaskDelayUntil(&last_wake, period_ticks);

        msg_system_state_t sys_state;
        if (topic_bus_peek_system_state(&sys_state) != ESP_OK) {
            continue;
        }

        /* Só mapeia durante exploração e retorno ao início, protegendo contra acenos
         * manuais na largada (ARMED/COUNTDOWN) e contra borrões na Fast Run. */
        const bool mapping_active = (sys_state.state == STATE_EXPLORING) ||
                                    (sys_state.state == STATE_RETURNING_HOME);
        if (!mapping_active) {
            /* Drena eventuais CELL_EVENT residuais fora de estado de mapeamento */
            msg_cell_event_t discard_evt;
            while (topic_bus_recv_cell_event(&discard_evt, 0) == ESP_OK) {
            }
            continue;
        }

        maze_map_t *map = NULL;
        if (topic_bus_maze_acquire_write(&map) != ESP_OK) {
            continue;
        }

        bool any_change = false;
        float total_shift_x_mm = 0.0f;

        /* Verifica se o robô está em curva, colisão ou buraco para proteger o mapa de leituras espúrias */
        msg_robot_pose_t pose_now = {0};
        const bool have_pose = (topic_bus_peek_robot_pose(&pose_now) == ESP_OK);
        const bool pose_turning = have_pose && (pose_now.turn_gating_active ||
                                                pose_now.collision_detected ||
                                                pose_now.bump_detected ||
                                                (fabsf(pose_now.omega_rad_s) > 0.25f));
        bool has_reloc_fix = false;
        maze_reloc_result_t reloc_fix = {0};
        float reloc_theta = 0.0f;

        /* 1. Drena todos os eventos discretos `CELL_EVENT` */
        msg_cell_event_t cevt;
        while (topic_bus_recv_cell_event(&cevt, 0) == ESP_OK) {
            uint8_t cx = cevt.cell_x;
            float px = cevt.pose_x_mm;

            /* Compensa eventos enfileirados milissegundos antes da translação HANDEDNESS_LEFT */
            int64_t resolve_ts = 0LL;
            portENTER_CRITICAL(&s_shift_mux);
            resolve_ts = s_handedness_resolve_ts_us;
            portEXIT_CRITICAL(&s_shift_mux);

            if ((map->handedness == HANDEDNESS_LEFT) &&
                (cevt.timestamp_us <= resolve_ts) &&
                (cx == 0U)) {
                cx = (uint8_t)(map->size - 1U);
                px += (float)(map->size - 1U) * MAZE_CELL_SIZE_MM;
            }

            if (prv_process_sensor_snapshot(map, cx, cevt.cell_y, cevt.entry_dir,
                                            px, cevt.pose_y_mm, cevt.pose_theta_rad,
                                            cevt.front_valid, cevt.dist_front_mm,
                                            cevt.left_valid, cevt.dist_left_mm,
                                            cevt.right_valid, cevt.dist_right_mm,
                                            MAZE_LOGODDS_OBS_EVENT,
                                            cevt.at_cell_center,
                                            pose_turning,
                                            &total_shift_x_mm)) {
                any_change = true;
            }
        }

        /* 2. Refinamento contínuo com mailbox `ROBOT_POSE` (+ `IR_DIST` opcional; funciona sem IR!) */
        msg_ir_dist_t ir = {0};
        const bool have_ir_pkt = (topic_bus_peek_ir_dist(&ir) == ESP_OK);
        if (have_pose) {
            const int64_t skew_f = have_ir_pkt ? llabs(pose_now.timestamp_us - ir.front.timestamp_us) : INT64_MAX;
            const int64_t skew_l = have_ir_pkt ? llabs(pose_now.timestamp_us - ir.left.timestamp_us) : INT64_MAX;
            const int64_t skew_r = have_ir_pkt ? llabs(pose_now.timestamp_us - ir.right.timestamp_us) : INT64_MAX;

            const bool f_ok = have_ir_pkt && ir.front.valid && (skew_f <= MAPPER_POSE_IR_MAX_SKEW_US);
            const bool l_ok = have_ir_pkt && ir.left.valid  && (skew_l <= MAPPER_POSE_IR_MAX_SKEW_US);
            const bool r_ok = have_ir_pkt && ir.right.valid && (skew_r <= MAPPER_POSE_IR_MAX_SKEW_US);

            uint8_t cx = pose_now.cell_x;
            float px = pose_now.x_mm;
            int64_t resolve_ts = 0LL;
            portENTER_CRITICAL(&s_shift_mux);
            resolve_ts = s_handedness_resolve_ts_us;
            portEXIT_CRITICAL(&s_shift_mux);

            if ((map->handedness == HANDEDNESS_LEFT) &&
                (pose_now.timestamp_us <= resolve_ts) &&
                (cx == 0U)) {
                cx = (uint8_t)(map->size - 1U);
                px += (float)(map->size - 1U) * MAZE_CELL_SIZE_MM;
            }

            if ((cx < map->size) && (pose_now.cell_y < map->size)) {
                const float nom_cx = ((float)cx + 0.5f) * MAZE_CELL_SIZE_MM;
                const float nom_cy = ((float)pose_now.cell_y + 0.5f) * MAZE_CELL_SIZE_MM;
                const bool near_center = (fabsf(px - nom_cx) <= 45.0f) &&
                                         (fabsf(pose_now.y_mm - nom_cy) <= 45.0f);

                if (prv_process_sensor_snapshot(map, cx, pose_now.cell_y, pose_now.heading_dir,
                                                px, pose_now.y_mm, pose_now.theta_rad,
                                                f_ok, ir.front.dist_mm,
                                                l_ok, ir.left.dist_mm,
                                                r_ok, ir.right.dist_mm,
                                                MAZE_LOGODDS_OBS_CONT,
                                                near_center,
                                                pose_turning,
                                                &total_shift_x_mm)) {
                    any_change = true;
                }

                /* Publica verdade estrutural local da célula atual para o EKF (Core 1) */
                const bool map_has_walls = prv_map_has_observed_walls(map);
                prv_publish_cell_truth_snapshot(map, cx, pose_now.cell_y, map_has_walls);

                /* Atualiza relocalizador topológico independente dos encoders (fora de curva/impacto) */
                if (!pose_turning && map_has_walls &&
                    ((s_reloc_mutex != NULL) && (xSemaphoreTake(s_reloc_mutex, 0) == pdTRUE))) {
                    const uint8_t cur_cy = pose_now.cell_y;
                    if ((cx != s_reloc.last_est_x) || (cur_cy != s_reloc.last_est_y)) {
                        maze_dir_t mv_dir = pose_now.heading_dir;
                        const int dx_c = (int)cx - (int)s_reloc.last_est_x;
                        const int dy_c = (int)cur_cy - (int)s_reloc.last_est_y;
                        if ((abs(dx_c) + abs(dy_c)) == 1) {
                            if (dx_c == 1)      { mv_dir = DIR_EAST; }
                            else if (dx_c == -1){ mv_dir = DIR_WEST; }
                            else if (dy_c == 1) { mv_dir = DIR_NORTH; }
                            else                { mv_dir = DIR_SOUTH; }
                        }
                        maze_reloc_predict_move(&s_reloc, map, mv_dir, false);
                        s_reloc.last_est_x = cx;
                        s_reloc.last_est_y = cur_cy;
                    }

                    const int64_t now_reloc_us = esp_timer_get_time();
                    if (near_center && (f_ok || l_ok || r_ok) &&
                        ((now_reloc_us - s_last_reloc_ir_us) >= 150000LL)) {
                        s_last_reloc_ir_us = now_reloc_us;
                        const float psi_r = prv_wrap_pi(pose_now.theta_rad - prv_dir_to_rad(pose_now.heading_dir));
                        const float c_psi = cosf(psi_r);
                        const float s_psi = sinf(psi_r);
                        const float df_c = f_ok ? ((SENSOR_IR_L_FRONT_MM + ir.front.dist_mm) * c_psi) : 288.0f;
                        const float dl_c = l_ok ? (((SENSOR_IR_W_SIDE_MM + ir.left.dist_mm) * c_psi) + (SENSOR_IR_L_SIDE_MM * s_psi)) : 256.0f;
                        const float dr_c = r_ok ? (((SENSOR_IR_W_SIDE_MM + ir.right.dist_mm) * c_psi) - (SENSOR_IR_L_SIDE_MM * s_psi)) : 256.0f;
                        const bool fw = f_ok && (df_c < WALL_DETECT_FRONT_THRESH_MM);
                        const bool lw = l_ok && (dl_c < WALL_DETECT_SIDE_THRESH_MM);
                        const bool rw = r_ok && (dr_c < WALL_DETECT_SIDE_THRESH_MM);

                        maze_reloc_update_ir(&s_reloc, map, pose_now.heading_dir, f_ok, fw, l_ok, lw, r_ok, rw);
                        if (maze_reloc_evaluate(&s_reloc, map, cx, cur_cy, pose_now.heading_dir,
                                                df_c, fw, dl_c, lw, dr_c, rw, false, &reloc_fix) &&
                            reloc_fix.cell_changed) {
                            has_reloc_fix = true;
                            reloc_theta = pose_now.theta_rad;
                            s_last_visit_x = reloc_fix.best_x;
                            s_last_visit_y = reloc_fix.best_y;
                        }
                    }
                    (void)xSemaphoreGive(s_reloc_mutex);
                }
            }
        }

        topic_bus_maze_release_write(any_change);

        /* 3. Notifica correção silenciosa de relocalização FORA do mutex do mapa */
        if (has_reloc_fix) {
            maze_pose_correct_cb_t ccb = NULL;
            void *cctx = NULL;
            portENTER_CRITICAL(&s_shift_mux);
            ccb = s_pose_correct_cb;
            cctx = s_pose_correct_ctx;
            portEXIT_CRITICAL(&s_shift_mux);
            if (ccb != NULL) {
                ccb(reloc_fix.fix_x_mm, reloc_fix.fix_y_mm, reloc_theta, cctx);
                ESP_LOGW(TAG, "Relocalizacao continua sem encoders: -> (%u,%u) pos=(%.1f,%.1f)mm",
                         (unsigned)reloc_fix.best_x, (unsigned)reloc_fix.best_y,
                         (double)reloc_fix.fix_x_mm, (double)reloc_fix.fix_y_mm);
            }
        }

        /* 3. Notifica ajuste de pose FORA do mutex do mapa para prevenir deadlock */
        if (fabsf(total_shift_x_mm) > 1e-3f) {
            maze_pose_shift_cb_t cb = NULL;
            void *ctx = NULL;
            portENTER_CRITICAL(&s_shift_mux);
            cb = s_pose_shift_cb;
            ctx = s_pose_shift_ctx;
            if (cb != NULL) {
                /* Callback consome o deslocamento acumulado imediatamente */
                s_pending_shift_x_mm = 0.0f;
                s_pending_shift_y_mm = 0.0f;
            }
            portEXIT_CRITICAL(&s_shift_mux);

            if (cb != NULL) {
                cb(total_shift_x_mm, 0.0f, ctx);
            }
        }
    }
}

esp_err_t maze_map_start_task(void)
{
    if (s_mapper_task_handle != NULL) {
        return ESP_OK;
    }

    /* Core 0 (núcleo de protocolo/planejamento), Prioridade 6 */
    s_mapper_task_handle = xTaskCreateStaticPinnedToCore(
        prv_task_mapper,
        "task_mapper",
        (uint32_t)(sizeof(s_mapper_stack) / sizeof(StackType_t)),
        NULL,
        6U,
        s_mapper_stack,
        &s_mapper_tcb,
        0
    );

    if (s_mapper_task_handle == NULL) {
        ESP_LOGE(TAG, "Falha ao criar task_mapper");
        return ESP_ERR_INVALID_STATE;
    }

    ESP_LOGI(TAG, "task_mapper iniciada no Core 0 (Prio 6, %u ms)", (unsigned)TASK_NAV_PERIOD_MS);
    return ESP_OK;
}
