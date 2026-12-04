/**
 * @file trajectory_planner.c
 * @brief Compilador de trajetórias exclusivamente por retas colineares e pivôs
 *        estritos de 90° no próprio eixo (`SEG_STRAIGHT` + `SEG_PIVOT` + `SEG_STOP_GOAL`).
 *
 * @details
 * Conforme diretriz operacional para eliminar coleta de dados corrompidos e acúmulo
 * de erro odômico/inercial durante curvas:
 * - Não gera arcos contínuos (`SEG_ARC_90`, `SEG_ARC_180`) nem cortes diagonais (`SEG_DIAG_*`).
 * - Toda mudança de direção de ±90° gera 1 `SEG_PIVOT` estacionário de ±90° após parada em célula.
 * - Toda reversão de 180° é decomposta em 2 pivôs sequenciais de +90° no próprio eixo.
 * - Executa Forward–Backward Pass para velocidades viáveis e parada total no destino.
 */

#include "trajectory_planner.h"

#include <math.h>
#include <string.h>
#include "esp_log.h"

static const char *TAG = "mm_trajectory";

/* ============================================================================
 * Constantes Matemáticas e Parâmetros de Perfil Dinâmico
 * ========================================================================== */

#define TRAJ_PI_F           3.14159265f
#define TRAJ_PI_2_F         1.57079633f

typedef struct {
    float v_straight_max;
    float v_turn_approach; /**< Limite reduzido ao redor de curvas de 90° */
    float a_acc;
    float a_dec;
} traj_profile_cfg_t;

typedef struct {
    float x;
    float y;
} traj_pt_t;

/* ============================================================================
 * Helpers Geométricos e de Perfil
 * ========================================================================== */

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

static inline float prv_dir_to_rad(maze_dir_t dir)
{
    static const float k_rad[4] = { TRAJ_PI_2_F, 0.0f, -TRAJ_PI_2_F, TRAJ_PI_F };
    return k_rad[(uint8_t)dir & 0x03U];
}

static inline traj_pt_t prv_dir_vec(maze_dir_t dir)
{
    static const traj_pt_t k_vec[4] = {
        { 0.0f,  1.0f }, /* DIR_NORTH */
        { 1.0f,  0.0f }, /* DIR_EAST  */
        { 0.0f, -1.0f }, /* DIR_SOUTH */
        { -1.0f, 0.0f }  /* DIR_WEST  */
    };
    return k_vec[(uint8_t)dir & 0x03U];
}

static float prv_wrap_pi(float a)
{
    while (a > TRAJ_PI_F) {
        a -= 2.0f * TRAJ_PI_F;
    }
    while (a < -TRAJ_PI_F) {
        a += 2.0f * TRAJ_PI_F;
    }
    return a;
}

static inline traj_pt_t prv_cell_center(const maze_map_t *map, uint8_t x, uint8_t y)
{
    const maze_cell_t *c = &map->grid[x][y];
    traj_pt_t p = { c->center_x_mm, c->center_y_mm };
    return p;
}

static inline float prv_pt_dist(traj_pt_t a, traj_pt_t b)
{
    return hypotf(b.x - a.x, b.y - a.y);
}

static uint32_t prv_next_seq(uint32_t *seq_counter, uint16_t fallback_idx)
{
    if (seq_counter != NULL) {
        *seq_counter += 1U;
        return *seq_counter;
    }
    return (uint32_t)(fallback_idx + 1U);
}

static traj_profile_cfg_t prv_get_profile_cfg(motion_profile_mode_t mode)
{
    traj_profile_cfg_t cfg;
    if (mode == PROFILE_FAST_RUN) {
        cfg.v_straight_max = FAST_V_MAX_MM_S;
        cfg.v_turn_approach = FAST_V_TURN_90_MM_S;
        cfg.a_acc = FAST_ACCEL_MM_S2;
        cfg.a_dec = FAST_DECEL_MM_S2;
    } else if (mode == PROFILE_CALIB) {
        cfg.v_straight_max = 0.55f * EXPLORE_V_MAX_MM_S;
        cfg.v_turn_approach = 0.55f * EXPLORE_V_TURN_MM_S;
        cfg.a_acc = 0.65f * EXPLORE_ACCEL_MM_S2;
        cfg.a_dec = 0.65f * EXPLORE_DECEL_MM_S2;
    } else {
        cfg.v_straight_max = EXPLORE_V_MAX_MM_S;
        cfg.v_turn_approach = EXPLORE_V_TURN_MM_S;
        cfg.a_acc = EXPLORE_ACCEL_MM_S2;
        cfg.a_dec = EXPLORE_DECEL_MM_S2;
    }
    return cfg;
}

static inline bool prv_cell_has_confirmed_wall(const maze_cell_t *cell, maze_dir_t dir)
{
    const uint8_t bit = (uint8_t)(1U << (uint8_t)dir);
    return ((cell->known_mask & bit) != 0U) && ((cell->walls_mask & bit) != 0U);
}

static maze_dir_t prv_rad_to_dir(float theta_rad)
{
    const float c = cosf(theta_rad);
    const float s = sinf(theta_rad);
    if (fabsf(c) >= fabsf(s)) {
        return (c >= 0.0f) ? DIR_EAST : DIR_WEST;
    }
    return (s >= 0.0f) ? DIR_NORTH : DIR_SOUTH;
}

static inline traj_pt_t prv_envelope_centered_pt(traj_pt_t cell_center,
                                                 traj_pt_t arrive_vec,
                                                 bool use_offset)
{
    if (!use_offset) {
        return cell_center;
    }
    return (traj_pt_t){
        cell_center.x - (ROBOT_ENVELOPE_OFFSET_X_MM * arrive_vec.x),
        cell_center.y - (ROBOT_ENVELOPE_OFFSET_X_MM * arrive_vec.y),
    };
}

static float prv_min_cell_safe_speed(const maze_map_t *map, const maze_path_t *path,
                                     uint16_t idx_a, uint16_t idx_b)
{
    float v_min = FAST_V_MAX_MM_S;
    for (uint16_t i = idx_a; (i <= idx_b) && (i < path->length); i++) {
        const maze_cell_t *c = &map->grid[path->cells[i][0]][path->cells[i][1]];
        if (c->max_safe_v_mm_s < v_min) {
            v_min = c->max_safe_v_mm_s;
        }
    }
    return v_min;
}

static esp_err_t prv_push_seg(motion_segment_t *out_segs, uint16_t max_segs, uint16_t *count,
                              uint32_t *seq_counter,
                              motion_seg_type_t type,
                              traj_pt_t p_start, traj_pt_t p_end,
                              float length_mm, float v_max_mm_s,
                              const traj_profile_cfg_t *cfg,
                              float target_heading_rad, bool use_walls, bool stop_at_end)
{
    if (*count >= max_segs) {
        return ESP_ERR_NO_MEM;
    }

    motion_segment_t *s = &out_segs[*count];
    memset(s, 0, sizeof(*s));
    s->type = type;
    s->seq_id = prv_next_seq(seq_counter, *count);
    s->start_x_mm = p_start.x;
    s->start_y_mm = p_start.y;
    s->end_x_mm = p_end.x;
    s->end_y_mm = p_end.y;
    s->length_mm = fmaxf(0.0f, length_mm);
    s->radius_mm = 0.0f;
    s->clothoid_mm = 0.0f;
    s->v_entry_mm_s = 0.0f;
    s->v_max_mm_s = fmaxf(0.0f, v_max_mm_s);
    s->v_exit_mm_s = 0.0f;
    s->a_acc_mm_s2 = cfg->a_acc;
    s->a_dec_mm_s2 = cfg->a_dec;
    s->target_heading_rad = prv_wrap_pi(target_heading_rad);
    s->use_walls = use_walls;
    s->stop_at_end = stop_at_end;

    (*count)++;
    return ESP_OK;
}

static esp_err_t prv_push_straight_stop(motion_segment_t *out_segs, uint16_t max_segs,
                                        uint16_t *count, uint32_t *seq_counter,
                                        traj_pt_t *cur_pos, traj_pt_t p_end,
                                        maze_dir_t dir, float v_limit,
                                        const traj_profile_cfg_t *cfg)
{
    const traj_pt_t u = prv_dir_vec(dir);
    const float proj = ((p_end.x - cur_pos->x) * u.x) + ((p_end.y - cur_pos->y) * u.y);
    if (proj <= 1.0f) {
        return ESP_OK;
    }

    /* Variação de velocidade na aproximação de pivô 90°: desaceleração mais gentil e
     * redução do teto linear quando o trecho até a curva for curto (<= 1,25 células). */
    traj_profile_cfg_t cfg_turn = *cfg;
    cfg_turn.a_dec = cfg->a_dec * TURN_APPROACH_DECEL_SCALE;
    const float v_eff = (proj <= (1.25f * MAZE_CELL_SIZE_MM))
                            ? fminf(v_limit, cfg->v_turn_approach)
                            : v_limit;

    /* Parada garantida no ponto de pivô antes de qualquer rotação de 90° */
    const esp_err_t err = prv_push_seg(out_segs, max_segs, count, seq_counter,
                                       SEG_STRAIGHT, *cur_pos, p_end,
                                       proj, v_eff, &cfg_turn,
                                       prv_dir_to_rad(dir), true, true);
    if (err == ESP_OK) {
        *cur_pos = p_end;
    }
    return err;
}

/**
 * @brief Emite 1 pivô de 90° (se `±90°`) ou 2 pivôs sequenciais de 90° (se `180°`),
 *        garantindo que TODO giro executado na pista seja exclusivamente de 90°.
 */
static esp_err_t prv_push_pivots_90_steps(motion_segment_t *out_segs, uint16_t max_segs,
                                          uint16_t *count, uint32_t *seq_counter,
                                          traj_pt_t pivot_pt,
                                          maze_dir_t cur_dir, maze_dir_t next_dir,
                                          const traj_profile_cfg_t *cfg)
{
    const uint8_t turn_diff = (uint8_t)(((uint8_t)next_dir - (uint8_t)cur_dir) & 0x03U);
    if (turn_diff == 0U) {
        return ESP_OK;
    }

    if ((turn_diff == 1U) || (turn_diff == 3U)) {
        return prv_push_seg(out_segs, max_segs, count, seq_counter,
                            SEG_PIVOT, pivot_pt, pivot_pt,
                            0.0f, 0.0f, cfg,
                            prv_dir_to_rad(next_dir), false, true);
    }

    /* Reversão de 180°: executa exatamente dois giros consecutivos de +90° no próprio eixo */
    const maze_dir_t mid_dir = (maze_dir_t)(((uint8_t)cur_dir + 1U) & 0x03U);
    esp_err_t err = prv_push_seg(out_segs, max_segs, count, seq_counter,
                                 SEG_PIVOT, pivot_pt, pivot_pt,
                                 0.0f, 0.0f, cfg,
                                 prv_dir_to_rad(mid_dir), false, true);
    if (err != ESP_OK) {
        return err;
    }
    return prv_push_seg(out_segs, max_segs, count, seq_counter,
                        SEG_PIVOT, pivot_pt, pivot_pt,
                        0.0f, 0.0f, cfg,
                        prv_dir_to_rad(next_dir), false, true);
}

/* ============================================================================
 * Forward–Backward Velocity Pass
 * ========================================================================== */

static void prv_run_forward_backward_pass(motion_segment_t *segs, uint16_t n)
{
    if ((segs == NULL) || (n == 0U)) {
        return;
    }

    for (uint16_t i = 0U; i < n; i++) {
        if ((segs[i].type == SEG_PIVOT) || (segs[i].type == SEG_RECOVERY_BACK)) {
            segs[i].stop_at_end = true;
            segs[i].v_entry_mm_s = 0.0f;
            segs[i].v_exit_mm_s = 0.0f;
        } else {
            segs[i].v_exit_mm_s = segs[i].stop_at_end ? 0.0f : segs[i].v_max_mm_s;
        }
    }

    segs[0U].v_entry_mm_s = 0.0f;
    segs[n - 1U].stop_at_end = true;
    segs[n - 1U].v_exit_mm_s = 0.0f;

    /* Backward Pass */
    for (int32_t i = (int32_t)n - 1; i >= 0; i--) {
        motion_segment_t *cur = &segs[i];
        if ((cur->type == SEG_PIVOT) || (cur->type == SEG_RECOVERY_BACK)) {
            cur->v_entry_mm_s = 0.0f;
            cur->v_exit_mm_s = 0.0f;
        } else {
            if (cur->stop_at_end) {
                cur->v_exit_mm_s = 0.0f;
            }
            const float v_brake = sqrtf((cur->v_exit_mm_s * cur->v_exit_mm_s) +
                                        (2.0f * cur->a_dec_mm_s2 * cur->length_mm));
            cur->v_entry_mm_s = fminf(cur->v_max_mm_s, v_brake);
        }

        if (i > 0) {
            motion_segment_t *prev = &segs[i - 1];
            if (prev->stop_at_end) {
                prev->v_exit_mm_s = 0.0f;
                cur->v_entry_mm_s = 0.0f;
            } else {
                prev->v_exit_mm_s = fminf(prev->v_exit_mm_s, cur->v_entry_mm_s);
                prev->v_exit_mm_s = fminf(prev->v_exit_mm_s, prev->v_max_mm_s);
            }
        }
    }

    /* Forward Pass */
    segs[0U].v_entry_mm_s = 0.0f;
    for (uint16_t i = 0U; i < n; i++) {
        motion_segment_t *cur = &segs[i];
        if ((cur->type == SEG_PIVOT) || (cur->type == SEG_RECOVERY_BACK)) {
            cur->v_entry_mm_s = 0.0f;
            cur->v_exit_mm_s = 0.0f;
        } else {
            cur->v_entry_mm_s = fminf(cur->v_entry_mm_s, cur->v_max_mm_s);
            const float v_accel = sqrtf((cur->v_entry_mm_s * cur->v_entry_mm_s) +
                                        (2.0f * cur->a_acc_mm_s2 * cur->length_mm));
            cur->v_exit_mm_s = fminf(cur->v_exit_mm_s, fminf(cur->v_max_mm_s, v_accel));
            if (cur->stop_at_end) {
                cur->v_exit_mm_s = 0.0f;
            }
        }

        if ((i + 1U) < n) {
            motion_segment_t *next = &segs[i + 1U];
            if (cur->stop_at_end || (next->type == SEG_PIVOT) || (next->type == SEG_RECOVERY_BACK)) {
                cur->v_exit_mm_s = 0.0f;
                next->v_entry_mm_s = 0.0f;
            } else {
                next->v_entry_mm_s = fminf(cur->v_exit_mm_s, next->v_max_mm_s);
            }
        }
    }
}

/* ============================================================================
 * Compilador Completo de Caminho (`trajectory_compile_path` — Zero Arcos)
 * ========================================================================== */

esp_err_t trajectory_compile_path(const maze_map_t *map,
                                  const maze_path_t *path,
                                  motion_profile_mode_t mode,
                                  float mu_floor,
                                  uint32_t *seq_counter,
                                  motion_segment_t *out_segs,
                                  uint16_t max_segs,
                                  uint16_t *out_count)
{
    (void)mu_floor;
    if ((map == NULL) || (path == NULL) || (out_segs == NULL) || (out_count == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }
    if ((map->size < 2U) || (map->size > MAZE_MAX_SIZE) ||
        (path->length == 0U) || (path->length > MAZE_MAX_PATH_LEN) || (max_segs == 0U)) {
        return ESP_ERR_INVALID_ARG;
    }

    *out_count = 0U;
    const traj_profile_cfg_t cfg = prv_get_profile_cfg(mode);

    /* Caso trivial: já está na célula objetivo */
    if (path->length == 1U) {
        const uint8_t gx = path->cells[0][0];
        const uint8_t gy = path->cells[0][1];
        const maze_dir_t d0 = path->dirs[0];
        const traj_pt_t u0 = prv_dir_vec(d0);
        const bool center_on_env = (mode == PROFILE_FAST_RUN) &&
                                   ((map->goal_count == 1U) || prv_cell_has_confirmed_wall(&map->grid[gx][gy], d0));
        const traj_pt_t p0 = prv_envelope_centered_pt(prv_cell_center(map, gx, gy), u0, center_on_env);
        const motion_seg_type_t end_type = (mode == PROFILE_FAST_RUN) ? SEG_STOP_GOAL : SEG_STRAIGHT;
        return prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                            end_type, p0, p0, 0.0f, 0.0f, &cfg,
                            prv_dir_to_rad(d0), true, true);
    }

    traj_pt_t cur_pos = prv_cell_center(map, path->cells[0][0], path->cells[0][1]);
    uint16_t idx = 0U;
    bool prev_was_pivot = false;

    while (idx < (path->length - 1U)) {
        const maze_dir_t d_cur = path->dirs[idx];

        /* Agrupa todas as células consecutivas na mesma direção retilínea */
        uint16_t turn_idx = idx + 1U;
        while ((turn_idx < (path->length - 1U)) && (path->dirs[turn_idx] == d_cur)) {
            turn_idx++;
        }

        /* Trecho final em linha reta até a meta */
        if (turn_idx >= (path->length - 1U)) {
            const uint16_t last = (uint16_t)(path->length - 1U);
            const uint8_t gx = path->cells[last][0];
            const uint8_t gy = path->cells[last][1];
            const traj_pt_t u = prv_dir_vec(d_cur);
            const bool center_on_env = (mode == PROFILE_FAST_RUN) &&
                                       ((map->goal_count == 1U) || prv_cell_has_confirmed_wall(&map->grid[gx][gy], d_cur));
            const traj_pt_t p_goal = prv_envelope_centered_pt(prv_cell_center(map, gx, gy), u, center_on_env);
            const float len = fmaxf(0.0f, ((p_goal.x - cur_pos.x) * u.x) + ((p_goal.y - cur_pos.y) * u.y));
            float v_cap = fminf(cfg.v_straight_max, prv_min_cell_safe_speed(map, path, idx, last));
            traj_profile_cfg_t cfg_end = cfg;
            if (prev_was_pivot) {
                cfg_end.a_acc = cfg.a_acc * TURN_EXIT_ACCEL_SCALE;
                if (len <= (1.25f * MAZE_CELL_SIZE_MM)) {
                    v_cap = fminf(v_cap, cfg.v_turn_approach);
                }
            }
            const motion_seg_type_t final_type = (mode == PROFILE_FAST_RUN) ? SEG_STOP_GOAL : SEG_STRAIGHT;

            const esp_err_t err = prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                                               final_type, cur_pos, p_goal, len,
                                               v_cap, &cfg_end, prv_dir_to_rad(d_cur), true, true);
            if (err != ESP_OK) {
                return err;
            }
            cur_pos = p_goal;
            break;
        }

        /* Vértice de mudança de direção: avança até o ponto seguro da célula e gira estritamente 90° */
        const uint8_t tx = path->cells[turn_idx][0];
        const uint8_t ty = path->cells[turn_idx][1];
        const maze_cell_t *tc = &map->grid[tx][ty];
        const traj_pt_t u_in = prv_dir_vec(d_cur);
        const traj_pt_t p_corner = prv_cell_center(map, tx, ty);
        const traj_pt_t p_piv = prv_envelope_centered_pt(p_corner, u_in, prv_cell_has_confirmed_wall(tc, d_cur));

        float v_str_cap = fminf(cfg.v_straight_max, prv_min_cell_safe_speed(map, path, idx, turn_idx));
        traj_profile_cfg_t cfg_seg = cfg;
        if (prev_was_pivot) {
            /* Ao sair de um pivô de 90°, atenua a rampa de arrancada e reduz o pico em trechos curtos */
            cfg_seg.a_acc = cfg.a_acc * TURN_EXIT_ACCEL_SCALE;
            if (prv_pt_dist(cur_pos, p_piv) <= (1.25f * MAZE_CELL_SIZE_MM)) {
                v_str_cap = fminf(v_str_cap, cfg.v_turn_approach);
            }
        }
        esp_err_t err = prv_push_straight_stop(out_segs, max_segs, out_count, seq_counter,
                                               &cur_pos, p_piv, d_cur, v_str_cap, &cfg_seg);
        if (err != ESP_OK) {
            return err;
        }

        const maze_dir_t d_next = path->dirs[turn_idx];
        err = prv_push_pivots_90_steps(out_segs, max_segs, out_count, seq_counter,
                                       cur_pos, d_cur, d_next, &cfg);
        if (err != ESP_OK) {
            return err;
        }

        prev_was_pivot = true;
        idx = turn_idx;
    }

    /* Garante término em SEG_STOP_GOAL no perfil Fast Run */
    if ((*out_count > 0U) && (mode == PROFILE_FAST_RUN)) {
        motion_segment_t *tail = &out_segs[*out_count - 1U];
        if (tail->type != SEG_STOP_GOAL) {
            const uint16_t last = (uint16_t)(path->length - 1U);
            const uint8_t gx = path->cells[last][0];
            const uint8_t gy = path->cells[last][1];
            const maze_dir_t arrive_dir = prv_rad_to_dir(tail->target_heading_rad);
            const traj_pt_t u_arr = prv_dir_vec(arrive_dir);
            const bool center_on_env = (map->goal_count == 1U) ||
                                       prv_cell_has_confirmed_wall(&map->grid[gx][gy], arrive_dir);
            const traj_pt_t p_goal = prv_envelope_centered_pt(prv_cell_center(map, gx, gy), u_arr, center_on_env);
            const traj_pt_t p_tail = { tail->end_x_mm, tail->end_y_mm };
            const float dist_g = prv_pt_dist(p_tail, p_goal);
            const esp_err_t err = prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                                               SEG_STOP_GOAL, p_tail, p_goal,
                                               (dist_g > 1.0f) ? dist_g : 0.0f,
                                               (dist_g > 1.0f) ? cfg.v_straight_max : 0.0f,
                                               &cfg, tail->target_heading_rad, true, true);
            if (err != ESP_OK) {
                return err;
            }
        }
    }

    prv_run_forward_backward_pass(out_segs, *out_count);
    ESP_LOGD(TAG, "Compilados %u segmentos (retas + pivôs estritos 90°, mode=%u, cells=%u)",
             (unsigned)*out_count, (unsigned)mode, (unsigned)path->length);
    return ESP_OK;
}

/* ============================================================================
 * Helper Unitário de Exploração / Retorno (Exclusivamente Reta + Pivô 90°)
 * ========================================================================== */

esp_err_t trajectory_build_explore_step(const maze_map_t *map,
                                        uint8_t cur_x, uint8_t cur_y, maze_dir_t cur_dir,
                                        uint8_t next_x, uint8_t next_y, maze_dir_t next_dir,
                                        float cur_pose_x_mm, float cur_pose_y_mm,
                                        float cur_v_mm_s,
                                        bool allow_smooth_arc,
                                        bool stop_at_end,
                                        uint32_t *seq_counter,
                                        motion_segment_t *out_segs,
                                        uint16_t max_segs,
                                        uint16_t *out_count)
{
    /* Ignora intencionalmente arcos contínuos: toda curva usa pivô estacionário estrito de 90°. */
    (void)allow_smooth_arc;

    if ((map == NULL) || (out_segs == NULL) || (out_count == NULL) || (max_segs == 0U)) {
        return ESP_ERR_INVALID_ARG;
    }
    if ((map->size < 2U) || (map->size > MAZE_MAX_SIZE) ||
        (cur_x >= map->size) || (cur_y >= map->size) ||
        (next_x >= map->size) || (next_y >= map->size) ||
        ((uint8_t)cur_dir >= 4U) || ((uint8_t)next_dir >= 4U)) {
        return ESP_ERR_INVALID_ARG;
    }

    *out_count = 0U;
    const traj_profile_cfg_t cfg = prv_get_profile_cfg(PROFILE_EXPLORE);
    const traj_pt_t p_pose = { cur_pose_x_mm, cur_pose_y_mm };
    const traj_pt_t p_cur_center = prv_cell_center(map, cur_x, cur_y);
    const traj_pt_t p_next_center = prv_cell_center(map, next_x, next_y);
    const maze_cell_t *cc = &map->grid[cur_x][cur_y];
    const maze_cell_t *nc = &map->grid[next_x][next_y];

    const float v_safe = fminf(EXPLORE_V_MAX_MM_S, fminf(cc->max_safe_v_mm_s, nc->max_safe_v_mm_s));
    const float v_cur_clamped = prv_clampf(cur_v_mm_s, 0.0f, v_safe);

    /* Reorientação pura na própria célula (1 pivô 90° ou 2 pivôs 90° se 180°) */
    if ((cur_x == next_x) && (cur_y == next_y)) {
        return prv_push_pivots_90_steps(out_segs, max_segs, out_count, seq_counter,
                                        p_pose, cur_dir, next_dir, &cfg);
    }

    /* Deslocamento reto contínuo (mesma direção cardeal) */
    if (next_dir == cur_dir) {
        const traj_pt_t u = prv_dir_vec(next_dir);
        const bool center_on_env = stop_at_end && prv_cell_has_confirmed_wall(nc, next_dir);
        const traj_pt_t p_next_target = prv_envelope_centered_pt(p_next_center, u, center_on_env);
        const float dist = fmaxf(0.0f, ((p_next_target.x - p_pose.x) * u.x) +
                                       ((p_next_target.y - p_pose.y) * u.y));
        const esp_err_t err = prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                                           SEG_STRAIGHT, p_pose, p_next_target,
                                           dist, v_safe, &cfg,
                                           prv_dir_to_rad(next_dir), true, stop_at_end);
        if (err == ESP_OK) {
            motion_segment_t *s = &out_segs[0U];
            s->v_entry_mm_s = v_cur_clamped;
            if (stop_at_end) {
                s->v_exit_mm_s = 0.0f;
            } else {
                const float v_reach = sqrtf((v_cur_clamped * v_cur_clamped) + (2.0f * cfg.a_acc * dist));
                s->v_exit_mm_s = fminf(v_safe, v_reach);
            }
        }
        return err;
    }

    /* Mudança de direção: desacelera gradualmente até o centro, gira 90° macio e acelera suave */
    const float v_turn_cap = fminf(v_safe, cfg.v_turn_approach);
    traj_profile_cfg_t cfg_in = cfg;
    cfg_in.a_dec = cfg.a_dec * TURN_APPROACH_DECEL_SCALE;
    traj_profile_cfg_t cfg_out = cfg;
    cfg_out.a_acc = cfg.a_acc * TURN_EXIT_ACCEL_SCALE;

    const uint8_t turn_diff = (uint8_t)(((uint8_t)next_dir - (uint8_t)cur_dir) & 0x03U);
    const uint16_t min_turn_segs = (turn_diff == 2U) ? 3U : 2U;
    if (max_segs < min_turn_segs) {
        return ESP_ERR_NO_MEM;
    }

    const traj_pt_t u_in = prv_dir_vec(cur_dir);
    traj_pt_t pivot_pt = p_pose;
    const traj_pt_t p_cur_stop = prv_envelope_centered_pt(
        p_cur_center, u_in, prv_cell_has_confirmed_wall(cc, cur_dir));
    const float rem_to_cur = ((p_cur_stop.x - p_pose.x) * u_in.x) + ((p_cur_stop.y - p_pose.y) * u_in.y);

    /* Reduz limiar de 12 mm para 6 mm para manter pivôs estritos bem centrados na célula */
    if ((rem_to_cur > 6.0f) && (max_segs >= (min_turn_segs + 1U))) {
        const esp_err_t err = prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                                           SEG_STRAIGHT, p_pose, p_cur_stop,
                                           rem_to_cur, v_turn_cap, &cfg_in,
                                           prv_dir_to_rad(cur_dir), true, true);
        if (err != ESP_OK) {
            return err;
        }
        out_segs[0U].v_entry_mm_s = fminf(v_cur_clamped, v_turn_cap);
        out_segs[0U].v_exit_mm_s = 0.0f;
        pivot_pt = p_cur_stop;
    }

    esp_err_t err = prv_push_pivots_90_steps(out_segs, max_segs, out_count, seq_counter,
                                             pivot_pt, cur_dir, next_dir, &cfg);
    if (err != ESP_OK) {
        return err;
    }

    const traj_pt_t u_next = prv_dir_vec(next_dir);
    const bool center_next_env = stop_at_end && prv_cell_has_confirmed_wall(nc, next_dir);
    const traj_pt_t p_next_target = prv_envelope_centered_pt(p_next_center, u_next, center_next_env);
    const float fwd_len = fmaxf(0.0f, ((p_next_target.x - pivot_pt.x) * u_next.x) +
                                      ((p_next_target.y - pivot_pt.y) * u_next.y));
    err = prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                       SEG_STRAIGHT, pivot_pt, p_next_target,
                       fwd_len, v_turn_cap, &cfg_out,
                       prv_dir_to_rad(next_dir), true, stop_at_end);
    if (err == ESP_OK) {
        motion_segment_t *last_seg = &out_segs[*out_count - 1U];
        last_seg->v_entry_mm_s = 0.0f;
        if (stop_at_end) {
            last_seg->v_exit_mm_s = 0.0f;
        } else {
            const float v_reach = sqrtf(2.0f * cfg_out.a_acc * fwd_len);
            last_seg->v_exit_mm_s = fminf(v_turn_cap, v_reach);
        }
    }
    return err;
}
