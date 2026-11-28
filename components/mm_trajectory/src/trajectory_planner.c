/**
 * @file trajectory_planner.c
 * @brief Implementação do compilador de trajetórias contínuas (clotoide, diagonais,
 *        limitação geométrica de raio e Forward–Backward Velocity Pass).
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
#define TRAJ_PI_4_F         0.78539816f
#define TRAJ_3_PI_4_F       2.35619449f

/** @brief Fator de segurança lateral na aderência pneu-piso (`v^2 / R <= 0.75 * mu * g`). */
#define TRAJ_LAT_MU_FACTOR  0.75f
/** @brief Raio mínimo aceitável em mm para curvas contínuas sem degenerar em pivô. */
#define TRAJ_MIN_RADIUS_MM  25.0f

typedef struct {
    float v_straight_max;
    float v_turn90_max;
    float v_turn180_max;
    float v_diag_max;
    float a_acc;
    float a_dec;
    float clothoid_mm;
    bool allow_diag;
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
        cfg.v_turn90_max = FAST_V_TURN_90_MM_S;
        cfg.v_turn180_max = FAST_V_TURN_180_MM_S;
        cfg.v_diag_max = FAST_V_DIAG_MM_S;
        cfg.a_acc = FAST_ACCEL_MM_S2;
        cfg.a_dec = FAST_DECEL_MM_S2;
        cfg.clothoid_mm = TRAJ_CLOTHOID_NOMINAL_MM;
        cfg.allow_diag = true;
    } else if (mode == PROFILE_CALIB) {
        cfg.v_straight_max = 0.5f * EXPLORE_V_MAX_MM_S;
        cfg.v_turn90_max = 0.6f * EXPLORE_V_TURN_MM_S;
        cfg.v_turn180_max = 0.6f * EXPLORE_V_TURN_MM_S;
        cfg.v_diag_max = 0.5f * EXPLORE_V_MAX_MM_S;
        cfg.a_acc = 0.6f * EXPLORE_ACCEL_MM_S2;
        cfg.a_dec = 0.6f * EXPLORE_DECEL_MM_S2;
        cfg.clothoid_mm = 10.0f;
        cfg.allow_diag = false;
    } else {
        cfg.v_straight_max = EXPLORE_V_MAX_MM_S;
        cfg.v_turn90_max = EXPLORE_V_TURN_MM_S;
        cfg.v_turn180_max = EXPLORE_V_TURN_MM_S;
        cfg.v_diag_max = EXPLORE_V_MAX_MM_S;
        cfg.a_acc = EXPLORE_ACCEL_MM_S2;
        cfg.a_dec = EXPLORE_DECEL_MM_S2;
        cfg.clothoid_mm = 10.0f;
        cfg.allow_diag = false;
    }
    return cfg;
}

/**
 * @brief Retorna `true` se a célula possui parede conhecida e confirmada na direção `dir`.
 */
static inline bool prv_cell_has_confirmed_wall(const maze_cell_t *cell, maze_dir_t dir)
{
    const uint8_t bit = (uint8_t)(1U << (uint8_t)dir);
    return ((cell->known_mask & bit) != 0U) && ((cell->walls_mask & bit) != 0U);
}

/**
 * @brief Converte ângulo em radianos para a direção cardeal mais próxima.
 */
static maze_dir_t prv_rad_to_dir(float theta_rad)
{
    const float c = cosf(theta_rad);
    const float s = sinf(theta_rad);
    if (fabsf(c) >= fabsf(s)) {
        return (c >= 0.0f) ? DIR_EAST : DIR_WEST;
    }
    return (s >= 0.0f) ? DIR_NORTH : DIR_SOUTH;
}

/**
 * @brief Calcula o ponto-alvo de parada/pivô centrado no envelope físico do robô.
 * @note  Quando `use_offset` é verdadeiro, recua `-ROBOT_ENVELOPE_OFFSET_X_MM` (16,95 mm)
 *        ao longo de `arrive_vec`, mantendo igual margem frontal e traseira dentro da célula
 *        e garantindo parada 100% no interior da meta (Regra 6.3 X TUR).
 */
static inline traj_pt_t prv_envelope_centered_pt(traj_pt_t cell_center,
                                                 traj_pt_t arrive_vec,
                                                 bool use_offset)
{
    if (!use_offset) {
        return cell_center;
    }
    return (traj_pt_t){
        cell_center.x - ROBOT_ENVELOPE_OFFSET_X_MM * arrive_vec.x,
        cell_center.y - ROBOT_ENVELOPE_OFFSET_X_MM * arrive_vec.y,
    };
}

/**
 * @brief Calcula o raio seguro de curva contínuo aplicando as 3 restrições geométricas
 *        exatas do robô (poste interno a 45°, varredura externa do pneu e limite intercelular).
 *
 * @details
 * 1. **Poste interno a 45° (`margin_post = 5,0 mm`)**: limita o raio máximo `r_post_max`
 *    para que o lado interno dos pneus preserve folga mínima em relação ao vértice interno.
 * 2. **Varredura externa do pneu (`margin_ext = 4,0 mm`)**: resolve a inequação linear fechada
 *    `(R + w_h)^2 + L_tire^2 <= (0.5*min_gap - margin_ext + R)^2` via
 *    `c_eff = (0.5 * min_gap - margin_ext) - 0.5 * ROBOT_WIDTH_MM`, obtendo o raio mínimo
 *    `r_min_ext`. Se `c_eff <= 0` ou `r_min_ext > r_max`, o arco colidiria com a parede externa.
 * 3. **Limite intercelular**: `0.5 * cell_len_mm - 0.5 * clothoid_mm`.
 *
 * @return Raio seguro em `[TRAJ_MIN_RADIUS_MM, r_max]` ou `0.0f` quando a curva deve
 *         degradar em `SEG_STRAIGHT` + `SEG_PIVOT`.
 */
static float prv_compute_safe_radius(const maze_cell_t *cell,
                                     float r_nom_mm,
                                     float cell_len_mm,
                                     float clothoid_mm)
{
    const float margin_post = 5.0f;
    const float margin_ext = 4.0f;
    const float min_gap = fminf(cell->free_gap_x_mm, cell->free_gap_y_mm);
    const float half_w = 0.5f * ROBOT_WIDTH_MM;

    /* 1. Teto geométrico pelo poste interno a 45° */
    const float r_post_max = (0.70710678f * (min_gap - clothoid_mm) - (half_w + margin_post))
                           / 0.41421356f;

    /* 3. Limite intercelular para nunca invadir a célula adjacente */
    const float r_cell_limit = 0.5f * cell_len_mm - 0.5f * clothoid_mm;
    const float r_max = fminf(r_nom_mm, fminf(r_post_max, r_cell_limit));
    if (r_max < TRAJ_MIN_RADIUS_MM) {
        return 0.0f;
    }

    /* 2. Piso geométrico pela varredura externa do pneu (L = ROBOT_TIRE_HALF_LEN_MM) */
    const float c_eff = (0.5f * min_gap - margin_ext) - half_w;
    if (c_eff <= 0.0f) {
        return 0.0f;
    }
    const float l_tire = ROBOT_TIRE_HALF_LEN_MM;
    const float r_min_ext = ((l_tire * l_tire) - (c_eff * c_eff)) / (2.0f * c_eff) - half_w;
    if (r_min_ext > r_max) {
        return 0.0f;
    }

    return fmaxf(TRAJ_MIN_RADIUS_MM, r_max);
}

/**
 * @brief Calcula teto de velocidade segura ao longo de um intervalo `[idx_a .. idx_b]` de células.
 */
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

/**
 * @brief Emite um segmento no vetor de saída verificando capacidade e inicializando campos.
 */
static esp_err_t prv_push_seg(motion_segment_t *out_segs, uint16_t max_segs, uint16_t *count,
                              uint32_t *seq_counter,
                              motion_seg_type_t type,
                              traj_pt_t p_start, traj_pt_t p_end,
                              float length_mm, float radius_mm, float clothoid_mm,
                              float v_max_mm_s, const traj_profile_cfg_t *cfg,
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
    s->radius_mm = fmaxf(0.0f, radius_mm);
    s->clothoid_mm = fmaxf(0.0f, clothoid_mm);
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

/**
 * @brief Emite `SEG_STRAIGHT` apenas se houver avanço positivo significativo (> 1 mm).
 */
static esp_err_t prv_push_straight_if_needed(motion_segment_t *out_segs, uint16_t max_segs,
                                           uint16_t *count, uint32_t *seq_counter,
                                           traj_pt_t *cur_pos, traj_pt_t p_end,
                                           maze_dir_t dir, float v_limit,
                                           const traj_profile_cfg_t *cfg)
{
    const traj_pt_t u = prv_dir_vec(dir);
    const float proj = (p_end.x - cur_pos->x) * u.x + (p_end.y - cur_pos->y) * u.y;
    if (proj <= 1.0f) {
        return ESP_OK;
    }

    const esp_err_t err = prv_push_seg(out_segs, max_segs, count, seq_counter,
                                       SEG_STRAIGHT, *cur_pos, p_end,
                                       proj, 0.0f, 0.0f, v_limit, cfg,
                                       prv_dir_to_rad(dir), true, false);
    if (err == ESP_OK) {
        *cur_pos = p_end;
    }
    return err;
}

/* ============================================================================
 * Forward–Backward Velocity Pass
 * ========================================================================== */

/**
 * @brief Calcula perfis de velocidade dinamicamente viáveis em toda a sequência de segmentos.
 *
 * @details
 * 1. Aplica o teto centrípeto `v_lat <= 0.75 * mu_floor * g` a todo segmento curvo
 *    (`radius_mm > 0`), garantindo `v_max_mm_s <= sqrt(0.75 * mu * g * R)`.
 * 2. **Backward Pass** (`i = N-1 .. 0`): propaga restrições de frenagem para trás:
 *    `v_entry_max = sqrt(v_exit^2 + 2 * a_dec * L)`.
 * 3. **Forward Pass** (`i = 0 .. N-1`): propaga restrições de aceleração para frente:
 *    `v_exit_max = sqrt(v_entry^2 + 2 * a_acc * L)`, assegurando continuidade suave
 *    e `v_exit = 0.0f` nos segmentos marcados com `stop_at_end`.
 */
static void prv_run_forward_backward_pass(motion_segment_t *segs, uint16_t n, float mu_floor)
{
    if ((segs == NULL) || (n == 0U)) {
        return;
    }

    const float g_mm_s2 = GRAVITY_DEFAULT_M_S2 * 1000.0f;
    const float mu_eff = (mu_floor > 0.05f) ? mu_floor : MU_FLOOR_DEFAULT;
    const float a_lat_limit_mm_s2 = TRAJ_LAT_MU_FACTOR * mu_eff * g_mm_s2;

    /* 1. Limite físico lateral nas curvas e inicialização de extremidades */
    for (uint16_t i = 0U; i < n; i++) {
        if (segs[i].radius_mm > 1.0f) {
            const float v_lat_cap = sqrtf(a_lat_limit_mm_s2 * segs[i].radius_mm);
            segs[i].v_max_mm_s = fminf(segs[i].v_max_mm_s, v_lat_cap);
        }

        if ((segs[i].type == SEG_PIVOT) || (segs[i].type == SEG_RECOVERY_BACK)) {
            segs[i].stop_at_end = true;
            segs[i].v_entry_mm_s = 0.0f;
            segs[i].v_exit_mm_s = 0.0f;
        } else {
            segs[i].v_exit_mm_s = segs[i].stop_at_end ? 0.0f : segs[i].v_max_mm_s;
        }
    }

    /* Garante parada final absoluta no último segmento */
    segs[0U].v_entry_mm_s = 0.0f;
    segs[n - 1U].stop_at_end = true;
    segs[n - 1U].v_exit_mm_s = 0.0f;

    /* 2. Backward Pass: garante que todo segmento consegue frear até o próximo */
    for (int32_t i = (int32_t)n - 1; i >= 0; i--) {
        motion_segment_t *cur = &segs[i];
        if ((cur->type == SEG_PIVOT) || (cur->type == SEG_RECOVERY_BACK)) {
            cur->v_entry_mm_s = 0.0f;
            cur->v_exit_mm_s = 0.0f;
        } else {
            if (cur->stop_at_end) {
                cur->v_exit_mm_s = 0.0f;
            }
            const float v_brake = sqrtf(cur->v_exit_mm_s * cur->v_exit_mm_s +
                                        2.0f * cur->a_dec_mm_s2 * cur->length_mm);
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

    /* 3. Forward Pass: garante que o robô consegue acelerar a partir de v_entry */
    segs[0U].v_entry_mm_s = 0.0f;
    for (uint16_t i = 0U; i < n; i++) {
        motion_segment_t *cur = &segs[i];
        if ((cur->type == SEG_PIVOT) || (cur->type == SEG_RECOVERY_BACK)) {
            cur->v_entry_mm_s = 0.0f;
            cur->v_exit_mm_s = 0.0f;
        } else {
            cur->v_entry_mm_s = fminf(cur->v_entry_mm_s, cur->v_max_mm_s);
            const float v_accel = sqrtf(cur->v_entry_mm_s * cur->v_entry_mm_s +
                                        2.0f * cur->a_acc_mm_s2 * cur->length_mm);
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
 * Compilador Completo de Caminho (`trajectory_compile_path`)
 * ========================================================================== */

/**
 * @brief Tenta compilar um trecho diagonal alternado `L-R-L-R` iniciando no vértice `turn_idx`.
 *
 * @details
 * Um corredor diagonal ocorre quando há pelo menos 2 curvas ortogonais seguidas em
 * sentidos opostos (`+1, -1, ...` ou `-1, +1, ...`) em células com vão livre adequado.
 * Projeta os pontos médios das portas de entrada/saída da diagonal e gera:
 * `SEG_STRAIGHT` (até entrada 45°) -> `SEG_DIAG_45` (arco +45°/-45°) ->
 * `SEG_DIAG_45` (reta 45° com `radius=0`) -> `SEG_DIAG_45` (arco retorno ortogonal).
 *
 * @return `true` se o trecho diagonal foi compilado (atualizando `cur_pos` e `out_next_idx`),
 *         `false` se não qualificar ou não couber com folga segura (faz fallback para curva 90°).
 */
static bool prv_try_compile_diagonal(const maze_map_t *map, const maze_path_t *path,
                                     uint16_t turn_idx, const traj_profile_cfg_t *cfg,
                                     motion_segment_t *out_segs, uint16_t max_segs,
                                     uint16_t *count, uint32_t *seq_counter,
                                     traj_pt_t *cur_pos, uint16_t *out_next_idx,
                                     esp_err_t *out_err)
{
    *out_err = ESP_OK;
    if (!cfg->allow_diag || (turn_idx == 0U) || ((turn_idx + 1U) >= (path->length - 1U))) {
        return false;
    }

    const maze_dir_t d_in = path->dirs[turn_idx - 1U];
    const maze_dir_t d1 = path->dirs[turn_idx];
    const int8_t s0 = (int8_t)((((int)d1 - (int)d_in + 4) % 4) == 1 ? 1 : -1);

    /* Conta quantas curvas alternadas (+1, -1, +1, ...) formam a diagonal */
    uint16_t m_end = turn_idx + 1U;
    int8_t expected_sign = (int8_t)(-s0);

    while (m_end < (path->length - 1U)) {
        const maze_dir_t da = path->dirs[m_end - 1U];
        const maze_dir_t db = path->dirs[m_end];
        const uint8_t diff = (uint8_t)(((uint8_t)db - (uint8_t)da) & 0x03U);
        const int8_t cur_sign = (diff == 1U) ? 1 : ((diff == 3U) ? -1 : 0);
        if (cur_sign != expected_sign) {
            break;
        }
        expected_sign = (int8_t)(-expected_sign);
        m_end++;
    }

    /* Precisa de ao menos 2 curvas alternadas (`m_end >= turn_idx + 2`) */
    if (m_end < (turn_idx + 2U)) {
        return false;
    }

    /* Verifica se todas as células do corredor diagonal satisfazem o gate físico ROBOT_CAN_DIAG_45 */
    for (uint16_t i = turn_idx; i <= m_end; i++) {
        const maze_cell_t *c = &map->grid[path->cells[i][0]][path->cells[i][1]];
        const float min_gap = fminf(c->free_gap_x_mm, c->free_gap_y_mm);
        if (((c->flags & CELL_FLAG_DIM_ANOMALY) != 0U) || !ROBOT_CAN_DIAG_45(min_gap)) {
            return false;
        }
    }

    /* Pontos médios das primeira e última portas da diagonal */
    const traj_pt_t c_k = prv_cell_center(map, path->cells[turn_idx][0], path->cells[turn_idx][1]);
    const traj_pt_t c_k1 = prv_cell_center(map, path->cells[turn_idx + 1U][0], path->cells[turn_idx + 1U][1]);
    const traj_pt_t c_m1 = prv_cell_center(map, path->cells[m_end - 1U][0], path->cells[m_end - 1U][1]);
    const traj_pt_t c_m = prv_cell_center(map, path->cells[m_end][0], path->cells[m_end][1]);

    const traj_pt_t m_first = { 0.5f * (c_k.x + c_k1.x), 0.5f * (c_k.y + c_k1.y) };
    const traj_pt_t m_last  = { 0.5f * (c_m1.x + c_m.x), 0.5f * (c_m1.y + c_m.y) };

    const float diag_m_dist = prv_pt_dist(m_first, m_last);
    if (diag_m_dist < 50.0f) {
        return false;
    }

    const traj_pt_t u_diag = { (m_last.x - m_first.x) / diag_m_dist,
                               (m_last.y - m_first.y) / diag_m_dist };
    const traj_pt_t n_diag = { -u_diag.y, u_diag.x };
    const float theta_diag = atan2f(u_diag.y, u_diag.x);

    const traj_pt_t u_in = prv_dir_vec(d_in);
    const bool ends_with_turn = (m_end < (path->length - 1U)) &&
                                (path->dirs[m_end] != path->dirs[m_end - 1U]);
    const maze_dir_t d_out = ends_with_turn ? path->dirs[m_end] : path->dirs[m_end - 1U];
    const traj_pt_t u_out = prv_dir_vec(d_out);

    const float denom_in = u_in.x * n_diag.x + u_in.y * n_diag.y;
    const float denom_out = u_out.x * n_diag.x + u_out.y * n_diag.y;
    if ((fabsf(denom_in) < 0.25f) || (fabsf(denom_out) < 0.25f)) {
        return false;
    }

    const float t_in = ((m_first.x - c_k.x) * n_diag.x + (m_first.y - c_k.y) * n_diag.y) / denom_in;
    const float t_out = ((m_last.x - c_m.x) * n_diag.x + (m_last.y - c_m.y) * n_diag.y) / denom_out;

    const traj_pt_t p_vert_in  = { c_k.x + t_in * u_in.x,   c_k.y + t_in * u_in.y };
    const traj_pt_t p_vert_out = { c_m.x + t_out * u_out.x, c_m.y + t_out * u_out.y };

    /* Verifica orientação relativa entre u_diag e u_out para distinguir saída 45° vs 135° */
    const uint8_t end_turn_diff = ends_with_turn
        ? (uint8_t)(((uint8_t)d_out - (uint8_t)path->dirs[m_end - 1U]) & 0x03U)
        : 0U;
    const float dot_diag_out = u_diag.x * u_out.x + u_diag.y * u_out.y;
    const bool use_diag_135 = ends_with_turn && (end_turn_diff != 2U) && (dot_diag_out < -0.25f);
    if (ends_with_turn && !use_diag_135) {
        return false;
    }

    const float span_diag = (p_vert_out.x - p_vert_in.x) * u_diag.x +
                            (p_vert_out.y - p_vert_in.y) * u_diag.y;
    if (span_diag < 60.0f) {
        return false;
    }

    /* Calcula raios de transição 45° (entrada) e 45° ou 135° (saída) */
    const float tan_pi_8 = 0.41421356f;
    const float tan_3pi_8 = 2.41421356f;
    const float clothoid_d = 0.5f * cfg->clothoid_mm;
    const float avail_in = (p_vert_in.x - cur_pos->x) * u_in.x + (p_vert_in.y - cur_pos->y) * u_in.y;
    if (avail_in < 15.0f) {
        return false;
    }

    float r_in = prv_compute_safe_radius(&map->grid[path->cells[turn_idx][0]][path->cells[turn_idx][1]],
                                         0.5f * MAZE_CELL_SIZE_MM, MAZE_CELL_SIZE_MM, clothoid_d);
    const float r_in_max = ((avail_in - 2.0f) - 0.5f * clothoid_d) / tan_pi_8;
    r_in = fminf(r_in, r_in_max);

    float r_out = r_in;
    float t_len_out = 0.0f;
    if (use_diag_135) {
        /* Em saída fechada 135°, limita R_135 para manter ápice seguro dentro da caixa da curva */
        const float r135_cap = prv_compute_safe_radius(&map->grid[path->cells[m_end][0]][path->cells[m_end][1]],
                                                       70.0f, MAZE_CELL_SIZE_MM, clothoid_d);
        r_out = fminf(70.0f, r135_cap);
        t_len_out = r_out * tan_3pi_8 + 0.5f * clothoid_d;
        /* Também garante espaço antes do próximo centro c_{m+1} */
        const traj_pt_t c_next = prv_cell_center(map, path->cells[m_end + 1U][0], path->cells[m_end + 1U][1]);
        const float avail_out = (c_next.x - p_vert_out.x) * u_out.x +
                                (c_next.y - p_vert_out.y) * u_out.y;
        if ((t_len_out > (avail_out - 5.0f)) || (r_out < TRAJ_MIN_RADIUS_MM)) {
            return false;
        }
    } else {
        t_len_out = r_out * tan_pi_8 + 0.5f * clothoid_d;
    }

    const float t_len_in = r_in * tan_pi_8 + 0.5f * clothoid_d;
    if ((r_in < TRAJ_MIN_RADIUS_MM) || ((t_len_in + t_len_out + 5.0f) > span_diag)) {
        return false;
    }

    const traj_pt_t p_in_start  = { p_vert_in.x - t_len_in * u_in.x,     p_vert_in.y - t_len_in * u_in.y };
    const traj_pt_t p_in_end    = { p_vert_in.x + t_len_in * u_diag.x,   p_vert_in.y + t_len_in * u_diag.y };
    const traj_pt_t p_out_start = { p_vert_out.x - t_len_out * u_diag.x, p_vert_out.y - t_len_out * u_diag.y };
    const traj_pt_t p_out_end   = { p_vert_out.x + t_len_out * u_out.x,  p_vert_out.y + t_len_out * u_out.y };

    const float diag_straight_len = (p_out_start.x - p_in_end.x) * u_diag.x +
                                    (p_out_start.y - p_in_end.y) * u_diag.y;
    if (diag_straight_len < 5.0f) {
        return false;
    }

    const uint16_t end_cell_idx = use_diag_135 ? (uint16_t)(m_end + 1U) : m_end;
    const float v_cell_cap = prv_min_cell_safe_speed(map, path, turn_idx - 1U, end_cell_idx);
    const float v_str_lim = fminf(cfg->v_straight_max, v_cell_cap);
    const float v_diag_lim = fminf(cfg->v_diag_max, v_cell_cap);
    const float v_arc45_lim = fminf(cfg->v_turn90_max * 1.15f, v_diag_lim);
    const float v_arc_out_lim = use_diag_135
                                    ? fminf(cfg->v_turn180_max, v_cell_cap)
                                    : v_arc45_lim;
    const float arc_in_len = TRAJ_PI_4_F * r_in + clothoid_d;
    const float arc_out_len = (use_diag_135 ? TRAJ_3_PI_4_F : TRAJ_PI_4_F) * r_out + clothoid_d;

    /* 1. Reta ortogonal até entrada da curva 45° */
    *out_err = prv_push_straight_if_needed(out_segs, max_segs, count, seq_counter,
                                           cur_pos, p_in_start, d_in, v_str_lim, cfg);
    if (*out_err != ESP_OK) {
        return true;
    }

    /* 2. Arco de entrada 45° (ortogonal -> diagonal) */
    *out_err = prv_push_seg(out_segs, max_segs, count, seq_counter,
                            SEG_DIAG_45, p_in_start, p_in_end,
                            arc_in_len, r_in, clothoid_d,
                            v_arc45_lim, cfg, theta_diag, false, false);
    if (*out_err != ESP_OK) {
        return true;
    }

    /* 3. Trecho reto em diagonal 45° (radius_mm == 0) */
    *out_err = prv_push_seg(out_segs, max_segs, count, seq_counter,
                            SEG_DIAG_45, p_in_end, p_out_start,
                            diag_straight_len, 0.0f, 0.0f,
                            v_diag_lim, cfg, theta_diag, false, false);
    if (*out_err != ESP_OK) {
        return true;
    }

    /* 4. Arco de saída 45° ou 135° (diagonal -> eixo ortogonal `d_out`) */
    *out_err = prv_push_seg(out_segs, max_segs, count, seq_counter,
                            use_diag_135 ? SEG_DIAG_135 : SEG_DIAG_45,
                            p_out_start, p_out_end,
                            arc_out_len, r_out, clothoid_d,
                            v_arc_out_lim, cfg, prv_dir_to_rad(d_out), false, false);
    if (*out_err != ESP_OK) {
        return true;
    }

    *cur_pos = p_out_end;
    *out_next_idx = m_end;
    return true;
}

esp_err_t trajectory_compile_path(const maze_map_t *map,
                                  const maze_path_t *path,
                                  motion_profile_mode_t mode,
                                  float mu_floor,
                                  uint32_t *seq_counter,
                                  motion_segment_t *out_segs,
                                  uint16_t max_segs,
                                  uint16_t *out_count)
{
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
                            end_type, p0, p0, 0.0f, 0.0f, 0.0f, 0.0f, &cfg,
                            prv_dir_to_rad(d0), true, true);
    }

    traj_pt_t cur_pos = prv_cell_center(map, path->cells[0][0], path->cells[0][1]);
    uint16_t idx = 0U;

    while (idx < (path->length - 1U)) {
        const maze_dir_t d_cur = path->dirs[idx];

        /* Encontra o próximo vértice de mudança de direção */
        uint16_t turn_idx = idx + 1U;
        while ((turn_idx < (path->length - 1U)) && (path->dirs[turn_idx] == d_cur)) {
            turn_idx++;
        }

        /* Sem mais curvas até a célula final: fecha segmento reto terminal */
        if (turn_idx >= (path->length - 1U)) {
            const uint16_t last = (uint16_t)(path->length - 1U);
            const uint8_t gx = path->cells[last][0];
            const uint8_t gy = path->cells[last][1];
            const traj_pt_t u = prv_dir_vec(d_cur);
            /* Na corrida rápida, centra parada no envelope do chassi em meta 1x1 ou parede frontal (Regra 6.3 X TUR) */
            const bool center_on_env = (mode == PROFILE_FAST_RUN) &&
                                       ((map->goal_count == 1U) || prv_cell_has_confirmed_wall(&map->grid[gx][gy], d_cur));
            const traj_pt_t p_goal = prv_envelope_centered_pt(prv_cell_center(map, gx, gy), u, center_on_env);
            const float v_cap = fminf(cfg.v_straight_max,
                                      prv_min_cell_safe_speed(map, path, idx, last));
            const float len = fmaxf(0.0f, (p_goal.x - cur_pos.x) * u.x + (p_goal.y - cur_pos.y) * u.y);
            const motion_seg_type_t final_type = (mode == PROFILE_FAST_RUN) ? SEG_STOP_GOAL : SEG_STRAIGHT;

            const esp_err_t err = prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                                               final_type, cur_pos, p_goal, len, 0.0f, 0.0f,
                                               v_cap, &cfg, prv_dir_to_rad(d_cur), true, true);
            if (err != ESP_OK) {
                return err;
            }
            cur_pos = p_goal;
            break;
        }

        const maze_dir_t d_next = path->dirs[turn_idx];
        const uint8_t turn_diff = (uint8_t)(((uint8_t)d_next - (uint8_t)d_cur) & 0x03U);

        /* Caso excepcional: inversão 180° direta no mesmo eixo (beco na partida) */
        if (turn_diff == 2U) {
            const traj_pt_t p_cell = prv_cell_center(map, path->cells[turn_idx][0], path->cells[turn_idx][1]);
            const float v_cap = fminf(cfg.v_straight_max,
                                      prv_min_cell_safe_speed(map, path, idx, turn_idx));
            esp_err_t err = prv_push_straight_if_needed(out_segs, max_segs, out_count, seq_counter,
                                                        &cur_pos, p_cell, d_cur, v_cap, &cfg);
            if (err != ESP_OK) {
                return err;
            }
            err = prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                               SEG_PIVOT, cur_pos, cur_pos, 0.0f, 0.0f, 0.0f, 0.0f, &cfg,
                               prv_dir_to_rad(d_next), false, true);
            if (err != ESP_OK) {
                return err;
            }
            idx = turn_idx;
            continue;
        }

        /* 1. Tenta fundir sequência alternada L-R-L-R em trecho diagonal de 45° */
        uint16_t next_after_diag = turn_idx;
        esp_err_t diag_err = ESP_OK;
        if (prv_try_compile_diagonal(map, path, turn_idx, &cfg, out_segs, max_segs,
                                     out_count, seq_counter, &cur_pos, &next_after_diag,
                                     &diag_err)) {
            if (diag_err != ESP_OK) {
                return diag_err;
            }
            idx = next_after_diag;
            continue;
        }

        /* 2. Verifica se há curva em U de 180° (`SEG_ARC_180`: L-L ou R-R em 2 células adjacentes) */
        bool handled_180 = false;
        if ((turn_idx + 1U) < (path->length - 1U)) {
            const maze_dir_t d_after = path->dirs[turn_idx + 1U];
            const uint8_t diff2 = (uint8_t)(((uint8_t)d_after - (uint8_t)d_next) & 0x03U);
            if (diff2 == turn_diff) {
                const uint8_t x1 = path->cells[turn_idx][0];
                const uint8_t y1 = path->cells[turn_idx][1];
                const uint8_t x2 = path->cells[turn_idx + 1U][0];
                const uint8_t y2 = path->cells[turn_idx + 1U][1];
                const traj_pt_t c1 = prv_cell_center(map, x1, y1);
                const traj_pt_t c2 = prv_cell_center(map, x2, y2);

                const bool along_x = (d_cur == DIR_EAST) || (d_cur == DIR_WEST);
                const float cell_len1 = along_x ? map->grid[x1][y1].width_x_mm : map->grid[x1][y1].length_y_mm;
                const float cell_len2 = along_x ? map->grid[x2][y2].width_x_mm : map->grid[x2][y2].length_y_mm;
                const float cell_len = fminf(cell_len1, cell_len2);

                const float d_sep = prv_pt_dist(c1, c2);
                const float r_u_nom = 0.5f * d_sep;
                const float r_max1 = prv_compute_safe_radius(&map->grid[x1][y1], r_u_nom, cell_len, 0.0f);
                const float r_max2 = prv_compute_safe_radius(&map->grid[x2][y2], r_u_nom, cell_len, 0.0f);

                if (fminf(r_max1, r_max2) >= (0.48f * d_sep)) {
                    const traj_pt_t u_in = prv_dir_vec(d_cur);
                    const float p1_proj = c1.x * u_in.x + c1.y * u_in.y;
                    const float p2_proj = c2.x * u_in.x + c2.y * u_in.y;
                    const float base_proj = fminf(p1_proj, p2_proj) - 0.5f * cell_len;

                    const traj_pt_t p_u_start = {
                        c1.x + (base_proj - p1_proj) * u_in.x,
                        c1.y + (base_proj - p1_proj) * u_in.y
                    };
                    const traj_pt_t p_u_end = {
                        c2.x + (base_proj - p2_proj) * u_in.x,
                        c2.y + (base_proj - p2_proj) * u_in.y
                    };

                    const float avail_u = (p_u_start.x - cur_pos.x) * u_in.x +
                                          (p_u_start.y - cur_pos.y) * u_in.y;
                    if (avail_u >= -2.0f) {
                        const float v_str = fminf(cfg.v_straight_max,
                                                  prv_min_cell_safe_speed(map, path, idx, turn_idx));
                        esp_err_t err = prv_push_straight_if_needed(out_segs, max_segs, out_count,
                                                                    seq_counter, &cur_pos,
                                                                    p_u_start, d_cur, v_str, &cfg);
                        if (err != ESP_OK) {
                            return err;
                        }

                        const float v_u = fminf(cfg.v_turn180_max,
                                                prv_min_cell_safe_speed(map, path, turn_idx, turn_idx + 1U));
                        const float len_u = TRAJ_PI_F * r_u_nom + cfg.clothoid_mm;
                        err = prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                                           SEG_ARC_180, p_u_start, p_u_end,
                                           len_u, r_u_nom, cfg.clothoid_mm,
                                           v_u, &cfg, prv_dir_to_rad(d_after), false, false);
                        if (err != ESP_OK) {
                            return err;
                        }
                        cur_pos = p_u_end;
                        idx = turn_idx + 1U;
                        handled_180 = true;
                    }
                }
            }
        }
        if (handled_180) {
            continue;
        }

        /* 3. Curva suave padrão de 90° (`SEG_ARC_90`) limitada pela folga real da célula */
        const uint8_t tx = path->cells[turn_idx][0];
        const uint8_t ty = path->cells[turn_idx][1];
        const maze_cell_t *tc = &map->grid[tx][ty];
        const traj_pt_t p_corner = prv_cell_center(map, tx, ty);

        const bool in_x = (d_cur == DIR_EAST) || (d_cur == DIR_WEST);
        const float cell_in = in_x ? tc->width_x_mm : tc->length_y_mm;
        const float cell_out = in_x ? tc->length_y_mm : tc->width_x_mm;
        const float cell_min = fminf(cell_in, cell_out);

        float r90 = prv_compute_safe_radius(tc, 0.5f * cell_min, cell_min, cfg.clothoid_mm);
        const traj_pt_t u_in = prv_dir_vec(d_cur);
        const traj_pt_t u_out = prv_dir_vec(d_next);

        /* Garante que o início da clotoide não recue atrás de `cur_pos` */
        const float dist_to_corner = (p_corner.x - cur_pos.x) * u_in.x +
                                     (p_corner.y - cur_pos.y) * u_in.y;
        const float max_tan = fmaxf(0.0f, dist_to_corner - 1.0f);
        const float r_tan_avail = max_tan - 0.5f * cfg.clothoid_mm;

        /* Fallback seguro: se o raio seguro degenerar (célula estreita ou sem tangente),
         * executa reta até o ponto centrado no envelope + pivô estacionário em vez de arco arriscado. */
        if ((r90 < TRAJ_MIN_RADIUS_MM) || (r_tan_avail < TRAJ_MIN_RADIUS_MM)) {
            const traj_pt_t p_piv = prv_envelope_centered_pt(
                p_corner, u_in, prv_cell_has_confirmed_wall(tc, d_cur));
            const float v_str_cap = fminf(cfg.v_straight_max,
                                          prv_min_cell_safe_speed(map, path, idx, turn_idx));
            esp_err_t err = prv_push_straight_if_needed(out_segs, max_segs, out_count, seq_counter,
                                                        &cur_pos, p_piv, d_cur, v_str_cap, &cfg);
            if (err != ESP_OK) {
                return err;
            }
            err = prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                               SEG_PIVOT, cur_pos, cur_pos, 0.0f, 0.0f, 0.0f, 0.0f, &cfg,
                               prv_dir_to_rad(d_next), false, true);
            if (err != ESP_OK) {
                return err;
            }
            idx = turn_idx;
            continue;
        }
        if (r90 > r_tan_avail) {
            r90 = r_tan_avail;
        }

        const float d_tan = r90 + 0.5f * cfg.clothoid_mm;
        const traj_pt_t p_arc_start = { p_corner.x - d_tan * u_in.x, p_corner.y - d_tan * u_in.y };
        const traj_pt_t p_arc_end   = { p_corner.x + d_tan * u_out.x, p_corner.y + d_tan * u_out.y };

        const float v_str_cap = fminf(cfg.v_straight_max,
                                      prv_min_cell_safe_speed(map, path, idx, turn_idx));
        esp_err_t err = prv_push_straight_if_needed(out_segs, max_segs, out_count, seq_counter,
                                                    &cur_pos, p_arc_start, d_cur, v_str_cap, &cfg);
        if (err != ESP_OK) {
            return err;
        }

        const float v_turn_cap = fminf(cfg.v_turn90_max, tc->max_safe_v_mm_s);
        const float arc_len = TRAJ_PI_2_F * r90 + cfg.clothoid_mm;
        err = prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                           SEG_ARC_90, p_arc_start, p_arc_end,
                           arc_len, r90, cfg.clothoid_mm,
                           v_turn_cap, &cfg, prv_dir_to_rad(d_next), false, false);
        if (err != ESP_OK) {
            return err;
        }

        cur_pos = p_arc_end;
        idx = turn_idx;
    }

    /* Garante segmento final `SEG_STOP_GOAL` centrado no envelope em `PROFILE_FAST_RUN` */
    if (*out_count > 0U) {
        const uint16_t last = (uint16_t)(path->length - 1U);
        const uint8_t gx = path->cells[last][0];
        const uint8_t gy = path->cells[last][1];
        motion_segment_t *tail = &out_segs[*out_count - 1U];

        if ((mode == PROFILE_FAST_RUN) && (tail->type != SEG_STOP_GOAL)) {
            const maze_dir_t arrive_dir = prv_rad_to_dir(tail->target_heading_rad);
            const traj_pt_t u_arr = prv_dir_vec(arrive_dir);
            const bool center_on_env = (map->goal_count == 1U) ||
                                       prv_cell_has_confirmed_wall(&map->grid[gx][gy], arrive_dir);
            const traj_pt_t p_goal = prv_envelope_centered_pt(prv_cell_center(map, gx, gy), u_arr, center_on_env);
            if (prv_pt_dist((traj_pt_t){ tail->end_x_mm, tail->end_y_mm }, p_goal) > 1.0f) {
                const esp_err_t err = prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                                                   SEG_STOP_GOAL,
                                                   (traj_pt_t){ tail->end_x_mm, tail->end_y_mm },
                                                   p_goal,
                                                   prv_pt_dist((traj_pt_t){ tail->end_x_mm, tail->end_y_mm }, p_goal),
                                                   0.0f, 0.0f, cfg.v_straight_max, &cfg,
                                                   tail->target_heading_rad, true, true);
                if (err != ESP_OK) {
                    return err;
                }
            } else {
                const esp_err_t err = prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                                                   SEG_STOP_GOAL, p_goal, p_goal,
                                                   0.0f, 0.0f, 0.0f, 0.0f, &cfg,
                                                   tail->target_heading_rad, true, true);
                if (err != ESP_OK) {
                    return err;
                }
            }
        }
    }

    /* Executa Forward–Backward Velocity Pass respeitando atrito lateral e parada na meta */
    prv_run_forward_backward_pass(out_segs, *out_count, mu_floor);

    ESP_LOGD(TAG, "Compilados %u segmentos (mode=%u, cells=%u)",
             (unsigned)*out_count, (unsigned)mode, (unsigned)path->length);
    return ESP_OK;
}

/* ============================================================================
 * Helper Unitário para Exploração e Retorno (`trajectory_build_explore_step`)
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
    const float v_turn = fminf(EXPLORE_V_TURN_MM_S, v_safe);
    const float v_cur_clamped = prv_clampf(cur_v_mm_s, 0.0f, v_safe);

    /* Reorientação pura na própria célula */
    if ((cur_x == next_x) && (cur_y == next_y)) {
        return prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                            SEG_PIVOT, p_pose, p_pose, 0.0f, 0.0f, 0.0f, 0.0f, &cfg,
                            prv_dir_to_rad(next_dir), false, true);
    }

    /* Caso 1: Deslocamento reto contínuo (mesma direção cardeal) */
    if (next_dir == cur_dir) {
        const traj_pt_t u = prv_dir_vec(next_dir);
        const bool center_on_env = stop_at_end && prv_cell_has_confirmed_wall(nc, next_dir);
        const traj_pt_t p_next_target = prv_envelope_centered_pt(p_next_center, u, center_on_env);
        const float dist = fmaxf(0.0f, (p_next_target.x - p_pose.x) * u.x +
                                       (p_next_target.y - p_pose.y) * u.y);
        const esp_err_t err = prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                                           SEG_STRAIGHT, p_pose, p_next_target,
                                           dist, 0.0f, 0.0f, v_safe, &cfg,
                                           prv_dir_to_rad(next_dir), true, stop_at_end);
        if (err == ESP_OK) {
            motion_segment_t *s = &out_segs[0U];
            s->v_entry_mm_s = v_cur_clamped;
            if (stop_at_end) {
                s->v_exit_mm_s = 0.0f;
            } else {
                const float v_reach = sqrtf(v_cur_clamped * v_cur_clamped + 2.0f * cfg.a_acc * dist);
                s->v_exit_mm_s = fminf(v_turn, v_reach);
            }
        }
        return err;
    }

    /* Caso 2: Curva de 90° suave quando o robô está próximo à borda de entrada */
    const uint8_t turn_diff = (uint8_t)(((uint8_t)next_dir - (uint8_t)cur_dir) & 0x03U);
    const traj_pt_t u_in = prv_dir_vec(cur_dir);
    const float offset_along = (p_pose.x - p_cur_center.x) * u_in.x +
                               (p_pose.y - p_cur_center.y) * u_in.y;

    if (allow_smooth_arc && ((turn_diff == 1U) || (turn_diff == 3U)) &&
        (offset_along <= -45.0f) && (max_segs >= 2U)) {
        const float cell_min = fminf(cc->width_x_mm, cc->length_y_mm);
        const float r90 = prv_compute_safe_radius(cc, 0.5f * cell_min, cell_min, cfg.clothoid_mm);
        const float d_tan = r90 + 0.5f * cfg.clothoid_mm;
        const traj_pt_t u_out = prv_dir_vec(next_dir);

        const traj_pt_t p_arc_start = { p_cur_center.x - d_tan * u_in.x, p_cur_center.y - d_tan * u_in.y };
        const traj_pt_t p_arc_end   = { p_cur_center.x + d_tan * u_out.x, p_cur_center.y + d_tan * u_out.y };
        const float dist_to_arc = (p_arc_start.x - p_pose.x) * u_in.x +
                                  (p_arc_start.y - p_pose.y) * u_in.y;

        if ((r90 >= TRAJ_MIN_RADIUS_MM) && (dist_to_arc >= -8.0f)) {
            const float arc_len = TRAJ_PI_2_F * r90 + cfg.clothoid_mm;
            const traj_pt_t arc_s = (dist_to_arc > 2.0f) ? p_pose : p_arc_start;
            esp_err_t err = prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                                         SEG_ARC_90, arc_s, p_arc_end,
                                         arc_len + fmaxf(0.0f, dist_to_arc),
                                         r90, cfg.clothoid_mm, v_turn, &cfg,
                                         prv_dir_to_rad(next_dir), false, false);
            if (err != ESP_OK) {
                return err;
            }
            out_segs[0U].v_entry_mm_s = fminf(v_cur_clamped, v_turn);
            out_segs[0U].v_exit_mm_s = v_turn;

            const float rem_len = fmaxf(0.0f, (p_next_center.x - p_arc_end.x) * u_out.x +
                                              (p_next_center.y - p_arc_end.y) * u_out.y);
            err = prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                               SEG_STRAIGHT, p_arc_end, p_next_center,
                               rem_len, 0.0f, 0.0f, v_safe, &cfg,
                               prv_dir_to_rad(next_dir), true, stop_at_end);
            if (err == ESP_OK) {
                out_segs[1U].v_entry_mm_s = v_turn;
                out_segs[1U].v_exit_mm_s = stop_at_end ? 0.0f : v_turn;
            }
            return err;
        }
    }

    /* Caso 3: Padrão seguro em exploração (pivô estacionário centrado no envelope + reta até próxima célula) */
    if (max_segs < 2U) {
        return ESP_ERR_NO_MEM;
    }

    traj_pt_t pivot_pt = p_pose;
    const traj_pt_t p_cur_stop = prv_envelope_centered_pt(
        p_cur_center, u_in, prv_cell_has_confirmed_wall(cc, cur_dir));
    /* Se o robô ainda precisa alcançar o ponto de parada seguro e há espaço para 3 segmentos,
     * desacelera até p_cur_stop antes de pivotar para maximizar folga frontal de giro. */
    const float rem_to_cur = (p_cur_stop.x - p_pose.x) * u_in.x +
                             (p_cur_stop.y - p_pose.y) * u_in.y;
    if ((rem_to_cur > 15.0f) && (max_segs >= 3U)) {
        const esp_err_t err = prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                                           SEG_STRAIGHT, p_pose, p_cur_stop,
                                           rem_to_cur, 0.0f, 0.0f, v_safe, &cfg,
                                           prv_dir_to_rad(cur_dir), true, true);
        if (err != ESP_OK) {
            return err;
        }
        out_segs[0U].v_entry_mm_s = v_cur_clamped;
        out_segs[0U].v_exit_mm_s = 0.0f;
        pivot_pt = p_cur_stop;
    }

    esp_err_t err = prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                                 SEG_PIVOT, pivot_pt, pivot_pt,
                                 0.0f, 0.0f, 0.0f, 0.0f, &cfg,
                                 prv_dir_to_rad(next_dir), false, true);
    if (err != ESP_OK) {
        return err;
    }

    const traj_pt_t u_next = prv_dir_vec(next_dir);
    const bool center_next_env = stop_at_end && prv_cell_has_confirmed_wall(nc, next_dir);
    const traj_pt_t p_next_target = prv_envelope_centered_pt(p_next_center, u_next, center_next_env);
    const float fwd_len = fmaxf(0.0f, (p_next_target.x - pivot_pt.x) * u_next.x +
                                      (p_next_target.y - pivot_pt.y) * u_next.y);
    err = prv_push_seg(out_segs, max_segs, out_count, seq_counter,
                       SEG_STRAIGHT, pivot_pt, p_next_target,
                       fwd_len, 0.0f, 0.0f, v_safe, &cfg,
                       prv_dir_to_rad(next_dir), true, stop_at_end);
    if (err == ESP_OK) {
        motion_segment_t *last_seg = &out_segs[*out_count - 1U];
        last_seg->v_entry_mm_s = 0.0f;
        if (stop_at_end) {
            last_seg->v_exit_mm_s = 0.0f;
        } else {
            const float v_reach = sqrtf(2.0f * cfg.a_acc * fwd_len);
            last_seg->v_exit_mm_s = fminf(v_turn, v_reach);
        }
    }
    return err;
}
