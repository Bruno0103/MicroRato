/**
 * @file maze_reloc.c
 * @brief Implementação do filtro discreto de localização topológica e reconstrução
 *        métrica via APDS-9960, independente dos encoders.
 */

#include "maze_reloc.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "robot_params.h"

/* ============================================================================
 * Constantes de Verossimilhança e Segurança Geométrica
 * ========================================================================== */

#define RELOC_LIK_MATCH         0.90f  /**< Aresta conhecida coincide com sensor APDS-9960 */
#define RELOC_LIK_MISMATCH      0.08f  /**< Aresta conhecida contradiz leitura APDS-9960 */
#define RELOC_LIK_UNKNOWN       0.55f  /**< Aresta ainda não mapeada (neutro conservador) */
#define RELOC_FLOOR_MIN         1e-6f  /**< Piso numérico para evitar extinção definitiva */
#define RELOC_FLOOR_VISITED     1e-4f  /**< Piso global em células visitadas para salto pós-colisão */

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
 * @brief Verifica se o mapa já possui paredes internas confirmadas além das bordas artificiais.
 * @note  Garante que o relocalizador jamais atue em área totalmente aberta sem paredes.
 */
static bool prv_map_has_internal_walls(const maze_map_t *map)
{
    if ((map == NULL) || (map->size < 2U)) {
        return false;
    }
    const uint8_t sz = map->size;
    for (uint8_t x = 0U; x < sz; x++) {
        for (uint8_t y = 0U; y < sz; y++) {
            const maze_cell_t *c = &map->grid[x][y];
            for (uint8_t d = 0U; d < 4U; d++) {
                const bool is_border =
                    ((y == 0U) && (d == DIR_SOUTH)) ||
                    ((y == (uint8_t)(sz - 1U)) && (d == DIR_NORTH)) ||
                    ((x == (uint8_t)(sz - 1U)) && (d == DIR_EAST)) ||
                    ((x == 0U) && (d == DIR_WEST));
                if (is_border) {
                    continue;
                }
                if (c->wall_logodds[d] >= 1.2f) {
                    return true;
                }
                /* Suporte também para mapas carregados/sintéticos que preenchem apenas bitmasks */
                const uint8_t bit = (uint8_t)(1U << d);
                if (((c->known_mask & bit) != 0U) && ((c->walls_mask & bit) != 0U)) {
                    return true;
                }
            }
        }
    }
    return false;
}

/**
 * @brief Verifica se há parede confirmada bloqueando a transição a partir de `(x, y, dir)`.
 */
static bool prv_is_blocked_wall(const maze_map_t *map, uint8_t x, uint8_t y, maze_dir_t dir)
{
    const int16_t nx = (int16_t)x + prv_dx(dir);
    const int16_t ny = (int16_t)y + prv_dy(dir);
    if ((nx < 0) || (nx >= (int16_t)map->size) || (ny < 0) || (ny >= (int16_t)map->size)) {
        return true;
    }
    const uint8_t bit = (uint8_t)(1U << (uint8_t)dir);
    const maze_cell_t *c = &map->grid[x][y];
    return ((c->known_mask & bit) != 0U) && ((c->walls_mask & bit) != 0U);
}

static void prv_normalize_belief(float belief[MAZE_MAX_SIZE][MAZE_MAX_SIZE], uint8_t sz)
{
    double sum = 0.0;
    for (uint8_t x = 0U; x < sz; x++) {
        for (uint8_t y = 0U; y < sz; y++) {
            if (!isfinite(belief[x][y]) || (belief[x][y] < 0.0f)) {
                belief[x][y] = 0.0f;
            }
            sum += (double)belief[x][y];
        }
    }
    if (sum <= 1e-12) {
        const float u = 1.0f / (float)((uint16_t)sz * (uint16_t)sz);
        for (uint8_t x = 0U; x < sz; x++) {
            for (uint8_t y = 0U; y < sz; y++) {
                belief[x][y] = u;
            }
        }
        return;
    }
    const float inv = (float)(1.0 / sum);
    for (uint8_t x = 0U; x < sz; x++) {
        for (uint8_t y = 0U; y < sz; y++) {
            belief[x][y] *= inv;
        }
    }
}

/* ============================================================================
 * API Pública do Relocalizador Discreto
 * ========================================================================== */

void maze_reloc_reset(maze_reloc_t *r, uint8_t grid_size, uint8_t start_x, uint8_t start_y)
{
    if (r == NULL) {
        return;
    }
    memset(r, 0, sizeof(*r));
    r->size = (grid_size >= 2U && grid_size <= MAZE_MAX_SIZE) ? grid_size : MAZE_MAX_SIZE;
    if ((start_x < r->size) && (start_y < r->size)) {
        r->belief[start_x][start_y] = 1.0f;
        r->last_est_x = start_x;
        r->last_est_y = start_y;
    } else {
        r->belief[0U][0U] = 1.0f;
    }
    r->initialized = true;
}

void maze_reloc_apply_shift(maze_reloc_t *r, int8_t dx_cells, int8_t dy_cells)
{
    if ((r == NULL) || !r->initialized) {
        return;
    }
    const uint8_t sz = r->size;
    float next_b[MAZE_MAX_SIZE][MAZE_MAX_SIZE];
    memset(next_b, 0, sizeof(next_b));

    for (uint8_t x = 0U; x < sz; x++) {
        for (uint8_t y = 0U; y < sz; y++) {
            const int16_t nx = (int16_t)x + (int16_t)dx_cells;
            const int16_t ny = (int16_t)y + (int16_t)dy_cells;
            if ((nx >= 0) && (nx < (int16_t)sz) && (ny >= 0) && (ny < (int16_t)sz)) {
                next_b[nx][ny] += r->belief[x][y];
            }
        }
    }

    memcpy(r->belief, next_b, sizeof(next_b));
    prv_normalize_belief(r->belief, sz);

    const int16_t lx = (int16_t)r->last_est_x + (int16_t)dx_cells;
    const int16_t ly = (int16_t)r->last_est_y + (int16_t)dy_cells;
    if ((lx >= 0) && (lx < (int16_t)sz)) { r->last_est_x = (uint8_t)lx; }
    if ((ly >= 0) && (ly < (int16_t)sz)) { r->last_est_y = (uint8_t)ly; }
}

void maze_reloc_predict_move(maze_reloc_t *r,
                             const maze_map_t *map,
                             maze_dir_t move_dir,
                             bool anomaly_occurred)
{
    if ((r == NULL) || (map == NULL) || ((uint8_t)move_dir >= 4U)) {
        return;
    }
    const uint8_t sz = map->size;
    if (!r->initialized || (r->size != sz)) {
        maze_reloc_reset(r, sz, map->start_x, map->start_y);
    }

    float next_b[MAZE_MAX_SIZE][MAZE_MAX_SIZE];
    memset(next_b, 0, sizeof(next_b));

    const maze_dir_t rev_dir = (maze_dir_t)(((uint8_t)move_dir + 2U) & 0x03U);
    const int8_t dx = prv_dx(move_dir);
    const int8_t dy = prv_dy(move_dir);

    for (uint8_t x = 0U; x < sz; x++) {
        for (uint8_t y = 0U; y < sz; y++) {
            const float p = r->belief[x][y];
            if (p <= 1e-7f) {
                continue;
            }

            const bool fwd1_blocked = prv_is_blocked_wall(map, x, y, move_dir);
            if (!anomaly_occurred) {
                if (fwd1_blocked) {
                    /* Movimento bloqueado por parede confirmada: permanece na célula */
                    next_b[x][y] += p;
                } else {
                    const uint8_t x1 = (uint8_t)((int16_t)x + dx);
                    const uint8_t y1 = (uint8_t)((int16_t)y + dy);
                    const bool fwd2_blocked = prv_is_blocked_wall(map, x1, y1, move_dir);
                    next_b[x1][y1] += 0.82f * p;
                    next_b[x][y]   += 0.13f * p;
                    if (!fwd2_blocked) {
                        const uint8_t x2 = (uint8_t)((int16_t)x1 + dx);
                        const uint8_t y2 = (uint8_t)((int16_t)y1 + dy);
                        next_b[x2][y2] += 0.05f * p;
                    } else {
                        next_b[x1][y1] += 0.05f * p;
                    }
                }
            } else {
                /* Sob colisão/derrapagem/engasgo: espalha probabilidade entre permanecer,
                 * avançar 1, recuar 1 (rebote) ou ultrapassar 2 blocos sem confiar no encoder. */
                float w_stay = 0.45f;
                float w_fwd1 = fwd1_blocked ? 0.0f : 0.40f;
                float w_back = prv_is_blocked_wall(map, x, y, rev_dir) ? 0.0f : 0.10f;
                float w_fwd2 = (!fwd1_blocked && !prv_is_blocked_wall(map, (uint8_t)((int16_t)x + dx),
                                                                     (uint8_t)((int16_t)y + dy), move_dir))
                                   ? 0.05f : 0.0f;
                const float used = w_stay + w_fwd1 + w_back + w_fwd2;
                w_stay += (1.0f - used);

                next_b[x][y] += w_stay * p;
                if (w_fwd1 > 0.0f) {
                    next_b[(uint8_t)((int16_t)x + dx)][(uint8_t)((int16_t)y + dy)] += w_fwd1 * p;
                }
                if (w_back > 0.0f) {
                    next_b[(uint8_t)((int16_t)x - dx)][(uint8_t)((int16_t)y - dy)] += w_back * p;
                }
                if (w_fwd2 > 0.0f) {
                    next_b[(uint8_t)((int16_t)x + (2 * dx))][(uint8_t)((int16_t)y + (2 * dy))] += w_fwd2 * p;
                }
            }
        }
    }

    /* Sob anomalia ou mapa já conhecido, injeta pequeno piso global nas células visitadas
     * para garantir recuperação mesmo quando um deslize acumulou > 2 blocos de erro. */
    if (anomaly_occurred) {
        for (uint8_t x = 0U; x < sz; x++) {
            for (uint8_t y = 0U; y < sz; y++) {
                if (map->grid[x][y].visited_count > 0U) {
                    next_b[x][y] += RELOC_FLOOR_VISITED;
                }
            }
        }
    }

    memcpy(r->belief, next_b, sizeof(next_b));
    prv_normalize_belief(r->belief, sz);
}

void maze_reloc_update_ir(maze_reloc_t *r,
                          const maze_map_t *map,
                          maze_dir_t heading_dir,
                          bool f_valid, bool f_wall,
                          bool l_valid, bool l_wall,
                          bool r_valid, bool r_wall)
{
    if ((r == NULL) || (map == NULL) || ((uint8_t)heading_dir >= 4U)) {
        return;
    }
    const uint8_t sz = map->size;
    if (!r->initialized || (r->size != sz)) {
        maze_reloc_reset(r, sz, map->start_x, map->start_y);
    }

    /* Registra assinatura recente no histórico circular de 8 posições */
    r->hist[r->hist_head].heading_dir = heading_dir;
    r->hist[r->hist_head].valid_mask = (uint8_t)((f_valid ? 1U : 0U) | (l_valid ? 2U : 0U) | (r_valid ? 4U : 0U));
    r->hist[r->hist_head].wall_mask  = (uint8_t)((f_wall ? 1U : 0U) | (l_wall ? 2U : 0U) | (r_wall ? 4U : 0U));
    r->hist_head = (uint8_t)((r->hist_head + 1U) % MAZE_RELOC_HIST_LEN);
    if (r->hist_count < MAZE_RELOC_HIST_LEN) {
        r->hist_count++;
    }

    if (!f_valid && !l_valid && !r_valid) {
        return;
    }

    const bool has_internal = prv_map_has_internal_walls(map);
    const maze_dir_t dirs[3] = {
        heading_dir,
        (maze_dir_t)(((uint8_t)heading_dir + 3U) & 0x03U),
        (maze_dir_t)(((uint8_t)heading_dir + 1U) & 0x03U)
    };
    const bool valid[3] = { f_valid, l_valid, r_valid };
    const bool obs_w[3] = { f_wall,  l_wall,  r_wall };

    for (uint8_t x = 0U; x < sz; x++) {
        for (uint8_t y = 0U; y < sz; y++) {
            const maze_cell_t *c = &map->grid[x][y];
            float lik = 1.0f;

            for (uint8_t k = 0U; k < 3U; k++) {
                if (!valid[k]) {
                    continue;
                }
                const uint8_t bit = (uint8_t)(1U << (uint8_t)dirs[k]);
                if ((c->known_mask & bit) != 0U) {
                    const bool map_w = (c->walls_mask & bit) != 0U;
                    lik *= (map_w == obs_w[k]) ? RELOC_LIK_MATCH : RELOC_LIK_MISMATCH;
                } else {
                    lik *= RELOC_LIK_UNKNOWN;
                }
            }

            if (has_internal) {
                /* Leve prior favorecendo regiões do mapa já confirmadas/visitadas */
                lik *= (c->visited_count > 0U) ? 1.15f : 0.85f;
            }

            r->belief[x][y] = (r->belief[x][y] * lik) + RELOC_FLOOR_MIN;
        }
    }

    prv_normalize_belief(r->belief, sz);
}

bool maze_reloc_evaluate(maze_reloc_t *r,
                         const maze_map_t *map,
                         uint8_t est_x, uint8_t est_y,
                         maze_dir_t heading_dir,
                         float d_front_c_mm, bool f_wall,
                         float d_left_c_mm, bool l_wall,
                         float d_right_c_mm, bool r_wall,
                         bool force_recover,
                         maze_reloc_result_t *out)
{
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
        out->best_x = est_x;
        out->best_y = est_y;
    }
    if ((r == NULL) || (map == NULL) || (est_x >= map->size) || (est_y >= map->size) ||
        ((uint8_t)heading_dir >= 4U)) {
        return false;
    }

    /* Proteção absoluta em pista sem paredes: jamais altera pose ou inventa deslocamento */
    if (!prv_map_has_internal_walls(map)) {
        r->mismatch_streak = 0U;
        return false;
    }

    const uint8_t sz = map->size;
    if (!r->initialized || (r->size != sz)) {
        maze_reloc_reset(r, sz, est_x, est_y);
    }

    /* Checa se a célula atualmente estimada contradiz leituras confirmadas dos APDS-9960 */
    const maze_cell_t *est_c = &map->grid[est_x][est_y];
    const maze_dir_t dirs[3] = {
        heading_dir,
        (maze_dir_t)(((uint8_t)heading_dir + 3U) & 0x03U),
        (maze_dir_t)(((uint8_t)heading_dir + 1U) & 0x03U)
    };
    const bool obs_w[3] = { f_wall, l_wall, r_wall };
    const bool have_dist[3] = {
        f_wall || (d_front_c_mm > WALL_DETECT_FRONT_THRESH_MM && d_front_c_mm < (SENSOR_IR_MAX_VALID_MM + L_FRONT_MM - 5.0f)),
        l_wall || (d_left_c_mm  > WALL_DETECT_SIDE_THRESH_MM  && d_left_c_mm  < (SENSOR_IR_MAX_VALID_MM + W_SIDE_MM  - 5.0f)),
        r_wall || (d_right_c_mm > WALL_DETECT_SIDE_THRESH_MM  && d_right_c_mm < (SENSOR_IR_MAX_VALID_MM + W_SIDE_MM  - 5.0f))
    };

    bool est_contradicts = false;
    for (uint8_t k = 0U; k < 3U; k++) {
        if (!obs_w[k] && !have_dist[k]) {
            continue;
        }
        const uint8_t bit = (uint8_t)(1U << (uint8_t)dirs[k]);
        if ((est_c->known_mask & bit) != 0U) {
            const bool map_w = (est_c->walls_mask & bit) != 0U;
            if (map_w != obs_w[k]) {
                est_contradicts = true;
                break;
            }
        }
    }

    if (est_contradicts) {
        if (r->mismatch_streak < 250U) {
            r->mismatch_streak++;
        }
    } else {
        r->mismatch_streak = 0U;
    }

    /* Procura célula mais provável `p1` e segunda melhor `p2` */
    float p1 = -1.0f;
    float p2 = -1.0f;
    uint8_t bx = est_x;
    uint8_t by = est_y;

    for (uint8_t x = 0U; x < sz; x++) {
        for (uint8_t y = 0U; y < sz; y++) {
            const float p = r->belief[x][y];
            if (p > p1) {
                p2 = p1;
                p1 = p;
                bx = x;
                by = y;
            } else if (p > p2) {
                p2 = p;
            }
        }
    }
    const float margin = (p2 >= 0.0f) ? (p1 - p2) : p1;

    const bool trigger = force_recover || (r->mismatch_streak >= RELOC_MISMATCH_TRIGGER_CNT);
    const bool strong_conf = (p1 >= RELOC_CONF_MIN) && (margin >= RELOC_MARGIN_MIN);
    const bool recover_conf = force_recover && (p1 >= 0.45f) && (margin >= 0.10f);

    if (!trigger || (!strong_conf && !recover_conf)) {
        if (out != NULL) {
            out->best_x = bx;
            out->best_y = by;
            out->confidence = p1;
            out->margin = margin;
            out->cell_changed = (bx != est_x) || (by != est_y);
        }
        return false;
    }

    /* Reconstrói coordenadas métricas (x, y) dentro de (bx, by) usando APDS-9960 + geometria */
    const maze_cell_t *best_c = &map->grid[bx][by];
    float fix_x = best_c->center_x_mm;
    float fix_y = best_c->center_y_mm;
    const bool axis_is_x = (heading_dir == DIR_EAST) || (heading_dir == DIR_WEST);
    const float nom_gap = axis_is_x ? best_c->free_gap_y_mm : best_c->free_gap_x_mm;
    const float half_gap = 0.5f * nom_gap;

    /* Lateral independente dos encoders */
    bool have_lat = false;
    float e_lat = 0.0f;
    if (l_wall && r_wall) {
        const float gap = d_left_c_mm + d_right_c_mm;
        if ((gap >= (nom_gap - 14.0f)) && (gap <= (nom_gap + 14.0f))) {
            e_lat = 0.5f * (d_right_c_mm - d_left_c_mm);
            have_lat = true;
        }
    } else if (l_wall) {
        e_lat = half_gap - d_left_c_mm;
        have_lat = (fabsf(e_lat) < 22.0f);
    } else if (r_wall) {
        e_lat = d_right_c_mm - half_gap;
        have_lat = (fabsf(e_lat) < 22.0f);
    }

    if (have_lat) {
        switch (heading_dir) {
        case DIR_NORTH: fix_x = best_c->center_x_mm - e_lat; break;
        case DIR_SOUTH: fix_x = best_c->center_x_mm + e_lat; break;
        case DIR_EAST:  fix_y = best_c->center_y_mm + e_lat; break;
        case DIR_WEST:
        default:        fix_y = best_c->center_y_mm - e_lat; break;
        }
    }

    /* Longitudinal independente dos encoders via parede frontal */
    if (f_wall && (d_front_c_mm >= (L_FRONT_MM + 6.0f)) && (d_front_c_mm <= 135.0f)) {
        const float wall_half_t = 0.5f * MAZE_WALL_THICKNESS_MM;
        switch (heading_dir) {
        case DIR_EAST:  fix_x = (((float)bx + 1.0f) * MAZE_CELL_SIZE_MM) - wall_half_t - d_front_c_mm; break;
        case DIR_WEST:  fix_x = ((float)bx * MAZE_CELL_SIZE_MM) + wall_half_t + d_front_c_mm; break;
        case DIR_NORTH: fix_y = (((float)by + 1.0f) * MAZE_CELL_SIZE_MM) - wall_half_t - d_front_c_mm; break;
        case DIR_SOUTH:
        default:        fix_y = ((float)by * MAZE_CELL_SIZE_MM) + wall_half_t + d_front_c_mm; break;
        }
    }

    /* Mantém pose reconstruída estritamente dentro dos limites físicos da célula vencedora */
    const float min_x = ((float)bx * MAZE_CELL_SIZE_MM) + 18.0f;
    const float max_x = (((float)bx + 1.0f) * MAZE_CELL_SIZE_MM) - 18.0f;
    const float min_y = ((float)by * MAZE_CELL_SIZE_MM) + 18.0f;
    const float max_y = (((float)by + 1.0f) * MAZE_CELL_SIZE_MM) - 18.0f;
    fix_x = prv_clampf(fix_x, min_x, max_x);
    fix_y = prv_clampf(fix_y, min_y, max_y);

    const bool changed = (bx != est_x) || (by != est_y);
    if (changed || force_recover) {
        r->last_est_x = bx;
        r->last_est_y = by;
        r->mismatch_streak = 0U;
    }

    if (out != NULL) {
        out->best_x = bx;
        out->best_y = by;
        out->confidence = p1;
        out->margin = margin;
        out->fix_x_mm = fix_x;
        out->fix_y_mm = fix_y;
        out->cell_changed = changed;
        out->pose_corrected = true;
    }
    return true;
}
