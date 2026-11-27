/**
 * @file trajectory_planner.h
 * @brief Compilador de trajetórias contínuas (`motion_segment_t`) com clotoide,
 *        diagonais alternadas, limite de raio por folga real e Forward–Backward Pass.
 *
 * @details
 * Responsabilidades:
 * 1. Converter a sequência discreta `maze_path_t` somada aos centros e vãos reais
 *    medidos em `maze_map_t` (`center_x_mm`, `center_y_mm`, `free_gap_x_mm`,
 *    `free_gap_y_mm`, `max_safe_v_mm_s`) em segmentos geométricos contínuos.
 * 2. Fundir retas colineares (`SEG_STRAIGHT`), reconhecer trechos diagonais
 *    alternados `L-R-L-R` (`SEG_DIAG_45` / `SEG_DIAG_135`), suavizar curvas de 90°
 *    (`SEG_ARC_90`) e 180° (`SEG_ARC_180`) com espiral de Euler (clotoide nominal
 *    de `15.0 mm`) e raio limitado pela folga real da célula.
 * 3. Executar **Forward–Backward Velocity Pass** garantindo aceleração lateral
 *    `v_lat <= 0.75 * mu_floor * g` em todas as curvas e parada absoluta no centro
 *    da meta (`SEG_STOP_GOAL`, `v_exit_mm_s = 0.0f`, `stop_at_end = true`) em
 *    `PROFILE_FAST_RUN` conforme Regra 6.3 do torneio X TUR.
 * 4. Fornecer `trajectory_build_explore_step()` para geração incremental de passos
 *    unitários durante `STATE_EXPLORING` e `STATE_RETURNING_HOME`.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "maze_types.h"
#include "motion_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Comprimento nominal padrão da transição em clotoide (espiral de Euler) em mm. */
#define TRAJ_CLOTHOID_NOMINAL_MM    15.0f

/** @brief Margem de segurança geométrica subtraída do raio máximo admissível de curva (mm). */
#define TRAJ_CORNER_MARGIN_MM       10.0f

/**
 * @brief Compila uma rota discreta `maze_path_t` em uma sequência contínua de
 *        primitivas `motion_segment_t` com perfil de velocidade viável (Forward–Backward).
 *
 * @param[in]     map         Ponteiro `const` para o mapa contendo geometria e vãos reais.
 * @param[in]     path        Caminho discreto produzido por `solver_dijkstra_weighted()`.
 * @param[in]     mode        Perfil cinemático (`PROFILE_EXPLORE`, `PROFILE_FAST_RUN` ou `PROFILE_CALIB`).
 * @param[in]     mu_floor    Coeficiente de atrito pneu-piso estimado (`<= 0` usa `MU_FLOOR_DEFAULT`).
 * @param[in,out] seq_counter Contador monotônico de `seq_id` incrementado a cada segmento (pode ser `NULL`).
 * @param[out]    out_segs    Vetor de saída pré-alocado pelo chamador.
 * @param[in]     max_segs    Capacidade máxima do vetor `out_segs`.
 * @param[out]    out_count   Quantidade efetiva de segmentos preenchidos em `out_segs`.
 * @return `ESP_OK` em sucesso, `ESP_ERR_INVALID_ARG` ou `ESP_ERR_NO_MEM` se `max_segs` insuficiente.
 */
esp_err_t trajectory_compile_path(const maze_map_t *map,
                                  const maze_path_t *path,
                                  motion_profile_mode_t mode,
                                  float mu_floor,
                                  uint32_t *seq_counter,
                                  motion_segment_t *out_segs,
                                  uint16_t max_segs,
                                  uint16_t *out_count);

/**
 * @brief Constrói de 1 a 2 segmentos unitários para um passo de exploração ou retorno.
 *
 * @details
 * Permite ao `supervisor` / `nav_planner` avançar passo-a-passo sem alocar caminhos
 * inteiros na stack:
 * - Se `next_dir == cur_dir`: gera 1 `SEG_STRAIGHT` até o centro real de `(next_x, next_y)`,
 *   com `v_exit_mm_s = 0` se `stop_at_end == true` ou velocidade de passagem caso contínuo.
 * - Se `next_dir != cur_dir`:
 *   - Se `allow_smooth_arc == true`, curva for de 90° e o robô ainda estiver próximo
 *     à borda de entrada de `(cur_x, cur_y)`, gera `SEG_ARC_90` + `SEG_STRAIGHT`.
 *   - Caso contrário (robô no centro da célula ou meia-volta 180°), gera `SEG_PIVOT`
 *     até `next_dir` seguido de `SEG_STRAIGHT` até `(next_x, next_y)`.
 *
 * @param[in]     map              Ponteiro `const` para o mapa.
 * @param[in]     cur_x            Índice X da célula atual.
 * @param[in]     cur_y            Índice Y da célula atual.
 * @param[in]     cur_dir          Orientação cardeal atual do robô.
 * @param[in]     next_x           Índice X da próxima célula.
 * @param[in]     next_y           Índice Y da próxima célula.
 * @param[in]     next_dir         Orientação cardeal da transição até `(next_x, next_y)`.
 * @param[in]     cur_pose_x_mm    Posição X atual do robô em mm.
 * @param[in]     cur_pose_y_mm    Posição Y atual do robô em mm.
 * @param[in]     cur_v_mm_s       Velocidade linear atual do robô em mm/s.
 * @param[in]     allow_smooth_arc `true` permite arco suave de 90° quando na entrada da célula.
 * @param[in]     stop_at_end      `true` exige velocidade final nula no centro da célula destino.
 * @param[in,out] seq_counter      Contador monotônico de `seq_id` (pode ser `NULL`).
 * @param[out]    out_segs         Buffer de saída (`max_segs >= 2` recomendado).
 * @param[in]     max_segs         Capacidade máxima de `out_segs`.
 * @param[out]    out_count        Quantidade de segmentos gerados (`1` ou `2`).
 * @return `ESP_OK` em sucesso, `ESP_ERR_INVALID_ARG` ou `ESP_ERR_NO_MEM`.
 */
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
                                        uint16_t *out_count);

#ifdef __cplusplus
}
#endif
