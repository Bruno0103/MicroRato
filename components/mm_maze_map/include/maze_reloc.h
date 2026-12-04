/**
 * @file maze_reloc.h
 * @brief Relocalizador topológico-geométrico Bayesiano em grade discreta independente
 *        da distância medida pelos encoders (HMML/Monte Carlo discreto + 3x APDS-9960).
 *
 * @details
 * Quando ocorre colisão física, patinagem severa, engasgo em poste ou queda de leitura
 * dos encoders, a odometria pode posicionar o robô na célula errada do mapa. Este módulo
 * mantém uma distribuição de probabilidade `belief[x][y]` sobre todo o tabuleiro `16x16`:
 * - **Predição topológica (`maze_reloc_predict_move`)**: propaga hipóteses ao longo da
 *   orientação do giroscópio 3D (`move_dir`) respeitando paredes confirmadas do mapa e
 *   modelando incerteza de avanço/parada/rebote sem confiar nos encoders;
 * - **Atualização por assinatura IR (`maze_reloc_update_ir`)**: compara os 3 sensores
 *   APDS-9960 (frontal, esquerdo, direito) contra a topologia já conhecida de cada célula;
 * - **Avaliação e Reconstrução Métrica (`maze_reloc_evaluate`)**: quando detecta
 *   contradição persistente ou é forçado após colisão, identifica a célula vencedora com
 *   margem segura de confiança e reconstrói `(x_mm, y_mm)` puramente com os APDS-9960
 *   (desativando-se com segurança em pistas sem paredes).
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "maze_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Quantidade de assinaturas recentes mantidas no histórico circular do relocalizador. */
#define MAZE_RELOC_HIST_LEN     8U

/**
 * @brief Assinatura instantânea de paredes observadas em uma célula sob orientação `dir`.
 */
typedef struct {
    maze_dir_t heading_dir; /**< Orientação cardeal do robô durante a observação */
    uint8_t valid_mask;     /**< Bit 0: frontal válido, bit 1: esquerdo válido, bit 2: direito válido */
    uint8_t wall_mask;      /**< Bit 0: parede frontal, bit 1: parede esquerda, bit 2: parede direita */
} maze_reloc_sig_t;

/**
 * @brief Contexto Bayesiano persistente de localização discreta no labirinto.
 */
typedef struct {
    float belief[MAZE_MAX_SIZE][MAZE_MAX_SIZE]; /**< Distribuição a posteriori sobre todas as células */
    maze_reloc_sig_t hist[MAZE_RELOC_HIST_LEN]; /**< Histórico circular das últimas 8 assinaturas */
    uint8_t hist_head;                          /**< Próximo slot de escrita no histórico */
    uint8_t hist_count;                         /**< Quantidade de entradas válidas no histórico */
    uint8_t size;                               /**< Dimensão ativa do labirinto (`2..16`) */
    uint8_t last_est_x;                         /**< Última célula X reportada pelo EKF */
    uint8_t last_est_y;                         /**< Última célula Y reportada pelo EKF */
    uint8_t mismatch_streak;                    /**< Contador consecutivo de contradições IR vs mapa */
    bool initialized;                           /**< `true` após inicialização */
} maze_reloc_t;

/**
 * @brief Resultado da avaliação do relocalizador e pose métrica reconstruída.
 */
typedef struct {
    uint8_t best_x;             /**< Célula X mais provável no mapa */
    uint8_t best_y;             /**< Célula Y mais provável no mapa */
    float confidence;           /**< Probabilidade a posteriori máxima `p1 in [0, 1]` */
    float margin;               /**< Margem `p1 - p2` em relação à segunda célula mais provável */
    float fix_x_mm;             /**< Coordenada X reconstruída via mapa + APDS-9960 (mm) */
    float fix_y_mm;             /**< Coordenada Y reconstruída via mapa + APDS-9960 (mm) */
    bool cell_changed;          /**< `true` se `(best_x, best_y)` difere da estimativa atual */
    bool pose_corrected;        /**< `true` se a relocalização foi aprovada pelos limiares */
} maze_reloc_result_t;

/**
 * @brief Reinicia a distribuição de crença concentrando `1,0` na célula de largada.
 */
void maze_reloc_reset(maze_reloc_t *r, uint8_t grid_size, uint8_t start_x, uint8_t start_y);

/**
 * @brief Translada atomicamente toda a grade de crença quando a quiralidade esquerda é resolvida.
 */
void maze_reloc_apply_shift(maze_reloc_t *r, int8_t dx_cells, int8_t dy_cells);

/**
 * @brief Propaga a crença Bayesiana após intenção/estimativa de passo em `move_dir`
 *        sem depender da precisão métrica dos encoders.
 * @param[in,out] r                 Contexto do relocalizador.
 * @param[in]     map               Mapa topológico atual.
 * @param[in]     move_dir          Direção cardeal do movimento vinda da IMU/referência angular.
 * @param[in]     anomaly_occurred  `true` em colisão, patinagem severa ou engasgo (alarga incerteza).
 */
void maze_reloc_predict_move(maze_reloc_t *r,
                             const maze_map_t *map,
                             maze_dir_t move_dir,
                             bool anomaly_occurred);

/**
 * @brief Atualiza a crença Bayesiana comparando os 3 canais APDS-9960 com as paredes do mapa.
 */
void maze_reloc_update_ir(maze_reloc_t *r,
                          const maze_map_t *map,
                          maze_dir_t heading_dir,
                          bool f_valid, bool f_wall,
                          bool l_valid, bool l_wall,
                          bool r_valid, bool r_wall);

/**
 * @brief Avalia se a localização atual contradiz o mapa ou precisa de recuperação pós-colisão
 *        e reconstrói `(fix_x_mm, fix_y_mm)` usando exclusivamente os 3 APDS-9960 e a célula.
 * @return `true` se recomenda correção imediata da pose no EKF (`out->pose_corrected == true`).
 */
bool maze_reloc_evaluate(maze_reloc_t *r,
                         const maze_map_t *map,
                         uint8_t est_x, uint8_t est_y,
                         maze_dir_t heading_dir,
                         float d_front_c_mm, bool f_wall,
                         float d_left_c_mm, bool l_wall,
                         float d_right_c_mm, bool r_wall,
                         bool force_recover,
                         maze_reloc_result_t *out);

#ifdef __cplusplus
}
#endif
