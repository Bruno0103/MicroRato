/**
 * @file maze_map.h
 * @brief Mapeamento topológico Bayesiano, resolução de quiralidade e geometria real
 *        das células do labirinto para o robô Micromouse MicroRato (X TUR 2026).
 *
 * @details
 * Este módulo opera sobre a estrutura `maze_map_t` mantida estaticamente em BSS
 * dentro de `mm_topic_bus`, evitando cópias ou alocações de ~15 KB na stack das
 * tarefas FreeRTOS.
 *
 * Funcionalidades principais:
 * - Inicialização determinística da grade `grid[16][16]` com geometria nominal
 *   X TUR (`180 mm` passo, `165 mm` vão livre) e bordas externas da arena.
 * - Atualização probabilística Bayesiana em log-odds (`wall_logodds[4]`) com
 *   espelhamento simétrico na célula vizinha `(nx, ny)` em `(dir + 2) % 4`.
 * - Resolução automática da quiralidade (`HANDEDNESS_RIGHT` vs `HANDEDNESS_LEFT`)
 *   na primeira abertura lateral, incluindo translação atômica da coluna `x=0`
 *   para `x=size-1` e emissão do deslocamento `out_pose_shift_x_mm` para o
 *   estimador de estado (`state_estimator`).
 * - Mapeamento geométrico contínuo (`width_x_mm`, `length_y_mm`, `free_gap_x_mm`,
 *   `free_gap_y_mm`, `center_x_mm`, `center_y_mm`) ajustado à nova tolerância de `±5 mm`,
 *   com sinalização de anomalias (`CELL_FLAG_DIM_ANOMALY` > 5 mm), redução
 *   proporcional de `max_safe_v_mm_s` e detecção de salas abertas 2x2.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "maze_types.h"
#include "topic_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @name Constantes do filtro Bayesiano em log-odds e tolerâncias geométricas */
/** @{ */
/** @brief Saturação máxima/mínima de log-odds por aresta (evita travamento numérico infinito). */
#define MAZE_LOGODDS_MAX            12.0f
/** @brief Log-odds inicial aplicado às bordas externas confirmadas da arena. */
#define MAZE_LOGODDS_BORDER         12.0f
/** @brief Limiar absoluto de confiança para consolidar bit em `known_mask` e `walls_mask`. */
#define MAZE_LOGODDS_CONF_THRESH    1.2f
/** @brief Incremento padrão de evidência log-odds em evento discreto de célula (`CELL_EVENT`). */
#define MAZE_LOGODDS_OBS_EVENT      2.0f
/** @brief Incremento padrão de evidência log-odds em amostragem contínua (100 Hz). */
#define MAZE_LOGODDS_OBS_CONT       0.7f
/** @brief Limite de desvio dimensional (mm) a partir do qual marca `CELL_FLAG_DIM_ANOMALY` (margem ±5 mm). */
#define MAZE_DIM_ANOMALY_THRESH_MM  5.0f
/** @} */

/**
 * @brief Pacote de observações geométricas reais medidas dentro de uma célula.
 *
 * @details
 * Permite atualizar seletivamente o passo medido ao longo do eixo de deslocamento
 * (proveniente do estimador espacial/encoders) e/ou as coordenadas globais das faces
 * internas das paredes detectadas pelos sensores IR APDS-9960.
 */
typedef struct {
    bool has_step_x;              /**< `true` se `step_x_mm` contém medida válida de largura X */
    float step_x_mm;              /**< Passo centro-a-centro ou borda-a-borda medido em X (mm) */
    bool has_step_y;              /**< `true` se `step_y_mm` contém medida válida de comprimento Y */
    float step_y_mm;              /**< Passo centro-a-centro ou borda-a-borda medido em Y (mm) */
    bool has_wall_face[4];        /**< Máscara por direção `[N, E, S, W]` indicando face medida */
    float wall_face_global_mm[4]; /**< Coordenada global da face interna da parede (Y para N/S, X para E/W) */
    bool has_ir_ref_left;         /**< `true` se `ir_ref_left_mm` foi observada no centro da célula */
    float ir_ref_left_mm;         /**< Distância lateral esquerda esperada face-sensor->parede (mm) */
    bool has_ir_ref_right;        /**< `true` se `ir_ref_right_mm` foi observada no centro da célula */
    float ir_ref_right_mm;        /**< Distância lateral direita esperada face-sensor->parede (mm) */
} maze_geom_obs_t;

/**
 * @brief Callback opcional notificado quando a resolução de quiralidade exige
 *        translação imediata da pose global do robô no estimador de estado.
 *
 * @note Invocado fora do mutex do mapa central para evitar inversão de bloqueio
 *       (deadlock) entre `mm_topic_bus` e `mm_kinematics`.
 */
typedef void (*maze_pose_shift_cb_t)(float dx_mm, float dy_mm, void *user_ctx);

/**
 * @brief Callback opcional notificado quando o relocalizador topológico detecta uma
 *        divergência persistente entre os 3 APDS-9960 e a célula atual estimada,
 *        reconstruindo `(x_mm, y_mm)` sem depender dos encoders.
 */
typedef void (*maze_pose_correct_cb_t)(float x_mm, float y_mm, float theta_rad, void *user_ctx);

/**
 * @brief Reinicializa o mapa central do labirinto em BSS com geometria nominal X TUR.
 *
 * @details
 * Configura `grid[16][16]` com passo nominal de `180.0 mm`, vão livre `165.0 mm`,
 * zera todos os log-odds e visitas internos, aplica as paredes externas de borda
 * (`x=0`, `x=size-1`, `y=0`, `y=size-1`), define `handedness = HANDEDNESS_UNKNOWN`,
 * `start = (0, 0)` provisório e preenche `goal_cells` conforme `goal_mode`.
 * Publica automaticamente `MAZE_SUMMARY` ao liberar o mutex central.
 *
 * @param size      Dimensão ativa da arena (`2..MAZE_MAX_SIZE`, tipicamente `6` ou `16`).
 * @param goal_mode Regra da meta (`GOAL_MODE_CENTER` ou `GOAL_MODE_OPPOSITE_CORNER`).
 * @return `ESP_OK` em sucesso, `ESP_ERR_INVALID_ARG` se `size` inválido, ou erro do barramento.
 */
esp_err_t maze_map_reset(uint8_t size, maze_goal_mode_t goal_mode);

/**
 * @brief Atualiza o modo de objetivo (`goal_mode`) do mapa central e recalcula `goal_cells`
 *        respeitando a quiralidade (`handedness`) atualmente resolvida.
 *
 * @details
 * - `GOAL_MODE_CENTER`: zona central 2x2 (para `size` par) ou 1x1 (para `size` ímpar).
 * - `GOAL_MODE_OPPOSITE_CORNER`: `(size-1, size-1)` se `HANDEDNESS_RIGHT`/`UNKNOWN`,
 *   ou `(0, size-1)` se `HANDEDNESS_LEFT` (`start = (size-1, 0)`).
 * Atualiza também os bits `CELL_FLAG_GOAL` em toda a matriz ativa e publica `MAZE_SUMMARY`.
 *
 * @param mode Novo modo de posicionamento do objetivo.
 * @return `ESP_OK` em sucesso, ou erro de acesso ao mapa central.
 */
esp_err_t maze_map_set_goal_mode(maze_goal_mode_t mode);

/**
 * @brief Atualiza de forma Bayesiana (log-odds) uma aresta de parede e sua simétrica na vizinha.
 *
 * @details
 * Soma `+delta_llr` quando `wall_observed == true` ou `-delta_llr` quando `false` em
 * `grid[x][y].wall_logodds[dir]`, satura em `[-MAZE_LOGODDS_MAX, +MAZE_LOGODDS_MAX]`,
 * consolida `walls_mask`/`known_mask` e espelha exatamente para a célula adjacente
 * `(nx, ny)` na direção oposta `(dir + 2) % 4`.
 * Respeita as bordas externas imutáveis da arena, mantendo apenas a borda Oeste de `x=0`
 * flexível enquanto `handedness == HANDEDNESS_UNKNOWN` para permitir detecção da
 * primeira abertura à esquerda.
 *
 * @param map           Ponteiro mutável para `maze_map_t` (já protegido pelo chamador).
 * @param x             Índice X da célula `[0 .. size-1]`.
 * @param y             Índice Y da célula `[0 .. size-1]`.
 * @param dir           Direção cardeal observada (`DIR_NORTH..DIR_WEST`).
 * @param wall_observed `true` se o sensor indicou presença de parede; `false` se abertura.
 * @param llr_magnitude Magnitude positiva da evidência log-odds (`<= 0` usa padrão `MAZE_LOGODDS_OBS_EVENT`).
 * @return `ESP_OK` em sucesso, ou `ESP_ERR_INVALID_ARG` se parâmetros inválidos.
 */
esp_err_t maze_map_update_wall_bayes(maze_map_t *map,
                                     uint8_t x, uint8_t y,
                                     maze_dir_t dir,
                                     bool wall_observed,
                                     float llr_magnitude);

/**
 * @brief Resolve a quiralidade (lateralidade de largada) do labirinto na primeira abertura lateral.
 *
 * @details
 * Quando `map->handedness == HANDEDNESS_UNKNOWN`:
 * - `opening_dir == DIR_EAST`: confirma `HANDEDNESS_RIGHT`, mantém `start=(0,0)`,
 *   trava a borda Oeste de `x=0`, define quina oposta `(size-1, size-1)` e retorna
 *   `*out_pose_shift_x_mm = 0.0f`.
 * - `opening_dir == DIR_WEST`: confirma `HANDEDNESS_LEFT`, executa **translação atômica**
 *   de toda a coluna `x=0` para `x=size-1` (preservando log-odds observados, visitas e
 *   geometria, deslocando `center_x_mm` em `+(size-1)*180 mm` e espelhando a aresta
 *   Oeste com `x=size-2`), restaura `x=0` como coluna ainda não explorada com borda Oeste
 *   travada, atualiza `start=(size-1, 0)`, define quina oposta `(0, size-1)` e retorna
 *   `*out_pose_shift_x_mm = +(float)(size - 1) * MAZE_CELL_SIZE_MM` para corrigir o `state_estimator`.
 *
 * @param[in,out] map                 Ponteiro mutável para o mapa do labirinto.
 * @param[in]     opening_dir         Direção lateral da 1ª abertura (`DIR_EAST` ou `DIR_WEST`).
 * @param[out]    out_pose_shift_x_mm Deslocamento em X (mm) a somar na pose do robô (pode ser `NULL`).
 * @return `ESP_OK` em sucesso (ou se já resolvida), `ESP_ERR_INVALID_ARG` se direção não lateral.
 */
esp_err_t maze_map_resolve_handedness(maze_map_t *map,
                                      maze_dir_t opening_dir,
                                      float *out_pose_shift_x_mm);

/**
 * @brief Atualiza a geometria real medida de uma célula (`±30 mm`), detecta anomalias
 *        dimensionais (> 15 mm) e ajusta proporcionalmente `max_safe_v_mm_s`.
 *
 * @details
 * Atualiza `width_x_mm`, `length_y_mm`, `free_gap_x_mm`, `free_gap_y_mm`, `center_x_mm`
 * e `center_y_mm` via filtragem exponencial suave (EMA) limitada à tolerância construtiva
 * `±MAZE_CONSTRUCT_TOL_MM` (`±30 mm`).
 * Caso qualquer dimensão ou deslocamento de centro supere `15 mm`, marca o bit
 * `CELL_FLAG_DIM_ANOMALY`. Reduz `max_safe_v_mm_s` proporcionalmente à redução da folga
 * lateral útil `(free_gap - ROBOT_WIDTH_MM)` e à severidade do desvio.
 * Também verifica se a vizinhança da célula integra uma sala aberta 2x2 sem paredes internas.
 *
 * @param[in,out] map Ponteiro mutável para `maze_map_t`.
 * @param[in]     x   Índice X da célula `[0 .. size-1]`.
 * @param[in]     y   Índice Y da célula `[0 .. size-1]`.
 * @param[in]     obs Observações geométricas reais medidas para a célula.
 * @return `ESP_OK` em sucesso, ou `ESP_ERR_INVALID_ARG` se parâmetros inválidos.
 */
esp_err_t maze_map_update_geometry(maze_map_t *map,
                                   uint8_t x, uint8_t y,
                                   const maze_geom_obs_t *obs);

/**
 * @brief Verifica se o bloco 2x2 com canto Sudoeste em `(base_x, base_y)` forma uma
 *        sala aberta 2x2 confirmada (todas as 4 arestas internas conhecidas e livres).
 *
 * @param map    Ponteiro `const` para o mapa.
 * @param base_x Coordenada X inferior-esquerda do bloco `[0 .. size-2]`.
 * @param base_y Coordenada Y inferior-esquerda do bloco `[0 .. size-2]`.
 * @return `true` se todas as 4 paredes internas entre as 4 células são conhecidas como ausentes.
 */
bool maze_map_is_open_2x2(const maze_map_t *map, uint8_t base_x, uint8_t base_y);

/**
 * @brief Procura a primeira sala aberta 2x2 confirmada no labirinto.
 *
 * @param[in]  map        Ponteiro `const` para o mapa.
 * @param[out] out_base_x Recebe o índice X do canto Sudoeste da sala (pode ser `NULL`).
 * @param[out] out_base_y Recebe o índice Y do canto Sudoeste da sala (pode ser `NULL`).
 * @return `true` se ao menos uma sala aberta 2x2 sem paredes internas foi confirmada.
 */
bool maze_map_find_open_2x2(const maze_map_t *map, uint8_t *out_base_x, uint8_t *out_base_y);

/**
 * @brief Registra callback invocado quando `task_mapper` resolve quiralidade esquerda
 *        e gera translação `dx_mm` para corrigir o `state_estimator`.
 *
 * @param cb       Ponteiro da função callback (`NULL` remove o registro).
 * @param user_ctx Contexto opaco repassado ao callback.
 * @return `ESP_OK`.
 */
esp_err_t maze_map_register_pose_shift_cb(maze_pose_shift_cb_t cb, void *user_ctx);

/**
 * @brief Registra callback invocado quando `task_mapper` realiza relocalização
 *        topológico-geométrica autônoma em mapa com paredes.
 */
esp_err_t maze_map_register_pose_correct_cb(maze_pose_correct_cb_t cb, void *user_ctx);

/**
 * @brief Executa tentativa explícita de relocalização no mapa (ex.: após colisão ou
 *        derrapagem severa) utilizando os 3 sensores APDS-9960 e o filtro discreto,
 *        reconstruindo `(out_x_mm, out_y_mm)` independentemente da distância dos encoders.
 *
 * @param[in]  pose          Pose atual publicada pelo estimador.
 * @param[in]  d_front_c_mm  Distância compensada frontal do eixo à parede (mm).
 * @param[in]  f_wall        `true` se parede frontal presente.
 * @param[in]  d_left_c_mm   Distância compensada lateral esquerda do eixo à parede (mm).
 * @param[in]  l_wall        `true` se parede esquerda presente.
 * @param[in]  d_right_c_mm  Distância compensada lateral direita do eixo à parede (mm).
 * @param[in]  r_wall        `true` se parede direita presente.
 * @param[in]  force_recover `true` após incidente físico para forçar avaliação imediata.
 * @param[out] out_x_mm      Coordenada X reconstruída em mm.
 * @param[out] out_y_mm      Coordenada Y reconstruída em mm.
 * @param[out] out_cx        Célula X mais provável encontrada.
 * @param[out] out_cy        Célula Y mais provável encontrada.
 * @return `true` se o filtro topológico aprovou a correção de pose com confiança suficiente.
 */
bool maze_map_try_relocalize(const msg_robot_pose_t *pose,
                             float d_front_c_mm, bool f_wall,
                             float d_left_c_mm, bool l_wall,
                             float d_right_c_mm, bool r_wall,
                             bool force_recover,
                             float *out_x_mm, float *out_y_mm,
                             uint8_t *out_cx, uint8_t *out_cy);

/**
 * @brief Consome (e zera atomicamente) qualquer deslocamento pendente de pose gerado
 *        por resolução de quiralidade caso nenhum callback tenha sido usado.
 *
 * @param[out] out_dx_mm Recebe deslocamento X acumulado em mm.
 * @param[out] out_dy_mm Recebe deslocamento Y acumulado em mm.
 * @return `true` se havia deslocamento pendente não-nulo; `false` caso contrário.
 */
bool maze_map_consume_pending_pose_shift(float *out_dx_mm, float *out_dy_mm);

/**
 * @brief Cria e inicia a tarefa `task_mapper` (Core 0, Prioridade 6, período `TASK_NAV_PERIOD_MS`).
 *
 * @details
 * A tarefa consome `CELL_EVENT` (FIFO), `ROBOT_POSE` e `IR_DIST` apenas quando o
 * sistema está em `STATE_EXPLORING` ou `STATE_RETURNING_HOME` (evitando poluir o mapa
 * durante `STATE_ARMED_EXPLORE`, calibração ou aceno de largada). Atualiza o mapa
 * central em BSS via `topic_bus_maze_acquire_write` / `topic_bus_maze_release_write(true)`
 * usando temporização determinística com `xTaskDelayUntil()`.
 * Idempotente: chamadas repetidas após início retornam `ESP_OK`.
 *
 * @return `ESP_OK` em sucesso, ou `ESP_ERR_INVALID_STATE` se falhar criação da task.
 */
esp_err_t maze_map_start_task(void);

#ifdef __cplusplus
}
#endif
