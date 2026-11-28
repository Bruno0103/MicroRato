/**
 * @file imu_auto_calib.h
 * @brief Rotina automática de calibração física, inercial (SO(3) + alavanca),
 *        cinemática e óptica (curvas IR APDS-9960) para o robô MicroRato.
 *
 * @details
 * Executa sequência autônoma em 4 fases sem necessidade de alinhamento manual
 * prévio da placa da IMU no chassi:
 * - **Fase 1 (Repouso 1,0 s)**: valida estabilidade angular (variância < 1e-4 rad²/s²),
 *   estima `gyro_bias[3]`, módulo local da gravidade `g_local` e eixo vertical `+z_b`.
 * - **Fase 2 (Pulso linear +-50 mm)**: aplica pulso controlado com encoders e proteção
 *   frontal por `IR_DIST`, correlacionando aceleração horizontal medida pela IMU com
 *   aceleração dos encoders para descobrir `+x_b` e montar `R_imu_to_body` em SO(3)
 *   (`det = +1`) via ortonormalização de Gram-Schmidt / produto vetorial.
 * - **Fase 3 (Giro in-place +-90°)**: valida polaridade/ganho do yaw frente aos encoders
 *   e estima o vetor alavanca `r_imu_m = [rx, ry, 0]^T` por Mínimos Quadrados (OLS)
 *   fechado usando a equação de corpo rígido em rotação pura.
 * - **Fase 4 (Curvas IR 3x APDS-9960)**: ajusta parâmetros não-lineares de proximidade
 *   via Gauss-Newton (5 iterações com amortecimento e fallback seguro caso não haja
 *   parede próxima) e persiste o `calib_blob_t` validado na NVS.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "calib_types.h"
#include "topic_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Preenche uma estrutura `calib_blob_t` com valores físicos nominais seguros.
 * @param[out] out_calib Ponteiro para a estrutura de destino a ser inicializada.
 */
void imu_auto_calib_init_defaults(calib_blob_t *out_calib);

/**
 * @brief Define o bloco de calibração ativo em RAM utilizado em tempo real pelo
 *        `state_estimator` e demais módulos cinemáticos.
 * @note Operação thread-safe protegida por spinlock (`portMUX_TYPE`) para leitura
 *       determinística no laço de 1 kHz do Core 1.
 * @param[in] calib Ponteiro para o bloco de calibração validado.
 * @return `ESP_OK` se válido e aplicado, ou `ESP_ERR_INVALID_ARG`.
 */
esp_err_t imu_auto_calib_set_active(const calib_blob_t *calib);

/**
 * @brief Obtém uma cópia atômica do bloco de calibração atualmente ativo.
 * @note Caso nenhuma calibração tenha sido carregada ainda, inicializa com padrões seguros.
 * @param[out] out_calib Ponteiro que receberá a cópia do bloco ativo.
 * @return `ESP_OK` em sucesso, ou `ESP_ERR_INVALID_ARG`.
 */
esp_err_t imu_auto_calib_get_active(calib_blob_t *out_calib);

/**
 * @brief Carrega a calibração da NVS (`storage_nvs_load_calib`) ou aplica valores
 *        padrão caso não exista registro válido, ativando-a imediatamente.
 * @param[out] out_calib Opcional (`NULL` permitido); recebe o bloco efetivamente ativado.
 * @return `ESP_OK` se carregou da NVS, `ESP_ERR_NOT_FOUND` se caiu no fallback padrão,
 *         ou erro de NVS/sistema.
 */
esp_err_t imu_auto_calib_load_or_defaults(calib_blob_t *out_calib);

/**
 * @brief Executa a rotina completa de autocalibração em 4 fases e salva na NVS.
 *
 * @warning Esta função aciona os motores via `drv_drv8833_*` durante as Fases 2 e 3!
 *          Certifique-se de que o robô esteja pousado em piso plano dentro da arena
 *          (ou bancada plana livre de quedas) e que o `task_motion_ctrl` esteja inativo
 *          ou cedendo o driver (`STATE_CALIBRATING`).
 *
 * @param[out] out_calib Opcional (`NULL` permitido); recebe o `calib_blob_t` resultante.
 * @return `ESP_OK` em sucesso completo; `ESP_ERR_INVALID_STATE` se houver movimento
 *         durante o repouso; `ESP_ERR_TIMEOUT` se sensores/encoders não responderem.
 */
esp_err_t imu_auto_calib_run(calib_blob_t *out_calib);

/**
 * @brief Transforma uma leitura bruta do chip LSM6DS3 para o referencial do corpo.
 *
 * @details
 * Aplica sequencialmente:
 * 1. Subtração do bias estacionário do giroscópio no referencial do chip:
 *    `\omega_{chip,corr} = \omega_{chip} - b_{gyro}`
 * 2. Rotação ortogonal para o chassi (`+X` frente, `+Y` esquerda, `+Z` cima):
 *    `\omega_{body} = R_{imu\_to\_body} \cdot \omega_{chip,corr}`
 *    `a_{specific,body} = R_{imu\_to\_body} \cdot a_{chip}`
 * 3. Remoção da gravidade local no eixo vertical do corpo:
 *    `a_{linear,body} = a_{specific,body} - [0, 0, g_{local}]^T`
 *
 * @param[in]  raw            Amostra bruta `IMU_RAW` no referencial nativo do chip.
 * @param[out] out_gyro_body  Velocidade angular `[wx, wy, wz]` no corpo em rad/s.
 * @param[out] out_accel_body Aceleração linear `[ax, ay, az]` no ponto da IMU em m/s².
 */
void imu_auto_calib_transform_imu(const msg_imu_raw_t *raw,
                                  float out_gyro_body[3],
                                  float out_accel_body[3]);

/**
 * @brief Converte contagens brutas do APDS-9960 (`PDATA`, `CDATA`) em distância (mm)
 *        utilizando a curva calibrada ativa para o canal informado.
 * @param ch       Canal IR (`IR_CH_FRONT`, `IR_CH_LEFT` ou `IR_CH_RIGHT`).
 * @param raw_prox Contagem bruta de proximidade (`PDATA`).
 * @param raw_amb  Contagem bruta de luz ambiente (`CDATA`).
 * @return Distância estimada entre a face do sensor e o obstáculo em milímetros.
 */
float imu_auto_calib_eval_ir_mm(ir_channel_t ch, uint16_t raw_prox, uint16_t raw_amb);

/**
 * @brief Mede e calibra o crosstalk óptico (`p_crosstalk`) dos 3 sensores APDS-9960 em campo aberto.
 *
 * @details
 * Deve ser executada com o robô parado em área sem paredes próximas (`> 220 mm`). Coleta
 * amostras de `TOPIC_IR_DIST` por `1000 ms`, computa a média de `PDATA` e `CDATA` por canal
 * e atualiza `p_crosstalk = clamp(mean_prox - c_offset - k_amb * mean_amb, 0, 120)`,
 * preservando o valor anterior caso algum canal esteja saturado (`mean_prox >= 230`).
 * Persiste o resultado atualizado na NVS (`calib_v2`).
 *
 * @note Não invoca `drv_apds9960_set_calib()` diretamente para preservar o grafo DAG do CMake;
 *       o chamador (`mm_supervisor`) deve propagar `out_calib->ir` ao driver APDS-9960.
 *
 * @param[out] out_calib Ponteiro opcional que recebe o bloco completo atualizado.
 * @return `ESP_OK` em sucesso, `ESP_ERR_TIMEOUT` se o mutex estiver ocupado ou código NVS/estado.
 */
esp_err_t imu_auto_calib_measure_ir_crosstalk(calib_blob_t *out_calib);

/**
 * @brief Aplica e persiste em NVS (`calib_v2`) as escalas individuais de encoder por roda
 *        medidas na bancada (`mm/tick` esquerdo/direito, razão de redução e diâmetro).
 *
 * @param[in] mm_per_count_l Fator linear da roda esquerda em mm/tick (`0.02..2.0`).
 * @param[in] mm_per_count_r Fator linear da roda direita em mm/tick (`0.02..2.0`).
 * @param[in] gear_ratio_eff Razão de redução medida na caixa N20 (`5.0..200.0`).
 * @param[in] wheel_diam_mm  Diâmetro efetivo equivalente das rodas em mm (`10.0..150.0`).
 * @return `ESP_OK` em sucesso, `ESP_ERR_INVALID_ARG` ou erro de persistência NVS.
 */
esp_err_t imu_auto_calib_apply_wheel_scale(float mm_per_count_l,
                                           float mm_per_count_r,
                                           float gear_ratio_eff,
                                           float wheel_diam_mm);

#ifdef __cplusplus
}
#endif
