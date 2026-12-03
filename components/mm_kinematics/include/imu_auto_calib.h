/**
 * @file imu_auto_calib.h
 * @brief Autocalibração 3D arbitrária da IMU, calibração metrológica longa das rodas
 *        (`18 * 16 = 2880 mm`) e ajuste óptico dos sensores APDS-9960 (MicroRato).
 *
 * @details
 * Arquitetura atualizada (compatível com qualquer posição e orientação 3D do sensor):
 * - **Fase 1 (Referências Estáticas)**: captura bias do giroscópio `[bx, by, bz]`,
 *   vetor gravidade estático `[ax, ay, az]` nos 3 eixos do chip e baseline dos IR.
 * - **Fase 2 (Giros no Próprio Eixo `±90°`)**: descobre diretamente no referencial do
 *   chip o vetor unitário exato do eixo de guinada da pista projetado sobre `(x, y, z)`,
 *   elimina qualquer ambiguidade de sinal e calibra `gyro_yaw_scale`.
 * - **Fase 3 (Pulso Linear `±70 mm` + Rotação para Alavanca 3D)**: descobre `+x_b`,
 *   monta `R_imu_to_body ∈ SO(3)`, calcula `g_body[3]` e identifica a posição 3D
 *   arbitrária da IMU (`r_imu_m`) por OLS puro sem prior CAD fixo.
 * - **Fase 4 (APDS-9960 — Margem `5 mm`)**: ajuste Levenberg-Marquardt frontal e
 *   referência lateral/celular contra a geometria padrão `165,0 mm ± 5 mm`.
 * - **Metrologia Longa das Rodas (`2880 mm`)**: percorre `18 * 16 cm` com malha fechada
 *   de rumo compensando derrapagens, tremores e desalinhamentos para determinar os
 *   ticks e voltas exatas do motor N20 100:1 por bloco de 18 cm.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "calib_types.h"
#include "imu_math.h"
#include "topic_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Preenche `calib_blob_t` com parâmetros nominais seguros para N20 100:1 (150 RPM, 7,2–8,4 V).
 */
void imu_auto_calib_init_defaults(calib_blob_t *out_calib);

/**
 * @brief Valida e ativa imediatamente um bloco de calibração em RAM (thread-safe via spinlock).
 */
esp_err_t imu_auto_calib_set_active(const calib_blob_t *calib);

/**
 * @brief Copia atomicamente o bloco de calibração atualmente ativo em RAM.
 */
esp_err_t imu_auto_calib_get_active(calib_blob_t *out_calib);

/**
 * @brief Carrega `calib_v3` da NVS ou ativa os padrões seguros em caso de ausência/corrupção.
 */
esp_err_t imu_auto_calib_load_or_defaults(calib_blob_t *out_calib);

/**
 * @brief Executa o pipeline completo de autocalibração 3D arbitrária da IMU + APDS-9960 e grava em NVS.
 *
 * @warning Aciona os motores nas Fases 2 e 3! O robô deve estar apoiado em piso plano.
 */
esp_err_t imu_auto_calib_run(calib_blob_t *out_calib);

/**
 * @brief Converte uma amostra bruta do chip LSM6DS3 para o referencial do chassi
 *        aplicando `gyro_bias`, matriz `R_imu_to_body`, `gyro_yaw_scale` e `g_body[3]`.
 */
void imu_auto_calib_transform_imu(const msg_imu_raw_t *raw,
                                  float out_gyro_body[3],
                                  float out_accel_body[3]);

/**
 * @brief Converte leituras brutas APDS-9960 (`PDATA`, `CDATA`) em milímetros usando a curva ativa.
 */
float imu_auto_calib_eval_ir_mm(ir_channel_t ch, uint16_t raw_prox, uint16_t raw_amb);

/**
 * @brief Mede e grava o crosstalk (`p_crosstalk`) dos 3 APDS-9960 em campo aberto (`> 220 mm`).
 */
esp_err_t imu_auto_calib_measure_ir_crosstalk(calib_blob_t *out_calib);

/**
 * @brief Calibra os 3 sensores APDS-9960 usando paredes conhecidas de célula X TUR (`165 mm ± 5 mm`).
 *
 * @details
 * Mede os sensores laterais (`LEFT`, `RIGHT`) estaticamente e executa um giro limpo
 * de +90° (e retorno -90°) para expor a parede lateral também ao sensor frontal (`FRONT`)
 * caso haja parede à esquerda/direita ou à frente, calibrando o ganho `alpha` dos 3 canais.
 */
esp_err_t imu_auto_calib_calibrate_ir_cell_ref(calib_blob_t *out_calib);

/**
 * @brief Aplica e persiste em NVS (`calib_v3`) as escalas individuais de encoder por roda.
 */
esp_err_t imu_auto_calib_apply_wheel_scale(float mm_per_count_l,
                                           float mm_per_count_r,
                                           float gear_ratio_eff,
                                           float wheel_diam_mm);

/**
 * @brief Etapa 1 da calibração metrológica longa: conduz o robô por `target_dist_mm`
 *        (padrão `CALIB_WHEEL_LONG_DIST_MM = 2880 mm = 18*16 cm`) coletando amostras de
 *        encoders e IMU para compensar derrapagens, tremores e desalinhamentos.
 *
 * @param[in]  target_dist_mm Distância alvo em mm (se `<= 0`, usa `CALIB_WHEEL_LONG_DIST_MM`).
 * @param[out] out_est_res    Resultado preliminar supondo `actual_dist_mm == target_dist_mm`.
 * @return `ESP_OK` se a corrida foi concluída e há amostras suficientes para consolidação.
 */
esp_err_t imu_auto_calib_drive_wheel_metrology(float target_dist_mm,
                                               wheel_metrology_result_t *out_est_res);

/**
 * @brief Etapa 2 da calibração metrológica longa: finaliza os cálculos sobre a distância
 *        real medida (`actual_measured_mm`), aplica no driver PCNT e salva em NVS (`calib_v3`).
 */
esp_err_t imu_auto_calib_commit_wheel_metrology(float actual_measured_mm,
                                                wheel_metrology_result_t *out_res,
                                                calib_blob_t *out_calib);

#ifdef __cplusplus
}
#endif
