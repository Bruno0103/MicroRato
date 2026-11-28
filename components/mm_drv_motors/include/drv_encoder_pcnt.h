/**
 * @file drv_encoder_pcnt.h
 * @brief Driver de odometria por hardware PCNT em quadratura 4x (ESP-IDF v6.1.0).
 *
 * @details
 * Utiliza duas unidades do periférico Pulse Counter (`driver/pulse_cnt.h`):
 * - **PCNT Unit 0 (Motor Esquerdo)**: `PIN_ENC_L_A` (GPIO13) e `PIN_ENC_L_B` (GPIO14, fases invertidas p/ espelhamento).
 * - **PCNT Unit 1 (Motor Direito)**:  `PIN_ENC_R_A` (GPIO18) e `PIN_ENC_R_B` (GPIO19).
 *
 * Cada unidade combina 2 canais cruzados (bordas de subida/descida de A condicionadas
 * ao nível de B, e vice-versa), atingindo resolução de **4x quadratura**:
 * `ENCODER_CPR_WHEEL = 7 PPR * 4 * N20_GEAR_RATIO` contagens por volta da roda.
 * Acumulação automática em hardware/ISR com `flags.accum_count = 1`, limites
 * `[-30000, +30000]`, watch points registrados antes de `pcnt_unit_enable()`,
 * filtro de glitch `1000 ns` e pull-ups internos habilitados nos 4 pinos.
 */

#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "topic_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Inicializa as duas unidades PCNT (Esquerda e Direita) em quadratura 4x.
 *
 * @details Idempotente: retorna `ESP_OK` se já inicializado.
 * @return `ESP_OK` em sucesso ou código de erro do driver PCNT/GPIO.
 */
esp_err_t drv_encoder_pcnt_init(void);

/**
 * @brief Atualiza o diâmetro efetivo uniforme das duas rodas motrizes para conversão ticks -> mm.
 *
 * @param[in] wheel_diam_mm Diâmetro calibrado da roda em milímetros (faixa válida `5..150 mm`).
 * @return `ESP_OK` em sucesso ou `ESP_ERR_INVALID_ARG` se fora da faixa física.
 */
esp_err_t drv_encoder_pcnt_set_wheel_params(float wheel_diam_mm);

/**
 * @brief Atualiza de forma independente os fatores de escala linear (`mm/tick`) das rodas
 *        esquerda e direita, absorvendo variações individuais de caixa de redução (`20,5 ± 0,3:1`)
 *        e diâmetro real dos pneus (`65–68 mm`).
 *
 * @param[in] mm_per_count_left  Fator da roda esquerda em mm/tick (faixa válida `0.02..2.0`).
 * @param[in] mm_per_count_right Fator da roda direita em mm/tick (faixa válida `0.02..2.0`).
 * @return `ESP_OK` em sucesso ou `ESP_ERR_INVALID_ARG` caso algum parâmetro seja inválido.
 */
esp_err_t drv_encoder_pcnt_set_scale(float mm_per_count_left, float mm_per_count_right);

/**
 * @brief Lê os fatores de escala linear atualmente ativos para esquerda e direita.
 *
 * @param[out] out_left  Ponteiro opcional para o fator `mm/tick` esquerdo.
 * @param[out] out_right Ponteiro opcional para o fator `mm/tick` direito.
 */
void drv_encoder_pcnt_get_scale(float *out_left, float *out_right);

/**
 * @brief Configura a polaridade de contagem de cada encoder (`+1` ou `-1`).
 *
 * @details Útil caso a montagem mecânica espelhada dos motores N20 exija inversão
 *          de sinal em um dos lados para que ambos cresçam no sentido frontal `+X`.
 *
 * @param[in] left_sign  Sinal do encoder esquerdo (`+1` ou `-1`).
 * @param[in] right_sign Sinal do encoder direito (`+1` ou `-1`).
 * @return `ESP_OK` em sucesso ou `ESP_ERR_INVALID_ARG`.
 */
esp_err_t drv_encoder_pcnt_set_signs(int8_t left_sign, int8_t right_sign);

/**
 * @brief Zera os acumuladores de contagem de hardware e software dos dois encoders.
 *
 * @return `ESP_OK` em sucesso ou `ESP_ERR_INVALID_STATE` se não inicializado.
 */
esp_err_t drv_encoder_pcnt_reset_counts(void);

/**
 * @brief Amostra ambos os contadores PCNT, calcula deltas, deslocamentos e velocidades.
 *
 * @details Thread-safe via spinlock interno. Pode ser chamada periodicamente pela
 *          tarefa `task_odom_pcnt` a 1 kHz ou diretamente em rotinas de calibração.
 *
 * @param[out] out Estrutura `msg_odom_raw_t` preenchida com ticks, mm, mm/s e `dt_s`.
 * @return `ESP_OK` em sucesso, `ESP_ERR_INVALID_ARG` ou `ESP_ERR_INVALID_STATE`.
 */
esp_err_t drv_encoder_pcnt_sample(msg_odom_raw_t *out);

/**
 * @brief Inicia a tarefa periódica de amostragem de odometria a 1 kHz (`TASK_CTRL_PERIOD_MS`).
 *
 * @details Cria `task_odom_pcnt` no Core 1 com prioridade 10 usando `xTaskDelayUntil`
 *          e publica `msg_odom_raw_t` em `TOPIC_ODOM_RAW`. Idempotente.
 *
 * @return `ESP_OK` em sucesso, `ESP_ERR_INVALID_STATE` se não inicializado ou `ESP_ERR_NO_MEM`.
 */
esp_err_t drv_encoder_pcnt_start_task(void);

#ifdef __cplusplus
}
#endif
