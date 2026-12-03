/**
 * @file drv_apds9960.h
 * @brief Driver dos 3 sensores ópticos infravermelhos APDS-9960 (Frontal, Esquerdo, Direito).
 *
 * @details
 * Topologia de barramento:
 * - `IR_CH_FRONT` (`0x39`): barramento `I2C_NUM_0`, amostrado a **200 Hz** pela
 *   tarefa `task_i2c0_imu_front` via `drv_apds9960_read_front()`.
 * - `IR_CH_LEFT` (`0x39`, GPIO5) e `IR_CH_RIGHT` (`0x39`, GPIO15): barramento
 *   `I2C_NUM_1` com SDA-Mux, amostrados a **200 Hz** pela tarefa dedicada
 *   `task_i2c1_ir_sides` (Core 1, Prio 8).
 *
 * Pipeline de robustez contra ruído óptico e falhas de barramento:
 * 1. Timeout I2C de `5 ms`; 3 erros consecutivos disparam bus recovery e reconfiguração.
 * 2. Inspeção de `STATUS (0x93)`: descarta amostras com `PGSAT (bit 6)` ativo e limpa flag.
 * 3. Rejeição de glitches isolados `0x00` ou `0xFF` (exige confirmação em 2 amostras).
 * 4. Filtro mediana de 3 amostras (`med3`) sobre `PDATA`.
 * 5. Linearização não-linear via `calib_ir_curve_t` com compensação de luz ambiente `CDATA`.
 * 6. Gate de inovação cinemática usando a velocidade de `TOPIC_ROBOT_POSE` (aceita salto
 *    brusco de borda de parede somente após confirmação em 2 amostras consecutivas).
 */

#pragma once

#include <stdbool.h>
#include "calib_types.h"
#include "esp_err.h"
#include "topic_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Inicializa e valida os 3 sensores APDS-9960 (`ID 0x92` em `{0xAB, 0xA8, 0x9C, 0x9E}`).
 *
 * @details
 * Chama `hal_i2c_bus_init()` (idempotente), registra os dispositivos nos barramentos
 * `I2C_NUM_0` e `I2C_NUM_1`, verifica o registrador `ID (0x92)` aceitando o chip
 * Broadcom/Avago original (`0xAB`) bem como revisões/clones compatíveis conhecidos
 * (`0xA8`, `0x9C`, `0x9E`), e aplica a configuração de proximidade (`ENABLE=0x05`,
 * `ATIME=0xFF`, `PPULSE=0x47`, `CONTROL=0x44`, `CONFIG2=0x01`, `CONFIG3=0x00`,
 * `POFFSET_UR/DL=0x00`).
 *
 * @return `ESP_OK` se todos os 3 canais forem validados e configurados, ou erro do
 *         primeiro canal que falhar (mantendo diagnóstico detalhado por canal no log).
 */
esp_err_t drv_apds9960_init(void);

/**
 * @brief Informa se um canal específico de sensor IR foi validado e está operacional.
 *
 * @details
 * Permite ao `main` e ao driver `mm_drv_lsm6ds3` desacoplarem a leitura dos sensores
 * que responderam corretamente no boot caso outro periférico (ex.: IMU) falhe,
 * garantindo telemetria e diagnóstico sem afetar o isolamento de falhas críticas.
 *
 * @param[in] ch Canal desejado (`IR_CH_FRONT`, `IR_CH_LEFT` ou `IR_CH_RIGHT`).
 * @return `true` se o canal foi inicializado e configurado com sucesso, `false` caso contrário.
 */
bool drv_apds9960_is_channel_online(ir_channel_t ch);

/**
 * @brief Atualiza em runtime as curvas de calibração dos 3 sensores APDS-9960.
 *
 * @param[in] curves Vetor de 3 curvas indexado por `ir_channel_t` (`FRONT`, `LEFT`, `RIGHT`).
 * @return `ESP_OK` em sucesso, `ESP_ERR_INVALID_ARG` se ponteiro nulo ou parâmetros inválidos.
 */
esp_err_t drv_apds9960_set_calib(const calib_ir_curve_t curves[IR_CH_COUNT]);

/**
 * @brief Reinicia o estado interno dos filtros (med3 e gate cinemático) nos 3 canais.
 *
 * @note Recomendado após recalibração ou reposicionamento abrupto do robô na arena.
 */
void drv_apds9960_reset_filters(void);

/**
 * @brief Lê o canal frontal (`IR_CH_FRONT`), filtra e publica em `TOPIC_IR_DIST` (`front`).
 *
 * @details Projetada para ser invocada a 200 Hz (ciclos alternados do loop de 400 Hz)
 *          pela tarefa `task_i2c0_imu_front` no Core 1.
 *
 * @return `ESP_OK` se leitura/publicação ocorreu normalmente, ou código de erro I2C/status.
 */
esp_err_t drv_apds9960_read_front(void);

/**
 * @brief Inicia a tarefa periódica `task_i2c1_ir_sides` (Core 1, Prio 8, 200 Hz).
 *
 * @details A tarefa lê `IR_CH_LEFT` e `IR_CH_RIGHT` via SDA-Mux usando `xTaskDelayUntil`
 *          com período `TASK_I2C1_PERIOD_MS` (5 ms = 200 Hz) e publica atomicamente
 *          via `topic_bus_pub_ir_sides()`. Idempotente.
 *
 * @return `ESP_OK` em sucesso, `ESP_ERR_INVALID_STATE` se não inicializado ou falha de criação.
 */
esp_err_t drv_apds9960_start_sides_task(void);

/**
 * @brief Obtém a última amostra filtrada armazenada localmente para um canal específico.
 *
 * @param[in]  ch         Canal desejado (`IR_CH_FRONT`, `IR_CH_LEFT`, `IR_CH_RIGHT`).
 * @param[out] out_sample Estrutura de saída para receber a amostra.
 * @return `ESP_OK` em sucesso, `ESP_ERR_INVALID_ARG` ou `ESP_ERR_NOT_FOUND`.
 */
esp_err_t drv_apds9960_get_latest(ir_channel_t ch, ir_sample_t *out_sample);

#ifdef __cplusplus
}
#endif
