/**
 * @file drv_lsm6ds3.h
 * @brief Driver da IMU LSM6DS3 / LSM6DS3TR-C e tarefa de aquisição I2C0 (IMU 400 Hz + IR Frontal 200 Hz).
 *
 * @details
 * Convenção de referencial acordada com `mm_kinematics`:
 * - Este driver publica `msg_imu_raw_t` em unidades SI (`rad/s` e `m/s²`)
 *   no **referencial nativo do chip LSM6DS3**, sem subtração de bias nem
 *   rotação `R_imu_to_body`. A rotação para o chassi e a translação de corpo
 *   rígido `r_imu_m` são aplicadas posteriormente no estimador EKF (`mm_kinematics`).
 *
 * Configuração física em `I2C_NUM_0` @ 400 kHz:
 * - Endereço sondado automaticamente: `0x6A` (SA0=0) ou `0x6B` (SA0=1)
 * - `WHO_AM_I (0x0F)`: aceita `0x69` (LSM6DS3) ou `0x6A` (LSM6DS3TR-C)
 * - Acelerômetro (`CTRL1_XL = 0x6A`): 416 Hz, ±4g (`0,122 mg/LSB = 0,00119641 m/s²/LSB`)
 * - Giroscópio   (`CTRL2_G  = 0x68`): 416 Hz, ±1000 dps (`35,0 mdps/LSB = 6,108652e-4 rad/s/LSB`)
 * - BDU + incremento automático (`CTRL3_C = 0x44`)
 */

#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "topic_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Sonda, reinicia, valida e configura a IMU LSM6DS3 no barramento `I2C_NUM_0`.
 *
 * @details
 * Idempotente: retorna `ESP_OK` se já inicializada. Evita `i2c_master_probe()`
 * (suscetível a falso `I2C hardware timeout` no ESP32 com ESP-IDF v6.1) e realiza
 * leitura direta do registrador `WHO_AM_I (0x0F)` em `0x6B` e `0x6A` (com
 * recuperação automática do barramento em caso de timeout pontual). Em seguida
 * executa soft reset (`CTRL3_C = 0x01`), aguarda 20 ms e grava os registradores de 416 Hz.
 *
 * @return `ESP_OK` em sucesso, ou código de erro I2C/`ESP_ERR_INVALID_RESPONSE`
 *         caso nenhum endereço responda com `WHO_AM_I` válido (`0x69` ou `0x6A`).
 */
esp_err_t drv_lsm6ds3_init(void);

/**
 * @brief Executa uma leitura burst única de 12 bytes (`0x22..0x2D`) da IMU em unidades SI.
 *
 * @details Também atualiza periodicamente a temperatura interna (`OUT_TEMP_L 0x20..0x21`)
 *          sem impactar o orçamento temporal do ciclo de 400 Hz. Em caso de 3 falhas I2C
 *          consecutivas, dispara `hal_i2c0_recover_bus()`.
 *
 * @param[out] out_msg Estrutura `msg_imu_raw_t` preenchida no referencial nativo do chip.
 * @return `ESP_OK` em sucesso, `ESP_ERR_INVALID_ARG`, `ESP_ERR_INVALID_STATE` ou erro I2C.
 */
esp_err_t drv_lsm6ds3_read_once(msg_imu_raw_t *out_msg);

/**
 * @brief Inicia a tarefa `task_i2c0_imu_front` (Core 1, Prio 9) sincronizada por `esp_timer`.
 *
 * @details
 * Um timer de alta resolução (`esp_timer` periódico de `2500 us` = 400 Hz) notifica
 * a tarefa via `vTaskNotifyGiveFromISR` (quando `CONFIG_ESP_TIMER_SUPPORTS_ISR_DISPATCH_METHOD`
 * estiver ativo; caso contrário via `xTaskNotifyGive`) + `ulTaskNotifyTake`:
 * - Em **todo ciclo (400 Hz)**: se a IMU foi inicializada com sucesso, lê `LSM6DS3`
 *   e publica em `TOPIC_IMU_RAW`.
 * - Em **ciclos alternados (200 Hz)**: se o canal `IR_CH_FRONT` estiver online, chama
 *   `drv_apds9960_read_front()` mesmo em modo degradado sem IMU (diagnóstico/telemetria).
 *
 * @return `ESP_OK` em sucesso ou erro caso nem a IMU nem o APDS frontal estejam ativos,
 *         ou se falhar a criação do timer/task.
 */
esp_err_t drv_lsm6ds3_start_task(void);

/**
 * @brief Retorna o endereço I2C de 7 bits detectado na inicialização (`0x6A` ou `0x6B`, `0` se inativo).
 */
uint8_t drv_lsm6ds3_get_i2c_addr(void);

/**
 * @brief Retorna o valor `WHO_AM_I` detectado (`0x69` ou `0x6A`, `0` se não inicializada).
 */
uint8_t drv_lsm6ds3_get_who_am_i(void);

#ifdef __cplusplus
}
#endif
