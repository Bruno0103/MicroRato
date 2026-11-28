/**
 * @file drv_drv8833.h
 * @brief Driver de ponte-H dupla DRV8833 sobre periférico MCPWM (ESP-IDF v6.1.0).
 *
 * @details
 * Tabela verdade implementada em modo **Slow Decay (Brake)** para resposta linear
 * de torque e frenagem regenerativa/curto-circuito da armadura:
 * - `u > +1e-3`        : `IN1 = 1`, `IN2 = PWM ativo-LOW` (ciclo `|u|` em forward, `1-|u|` em brake)
 * - `u < -1e-3`        : `IN1 = PWM ativo-LOW`, `IN2 = 1` (ciclo `|u|` em reverse, `1-|u|` em brake)
 * - `|u| < 1e-3`       : `IN1 = 1`, `IN2 = 1` (freio dinâmico Slow Decay)
 * - `enable(false)`    : `nSLEEP = 0` + `IN1 = 0`, `IN2 = 0` (driver em sleep / Hi-Z)
 */

#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Inicializa `PIN_DRV_NSLEEP` em LOW e configura MCPWM Grupo 0 (20–25 kHz).
 *
 * @details
 * Sequência segura de boot:
 * 1. Força `PIN_DRV_NSLEEP` (GPIO4) em **LOW** antes de configurar qualquer saída PWM.
 * 2. Aloca timer MCPWM Grupo 0 com `resolution_hz = 20 MHz` e período exato de
 *    `MOTOR_PWM_FREQ_HZ` (25 kHz -> 800 ticks, ou 20 kHz -> 1000 ticks).
 * 3. Cria 2 operadores, 2 comparadores (`update_cmp_on_tez = 1`) e 4 geradores
 *    (`AIN1=25`, `AIN2=33` [espelhado], `BIN1=26`, `BIN2=32`) inicialmente forçados
 *    em LOW, além de habilitar leitura diagnóstica em `nSLEEP` (GPIO4) e `nFAULT` (GPIO36).
 *
 * @return `ESP_OK` em sucesso ou erro do driver GPIO/MCPWM.
 */
esp_err_t drv_drv8833_init(void);

/**
 * @brief Habilita ou coloca em repouso seguro (`nSLEEP`) a ponte-H DRV8833.
 *
 * @param[in] enable `true` aplica freio Slow Decay `(1, 1)` nas saídas e eleva `nSLEEP = 1`;
 *                   `false` derruba imediatamente `nSLEEP = 0` e força `IN1=0, IN2=0`.
 * @return `ESP_OK` em sucesso ou `ESP_ERR_INVALID_STATE` se não inicializado.
 */
esp_err_t drv_drv8833_enable(bool enable);

/**
 * @brief Aplica comandos normalizados `[-1.0f, +1.0f]` aos motores esquerdo e direito.
 *
 * @note Valores fora de `[-1, +1]` são saturados; valores `NaN`/`Inf` são tratados
 *       por segurança como `0.0f` (freio Slow Decay). Se o driver estiver desabilitado
 *       (`enable == false`), os sinais permanecem em `(0, 0)` com `nSLEEP = 0`.
 *
 * @param[in] u_left  Esforço normalizado do motor esquerdo (`-1.0f .. +1.0f`).
 * @param[in] u_right Esforço normalizado do motor direito (`-1.0f .. +1.0f`).
 * @return `ESP_OK` em sucesso ou `ESP_ERR_INVALID_STATE` se não inicializado.
 */
esp_err_t drv_drv8833_set_motors(float u_left, float u_right);

/**
 * @brief Aciona freio dinâmico Slow Decay (`IN1=1, IN2=1`) em ambos os motores.
 *
 * @note Se o driver estiver em modo sleep (`enable == false`), mantém saídas em `(0, 0)`.
 * @return `ESP_OK` em sucesso ou `ESP_ERR_INVALID_STATE` se não inicializado.
 */
esp_err_t drv_drv8833_brake_all(void);

/**
 * @brief Indica se o estágio de potência está habilitado (`nSLEEP == 1`).
 */
bool drv_drv8833_is_enabled(void);

/**
 * @brief Consulta em tempo real o pino `nFAULT` (nível ativo baixo) do driver DRV8833.
 * @return `true` se o driver está inicializado e `PIN_DRV_NFAULT_OPT` indica falha ativa (nível 0).
 */
bool drv_drv8833_is_nfault_low(void);

#ifdef __cplusplus
}
#endif
