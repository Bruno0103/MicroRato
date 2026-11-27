/**
 * @file drv_ws2812_rmt.h
 * @brief Driver RMT TX para o LED RGB endereçável onboard XL-0807RGBC-WS2812B (ESP-IDF v6.1.0).
 *
 * @details
 * Características de hardware e temporização (datasheet `XL-0807RGBC-WS2812B.pdf`):
 * - Pino físico: `PIN_RGB_WS2812` (`GPIO27`)
 * - Resolução RMT TX: `10 MHz` (`100 ns` = `0,1 us` por tick)
 * - Bit `0`: `0,3 us HIGH` (`3 ticks`) + `1,6 us LOW` (`16 ticks`)
 * - Bit `1`: `0,8 us HIGH` (`8 ticks`) + `1,2 us LOW` (`12 ticks`)
 * - Pulso de reset/latch: `>= 50 us` em nível LOW (implementado como `60 us`)
 * - Ordem de bytes: `GRB` MSB-first (`G7..G0, R7..R0, B7..B0`)
 * - Limite de segurança e conforto visual: brilho limitado a no máximo **25%** (`64 / 255`)
 */

#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Inicializa o canal RMT TX e o encoder WS2812B em `GPIO27` (apagado inicialmente).
 *
 * @details Idempotente: chamadas subsequentes retornam `ESP_OK`.
 * @return `ESP_OK` em sucesso ou código de erro do driver RMT.
 */
esp_err_t drv_ws2812_init(void);

/**
 * @brief Atualiza a cor do LED onboard aplicando o limitador máximo de brilho de 25% (`64/255`).
 *
 * @note Thread-safe via mutex estático. Os valores `r`, `g`, `b` em `[0..255]` são
 *       escalados linearmente para `[0..64]` preservando o matiz da cor solicitada.
 *
 * @param[in] r Componente vermelha nominal (`0..255`).
 * @param[in] g Componente verde nominal (`0..255`).
 * @param[in] b Componente azul nominal (`0..255`).
 * @return `ESP_OK` em sucesso ou código de erro do driver RMT.
 */
esp_err_t drv_ws2812_set_rgb(uint8_t r, uint8_t g, uint8_t b);

/**
 * @brief Apaga imediatamente o LED RGB onboard (`0, 0, 0`).
 *
 * @return `ESP_OK` em sucesso ou código de erro do driver RMT.
 */
esp_err_t drv_ws2812_off(void);

#ifdef __cplusplus
}
#endif
