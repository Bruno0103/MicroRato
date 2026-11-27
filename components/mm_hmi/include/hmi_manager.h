/**
 * @file hmi_manager.h
 * @brief Gerenciador da Interface Homem-Máquina (Botão Key1 GPIO0 + Padrões RGB WS2812B).
 *
 * @details
 * Tarefa `task_hmi_led_btn` (Core 0, Prio 4, período `TASK_HMI_PERIOD_MS` = 10 ms via `xTaskDelayUntil`):
 * - **Entrada Botão Key1 (`PIN_BTN_BOOT` = GPIO0, ativo LOW)**:
 *   - Debounce por software de `HMI_BTN_DEBOUNCE_MS` (25 ms).
 *   - `HMI_EVT_LONG_PRESS` (`>= 1000 ms`).
 *   - `HMI_EVT_CLICK_1..4` agrupados dentro da janela `HMI_MULTICLICK_WINDOW_MS` (380 ms).
 *   - Publicados no FIFO `TOPIC_HMI_EVENT` via `topic_bus_send_hmi_event()`.
 * - **Saída RGB WS2812B (`PIN_RGB_WS2812` = GPIO27)**:
 *   - Consome `TOPIC_SYSTEM_STATE` para renderizar os padrões de estado:
 *     - `STATE_IDLE`: Branco suave
 *     - `STATE_ARMED_EXPLORE`: Azul (`6x6`) / Roxo (`16x16`)
 *     - Overlay flash de objetivo (`hmi_flash_goal_feedback` ou troca de `goal_mode`):
 *       Ciano (`GOAL_MODE_CENTER`) / Magenta (`GOAL_MODE_OPPOSITE_CORNER`)
 *     - `STATE_CALIBRATING`: Amarelo pulsante
 *     - `STATE_COUNTDOWN`: Laranja piscando
 *     - `STATE_EXPLORING`: Ciano respirando
 *     - `STATE_RETURNING_HOME`: Azul/Verde alternado
 *     - `STATE_READY_FAST_RUN`: Verde pulsante lento
 *     - `STATE_FAST_RUNNING`: Verde sólido
 *     - `STATE_GOAL_STOPPED`: Verde/Branco strobe -> fixo
 *     - `STATE_FAULT`: Vermelho piscando
 */

#pragma once

#include "esp_err.h"
#include "maze_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Inicializa o driver WS2812B e o pino digital do botão onboard `PIN_BTN_BOOT` (GPIO0).
 *
 * @details Idempotente: retorna `ESP_OK` se já inicializado.
 * @return `ESP_OK` em sucesso ou código de erro GPIO/RMT.
 */
esp_err_t hmi_manager_init(void);

/**
 * @brief Inicia a tarefa periódica `task_hmi_led_btn` (Core 0, Prio 4, 100 Hz).
 *
 * @details Utiliza `xTaskDelayUntil` com período `TASK_HMI_PERIOD_MS` (10 ms). Idempotente.
 * @return `ESP_OK` em sucesso, `ESP_ERR_INVALID_STATE` ou `ESP_ERR_NO_MEM`.
 */
esp_err_t hmi_manager_start_task(void);

/**
 * @brief Dispara feedback luminoso temporário (overlay flash) do modo de objetivo selecionado.
 *
 * @details Sobrepõe temporariamente o padrão RGB atual por ~480 ms (3 flashes rápidos):
 *          - `GOAL_MODE_CENTER`: Ciano
 *          - `GOAL_MODE_OPPOSITE_CORNER`: Magenta
 *
 * @param[in] mode Modo de objetivo selecionado (`GOAL_MODE_CENTER` ou `GOAL_MODE_OPPOSITE_CORNER`).
 */
void hmi_flash_goal_feedback(maze_goal_mode_t mode);

#ifdef __cplusplus
}
#endif
