/**
 * @file console_viz.h
 * @brief Visualizador ANSI VT100 em tempo real do labirinto e telemetria via UART.
 *
 * @details
 * O componente `mm_console_viz` consome os mailboxes de estado do barramento
 * `mm_topic_bus` (`MAZE_SUMMARY`, `ROBOT_POSE`, `SYSTEM_STATE`, `NAV_STATUS`,
 * `MOTOR_TELEM`) e realiza leitura rápida sob mutex do mapa central
 * (`topic_bus_maze_acquire_read` / `topic_bus_maze_release_read`) para montar
 * um quadro ANSI completo em buffer estático BSS de 8 KB, enviado em uma única
 * operação `fwrite()` para evitar flicker no terminal.
 *
 * A tarefa `task_console_viz` roda no Core 0 com baixa prioridade (Prio 2) para
 * nunca interferir nas malhas de tempo real do Core 1 (controle 1 kHz / I2C)
 * nem no mapeador/planejador do Core 0.
 */

#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "maze_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Inicializa os recursos estáticos internos do visualizador ANSI.
 *
 * @details
 * Cria o mutex estático que protege o cache da rota ótima destacada e prepara
 * o estado inicial do renderizador. É idempotente e segura para chamadas
 * repetidas antes da criação da tarefa.
 *
 * @return `ESP_OK` em sucesso, ou `ESP_ERR_INVALID_STATE` se a primitiva
 *         estática do FreeRTOS falhar.
 */
esp_err_t console_viz_init(void);

/**
 * @brief Inicia a tarefa `task_console_viz` fixada no Core 0 (Prioridade 2).
 *
 * @details
 * Registra a tarefa como listener no `mm_topic_bus` (`topic_bus_register_viz_listener`)
 * para acordar sob demanda quando o mapa, pose, telemetria, estado do sistema ou
 * métricas de navegação forem atualizados, respeitando o teto de cadência
 * definido por `TASK_VIZ_PERIOD_MS` (10 Hz) para não saturar a UART.
 *
 * @return `ESP_OK` em sucesso, ou código de erro caso não inicializado ou falhe
 *         ao criar a tarefa FreeRTOS.
 */
esp_err_t console_viz_start_task(void);

/**
 * @brief Define ou limpa a rota ótima destacada (` * `) na grade do labirinto.
 *
 * @details
 * Copia apenas as coordenadas `[x, y]` válidas do caminho para uma matriz de
 * marcação rápida em BSS protegida por mutex, evitando armazenar cópias grandes
 * na stack e permitindo consulta O(1) durante a renderização de cada célula.
 *
 * @param[in] path Ponteiro para a rota calculada (`maze_path_t`), ou `NULL`
 *                 (ou `path->length == 0`) para remover o destaque da rota.
 *
 * @return `ESP_OK` em sucesso, `ESP_ERR_INVALID_STATE` se não inicializado, ou
 *         `ESP_ERR_INVALID_ARG` se `path->length > MAZE_MAX_PATH_LEN`.
 */
esp_err_t console_viz_set_highlight_path(const maze_path_t *path);

/**
 * @brief Remove qualquer rota ótima destacada atualmente na grade.
 */
void console_viz_clear_highlight_path(void);

/**
 * @brief Habilita ou pausa a emissão de quadros ANSI pela tarefa de visualização.
 *
 * @param[in] enabled `true` para retomar a renderização normal; `false` para
 *                    silenciar a saída VT100 sem destruir a tarefa.
 */
void console_viz_set_enabled(bool enabled);

/**
 * @brief Informa se a emissão periódica de quadros ANSI está habilitada.
 *
 * @return `true` se ativa, `false` se pausada.
 */
bool console_viz_is_enabled(void);

/**
 * @brief Solicita redesenho imediato da tela no próximo ciclo da tarefa.
 */
void console_viz_force_refresh(void);

#ifdef __cplusplus
}
#endif
