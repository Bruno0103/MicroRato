/**
 * @file topic_bus.h
 * @brief API pública do barramento de tópicos estático e do mapa central do robô MicroRato.
 *
 * @details
 * Arquitetura de comunicação inter-tarefas (FreeRTOS SMP / ESP-IDF v6.1):
 * - **Mailboxes de tamanho 1** (`xQueueCreateStatic(1, ...)` com `xQueueOverwrite` /
 *   `xQueuePeek(..., 0)`): mantêm sempre a última amostra válida sem enfileirar
 *   atrasos para `ODOM_RAW`, `IMU_RAW`, `IR_DIST`, `ROBOT_POSE`, `MOTOR_TELEM`,
 *   `SYSTEM_STATE`, `NAV_STATUS` e `MAZE_SUMMARY`.
 * - **FIFOs sem perda de eventos** (`xQueueCreateStatic(N, ...)` com `xQueueSend` /
 *   `xQueueReceive`): `HMI_EVENT` (16), `CELL_EVENT` (16) e `TRAJECTORY_CMD` (32).
 * - **Mapa central `maze_map_t` estático em BSS**: protegido por mutex estático
 *   (`xSemaphoreCreateMutexStatic`), eliminando cópias de kilobytes por fila.
 * - **Publicação dividida do tópico `IR_DIST`**: `topic_bus_pub_ir_front()` (task I2C0)
 *   e `topic_bus_pub_ir_sides()` (task I2C1) atualizam seus respectivos campos em um
 *   buffer agregado protegido por spinlock `portMUX_TYPE` e mutex de ordenação,
 *   impedindo condições de corrida ou sobrescrita ABBA entre os dois núcleos.
 * - **Acordar `console_viz` sob demanda**: suporte a `xTaskNotify(..., eSetBits)`,
 *   callback leve e máscara acumulada de tópicos sujos (`TOPIC_BIT_*`).
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "topic_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @name Capacidades das filas FIFO estáticas */
/** @{ */
#define TOPIC_BUS_HMI_EVENT_LEN         16U
#define TOPIC_BUS_CELL_EVENT_LEN        16U
#define TOPIC_BUS_TRAJECTORY_CMD_LEN    32U
/** @} */

/** @name Bits de notificação de atualização de tópicos (para `console_viz` e observadores) */
/** @{ */
#define TOPIC_BIT_ODOM_RAW              (1UL << 0)
#define TOPIC_BIT_IMU_RAW               (1UL << 1)
#define TOPIC_BIT_IR_DIST               (1UL << 2)
#define TOPIC_BIT_ROBOT_POSE            (1UL << 3)
#define TOPIC_BIT_MOTOR_TELEM           (1UL << 4)
#define TOPIC_BIT_SYSTEM_STATE          (1UL << 5)
#define TOPIC_BIT_NAV_STATUS            (1UL << 6)
#define TOPIC_BIT_MAZE_SUMMARY          (1UL << 7)
#define TOPIC_BIT_HMI_EVENT             (1UL << 8)
#define TOPIC_BIT_CELL_EVENT            (1UL << 9)
#define TOPIC_BIT_TRAJ_CMD              (1UL << 10)
#define TOPIC_BIT_MAZE_MAP              (1UL << 11)
#define TOPIC_BIT_ALL                   (0x0FFFUL)
/** @} */

/**
 * @brief Assinatura de callback leve opcional disparado quando tópicos selecionados mudam.
 * @warning Executado no contexto da tarefa publicadora (fora de spinlocks, mas sem
 *          garantia de stack grande); não realizar operações bloqueantes ou I/O pesado.
 */
typedef void (*topic_bus_viz_cb_t)(uint32_t topic_bits, void *user_ctx);

/**
 * @brief Inicializa todas as filas estáticas, mutexes, spinlocks e o mapa central.
 * @note Idempotente: chamadas subsequentes após inicialização retornam `ESP_OK`.
 * @return `ESP_OK` em sucesso, ou `ESP_ERR_INVALID_STATE` se alguma primitiva estática falhar.
 */
esp_err_t topic_bus_init(void);

/* ============================================================================
 * Mailboxes de Estado Mais Recente (Overwrite + Peek não-bloqueante)
 * ========================================================================== */

/** @brief Publica leitura bruta de odometria (`ODOM_RAW`). */
esp_err_t topic_bus_pub_odom_raw(const msg_odom_raw_t *msg);
/** @brief Lê a última amostra de odometria sem remover do mailbox (`ESP_ERR_NOT_FOUND` se vazio). */
esp_err_t topic_bus_peek_odom_raw(msg_odom_raw_t *out_msg);

/** @brief Publica leitura da IMU (`IMU_RAW`). */
esp_err_t topic_bus_pub_imu_raw(const msg_imu_raw_t *msg);
/** @brief Lê a última amostra da IMU sem remover do mailbox (`ESP_ERR_NOT_FOUND` se vazio). */
esp_err_t topic_bus_peek_imu_raw(msg_imu_raw_t *out_msg);

/**
 * @brief Publica apenas o canal frontal (`IR_CH_FRONT`) preservando os canais laterais.
 * @note Seguro para chamada concorrente com `topic_bus_pub_ir_sides()` em dual-core.
 */
esp_err_t topic_bus_pub_ir_front(const ir_sample_t *front);

/**
 * @brief Publica os canais laterais (`IR_CH_LEFT` e `IR_CH_RIGHT`) preservando o canal frontal.
 * @note Ponteiros `left` ou `right` podem ser `NULL` individualmente se apenas um lado foi atualizado.
 */
esp_err_t topic_bus_pub_ir_sides(const ir_sample_t *left, const ir_sample_t *right);

/** @brief Publica estrutura completa `IR_DIST` (útil em inicialização ou simulação). */
esp_err_t topic_bus_pub_ir_dist(const msg_ir_dist_t *msg);
/** @brief Lê o agregado mais recente dos 3 canais IR (`ESP_ERR_NOT_FOUND` se nunca publicado). */
esp_err_t topic_bus_peek_ir_dist(msg_ir_dist_t *out_msg);

/** @brief Publica a pose fundida atual do robô (`ROBOT_POSE`). */
esp_err_t topic_bus_pub_robot_pose(const msg_robot_pose_t *msg);
/** @brief Lê a pose mais recente sem remover do mailbox (`ESP_ERR_NOT_FOUND` se vazio). */
esp_err_t topic_bus_peek_robot_pose(msg_robot_pose_t *out_msg);

/** @brief Publica telemetria dos motores e estimador RLS (`MOTOR_TELEM`). */
esp_err_t topic_bus_pub_motor_telem(const msg_motor_telem_t *msg);
/** @brief Lê a telemetria mais recente dos motores (`ESP_ERR_NOT_FOUND` se vazio). */
esp_err_t topic_bus_peek_motor_telem(msg_motor_telem_t *out_msg);

/** @brief Publica o estado global da máquina de estados (`SYSTEM_STATE`). */
esp_err_t topic_bus_pub_system_state(const msg_system_state_t *msg);
/** @brief Lê o estado global mais recente (`ESP_ERR_NOT_FOUND` se vazio). */
esp_err_t topic_bus_peek_system_state(msg_system_state_t *out_msg);

/** @brief Publica métricas atuais de convergência da navegação (`NAV_STATUS`). */
esp_err_t topic_bus_pub_nav_status(const msg_nav_status_t *msg);
/** @brief Lê métricas atuais de navegação (`ESP_ERR_NOT_FOUND` se vazio). */
esp_err_t topic_bus_peek_nav_status(msg_nav_status_t *out_msg);

/** @brief Publica resumo leve do mapa do labirinto (`MAZE_SUMMARY`). */
esp_err_t topic_bus_pub_maze_summary(const msg_maze_summary_t *msg);
/** @brief Lê o resumo mais recente do labirinto (`ESP_ERR_NOT_FOUND` se vazio). */
esp_err_t topic_bus_peek_maze_summary(msg_maze_summary_t *out_msg);

/**
 * @brief Publica a verdade estrutural local da célula (`CELL_TRUTH`) via spinlock não-bloqueante.
 * @note Segura para leitura em alta frequência (1 kHz) no Core 1 sem mutex nem alocação.
 */
esp_err_t topic_bus_pub_cell_truth(const msg_cell_truth_t *msg);

/**
 * @brief Lê a verdade estrutural local mais recente (`ESP_ERR_NOT_FOUND` se nunca publicada).
 */
esp_err_t topic_bus_peek_cell_truth(msg_cell_truth_t *out_msg);

/* ============================================================================
 * Filas FIFO de Eventos e Comandos (xQueueSend / xQueueReceive)
 * ========================================================================== */

/** @brief Enfileira evento de IHM no FIFO `HMI_EVENT` (capacidade 16). */
esp_err_t topic_bus_send_hmi_event(const msg_hmi_event_t *evt, TickType_t timeout_ticks);
/** @brief Consome próximo evento de IHM do FIFO `HMI_EVENT`. */
esp_err_t topic_bus_recv_hmi_event(msg_hmi_event_t *out_evt, TickType_t timeout_ticks);

/** @brief Enfileira evento de célula observada no FIFO `CELL_EVENT` (capacidade 16). */
esp_err_t topic_bus_send_cell_event(const msg_cell_event_t *evt, TickType_t timeout_ticks);
/** @brief Consome próximo evento de célula do FIFO `CELL_EVENT`. */
esp_err_t topic_bus_recv_cell_event(msg_cell_event_t *out_evt, TickType_t timeout_ticks);

/** @brief Enfileira segmento de trajetória no FIFO `TRAJECTORY_CMD` (capacidade 32). */
esp_err_t topic_bus_send_trajectory_cmd(const motion_segment_t *seg, TickType_t timeout_ticks);
/** @brief Consome próximo segmento de trajetória do FIFO `TRAJECTORY_CMD`. */
esp_err_t topic_bus_recv_trajectory_cmd(motion_segment_t *out_seg, TickType_t timeout_ticks);
/** @brief Descarta todos os segmentos pendentes em `TRAJECTORY_CMD` (ex.: abort/fault/replanejamento). */
esp_err_t topic_bus_reset_trajectory_cmd(void);
/** @brief Retorna o número de segmentos atualmente enfileirados em `TRAJECTORY_CMD`. */
UBaseType_t topic_bus_trajectory_cmd_waiting(void);

/* ============================================================================
 * Acesso Thread-Safe ao Mapa Central (maze_map_t estático em BSS)
 * ========================================================================== */

/**
 * @brief Adquire acesso exclusivo de leitura ao mapa central `maze_map_t`.
 * @warning Deve ser pareada obrigatoriamente com `topic_bus_maze_release_read()`.
 *          Mantenha o bloqueio pelo menor tempo possível para não atrasar o mapeador.
 * @param[out] out_map Recebe o ponteiro `const` para o mapa estático em BSS.
 * @return `ESP_OK` em sucesso, `ESP_ERR_INVALID_ARG` ou `ESP_ERR_INVALID_STATE`.
 */
esp_err_t topic_bus_maze_acquire_read(const maze_map_t **out_map);

/** @brief Libera o mutex de leitura do mapa central. */
void topic_bus_maze_release_read(void);

/**
 * @brief Adquire acesso exclusivo de escrita ao mapa central `maze_map_t`.
 * @warning Deve ser pareada obrigatoriamente com `topic_bus_maze_release_write()`.
 * @param[out] out_map Recebe o ponteiro mutável para o mapa estático em BSS.
 * @return `ESP_OK` em sucesso, `ESP_ERR_INVALID_ARG` ou `ESP_ERR_INVALID_STATE`.
 */
esp_err_t topic_bus_maze_acquire_write(maze_map_t **out_map);

/**
 * @brief Libera o mutex de escrita do mapa central e opcionalmente publica `MAZE_SUMMARY`.
 * @param publish_summary Se `true`, gera e publica automaticamente um novo `msg_maze_summary_t`
 *                        e sinaliza `TOPIC_BIT_MAZE_MAP | TOPIC_BIT_MAZE_SUMMARY`.
 */
void topic_bus_maze_release_write(bool publish_summary);

/* ============================================================================
 * Notificação Leve e Flags de Evento para Acordar `console_viz`
 * ========================================================================== */

/**
 * @brief Registra uma tarefa (tipicamente `console_viz`) para receber `xTaskNotify(..., eSetBits)`
 *        sempre que qualquer tópico incluído em `topic_mask` for atualizado.
 * @param task_handle Handle FreeRTOS da tarefa (`NULL` para desabilitar notificação por task).
 * @param topic_mask  Máscara OR de bits `TOPIC_BIT_*`.
 */
esp_err_t topic_bus_register_viz_listener(TaskHandle_t task_handle, uint32_t topic_mask);

/**
 * @brief Registra um callback leve invocado ao atualizar tópicos incluídos em `topic_mask`.
 * @param cb         Ponteiro de função de callback (`NULL` para remover).
 * @param user_ctx   Ponteiro opaco repassado ao callback.
 * @param topic_mask Máscara OR de bits `TOPIC_BIT_*`.
 */
esp_err_t topic_bus_register_viz_callback(topic_bus_viz_cb_t cb, void *user_ctx, uint32_t topic_mask);

/**
 * @brief Lê e zera atomicamente o bitmask de tópicos atualizados desde a última consulta.
 * @return Combinação OR dos bits `TOPIC_BIT_*` modificados.
 */
uint32_t topic_bus_consume_viz_flags(void);

#ifdef __cplusplus
}
#endif
