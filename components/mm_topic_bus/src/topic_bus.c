/**
 * @file topic_bus.c
 * @brief Implementação do barramento estático de tópicos e mapa central para ESP-IDF v6.1.0.
 *
 * @details
 * Toda a memória de filas, mutexes e do mapa central do labirinto é alocada
 * estaticamente em seção BSS (`StaticQueue_t`, `StaticSemaphore_t` e buffers fixos),
 * garantindo zero fragmentação de heap e comportamento determinístico em tempo real.
 */

#include "topic_bus.h"

#include <string.h>
#include "esp_timer.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

/* ============================================================================
 * Macro Auxiliar para Declaração Estática de Filas e Mailboxes
 * ========================================================================== */

#define DECLARE_STATIC_QUEUE(name, length, type_t)                  \
    static QueueHandle_t s_q_##name = NULL;                         \
    static StaticQueue_t s_qbuf_##name;                             \
    static uint8_t s_qstorage_##name[(length) * sizeof(type_t)]

/* Mailboxes de tamanho 1 (sempre retêm a amostra mais recente) */
DECLARE_STATIC_QUEUE(odom_raw, 1U, msg_odom_raw_t);
DECLARE_STATIC_QUEUE(imu_raw, 1U, msg_imu_raw_t);
DECLARE_STATIC_QUEUE(ir_dist, 1U, msg_ir_dist_t);
DECLARE_STATIC_QUEUE(robot_pose, 1U, msg_robot_pose_t);
DECLARE_STATIC_QUEUE(motor_telem, 1U, msg_motor_telem_t);
DECLARE_STATIC_QUEUE(system_state, 1U, msg_system_state_t);
DECLARE_STATIC_QUEUE(nav_status, 1U, msg_nav_status_t);
DECLARE_STATIC_QUEUE(maze_summary, 1U, msg_maze_summary_t);

/* Filas FIFO sem perda de eventos */
DECLARE_STATIC_QUEUE(hmi_event, TOPIC_BUS_HMI_EVENT_LEN, msg_hmi_event_t);
DECLARE_STATIC_QUEUE(cell_event, TOPIC_BUS_CELL_EVENT_LEN, msg_cell_event_t);
DECLARE_STATIC_QUEUE(trajectory_cmd, TOPIC_BUS_TRAJECTORY_CMD_LEN, motion_segment_t);

/* ============================================================================
 * Estado Interno Protegido (Mapa Central, Agregador IR e Listener `console_viz`)
 * ========================================================================== */

/* Estados de inicialização: 0 = não iniciado, 1 = em progresso, 2 = pronto */
static volatile int s_init_state = 0;
static bool s_initialized = false;
static portMUX_TYPE s_init_mux = portMUX_INITIALIZER_UNLOCKED;

/** @brief Mapa central único em BSS (~15 KB), protegido por `s_maze_mutex`. */
static maze_map_t s_central_maze;
static SemaphoreHandle_t s_maze_mutex = NULL;
static StaticSemaphore_t s_maze_mutex_buf;
static uint32_t s_maze_update_seq = 0U;

/**
 * @brief Buffer agregado dos 3 canais IR + sincronização dual-core.
 * @details `s_ir_mux` protege a cópia/fusão atômica em `s_ir_agg`, enquanto
 *          `s_ir_pub_mutex` serializa a escrita no mailbox `s_q_ir_dist` para
 *          impedir inversão ABBA quando `I2C0` e `I2C1` rodam em núcleos distintos.
 */
static msg_ir_dist_t s_ir_agg;
static portMUX_TYPE s_ir_mux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_ir_pub_mutex = NULL;
static StaticSemaphore_t s_ir_pub_mutex_buf;

/** @brief Snapshot ultraleve da verdade estrutural da célula protegido apenas por spinlock. */
static msg_cell_truth_t s_cell_truth;
static bool s_cell_truth_valid = false;
static portMUX_TYPE s_cell_truth_mux = portMUX_INITIALIZER_UNLOCKED;

/** @brief Estado de notificação leve e flags acumuladas para `console_viz`. */
static portMUX_TYPE s_viz_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_viz_dirty_flags = 0U;
static TaskHandle_t s_viz_task = NULL;
static uint32_t s_viz_task_mask = 0U;
static topic_bus_viz_cb_t s_viz_cb = NULL;
static void *s_viz_cb_ctx = NULL;
static uint32_t s_viz_cb_mask = 0U;

/* ============================================================================
 * Helpers Internos Compartilhados (Sem Duplicação de Lógica)
 * ========================================================================== */

/**
 * @brief Sinaliza bit de atualização de tópico e acorda observadores interessados.
 * @note Copia os handles sob spinlock e dispara notificações/callbacks fora da
 *       seção crítica para respeitar as regras SMP do FreeRTOS no ESP-IDF v6.1.
 */
static void prv_notify_viz(uint32_t topic_bit)
{
    TaskHandle_t task_to_notify = NULL;
    uint32_t task_mask = 0U;
    topic_bus_viz_cb_t cb_to_call = NULL;
    void *cb_ctx = NULL;
    uint32_t cb_mask = 0U;

    portENTER_CRITICAL_SAFE(&s_viz_mux);
    s_viz_dirty_flags |= topic_bit;
    task_to_notify = s_viz_task;
    task_mask = s_viz_task_mask;
    cb_to_call = s_viz_cb;
    cb_ctx = s_viz_cb_ctx;
    cb_mask = s_viz_cb_mask;
    portEXIT_CRITICAL_SAFE(&s_viz_mux);

    if ((task_to_notify != NULL) && ((task_mask & topic_bit) != 0U)) {
        if (xPortInIsrContext() == pdTRUE) {
            BaseType_t woken = pdFALSE;
            (void)xTaskNotifyFromISR(task_to_notify, topic_bit, eSetBits, &woken);
            portYIELD_FROM_ISR(woken);
        } else {
            (void)xTaskNotify(task_to_notify, topic_bit, eSetBits);
        }
    }

    if ((cb_to_call != NULL) && ((cb_mask & topic_bit) != 0U)) {
        cb_to_call(topic_bit, cb_ctx);
    }
}

/** @brief Publica item em mailbox unitário (`xQueueOverwrite`) e notifica observadores. */
static esp_err_t prv_mailbox_pub(QueueHandle_t q, const void *msg, uint32_t topic_bit)
{
    if ((msg == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized || (q == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }

    (void)xQueueOverwrite(q, msg);
    prv_notify_viz(topic_bit);
    return ESP_OK;
}

/** @brief Lê item de mailbox unitário sem removê-lo (`xQueuePeek(..., 0)`). */
static esp_err_t prv_mailbox_peek(QueueHandle_t q, void *out_msg)
{
    if (out_msg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized || (q == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xQueuePeek(q, out_msg, 0) != pdTRUE) {
        return ESP_ERR_NOT_FOUND;
    }
    return ESP_OK;
}

/** @brief Envia item para fila FIFO estática e notifica observadores em caso de sucesso. */
static esp_err_t prv_fifo_send(QueueHandle_t q, const void *item, TickType_t timeout_ticks, uint32_t topic_bit)
{
    if (item == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized || (q == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xQueueSend(q, item, timeout_ticks) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    prv_notify_viz(topic_bit);
    return ESP_OK;
}

/** @brief Recebe item de fila FIFO estática. */
static esp_err_t prv_fifo_recv(QueueHandle_t q, void *out_item, TickType_t timeout_ticks)
{
    if (out_item == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized || (q == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xQueueReceive(q, out_item, timeout_ticks) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

/**
 * @brief Atualiza de forma atômica e ordenada o buffer agregado de IR e republica no mailbox.
 * @param front Ponteiro opcional com nova amostra frontal (NULL preserva atual).
 * @param left  Ponteiro opcional com nova amostra esquerda (NULL preserva atual).
 * @param right Ponteiro opcional com nova amostra direita (NULL preserva atual).
 */
static esp_err_t prv_update_ir_agg(const ir_sample_t *front,
                                   const ir_sample_t *left,
                                   const ir_sample_t *right)
{
    if (!s_initialized || (s_q_ir_dist == NULL) || (s_ir_pub_mutex == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_ir_pub_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    msg_ir_dist_t snapshot;
    portENTER_CRITICAL(&s_ir_mux);
    if (front != NULL) {
        s_ir_agg.front = *front;
    }
    if (left != NULL) {
        s_ir_agg.left = *left;
    }
    if (right != NULL) {
        s_ir_agg.right = *right;
    }
    snapshot = s_ir_agg;
    portEXIT_CRITICAL(&s_ir_mux);

    (void)xQueueOverwrite(s_q_ir_dist, &snapshot);
    (void)xSemaphoreGive(s_ir_pub_mutex);

    prv_notify_viz(TOPIC_BIT_IR_DIST);
    return ESP_OK;
}

/* ============================================================================
 * Inicialização do Barramento
 * ========================================================================== */

#define CREATE_STATIC_QUEUE_CHECK(name, length, type_t)                             \
    do {                                                                            \
        s_q_##name = xQueueCreateStatic((length), sizeof(type_t),                   \
                                        s_qstorage_##name, &s_qbuf_##name);         \
        if (s_q_##name == NULL) {                                                   \
            portENTER_CRITICAL(&s_init_mux);                                        \
            s_init_state = 0;                                                       \
            portEXIT_CRITICAL(&s_init_mux);                                         \
            return ESP_ERR_INVALID_STATE;                                           \
        }                                                                           \
    } while (0)

esp_err_t topic_bus_init(void)
{
    /* Coordenação leve via spinlock apenas sobre s_init_state, evitando chamar
     * APIs FreeRTOS (xQueueCreateStatic/xSemaphoreCreateMutexStatic) com
     * interrupções desabilitadas dentro de portENTER_CRITICAL. */
    for (;;) {
        portENTER_CRITICAL(&s_init_mux);
        if (s_init_state == 2) {
            portEXIT_CRITICAL(&s_init_mux);
            return ESP_OK;
        }
        if (s_init_state == 0) {
            s_init_state = 1;
            portEXIT_CRITICAL(&s_init_mux);
            break;
        }
        portEXIT_CRITICAL(&s_init_mux);
        vTaskDelay(1);
    }

    /* Criação de todos os mailboxes unitários estáticos */
    CREATE_STATIC_QUEUE_CHECK(odom_raw, 1U, msg_odom_raw_t);
    CREATE_STATIC_QUEUE_CHECK(imu_raw, 1U, msg_imu_raw_t);
    CREATE_STATIC_QUEUE_CHECK(ir_dist, 1U, msg_ir_dist_t);
    CREATE_STATIC_QUEUE_CHECK(robot_pose, 1U, msg_robot_pose_t);
    CREATE_STATIC_QUEUE_CHECK(motor_telem, 1U, msg_motor_telem_t);
    CREATE_STATIC_QUEUE_CHECK(system_state, 1U, msg_system_state_t);
    CREATE_STATIC_QUEUE_CHECK(nav_status, 1U, msg_nav_status_t);
    CREATE_STATIC_QUEUE_CHECK(maze_summary, 1U, msg_maze_summary_t);

    /* Criação de todas as filas FIFO estáticas */
    CREATE_STATIC_QUEUE_CHECK(hmi_event, TOPIC_BUS_HMI_EVENT_LEN, msg_hmi_event_t);
    CREATE_STATIC_QUEUE_CHECK(cell_event, TOPIC_BUS_CELL_EVENT_LEN, msg_cell_event_t);
    CREATE_STATIC_QUEUE_CHECK(trajectory_cmd, TOPIC_BUS_TRAJECTORY_CMD_LEN, motion_segment_t);

    /* Criação dos mutexes estáticos com herança de prioridade */
    s_maze_mutex = xSemaphoreCreateMutexStatic(&s_maze_mutex_buf);
    s_ir_pub_mutex = xSemaphoreCreateMutexStatic(&s_ir_pub_mutex_buf);
    if ((s_maze_mutex == NULL) || (s_ir_pub_mutex == NULL)) {
        portENTER_CRITICAL(&s_init_mux);
        s_init_state = 0;
        portEXIT_CRITICAL(&s_init_mux);
        return ESP_ERR_INVALID_STATE;
    }

    /* Zera estruturas estáticas em BSS */
    memset(&s_central_maze, 0, sizeof(s_central_maze));
    memset(&s_ir_agg, 0, sizeof(s_ir_agg));
    portENTER_CRITICAL(&s_cell_truth_mux);
    memset(&s_cell_truth, 0, sizeof(s_cell_truth));
    s_cell_truth_valid = false;
    portEXIT_CRITICAL(&s_cell_truth_mux);
    s_maze_update_seq = 0U;

    portENTER_CRITICAL(&s_init_mux);
    s_initialized = true;
    s_init_state = 2;
    portEXIT_CRITICAL(&s_init_mux);
    return ESP_OK;
}

/* ============================================================================
 * Publicadores e Leitores de Mailboxes
 * ========================================================================== */

esp_err_t topic_bus_pub_odom_raw(const msg_odom_raw_t *msg)
{
    return prv_mailbox_pub(s_q_odom_raw, msg, TOPIC_BIT_ODOM_RAW);
}

esp_err_t topic_bus_peek_odom_raw(msg_odom_raw_t *out_msg)
{
    return prv_mailbox_peek(s_q_odom_raw, out_msg);
}

esp_err_t topic_bus_pub_imu_raw(const msg_imu_raw_t *msg)
{
    return prv_mailbox_pub(s_q_imu_raw, msg, TOPIC_BIT_IMU_RAW);
}

esp_err_t topic_bus_peek_imu_raw(msg_imu_raw_t *out_msg)
{
    return prv_mailbox_peek(s_q_imu_raw, out_msg);
}

esp_err_t topic_bus_pub_ir_front(const ir_sample_t *front)
{
    if (front == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    return prv_update_ir_agg(front, NULL, NULL);
}

esp_err_t topic_bus_pub_ir_sides(const ir_sample_t *left, const ir_sample_t *right)
{
    if ((left == NULL) && (right == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }
    return prv_update_ir_agg(NULL, left, right);
}

esp_err_t topic_bus_pub_ir_dist(const msg_ir_dist_t *msg)
{
    if (msg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    return prv_update_ir_agg(&msg->front, &msg->left, &msg->right);
}

esp_err_t topic_bus_peek_ir_dist(msg_ir_dist_t *out_msg)
{
    return prv_mailbox_peek(s_q_ir_dist, out_msg);
}

esp_err_t topic_bus_pub_robot_pose(const msg_robot_pose_t *msg)
{
    return prv_mailbox_pub(s_q_robot_pose, msg, TOPIC_BIT_ROBOT_POSE);
}

esp_err_t topic_bus_peek_robot_pose(msg_robot_pose_t *out_msg)
{
    return prv_mailbox_peek(s_q_robot_pose, out_msg);
}

esp_err_t topic_bus_pub_motor_telem(const msg_motor_telem_t *msg)
{
    return prv_mailbox_pub(s_q_motor_telem, msg, TOPIC_BIT_MOTOR_TELEM);
}

esp_err_t topic_bus_peek_motor_telem(msg_motor_telem_t *out_msg)
{
    return prv_mailbox_peek(s_q_motor_telem, out_msg);
}

esp_err_t topic_bus_pub_system_state(const msg_system_state_t *msg)
{
    return prv_mailbox_pub(s_q_system_state, msg, TOPIC_BIT_SYSTEM_STATE);
}

esp_err_t topic_bus_peek_system_state(msg_system_state_t *out_msg)
{
    return prv_mailbox_peek(s_q_system_state, out_msg);
}

esp_err_t topic_bus_pub_nav_status(const msg_nav_status_t *msg)
{
    return prv_mailbox_pub(s_q_nav_status, msg, TOPIC_BIT_NAV_STATUS);
}

esp_err_t topic_bus_peek_nav_status(msg_nav_status_t *out_msg)
{
    return prv_mailbox_peek(s_q_nav_status, out_msg);
}

esp_err_t topic_bus_pub_maze_summary(const msg_maze_summary_t *msg)
{
    return prv_mailbox_pub(s_q_maze_summary, msg, TOPIC_BIT_MAZE_SUMMARY);
}

esp_err_t topic_bus_peek_maze_summary(msg_maze_summary_t *out_msg)
{
    return prv_mailbox_peek(s_q_maze_summary, out_msg);
}

esp_err_t topic_bus_pub_cell_truth(const msg_cell_truth_t *msg)
{
    if (msg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    portENTER_CRITICAL(&s_cell_truth_mux);
    s_cell_truth = *msg;
    s_cell_truth_valid = true;
    portEXIT_CRITICAL(&s_cell_truth_mux);
    return ESP_OK;
}

esp_err_t topic_bus_peek_cell_truth(msg_cell_truth_t *out_msg)
{
    if (out_msg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    bool valid = false;
    portENTER_CRITICAL(&s_cell_truth_mux);
    valid = s_cell_truth_valid;
    if (valid) {
        *out_msg = s_cell_truth;
    }
    portEXIT_CRITICAL(&s_cell_truth_mux);
    return valid ? ESP_OK : ESP_ERR_NOT_FOUND;
}

/* ============================================================================
 * Filas FIFO de Eventos e Comandos
 * ========================================================================== */

esp_err_t topic_bus_send_hmi_event(const msg_hmi_event_t *evt, TickType_t timeout_ticks)
{
    return prv_fifo_send(s_q_hmi_event, evt, timeout_ticks, TOPIC_BIT_HMI_EVENT);
}

esp_err_t topic_bus_recv_hmi_event(msg_hmi_event_t *out_evt, TickType_t timeout_ticks)
{
    return prv_fifo_recv(s_q_hmi_event, out_evt, timeout_ticks);
}

esp_err_t topic_bus_send_cell_event(const msg_cell_event_t *evt, TickType_t timeout_ticks)
{
    return prv_fifo_send(s_q_cell_event, evt, timeout_ticks, TOPIC_BIT_CELL_EVENT);
}

esp_err_t topic_bus_recv_cell_event(msg_cell_event_t *out_evt, TickType_t timeout_ticks)
{
    return prv_fifo_recv(s_q_cell_event, out_evt, timeout_ticks);
}

esp_err_t topic_bus_send_trajectory_cmd(const motion_segment_t *seg, TickType_t timeout_ticks)
{
    return prv_fifo_send(s_q_trajectory_cmd, seg, timeout_ticks, TOPIC_BIT_TRAJ_CMD);
}

esp_err_t topic_bus_recv_trajectory_cmd(motion_segment_t *out_seg, TickType_t timeout_ticks)
{
    return prv_fifo_recv(s_q_trajectory_cmd, out_seg, timeout_ticks);
}

esp_err_t topic_bus_reset_trajectory_cmd(void)
{
    if (!s_initialized || (s_q_trajectory_cmd == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }
    (void)xQueueReset(s_q_trajectory_cmd);
    return ESP_OK;
}

UBaseType_t topic_bus_trajectory_cmd_waiting(void)
{
    if (!s_initialized || (s_q_trajectory_cmd == NULL)) {
        return 0U;
    }
    return uxQueueMessagesWaiting(s_q_trajectory_cmd);
}

/* ============================================================================
 * Acesso Thread-Safe ao Mapa Central (maze_map_t em BSS)
 * ========================================================================== */

esp_err_t topic_bus_maze_acquire_read(const maze_map_t **out_map)
{
    if (out_map == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized || (s_maze_mutex == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_maze_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    *out_map = &s_central_maze;
    return ESP_OK;
}

void topic_bus_maze_release_read(void)
{
    if (s_initialized && (s_maze_mutex != NULL)) {
        (void)xSemaphoreGive(s_maze_mutex);
    }
}

esp_err_t topic_bus_maze_acquire_write(maze_map_t **out_map)
{
    if (out_map == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized || (s_maze_mutex == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_maze_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    *out_map = &s_central_maze;
    return ESP_OK;
}

void topic_bus_maze_release_write(bool publish_summary)
{
    if (!s_initialized || (s_maze_mutex == NULL)) {
        return;
    }

    bool should_pub = publish_summary;
    msg_maze_summary_t summary;

    if (should_pub) {
        /* Extrai o resumo compacto enquanto ainda detém o mutex de escrita */
        summary.timestamp_us = esp_timer_get_time();
        summary.size = s_central_maze.size;
        summary.goal_mode = s_central_maze.goal_mode;
        summary.handedness = s_central_maze.handedness;
        summary.goal_confirmed = s_central_maze.goal_confirmed;
        summary.fast_run_ready = s_central_maze.fast_run_ready;

        uint16_t visited = 0U;
        uint8_t active_size = (s_central_maze.size <= MAZE_MAX_SIZE)
                                  ? s_central_maze.size
                                  : (uint8_t)MAZE_MAX_SIZE;
        for (uint8_t x = 0U; x < active_size; x++) {
            for (uint8_t y = 0U; y < active_size; y++) {
                if (s_central_maze.grid[x][y].visited_count > 0U) {
                    visited++;
                }
            }
        }
        summary.visited_cells = visited;
        summary.update_seq = ++s_maze_update_seq;
    }

    (void)xSemaphoreGive(s_maze_mutex);

    if (should_pub) {
        /* Notifica atualização tanto do mapa completo quanto do resumo leve */
        (void)topic_bus_pub_maze_summary(&summary);
        prv_notify_viz(TOPIC_BIT_MAZE_MAP);
    }
}

/* ============================================================================
 * Notificação Leve e Flags para `console_viz`
 * ========================================================================== */

esp_err_t topic_bus_register_viz_listener(TaskHandle_t task_handle, uint32_t topic_mask)
{
    portENTER_CRITICAL(&s_viz_mux);
    s_viz_task = task_handle;
    s_viz_task_mask = topic_mask;
    portEXIT_CRITICAL(&s_viz_mux);
    return ESP_OK;
}

esp_err_t topic_bus_register_viz_callback(topic_bus_viz_cb_t cb, void *user_ctx, uint32_t topic_mask)
{
    portENTER_CRITICAL(&s_viz_mux);
    s_viz_cb = cb;
    s_viz_cb_ctx = user_ctx;
    s_viz_cb_mask = topic_mask;
    portEXIT_CRITICAL(&s_viz_mux);
    return ESP_OK;
}

uint32_t topic_bus_consume_viz_flags(void)
{
    uint32_t flags = 0U;
    portENTER_CRITICAL(&s_viz_mux);
    flags = s_viz_dirty_flags;
    s_viz_dirty_flags = 0U;
    portEXIT_CRITICAL(&s_viz_mux);
    return flags;
}
