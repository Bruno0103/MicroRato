/**
 * @file supervisor.c
 * @brief Implementação da Máquina de Estados (50 Hz) e do Planejador Tático
 * (Core 0).
 *
 * @details
 * Toda estrutura de grande porte (`maze_path_t`, vetor de `motion_segment_t` de
 * Fast Run, `calib_blob_t` temporário e stacks/TCBs das tarefas FreeRTOS)
 * reside estaticamente em seção BSS para impedir estouro de stack em tempo de
 * execução.
 *
 * Controle de tempo e segurança:
 * - `task_supervisor` roda a exatos 50 Hz (`20 ms`) via `xTaskDelayUntil()`,
 *   supervisionando eventos da IHM, aceno frontal APDS-9960, contagem
 * regressiva de 2 s, orçamento regulamentar X TUR de 10 minutos
 * (`TUR_ROUND_LIMIT_MS`) e recuperação autônoma de stall (`SEG_RECOVERY_BACK`).
 * - `task_nav_planner` roda em Core 0 Prio 5 (event-driven + ciclo de 20 ms)
 *   para executar calibração de 4 fases, Flood Fill, Dijkstra/A* com
 * verificação de otimalidade (`solver_check_optimality`) e streaming de
 * trajetória `FAST_RUN` sem exceder os 32 slots da fila `TOPIC_TRAJECTORY_CMD`.
 */

#include "supervisor.h"

#include <math.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_rom_serial_output.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "board_pins.h"
#include "calib_types.h"
#include "console_viz.h"
#include "drv_apds9960.h"
#include "drv_drv8833.h"
#include "drv_encoder_pcnt.h"
#include "hmi_manager.h"
#include "imu_auto_calib.h"
#include "maze_map.h"
#include "maze_solver.h"
#include "maze_types.h"
#include "ml_adaptive.h"
#include "motion_ctrl.h"
#include "robot_params.h"
#include "state_estimator.h"
#include "storage_nvs.h"
#include "topic_bus.h"
#include "topic_types.h"
#include "trajectory_planner.h"

static const char *TAG = "mm_supervisor";

/* ============================================================================
 * Constantes das Tarefas, Temporização, Aceno e Recuperação de Stall
 * ========================================================================== */

/** @brief Parâmetros das tarefas estáticas (no ESP-IDF `StackType_t` =
 * `uint8_t`, logo em bytes). */
#define SUP_TASK_STACK_BYTES 4096U
#define SUP_TASK_PRIO 7U
#define SUP_TASK_CORE 0
#define SUP_LOOP_PERIOD_MS 20U /* 50 Hz exatos via xTaskDelayUntil */

#define NAV_PLANNER_STACK_BYTES 6144U
#define NAV_PLANNER_PRIO 5U
#define NAV_PLANNER_CORE 0
#define NAV_PLANNER_PERIOD_MS                                                  \
  20U /* 50 Hz para resposta rápida entre células                            \
       */

#define SUP_PI_2_F 1.57079633f

/** @brief Capacidade máxima do buffer estático de segmentos para Fast Run em
 * PSRAM (retas + pivôs estritos de 90°). */
#define SUP_MAX_FAST_SEGS 384U

/** @brief Tempo (us) em modo armado sem IR frontal antes de disparar largada automática segura. */
#define SUP_NO_IR_AUTO_START_US 4000000LL

/** @brief Parâmetros de detecção robusta do aceno frontal sem toque no
 * APDS-9960. */
#define SUP_WAVE_CLEAR_THRESH_MM                                               \
  (HMI_WAVE_TRIGGER_MM + 20.0f) /* >= 80 mm garante campo aberto */
#define SUP_WAVE_CLEAR_MIN_MS                                                  \
  200U /* Tempo mínimo com frente livre antes de armar aceno */
#define SUP_WAVE_HOLD_MIN_MS 280U /* Mão mantida < 60 mm por ~300 ms */
#define SUP_WAVE_WITHDRAW_TO_MS                                                \
  3000U /* Tempo máximo aguardando retirada da mão */
#define SUP_WAVE_GLITCH_GRACE_MS                                               \
  40U /* Tolerância a 1 falha pontual de leitura IR */

/** @brief Temporizações de assentamento, timeout de manobras e limites de
 * stall. */
#define SUP_EXPLORE_SETTLE_US                                                  \
  60000LL /* 60 ms no centro para consolidação Bayesiana do mapper */
#define SUP_STEP_SETTLE_US                                                     \
  40000LL /* 40 ms após fim de segmento antes de planejar próximo */
#define SUP_STALL_RECOVERY_BACK_MM                                             \
  35.0f /* Recuo curto seguro (35 mm) ao detectar bloqueio frontal/stall */
#define SUP_STALL_RECOVERY_V_MM_S 150.0f /* Velocidade controlada de recuo */
#define SUP_STALL_RECOVERY_TO_US                                               \
  1800000LL /* Timeout máximo de 1,8 s para concluir recuo */
#define SUP_STALL_ZUPT_SETTLE_US                                               \
  60000LL /* 60 ms após abort para ZUPT zerar v/w e consolidar leitura IR */
#define SUP_MAX_STALL_RECOVERIES                                               \
  6U /* Máximo de recuperações antes de declarar FAULT */
#define SUP_STALL_RESET_OK_US                                                  \
  6000000LL /* 6 s operando sem stall zera contador de falhas */
#define SUP_STATE_HEARTBEAT_US                                                 \
  100000LL /* Republicação periódica de telemetria a 10 Hz */

/* ============================================================================
 * Máquina de Estados do Detector de Aceno Frontal (`HMI_WAVE_START`)
 * ========================================================================== */

typedef enum {
  WAVE_WAIT_CLEAR =
      0,      /**< Aguardando sensor frontal livre (> 80 mm) após armar */
  WAVE_READY, /**< Frente livre confirmada; aguardando aproximação da mão (< 60
                 mm) */
  WAVE_HOLDING, /**< Mão detectada próxima; contando permanência (~300 ms) */
  WAVE_WAIT_WITHDRAW /**< Permanência atingida; aguardando retirada da mão para
                        largar */
} wave_fsm_state_t;

typedef struct {
  wave_fsm_state_t st;
  int64_t phase_enter_us;
  int64_t last_seen_near_us;
} wave_detector_t;

/* ============================================================================
 * Estado Global do Supervisor e Buffers Estáticos em BSS
 * ========================================================================== */

typedef struct {
  robot_sys_state_t state;
  robot_sys_state_t countdown_target;
  uint8_t grid_size;
  maze_goal_mode_t goal_mode;
  motion_profile_mode_t profile;
  uint32_t countdown_ms;
  int64_t round_start_us;
  uint32_t explore_elapsed_ms;
  bool calib_ok;
  uint32_t fault_code;
  bool boot_hw_fault_latched; /**< Trava falha crítica de boot
                                 (`SUP_FAULT_BOOT_HW`) contra limpeza/armamento
                                 por botão */

  /* Coordenação de tarefas entre supervisor (50 Hz) e nav_planner */
  bool calib_req;
  uint32_t traj_seq_counter;
  int64_t state_enter_us;
  int64_t last_idle_step_us;
  bool prev_motion_idle;

  /* Streaming de segmentos do Fast Run sem exceder a fila de 32 itens */
  bool fast_plan_compiled;
  uint16_t fast_total_segs;
  uint16_t fast_sent_idx;
  uint32_t fast_last_seq;

  /* Streaming contínuo do retorno ótimo de volta à largada (inverso exato) */
  bool return_plan_compiled;
  uint16_t return_total_segs;
  uint16_t return_sent_idx;
  uint32_t return_last_seq;

  /* Recuperação autônoma de stall e colisão física */
  bool stall_recovering;
  bool stall_recovery_had_stall;
  uint8_t stall_recovery_phase; /* 0 = aguardando abort/ZUPT, 1 = executando
                                   recuo controlado */
  uint8_t stall_recovery_count;
  uint32_t stall_recovery_seq;
  int64_t stall_recovery_ts_us;
  int64_t last_clean_move_us;

  /* Fallback de sala aberta 2x2 se GOAL_MODE_CENTER não for encontrado */
  bool fallback_2x2_active;
  uint8_t fallback_2x2_x;
  uint8_t fallback_2x2_y;

  /* Controle de publicação de SYSTEM_STATE sem inundar console_viz em IDLE */
  bool state_dirty;
  int64_t last_pub_us;

  /* Diagnóstico interativo e calibração via UART0 (executado em
   * task_nav_planner em IDLE/FAULT) */
  char diag_req; /**< Comando pendente ('e', 'm', 'c' ou 'k', 0 = nenhum) */
  char diag_step_key; /**< Tecla interativa consumida pelo assistente ('g', 's'
                         ou 'y', 0 = nenhuma) */
  bool diag_running; /**< true enquanto diagnóstico de bancada está em andamento
                      */
  bool diag_abort;   /**< true para abortar diagnóstico imediatamente via
                        'x'/botão */
} supervisor_ctx_t;

static supervisor_ctx_t s_sup;
static wave_detector_t s_wave;
static SemaphoreHandle_t s_sup_mutex = NULL;
static StaticSemaphore_t s_sup_mutex_buf;

/** @brief Buffers pesados mantidos exclusivamente em PSRAM (`.ext_ram.bss`,
 * nunca na stack!).
 *  @note Alocados via `EXT_RAM_BSS_ATTR` pois são acessados somente em tarefas
 * do Core 0 fora de contexto ISR/DMA, economizando ~19,5 KB de DRAM estática
 * interna. Stacks, TCBs e mutexes permanecem em DRAM interna. */
EXT_RAM_BSS_ATTR static maze_path_t s_planner_path;
EXT_RAM_BSS_ATTR static maze_path_t s_fast_best_path;
EXT_RAM_BSS_ATTR static maze_path_t s_return_path;
static motion_segment_t s_step_segs[6U];
EXT_RAM_BSS_ATTR static motion_segment_t s_fast_segs[SUP_MAX_FAST_SEGS];
static calib_blob_t s_calib_tmp;

/** @brief Recursos estáticos das tarefas FreeRTOS no Core 0. */
static volatile bool s_initialized = false;
static TaskHandle_t s_sup_task_handle = NULL;
static StaticTask_t s_sup_task_tcb;
static StackType_t s_sup_task_stack[SUP_TASK_STACK_BYTES];

static TaskHandle_t s_nav_task_handle = NULL;
static StaticTask_t s_nav_task_tcb;
static StackType_t s_nav_task_stack[NAV_PLANNER_STACK_BYTES];

/* ============================================================================
 * Helpers Internos de Sincronização, Pose e Publicação
 * ========================================================================== */

static inline bool prv_is_motion_state(robot_sys_state_t st) {
  return (st == STATE_EXPLORING) || (st == STATE_RETURNING_HOME) ||
         (st == STATE_FAST_RUNNING);
}

static inline uint32_t prv_explore_budget_ms(uint8_t grid_size) {
  return (grid_size <= 6U) ? TUR_BUDGET_6X6_MS : TUR_BUDGET_16X16_MS;
}

/**
 * @brief Callback chamado pelo `mm_maze_map` quando a quiralidade é resolvida
 * (L/R).
 * @details Translada a pose do `state_estimator` imediatamente para alinhar as
 *          coordenadas globais do EKF com o novo referencial do mapa (`x =
 * size-1`).
 */
static void prv_on_maze_pose_shift(float dx_mm, float dy_mm, void *user_ctx) {
  (void)user_ctx;
  state_estimator_apply_pose_offset(dx_mm, dy_mm);
  ESP_LOGI(TAG,
           "Quiralidade resolvida: offset aplicado ao estimador (dx=%.1f mm, "
           "dy=%.1f mm)",
           (double)dx_mm, (double)dy_mm);
}

/**
 * @brief Callback chamado pelo filtro HMM topológico quando um desencontro de
 *        corredor exige correção métrica `(X, Y)` independente dos encoders.
 *
 * @details Preserva a referência angular contínua do giroscópio 3D
 *          (`update_theta = false`) enquanto restaura a posição cartesiana na
 *          célula provável segundo as leituras dos 3 sensores APDS-9960.
 */
static void prv_on_maze_pose_correct(float x_mm, float y_mm, float theta_rad,
                                     void *user_ctx) {
  (void)user_ctx;
  state_estimator_correct_pose(x_mm, y_mm, theta_rad, false);
  ESP_LOGW(TAG,
           "Relocalizacao topologica aplicada ao estimador (x=%.1f mm, "
           "y=%.1f mm, theta=%.3f rad)",
           (double)x_mm, (double)y_mm, (double)theta_rad);
}

/**
 * @brief Reseta a máquina de estados do detector de aceno frontal.
 */
static void prv_reset_wave_detector(int64_t now_us) {
  s_wave.st = WAVE_WAIT_CLEAR;
  s_wave.phase_enter_us = now_us;
  s_wave.last_seen_near_us = 0;
}

/**
 * @brief Publica `TOPIC_SYSTEM_STATE` com snapshot coerente do contexto
 * protegido.
 */
static void prv_publish_system_state_locked(int64_t now_us) {
  msg_robot_pose_t pose_now = {0};
  const uint8_t shm = (topic_bus_peek_robot_pose(&pose_now) == ESP_OK)
                          ? pose_now.sensor_health_mask
                          : 0U;
  const msg_system_state_t msg = {
      .timestamp_us = now_us,
      .state = s_sup.state,
      .grid_size = s_sup.grid_size,
      .goal_mode = s_sup.goal_mode,
      .profile = s_sup.profile,
      .countdown_ms = s_sup.countdown_ms,
      .explore_elapsed_ms = s_sup.explore_elapsed_ms,
      .calib_ok = s_sup.calib_ok,
      .fault_code = s_sup.fault_code,
      .sensor_health_mask = shm,
  };
  (void)topic_bus_pub_system_state(&msg);
  s_sup.state_dirty = false;
  s_sup.last_pub_us = now_us;
}

/**
 * @brief Publica métricas atuais de navegação em `TOPIC_NAV_STATUS`.
 */
static void prv_publish_nav_status(uint32_t t_known_ms, uint32_t t_opt_ms,
                                   bool fast_ready, bool goal_confirmed,
                                   uint16_t path_len) {
  const msg_nav_status_t nav = {
      .timestamp_us = esp_timer_get_time(),
      .t_known_ms = t_known_ms,
      .t_opt_ms = t_opt_ms,
      .fast_run_ready = fast_ready,
      .goal_confirmed = goal_confirmed,
      .path_len = path_len,
  };
  (void)topic_bus_pub_nav_status(&nav);
}

/**
 * @brief Transição centralizada de estado da FSM garantindo invariantes de
 * segurança.
 */
static void prv_transition_state_locked(robot_sys_state_t next_state,
                                        int64_t now_us) {
  if (s_sup.state != next_state) {
    ESP_LOGI(TAG, "FSM: %d -> %d (grade=%ux%u, goal=%s)", (int)s_sup.state,
             (int)next_state, (unsigned)s_sup.grid_size,
             (unsigned)s_sup.grid_size,
             (s_sup.goal_mode == GOAL_MODE_CENTER) ? "CENTRO" : "QUINA");
  }

  s_sup.state = next_state;
  s_sup.state_enter_us = now_us;
  s_sup.last_idle_step_us = now_us;
  s_sup.prev_motion_idle = true;
  s_sup.state_dirty = true;

  switch (next_state) {
  case STATE_IDLE:
    s_sup.profile = PROFILE_EXPLORE;
    s_sup.countdown_ms = 0U;
    s_sup.calib_req = false;
    s_sup.fast_plan_compiled = false;
    s_sup.return_plan_compiled = false;
    s_sup.return_total_segs = 0U;
    s_sup.return_sent_idx = 0U;
    s_sup.stall_recovering = false;
    break;

  case STATE_CALIBRATING:
    s_sup.profile = PROFILE_CALIB;
    s_sup.countdown_ms = 0U;
    s_sup.calib_req = true;
    s_sup.fault_code = SUP_FAULT_NONE;
    break;

  case STATE_ARMED_EXPLORE:
    s_sup.profile = PROFILE_EXPLORE;
    s_sup.countdown_ms = 0U;
    s_sup.explore_elapsed_ms = 0U;
    s_sup.fault_code = SUP_FAULT_NONE;
    s_sup.fallback_2x2_active = false;
    s_sup.return_plan_compiled = false;
    s_sup.return_total_segs = 0U;
    s_sup.return_sent_idx = 0U;
    s_sup.stall_recovering = false;
    s_sup.stall_recovery_count = 0U;
    prv_reset_wave_detector(now_us);
    break;

  case STATE_READY_FAST_RUN:
    s_sup.profile = PROFILE_FAST_RUN;
    s_sup.countdown_ms = 0U;
    s_sup.fast_plan_compiled = false;
    s_sup.fast_total_segs = 0U;
    s_sup.fast_sent_idx = 0U;
    s_sup.return_plan_compiled = false;
    s_sup.return_total_segs = 0U;
    s_sup.return_sent_idx = 0U;
    s_sup.stall_recovering = false;
    s_sup.stall_recovery_count = 0U;
    prv_reset_wave_detector(now_us);
    break;

  case STATE_COUNTDOWN:
    s_sup.countdown_ms = HMI_ARM_COUNTDOWN_MS;
    s_sup.profile = (s_sup.countdown_target == STATE_FAST_RUNNING)
                        ? PROFILE_FAST_RUN
                        : PROFILE_EXPLORE;
    break;

  case STATE_EXPLORING:
    s_sup.profile = PROFILE_EXPLORE;
    s_sup.round_start_us = now_us;
    s_sup.explore_elapsed_ms = 0U;
    s_sup.return_plan_compiled = false;
    s_sup.return_total_segs = 0U;
    s_sup.return_sent_idx = 0U;
    s_sup.stall_recovering = false;
    s_sup.stall_recovery_count = 0U;
    s_sup.last_clean_move_us = now_us;
    break;

  case STATE_RETURNING_HOME:
    s_sup.profile = PROFILE_EXPLORE;
    s_sup.return_plan_compiled = false;
    s_sup.return_total_segs = 0U;
    s_sup.return_sent_idx = 0U;
    s_sup.stall_recovering = false;
    break;

  case STATE_FAST_RUNNING:
    s_sup.profile = PROFILE_FAST_RUN;
    if (s_sup.round_start_us == 0) {
      s_sup.round_start_us = now_us;
    }
    s_sup.fast_plan_compiled = false;
    s_sup.fast_total_segs = 0U;
    s_sup.fast_sent_idx = 0U;
    s_sup.return_plan_compiled = false;
    s_sup.return_total_segs = 0U;
    s_sup.return_sent_idx = 0U;
    s_sup.stall_recovering = false;
    break;

  case STATE_GOAL_STOPPED:
    s_sup.countdown_ms = 0U;
    s_sup.stall_recovering = false;
    break;

  case STATE_FAULT:
  default:
    s_sup.countdown_ms = 0U;
    s_sup.calib_req = false;
    s_sup.fast_plan_compiled = false;
    s_sup.return_plan_compiled = false;
    s_sup.return_total_segs = 0U;
    s_sup.return_sent_idx = 0U;
    s_sup.stall_recovering = false;
    break;
  }

  prv_publish_system_state_locked(now_us);
}

/**
 * @brief Prepara pose, filtros e fila antes de iniciar movimento (`EXPLORING`
 * ou `FAST_RUNNING`).
 */
static void prv_prepare_motion_start(uint8_t start_x, uint8_t start_y) {
  const float x0 = ((float)start_x + 0.5f) * MAZE_CELL_SIZE_MM;
  const float y0 = ((float)start_y + 0.5f) * MAZE_CELL_SIZE_MM;

  motion_ctrl_abort();
  motion_ctrl_clear_stall();
  (void)topic_bus_reset_trajectory_cmd();
  drv_apds9960_reset_filters();
  state_estimator_reset_pose(x0, y0, SUP_PI_2_F);
}

/**
 * @brief Arma nova rodada de exploração na dimensão informada (`6x6` ou
 * `16x16`).
 */
static void prv_arm_new_exploration(uint8_t size, int64_t now_us) {
  maze_goal_mode_t mode;
  if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) != pdTRUE) {
    return;
  }
  motion_ctrl_abort();
  motion_ctrl_clear_stall();
  s_sup.grid_size = size;
  mode = s_sup.goal_mode;
  prv_transition_state_locked(STATE_ARMED_EXPLORE, now_us);
  (void)xSemaphoreGive(s_sup_mutex);

  (void)maze_map_reset(size, mode);
  console_viz_clear_highlight_path();
  prv_publish_nav_status(UINT32_MAX, UINT32_MAX, false, false, 0U);
  state_estimator_reset_pose(0.5f * MAZE_CELL_SIZE_MM, 0.5f * MAZE_CELL_SIZE_MM,
                             SUP_PI_2_F);
  hmi_flash_goal_feedback(mode);

  ESP_LOGI(TAG,
           "Armado para exploracao %ux%u (meta=%s). Acene no sensor frontal "
           "para largar.",
           (unsigned)size, (unsigned)size,
           (mode == GOAL_MODE_CENTER) ? "CENTRO (2x2)" : "QUINA OPOSTA");
}

/**
 * @brief Carrega mapa salvo em NVS e valida se está pronto para corrida rápida
 * (`4 cliques`).
 */
static void prv_try_load_nvs_for_fast_run(bool auto_enter, int64_t now_us) {
  maze_map_t *map = NULL;
  if (topic_bus_maze_acquire_write(&map) != ESP_OK) {
    return;
  }

  esp_err_t err = storage_nvs_load_maze(map);
  if (err != ESP_OK) {
    topic_bus_maze_release_write(false);
    ESP_LOGW(TAG, "Nenhum mapa valido encontrado na NVS (%s)",
             esp_err_to_name(err));
    return;
  }

  const uint8_t size = map->size;
  const maze_goal_mode_t goal_mode = map->goal_mode;
  const uint8_t start_x = map->start_x;
  const uint8_t start_y = map->start_y;
  const bool goal_conf = map->goal_confirmed;

  /* Verifica rota conhecida segura do início até a zona objetivo */
  uint8_t exp_tx = 0U, exp_ty = 0U;
  bool ready = false;
  esp_err_t opt_err =
      solver_check_optimality(map, start_x, start_y, DIR_NORTH,
                              &s_fast_best_path, &exp_tx, &exp_ty, &ready);
  const bool has_known_route = (opt_err == ESP_OK) &&
                               (s_fast_best_path.length > 0U) &&
                               (s_fast_best_path.t_known_ms < UINT32_MAX);
  if (has_known_route && ready) {
    map->fast_run_ready = true;
  }
  const bool fast_ready_flag = map->fast_run_ready || has_known_route;

  topic_bus_maze_release_write(true);

  if (!has_known_route) {
    ESP_LOGW(
        TAG,
        "Mapa da NVS carregado (%ux%u), porem sem rota conhecida para Fast Run",
        (unsigned)size, (unsigned)size);
    if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
      s_sup.grid_size = size;
      s_sup.goal_mode = goal_mode;
      s_sup.state_dirty = true;
      prv_publish_system_state_locked(now_us);
      (void)xSemaphoreGive(s_sup_mutex);
    }
    return;
  }

  (void)console_viz_set_highlight_path(&s_fast_best_path);
  prv_publish_nav_status(s_fast_best_path.t_known_ms, s_fast_best_path.t_opt_ms,
                         fast_ready_flag, goal_conf, s_fast_best_path.length);

  state_estimator_reset_pose(((float)start_x + 0.5f) * MAZE_CELL_SIZE_MM,
                             ((float)start_y + 0.5f) * MAZE_CELL_SIZE_MM,
                             SUP_PI_2_F);

  if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
    s_sup.grid_size = size;
    s_sup.goal_mode = goal_mode;
    if (auto_enter) {
      prv_transition_state_locked(STATE_READY_FAST_RUN, now_us);
    } else {
      s_sup.state_dirty = true;
      prv_publish_system_state_locked(now_us);
    }
    (void)xSemaphoreGive(s_sup_mutex);
  }

  if (auto_enter) {
    hmi_flash_goal_feedback(goal_mode);
    ESP_LOGI(TAG,
             "Mapa NVS %ux%u restaurado! Pronto para FAST RUN (T_known=%.2fs, "
             "len=%u).",
             (unsigned)size, (unsigned)size,
             (double)s_fast_best_path.t_known_ms / 1000.0,
             (unsigned)s_fast_best_path.length);
  }
}

/**
 * @brief Retorna rótulo textual legível para os 3 modos de meta X TUR.
 */
static const char *prv_goal_mode_name(maze_goal_mode_t mode) {
  switch (mode) {
  case GOAL_MODE_CENTER:
    return "CENTRO (2x2)";
  case GOAL_MODE_OPPOSITE_CORNER:
    return "QUINA OPOSTA";
  case GOAL_MODE_AUTO_2X2:
  default:
    return "AUTO (2x2)";
  }
}

/**
 * @brief Alterna modo de meta (`CENTER -> OPPOSITE_CORNER -> AUTO_2X2 ->
 * CENTER`) e atualiza mapa e IHM.
 */
static void prv_toggle_goal_mode(int64_t now_us) {
  maze_goal_mode_t new_mode;
  robot_sys_state_t cur_state;

  if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) != pdTRUE) {
    return;
  }
  switch (s_sup.goal_mode) {
  case GOAL_MODE_CENTER:
    new_mode = GOAL_MODE_OPPOSITE_CORNER;
    break;
  case GOAL_MODE_OPPOSITE_CORNER:
    new_mode = GOAL_MODE_AUTO_2X2;
    break;
  case GOAL_MODE_AUTO_2X2:
  default:
    new_mode = GOAL_MODE_CENTER;
    break;
  }
  s_sup.goal_mode = new_mode;
  cur_state = s_sup.state;
  s_sup.state_dirty = true;
  prv_publish_system_state_locked(now_us);
  (void)xSemaphoreGive(s_sup_mutex);

  (void)maze_map_set_goal_mode(new_mode);
  hmi_flash_goal_feedback(new_mode);

  /* Se estiver em READY_FAST_RUN, recalcula a rota para o novo alvo selecionado
   */
  if (cur_state == STATE_READY_FAST_RUN) {
    const maze_map_t *map = NULL;
    if (topic_bus_maze_acquire_read(&map) == ESP_OK) {
      uint8_t tx = 0U, ty = 0U;
      bool ready = false;
      esp_err_t err =
          solver_check_optimality(map, map->start_x, map->start_y, DIR_NORTH,
                                  &s_fast_best_path, &tx, &ty, &ready);
      const bool valid =
          (err == ESP_OK) && (s_fast_best_path.t_known_ms < UINT32_MAX);
      const bool gconf = map->goal_confirmed;
      topic_bus_maze_release_read();

      if (valid) {
        (void)console_viz_set_highlight_path(&s_fast_best_path);
        prv_publish_nav_status(s_fast_best_path.t_known_ms,
                               s_fast_best_path.t_opt_ms, ready, gconf,
                               s_fast_best_path.length);
      } else {
        console_viz_clear_highlight_path();
        prv_publish_nav_status(UINT32_MAX, UINT32_MAX, false, gconf, 0U);
      }
    }
  }

  ESP_LOGI(TAG, "Meta alternada para: %s", prv_goal_mode_name(new_mode));
}

/**
 * @brief Dispara contagem regressiva de 2 s após aceno frontal em estado
 * armado.
 */
static void prv_trigger_countdown_from_wave(int64_t now_us) {
  if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) != pdTRUE) {
    return;
  }

  if (s_sup.state == STATE_ARMED_EXPLORE) {
    s_sup.countdown_target = STATE_EXPLORING;
    prv_transition_state_locked(STATE_COUNTDOWN, now_us);
    ESP_LOGI(TAG, "Aceno detectado! Iniciando contagem regressiva (2,0 s) para "
                  "EXPLORING...");
  } else if (s_sup.state == STATE_READY_FAST_RUN) {
    s_sup.countdown_target = STATE_FAST_RUNNING;
    prv_transition_state_locked(STATE_COUNTDOWN, now_us);
    ESP_LOGI(TAG, "Aceno detectado! Iniciando contagem regressiva (2,0 s) para "
                  "FAST_RUNNING...");
  }

  (void)xSemaphoreGive(s_sup_mutex);
}

/* ============================================================================
 * Tratamento de Eventos de IHM e Detector de Aceno Frontal (50 Hz)
 * ========================================================================== */

static void prv_handle_hmi_event(const msg_hmi_event_t *evt, int64_t now_us) {
  robot_sys_state_t cur_state = STATE_IDLE;
  bool boot_fault = false;
  bool diag_aborted = false;
  if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
    cur_state = s_sup.state;
    boot_fault = s_sup.boot_hw_fault_latched;
    if (s_sup.diag_running &&
        ((evt->type == HMI_EVT_CLICK_1) || (evt->type == HMI_EVT_LONG_PRESS))) {
      /* Qualquer acionamento no botão Key1 interrompe imediatamente o
       * diagnóstico de bancada. */
      s_sup.diag_abort = true;
      diag_aborted = true;
    }
    (void)xSemaphoreGive(s_sup_mutex);
  }

  if (diag_aborted) {
    ESP_LOGW(TAG, "Diagnostico de bancada abortado via botao Key1");
    return;
  }

  switch (evt->type) {
  case HMI_EVT_CLICK_1:
    if ((cur_state == STATE_IDLE) || (cur_state == STATE_ARMED_EXPLORE) ||
        (cur_state == STATE_READY_FAST_RUN)) {
      prv_toggle_goal_mode(now_us);
    } else if (cur_state == STATE_COUNTDOWN) {
      /* 1 clique durante contagem regressiva cancela a largada com segurança */
      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        const robot_sys_state_t back =
            (s_sup.countdown_target == STATE_FAST_RUNNING)
                ? STATE_READY_FAST_RUN
                : STATE_ARMED_EXPLORE;
        prv_transition_state_locked(back, now_us);
        (void)xSemaphoreGive(s_sup_mutex);
      }
      ESP_LOGW(TAG, "Contagem regressiva cancelada pelo operador");
    } else if ((cur_state == STATE_GOAL_STOPPED) ||
               (cur_state == STATE_FAULT)) {
      if ((cur_state == STATE_FAULT) && boot_fault) {
        /* Falha crítica de hardware no boot não pode ser ignorada via botão */
        ESP_LOGW(TAG, "Falha critica de boot (SUP_FAULT_BOOT_HW) travada; "
                      "corrija o hardware e reinicie");
        break;
      }
      motion_ctrl_abort();
      motion_ctrl_clear_stall();
      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        s_sup.fault_code = SUP_FAULT_NONE;
        prv_transition_state_locked(STATE_IDLE, now_us);
        (void)xSemaphoreGive(s_sup_mutex);
      }
    }
    break;

  case HMI_EVT_CLICK_2:
    if (boot_fault) {
      ESP_LOGE(TAG, "Comando bloqueado: falha critica de hardware no boot "
                    "(SUP_FAULT_BOOT_HW)");
      break;
    }
    if (!prv_is_motion_state(cur_state) && (cur_state != STATE_CALIBRATING)) {
      prv_arm_new_exploration(6U, now_us);
    }
    break;

  case HMI_EVT_CLICK_3:
    if (boot_fault) {
      ESP_LOGE(TAG, "Comando bloqueado: falha critica de hardware no boot "
                    "(SUP_FAULT_BOOT_HW)");
      break;
    }
    if (!prv_is_motion_state(cur_state) && (cur_state != STATE_CALIBRATING)) {
      prv_arm_new_exploration(16U, now_us);
    }
    break;

  case HMI_EVT_CLICK_4:
    if (boot_fault) {
      ESP_LOGE(TAG, "Comando bloqueado: falha critica de hardware no boot "
                    "(SUP_FAULT_BOOT_HW)");
      break;
    }
    if ((cur_state == STATE_IDLE) || (cur_state == STATE_ARMED_EXPLORE) ||
        (cur_state == STATE_GOAL_STOPPED)) {
      prv_try_load_nvs_for_fast_run(true, now_us);
    }
    break;

  case HMI_EVT_LONG_PRESS:
    if (prv_is_motion_state(cur_state) || (cur_state == STATE_COUNTDOWN)) {
      motion_ctrl_abort();
      motion_ctrl_clear_stall();
      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        prv_transition_state_locked(STATE_IDLE, now_us);
        (void)xSemaphoreGive(s_sup_mutex);
      }
      ESP_LOGW(TAG, "Abort de emergencia via clique longo -> STATE_IDLE");
    } else if ((cur_state == STATE_FAULT) ||
               (cur_state == STATE_GOAL_STOPPED)) {
      if ((cur_state == STATE_FAULT) && boot_fault) {
        ESP_LOGW(TAG, "Falha critica de boot (SUP_FAULT_BOOT_HW) travada; "
                      "corrija o hardware e reinicie");
        break;
      }
      motion_ctrl_abort();
      motion_ctrl_clear_stall();
      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        s_sup.fault_code = SUP_FAULT_NONE;
        prv_transition_state_locked(STATE_IDLE, now_us);
        (void)xSemaphoreGive(s_sup_mutex);
      }
    } else if ((cur_state == STATE_IDLE) ||
               (cur_state == STATE_ARMED_EXPLORE) ||
               (cur_state == STATE_READY_FAST_RUN)) {
      if (boot_fault) {
        ESP_LOGE(TAG, "Comando bloqueado: falha critica de hardware no boot "
                      "(SUP_FAULT_BOOT_HW)");
        break;
      }
      motion_ctrl_abort();
      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        prv_transition_state_locked(STATE_CALIBRATING, now_us);
        (void)xSemaphoreGive(s_sup_mutex);
      }
      ESP_LOGI(TAG, "Clique longo: iniciando rotina de autocalibracao...");
    }
    break;

  case HMI_EVT_WAVE_START:
    if ((cur_state == STATE_ARMED_EXPLORE) ||
        (cur_state == STATE_READY_FAST_RUN)) {
      prv_trigger_countdown_from_wave(now_us);
    }
    break;

  default:
    break;
  }
}

/**
 * @brief Avalia o canal frontal APDS-9960 para reconhecer aceno sem toque.
 * @details Sequência exigida:
 *          1. Frente livre (`dist_mm > 80 mm`) por >= 200 ms;
 *          2. Mão aproximada (`dist_mm < HMI_WAVE_TRIGGER_MM = 60 mm`) mantida
 * por >= 280 ms;
 *          3. Mão retirada novamente (`dist_mm > 80 mm`) dentro de 3 s.
 */
static void prv_process_wave_detector(robot_sys_state_t cur_state,
                                      int64_t now_us) {
  if ((cur_state != STATE_ARMED_EXPLORE) &&
      (cur_state != STATE_READY_FAST_RUN)) {
    return;
  }

  msg_ir_dist_t ir = {0};
  if ((topic_bus_peek_ir_dist(&ir) != ESP_OK) || !ir.front.valid) {
    return;
  }

  const float d = ir.front.dist_mm;
  const bool is_clear = (d > SUP_WAVE_CLEAR_THRESH_MM);
  const bool is_near = (d < HMI_WAVE_TRIGGER_MM);

  switch (s_wave.st) {
  case WAVE_WAIT_CLEAR:
    if (is_clear) {
      if ((now_us - s_wave.phase_enter_us) >=
          ((int64_t)SUP_WAVE_CLEAR_MIN_MS * 1000LL)) {
        s_wave.st = WAVE_READY;
        s_wave.phase_enter_us = now_us;
      }
    } else {
      s_wave.phase_enter_us = now_us;
    }
    break;

  case WAVE_READY:
    if (is_near) {
      s_wave.st = WAVE_HOLDING;
      s_wave.phase_enter_us = now_us;
      s_wave.last_seen_near_us = now_us;
    }
    break;

  case WAVE_HOLDING:
    if (is_near) {
      s_wave.last_seen_near_us = now_us;
      if ((now_us - s_wave.phase_enter_us) >=
          ((int64_t)SUP_WAVE_HOLD_MIN_MS * 1000LL)) {
        s_wave.st = WAVE_WAIT_WITHDRAW;
        s_wave.phase_enter_us = now_us;
        ESP_LOGD(TAG,
                 "Aceno armado (mao mantida a %.1f mm), aguardando retirada...",
                 (double)d);
      }
    } else if ((now_us - s_wave.last_seen_near_us) >
               ((int64_t)SUP_WAVE_GLITCH_GRACE_MS * 1000LL)) {
      s_wave.st = WAVE_READY;
      s_wave.phase_enter_us = now_us;
    }
    break;

  case WAVE_WAIT_WITHDRAW:
    if (is_clear) {
      prv_reset_wave_detector(now_us);
      const msg_hmi_event_t wave_evt = {
          .timestamp_us = now_us,
          .type = HMI_EVT_WAVE_START,
          .click_count = 0U,
          .hold_ms = SUP_WAVE_HOLD_MIN_MS,
      };
      (void)topic_bus_send_hmi_event(&wave_evt, 0);
    } else if ((now_us - s_wave.phase_enter_us) >
               ((int64_t)SUP_WAVE_WITHDRAW_TO_MS * 1000LL)) {
      ESP_LOGW(
          TAG,
          "Timeout aguardando retirada da mao no aceno; rearmando detector");
      prv_reset_wave_detector(now_us);
    }
    break;
  }
}

/* ============================================================================
 * Supervisão de Stall e Recuperação Autônoma
 * ========================================================================== */

/**
 * @brief Tenta relocalizar o robô no mapa topológico após colisão/patinagem/stall
 *        sem depender do acúmulo anterior dos encoders.
 *
 * @param reason Descrição curta do gatilho para log de diagnóstico.
 */
static void prv_try_relocalize_after_impact(const char *reason) {
  msg_robot_pose_t pose = {0};
  if (topic_bus_peek_robot_pose(&pose) != ESP_OK) {
    return;
  }

  /* Em campo aberto sem paredes, não há topologia de paredes para HMM; preserva
   * o alinhamento angular do giroscópio 3D e o estado ZUPT/CT atual. */
  if ((pose.sensor_health_mask & SENSOR_HEALTH_WALLS) == 0U) {
    ESP_LOGI(TAG,
             "Pos-impacto (%s) em pista sem paredes: mantendo referencia "
             "inercial (x=%.1f, y=%.1f)",
             reason, (double)pose.x_mm, (double)pose.y_mm);
    return;
  }

  state_est_spatial_metrics_t sp = {0};
  state_estimator_get_spatial_metrics(&sp);

  float fix_x = pose.x_mm;
  float fix_y = pose.y_mm;
  uint8_t fix_cx = pose.cell_x;
  uint8_t fix_cy = pose.cell_y;

  if (maze_map_try_relocalize(
          &pose, sp.d_perp_front_mm, sp.front_wall_present, sp.d_perp_left_mm,
          sp.left_wall_present, sp.d_perp_right_mm, sp.right_wall_present, true,
          &fix_x, &fix_y, &fix_cx, &fix_cy)) {
    /* Atualiza (X, Y) sem zerar ou perturbar a referência 3D do giroscópio */
    state_estimator_correct_pose(fix_x, fix_y, pose.theta_rad, false);
    ESP_LOGW(TAG,
             "Relocalizacao pos-impacto (%s): cel (%u,%u) x=%.1f mm, y=%.1f mm",
             reason, (unsigned)fix_cx, (unsigned)fix_cy, (double)fix_x,
             (double)fix_y);
  } else {
    ESP_LOGW(TAG,
             "Relocalizacao pos-impacto (%s) sem hipotese unica (conf "
             "insuficiente); mantendo pose atual (%.1f, %.1f)",
             reason, (double)pose.x_mm, (double)pose.y_mm);
  }
}

static void prv_handle_stall_supervision_locked(int64_t now_us) {
  if (!prv_is_motion_state(s_sup.state)) {
    return;
  }

  if (s_sup.stall_recovering) {
    if (s_sup.stall_recovery_phase == 0U) {
      /* Aguarda janela de 60 ms para o Core 1 frear, acionar ZUPT (v=0) e
       * estabilizar leituras dos 3 sensores APDS-9960 antes de decidir recuo */
      if ((now_us - s_sup.stall_recovery_ts_us) >= SUP_STALL_ZUPT_SETTLE_US) {
        msg_robot_pose_t pose = {0};
        (void)topic_bus_peek_robot_pose(&pose);

        state_est_spatial_metrics_t sp = {0};
        state_estimator_get_spatial_metrics(&sp);

        /* Só executa recuo se houver parede frontal próxima (< 30 mm livres do
         * focinho) ou se o evento original foi stall/travamento mecânico. Em
         * raspões laterais com frente livre, evita recuo para não entortar. */
        const bool front_blocked =
            sp.front_wall_present &&
            (sp.d_perp_front_mm < (SENSOR_IR_L_FRONT_MM + 30.0f));
        if (!front_blocked && !s_sup.stall_recovery_had_stall) {
          prv_try_relocalize_after_impact("colisao lateral sem bloqueio");
          s_sup.stall_recovering = false;
          s_sup.last_idle_step_us = now_us;
          s_sup.last_clean_move_us = now_us;
          return;
        }

        const uint32_t seq = ++s_sup.traj_seq_counter;
        const motion_segment_t back_seg = {
            .type = SEG_RECOVERY_BACK,
            .seq_id = seq,
            .start_x_mm = pose.x_mm,
            .start_y_mm = pose.y_mm,
            .end_x_mm = pose.x_mm,
            .end_y_mm = pose.y_mm,
            .length_mm = SUP_STALL_RECOVERY_BACK_MM,
            .radius_mm = 0.0f,
            .clothoid_mm = 0.0f,
            .v_entry_mm_s = 0.0f,
            .v_max_mm_s = SUP_STALL_RECOVERY_V_MM_S,
            .v_exit_mm_s = 0.0f,
            .a_acc_mm_s2 = 900.0f,
            .a_dec_mm_s2 = 1200.0f,
            .target_heading_rad = pose.theta_rad,
            .use_walls = false,
            .stop_at_end = true,
        };
        if (topic_bus_send_trajectory_cmd(&back_seg, 0) == ESP_OK) {
          s_sup.stall_recovery_seq = seq;
          s_sup.stall_recovery_phase = 1U;
          s_sup.stall_recovery_ts_us = now_us;
        }
      }
      return;
    }

    /* Fase 1: monitorando recuo controlado */
    if (motion_ctrl_is_stall_detected()) {
      ESP_LOGE(TAG, "Stall persistente durante manobra de recuperacao!");
      motion_ctrl_abort();
      s_sup.fault_code |= SUP_FAULT_STALL_UNRECOVERABLE;
      prv_transition_state_locked(STATE_FAULT, now_us);
      return;
    }

    const bool timed_out =
        ((now_us - s_sup.stall_recovery_ts_us) > SUP_STALL_RECOVERY_TO_US);
    const bool back_done =
        motion_ctrl_is_idle() &&
        (motion_ctrl_get_last_done_seq() >= s_sup.stall_recovery_seq);
    if (back_done || timed_out) {
      if (timed_out) {
        motion_ctrl_abort();
      }
      prv_try_relocalize_after_impact("pos-recuo");
      s_sup.stall_recovering = false;
      s_sup.last_idle_step_us = now_us;
      s_sup.last_clean_move_us = now_us;
      ESP_LOGW(TAG,
               "Recuperacao de colisao/stall concluida; retomando "
               "planejamento");
    }
    return;
  }

  /* Reset do contador se o robô navegou limpo por >= 6 s */
  if ((s_sup.stall_recovery_count > 0U) &&
      ((now_us - s_sup.last_clean_move_us) >= SUP_STALL_RESET_OK_US)) {
    s_sup.stall_recovery_count = 0U;
  }

  const bool stall_now = motion_ctrl_is_stall_detected();
  const bool collision_now = motion_ctrl_is_collision_detected();
  if (stall_now || collision_now) {
    s_sup.stall_recovery_count++;
    ESP_LOGW(TAG,
             "Impacto/travamento detectado (stall=%d, colisao=%d, ocorrencia "
             "%u/%u, estado=%d)",
             (int)stall_now, (int)collision_now,
             (unsigned)s_sup.stall_recovery_count,
             (unsigned)SUP_MAX_STALL_RECOVERIES, (int)s_sup.state);

    if ((s_sup.state == STATE_FAST_RUNNING) ||
        (s_sup.stall_recovery_count > SUP_MAX_STALL_RECOVERIES)) {
      motion_ctrl_abort();
      s_sup.fault_code |= SUP_FAULT_STALL_UNRECOVERABLE;
      prv_transition_state_locked(STATE_FAULT, now_us);
      return;
    }

    /* Inicia recuperação controlada em EXPLORING / RETURNING_HOME e invalida
     * plano contínuo de retorno para recompilar a partir da célula real */
    motion_ctrl_abort();
    motion_ctrl_clear_stall();
    s_sup.return_plan_compiled = false;
    s_sup.return_total_segs = 0U;
    s_sup.return_sent_idx = 0U;
    s_sup.stall_recovering = true;
    s_sup.stall_recovery_had_stall = stall_now;
    s_sup.stall_recovery_phase = 0U;
    s_sup.stall_recovery_ts_us = now_us;
  }
}

/* ============================================================================
 * Polling Não-Bloqueante de Comandos de Diagnóstico via UART0 (50 Hz)
 * ========================================================================== */

/**
 * @brief Lê comandos de caractere único da UART0 sem bloquear nem instalar
 * driver UART.
 *
 * @details
 * Usa `esp_rom_output_rx_one_char()` (ESP-IDF v6.1) para conviver sem conflito
 * com `ESP_LOG*` e com a renderização VT100 do `mm_console_viz`. Comandos leves
 * (`p`, `?`, `x`) agem imediatamente; comandos longos (`e`, `m`) enfileiram
 * `s_sup.diag_req` para execução na `task_nav_planner` (Core 0 Prio 5),
 * mantendo `task_supervisor` responsiva.
 */
static void prv_poll_uart_diag_commands(void) {
  uint8_t raw = 0U;
  while (esp_rom_output_rx_one_char(&raw) == 0) {
    char cmd = (char)raw;
    if ((cmd == '\r') || (cmd == '\n') || (cmd == ' ') || (cmd == '\t')) {
      continue;
    }
    if ((cmd >= 'A') && (cmd <= 'Z')) {
      cmd = (char)(cmd + ('a' - 'A'));
    }

    if (cmd == 'p') {
      const bool next_en = !console_viz_is_enabled();
      console_viz_set_enabled(next_en);
      ESP_LOGI(TAG, "UART0 cmd 'p': visualizador VT100 %s",
               next_en ? "ATIVO (retomado)" : "PAUSADO (logs limpos)");
      continue;
    }

    if ((cmd == '?') || (cmd == 'h')) {
      ESP_LOGI(
          TAG,
          "Diagnostico UART0: [e]=sensores/encoders (5s) | [m]=teste motores | "
          "[c]=calib metrológica rodas 2880mm/N20 (NVS) | [k]=calib IR APDS-9960 (NVS) | "
          "[z]=reset calib NVS | [r]=iniciar corrida armada | [p]=pausa tela | [x]=abortar");
      continue;
    }

    if (cmd == 'r') {
      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        if ((s_sup.state == STATE_ARMED_EXPLORE) || (s_sup.state == STATE_READY_FAST_RUN)) {
          s_sup.countdown_target = (s_sup.state == STATE_READY_FAST_RUN)
                                       ? STATE_FAST_RUNNING
                                       : STATE_EXPLORING;
          prv_transition_state_locked(STATE_COUNTDOWN, esp_timer_get_time());
          ESP_LOGI(TAG, "UART0 cmd 'r': contagem regressiva de largada iniciada!");
        } else {
          ESP_LOGW(TAG, "UART0 cmd 'r' ignorado: arme o robo antes (2/3/4 cliques ou Key1)");
        }
        (void)xSemaphoreGive(s_sup_mutex);
      }
      continue;
    }

    if ((cmd == 'x') || (cmd == 'q')) {
      bool was_running = false;
      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        if (s_sup.diag_running || (s_sup.diag_req != '\0')) {
          s_sup.diag_abort = true;
          s_sup.diag_req = '\0';
          s_sup.diag_step_key = '\0';
          was_running = true;
        }
        (void)xSemaphoreGive(s_sup_mutex);
      }
      if (was_running) {
        ESP_LOGW(TAG, "UART0 cmd '%c': abort de diagnostico solicitado!", cmd);
      }
      continue;
    }

    /* Enquanto um assistente interativo ('c'/'k') aguarda tecla, encaminha opcoes */
    if ((cmd == 'g') || (cmd == 's') || (cmd == 'y') || (cmd == 'm') || (cmd == 'a')) {
      bool routed = false;
      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        if (s_sup.diag_running) {
          s_sup.diag_step_key = cmd;
          routed = true;
        }
        (void)xSemaphoreGive(s_sup_mutex);
      }
      if (routed) {
        continue;
      }
    }

    if ((cmd == 'e') || (cmd == 'm') || (cmd == 'c') || (cmd == 'k') ||
        (cmd == 'z')) {
      bool accepted = false;
      bool busy = false;
      robot_sys_state_t st = STATE_IDLE;

      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        st = s_sup.state;
        if (s_sup.diag_running || (s_sup.diag_req != '\0')) {
          busy = true;
        } else if ((st == STATE_IDLE) || (st == STATE_FAULT)) {
          s_sup.diag_req = cmd;
          s_sup.diag_step_key = '\0';
          s_sup.diag_abort = false;
          accepted = true;
        }
        (void)xSemaphoreGive(s_sup_mutex);
      }

      if (accepted) {
        ESP_LOGI(TAG,
                 "UART0 cmd '%c' aceito (estado=%d); iniciando diagnostico em "
                 "bancada...",
                 cmd, (int)st);
      } else if (busy) {
        ESP_LOGW(TAG,
                 "UART0 cmd '%c' ignorado: ja existe diagnostico em andamento "
                 "(envie 'x' para abortar)",
                 cmd);
      } else {
        ESP_LOGW(TAG,
                 "UART0 cmd '%c' rejeitado: comando permitido apenas em "
                 "STATE_IDLE ou STATE_FAULT (atual=%d)",
                 cmd, (int)st);
      }
    }
  }
}

/* ============================================================================
 * Tarefa `task_supervisor` (Core 0, Prioridade 7, 50 Hz)
 * ========================================================================== */

static void prv_task_supervisor(void *arg) {
  (void)arg;
  const TickType_t period_ticks = pdMS_TO_TICKS(SUP_LOOP_PERIOD_MS);
  TickType_t last_wake = xTaskGetTickCount();

  ESP_LOGI(TAG, "task_supervisor iniciada (Core %d, Prio %u, %u Hz)",
           (int)xPortGetCoreID(), (unsigned)SUP_TASK_PRIO,
           (unsigned)(1000U / SUP_LOOP_PERIOD_MS));

  for (;;) {
    (void)xTaskDelayUntil(&last_wake, period_ticks);
    const int64_t now_us = esp_timer_get_time();

    /* 1. Drena todos os eventos discretos pendentes na fila FIFO HMI_EVENT */
    msg_hmi_event_t evt;
    while (topic_bus_recv_hmi_event(&evt, 0) == ESP_OK) {
      prv_handle_hmi_event(&evt, now_us);
    }

    /* 1b. Faz polling não-bloqueante de comandos de diagnóstico via UART0 */
    prv_poll_uart_diag_commands();

    /* 2. Avalia aceno frontal e atualiza contagem/orçamento/stall sob mutex */
    if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
      const robot_sys_state_t st = s_sup.state;

      /* Detector de aceno sem toque + fallback automático sem APDS-9960 frontal */
      prv_process_wave_detector(st, now_us);
      if ((st == STATE_ARMED_EXPLORE) || (st == STATE_READY_FAST_RUN)) {
        msg_ir_dist_t ir_chk = {0};
        const bool ir_f_online = (topic_bus_peek_ir_dist(&ir_chk) == ESP_OK) &&
                                 ir_chk.front.valid &&
                                 ((now_us - ir_chk.front.timestamp_us) < 500000LL);
        if (!ir_f_online && ((now_us - s_sup.state_enter_us) >= SUP_NO_IR_AUTO_START_US)) {
          s_sup.countdown_target = (st == STATE_READY_FAST_RUN)
                                       ? STATE_FAST_RUNNING
                                       : STATE_EXPLORING;
          prv_transition_state_locked(STATE_COUNTDOWN, now_us);
          ESP_LOGW(TAG, "IR frontal offline no armamento: iniciando contagem regressiva automatica!");
        }
      }

      /* Contagem regressiva visual (2000 ms) */
      if (st == STATE_COUNTDOWN) {
        if (s_sup.countdown_ms > SUP_LOOP_PERIOD_MS) {
          s_sup.countdown_ms -= SUP_LOOP_PERIOD_MS;
          s_sup.state_dirty = true;
        } else {
          s_sup.countdown_ms = 0U;
          const robot_sys_state_t target = s_sup.countdown_target;
          (void)xSemaphoreGive(s_sup_mutex);

          uint8_t sx = 0U, sy = 0U;
          if (target == STATE_FAST_RUNNING) {
            const maze_map_t *map = NULL;
            if (topic_bus_maze_acquire_read(&map) == ESP_OK) {
              sx = map->start_x;
              sy = map->start_y;
              topic_bus_maze_release_read();
            }
          }

          prv_prepare_motion_start(sx, sy);
          if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) != pdTRUE) {
            continue;
          }
          if (s_sup.state == STATE_COUNTDOWN) {
            prv_transition_state_locked(target, esp_timer_get_time());
          }
        }
      }

      /* Orçamento regulamentar X TUR de 10 minutos (600 000 ms) */
      if (prv_is_motion_state(s_sup.state)) {
        const int64_t elapsed_ms = (now_us - s_sup.round_start_us) / 1000LL;
        s_sup.explore_elapsed_ms = (elapsed_ms > 0) ? (uint32_t)elapsed_ms : 0U;

        if (s_sup.explore_elapsed_ms >= TUR_ROUND_LIMIT_MS) {
          ESP_LOGE(
              TAG,
              "Limite regulamentar X TUR (600 s) atingido! Parada segura.");
          motion_ctrl_abort();
          s_sup.fault_code |= SUP_FAULT_ROUND_TIMEOUT;
          prv_transition_state_locked(STATE_FAULT, now_us);
        } else {
          prv_handle_stall_supervision_locked(now_us);
        }
      }

      /* Publicação cadenciada (imediata em transição, 10 Hz em movimento, 1 Hz
       * em repouso) */
      const int64_t pub_period_us =
          prv_is_motion_state(s_sup.state) || (s_sup.state == STATE_COUNTDOWN)
              ? SUP_STATE_HEARTBEAT_US
              : 1000000LL;
      if (s_sup.state_dirty ||
          ((now_us - s_sup.last_pub_us) >= pub_period_us)) {
        prv_publish_system_state_locked(now_us);
      }

      (void)xSemaphoreGive(s_sup_mutex);
    }
  }
}

/* ============================================================================
 * Rotinas do Planejador Tático (`task_nav_planner`)
 * ========================================================================== */

/**
 * @brief Executa calibração completa de 4 fases fora da task de supervisão de
 * 50 Hz.
 */
static void prv_planner_run_calibration(int64_t now_us) {
  ESP_LOGI(TAG, "Executando imu_auto_calib_run() (4 fases)...");
  memset(&s_calib_tmp, 0, sizeof(s_calib_tmp));

  esp_err_t err = imu_auto_calib_run(&s_calib_tmp);
  if (err == ESP_OK) {
    (void)imu_auto_calib_set_active(&s_calib_tmp);
    (void)drv_apds9960_set_calib(s_calib_tmp.ir);
    (void)drv_encoder_pcnt_set_scale(s_calib_tmp.mm_per_count_left,
                                     s_calib_tmp.mm_per_count_right);
    ml_adaptive_reset(s_calib_tmp.mu_floor);
    drv_apds9960_reset_filters();
    state_estimator_reset_pose(0.5f * MAZE_CELL_SIZE_MM,
                               0.5f * MAZE_CELL_SIZE_MM, SUP_PI_2_F);

    if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
      if (s_sup.state == STATE_CALIBRATING) {
        s_sup.calib_ok = true;
        s_sup.calib_req = false;
        prv_transition_state_locked(STATE_IDLE, esp_timer_get_time());
      }
      (void)xSemaphoreGive(s_sup_mutex);
    }
    ESP_LOGI(TAG, "Autocalibracao concluida com sucesso -> STATE_IDLE");
  } else {
    ESP_LOGE(TAG, "Autocalibracao falhou (%s)!", esp_err_to_name(err));
    if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
      if (s_sup.state == STATE_CALIBRATING) {
        s_sup.calib_req = false;
        s_sup.fault_code |= SUP_FAULT_CALIB_FAILED;
        prv_transition_state_locked(STATE_FAULT, now_us);
      }
      (void)xSemaphoreGive(s_sup_mutex);
    }
  }
}

/**
 * @brief Aplica fallback para sala aberta 2x2 caso `GOAL_MODE_CENTER` não
 * confirme.
 */
static bool prv_apply_open_2x2_fallback(uint8_t base_x, uint8_t base_y) {
  maze_map_t *map = NULL;
  if (topic_bus_maze_acquire_write(&map) != ESP_OK) {
    return false;
  }

  if ((base_x >= (uint8_t)(map->size - 1U)) ||
      (base_y >= (uint8_t)(map->size - 1U))) {
    topic_bus_maze_release_write(false);
    return false;
  }

  for (uint8_t x = 0U; x < map->size; x++) {
    for (uint8_t y = 0U; y < map->size; y++) {
      map->grid[x][y].flags &= (uint8_t)~CELL_FLAG_GOAL;
    }
  }

  const uint8_t pts[4][2] = {
      {base_x, base_y},
      {(uint8_t)(base_x + 1U), base_y},
      {base_x, (uint8_t)(base_y + 1U)},
      {(uint8_t)(base_x + 1U), (uint8_t)(base_y + 1U)},
  };

  map->goal_count = 4U;
  for (uint8_t i = 0U; i < 4U; i++) {
    const uint8_t gx = pts[i][0];
    const uint8_t gy = pts[i][1];
    map->goal_cells[i][0] = gx;
    map->goal_cells[i][1] = gy;
    map->grid[gx][gy].flags |= CELL_FLAG_GOAL;
    if (map->grid[gx][gy].visited_count > 0U) {
      map->goal_confirmed = true;
    }
  }

  topic_bus_maze_release_write(true);
  ESP_LOGW(TAG, "Fallback sala aberta 2x2 aplicado em (%u,%u) como meta",
           (unsigned)base_x, (unsigned)base_y);
  return true;
}

/**
 * @brief Envia segmentos gerados para a fila `TOPIC_TRAJECTORY_CMD`.
 */
static esp_err_t prv_dispatch_segments(const motion_segment_t *segs,
                                       uint16_t count) {
  for (uint16_t i = 0U; i < count; i++) {
    esp_err_t err = topic_bus_send_trajectory_cmd(&segs[i], pdMS_TO_TICKS(10));
    if (err != ESP_OK) {
      return err;
    }
  }
  return ESP_OK;
}

/**
 * @brief Passo de planejamento durante `STATE_EXPLORING` e
 * `STATE_RETURNING_HOME`.
 */
static void prv_planner_step_explore_or_return(robot_sys_state_t state,
                                               uint8_t grid_size,
                                               uint32_t elapsed_ms,
                                               int64_t now_us) {
  /* Durante retorno contínuo compilado (`STATE_RETURNING_HOME`), alimentamos a
   * fila de 32 segmentos sem esperar o robô parar em cada célula, seguindo a
   * mesma estratégia sem perda de segmentos usada em `prv_planner_step_fast_run`. */
  if (state == STATE_RETURNING_HOME) {
    bool ret_compiled = false;
    uint16_t ret_total = 0U;
    uint16_t ret_sent = 0U;
    uint32_t ret_last_seq = 0U;

    if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
      ret_compiled = s_sup.return_plan_compiled;
      ret_total = s_sup.return_total_segs;
      ret_sent = s_sup.return_sent_idx;
      ret_last_seq = s_sup.return_last_seq;
      (void)xSemaphoreGive(s_sup_mutex);
    }

    if (ret_compiled) {
      while (ret_sent < ret_total) {
        if (topic_bus_trajectory_cmd_waiting() >=
            (TOPIC_BUS_TRAJECTORY_CMD_LEN - 2U)) {
          break;
        }
        if (topic_bus_send_trajectory_cmd(&s_fast_segs[ret_sent], 0) !=
            ESP_OK) {
          break;
        }
        ret_sent++;
      }

      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        s_sup.return_sent_idx = ret_sent;
        (void)xSemaphoreGive(s_sup_mutex);
      }

      if ((ret_sent < ret_total) || !motion_ctrl_is_idle() ||
          (motion_ctrl_get_last_done_seq() < ret_last_seq)) {
        return;
      }

      /* Todos os segmentos do retorno contínuo concluídos: cai no fluxo normal
       * para verificar chegada em `(start_x, start_y)`, alinhar ao Norte e salvar NVS */
      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        s_sup.return_plan_compiled = false;
        s_sup.return_total_segs = 0U;
        s_sup.return_sent_idx = 0U;
        s_sup.prev_motion_idle = true;
        s_sup.last_idle_step_us = now_us;
        (void)xSemaphoreGive(s_sup_mutex);
      }
    }
  }

  const bool idle_now = motion_ctrl_is_idle();
  if (!idle_now) {
    if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
      s_sup.prev_motion_idle = false;
      (void)xSemaphoreGive(s_sup_mutex);
    }
    return;
  }

  /* Garante janela de assentamento no centro da célula para `task_mapper`
   * consolidar IR */
  int64_t enter_us = 0;
  int64_t idle_step_us = 0;
  bool first_enter = false;
  bool fallback_used = false;
  uint32_t seq_counter = 0U;

  if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
    if (!s_sup.prev_motion_idle) {
      s_sup.prev_motion_idle = true;
      s_sup.last_idle_step_us = now_us;
    }
    enter_us = s_sup.state_enter_us;
    idle_step_us = s_sup.last_idle_step_us;
    first_enter = ((now_us - enter_us) < SUP_EXPLORE_SETTLE_US);
    fallback_used = s_sup.fallback_2x2_active;
    seq_counter = s_sup.traj_seq_counter;
    (void)xSemaphoreGive(s_sup_mutex);
  }

  if (first_enter || ((now_us - idle_step_us) < SUP_STEP_SETTLE_US)) {
    return;
  }

  msg_robot_pose_t pose = {0};
  if (topic_bus_peek_robot_pose(&pose) != ESP_OK) {
    return;
  }

  const maze_map_t *map = NULL;
  if (topic_bus_maze_acquire_read(&map) != ESP_OK) {
    return;
  }

  const uint8_t cur_x =
      (pose.cell_x < map->size) ? pose.cell_x : (uint8_t)(map->size - 1U);
  const uint8_t cur_y =
      (pose.cell_y < map->size) ? pose.cell_y : (uint8_t)(map->size - 1U);
  const maze_dir_t cur_dir = pose.heading_dir;
  const uint32_t budget_ms = prv_explore_budget_ms(grid_size);

  if (state == STATE_EXPLORING) {
    if (!map->goal_confirmed) {
      /* Em GOAL_MODE_AUTO_2X2, verifica continuamente se alguma sala aberta 2x2
       * surgiu */
      if (map->goal_mode == GOAL_MODE_AUTO_2X2) {
        uint8_t bx = 0U, by = 0U;
        if (maze_map_find_open_2x2(map, &bx, &by)) {
          topic_bus_maze_release_read();
          if (prv_apply_open_2x2_fallback(bx, by)) {
            if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
              s_sup.fallback_2x2_active = true;
              s_sup.fallback_2x2_x = bx;
              s_sup.fallback_2x2_y = by;
              (void)xSemaphoreGive(s_sup_mutex);
            }
          }
          return;
        }
      }

      uint8_t nx = cur_x, ny = cur_y;
      maze_dir_t ndir = cur_dir;
      esp_err_t ff_err =
          solver_flood_fill(map, cur_x, cur_y, cur_dir, true, &nx, &ny, &ndir);

      /* No modo AUTO_2X2, ao atingir a semente provisória sem confirmar sala
       * 2x2, redireciona o robô para a célula não visitada mais próxima até
       * localizar a meta. */
      if ((map->goal_mode == GOAL_MODE_AUTO_2X2) &&
          ((ff_err != ESP_OK) || ((nx == cur_x) && (ny == cur_y)))) {
        ff_err = solver_flood_fill_nearest_unvisited(map, cur_x, cur_y, cur_dir,
                                                     &nx, &ny, &ndir);
      }

      /* Fallback para sala aberta 2x2 caso GOAL_MODE_CENTER esteja bloqueada ou
       * tarde */
      bool try_2x2 =
          (!fallback_used) && (map->goal_mode == GOAL_MODE_CENTER) &&
          ((ff_err != ESP_OK) || (elapsed_ms >= ((budget_ms * 85U) / 100U)));
      if (try_2x2) {
        uint8_t bx = 0U, by = 0U;
        if (maze_map_find_open_2x2(map, &bx, &by)) {
          topic_bus_maze_release_read();
          if (prv_apply_open_2x2_fallback(bx, by)) {
            if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
              s_sup.fallback_2x2_active = true;
              s_sup.fallback_2x2_x = bx;
              s_sup.fallback_2x2_y = by;
              (void)xSemaphoreGive(s_sup_mutex);
            }
            return; /* Reavalia no próximo tick com goal_cells atualizado */
          }
          return;
        }
      }

      if ((ff_err != ESP_OK) || (elapsed_ms >= budget_ms)) {
        /* Meta inalcançável ou budget de exploração esgotado: retorna ao início
         */
        topic_bus_maze_release_read();
        if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
          prv_transition_state_locked(STATE_RETURNING_HOME, now_us);
          (void)xSemaphoreGive(s_sup_mutex);
        }
        ESP_LOGW(TAG,
                 "Exploracao encerrada sem confirmar meta (err=%s, t=%lu ms) "
                 "-> RETURNING_HOME",
                 esp_err_to_name(ff_err), (unsigned long)elapsed_ms);
        return;
      }

      uint16_t seg_cnt = 0U;
      esp_err_t tr_err = trajectory_build_explore_step(
          map, cur_x, cur_y, cur_dir, nx, ny, ndir, pose.x_mm, pose.y_mm,
          fabsf(pose.v_mm_s), false, true, &seq_counter, s_step_segs, 6U,
          &seg_cnt);
      topic_bus_maze_release_read();

      if ((tr_err == ESP_OK) && (seg_cnt > 0U)) {
        (void)prv_dispatch_segments(s_step_segs, seg_cnt);
        if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
          s_sup.traj_seq_counter = seq_counter;
          s_sup.prev_motion_idle = false;
          (void)xSemaphoreGive(s_sup_mutex);
        }
      }
      return;
    }

    /* Meta já confirmada: verifica convergência ótima via Dijkstra (t_opt >=
     * 0.98 * t_known) */
    uint8_t exp_tx = cur_x, exp_ty = cur_y;
    bool fast_ready = false;
    esp_err_t opt_err =
        solver_check_optimality(map, map->start_x, map->start_y, DIR_NORTH,
                                &s_planner_path, &exp_tx, &exp_ty, &fast_ready);
    const bool has_known = (opt_err == ESP_OK) &&
                           (s_planner_path.length > 0U) &&
                           (s_planner_path.t_known_ms < UINT32_MAX);

    if (opt_err == ESP_OK) {
      if (has_known) {
        (void)console_viz_set_highlight_path(&s_planner_path);
      }
      prv_publish_nav_status(s_planner_path.t_known_ms, s_planner_path.t_opt_ms,
                             fast_ready, map->goal_confirmed,
                             has_known ? s_planner_path.length : 0U);
    }

    const bool any_ir_online =
        (pose.sensor_health_mask & (SENSOR_HEALTH_IR_FRONT | SENSOR_HEALTH_IR_LEFT | SENSOR_HEALTH_IR_RIGHT)) != 0U;
    const bool has_walls_map =
        (pose.sensor_health_mask & SENSOR_HEALTH_WALLS) != 0U;
    /* Em pista sem paredes (`!has_walls_map`), a melhor rota até a meta é
     * imediata após `goal_confirmed` — não realiza explorações extras inúteis */
    if (fast_ready ||
        (has_known && (!any_ir_online || !has_walls_map ||
                       (elapsed_ms >= budget_ms)))) {
      if (has_known) {
        /* Seguro sem mutex adicional: `task_nav_planner` é a única tarefa que
         * lê/escreve `s_fast_best_path` sequencialmente entre EXPLORE/RETURN/FAST */
        s_fast_best_path = s_planner_path;
      }
      topic_bus_maze_release_read();
      if (fast_ready || (has_known && !has_walls_map)) {
        maze_map_t *wmap = NULL;
        if (topic_bus_maze_acquire_write(&wmap) == ESP_OK) {
          wmap->fast_run_ready = true;
          topic_bus_maze_release_write(true);
        }
      }
      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        prv_transition_state_locked(STATE_RETURNING_HOME, now_us);
        (void)xSemaphoreGive(s_sup_mutex);
      }
      ESP_LOGI(TAG,
               "Rota otima atingida (ready=%d, walls=%d, T_known=%lu ms, "
               "T_opt=%lu ms) -> RETURNING_HOME",
               (int)fast_ready, (int)has_walls_map,
               (unsigned long)s_planner_path.t_known_ms,
               (unsigned long)s_planner_path.t_opt_ms);
      return;
    }

    /* Quando ainda há potencial de atalho em pista com paredes, prioriza o nó
     * desconhecido mais próximo do caminho otimista em vez de vagar aleatoriamente */
    uint8_t opt_tx = exp_tx, opt_ty = exp_ty;
    if (solver_find_nearest_unknown_on_opt_path(map, map->start_x, map->start_y,
                                                DIR_NORTH, cur_x, cur_y,
                                                &opt_tx, &opt_ty) == ESP_OK) {
      exp_tx = opt_tx;
      exp_ty = opt_ty;
    }

    /* Busca próximo passo em direção à célula desconhecida prioritária */
    uint8_t nx = cur_x, ny = cur_y;
    maze_dir_t ndir = cur_dir;
    esp_err_t ff_err = solver_flood_fill_to_target(
        map, cur_x, cur_y, cur_dir, exp_tx, exp_ty, &nx, &ny, &ndir);
    if ((ff_err != ESP_OK) || ((cur_x == exp_tx) && (cur_y == exp_ty))) {
      /* Alvo já visitado ou inalcançável: tenta voltar para home */
      topic_bus_maze_release_read();
      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        prv_transition_state_locked(STATE_RETURNING_HOME, now_us);
        (void)xSemaphoreGive(s_sup_mutex);
      }
      return;
    }

    uint16_t seg_cnt = 0U;
    esp_err_t tr_err = trajectory_build_explore_step(
        map, cur_x, cur_y, cur_dir, nx, ny, ndir, pose.x_mm, pose.y_mm,
        fabsf(pose.v_mm_s), false, true, &seq_counter, s_step_segs, 6U,
        &seg_cnt);
    topic_bus_maze_release_read();

    if ((tr_err == ESP_OK) && (seg_cnt > 0U)) {
      (void)prv_dispatch_segments(s_step_segs, seg_cnt);
      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        s_sup.traj_seq_counter = seq_counter;
        s_sup.prev_motion_idle = false;
        (void)xSemaphoreGive(s_sup_mutex);
      }
    }
    return;
  }

  /* --- STATE_RETURNING_HOME --- */
  if ((cur_x == map->start_x) && (cur_y == map->start_y)) {
    /* Na célula de largada: alinha para DIR_NORTH antes de finalizar e salvar
     * NVS */
    if (cur_dir != DIR_NORTH) {
      uint16_t seg_cnt = 0U;
      esp_err_t tr_err = trajectory_build_explore_step(
          map, cur_x, cur_y, cur_dir, cur_x, cur_y, DIR_NORTH, pose.x_mm,
          pose.y_mm, 0.0f, false, true, &seq_counter, s_step_segs, 6U,
          &seg_cnt);
      topic_bus_maze_release_read();

      if ((tr_err == ESP_OK) && (seg_cnt > 0U)) {
        (void)prv_dispatch_segments(s_step_segs, seg_cnt);
        if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
          s_sup.traj_seq_counter = seq_counter;
          s_sup.prev_motion_idle = false;
          (void)xSemaphoreGive(s_sup_mutex);
        }
      }
      return;
    }

    /* Recalcula melhor rota conhecida, marca fast_run_ready e salva mapa em NVS
     */
    uint8_t tx = 0U, ty = 0U;
    bool ready = false;
    esp_err_t opt_err =
        solver_check_optimality(map, map->start_x, map->start_y, DIR_NORTH,
                                &s_fast_best_path, &tx, &ty, &ready);
    const bool has_known = (opt_err == ESP_OK) &&
                           (s_fast_best_path.length > 0U) &&
                           (s_fast_best_path.t_known_ms < UINT32_MAX);
    const bool gconf = map->goal_confirmed;
    topic_bus_maze_release_read();

    if (has_known) {
      maze_map_t *wmap = NULL;
      if (topic_bus_maze_acquire_write(&wmap) == ESP_OK) {
        wmap->fast_run_ready = true;
        topic_bus_maze_release_write(true);
      }
    }

    const maze_map_t *rmap = NULL;
    if (topic_bus_maze_acquire_read(&rmap) == ESP_OK) {
      esp_err_t nvs_err = storage_nvs_save_maze(rmap);
      topic_bus_maze_release_read();
      if (nvs_err != ESP_OK) {
        ESP_LOGW(TAG, "Falha ao salvar mapa na NVS ao retornar: %s",
                 esp_err_to_name(nvs_err));
      }
    }

    if (has_known) {
      (void)console_viz_set_highlight_path(&s_fast_best_path);
      prv_publish_nav_status(s_fast_best_path.t_known_ms,
                             s_fast_best_path.t_opt_ms, true, gconf,
                             s_fast_best_path.length);

      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        prv_transition_state_locked(STATE_READY_FAST_RUN, now_us);
        (void)xSemaphoreGive(s_sup_mutex);
      }
      ESP_LOGI(TAG,
               "Retorno concluido e mapa salvo! Pronto para FAST RUN "
               "(T_known=%.2fs)",
               (double)s_fast_best_path.t_known_ms / 1000.0);
    } else {
      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        prv_transition_state_locked(STATE_IDLE, now_us);
        (void)xSemaphoreGive(s_sup_mutex);
      }
      ESP_LOGW(TAG,
               "Retorno concluido sem rota confirmada para meta -> STATE_IDLE");
    }
    return;
  }

  /* Ainda retornando ao início: usa exatamente a inversa da melhor rota
   * encontrada (`s_fast_best_path`), compilando trajetória contínua sempre que
   * `fast_run_ready` estiver ativo (sem desvios inúteis em campo sem paredes) */
  esp_err_t ret_err = solver_plan_return_path(map, &s_fast_best_path, cur_x,
                                              cur_y, cur_dir, &s_return_path);

  if ((ret_err == ESP_OK) && map->fast_run_ready &&
      (s_return_path.length >= 2U)) {
    /* `trajectory_compile_path` pressupõe o robô alinhado a `dirs[0]`: executa
     * primeiro um pivô estrito de 90° (ou 180° via dois pivôs) caso necessário */
    if (cur_dir != s_return_path.dirs[0]) {
      uint16_t seg_cnt = 0U;
      esp_err_t tr_err = trajectory_build_explore_step(
          map, cur_x, cur_y, cur_dir, cur_x, cur_y, s_return_path.dirs[0],
          pose.x_mm, pose.y_mm, 0.0f, false, true, &seq_counter, s_step_segs,
          6U, &seg_cnt);
      topic_bus_maze_release_read();
      if ((tr_err == ESP_OK) && (seg_cnt > 0U)) {
        (void)prv_dispatch_segments(s_step_segs, seg_cnt);
        if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
          s_sup.traj_seq_counter = seq_counter;
          s_sup.prev_motion_idle = false;
          (void)xSemaphoreGive(s_sup_mutex);
        }
      }
      return;
    }

    const float mu = ml_adaptive_get_mu_floor();
    uint16_t ret_cnt = 0U;
    uint32_t seq_tmp = seq_counter;
    esp_err_t comp_err = trajectory_compile_path(
        map, &s_return_path, PROFILE_EXPLORE, mu, &seq_tmp, s_fast_segs,
        SUP_MAX_FAST_SEGS, &ret_cnt);
    if ((comp_err == ESP_OK) && (ret_cnt > 0U)) {
      topic_bus_maze_release_read();
      uint16_t sent = 0U;
      while (sent < ret_cnt) {
        if (topic_bus_trajectory_cmd_waiting() >=
            (TOPIC_BUS_TRAJECTORY_CMD_LEN - 2U)) {
          break;
        }
        if (topic_bus_send_trajectory_cmd(&s_fast_segs[sent], 0) != ESP_OK) {
          break;
        }
        sent++;
      }
      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        s_sup.return_plan_compiled = true;
        s_sup.return_total_segs = ret_cnt;
        s_sup.return_sent_idx = sent;
        s_sup.return_last_seq = s_fast_segs[ret_cnt - 1U].seq_id;
        s_sup.traj_seq_counter = seq_tmp;
        s_sup.prev_motion_idle = false;
        (void)xSemaphoreGive(s_sup_mutex);
      }
      ESP_LOGI(TAG,
               "Retorno continuo compilado pela melhor rota (%u celulas, %u "
               "segmentos)",
               (unsigned)s_return_path.length, (unsigned)ret_cnt);
      return;
    }
  }

  uint8_t nx = cur_x, ny = cur_y;
  maze_dir_t ndir = cur_dir;
  if ((ret_err == ESP_OK) && (s_return_path.length >= 2U)) {
    nx = s_return_path.cells[1][0];
    ny = s_return_path.cells[1][1];
    ndir = s_return_path.dirs[0];
  } else if (elapsed_ms >= budget_ms) {
    ret_err =
        solver_flood_fill(map, cur_x, cur_y, cur_dir, false, &nx, &ny, &ndir);
  } else {
    ret_err =
        solver_return_explore_step(map, cur_x, cur_y, cur_dir, &nx, &ny, &ndir);
    if (ret_err != ESP_OK) {
      ret_err =
          solver_flood_fill(map, cur_x, cur_y, cur_dir, false, &nx, &ny, &ndir);
    }
  }

  if (ret_err != ESP_OK) {
    topic_bus_maze_release_read();
    ESP_LOGE(TAG, "Sem caminho de retorno para (%u,%u)!",
             (unsigned)map->start_x, (unsigned)map->start_y);
    if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
      s_sup.fault_code |= SUP_FAULT_NO_VALID_PATH;
      prv_transition_state_locked(STATE_FAULT, now_us);
      (void)xSemaphoreGive(s_sup_mutex);
    }
    return;
  }

  uint16_t seg_cnt = 0U;
  esp_err_t tr_err = trajectory_build_explore_step(
      map, cur_x, cur_y, cur_dir, nx, ny, ndir, pose.x_mm, pose.y_mm,
      fabsf(pose.v_mm_s), false, true, &seq_counter, s_step_segs, 6U, &seg_cnt);
  topic_bus_maze_release_read();

  if ((tr_err == ESP_OK) && (seg_cnt > 0U)) {
    (void)prv_dispatch_segments(s_step_segs, seg_cnt);
    if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
      s_sup.traj_seq_counter = seq_counter;
      s_sup.prev_motion_idle = false;
      (void)xSemaphoreGive(s_sup_mutex);
    }
  }
}

/**
 * @brief Compila, faz streaming sem perda e monitora parada final da corrida
 * `PROFILE_FAST_RUN`.
 */
static void prv_planner_step_fast_run(int64_t now_us) {
  bool compiled = false;
  uint16_t total_segs = 0U;
  uint16_t sent_idx = 0U;
  uint32_t last_seq = 0U;
  uint32_t seq_counter = 0U;

  if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
    compiled = s_sup.fast_plan_compiled;
    total_segs = s_sup.fast_total_segs;
    sent_idx = s_sup.fast_sent_idx;
    last_seq = s_sup.fast_last_seq;
    seq_counter = s_sup.traj_seq_counter;
    (void)xSemaphoreGive(s_sup_mutex);
  }

  /* 1. Na entrada de STATE_FAST_RUNNING, compila rota ótima e Forward-Backward
   * Pass */
  if (!compiled) {
    const maze_map_t *map = NULL;
    if (topic_bus_maze_acquire_read(&map) != ESP_OK) {
      return;
    }

    esp_err_t err =
        solver_dijkstra_weighted(map, map->start_x, map->start_y, DIR_NORTH,
                                 (const uint8_t (*)[2])map->goal_cells,
                                 map->goal_count, false, &s_fast_best_path);
    if ((err != ESP_OK) || (s_fast_best_path.length == 0U)) {
      topic_bus_maze_release_read();
      ESP_LOGE(TAG, "Fast Run abortado: sem rota conhecida valida");
      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        s_sup.fault_code |= SUP_FAULT_NO_VALID_PATH;
        prv_transition_state_locked(STATE_FAULT, now_us);
        (void)xSemaphoreGive(s_sup_mutex);
      }
      return;
    }

    const float mu = ml_adaptive_get_mu_floor();
    uint16_t count = 0U;
    err = trajectory_compile_path(map, &s_fast_best_path, PROFILE_FAST_RUN, mu,
                                  &seq_counter, s_fast_segs, SUP_MAX_FAST_SEGS,
                                  &count);
    const bool gconf = map->goal_confirmed;
    topic_bus_maze_release_read();

    if ((err != ESP_OK) || (count == 0U)) {
      ESP_LOGE(TAG, "Falha ao compilar trajetoria Fast Run: %s",
               esp_err_to_name(err));
      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        s_sup.fault_code |= SUP_FAULT_TRAJ_COMPILE;
        prv_transition_state_locked(STATE_FAULT, now_us);
        (void)xSemaphoreGive(s_sup_mutex);
      }
      return;
    }

    (void)console_viz_set_highlight_path(&s_fast_best_path);
    prv_publish_nav_status(s_fast_best_path.t_known_ms,
                           s_fast_best_path.t_opt_ms, true, gconf,
                           s_fast_best_path.length);

    last_seq = s_fast_segs[count - 1U].seq_id;
    if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
      s_sup.fast_plan_compiled = true;
      s_sup.fast_total_segs = count;
      s_sup.fast_sent_idx = 0U;
      s_sup.fast_last_seq = last_seq;
      s_sup.traj_seq_counter = seq_counter;
      (void)xSemaphoreGive(s_sup_mutex);
    }

    total_segs = count;
    sent_idx = 0U;
    ESP_LOGI(TAG, "Fast Run compilado: %u segmentos, mu=%.2f, T_est=%.2fs",
             (unsigned)count, (double)mu,
             (double)s_fast_best_path.t_known_ms / 1000.0);
  }

  /* 2. Alimenta continuamente a fila FIFO (32 itens) sem perda de segmentos */
  while (sent_idx < total_segs) {
    if (topic_bus_trajectory_cmd_waiting() >=
        (TOPIC_BUS_TRAJECTORY_CMD_LEN - 2U)) {
      break;
    }
    if (topic_bus_send_trajectory_cmd(&s_fast_segs[sent_idx], 0) != ESP_OK) {
      break;
    }
    sent_idx++;
  }

  if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
    s_sup.fast_sent_idx = sent_idx;
    (void)xSemaphoreGive(s_sup_mutex);
  }

  /* 3. Confirma parada absoluta na meta (`SEG_STOP_GOAL` concluído -> Regra 6.3
   * X TUR) */
  if ((sent_idx == total_segs) && motion_ctrl_is_idle() &&
      (motion_ctrl_get_last_done_seq() >= last_seq)) {
    msg_robot_pose_t pose = {0};
    (void)topic_bus_peek_robot_pose(&pose);
    if (fabsf(pose.v_mm_s) < 25.0f) {
      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        if (s_sup.state == STATE_FAST_RUNNING) {
          prv_transition_state_locked(STATE_GOAL_STOPPED, now_us);
        }
        (void)xSemaphoreGive(s_sup_mutex);
      }
      ESP_LOGI(
          TAG,
          "Chegada na meta confirmada (v=%.1f mm/s) -> STATE_GOAL_STOPPED!",
          (double)pose.v_mm_s);
    }
  }
}

/* ============================================================================
 * Rotinas de Diagnóstico em Bancada via UART0 (`'e'` e `'m'`)
 * ========================================================================== */

/** @brief Snapshot elétrico instantâneo dos pinos físicos do driver DRV8833. */
typedef struct {
  int nsleep;
  int nfault;
  int ain1;
  int ain2;
  int bin1;
  int bin2;
} diag_drv_pins_t;

/** @brief Verifica sob mutex se o diagnóstico deve ser abortado por tecla,
 * botão ou FSM. */
static bool prv_diag_should_abort(void) {
  bool should_abort = true;
  if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
    should_abort = s_sup.diag_abort || ((s_sup.state != STATE_IDLE) &&
                                        (s_sup.state != STATE_FAULT));
    (void)xSemaphoreGive(s_sup_mutex);
  }
  return should_abort;
}

/** @brief Aguarda `total_ms` em fatias de até 50 ms respondendo rapidamente a
 * pedidos de abort. */
static bool prv_diag_delay_abortable_ms(uint32_t total_ms) {
  uint32_t elapsed = 0U;
  while (elapsed < total_ms) {
    if (prv_diag_should_abort()) {
      return true;
    }
    const uint32_t step =
        ((total_ms - elapsed) > 50U) ? 50U : (total_ms - elapsed);
    vTaskDelay(pdMS_TO_TICKS(step));
    elapsed += step;
  }
  return prv_diag_should_abort();
}

/**
 * @brief Aguarda e consome uma tecla interativa (`'g'`, `'s'` ou `'y'`) durante
 * assistente UART `'c'`.
 * @return Caracter consumido em sucesso, ou `'\0'` em timeout ou abort.
 */
static char prv_diag_wait_key(uint32_t timeout_ms) {
  uint32_t elapsed_ms = 0U;
  while (elapsed_ms < timeout_ms) {
    if (prv_diag_should_abort()) {
      return '\0';
    }
    char key = '\0';
    if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
      key = s_sup.diag_step_key;
      s_sup.diag_step_key = '\0';
      (void)xSemaphoreGive(s_sup_mutex);
    }
    if (key != '\0') {
      return key;
    }
    vTaskDelay(pdMS_TO_TICKS(20));
    elapsed_ms += 20U;
  }
  return '\0';
}

/** @brief Lê os níveis digitais atuais de todos os pinos do estágio DRV8833. */
static diag_drv_pins_t prv_diag_read_drv_pins(void) {
  const diag_drv_pins_t pins = {
      .nsleep = gpio_get_level(PIN_DRV_NSLEEP),
      .nfault = gpio_get_level(PIN_DRV_NFAULT_OPT),
      .ain1 = gpio_get_level(PIN_DRV_AIN1),
      .ain2 = gpio_get_level(PIN_DRV_AIN2),
      .bin1 = gpio_get_level(PIN_DRV_BIN1),
      .bin2 = gpio_get_level(PIN_DRV_BIN2),
  };
  return pins;
}

/**
 * @brief Comando UART0 `'e'`: inspeção passiva de 5 s (5 Hz) de encoders,
 * GPIOs, IR e IMU.
 *
 * @details
 * Pausa o renderizador VT100 para emitir linhas limpas, registra a posição
 * inicial dos acumuladores PCNT e imprime 25 amostras para validar resposta
 * manual das rodas, níveis reais de `nSLEEP`/`nFAULT`/`AIN`/`BIN` e
 * estabilidade dos barramentos I2C0/I2C1.
 */
static void prv_planner_run_diag_sensors(void) {
  const bool prev_viz = console_viz_is_enabled();
  console_viz_set_enabled(false);
  vTaskDelay(pdMS_TO_TICKS(60));

  msg_odom_raw_t odom0 = {0};
  if (topic_bus_peek_odom_raw(&odom0) != ESP_OK) {
    memset(&odom0, 0, sizeof(odom0));
  }

  float scale_l = MM_PER_COUNT_DEFAULT;
  float scale_r = MM_PER_COUNT_DEFAULT;
  drv_encoder_pcnt_get_scale(&scale_l, &scale_r);
  (void)imu_auto_calib_get_active(&s_calib_tmp);

  ESP_LOGI(TAG,
           "=== DIAG PASSIVO 'e' (5s @ 5Hz) | mm/tick L=%.5f R=%.5f | "
           "gear=%.2f | IR p_xtalk=(%.1f, %.1f, %.1f) ===",
           (double)scale_l, (double)scale_r, (double)s_calib_tmp.gear_ratio_eff,
           (double)s_calib_tmp.ir[IR_CH_FRONT].p_crosstalk,
           (double)s_calib_tmp.ir[IR_CH_LEFT].p_crosstalk,
           (double)s_calib_tmp.ir[IR_CH_RIGHT].p_crosstalk);

  msg_odom_raw_t odom = odom0;
  for (uint32_t i = 1U; i <= 25U; i++) {
    if (prv_diag_should_abort()) {
      ESP_LOGW(TAG, "[DIAG-E] Interrompido pelo operador na amostra %u/25",
               (unsigned)i);
      break;
    }

    if (topic_bus_peek_odom_raw(&odom) != ESP_OK) {
      memset(&odom, 0, sizeof(odom));
    }
    msg_ir_dist_t ir = {0};
    (void)topic_bus_peek_ir_dist(&ir);
    msg_imu_raw_t imu = {0};
    (void)topic_bus_peek_imu_raw(&imu);

    const int64_t d_l = odom.total_ticks_left - odom0.total_ticks_left;
    const int64_t d_r = odom.total_ticks_right - odom0.total_ticks_right;
    const diag_drv_pins_t drv = prv_diag_read_drv_pins();

    const int enc_la = gpio_get_level(PIN_ENC_L_A);
    const int enc_lb = gpio_get_level(PIN_ENC_L_B);
    const int enc_ra = gpio_get_level(PIN_ENC_R_A);
    const int enc_rb = gpio_get_level(PIN_ENC_R_B);

    ESP_LOGI(TAG,
             "[DIAG-E %02u/25] ENC tot=(%lld,%lld) d=(%lld,%lld) "
             "vel=(%.0f,%.0f)mm/s | GPIO_ENC L(%d=%d,%d=%d) R(%d=%d,%d=%d) | "
             "DRV nSLP(%d)=%d nFLT(%d)=%d A(%d=%d,%d=%d) B(%d=%d,%d=%d)",
             (unsigned)i, (long long)odom.total_ticks_left,
             (long long)odom.total_ticks_right, (long long)d_l, (long long)d_r,
             (double)odom.vel_left_mm_s, (double)odom.vel_right_mm_s,
             (int)PIN_ENC_L_A, enc_la, (int)PIN_ENC_L_B, enc_lb,
             (int)PIN_ENC_R_A, enc_ra, (int)PIN_ENC_R_B, enc_rb,
             (int)PIN_DRV_NSLEEP, drv.nsleep, (int)PIN_DRV_NFAULT_OPT,
             drv.nfault, (int)PIN_DRV_AIN1, drv.ain1, (int)PIN_DRV_AIN2,
             drv.ain2, (int)PIN_DRV_BIN1, drv.bin1, (int)PIN_DRV_BIN2,
             drv.bin2);

    ESP_LOGI(TAG,
             "[DIAG-E %02u/25] IR F(v=%d p=%u d=%.0f) L(v=%d p=%u d=%.0f) "
             "R(v=%d p=%u d=%.0f) | IMU v=%d acc=[%.2f,%.2f,%.2f] gz=%.3f",
             (unsigned)i, (int)ir.front.valid, (unsigned)ir.front.raw_prox,
             (double)ir.front.dist_mm, (int)ir.left.valid,
             (unsigned)ir.left.raw_prox, (double)ir.left.dist_mm,
             (int)ir.right.valid, (unsigned)ir.right.raw_prox,
             (double)ir.right.dist_mm, (int)imu.valid,
             (double)imu.accel_m_s2[0], (double)imu.accel_m_s2[1],
             (double)imu.accel_m_s2[2], (double)imu.gyro_rad_s[2]);

    if ((i < 25U) && prv_diag_delay_abortable_ms(200U)) {
      ESP_LOGW(TAG, "[DIAG-E] Interrompido pelo operador apos amostra %u/25",
               (unsigned)i);
      break;
    }
  }

  if (topic_bus_peek_odom_raw(&odom) == ESP_OK) {
    ESP_LOGI(TAG, "[DIAG-E] Resumo final: variacao total dTicks=(%lld, %lld)",
             (long long)(odom.total_ticks_left - odom0.total_ticks_left),
             (long long)(odom.total_ticks_right - odom0.total_ticks_right));
  }

  console_viz_set_enabled(prev_viz);
}

/**
 * @brief Comando UART0 `'m'`: teste controlado dos motores DRV8833 em 6 etapas
 * (350-700 ms).
 *
 * @warning Requer obrigatoriamente que as duas rodas estejam erguidas fora do
 * chão!
 *
 * @details
 * Isola separadamente Canal A (Esquerdo), Canal B (Direito) e atuação
 * simultânea frente/ré, validando PWM (25 kHz), polaridade física das
 * rodas/encoders, níveis reais de `nFAULT`/`nSLEEP` e eventual desalinhamento
 * dos pinos. Garante frenagem e desativação de `nSLEEP` mesmo em abort ou
 * falha.
 */
static void prv_planner_run_diag_motors(void) {
  typedef struct {
    const char *name;
    float u_left;
    float u_right;
    uint32_t duration_ms;
  } diag_motor_step_t;

  /* Etapas sequenciais para validação visual e elétrica Esquerda (A), Direita
   * (B) e ambos. */
  static const diag_motor_step_t steps[6] = {
      {"1_LEFT_A_FWD_55", +0.55f, 0.00f, 700U},
      {"2_LEFT_A_MAX_95", +MOTOR_PWM_MAX_DUTY, 0.00f, 350U},
      {"3_RIGHT_B_FWD_55", 0.00f, +0.55f, 700U},
      {"4_RIGHT_B_MAX_95", 0.00f, +MOTOR_PWM_MAX_DUTY, 350U},
      {"5_BOTH_FWD_55", +0.55f, +0.55f, 700U},
      {"6_BOTH_REV_55", -0.55f, -0.55f, 500U},
  };

  const bool prev_viz = console_viz_is_enabled();
  console_viz_set_enabled(false);
  vTaskDelay(pdMS_TO_TICKS(60));

  ESP_LOGW(TAG, "=== DIAG MOTOR DRV8833: 6 etapas (350-700ms). RODAS DEVEM "
                "ESTAR FORA DO CHAO! ===");

  /* Garante que task_motion_ctrl permanece recuada antes de assumir o
   * drv_drv8833. */
  motion_ctrl_abort();
  vTaskDelay(pdMS_TO_TICKS(20));

  const esp_err_t en_err = drv_drv8833_enable(true);
  vTaskDelay(pdMS_TO_TICKS(20));
  const diag_drv_pins_t p_en = prv_diag_read_drv_pins();
  ESP_LOGI(TAG,
           "[DIAG-M] enable(true)=%s -> slow_decay nSLP(%d)=%d nFLT(%d)=%d "
           "A(%d=%d,%d=%d) B(%d=%d,%d=%d)",
           esp_err_to_name(en_err), (int)PIN_DRV_NSLEEP, p_en.nsleep,
           (int)PIN_DRV_NFAULT_OPT, p_en.nfault, (int)PIN_DRV_AIN1, p_en.ain1,
           (int)PIN_DRV_AIN2, p_en.ain2, (int)PIN_DRV_BIN1, p_en.bin1,
           (int)PIN_DRV_BIN2, p_en.bin2);

  if (en_err == ESP_OK) {
    for (size_t i = 0U; i < 6U; i++) {
      if (prv_diag_should_abort()) {
        ESP_LOGW(TAG, "[DIAG-M] Abortado antes da etapa %s", steps[i].name);
        break;
      }

      msg_odom_raw_t odom_start = {0};
      if (topic_bus_peek_odom_raw(&odom_start) != ESP_OK) {
        memset(&odom_start, 0, sizeof(odom_start));
      }

      /* Anuncia claramente a etapa atual antes de energizar o driver para
       * leitura visual das rodas. */
      ESP_LOGW(TAG,
               "[DIAG-M] Etapa %u/6: %s (uA=%+.2f, uB=%+.2f, %lu ms) -> "
               "OBSERVE AS RODAS!",
               (unsigned)(i + 1U), steps[i].name, (double)steps[i].u_left,
               (double)steps[i].u_right, (unsigned long)steps[i].duration_ms);

      /* Pré-rampa de 50 ms a 0,45 nas etapas >= 0,80 para suavizar pico de
       * inrush no DRV8833 */
      if (fmaxf(fabsf(steps[i].u_left), fabsf(steps[i].u_right)) >= 0.80f) {
        const float pre_l = (steps[i].u_left > 0.05f)
                                ? 0.45f
                                : ((steps[i].u_left < -0.05f) ? -0.45f : 0.0f);
        const float pre_r = (steps[i].u_right > 0.05f)
                                ? 0.45f
                                : ((steps[i].u_right < -0.05f) ? -0.45f : 0.0f);
        (void)drv_drv8833_set_motors(pre_l, pre_r);
        if (prv_diag_delay_abortable_ms(50U)) {
          ESP_LOGW(TAG, "[DIAG-M] Abortado na pre-rampa de %s", steps[i].name);
          break;
        }
      }

      const esp_err_t set_err =
          drv_drv8833_set_motors(steps[i].u_left, steps[i].u_right);
      if (set_err != ESP_OK) {
        ESP_LOGE(TAG, "[DIAG-M] Falha ao aplicar etapa %s: %s", steps[i].name,
                 esp_err_to_name(set_err));
        break;
      }

      float peak_v_l = 0.0f;
      float peak_v_r = 0.0f;
      float peak_gz = 0.0f;
      bool nfault_saw_low = false;
      bool aborted = false;
      diag_drv_pins_t mid_pins = prv_diag_read_drv_pins();

      /* Divide `duration_ms` em fatias de 50 ms para telemetria contínua,
       * checagem de nFAULT e abort seguro. */
      const uint32_t slices =
          (steps[i].duration_ms >= 50U) ? (steps[i].duration_ms / 50U) : 1U;
      const uint32_t mid_slice = slices / 2U;

      for (uint32_t slice = 0U; slice < slices; slice++) {
        vTaskDelay(pdMS_TO_TICKS(50));

        msg_odom_raw_t odom_cur = {0};
        if (topic_bus_peek_odom_raw(&odom_cur) == ESP_OK) {
          if (fabsf(odom_cur.vel_left_mm_s) > fabsf(peak_v_l)) {
            peak_v_l = odom_cur.vel_left_mm_s;
          }
          if (fabsf(odom_cur.vel_right_mm_s) > fabsf(peak_v_r)) {
            peak_v_r = odom_cur.vel_right_mm_s;
          }
        }
        msg_imu_raw_t imu_cur = {0};
        if ((topic_bus_peek_imu_raw(&imu_cur) == ESP_OK) && imu_cur.valid) {
          if (fabsf(imu_cur.gyro_rad_s[2]) > fabsf(peak_gz)) {
            peak_gz = imu_cur.gyro_rad_s[2];
          }
        }

        const diag_drv_pins_t snap = prv_diag_read_drv_pins();
        if (snap.nfault == 0) {
          nfault_saw_low = true;
        }
        if (slice == mid_slice) {
          mid_pins = snap;
        }

        if (prv_diag_should_abort()) {
          aborted = true;
          break;
        }
      }

      (void)drv_drv8833_brake_all();
      msg_odom_raw_t odom_end = odom_start;
      (void)topic_bus_peek_odom_raw(&odom_end);

      const int64_t d_l =
          odom_end.total_ticks_left - odom_start.total_ticks_left;
      const int64_t d_r =
          odom_end.total_ticks_right - odom_start.total_ticks_right;

      ESP_LOGI(TAG,
               "[DIAG-M] %-14s u=(%+.2f,%+.2f) -> dTicks=(%lld,%lld) "
               "vPeak=(%.0f,%.0f)mm/s gzPeak=%.2f | nSLP(4)=%d "
               "nFLT(36)=%d(low=%d) A=(%d,%d) B=(%d,%d)",
               steps[i].name, (double)steps[i].u_left, (double)steps[i].u_right,
               (long long)d_l, (long long)d_r, (double)peak_v_l,
               (double)peak_v_r, (double)peak_gz, mid_pins.nsleep,
               mid_pins.nfault, (int)nfault_saw_low, mid_pins.ain1,
               mid_pins.ain2, mid_pins.bin1, mid_pins.bin2);

      if (aborted) {
        ESP_LOGW(TAG, "[DIAG-M] Abortado durante a etapa %s", steps[i].name);
        break;
      }

      if ((i + 1U) < 6U) {
        if (prv_diag_delay_abortable_ms(600U)) {
          ESP_LOGW(TAG, "[DIAG-M] Abortado no intervalo apos %s",
                   steps[i].name);
          break;
        }
      }
    }
  }

  /* Desligamento garantido do estágio de potência ao fim ou abortamento do
   * diagnóstico. */
  (void)drv_drv8833_brake_all();
  vTaskDelay(pdMS_TO_TICKS(50));
  (void)drv_drv8833_enable(false);
  vTaskDelay(pdMS_TO_TICKS(10));

  const diag_drv_pins_t p_off = prv_diag_read_drv_pins();
  ESP_LOGI(TAG,
           "[DIAG-M] Concluido (drivers desabilitados): nSLP(4)=%d nFLT(36)=%d "
           "A=(%d,%d) B=(%d,%d)",
           p_off.nsleep, p_off.nfault, p_off.ain1, p_off.ain2, p_off.bin1,
           p_off.bin2);

  console_viz_set_enabled(prev_viz);
}

/**
 * @brief Comando UART0 `'c'`: assistente metrológico das rodas N20 100:1 (`calib_v3`).
 *
 * @details
 * Oferece dois modos ao operador:
 * - **Modo Autônomo Longo (`'a'` ou `'g'`, RECOMENDADO)**: percorre uma grande distância
 *   configurada de **`18 * 16 cm = 288 cm (2880 mm)`** em malha fechada de rumo (IMU 3D),
 *   coletando telemetria em alta frequência dos encoders e IMU para detectar/descontar
 *   derrapagens (slip), filtrar tremores mecânicos e compensar desalinhamentos (`cos(psi)`
 *   + arco diferencial), calculando a quantidade exata de `ticks/bloco (180 mm)`,
 *   `voltas_motor/bloco` e `mm/tick` L/R, salvando tudo em `calib_v3`.
 * - **Modo Manual em Bancada (`'m'`)**: assistente de 5 voltas manuais + 360 mm sem pista longa.
 */
static void prv_planner_run_diag_calib_wheels(void) {
  const bool prev_viz = console_viz_is_enabled();
  console_viz_set_enabled(false);
  vTaskDelay(pdMS_TO_TICKS(60));

  motion_ctrl_abort();
  vTaskDelay(pdMS_TO_TICKS(20));

  (void)imu_auto_calib_get_active(&s_calib_tmp);
  const float enc_base_cpr = (float)(N20_ENC_PPR_MOTOR * N20_QUADRATURE_FACTOR);
  float gear_eff = s_calib_tmp.gear_ratio_eff;
  float mm_l = s_calib_tmp.mm_per_count_left;
  float mm_r = s_calib_tmp.mm_per_count_right;
  float wheel_diam_eff = s_calib_tmp.wheel_diam_mm;

  ESP_LOGI(TAG,
           "=== CALIB METROLOGICA RODAS 'c' (N20 100:1 / 150 RPM) | "
           "mm/tick=(%.6f, %.6f) | ticks/bloco=(%.1f, %.1f) | voltas/bloco=%.2f ===",
           (double)mm_l, (double)mm_r,
           (double)s_calib_tmp.ticks_per_cell_left,
           (double)s_calib_tmp.ticks_per_cell_right,
           (double)s_calib_tmp.motor_revs_per_cell);

  if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
    s_sup.diag_step_key = '\0';
    (void)xSemaphoreGive(s_sup_mutex);
  }
  ESP_LOGI(TAG,
           "[CALIB-C] Escolha: 'g'/'a'=Corrida Autonoma Longa 2880 mm (18*16 cm) | "
           "'m'=Assistente Manual de Bancada | 'x'=Abortar");
  char mode_key = prv_diag_wait_key(60000U);
  if (mode_key == '\0') {
    ESP_LOGW(TAG, "[CALIB-C] Abortado ou timeout na escolha do modo");
    console_viz_set_enabled(prev_viz);
    return;
  }

  if ((mode_key == 'g') || (mode_key == 'a') || (mode_key == 'y')) {
    (void)drv_encoder_pcnt_reset_counts();
    vTaskDelay(pdMS_TO_TICKS(40));

    wheel_metrology_result_t met_res;
    memset(&met_res, 0, sizeof(met_res));
    ESP_LOGW(TAG,
             "[CALIB-C LONGA] Iniciando percurso de %.1f mm (%u blocos de 18 cm)...",
             (double)CALIB_WHEEL_LONG_DIST_MM, (unsigned)CALIB_WHEEL_LONG_CELLS);

    const esp_err_t drv_err =
        imu_auto_calib_drive_wheel_metrology(CALIB_WHEEL_LONG_DIST_MM, &met_res);
    if (drv_err != ESP_OK) {
      ESP_LOGE(TAG, "[CALIB-C LONGA] Falha na coleta (%s)", esp_err_to_name(drv_err));
      console_viz_set_enabled(prev_viz);
      return;
    }

    ESP_LOGI(TAG,
             "[CALIB-C LONGA] Coleta concluida! brutos=(%.0f, %.0f) | limpos=(%.1f, %.1f) | "
             "slips=%lu tremores=%lu desalinh_max=%.2f deg | estimativa ticks/bloco=(%.2f, %.2f) voltas/bloco=%.3f",
             (double)met_res.raw_ticks_left, (double)met_res.raw_ticks_right,
             (double)met_res.slip_corrected_ticks_l, (double)met_res.slip_corrected_ticks_r,
             (unsigned long)met_res.slip_events, (unsigned long)met_res.tremor_outliers,
             (double)met_res.max_heading_err_deg,
             (double)met_res.ticks_per_cell_left, (double)met_res.ticks_per_cell_right,
             (double)met_res.motor_revs_per_cell);

    if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
      s_sup.diag_step_key = '\0';
      (void)xSemaphoreGive(s_sup_mutex);
    }
    ESP_LOGI(TAG, "[CALIB-C LONGA] Envie 'g'/'y' para gravar %.1f mm em NVS ('x'=descartar)",
             (double)CALIB_WHEEL_LONG_DIST_MM);
    const char conf_key = prv_diag_wait_key(30000U);
    if ((conf_key == 'g') || (conf_key == 'y')) {
      const esp_err_t commit_err = imu_auto_calib_commit_wheel_metrology(
          CALIB_WHEEL_LONG_DIST_MM, &met_res, &s_calib_tmp);
      if (commit_err == ESP_OK) {
        ESP_LOGI(TAG,
                 "[CALIB-C LONGA] Salvo em calib_v3 NVS! mm/tick L=%.6f R=%.6f | "
                 "ticks/bloco L=%.2f R=%.2f | voltas/bloco=%.3f | incerteza=%.2f%%",
                 (double)met_res.mm_per_count_left, (double)met_res.mm_per_count_right,
                 (double)met_res.ticks_per_cell_left, (double)met_res.ticks_per_cell_right,
                 (double)met_res.motor_revs_per_cell, (double)met_res.estimated_uncertainty_pct);
      } else {
        ESP_LOGE(TAG, "[CALIB-C LONGA] Falha ao salvar em NVS (%s)",
                 esp_err_to_name(commit_err));
      }
    } else {
      ESP_LOGW(TAG, "[CALIB-C LONGA] Gravacao descartada pelo operador");
    }

    console_viz_set_enabled(prev_viz);
    return;
  }

  /* --- Modo Manual em Bancada ('m'): 5 voltas manuais + 360 mm --- */
  if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
    s_sup.diag_step_key = '\0';
    (void)xSemaphoreGive(s_sup_mutex);
  }
  (void)drv_encoder_pcnt_reset_counts();
  vTaskDelay(pdMS_TO_TICKS(30));

  ESP_LOGI(TAG,
           "[CALIB-C 1A/2] Gire a roda ESQUERDA exatamente 5 voltas completas "
           "e envie 'g' ('s'=pular CPR, 'x'=abortar, timeout 60s)");
  char key = prv_diag_wait_key(60000U);
  if (key == '\0') {
    ESP_LOGW(TAG, "[CALIB-C] Abortado ou timeout na etapa 1A");
    console_viz_set_enabled(prev_viz);
    return;
  }

  if ((key == 'g') || (key == 'y')) {
    msg_odom_raw_t odom_l = {0};
    (void)topic_bus_peek_odom_raw(&odom_l);
    const float ticks_l_abs = fabsf((float)odom_l.total_ticks_left);
    const float cpr_l = ticks_l_abs / 5.0f;

    if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
      s_sup.diag_step_key = '\0';
      (void)xSemaphoreGive(s_sup_mutex);
    }
    (void)drv_encoder_pcnt_reset_counts();
    vTaskDelay(pdMS_TO_TICKS(30));

    ESP_LOGI(TAG,
             "[CALIB-C 1B/2] ESQ=%.1f ticks (CPR=%.1f). Agora gire a roda "
             "DIREITA 5 voltas completas e envie 'g' ('s'=pular, 'x'=abortar)",
             (double)ticks_l_abs, (double)cpr_l);
    key = prv_diag_wait_key(60000U);
    if (key == '\0') {
      ESP_LOGW(TAG, "[CALIB-C] Abortado ou timeout na etapa 1B");
      console_viz_set_enabled(prev_viz);
      return;
    }

    if ((key == 'g') || (key == 'y')) {
      msg_odom_raw_t odom_r = {0};
      (void)topic_bus_peek_odom_raw(&odom_r);
      const float ticks_r_abs = fabsf((float)odom_r.total_ticks_right);
      const float cpr_r = ticks_r_abs / 5.0f;

      if ((cpr_l >= 100.0f) && (cpr_r >= 100.0f)) {
        gear_eff = (0.5f * (cpr_l + cpr_r)) / enc_base_cpr;
        ESP_LOGI(TAG,
                 "[CALIB-C] CPR medido: L=%.1f R=%.1f | gear_eff=%.3f:1 "
                 "(nominal %.1f +/- %.1f:1)",
                 (double)cpr_l, (double)cpr_r, (double)gear_eff,
                 (double)N20_GEAR_RATIO, (double)N20_GEAR_RATIO_TOL);
      } else {
        ESP_LOGW(TAG,
                 "[CALIB-C] Pulsos insuficientes (CPR L=%.1f R=%.1f < 100); "
                 "mantendo gear=%.2f",
                 (double)cpr_l, (double)cpr_r, (double)gear_eff);
      }
    } else {
      ESP_LOGI(TAG, "[CALIB-C] Etapa 1B pulada; mantendo gear_eff=%.2f",
               (double)gear_eff);
    }
  } else {
    ESP_LOGI(TAG, "[CALIB-C] Etapa 1 (CPR) pulada; usando gear_eff=%.2f",
             (double)gear_eff);
  }

  /* --- Etapa 2: Empurrar reto 360,0 mm (2 células padrão X TUR) --- */
  if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
    s_sup.diag_step_key = '\0';
    (void)xSemaphoreGive(s_sup_mutex);
  }
  (void)drv_encoder_pcnt_reset_counts();
  vTaskDelay(pdMS_TO_TICKS(30));

  ESP_LOGI(
      TAG,
      "[CALIB-C 2/2] Alinhe o robo, empurre em linha reta exata de 360,0 mm (2 "
      "celulas) e envie 'g' ('s'=pular 360mm e salvar, 'x'=abortar)");
  key = prv_diag_wait_key(60000U);
  if (key == '\0') {
    ESP_LOGW(TAG, "[CALIB-C] Abortado ou timeout na etapa 2");
    console_viz_set_enabled(prev_viz);
    return;
  }

  if ((key == 'g') || (key == 'y')) {
    msg_odom_raw_t odom_d = {0};
    (void)topic_bus_peek_odom_raw(&odom_d);
    const float dticks_l = fabsf((float)odom_d.total_ticks_left);
    const float dticks_r = fabsf((float)odom_d.total_ticks_right);

    if ((dticks_l < 50.0f) || (dticks_r < 50.0f)) {
      ESP_LOGE(TAG,
               "[CALIB-C] Deslocamento muito curto (ticks L=%.0f R=%.0f); "
               "escala nao alterada",
               (double)dticks_l, (double)dticks_r);
      console_viz_set_enabled(prev_viz);
      return;
    }

    const float cand_l = 360.0f / dticks_l;
    const float cand_r = 360.0f / dticks_r;
    if ((cand_l < 0.01f) || (cand_l > 2.00f) || (cand_r < 0.01f) ||
        (cand_r > 2.00f)) {
      ESP_LOGE(TAG,
               "[CALIB-C] Escala fora da faixa valida [0.01..2.00] mm/tick "
               "(L=%.5f R=%.5f)",
               (double)cand_l, (double)cand_r);
      console_viz_set_enabled(prev_viz);
      return;
    }

    mm_l = cand_l;
    mm_r = cand_r;
    wheel_diam_eff =
        (0.5f * (mm_l + mm_r) * (gear_eff * enc_base_cpr)) / 3.14159265f;
  } else {
    ESP_LOGI(TAG,
             "[CALIB-C] Etapa 2 pulada; aplicando D=%.2f mm com gear_eff=%.3f",
             (double)wheel_diam_eff, (double)gear_eff);
    mm_l = (3.14159265f * wheel_diam_eff) / (gear_eff * enc_base_cpr);
    mm_r = mm_l;
  }

  const esp_err_t apply_err =
      imu_auto_calib_apply_wheel_scale(mm_l, mm_r, gear_eff, wheel_diam_eff);
  if (apply_err == ESP_OK) {
    ESP_LOGI(TAG,
             "[CALIB-C] Salvo em calib_v3 NVS! mm/tick L=%.6f R=%.6f | "
             "gear=%.3f:1 | ticks/bloco=(%.1f, %.1f)",
             (double)mm_l, (double)mm_r, (double)gear_eff,
             (double)(MAZE_CELL_SIZE_MM / mm_l),
             (double)(MAZE_CELL_SIZE_MM / mm_r));
  } else {
    ESP_LOGE(TAG, "[CALIB-C] Falha ao aplicar/salvar escala em NVS (%s)",
             esp_err_to_name(apply_err));
  }

  console_viz_set_enabled(prev_viz);
}

/**
 * @brief Comando UART0 `'k'`: calibração completa dos 3 sensores APDS-9960
 *        (crosstalk em campo aberto + referência em célula padrão 165 mm ± 5 mm) em `calib_v3`.
 */
static void prv_planner_run_diag_calib_ir_xtalk(void) {
  const bool prev_viz = console_viz_is_enabled();
  console_viz_set_enabled(false);
  vTaskDelay(pdMS_TO_TICKS(60));

  ESP_LOGI(TAG, "=== CALIB IR APDS-9960 'k' ===");
  ESP_LOGI(TAG, "Etapa 1: Crosstalk em campo aberto (>220 mm). Env 'g'=medir xtalk | 's'=pular p/ celula 165mm");
  if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
    s_sup.diag_step_key = '\0';
    (void)xSemaphoreGive(s_sup_mutex);
  }
  char key = prv_diag_wait_key(30000U);
  if (key == '\0') {
    console_viz_set_enabled(prev_viz);
    return;
  }

  memset(&s_calib_tmp, 0, sizeof(s_calib_tmp));
  if ((key == 'g') || (key == 'y')) {
    const esp_err_t err = imu_auto_calib_measure_ir_crosstalk(&s_calib_tmp);
    if (err == ESP_OK) {
      (void)drv_apds9960_set_calib(s_calib_tmp.ir);
      drv_apds9960_reset_filters();
      ESP_LOGI(TAG,
               "[CALIB-K] Crosstalk salvo em calib_v3 NVS! FRONT=%.2f LEFT=%.2f RIGHT=%.2f",
               (double)s_calib_tmp.ir[IR_CH_FRONT].p_crosstalk,
               (double)s_calib_tmp.ir[IR_CH_LEFT].p_crosstalk,
               (double)s_calib_tmp.ir[IR_CH_RIGHT].p_crosstalk);
    } else {
      ESP_LOGE(TAG, "[CALIB-K] Falha ao medir crosstalk (%s)", esp_err_to_name(err));
    }
  }

  if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
    s_sup.diag_step_key = '\0';
    (void)xSemaphoreGive(s_sup_mutex);
  }
  ESP_LOGI(TAG, "Etapa 2: Coloque o robo centralizado em celula X TUR (165 mm +/- 5 mm) e envie 'g' ('s'=encerrar)");
  key = prv_diag_wait_key(45000U);
  if ((key == 'g') || (key == 'y')) {
    const esp_err_t ref_err = imu_auto_calib_calibrate_ir_cell_ref(&s_calib_tmp);
    if (ref_err == ESP_OK) {
      (void)drv_apds9960_set_calib(s_calib_tmp.ir);
      drv_apds9960_reset_filters();
      ESP_LOGI(TAG,
               "[CALIB-K] Ganho em celula (165mm) salvo em calib_v3! alpha F=%.0f L=%.0f R=%.0f",
               (double)s_calib_tmp.ir[IR_CH_FRONT].alpha,
               (double)s_calib_tmp.ir[IR_CH_LEFT].alpha,
               (double)s_calib_tmp.ir[IR_CH_RIGHT].alpha);
    } else {
      ESP_LOGE(TAG, "[CALIB-K] Falha ao calibrar referencia celular (%s)", esp_err_to_name(ref_err));
    }
  }

  console_viz_set_enabled(prev_viz);
}

/**
 * @brief Comando UART0 `'z'`: apaga `calib_v3` (e legado `calib_v2`) na NVS e restaura os defaults em RAM.
 */
static void prv_planner_run_diag_reset_calib(void) {
  const bool prev_viz = console_viz_is_enabled();
  console_viz_set_enabled(false);
  vTaskDelay(pdMS_TO_TICKS(60));

  ESP_LOGW(TAG, "=== RESET CALIBRACAO ('z'): apagando calib_v3 NVS e "
                "restaurando defaults N20 100:1 ===");

  /* Apaga primeiramente a flash para que reboots subsequentes recomecem do
   * padrão limpo. */
  const esp_err_t erase_err = storage_nvs_erase_calib();
  if (erase_err != ESP_OK) {
    ESP_LOGW(TAG,
             "[DIAG-Z] Aviso ao apagar calib_v3 NVS (%s) — restaurando "
             "defaults em RAM.",
             esp_err_to_name(erase_err));
  }

  /* Reutiliza s_calib_tmp em BSS para não consumir stack extra de
   * task_nav_planner. */
  memset(&s_calib_tmp, 0, sizeof(s_calib_tmp));
  imu_auto_calib_init_defaults(&s_calib_tmp);

  const esp_err_t imu_err = imu_auto_calib_set_active(&s_calib_tmp);
  const esp_err_t ir_err = drv_apds9960_set_calib(s_calib_tmp.ir);
  const esp_err_t enc_err = drv_encoder_pcnt_set_scale(
      s_calib_tmp.mm_per_count_left, s_calib_tmp.mm_per_count_right);
  drv_apds9960_reset_filters();
  ml_adaptive_reset(s_calib_tmp.mu_floor);
  state_estimator_reset_pose(0.5f * MAZE_CELL_SIZE_MM, 0.5f * MAZE_CELL_SIZE_MM,
                             SUP_PI_2_F);

  if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
    s_sup.calib_ok = false;
    s_sup.state_dirty = true;
    prv_publish_system_state_locked(esp_timer_get_time());
    (void)xSemaphoreGive(s_sup_mutex);
  }

  ESP_LOGI(TAG,
           "[DIAG-Z] Defaults CAD ativos (nvs=%s imu=%s ir=%s enc=%s): g=%.4f "
           "r=(%.4f,%.4f,%.4f)m track=%.2fmm mu=%.2f",
           esp_err_to_name(erase_err), esp_err_to_name(imu_err),
           esp_err_to_name(ir_err), esp_err_to_name(enc_err),
           (double)s_calib_tmp.g_local, (double)s_calib_tmp.r_imu_m[0],
           (double)s_calib_tmp.r_imu_m[1], (double)s_calib_tmp.r_imu_m[2],
           (double)s_calib_tmp.track_width_mm, (double)s_calib_tmp.mu_floor);

  console_viz_set_enabled(prev_viz);
}

/* ============================================================================
 * Tarefa `task_nav_planner` (Core 0, Prioridade 5)
 * ========================================================================== */

static void prv_task_nav_planner(void *arg) {
  (void)arg;
  const TickType_t period_ticks = pdMS_TO_TICKS(NAV_PLANNER_PERIOD_MS);
  TickType_t last_wake = xTaskGetTickCount();

  ESP_LOGI(TAG, "task_nav_planner iniciada (Core %d, Prio %u)",
           (int)xPortGetCoreID(), (unsigned)NAV_PLANNER_PRIO);

  for (;;) {
    (void)xTaskDelayUntil(&last_wake, period_ticks);
    const int64_t now_us = esp_timer_get_time();

    robot_sys_state_t st = STATE_IDLE;
    uint8_t grid_size = 16U;
    uint32_t elapsed_ms = 0U;
    bool calib_req = false;
    bool stall_rec = false;
    char diag_cmd = '\0';

    if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
      st = s_sup.state;
      grid_size = s_sup.grid_size;
      elapsed_ms = s_sup.explore_elapsed_ms;
      calib_req = s_sup.calib_req;
      stall_rec = s_sup.stall_recovering;
      if ((s_sup.diag_req != '\0') &&
          ((st == STATE_IDLE) || (st == STATE_FAULT))) {
        diag_cmd = s_sup.diag_req;
        s_sup.diag_req = '\0';
        s_sup.diag_running = true;
        s_sup.diag_abort = false;
      }
      (void)xSemaphoreGive(s_sup_mutex);
    }

    if (diag_cmd != '\0') {
      if (diag_cmd == 'e') {
        prv_planner_run_diag_sensors();
      } else if (diag_cmd == 'm') {
        prv_planner_run_diag_motors();
      } else if (diag_cmd == 'c') {
        prv_planner_run_diag_calib_wheels();
      } else if (diag_cmd == 'k') {
        prv_planner_run_diag_calib_ir_xtalk();
      } else if (diag_cmd == 'z') {
        prv_planner_run_diag_reset_calib();
      }
      if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
        s_sup.diag_running = false;
        s_sup.diag_abort = false;
        s_sup.diag_step_key = '\0';
        (void)xSemaphoreGive(s_sup_mutex);
      }
      last_wake = xTaskGetTickCount();
      continue;
    }

    if ((st == STATE_CALIBRATING) && calib_req) {
      prv_planner_run_calibration(now_us);
      last_wake =
          xTaskGetTickCount(); /* Evita rajada de ciclos após bloqueio longo */
      continue;
    }

    if (stall_rec) {
      continue;
    }

    if ((st == STATE_EXPLORING) || (st == STATE_RETURNING_HOME)) {
      prv_planner_step_explore_or_return(st, grid_size, elapsed_ms, now_us);
    } else if (st == STATE_FAST_RUNNING) {
      prv_planner_step_fast_run(now_us);
    }
  }
}

/* ============================================================================
 * API Pública do Componente `mm_supervisor`
 * ========================================================================== */

esp_err_t supervisor_init(void) {
  if (s_initialized) {
    return ESP_OK;
  }

  if (s_sup_mutex == NULL) {
    s_sup_mutex = xSemaphoreCreateMutexStatic(&s_sup_mutex_buf);
    if (s_sup_mutex == NULL) {
      return ESP_ERR_INVALID_STATE;
    }
  }

  memset(&s_sup, 0, sizeof(s_sup));
  memset(&s_planner_path, 0, sizeof(s_planner_path));
  memset(&s_fast_best_path, 0, sizeof(s_fast_best_path));
  memset(&s_return_path, 0, sizeof(s_return_path));
  memset(s_step_segs, 0, sizeof(s_step_segs));
  memset(s_fast_segs, 0, sizeof(s_fast_segs));

  const int64_t now_us = esp_timer_get_time();
  s_sup.state = STATE_IDLE;
  s_sup.countdown_target = STATE_EXPLORING;
  s_sup.grid_size = 16U;
  s_sup.goal_mode = GOAL_MODE_CENTER;
  s_sup.profile = PROFILE_EXPLORE;
  s_sup.state_enter_us = now_us;
  s_sup.state_dirty = true;
  s_sup.boot_hw_fault_latched = false;
  prv_reset_wave_detector(now_us);

  /* Conecta correções atômicas do mapa (quiralidade + relocalização topológica)
   * diretamente no estimador EKF/fusão cinemática */
  (void)maze_map_register_pose_shift_cb(prv_on_maze_pose_shift, NULL);
  (void)maze_map_register_pose_correct_cb(prv_on_maze_pose_correct, NULL);
  prv_publish_system_state_locked(now_us);

  s_initialized = true;
  ESP_LOGI(TAG,
           "Supervisor inicializado (estado=STATE_IDLE, grade padrao=16x16)");
  return ESP_OK;
}

esp_err_t supervisor_start_tasks(void) {
  if (!s_initialized) {
    esp_err_t err = supervisor_init();
    if (err != ESP_OK) {
      return err;
    }
  }

  if (s_sup_task_handle == NULL) {
    s_sup_task_handle = xTaskCreateStaticPinnedToCore(
        prv_task_supervisor, "task_supervisor", SUP_TASK_STACK_BYTES, NULL,
        SUP_TASK_PRIO, s_sup_task_stack, &s_sup_task_tcb, SUP_TASK_CORE);
    if (s_sup_task_handle == NULL) {
      ESP_LOGE(TAG, "Falha ao criar task_supervisor");
      return ESP_ERR_NO_MEM;
    }
  }

  if (s_nav_task_handle == NULL) {
    s_nav_task_handle = xTaskCreateStaticPinnedToCore(
        prv_task_nav_planner, "task_nav_planner", NAV_PLANNER_STACK_BYTES, NULL,
        NAV_PLANNER_PRIO, s_nav_task_stack, &s_nav_task_tcb, NAV_PLANNER_CORE);
    if (s_nav_task_handle == NULL) {
      ESP_LOGE(TAG, "Falha ao criar task_nav_planner");
      return ESP_ERR_NO_MEM;
    }
  }

  return ESP_OK;
}

void supervisor_set_calib_ok(bool calib_ok) {
  if (!s_initialized || (s_sup_mutex == NULL)) {
    return;
  }

  if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
    s_sup.calib_ok = calib_ok;
    s_sup.state_dirty = true;
    prv_publish_system_state_locked(esp_timer_get_time());
    (void)xSemaphoreGive(s_sup_mutex);
  }
}

void supervisor_on_nvs_maze_loaded(bool auto_enter_fast_run) {
  if (!s_initialized || (s_sup_mutex == NULL)) {
    return;
  }
  prv_try_load_nvs_for_fast_run(auto_enter_fast_run, esp_timer_get_time());
}

robot_sys_state_t supervisor_get_state(void) {
  if (!s_initialized || (s_sup_mutex == NULL)) {
    return STATE_IDLE;
  }

  robot_sys_state_t st = STATE_IDLE;
  if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
    st = s_sup.state;
    (void)xSemaphoreGive(s_sup_mutex);
  }
  return st;
}

void supervisor_trigger_fault(uint32_t fault_code) {
  motion_ctrl_abort();
  if (!s_initialized || (s_sup_mutex == NULL)) {
    return;
  }

  const uint32_t effective_code =
      (fault_code != 0U) ? fault_code : SUP_FAULT_BOOT_HW;
  if (xSemaphoreTake(s_sup_mutex, portMAX_DELAY) == pdTRUE) {
    s_sup.fault_code |= effective_code;
    if ((effective_code & SUP_FAULT_BOOT_HW) != 0U) {
      /* Falha de hardware no boot permanece travada para impedir corrida cega.
       */
      s_sup.boot_hw_fault_latched = true;
    }
    prv_transition_state_locked(STATE_FAULT, esp_timer_get_time());
    (void)xSemaphoreGive(s_sup_mutex);
  }
}
