/**
 * @file supervisor.h
 * @brief Supervisor global (FSM 50 Hz) e planejador tático de navegação do robô MicroRato.
 *
 * @details
 * Gerencia duas tarefas FreeRTOS fixadas no Core 0:
 * 1. `task_supervisor` (Core 0, Prio 7, 50 Hz via `xTaskDelayUntil`):
 *    - Consome eventos discretos de botão (`HMI_EVT_CLICK_1..4`, `HMI_EVT_LONG_PRESS`);
 *    - Detecta aceno frontal sem toque no `APDS-9960` (`IR_CH_FRONT < HMI_WAVE_TRIGGER_MM`
 *      mantido por ~300 ms e depois retirado -> `HMI_EVT_WAVE_START`);
 *    - Executa a máquina de estados completa (`IDLE`, `CALIBRATING`, `ARMED_EXPLORE`,
 *      `COUNTDOWN`, `EXPLORING`, `RETURNING_HOME`, `READY_FAST_RUN`, `FAST_RUNNING`,
 *      `GOAL_STOPPED`, `FAULT`);
 *    - Fiscaliza o limite regulamentar de 10 minutos (`TUR_ROUND_LIMIT_MS`) e aciona
 *      recuperação autônoma após travamento (stall) antes de declarar falha crítica.
 * 2. `task_nav_planner` (Core 0, Prio 5):
 *    - Executa rotinas pesadas fora da malha de 50 Hz sem bloquear a IHM:
 *      autocalibração em 4 fases (`imu_auto_calib_run`), Flood Fill exploratório com
 *      prova de otimalidade (`solver_check_optimality`) + fallback para sala aberta 2x2,
 *      retorno com exploração oportunista (`solver_return_explore_step`), salvamento
 *      do mapa em NVS e compilação/streaming da trajetória `PROFILE_FAST_RUN`.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "motion_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @name Códigos e máscaras de falha reportados em `msg_system_state_t::fault_code` */
/** @{ */
#define SUP_FAULT_NONE                  0x0000U /**< Operação nominal sem falhas */
#define SUP_FAULT_BOOT_HW               0x0001U /**< Falha na inicialização de periférico crítico no boot */
#define SUP_FAULT_ROUND_TIMEOUT         0x0002U /**< Estouro do limite regulamentar X TUR de 10 min (600 s) */
#define SUP_FAULT_STALL_UNRECOVERABLE   0x0004U /**< Travamento persistente após tentativas de recuperação */
#define SUP_FAULT_CALIB_FAILED          0x0008U /**< Rotina de autocalibração falhou (movimento/timeout) */
#define SUP_FAULT_NO_VALID_PATH         0x0010U /**< Nenhuma rota conhecida válida disponível para navegação */
#define SUP_FAULT_TRAJ_COMPILE          0x0020U /**< Falha ao compilar segmentos contínuos de Fast Run */
/** @} */

/**
 * @brief Inicializa o estado interno do supervisor, buffers BSS e callbacks de pose.
 *
 * @details
 * Registra o callback de deslocamento de quiralidade do `mm_maze_map` para atualizar
 * atomicamente a pose do `state_estimator` (`state_estimator_apply_pose_offset`),
 * cria o mutex estático do supervisor e publica o estado inicial `STATE_IDLE`.
 * Idempotente: chamadas repetidas após inicialização retornam `ESP_OK`.
 *
 * @return `ESP_OK` em sucesso, ou `ESP_ERR_INVALID_STATE` se falhar criação do mutex.
 */
esp_err_t supervisor_init(void);

/**
 * @brief Cria e inicia as tarefas `task_supervisor` (Core 0, Prio 7, 50 Hz) e
 *        `task_nav_planner` (Core 0, Prio 5).
 *
 * @return `ESP_OK` em sucesso, ou erro se `supervisor_init()` não foi executado ou
 *         houver falha ao instanciar as tarefas estáticas.
 */
esp_err_t supervisor_start_tasks(void);

/**
 * @brief Informa ao supervisor se uma calibração válida foi carregada da NVS no boot.
 *
 * @param[in] calib_ok `true` se `storage_nvs_load_calib()` teve sucesso; `false` se
 *                     está operando com parâmetros nominais de fallback.
 */
void supervisor_set_calib_ok(bool calib_ok);

/**
 * @brief Sincroniza o supervisor após restauração de um mapa válido da NVS no boot.
 *
 * @details
 * Lê o mapa central em BSS (`size`, `goal_mode`, `goal_confirmed`, `fast_run_ready`)
 * e, caso haja rota conhecida válida até a meta, atualiza `NAV_STATUS`, destaca a
 * rota ótima no `console_viz` e disponibiliza o estado `STATE_READY_FAST_RUN` ou
 * mantém `STATE_IDLE` pronto para seleção por 4 cliques.
 *
 * @param[in] auto_enter_fast_run Se `true` e o mapa tiver rota ótima confirmada,
 *                                entra diretamente em `STATE_READY_FAST_RUN`; se
 *                                `false`, permanece em `STATE_IDLE` (acessível via 4 cliques).
 */
void supervisor_on_nvs_maze_loaded(bool auto_enter_fast_run);

/**
 * @brief Retorna de forma thread-safe o estado operacional atual da FSM.
 */
robot_sys_state_t supervisor_get_state(void);

/**
 * @brief Força entrada imediata em `STATE_FAULT`, abortando movimentos e desabilitando motores.
 *
 * @param[in] fault_code Código/máscara `SUP_FAULT_*` que identifica a causa da falha.
 */
void supervisor_trigger_fault(uint32_t fault_code);

#ifdef __cplusplus
}
#endif
