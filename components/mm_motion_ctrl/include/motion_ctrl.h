/**
 * @file motion_ctrl.h
 * @brief Controlador unificado de trajetórias e motores (1 kHz, Core 1) para os
 *        modos `PROFILE_EXPLORE` e `PROFILE_FAST_RUN` do robô MicroRato.
 *
 * @details
 * Arquitetura da malha de controle (`task_motion_ctrl`, Core 1, Prio 10):
 * - Consome segmentos `motion_segment_t` da fila FIFO `TOPIC_TRAJECTORY_CMD` sem
 *   interromper a continuidade de velocidade quando `stop_at_end == false`;
 * - Executa perfis trapezoidais / S-curve **por distância `s`** (nunca travado
 *   no tempo), suportando `SEG_STRAIGHT`, `SEG_ARC_90`, `SEG_ARC_180` (com transição
 *   em clotoide), `SEG_DIAG_45`, `SEG_DIAG_135`, `SEG_PIVOT`, `SEG_STOP_GOAL` e
 *   `SEG_RECOVERY_BACK`;
 * - Controlador cascata:
 *   * Malha externa de centralização por paredes (2/1/0 paredes, tolerante a +-30 mm)
 *     + rastreio de orientação e erro transversal (cross-track);
 *   * Malha interna PID linear + angular com **derivada somente sobre a medição**
 *     filtrada por passa-baixa a 40 Hz, **anti-windup por back-calculation**,
 *     ganhos adaptativos do **Fuzzy-PID** e feedforward dos pesos **RLS 3x3**;
 * - Trava de segurança frontal via `IR_CH_FRONT`, detecção de travamento (stall)
 *   por `STALL_PWM_MIN`/`STALL_VEL_MAX_MM_S`/`STALL_TIMEOUT_MS`, parada absoluta em
 *   Slow Decay na chegada `SEG_STOP_GOAL` (Regra 6.3 X TUR) e publicação de
 *   `TOPIC_MOTOR_TELEM`.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Inicializa o estado interno e primitivas do controlador de movimento (idempotente).
 * @return `ESP_OK` em sucesso.
 */
esp_err_t motion_ctrl_init(void);

/**
 * @brief Cria e inicia a tarefa `task_motion_ctrl` no Core 1 (Prio 10, 1 kHz).
 * @return `ESP_OK` em sucesso, ou `ESP_FAIL`.
 */
esp_err_t motion_ctrl_start_task(void);

/**
 * @brief Aborta imediatamente o segmento atual, zera integradores, freia os motores
 *        em Slow Decay, desabilita a ponte-H e limpa a fila `TOPIC_TRAJECTORY_CMD`.
 * @note Seguro para chamada a partir de qualquer tarefa (ex.: `supervisor` em FAULT).
 */
void motion_ctrl_abort(void);

/**
 * @brief Limpa as flags travadas de travamento (`stall`) e colisão (`collision`) após recuperação.
 */
void motion_ctrl_clear_stall(void);

/**
 * @brief Indica se o controlador concluiu todos os segmentos enfileirados e está ocioso.
 * @return `true` se não há segmento ativo nem pendentes em `TOPIC_TRAJECTORY_CMD`.
 */
bool motion_ctrl_is_idle(void);

/**
 * @brief Consulta atômica do estado atual de travamento (stall) detectado.
 * @return `true` se stall detectado e travado até chamada de `motion_ctrl_clear_stall()`.
 */
bool motion_ctrl_is_stall_detected(void);

/**
 * @brief Consulta atômica do estado atual de colisão física confirmada.
 * @return `true` se colisão física foi detectada (impacto IMU vs encoder ou patinagem em parede)
 *         e o controlador travou os motores até chamada de `motion_ctrl_clear_stall()`.
 */
bool motion_ctrl_is_collision_detected(void);

/**
 * @brief Retorna o `seq_id` do último segmento concluído completamente.
 */
uint32_t motion_ctrl_get_last_done_seq(void);

#ifdef __cplusplus
}
#endif
