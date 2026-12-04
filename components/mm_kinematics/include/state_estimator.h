/**
 * @file state_estimator.h
 * @brief Estimador de estado 6-DOF planar (EKF + cinemática de corpo rígido + domínio
 *        espacial `ds = 2,0 mm`) para o robô MicroRato.
 *
 * @details
 * Executa a 1000 Hz no Core 1 (`task_state_estimator`, prioridade 9) sincronizado por
 * `xTaskDelayUntil`:
 * - Rotaciona `IMU_RAW` via `R_imu_to_body`, remove `gyro_bias` e `g_local`;
 * - Deriva aceleração angular `\alpha_z` com filtro Savitzky-Golay de 5 pontos;
 * - Translada a aceleração do chip IMU até o ponto médio do eixo das rodas:
 *   `a_cm_x = a_bx + \alpha_z r_y + \omega_z^2 r_x`,
 *   `a_cm_y = a_by - \alpha_z r_x + \omega_z^2 r_y`;
 * - Compensa a geometria exata dos 3 sensores APDS-9960 (`L_FRONT_MM`, `L_SIDE_MM`,
 *   `W_SIDE_MM`) com `cos(\psi)` e `sin(\psi)` do desalinhamento no corredor;
 * - Atualiza o **EKF de 6 estados `[x, y, \theta, v, \omega, b_{wz}]`** com predição
 *   RK2, Jacobiana 6x6 exata, atualização escalar na **forma de Joseph**
 *   `P = (I - KH)P(I - KH)^T + K R K^T`, detecção de escorregamento (inflando `R_enc`
 *   em 25x) e correção lateral/angular por paredes;
 * - Mantém um buffer circular no **domínio espacial (`ds = 2,0 mm`)** para detectar
 *   bordas de paredes e postes (`|dd_\perp / ds| > 3,5 mm/mm` em 2 passos), executar
 *   reset longitudinal + estimar comprimento real de célula e calcular consistência
 *   cinética `\int a_{cm,x} ds` e distância de frenagem;
 * - Publica `TOPIC_ROBOT_POSE` a 1 kHz e `TOPIC_CELL_EVENT` nas transições/centros.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "topic_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Métricas cinemáticas, espaciais e distâncias IR compensadas geometricamente
 *        expostas em tempo real para `motion_ctrl` e `ml_adaptive`.
 */
typedef struct {
    float s_total_mm;              /**< Distância acumulada percorrida pelo eixo em mm */
    float kinetic_integral_m2_s2;  /**< Integral espacial `\int a_{cm,x} ds` em m²/s² (janela recente) */
    float kinetic_residual_m2_s2;  /**< Diferença `|2 * \int a_{cm,x} ds - (v^2 - v_0^2)|` em m²/s² */
    float braking_dist_mm;         /**< Distância mínima de frenagem estimada `v^2 / (2 a_{dec})` em mm */
    float measured_cell_len_mm;    /**< Último comprimento passo-a-passo de célula medido via bordas (mm) */
    float d_perp_front_mm;         /**< Distância compensada do eixo até parede frontal em mm */
    float d_perp_left_mm;          /**< Distância perpendicular compensada do eixo até parede esquerda em mm */
    float d_perp_right_mm;         /**< Distância perpendicular compensada do eixo até parede direita em mm */
    bool front_wall_present;       /**< `true` se parede frontal detectada dentro do limiar */
    bool left_wall_present;        /**< `true` se parede esquerda detectada dentro do limiar */
    bool right_wall_present;       /**< `true` se parede direita detectada dentro do limiar */
    bool slip_detected;            /**< `true` se resíduo `|v_enc - v_pred|` excedeu `SLIP_RESIDUAL_THRESH_MM_S` */
    float a_cm_x_m_s2;             /**< Aceleração longitudinal no eixo das rodas em m/s² */
    float a_cm_y_m_s2;             /**< Aceleração lateral no eixo das rodas em m/s² */
    float a_enc_x_m_s2;            /**< Derivada causal filtrada da velocidade dos encoders em m/s² */
    float acc_residual_m_s2;       /**< Resíduo físico `(a_imu_x_corr - a_enc_x)` em m/s² para colisão/slip */
    float accel_bias_x_m_s2;       /**< Bias longitudinal `b_ax` estimado em ZUPT/cruzeiro limpo (m/s²) */
    float alpha_z_rad_s2;          /**< Aceleração angular de guinada (Savitzky-Golay 5 pts) em rad/s² */
    float omega_ctrl_rad_s;        /**< Velocidade angular filtrada (ganho DC=1) contra tremores p/ PID */
    float vib_level;               /**< Severidade normalizada de tremor mecânico `[0,0 .. 1,0]` */
    uint8_t sensor_health_mask;    /**< Máscara `SENSOR_HEALTH_*` ativa na fusão multi-modal */
    bool turn_gating_active;       /**< `true` durante pivô 90° ou janela pós-giro (leituras bloqueadas) */
    bool collision_detected;       /**< `true` quando impacto físico frontal/lateral ou batida com patinagem é detectado */
    bool bump_detected;            /**< `true` quando há perturbação vertical de buraco no piso */
    bool zupt_active;              /**< `true` enquanto o ZUPT oportunístico ancora `v = 0` e refina biases */
} state_est_spatial_metrics_t;

/**
 * @brief Inicializa o estado interno, matrizes do EKF, ring buffer espacial e
 *        primitivas de sincronização do estimador (idempotente).
 * @return `ESP_OK` em sucesso.
 */
esp_err_t state_estimator_init(void);

/**
 * @brief Cria e inicia a tarefa `task_state_estimator` fixada no Core 1 (Prio 9, 1 kHz).
 * @return `ESP_OK` se iniciada com sucesso (ou já em execução), ou `ESP_FAIL`.
 */
esp_err_t state_estimator_start_task(void);

/**
 * @brief Reinicia a pose e covariância do EKF para uma posição/orientação conhecida.
 * @note Seguro para chamada a partir de qualquer tarefa (ex.: `supervisor` antes da largada).
 * @param x_mm      Coordenada X inicial em mm (padrão início `(0,0)`: `90,0f`).
 * @param y_mm      Coordenada Y inicial em mm (padrão início `(0,0)`: `90,0f`).
 * @param theta_rad Orientação inicial em radianos (`+pi/2` = Norte).
 */
void state_estimator_reset_pose(float x_mm, float y_mm, float theta_rad);

/**
 * @brief Aplica um deslocamento global atômico `(dx_mm, dy_mm)` à pose do EKF e ao
 *        buffer espacial quando o `maze_map` resolve a quiralidade (espellhamento L/R).
 * @note Operação thread-safe via spinlock; aplicada no início do próximo ciclo no Core 1.
 * @param dx_mm Translação em X global (mm).
 * @param dy_mm Translação em Y global (mm).
 */
void state_estimator_apply_pose_offset(float dx_mm, float dy_mm);

/**
 * @brief Corrige a posição `(x_mm, y_mm)` (e opcionalmente `theta_rad`) no EKF após
 *        relocalização topológica ou recuperação de colisão, preservando integralmente
 *        o estado calibrado dos biases da IMU (`b_wz`, `b_ax`) e filtros anti-tremor.
 * @note Operação thread-safe via spinlock; aplicada atomicamente no início do próximo
 *       ciclo de 1 kHz no Core 1.
 * @param x_mm         Nova coordenada global X em mm.
 * @param y_mm         Nova coordenada global Y em mm.
 * @param theta_rad    Nova orientação global em radianos (usada apenas se `update_theta == true`).
 * @param update_theta `true` para corrigir também o ângulo; `false` para preservar o giroscópio 3D.
 */
void state_estimator_correct_pose(float x_mm, float y_mm, float theta_rad, bool update_theta);

/**
 * @brief Obtém um snapshot atômico das métricas espaciais e distâncias IR compensadas.
 * @param[out] out_metrics Ponteiro para receber as métricas mais recentes.
 * @return `ESP_OK` em sucesso, ou `ESP_ERR_INVALID_ARG`.
 */
esp_err_t state_estimator_get_spatial_metrics(state_est_spatial_metrics_t *out_metrics);

/**
 * @brief Consulta rápida thread-safe da flag atual de detecção de escorregamento (slip).
 * @return `true` se slip ativo no ciclo atual.
 */
bool state_estimator_is_slip_detected(void);

#ifdef __cplusplus
}
#endif
