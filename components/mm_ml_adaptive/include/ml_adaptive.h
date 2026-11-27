/**
 * @file ml_adaptive.h
 * @brief Módulo de aprendizado adaptativo online (RLS 3x3 por motor, Fuzzy-PID
 *        de 9 regras, estimativa de atrito `mu_floor` e ajuste lento de escala IR).
 *
 * @details
 * Projetado para execução determinística em BSS sem alocação dinâmica:
 * - **RLS 3x3 por motor** (`lambda = RLS_LAMBDA_FORGET = 0,995`): estima parâmetros
 *   `theta = [K_s, K_v, K_a]^T` para o regressor físico `phi = [tanh(v/30), v, a]^T`,
 *   atualizado a 100 Hz somente em condições limpas (`|v| > 30 mm/s`, sem slip e
 *   sem saturação de PWM) com restrição em caixa fechada segura.
 * - **Fuzzy-PID Adaptativo**: 9 regras triangulares sobre `|e_lat|`, `|de_lat/dt|`,
 *   `v / v_max` e `|kappa|` retornando fatores `[gamma_p, gamma_i, gamma_d]` limitados.
 * - **Estimador `mu_floor`**: monitora aceleração lateral sustentada sem slip para
 *   refinar o teto de curva no Fast Run e reduz imediatamente em caso de escorregamento.
 * - **Adaptação lenta de escala IR** (`eta = 0,002`): corrige drift global de
 *   refletividade do labirinto sem contaminar a leitura por variações locais.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Identificador do motor para o banco de estimadores RLS independentes. */
typedef enum {
    ML_MOTOR_LEFT  = 0,
    ML_MOTOR_RIGHT = 1,
    ML_MOTOR_COUNT = 2
} ml_motor_side_t;

/** @brief Pesos físicos aprendidos pelo RLS 3x3 para um motor: `u_ff = Ks*tanh(v/30) + Kv*v + Ka*a`. */
typedef struct {
    float ks; /**< Atrito seco / zona morta normalizada (`[0,02, 0,35]`) */
    float kv; /**< Ganho viscoso / contra-FEM (`[0,0003, 0,0040]` por mm/s) */
    float ka; /**< Ganho inercial de aceleração (`[0,00000, 0,00050]` por mm/s²) */
} ml_rls_weights_t;

/** @brief Multiplicadores adaptativos retornados pelo sistema Fuzzy-PID (9 regras). */
typedef struct {
    float gamma_p; /**< Multiplicador do termo proporcional (`[0,60, 1,80]`) */
    float gamma_i; /**< Multiplicador do termo integral (`[0,40, 1,30]`) */
    float gamma_d; /**< Multiplicador do termo derivativo (`[0,70, 1,80]`) */
} ml_fuzzy_gains_t;

/** @brief Snapshot completo de telemetria e diagnóstico do módulo adaptativo. */
typedef struct {
    ml_rls_weights_t rls[ML_MOTOR_COUNT]; /**< Pesos RLS atuais dos motores esquerdo e direito */
    float mu_floor;                       /**< Coeficiente de atrito estimado (`[0,35, 1,15]`) */
    float ir_scale[3];                    /**< Fatores multiplicativos lentos para os 3 canais IR */
    uint32_t rls_updates[ML_MOTOR_COUNT]; /**< Contador de atualizações aceitas pelo gate RLS */
} ml_adaptive_state_t;

/**
 * @brief Inicializa o estimador adaptativo em BSS com o atrito inicial informado (idempotente).
 * @param init_mu_floor Atrito inicial (ex.: `calib.mu_floor` ou `MU_FLOOR_DEFAULT`).
 * @return `ESP_OK` em sucesso.
 */
esp_err_t ml_adaptive_init(float init_mu_floor);

/**
 * @brief Reinicia pesos RLS, matrizes `P`, escala IR e `mu_floor` para os valores nominais.
 * @param init_mu_floor Novo atrito inicial em `[0,35, 1,15]`.
 */
void ml_adaptive_reset(float init_mu_floor);

/**
 * @brief Calcula o esforço de feedforward físico usando os pesos RLS aprendidos para o motor.
 * @param side       Motor alvo (`ML_MOTOR_LEFT` ou `ML_MOTOR_RIGHT`).
 * @param v_ref_mm_s Velocidade de referência da roda em mm/s.
 * @param a_ref_mm_s2 Aceleração de referência da roda em mm/s².
 * @return Comando normalizado de feedforward limitado a `[-0,95, +0,95]`.
 */
float ml_rls_predict_ff(ml_motor_side_t side, float v_ref_mm_s, float a_ref_mm_s2);

/**
 * @brief Avalia o sistema Fuzzy-PID de 9 regras triangulares e retorna `[gamma_p, gamma_i, gamma_d]`.
 *
 * @param abs_e_lat_mm    Módulo do erro lateral de centralização no corredor (mm).
 * @param abs_de_lat_mm_s Módulo da taxa de variação do erro lateral (mm/s).
 * @param abs_v_mm_s      Módulo da velocidade linear atual (mm/s).
 * @param v_max_mm_s      Velocidade máxima de referência do perfil ativo (mm/s).
 * @param abs_kappa_1_mm  Módulo da curvatura instantânea da trajetória (1/mm).
 * @param[out] out_gains  Estrutura que receberá os multiplicadores adaptativos limitados.
 */
void ml_fuzzy_pid_compute(float abs_e_lat_mm,
                          float abs_de_lat_mm_s,
                          float abs_v_mm_s,
                          float v_max_mm_s,
                          float abs_kappa_1_mm,
                          ml_fuzzy_gains_t *out_gains);

/**
 * @brief Executa o passo de atualização online a 100 Hz (`dt_s ~ 0,01 s`) do RLS 3x3,
 *        do estimador `mu_floor` e da adaptação lenta de escala IR (`eta = 0,002`).
 *
 * @param v_left_mm_s     Velocidade medida da roda esquerda (mm/s).
 * @param v_right_mm_s    Velocidade medida da roda direita (mm/s).
 * @param u_left          Esforço normalizado efetivamente aplicado ao motor esquerdo `[-1, 1]`.
 * @param u_right         Esforço normalizado efetivamente aplicado ao motor direito `[-1, 1]`.
 * @param a_lat_m_s2      Aceleração lateral no eixo das rodas (m/s²).
 * @param omega_rad_s     Velocidade angular de guinada (rad/s).
 * @param g_local         Aceleração gravitacional calibrada (m/s²).
 * @param slip_detected   `true` se o estimador detectou escorregamento neste ciclo.
 * @param d_left_perp_mm  Distância centro-parede esquerda compensada (mm).
 * @param left_valid      `true` se há parede esquerda válida em corredor.
 * @param d_right_perp_mm Distância centro-parede direita compensada (mm).
 * @param right_valid     `true` se há parede direita válida em corredor.
 * @param psi_rad         Erro angular no corredor (rad).
 * @param dt_s            Intervalo real desde a última chamada 100 Hz (s).
 */
void ml_adaptive_update_100hz(float v_left_mm_s,
                              float v_right_mm_s,
                              float u_left,
                              float u_right,
                              float a_lat_m_s2,
                              float omega_rad_s,
                              float g_local,
                              bool slip_detected,
                              float d_left_perp_mm,
                              bool left_valid,
                              float d_right_perp_mm,
                              bool right_valid,
                              float psi_rad,
                              float dt_s);

/**
 * @brief Obtém os ganhos `Kv` atuais aprendidos para telemetria (`TOPIC_MOTOR_TELEM`).
 */
void ml_adaptive_get_rls_kv(float *out_kv_left, float *out_kv_right);

/**
 * @brief Retorna o coeficiente de atrito `mu_floor` atualmente estimado.
 */
float ml_adaptive_get_mu_floor(void);

/**
 * @brief Copia os 3 fatores multiplicativos de adaptação lenta dos canais IR.
 */
void ml_adaptive_get_ir_scales(float out_scales[3]);

/**
 * @brief Obtém snapshot completo e atômico do estado adaptativo.
 */
esp_err_t ml_adaptive_get_snapshot(ml_adaptive_state_t *out_state);

#ifdef __cplusplus
}
#endif
