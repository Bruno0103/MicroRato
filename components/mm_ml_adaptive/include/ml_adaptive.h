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
    float ks; /**< Atrito seco / zona morta normalizada (`[0,015, 0,400]`) */
    float kv; /**< Ganho viscoso / contra-FEM (`[0,00040, 0,00650]` por mm/s em N20 100:1) */
    float ka; /**< Ganho inercial de aceleração (`[0,00000, 0,00200]` por mm/s²) */
} ml_rls_weights_t;

/** @brief Estado interno do filtro adaptativo/ML anti-tremor para ângulo e aceleração. */
typedef struct {
    float lpf_a[3];         /**< Passa-baixa 35 Hz da aceleração no corpo (m/s²) para isolar tremor */
    float lpf_w[3];         /**< Passa-baixa 35 Hz do giroscópio no corpo (rad/s) para isolar tremor */
    float lpf2_a[3];        /**< Segundo estágio em cascata (biquad equivalente criticamente amortecido) */
    float lpf2_w[3];        /**< Segundo estágio em cascata da velocidade angular */
    float ctrl_s1_wz;       /**< Estado 1 do biquad adaptativo ganho-DC=1 para malha PID (`omega_ctrl`) */
    float ctrl_s2_wz;       /**< Estado 2 do biquad adaptativo ganho-DC=1 para malha PID (`omega_ctrl`) */
    float wz_hist[3];       /**< Janela de 3 amostras para mediana instantânea (rejeição de spike) */
    float vib_energy_ema;   /**< Energia suavizada da vibração mecânica de alta frequência */
    float noise_baseline;   /**< Assinatura basal de ruído aprendida por LMS em repouso/reta limpa */
    float gyro_noise_sigma; /**< Desvio padrão online estimado do ruído do giroscópio em Z (rad/s) */
    float spike_suppressed_rad_s; /**< Excesso angular retido em 1 amostra suspeita de glitch para eventual restituição em pulso físico multi-amostra */
    uint8_t spike_consec;   /**< Contador de amostras consecutivas no mesmo sentido de guinada (0=limpo, 1=1ª retenção, >=2=choque real liberado) */
    uint32_t sample_idx;    /**< Contador de amostras processadas */
    bool initialized;       /**< Flag de inicialização dos estados */
} ml_heading_vib_filter_t;

/**
 * @brief Saídas do filtro adaptativo/ML anti-tremor com preservação estrita da referência.
 */
typedef struct {
    float omega_ctrl_rad_s; /**< Taxa angular filtrada por biquad adaptativo (ganho DC = 1,000) p/ PID */
    float omega_ekf_rad_s;  /**< Taxa angular sem retardo de fase (proteção apenas anti-spike > 6 sigma) p/ EKF */
    float vib_level;        /**< Intensidade normalizada de tremor `[0,0 .. 1,0]` */
    float r_gyro_scale;     /**< Multiplicador adaptativo da variância de medição `R_gyro` `[1,0 .. 20,0]` */
    float r_accel_scale;    /**< Multiplicador adaptativo da variância de aceleração `[1,0 .. 30,0]` */
    float kp_heading_scale; /**< Escala conservadora de ganho P sob vibração `[0,65 .. 1,0]` */
    float kd_heading_scale; /**< Escala de atenuação derivativa D sob vibração `[0,45 .. 1,0]` */
    bool bias_freeze;       /**< `true` congela estimação de bias `b_wz` no EKF para nunca perder referência */
} ml_heading_vib_out_t;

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
 * @brief Prediz a velocidade linear esperada de uma roda (mm/s) a partir do esforço PWM aplicado.
 * @details Inverte a curva calibrada pelo RLS (`u = Ks*tanh(v/30) + Kv*v`) via Newton-Raphson
 *          rápido (3 iterações), permitindo navegação em **modo degradado sem encoders**.
 * @param side  Motor alvo (`ML_MOTOR_LEFT` ou `ML_MOTOR_RIGHT`).
 * @param u_cmd Esforço normalizado atualmente comandado ao driver `[-1, +1]`.
 * @return Velocidade predita em mm/s no sentido do comando.
 */
float ml_rls_predict_vel_mm_s(ml_motor_side_t side, float u_cmd);

/**
 * @brief Inicializa o filtro adaptativo/ML anti-tremor de ângulo e vibração.
 */
void ml_heading_vib_init(ml_heading_vib_filter_t *f);

/**
 * @brief Reinicia estados transitórios do filtro anti-tremor preservando o piso basal aprendido.
 */
void ml_heading_vib_reset(ml_heading_vib_filter_t *f);

/**
 * @brief Executa 1 passo do filtro ML anti-tremor garantindo ZERO deriva de referência angular.
 *
 * @param[in,out] f          Estrutura de estado do filtro.
 * @param[in]     a_body     Aceleração linear no chassi `[ax, ay, az]` (m/s²).
 * @param[in]     w_body     Velocidade angular compensada no chassi `[wx, wy, wz]` (rad/s).
 * @param[in]     dt_s       Passo temporal real (s).
 * @param[in]     is_turning `true` quando o controlador está executando pivô 90° (congela bias/baseline).
 * @param[out]    out        Taxas filtradas, fatores de covariância EKF e flag `bias_freeze`.
 */
void ml_heading_vib_step(ml_heading_vib_filter_t *f,
                         const float a_body[3],
                         const float w_body[3],
                         float dt_s,
                         bool is_turning,
                         ml_heading_vib_out_t *out);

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
 * @brief Versão estendida da atualização a 100 Hz com travas explícitas de ausência de encoders e curva.
 */
void ml_adaptive_update_100hz_ex(float v_left_mm_s,
                                 float v_right_mm_s,
                                 float u_left,
                                 float u_right,
                                 float a_lat_m_s2,
                                 float omega_rad_s,
                                 float g_local,
                                 bool slip_detected,
                                 bool has_encoders,
                                 bool turn_gating,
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
