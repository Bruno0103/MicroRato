/**
 * @file kinematics_fusion.h
 * @brief Núcleo algorítmico puro de fusão cinemática 6-DOF (EKF + Detecção Física de
 *        Colisão / Patinagem / Buraco + ZUPT Oportunístico + Ancoragem Odômica Limpa).
 *
 * @details
 * Projetado sem dependências de tarefas FreeRTOS ou barramentos I/O para permitir:
 * 1. Execução determinística em 1 kHz dentro de `task_state_estimator` no Core 1;
 * 2. Teste unitário e de malha fechada rigoroso na suíte host C17 usando o mesmo código
 *    de produção compilado com GCC.
 *
 * Estratégia física combinada para máxima precisão com e sem paradas:
 * - **ZUPT Oportunístico (Zero-Velocity Update)**: zera `v` e `omega` e refina `b_ax` e
 *   `b_wz` sempre que o robô estiver realmente imóvel (seja em estado estático, nas
 *   paradas pré/pós pivô de 90° ou em pausas entre células), evitando acúmulo da
 *   primeira integral;
 * - **Movimentos contínuos sem perda de precisão**: quando há encoders saudáveis sem
 *   patinagem nem colisão, a posição `(x, y)` avança diretamente pela distância medida
 *   nos encoders N20 `ds_enc` projetada pelo ângulo exato do EKF/IMU (evitando dupla
 *   integração ruidosa do acelerômetro), enquanto os 3 APDS-9960 corrigem erro acumulado
 *   a cada célula de 180 mm;
 * - **Comparação LSM6DS3 vs Derivada dos Encoders (`a_imu - a_enc`)**: distingue em
 *   tempo real patinagem, batida com rodas patinando ("empurrando parede"), impacto
 *   frontal/lateral e passagem sobre buraco vertical (`a_body_z`), protegendo o ângulo
 *   do giroscópio 3D contra puxões espúrios das rodas.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Vetor de entradas instantâneas para um ciclo `dt_s` do núcleo de fusão cinemática.
 */
typedef struct {
    float dt_s;                  /**< Passo temporal do ciclo EKF em segundos (nominal 0,001 s) */

    /* Medições e qualidade da IMU LSM6DS3 já compensadas de SO(3) e braço r_imu */
    bool has_imu;                /**< `true` se IMU LSM6DS3 está ativa e fresca */
    bool imu_fresh;              /**< `true` se há amostra inercial nova neste ciclo */
    float a_cm_x_m_s2;           /**< Aceleração longitudinal no eixo das rodas (m/s², sem gravidade) */
    float a_cm_y_m_s2;           /**< Aceleração lateral no eixo das rodas (m/s², sem gravidade) */
    float a_body_z_m_s2;         /**< Aceleração vertical no corpo sem gravidade (m/s²): detecta buracos */
    float w_body_z_rad_s;        /**< Velocidade angular de guinada filtrada anti-spike (rad/s) */
    float vib_level;             /**< Nível de tremor normalizado `[0..1]` do filtro ML */
    float r_gyro_scale;          /**< Fator adaptativo de variância `R_gyro` vindo do filtro ML */
    float r_accel_scale;         /**< Fator adaptativo de ruído de processo `q_v` sob vibração */
    bool bias_freeze;            /**< `true` congela adaptação de `b_wz` (curva, choque ou tremor) */

    /* Medições e saúde dos Encoders PCNT N20 100:1 */
    bool has_any_enc;            /**< `true` se pelo menos 1 encoder (L ou R) está operacional */
    bool has_enc_l;              /**< `true` se o encoder esquerdo está saudável */
    bool has_enc_r;              /**< `true` se o encoder direito está saudável */
    bool enc_step_valid;         /**< `true` se há deslocamento incremental `ds_enc_step_mm` novo neste passo */
    float ds_enc_step_mm;        /**< Deslocamento odômico incremental neste passo `dt_s` (mm) */
    uint32_t delta_ticks_abs;    /**< Soma absoluta de ticks crus `|d_L| + |d_R|` no passo */
    bool enc_vel_valid;          /**< `true` se janela anti-quantização produziu nova amostra `(v_enc, w_enc)` */
    float v_enc_mm_s;            /**< Velocidade linear média dos encoders na janela atual (mm/s) */
    float w_enc_rad_s;           /**< Velocidade angular diferencial dos encoders na janela (rad/s) */
    float enc_vel_dt_s;          /**< Duração real da janela anti-quantização das velocidades (s) */

    /* Observador contingente (modelo motor RLS N20 100:1 quando sem encoders) */
    bool has_model_fallback;     /**< `true` quando deve usar `(v_model, w_model)` se não houver encoders */
    float v_model_mm_s;          /**< Velocidade predita pelo modelo motor invertido (mm/s) */
    float w_model_rad_s;         /**< Taxa angular predita pelo modelo diferencial (rad/s) */

    /* Contexto de controle e sensores auxiliares para discriminar colisão vs buraco */
    float u_avg_cmd;             /**< Comando PWM médio normalizado aplicado aos motores `0.5*(u_L + u_R)` */
    bool motors_idle;            /**< `true` se comandos PWM estão em zona morta (`|u_L|, |u_R| < 0.04`) */
    bool static_state;           /**< `true` se FSM do supervisor está em repouso/parado */
    bool turn_gating;            /**< `true` durante pivô estrito de 90° ou acomodação pós-giro */
    bool is_recovery_back;       /**< `true` durante manobra `SEG_RECOVERY_BACK` (inibe nova trava) */
    bool front_wall_close;       /**< `true` se IR frontal válido indica obstáculo a `< 22 mm` da face */
} kin_fusion_in_t;

/**
 * @brief Estado completo persistente do estimador EKF 6-DOF + detectores físicos.
 */
typedef struct {
    /* Estado EKF 6-DOF: [0]=x_mm, [1]=y_mm, [2]=theta_rad, [3]=v_mm_s, [4]=omega_rad_s, [5]=b_wz_rad_s */
    float x[6];                  /**< Vetor de estados EKF 6-DOF */
    float P[6][6];               /**< Matriz de covariância 6x6 simétrica definida positiva */
    float A[6][6];               /**< Buffer estático `(I - KH)` para atualização na forma de Joseph */
    float AP[6][6];              /**< Buffer estático `(I - KH) * P` */
    float FP[6][6];              /**< Buffer estático `F * P` da predição RK2 */

    /* Derivada causal dos encoders e filtro longitudinal da IMU */
    float v_enc_lpf_mm_s;        /**< Velocidade dos encoders filtrada por LPF a 25 Hz (mm/s) */
    float a_enc_x_lpf_m_s2;      /**< Aceleração dos encoders (`dv_enc/dt` filtrada a 20 Hz) em m/s² */
    bool enc_lpf_init;           /**< `true` após inicialização do filtro causal de velocidade dos encoders */
    float a_imu_x_lpf_m_s2;      /**< Aceleração longitudinal da IMU compensada de bias filtrada a 20 Hz (m/s²) */
    float accel_bias_x_m_s2;     /**< Bias longitudinal residual `b_ax` estimado em ZUPT/cruzeiro limpo (m/s²) */
    float v_imu_short_mm_s;      /**< Velocidade inercial de curto prazo (tau=0,35s) para detectar colisão/wheelspin */

    /* Temporizadores contínuos (em ms) para histerese determinística sem depender de taxa fixa */
    float zupt_ms;               /**< Tempo acumulado com robô imóvel (ms) para acionar ZUPT oportunístico */
    float slip_ms;               /**< Tempo acumulado com divergência física de patinagem (ms) */
    float collision_ms;          /**< Tempo acumulado de assinatura de colisão (ms) */
    float bump_hold_ms;          /**< Janela de retenção após choque vertical em buraco (ms) */
    bool slip_active;            /**< Estado atual filtrado de patinagem */
    bool collision_active;       /**< Estado atual filtrado de colisão */
} kin_fusion_ctx_t;

/**
 * @brief Diagnósticos físicos e flags de saúde produzidos a cada passo por `kin_fusion_step()`.
 */
typedef struct {
    float a_enc_x_m_s2;          /**< Aceleração longitudinal derivada dos encoders em m/s² */
    float acc_residual_m_s2;     /**< Diferença `(a_imu_x_lpf - a_enc_x_lpf)` em m/s² */
    float accel_bias_x_m_s2;     /**< Bias longitudinal `b_ax` atualmente compensado (m/s²) */
    bool slip_detected;          /**< `true` quando há escorregamento longitudinal ou diferencial das rodas */
    bool collision_detected;     /**< `true` quando há colisão física frontal/lateral ou empurrão em parede */
    bool bump_detected;          /**< `true` durante passagem por buraco/desnível (protege ângulo 3D) */
    bool zupt_active;            /**< `true` quando o ZUPT oportunístico está ancorando velocidade zero */
} kin_fusion_out_t;

/**
 * @brief Inicializa o contexto EKF 6-DOF e todos os detectores físicos com pose inicial conhecida.
 * @param[out] ctx       Contexto persistente de fusão cinemática.
 * @param[in]  x_mm      Coordenada global X inicial em mm.
 * @param[in]  y_mm      Coordenada global Y inicial em mm.
 * @param[in]  theta_rad Orientação global inicial em radianos (`+pi/2` = Norte).
 */
void kin_fusion_init(kin_fusion_ctx_t *ctx, float x_mm, float y_mm, float theta_rad);

/**
 * @brief Corrige a pose `(x_mm, y_mm)` (e opcionalmente `theta_rad`) preservando os biases
 *        calibrados da IMU (`b_wz` em `x[5]` e `accel_bias_x_m_s2`) e a derivada dos encoders.
 * @note Ideal após relocalização topológica ou recuperação de colisão para não destruir a
 *       referência angular do giroscópio 3D.
 */
void kin_fusion_correct_pose(kin_fusion_ctx_t *ctx,
                             float x_mm,
                             float y_mm,
                             float theta_rad,
                             bool update_theta);

/**
 * @brief Aplica uma translação pura `(dx_mm, dy_mm)` sobre `x[0]` e `x[1]` (ex.: quiralidade L/R).
 */
void kin_fusion_apply_offset(kin_fusion_ctx_t *ctx, float dx_mm, float dy_mm);

/**
 * @brief Executa uma atualização escalar EKF na forma de Joseph:
 *        `P = (I - K h^T) P (I - K h^T)^T + K R K^T`, preservando simetria e positividade.
 * @param[in,out] ctx   Contexto EKF.
 * @param[in]     innov Inovação escalar `(z - h^T x)`.
 * @param[in]     h     Vetor de medição linearizado `h` (6 elementos).
 * @param[in]     R     Variância da medição escalar (`> 0`).
 */
void kin_fusion_update_scalar_joseph(kin_fusion_ctx_t *ctx, float innov, const float h[6], float R);

/**
 * @brief Executa um passo completo do núcleo de fusão cinemática:
 *        buraco (`a_body_z`) -> derivada encoder (`a_enc_x`) -> ZUPT oportunístico ->
 *        colisão/patinagem (`a_imu - a_enc`) -> predição híbrida EKF -> fusão giro/encoder/modelo.
 * @param[in,out] ctx Contexto persistente.
 * @param[in]     in  Entradas sensoriais do ciclo.
 * @param[out]    out Diagnósticos e flags produzidos (pode ser `NULL`).
 */
void kin_fusion_step(kin_fusion_ctx_t *ctx, const kin_fusion_in_t *in, kin_fusion_out_t *out);

#ifdef __cplusplus
}
#endif
