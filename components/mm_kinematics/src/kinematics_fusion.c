/**
 * @file kinematics_fusion.c
 * @brief Implementação do núcleo puro de fusão cinemática EKF 6-DOF, detecção física
 *        de colisão/patinagem/buraco e ZUPT oportunístico para o robô MicroRato.
 */

#include "kinematics_fusion.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "robot_params.h"

/* ============================================================================
 * Constantes Matemáticas e Sintonização dos Detectores / EKF
 * ========================================================================== */

#define KF_PI_F                     3.14159265f
#define KF_TWO_PI_F                 6.28318530f

/* Frequências de corte causais dos filtros longitudinais usados na comparação a_imu vs a_enc */
#define KF_ENC_VEL_LPF_HZ           25.0f
#define KF_ACC_CMP_LPF_HZ           20.0f
#define KF_SLIP_PERSIST_MS          12.0f

/* Variâncias de medição consistentes com `robot_params.h` (N20 100:1 / 2800 CPR) */
#define KF_R_V_ENC_BASE             (16.0f * 16.0f)
#define KF_R_W_ENC_NO_IMU           (0.03f * 0.03f)
#define KF_R_W_ENC_COUPLED_IMU      (0.35f * 0.35f) /* Conservadora: impede encoder ruim de puxar IMU */
#define KF_R_V_MODEL_FALLBACK       (45.0f * 45.0f)
#define KF_R_W_MODEL_FALLBACK       (0.28f * 0.28f)
#define KF_R_GYRO_Z                 (0.010f * 0.010f)
#define KF_R_ZUPT_V                 1.0f
#define KF_R_ZUPT_W                 1.0e-4f
#define KF_R_ZUPT_BWZ               (0.020f * 0.020f)
#define KF_SLIP_INFLATE_FACTOR      25.0f

/* ============================================================================
 * Helpers Numéricos Internos
 * ========================================================================== */

static inline float prv_clampf(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static inline float prv_wrap_pi(float a)
{
    while (a > KF_PI_F) {
        a -= KF_TWO_PI_F;
    }
    while (a < -KF_PI_F) {
        a += KF_TWO_PI_F;
    }
    return a;
}

/** @brief Coeficiente exato de filtro passa-baixa IIR de 1ª ordem sem risco de divisão por zero. */
static inline float prv_lpf_alpha(float fc_hz, float dt_s)
{
    const float w_dt = KF_TWO_PI_F * fc_hz * dt_s;
    return prv_clampf(w_dt / (1.0f + w_dt), 0.0f, 1.0f);
}

/**
 * @brief Propaga apenas velocidade linear, guinada, ângulo e matriz de covariância `P` via RK2.
 * @note  O chamador decide na sequência se `(x, y)` usa ancoragem odômica limpa, integração
 *        cinemática (slip/modelo) ou congelamento (ZUPT/colisão).
 */
static void prv_ekf_predict_rk2(kin_fusion_ctx_t *ctx,
                                float dt,
                                float a_x_mm_s2,
                                float accel_noise_scale)
{
    const float th = ctx->x[2];
    const float v = ctx->x[3];
    const float w = ctx->x[4];

    const float th_mid = th + (0.5f * dt * w);
    const float v_mid = v + (0.5f * dt * a_x_mm_s2);
    const float c_mid = cosf(th_mid);
    const float s_mid = sinf(th_mid);

    ctx->x[0] += dt * v_mid * c_mid;
    ctx->x[1] += dt * v_mid * s_mid;
    ctx->x[2] = prv_wrap_pi(th + (dt * w));
    ctx->x[3] = v + (dt * a_x_mm_s2);

    const float F[6][6] = {
        {1.0f, 0.0f, -dt * v_mid * s_mid, dt * c_mid, -0.5f * dt * dt * v_mid * s_mid, 0.0f},
        {0.0f, 1.0f,  dt * v_mid * c_mid, dt * s_mid,  0.5f * dt * dt * v_mid * c_mid, 0.0f},
        {0.0f, 0.0f,  1.0f,               0.0f,        dt,                               0.0f},
        {0.0f, 0.0f,  0.0f,               1.0f,        0.0f,                             0.0f},
        {0.0f, 0.0f,  0.0f,               0.0f,        1.0f,                             0.0f},
        {0.0f, 0.0f,  0.0f,               0.0f,        0.0f,                             1.0f},
    };

    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            float acc = 0.0f;
            for (int k = 0; k < 6; k++) {
                acc += F[i][k] * ctx->P[k][j];
            }
            ctx->FP[i][j] = acc;
        }
    }

    const float a_scale = prv_clampf(accel_noise_scale, 1.0f, 30.0f);
    const float q_diag[6] = {
        0.02f * dt,
        0.02f * dt,
        1e-5f * dt,
        2.0e5f * dt * dt * a_scale,
        9000.0f * dt * dt,
        2e-7f * dt /* Deriva extremamente contida para preservar referência angular */
    };

    for (int i = 0; i < 6; i++) {
        for (int j = i; j < 6; j++) {
            float acc = 0.0f;
            for (int k = 0; k < 6; k++) {
                acc += ctx->FP[i][k] * F[j][k];
            }
            if (i == j) {
                acc += q_diag[i];
            }
            ctx->P[i][j] = acc;
            ctx->P[j][i] = acc;
        }
    }
}

/* ============================================================================
 * API Pública do Núcleo de Fusão Cinemática
 * ========================================================================== */

void kin_fusion_init(kin_fusion_ctx_t *ctx, float x_mm, float y_mm, float theta_rad)
{
    if (ctx == NULL) {
        return;
    }

    memset(ctx, 0, sizeof(*ctx));
    ctx->x[0] = x_mm;
    ctx->x[1] = y_mm;
    ctx->x[2] = prv_wrap_pi(theta_rad);

    ctx->P[0][0] = 20.0f;
    ctx->P[1][1] = 20.0f;
    ctx->P[2][2] = 0.015f;
    ctx->P[3][3] = 80.0f;
    ctx->P[4][4] = 0.20f;
    ctx->P[5][5] = 0.0008f;
}

void kin_fusion_correct_pose(kin_fusion_ctx_t *ctx,
                             float x_mm,
                             float y_mm,
                             float theta_rad,
                             bool update_theta)
{
    if (ctx == NULL) {
        return;
    }

    /* Atualiza pose corrigida sem zerar covariância cruzada nem os biases aprendidos da IMU */
    ctx->x[0] = x_mm;
    ctx->x[1] = y_mm;
    if (update_theta) {
        ctx->x[2] = prv_wrap_pi(theta_rad);
    }

    /* Zera apenas covariâncias espaciais cruzadas e injeta incerteza realista pós-relocalização */
    for (int j = 0; j < 6; j++) {
        ctx->P[0][j] = 0.0f;
        ctx->P[j][0] = 0.0f;
        ctx->P[1][j] = 0.0f;
        ctx->P[j][1] = 0.0f;
        if (update_theta) {
            ctx->P[2][j] = 0.0f;
            ctx->P[j][2] = 0.0f;
        }
    }
    ctx->P[0][0] = 25.0f;
    ctx->P[1][1] = 25.0f;
    if (update_theta) {
        ctx->P[2][2] = 0.02f;
    }

    /* Limpa flags transitórias de colisão após relocalização para evitar falso re-disparo imediato */
    ctx->collision_ms = 0.0f;
    ctx->collision_active = false;
    ctx->v_imu_short_mm_s = ctx->x[3];
}

void kin_fusion_apply_offset(kin_fusion_ctx_t *ctx, float dx_mm, float dy_mm)
{
    if (ctx == NULL) {
        return;
    }
    ctx->x[0] += dx_mm;
    ctx->x[1] += dy_mm;
}

static void prv_update_scalar_joseph_freeze(kin_fusion_ctx_t *ctx,
                                            float innov,
                                            const float h[6],
                                            float R,
                                            bool freeze_bwz)
{
    if ((ctx == NULL) || (h == NULL) || !isfinite(innov) || !isfinite(R) || (R <= 1e-9f)) {
        return;
    }

    float ph[6];
    float S = R;
    for (int i = 0; i < 6; i++) {
        float acc = 0.0f;
        for (int j = 0; j < 6; j++) {
            acc += ctx->P[i][j] * h[j];
        }
        ph[i] = acc;
        S += h[i] * acc;
    }

    if (!isfinite(S) || (S <= 1e-9f)) {
        return;
    }

    float k_gain[6];
    const float inv_S = 1.0f / S;
    for (int i = 0; i < 6; i++) {
        k_gain[i] = ph[i] * inv_S;
    }
    if (freeze_bwz) {
        /* A forma de Joseph permanece válida e PSD para ganho K restrito:
         * zera K[5] antes da atualização de x e da matriz A = (I - K h^T) para
         * impedir que covariância cruzada P[4][5]/P[3][5] corrompa b_wz. */
        k_gain[5] = 0.0f;
    }
    for (int i = 0; i < 6; i++) {
        ctx->x[i] += k_gain[i] * innov;
    }
    ctx->x[2] = prv_wrap_pi(ctx->x[2]);
    /* Regra inviolável de preservação angular: mantém b_wz em caixa física fechada */
    ctx->x[5] = prv_clampf(ctx->x[5], -IMU_BIAS_WZ_MAX_ABS_RAD_S, IMU_BIAS_WZ_MAX_ABS_RAD_S);

    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            ctx->A[i][j] = ((i == j) ? 1.0f : 0.0f) - (k_gain[i] * h[j]);
        }
    }

    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            float acc = 0.0f;
            for (int c = 0; c < 6; c++) {
                acc += ctx->A[i][c] * ctx->P[c][j];
            }
            ctx->AP[i][j] = acc;
        }
    }

    for (int i = 0; i < 6; i++) {
        for (int j = i; j < 6; j++) {
            float acc = k_gain[i] * R * k_gain[j];
            for (int c = 0; c < 6; c++) {
                acc += ctx->AP[i][c] * ctx->A[j][c];
            }
            if ((i == j) && (acc < 1e-7f)) {
                acc = 1e-7f;
            }
            ctx->P[i][j] = acc;
            ctx->P[j][i] = acc;
        }
    }
}

void kin_fusion_update_scalar_joseph(kin_fusion_ctx_t *ctx, float innov, const float h[6], float R)
{
    prv_update_scalar_joseph_freeze(ctx, innov, h, R, false);
}

void kin_fusion_step(kin_fusion_ctx_t *ctx, const kin_fusion_in_t *in, kin_fusion_out_t *out)
{
    if ((ctx == NULL) || (in == NULL)) {
        return;
    }

    const float dt = prv_clampf(in->dt_s, 0.0005f, 0.020f);
    const float dt_ms = dt * 1000.0f;

    /* ------------------------------------------------------------------------
     * 1. Detector de Buraco / Desnível Vertical (eixo Z sem gravidade)
     * ---------------------------------------------------------------------- */
    if (in->has_imu && isfinite(in->a_body_z_m_s2) &&
        (fabsf(in->a_body_z_m_s2) > BUMP_ACC_Z_THRESH_M_S2)) {
        ctx->bump_hold_ms = (float)BUMP_HOLD_MS;
    } else if (ctx->bump_hold_ms > 0.0f) {
        ctx->bump_hold_ms = fmaxf(0.0f, ctx->bump_hold_ms - dt_ms);
    }
    const bool bump_detected = (ctx->bump_hold_ms > 0.0f);

    /* ------------------------------------------------------------------------
     * 2. Aceleração IMU compensada de bias vs Derivada Causal dos Encoders
     * ---------------------------------------------------------------------- */
    const float a_imu_raw = (in->has_imu && isfinite(in->a_cm_x_m_s2)) ? in->a_cm_x_m_s2 : 0.0f;
    const float a_imu_x_corr = in->has_imu ? (a_imu_raw - ctx->accel_bias_x_m_s2) : 0.0f;
    const float alpha_imu = prv_lpf_alpha(KF_ACC_CMP_LPF_HZ, dt);
    ctx->a_imu_x_lpf_m_s2 += alpha_imu * (a_imu_x_corr - ctx->a_imu_x_lpf_m_s2);

    if (in->has_any_enc && in->enc_vel_valid && isfinite(in->v_enc_mm_s)) {
        const float dt_v = prv_clampf(in->enc_vel_dt_s, 0.0005f, 0.050f);
        if (!ctx->enc_lpf_init) {
            ctx->v_enc_lpf_mm_s = in->v_enc_mm_s;
            ctx->a_enc_x_lpf_m_s2 = 0.0f;
            if (!in->static_state) {
                ctx->v_imu_short_mm_s = in->v_enc_mm_s;
            }
            ctx->enc_lpf_init = true;
        } else {
            const float alpha_v = prv_lpf_alpha(KF_ENC_VEL_LPF_HZ, dt_v);
            const float v_new = ctx->v_enc_lpf_mm_s + alpha_v * (in->v_enc_mm_s - ctx->v_enc_lpf_mm_s);
            const float a_enc_raw_m_s2 = prv_clampf(((v_new - ctx->v_enc_lpf_mm_s) / dt_v) * 0.001f,
                                                    -30.0f, 30.0f);
            ctx->v_enc_lpf_mm_s = v_new;

            const float alpha_a = prv_lpf_alpha(KF_ACC_CMP_LPF_HZ, dt_v);
            ctx->a_enc_x_lpf_m_s2 += alpha_a * (a_enc_raw_m_s2 - ctx->a_enc_x_lpf_m_s2);
        }
    } else if (!in->has_any_enc) {
        ctx->v_enc_lpf_mm_s = 0.0f;
        ctx->a_enc_x_lpf_m_s2 = 0.0f;
        ctx->enc_lpf_init = false;
    }

    const float acc_res = (in->has_imu && in->has_any_enc)
                              ? (ctx->a_imu_x_lpf_m_s2 - ctx->a_enc_x_lpf_m_s2)
                              : 0.0f;

    /* ------------------------------------------------------------------------
     * 3. Detector de ZUPT Oportunístico (Repouso em Paradas Curtas ou Ociosas)
     * ---------------------------------------------------------------------- */
    const bool wheels_still = (!in->has_any_enc && in->motors_idle) ||
                              (in->has_any_enc && (in->delta_ticks_abs == 0U) &&
                               (!in->enc_vel_valid || (fabsf(in->v_enc_mm_s) < ZUPT_VEL_THRESH_MM_S)) &&
                               (fabsf(ctx->v_enc_lpf_mm_s) < (ZUPT_VEL_THRESH_MM_S + 4.0f)));
    const bool imu_still = !in->has_imu ||
                           ((fabsf(in->w_body_z_rad_s - ctx->x[5]) < ZUPT_GYRO_THRESH_RAD_S) &&
                            (fabsf(a_imu_x_corr) < ZUPT_ACC_THRESH_M_S2) &&
                            (fabsf(in->a_cm_y_m_s2) < ZUPT_ACC_THRESH_M_S2) &&
                            (fabsf(in->a_body_z_m_s2) < (ZUPT_ACC_THRESH_M_S2 + 0.25f)) &&
                            (in->vib_level < 0.20f));

    if (in->static_state && wheels_still) {
        ctx->zupt_ms = (float)ZUPT_HOLD_MS;
    } else if (wheels_still && imu_still && (!in->has_any_enc || (fabsf(in->u_avg_cmd) < 0.12f))) {
        ctx->zupt_ms = fminf((float)ZUPT_HOLD_MS + 50.0f, ctx->zupt_ms + dt_ms);
    } else {
        ctx->zupt_ms = 0.0f;
    }
    const bool zupt_active = (ctx->zupt_ms >= (float)ZUPT_HOLD_MS);

    /* ------------------------------------------------------------------------
     * 4. Integrador Inercial de Curto Prazo (anti-drift, tau = 0,35 s)
     * ---------------------------------------------------------------------- */
    if (zupt_active) {
        ctx->v_imu_short_mm_s = 0.0f;
        ctx->a_enc_x_lpf_m_s2 = 0.0f;
        ctx->v_enc_lpf_mm_s = 0.0f;
    } else if (in->has_imu) {
        ctx->v_imu_short_mm_s += a_imu_x_corr * 1000.0f * dt;
        /* Durante cruzeiro limpo, ancora rapidamente em x[3] (tau = 50 ms). Quando surge
         * qualquer desaceleração ou divergência física significativa, congela o acoplamento
         * para preservar a integral inercial pura de curto prazo do impacto/patinagem. */
        const bool calm_cruise = !ctx->slip_active && !ctx->collision_active &&
                                 (fabsf(acc_res) < 1.8f) && (fabsf(a_imu_x_corr) < 2.5f);
        if (calm_cruise) {
            ctx->v_imu_short_mm_s += (dt / 0.05f) * (ctx->x[3] - ctx->v_imu_short_mm_s);
        }
    } else {
        ctx->v_imu_short_mm_s = ctx->x[3];
    }

    /* ------------------------------------------------------------------------
     * 5. Discriminadores Físicos: Colisão vs Patinagem
     * ---------------------------------------------------------------------- */
    bool collision_now = false;
    bool slip_now = false;

    if (!zupt_active && !in->is_recovery_back) {
        const float v_mag = fmaxf(fabsf(ctx->x[3]), fabsf(ctx->v_enc_lpf_mm_s));

        /* Impacto frontal: desaceleração violenta na IMU sem freio proporcional ou divergindo dos encoders */
        const bool frontal_impact = in->has_imu &&
                                    (a_imu_x_corr < -COLLISION_ACC_PEAK_M_S2) &&
                                    (v_mag > 60.0f) &&
                                    ((acc_res < -3.0f) || (in->u_avg_cmd > -0.25f));
        const bool severe_impact = in->has_imu && (a_imu_x_corr < -8.0f) && (v_mag > 80.0f);

        /* Rodas patinando contra parede ("empurrando obstáculo"): PWM positivo +
         * encoder girando sem avanço inercial real (robô bloqueado com |v_imu| < 55 mm/s,
         * sob desaceleração inercial negativa ou com parede frontal próxima). Isso evita
         * falsos positivos durante patinagem pura em reta aberta. */
        const bool wall_blocked_or_dec = (fabsf(ctx->v_imu_short_mm_s) < 55.0f) ||
                                         (ctx->a_imu_x_lpf_m_s2 < -1.2f) ||
                                         in->front_wall_close;
        const bool wheelspin_wall = in->has_imu && in->has_any_enc &&
                                    (in->u_avg_cmd > 0.28f) &&
                                    (ctx->v_enc_lpf_mm_s > 60.0f) &&
                                    wall_blocked_or_dec &&
                                    (((acc_res < -COLLISION_ACC_DIFF_THRESH_M_S2) && (ctx->a_imu_x_lpf_m_s2 <= 0.40f)) ||
                                     (in->front_wall_close &&
                                      ((ctx->v_enc_lpf_mm_s - ctx->v_imu_short_mm_s) > COLLISION_DV_IMPULSE_MM_S)));

        /* Impacto lateral fora de pivô/curva acentuada */
        const float centripetal_pred_m_s2 = fabsf(ctx->x[3] * ctx->x[4] * 1e-3f);
        const bool lateral_impact = in->has_imu && !in->turn_gating &&
                                    (fabsf(in->a_cm_y_m_s2) > COLLISION_ACC_LAT_PEAK_M_S2) &&
                                    (centripetal_pred_m_s2 < 1.5f);

        if (severe_impact || (!bump_detected && (frontal_impact || wheelspin_wall || lateral_impact))) {
            ctx->collision_ms = fminf(500.0f, ctx->collision_ms + dt_ms);
        } else {
            ctx->collision_ms = fmaxf(0.0f, ctx->collision_ms - (2.0f * dt_ms));
        }

        const float req_coll_ms = severe_impact ? 6.0f : (float)COLLISION_PERSIST_MS;
        collision_now = (ctx->collision_ms >= req_coll_ms);

        /* Patinagem longitudinal (resíduo a_imu - a_enc ou v_enc - v_ekf) ou diferencial (w_enc vs w_gyro) */
        const bool long_slip = in->has_imu && in->has_any_enc && !bump_detected &&
                               ((fabsf(acc_res) > ACC_SLIP_DIFF_THRESH_M_S2) ||
                                (fabsf(ctx->v_enc_lpf_mm_s - ctx->x[3]) > SLIP_RESIDUAL_THRESH_MM_S));
        const bool diff_slip = in->has_imu && in->has_enc_l && in->has_enc_r &&
                               (fabsf(in->w_enc_rad_s - (in->w_body_z_rad_s - ctx->x[5])) >
                                OMEGA_SLIP_DIFF_THRESH_RAD_S);

        if (long_slip || diff_slip) {
            ctx->slip_ms = fminf(500.0f, ctx->slip_ms + dt_ms);
        } else {
            ctx->slip_ms = fmaxf(0.0f, ctx->slip_ms - (2.0f * dt_ms));
        }
        slip_now = (ctx->slip_ms >= KF_SLIP_PERSIST_MS);
    } else {
        ctx->collision_ms = 0.0f;
        ctx->slip_ms = 0.0f;
    }

    ctx->collision_active = collision_now;
    ctx->slip_active = slip_now;

    /* ------------------------------------------------------------------------
     * 6. Predição EKF RK2 Híbrida (Âncora Odômica Limpa vs Contingência Inercial)
     * ---------------------------------------------------------------------- */
    const float x_prev = ctx->x[0];
    const float y_prev = ctx->x[1];
    const float th_prev = ctx->x[2];
    const float w_prev = ctx->x[4];

    const float a_pred_mm_s2 = (zupt_active || !in->has_imu) ? 0.0f : (a_imu_x_corr * 1000.0f);
    prv_ekf_predict_rk2(ctx, dt, a_pred_mm_s2, in->r_accel_scale);

    if (zupt_active) {
        /* Em repouso confirmado: zera integral de posição (nenhum drift por bias residual) */
        ctx->x[0] = x_prev;
        ctx->x[1] = y_prev;

        const float h_zv[6] = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f};
        const float h_zw[6] = {0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f};
        kin_fusion_update_scalar_joseph(ctx, 0.0f - ctx->x[3], h_zv, KF_R_ZUPT_V);
        kin_fusion_update_scalar_joseph(ctx, 0.0f - ctx->x[4], h_zw, KF_R_ZUPT_W);

        if (in->has_imu && !bump_detected && (in->vib_level < 0.18f) && (in->delta_ticks_abs == 0U)) {
            /* Refina bias longitudinal e angular com o robô comprovadamente imóvel */
            ctx->accel_bias_x_m_s2 = prv_clampf(
                ctx->accel_bias_x_m_s2 + 0.020f * (a_imu_raw - ctx->accel_bias_x_m_s2),
                -IMU_BIAS_AX_MAX_ABS_M_S2, IMU_BIAS_AX_MAX_ABS_M_S2);
            const float h_bwz[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
            kin_fusion_update_scalar_joseph(ctx, in->w_body_z_rad_s - ctx->x[5], h_bwz, KF_R_ZUPT_BWZ);
        }
    } else if (collision_now) {
        /* Em colisão contra parede: bloqueia penetração sintética em (x, y) por patinagem de roda */
        ctx->x[0] = x_prev;
        ctx->x[1] = y_prev;
    } else if (in->has_any_enc && !slip_now) {
        /* Tração limpa: ancora posição (X, Y) diretamente no incremento odômico das rodas N20
         * projetado pelo rumo médio do giroscópio 3D, eliminando dupla integração ruidosa. */
        const float th_mid = th_prev + (0.5f * dt * w_prev);
        const float ds = in->enc_step_valid ? in->ds_enc_step_mm : 0.0f;
        ctx->x[0] = x_prev + (ds * cosf(th_mid));
        ctx->x[1] = y_prev + (ds * sinf(th_mid));

        if (in->has_imu && !bump_detected && !in->turn_gating && in->enc_vel_valid &&
            (fabsf(ctx->a_enc_x_lpf_m_s2) < 0.40f) && (fabsf(ctx->v_enc_lpf_mm_s) > 40.0f)) {
            /* Correção ultra-lenta de bias/inclinação de piso usando derivada dos encoders */
            const float diff_bax = (a_imu_raw - ctx->a_enc_x_lpf_m_s2) - ctx->accel_bias_x_m_s2;
            ctx->accel_bias_x_m_s2 = prv_clampf(ctx->accel_bias_x_m_s2 + (0.0015f * diff_bax),
                                                -IMU_BIAS_AX_MAX_ABS_M_S2, IMU_BIAS_AX_MAX_ABS_M_S2);
        }
    }
    /* Caso contrário (`slip_now` ou `!has_any_enc`): preserva propagação inercial / modelo via RK2. */

    /* ------------------------------------------------------------------------
     * 7. Atualização do Giroscópio Z (Proteção Estrita Contra Buracos e Curvas)
     * ---------------------------------------------------------------------- */
    const bool freeze_bwz_now =
        in->bias_freeze || in->turn_gating || bump_detected || slip_now || collision_now;

    if (in->has_imu && in->imu_fresh) {
        /* Em buraco, limita a inflação de R_gyro em 4x para a IMU continuar dominando theta */
        const float r_scale_eff = bump_detected
                                      ? fminf(prv_clampf(in->r_gyro_scale, 1.0f, 20.0f), 4.0f)
                                      : prv_clampf(in->r_gyro_scale, 1.0f, 20.0f);
        const float r_gyro = KF_R_GYRO_Z * r_scale_eff;

        if (freeze_bwz_now) {
            /* Congela estritamente b_wz (K[5] == 0): corrige apenas omega, jamais
             * vaza covariância cruzada para a referência angular */
            const float h_gyro_frozen[6] = {0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f};
            const float z_w = in->w_body_z_rad_s - ctx->x[5];
            prv_update_scalar_joseph_freeze(ctx, z_w - ctx->x[4], h_gyro_frozen, r_gyro, true);
        } else {
            const float h_gyro[6] = {0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f};
            prv_update_scalar_joseph_freeze(ctx, in->w_body_z_rad_s - (ctx->x[4] + ctx->x[5]),
                                            h_gyro, r_gyro, false);
        }
    }

    /* ------------------------------------------------------------------------
     * 8. Atualização de Velocidade dos Encoders ou Fallback do Modelo N20 100:1
     * ---------------------------------------------------------------------- */
    if (in->has_any_enc && in->enc_vel_valid) {
        const bool enc_untrusted = slip_now || collision_now;
        const float r_mult = (enc_untrusted ? KF_SLIP_INFLATE_FACTOR : 1.0f) *
                             (1.0f + (4.0f * in->vib_level));
        const float h_v[6] = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f};
        prv_update_scalar_joseph_freeze(ctx, in->v_enc_mm_s - ctx->x[3], h_v,
                                        KF_R_V_ENC_BASE * r_mult, freeze_bwz_now);

        if (in->has_enc_l && in->has_enc_r) {
            const float h_w[6] = {0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f};
            if (!in->has_imu) {
                /* Sem IMU: odometria diferencial assume papel primário de guinada */
                prv_update_scalar_joseph_freeze(ctx, in->w_enc_rad_s - ctx->x[4], h_w,
                                                KF_R_W_ENC_NO_IMU, freeze_bwz_now);
            } else if (!bump_detected && !enc_untrusted && !in->turn_gating && (in->vib_level < 0.25f)) {
                /* Com IMU ativa em piso limpo: acoplamento muito suave, jamais corrige durante buracos */
                prv_update_scalar_joseph_freeze(ctx, in->w_enc_rad_s - ctx->x[4], h_w,
                                                KF_R_W_ENC_COUPLED_IMU * (1.0f + (4.0f * in->vib_level)),
                                                freeze_bwz_now);
            }
        }
    } else if (!in->has_any_enc && in->has_model_fallback) {
        /* Degradação graciosa sem encoders: funde modelo motor RLS N20 100:1 */
        const float h_v[6] = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f};
        kin_fusion_update_scalar_joseph(ctx, in->v_model_mm_s - ctx->x[3], h_v,
                                        in->has_imu ? (KF_R_V_MODEL_FALLBACK * 2.0f)
                                                    : KF_R_V_MODEL_FALLBACK);
        if (!in->has_imu) {
            const float h_w[6] = {0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f};
            kin_fusion_update_scalar_joseph(ctx, in->w_model_rad_s - ctx->x[4], h_w,
                                            KF_R_W_MODEL_FALLBACK);
        }
    }

    if (out != NULL) {
        out->a_enc_x_m_s2 = ctx->a_enc_x_lpf_m_s2;
        out->acc_residual_m_s2 = acc_res;
        out->accel_bias_x_m_s2 = ctx->accel_bias_x_m_s2;
        out->slip_detected = slip_now;
        out->collision_detected = collision_now;
        out->bump_detected = bump_detected;
        out->zupt_active = zupt_active;
    }
}
