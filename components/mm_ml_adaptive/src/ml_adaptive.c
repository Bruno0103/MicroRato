/**
 * @file ml_adaptive.c
 * @brief Implementação do aprendizado adaptativo online (RLS 3x3, Fuzzy-PID 9 regras,
 *        estimador de atrito `mu_floor` e adaptação lenta de escala IR) em C17.
 */

#include "ml_adaptive.h"

#include <math.h>
#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

#include "robot_params.h"
#include "topic_types.h"

static const char *TAG = "mm_ml_adapt";

/* ============================================================================
 * Limites Seguros em Caixa Fechada e Constantes de Adaptação
 * ========================================================================== */

/* Limites e calibração inicial do RLS para motores N20 7,2–8,4 V 150 RPM (100:1 + Ø66,5 mm) */
#define ML_RLS_KS_INIT          0.090f
#define ML_RLS_KS_MIN           0.015f
#define ML_RLS_KS_MAX           0.400f

#define ML_RLS_KV_MIN           0.00040f
#define ML_RLS_KV_MAX           0.00650f

#define ML_RLS_KA_INIT          0.000250f
#define ML_RLS_KA_MIN           0.000000f
#define ML_RLS_KA_MAX           0.002000f

#define ML_RLS_V_GATE_MM_S      30.0f
#define ML_RLS_PWM_SAT_MAX      (MOTOR_PWM_MAX_DUTY - 0.03f)
#define ML_RLS_PWM_DEAD_MIN     0.03f

#define ML_MU_MIN               0.35f
#define ML_MU_MAX               1.15f
#define ML_IR_ADAPT_ETA         0.002f
#define ML_IR_SCALE_MIN         0.85f
#define ML_IR_SCALE_MAX         1.15f

/* ============================================================================
 * Estado Interno em BSS Protegido por Spinlock
 * ========================================================================== */

typedef struct {
    float theta[3];     /**< [Ks, Kv, Ka] */
    float P[3][3];      /**< Covariância RLS 3x3 */
    float v_prev;       /**< Velocidade anterior (mm/s) */
    float a_lpf;        /**< Aceleração filtrada a 20 Hz (mm/s²) */
    uint32_t updates;   /**< Contador de atualizações RLS */
} rls_motor_ctx_t;

typedef struct {
    rls_motor_ctx_t motors[ML_MOTOR_COUNT];
    float mu_floor;
    uint32_t sustained_lat_cnt;
    float ir_scale[IR_CH_COUNT];
    bool initialized;
} ml_ctx_t;

static ml_ctx_t s_ml;
static portMUX_TYPE s_ml_mux = portMUX_INITIALIZER_UNLOCKED;

/* ============================================================================
 * Helpers Matemáticos Locais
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

/** @brief Função de pertinência triangular `tri(x; a, b, c)` com suporte à saturação nas bordas. */
static float prv_tri(float x, float a, float b, float c)
{
    if (x <= a) {
        return (a == b) ? 1.0f : 0.0f;
    }
    if (x >= c) {
        return (b == c) ? 1.0f : 0.0f;
    }
    if (x < b) {
        return (x - a) / fmaxf(b - a, 1e-6f);
    }
    if (x > b) {
        return (c - x) / fmaxf(c - b, 1e-6f);
    }
    return 1.0f;
}

static void prv_rls_init_motor(rls_motor_ctx_t *m)
{
    memset(m, 0, sizeof(*m));
    m->theta[0] = ML_RLS_KS_INIT;
    m->theta[1] = RLS_KV_INIT;
    m->theta[2] = ML_RLS_KA_INIT;

    m->P[0][0] = 0.010f;
    m->P[1][1] = 2e-6f;
    m->P[2][2] = 5e-8f;
}

/**
 * @brief Atualiza filtro RLS 3x3 com fator de esquecimento `lambda = 0,995` para um motor.
 */
static void prv_rls_step(rls_motor_ctx_t *m, float v_mm_s, float u_applied,
                         bool slip_detected, float dt_s)
{
    const float alpha_a = (2.0f * 3.14159265f * 20.0f * dt_s)
                        / (1.0f + 2.0f * 3.14159265f * 20.0f * dt_s);
    float a_raw = (v_mm_s - m->v_prev) / fmaxf(dt_s, 0.002f);
    m->v_prev = v_mm_s;
    m->a_lpf += alpha_a * (a_raw - m->a_lpf);

    /* Gate rigoroso: |v| > 30 mm/s, sem escorregamento e dentro da região linear do PWM */
    if (slip_detected ||
        (fabsf(v_mm_s) <= ML_RLS_V_GATE_MM_S) ||
        (fabsf(u_applied) >= ML_RLS_PWM_SAT_MAX) ||
        (fabsf(u_applied) <= ML_RLS_PWM_DEAD_MIN)) {
        return;
    }

    const float phi[3] = {
        tanhf(v_mm_s / 30.0f),
        v_mm_s,
        prv_clampf(m->a_lpf, -8000.0f, 8000.0f),
    };

    /* p_phi = P * phi */
    float p_phi[3] = {0};
    float phi_p_phi = 0.0f;
    for (int i = 0; i < 3; i++) {
        float acc = 0.0f;
        for (int j = 0; j < 3; j++) {
            acc += m->P[i][j] * phi[j];
        }
        p_phi[i] = acc;
        phi_p_phi += phi[i] * acc;
    }

    const float lambda = RLS_LAMBDA_FORGET;
    const float denom = lambda + phi_p_phi;
    if (!isfinite(denom) || (denom <= 1e-9f)) {
        return;
    }

    const float inv_denom = 1.0f / denom;
    float k_gain[3];
    for (int i = 0; i < 3; i++) {
        k_gain[i] = p_phi[i] * inv_denom;
    }

    const float u_pred = m->theta[0] * phi[0] + m->theta[1] * phi[1] + m->theta[2] * phi[2];
    const float err = u_applied - u_pred;

    /* Atualiza parâmetros com restrição segura em caixa fechada */
    m->theta[0] = prv_clampf(m->theta[0] + k_gain[0] * err, ML_RLS_KS_MIN, ML_RLS_KS_MAX);
    m->theta[1] = prv_clampf(m->theta[1] + k_gain[1] * err, ML_RLS_KV_MIN, ML_RLS_KV_MAX);
    m->theta[2] = prv_clampf(m->theta[2] + k_gain[2] * err, ML_RLS_KA_MIN, ML_RLS_KA_MAX);

    /* Atualiza covariância P = (P - k * p_phi^T) / lambda com anti-windup de traço */
    const float inv_lambda = 1.0f / lambda;
    const float p_max[3] = {0.5f, 1e-2f, 1e-5f};
    const float p_min[3] = {1e-7f, 1e-10f, 1e-12f};

    for (int i = 0; i < 3; i++) {
        for (int j = i; j < 3; j++) {
            float pij = (m->P[i][j] - k_gain[i] * p_phi[j]) * inv_lambda;
            if (i == j) {
                pij = prv_clampf(pij, p_min[i], p_max[i]);
            }
            m->P[i][j] = pij;
            m->P[j][i] = pij;
        }
    }

    m->updates++;
}

/* ============================================================================
 * APIs Públicas
 * ========================================================================== */

esp_err_t ml_adaptive_init(float init_mu_floor)
{
    bool already = false;
    portENTER_CRITICAL(&s_ml_mux);
    already = s_ml.initialized;
    portEXIT_CRITICAL(&s_ml_mux);

    if (already) {
        return ESP_OK;
    }

    ml_adaptive_reset(init_mu_floor);
    ESP_LOGI(TAG, "Módulo adaptativo RLS + Fuzzy-PID inicializado (mu=%.2f)", s_ml.mu_floor);
    return ESP_OK;
}

void ml_adaptive_reset(float init_mu_floor)
{
    portENTER_CRITICAL(&s_ml_mux);
    prv_rls_init_motor(&s_ml.motors[ML_MOTOR_LEFT]);
    prv_rls_init_motor(&s_ml.motors[ML_MOTOR_RIGHT]);
    s_ml.mu_floor = prv_clampf((init_mu_floor > 0.1f) ? init_mu_floor : MU_FLOOR_DEFAULT,
                               ML_MU_MIN, ML_MU_MAX);
    s_ml.sustained_lat_cnt = 0U;
    for (uint32_t i = 0U; i < IR_CH_COUNT; i++) {
        s_ml.ir_scale[i] = 1.0f;
    }
    s_ml.initialized = true;
    portEXIT_CRITICAL(&s_ml_mux);
}

float ml_rls_predict_ff(ml_motor_side_t side, float v_ref_mm_s, float a_ref_mm_s2)
{
    if ((uint32_t)side >= (uint32_t)ML_MOTOR_COUNT) {
        return 0.0f;
    }

    float th[3];
    portENTER_CRITICAL(&s_ml_mux);
    if (!s_ml.initialized) {
        prv_rls_init_motor(&s_ml.motors[ML_MOTOR_LEFT]);
        prv_rls_init_motor(&s_ml.motors[ML_MOTOR_RIGHT]);
        s_ml.mu_floor = MU_FLOOR_DEFAULT;
        s_ml.ir_scale[0] = 1.0f;
        s_ml.ir_scale[1] = 1.0f;
        s_ml.ir_scale[2] = 1.0f;
        s_ml.initialized = true;
    }
    th[0] = s_ml.motors[side].theta[0];
    th[1] = s_ml.motors[side].theta[1];
    th[2] = s_ml.motors[side].theta[2];
    portEXIT_CRITICAL(&s_ml_mux);

    float u_ff = th[0] * tanhf(v_ref_mm_s / 30.0f)
               + th[1] * v_ref_mm_s
               + th[2] * prv_clampf(a_ref_mm_s2, -8000.0f, 8000.0f);
    return prv_clampf(u_ff, -ML_RLS_PWM_SAT_MAX, ML_RLS_PWM_SAT_MAX);
}

float ml_rls_predict_vel_mm_s(ml_motor_side_t side, float u_cmd)
{
    if (((uint32_t)side >= (uint32_t)ML_MOTOR_COUNT) || !isfinite(u_cmd)) {
        return 0.0f;
    }

    float th[2] = { ML_RLS_KS_INIT, RLS_KV_INIT };
    portENTER_CRITICAL(&s_ml_mux);
    if (s_ml.initialized) {
        th[0] = s_ml.motors[side].theta[0];
        th[1] = s_ml.motors[side].theta[1];
    }
    portEXIT_CRITICAL(&s_ml_mux);

    const float ks = fmaxf(th[0], 0.01f);
    const float kv = fmaxf(th[1], 0.0004f);
    const float abs_u = fabsf(u_cmd);
    if (abs_u <= (0.65f * ks)) {
        /* Dentro da banda de atrito estático: modelo prevê roda parada */
        return 0.0f;
    }

    const float sgn = (u_cmd >= 0.0f) ? 1.0f : -1.0f;
    float v = fmaxf((abs_u - ks) / kv, 5.0f);
    /* 3 iterações de Newton-Raphson em regime permanente: ks*tanh(v/30) + kv*v = |u| */
    for (int it = 0; it < 3; it++) {
        const float th_v = tanhf(v / 30.0f);
        const float sech2 = 1.0f - (th_v * th_v);
        const float f = (ks * th_v) + (kv * v) - abs_u;
        const float df = (ks / 30.0f) * sech2 + kv;
        if (df > 1e-6f) {
            v = prv_clampf(v - (f / df), 0.0f, MOTOR_NOLOAD_V_MM_S);
        }
    }
    return sgn * prv_clampf(v, 0.0f, MOTOR_NOLOAD_V_MM_S);
}

void ml_heading_vib_init(ml_heading_vib_filter_t *f)
{
    if (f == NULL) {
        return;
    }
    memset(f, 0, sizeof(*f));
    f->noise_baseline = 0.25f;
    f->gyro_noise_sigma = 0.015f;
    f->initialized = true;
}

void ml_heading_vib_reset(ml_heading_vib_filter_t *f)
{
    if (f == NULL) {
        return;
    }
    const float saved_base = f->initialized ? f->noise_baseline : 0.25f;
    const float saved_sig = f->initialized ? f->gyro_noise_sigma : 0.015f;
    memset(f, 0, sizeof(*f));
    f->noise_baseline = prv_clampf(saved_base, 0.05f, 3.0f);
    f->gyro_noise_sigma = prv_clampf(saved_sig, 0.004f, 0.15f);
    f->initialized = true;
}

/** @brief Mediana de 3 valores float para supressão instantânea de spikes sem atraso cumulativo. */
static float prv_med3f(float a, float b, float c)
{
    if (a > b) {
        const float t = a; a = b; b = t;
    }
    if (b > c) {
        const float t = b; b = c; c = t;
    }
    if (a > b) {
        const float t = a; a = b; b = t;
    }
    return b;
}

void ml_heading_vib_step(ml_heading_vib_filter_t *f,
                         const float a_body[3],
                         const float w_body[3],
                         float dt_s,
                         bool is_turning,
                         ml_heading_vib_out_t *out)
{
    if (out == NULL) {
        return;
    }

    const float wz_in = (w_body != NULL && isfinite(w_body[2])) ? w_body[2] : 0.0f;
    out->omega_ctrl_rad_s = wz_in;
    out->omega_ekf_rad_s = wz_in;
    out->vib_level = 0.0f;
    out->r_gyro_scale = 1.0f;
    out->r_accel_scale = 1.0f;
    out->kp_heading_scale = 1.0f;
    out->kd_heading_scale = 1.0f;
    out->bias_freeze = is_turning || (fabsf(wz_in) > 0.25f);

    if ((f == NULL) || (a_body == NULL) || (w_body == NULL)) {
        return;
    }
    if (!f->initialized) {
        ml_heading_vib_init(f);
    }

    const float dt = prv_clampf(dt_s, 0.0005f, 0.025f);

    /* 1. Estágio extrator de vibração de alta frequência (LPF cascata em 32 Hz) */
    const float wc_vib = 2.0f * 3.14159265f * 32.0f;
    const float alpha_v = (wc_vib * dt) / (1.0f + (wc_vib * dt));
    if (f->sample_idx == 0U) {
        for (int i = 0; i < 3; i++) {
            f->lpf_a[i] = isfinite(a_body[i]) ? a_body[i] : 0.0f;
            f->lpf2_a[i] = f->lpf_a[i];
            f->lpf_w[i] = isfinite(w_body[i]) ? w_body[i] : 0.0f;
            f->lpf2_w[i] = f->lpf_w[i];
        }
        f->ctrl_s1_wz = wz_in;
        f->ctrl_s2_wz = wz_in;
        f->wz_hist[0] = wz_in;
        f->wz_hist[1] = wz_in;
        f->wz_hist[2] = wz_in;
    } else {
        for (int i = 0; i < 3; i++) {
            const float ai = isfinite(a_body[i]) ? a_body[i] : 0.0f;
            const float wi = isfinite(w_body[i]) ? w_body[i] : 0.0f;
            f->lpf_a[i] += alpha_v * (ai - f->lpf_a[i]);
            f->lpf2_a[i] += alpha_v * (f->lpf_a[i] - f->lpf2_a[i]);
            f->lpf_w[i] += alpha_v * (wi - f->lpf_w[i]);
            f->lpf2_w[i] += alpha_v * (f->lpf_w[i] - f->lpf2_w[i]);
        }
    }

    /* Energia instantânea de tremor nos 6 eixos (resíduo além do movimento rígido lento) */
    const float ea = sqrtf(((a_body[0] - f->lpf2_a[0]) * (a_body[0] - f->lpf2_a[0])) +
                           ((a_body[1] - f->lpf2_a[1]) * (a_body[1] - f->lpf2_a[1])) +
                           ((a_body[2] - f->lpf2_a[2]) * (a_body[2] - f->lpf2_a[2])));
    const float ew = sqrtf(((w_body[0] - f->lpf2_w[0]) * (w_body[0] - f->lpf2_w[0])) +
                           ((w_body[1] - f->lpf2_w[1]) * (w_body[1] - f->lpf2_w[1])) +
                           ((w_body[2] - f->lpf2_w[2]) * (w_body[2] - f->lpf2_w[2])));

    const float inst_vib = (0.45f * ea) + (2.50f * ew);
    const float alpha_e = prv_clampf(dt / 0.025f, 0.01f, 0.40f);
    f->vib_energy_ema += alpha_e * (inst_vib - f->vib_energy_ema);

    const float dw_hf = fabsf(wz_in - f->lpf2_w[2]);
    if (!is_turning && (fabsf(wz_in) < 0.25f) && (f->vib_energy_ema < 2.2f)) {
        /* Aprendizado online LMS do piso basal de ruído quando o chassi está em regime calmo */
        f->noise_baseline = prv_clampf(f->noise_baseline + 0.002f * (f->vib_energy_ema - f->noise_baseline),
                                       0.05f, 1.50f);
        f->gyro_noise_sigma = prv_clampf(f->gyro_noise_sigma + 0.005f * (dw_hf - f->gyro_noise_sigma),
                                         0.004f, 0.12f);
    }

    /* 2. Mapeamento Fuzzy/Adaptativo de severidade de tremor [0, 1] */
    const float excess_vib = fmaxf(0.0f, f->vib_energy_ema - f->noise_baseline);
    const float vib_lvl = prv_clampf(excess_vib / 3.5f, 0.0f, 1.0f);

    /* 3. Filtragem do canal de controle PID com ganho DC EXATAMENTE unitário (H(0) = 1.0):
     * reduz a frequência de corte de 70 Hz (piso liso) até 18 Hz (tremor severo) via dois polos reais
     * em cascata parametrizados analiticamente sem descontinuidade de estado! */
    const float fc_ctrl = 70.0f - (52.0f * vib_lvl);
    const float wc_ctrl = 2.0f * 3.14159265f * fc_ctrl;
    const float alpha_c = (wc_ctrl * dt) / (1.0f + (wc_ctrl * dt));
    f->ctrl_s1_wz += alpha_c * (wz_in - f->ctrl_s1_wz);
    f->ctrl_s2_wz += alpha_c * (f->ctrl_s1_wz - f->ctrl_s2_wz);

    /* 4. Canal do EKF / referência angular com conservação integral em choques reais:
     * - Protege contra glitches elétricos isolados de 1 amostra (> 6 sigma) via
     *   Winsorization provisória (`spike_consec = 1`) retendo o excesso angular.
     * - Se o sinal permanecer no mesmo sentido além do LPF de base (`wz_in - lpf2_w`),
     *   trata-se de impacto físico real (buraco/colisão multi-amostra): restitui
     *   integralmente o excesso retido (`spike_suppressed_rad_s`) na amostra corrente
     *   (`spike_consec = 2`), mantendo erro integral zero sem perder a referência! */
    f->wz_hist[2] = f->wz_hist[1];
    f->wz_hist[1] = f->wz_hist[0];
    f->wz_hist[0] = wz_in;
    const float wz_med3 = prv_med3f(f->wz_hist[0], f->wz_hist[1], f->wz_hist[2]);
    const float spike_gate = fmaxf(0.90f, 6.0f * f->gyro_noise_sigma);
    const float diff_med = wz_in - wz_med3;
    const float diff_lpf = wz_in - f->lpf2_w[2];
    float wz_ekf = wz_in;

    if (is_turning || (fabsf(f->lpf2_w[2]) >= 1.5f)) {
        /* Em giro comandado ou rotação sustentada, restitui eventual resíduo e não recorta */
        wz_ekf += f->spike_suppressed_rad_s;
        f->spike_suppressed_rad_s = 0.0f;
        f->spike_consec = 0U;
    } else if (f->spike_consec == 0U) {
        if (fabsf(diff_med) > spike_gate) {
            /* 1a amostra suspeita: limita provisoriamente e armazena excesso para eventual choque real */
            const float wz_clamped = wz_med3 + copysignf(spike_gate, diff_med);
            f->spike_suppressed_rad_s = wz_in - wz_clamped;
            f->spike_consec = 1U;
            wz_ekf = wz_clamped;
        }
    } else if (f->spike_consec == 1U) {
        /* Avalia 2a amostra usando o LPF lento (não é enganado pelo platô da mediana de 3 pontos) */
        const bool same_sign = (diff_lpf * f->spike_suppressed_rad_s) > 0.0f;
        if (same_sign && (fabsf(diff_lpf) > (0.45f * spike_gate))) {
            /* Pulso físico multi-amostra confirmado (ex.: buraco/batida): conserva área angular total */
            wz_ekf = wz_in + f->spike_suppressed_rad_s;
            f->spike_suppressed_rad_s = 0.0f;
            f->spike_consec = 2U;
        } else if (fabsf(diff_med) > spike_gate) {
            /* Glitch alternado no sentido oposto: descarta anterior e retém o novo */
            const float wz_clamped = wz_med3 + copysignf(spike_gate, diff_med);
            f->spike_suppressed_rad_s = wz_in - wz_clamped;
            f->spike_consec = 1U;
            wz_ekf = wz_clamped;
        } else {
            /* Glitch elétrico isolado de 1 amostra: descarta excesso retido sem contaminar o EKF */
            f->spike_suppressed_rad_s = 0.0f;
            f->spike_consec = 0U;
        }
    } else {
        /* Choque multi-amostra ativo (`spike_consec >= 2`): passa integralmente até retornar à calma */
        if (fabsf(diff_lpf) <= (0.45f * spike_gate)) {
            f->spike_consec = 0U;
        }
        f->spike_suppressed_rad_s = 0.0f;
    }

    f->sample_idx++;

    out->omega_ctrl_rad_s = f->ctrl_s2_wz;
    out->omega_ekf_rad_s = wz_ekf;
    out->vib_level = vib_lvl;
    out->r_gyro_scale = 1.0f + (18.0f * vib_lvl * vib_lvl);
    out->r_accel_scale = 1.0f + (28.0f * vib_lvl);
    out->kp_heading_scale = 1.0f - (0.35f * vib_lvl);
    out->kd_heading_scale = 1.0f - (0.55f * vib_lvl);
    /* Regra inviolável de preservação de referência: congela b_wz sob tremor, choque OU curva */
    out->bias_freeze = is_turning || (vib_lvl > 0.22f) || (fabsf(wz_in) > 0.25f) ||
                       (fabsf(ew) > 0.18f) || (f->spike_consec > 0U);
}

void ml_fuzzy_pid_compute(float abs_e_lat_mm,
                          float abs_de_lat_mm_s,
                          float abs_v_mm_s,
                          float v_max_mm_s,
                          float abs_kappa_1_mm,
                          ml_fuzzy_gains_t *out_gains)
{
    if (out_gains == NULL) {
        return;
    }

    /* Normalização das 4 entradas em [0, 1] pela folga lateral real (14,4 mm) e derivada segura (80 mm/s) */
    const float e_n = prv_clampf(abs_e_lat_mm / fmaxf(ROBOT_LAT_CLEARANCE_NOM_MM, 10.0f), 0.0f, 1.0f);
    const float de_n = prv_clampf(abs_de_lat_mm_s / 80.0f, 0.0f, 1.0f);
    const float v_n = prv_clampf(abs_v_mm_s / fmaxf(v_max_mm_s, 50.0f), 0.0f, 1.0f);
    const float k_n = prv_clampf(abs_kappa_1_mm / 0.025f, 0.0f, 1.0f);

    /* Graus de pertinência triangulares */
    const float e_S = prv_tri(e_n, 0.0f, 0.0f, 0.5f);
    const float e_M = prv_tri(e_n, 0.0f, 0.5f, 1.0f);
    const float e_L = prv_tri(e_n, 0.5f, 1.0f, 1.0f);

    const float de_L = prv_tri(de_n, 0.0f, 0.0f, 0.5f);
    const float de_M = prv_tri(de_n, 0.0f, 0.5f, 1.0f);
    const float de_H = prv_tri(de_n, 0.5f, 1.0f, 1.0f);

    const float v_F = prv_tri(v_n, 0.5f, 1.0f, 1.0f);
    const float k_S = prv_tri(k_n, 0.0f, 0.0f, 0.5f);
    const float k_C = prv_tri(k_n, 0.25f, 1.0f, 1.0f);

    /* Base de 9 regras Sugeno (T-norma mínimo / T-conorma máximo) */
    const float w[9] = {
        fminf(fminf(e_S, de_L), fmaxf(k_S, 0.35f)), /* R1: erro pequeno e taxa baixa em reta */
        fminf(e_S, de_M),                           /* R2: erro pequeno e taxa média */
        fminf(e_S, de_H),                           /* R3: erro pequeno mas crescendo rápido */
        fminf(e_M, de_L),                           /* R4: erro médio persistente */
        fminf(e_M, de_M),                           /* R5: erro médio e taxa média */
        fminf(e_M, de_H),                           /* R6: erro médio e taxa alta */
        fminf(e_L, de_L),                           /* R7: erro grande e lento próximo à parede */
        fminf(e_L, fmaxf(de_M, de_H)),              /* R8: erro grande e rápido (evitar colisão) */
        0.5f * fmaxf(v_F, k_C)                      /* R9: alta velocidade ou curva acentuada */
    };

    /* Consequentes [gamma_p, gamma_i, gamma_d] para cada uma das 9 regras */
    static const float c_gp[9] = {0.85f, 1.00f, 1.15f, 1.25f, 1.35f, 1.45f, 1.65f, 1.75f, 0.95f};
    static const float c_gi[9] = {1.10f, 0.95f, 0.60f, 1.00f, 0.80f, 0.50f, 0.45f, 0.40f, 0.55f};
    static const float c_gd[9] = {0.90f, 1.15f, 1.55f, 1.00f, 1.30f, 1.65f, 1.15f, 1.75f, 1.45f};

    float sum_w = 0.0f;
    float num_p = 0.0f;
    float num_i = 0.0f;
    float num_d = 0.0f;
    for (int i = 0; i < 9; i++) {
        sum_w += w[i];
        num_p += w[i] * c_gp[i];
        num_i += w[i] * c_gi[i];
        num_d += w[i] * c_gd[i];
    }

    if (sum_w < 1e-5f) {
        out_gains->gamma_p = 1.0f;
        out_gains->gamma_i = 1.0f;
        out_gains->gamma_d = 1.0f;
        return;
    }

    const float inv_w = 1.0f / sum_w;
    out_gains->gamma_p = prv_clampf(num_p * inv_w, 0.60f, 1.80f);
    out_gains->gamma_i = prv_clampf(num_i * inv_w, 0.40f, 1.30f);
    out_gains->gamma_d = prv_clampf(num_d * inv_w, 0.70f, 1.80f);
}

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
                                 float dt_s)
{
    const float dt = prv_clampf(dt_s, 0.005f, 0.050f);
    const float v_lin = 0.5f * (v_left_mm_s + v_right_mm_s);
    const float g_safe = fmaxf(g_local, 7.5f);

    portENTER_CRITICAL(&s_ml_mux);
    if (!s_ml.initialized) {
        prv_rls_init_motor(&s_ml.motors[ML_MOTOR_LEFT]);
        prv_rls_init_motor(&s_ml.motors[ML_MOTOR_RIGHT]);
        s_ml.mu_floor = MU_FLOOR_DEFAULT;
        s_ml.ir_scale[0] = 1.0f;
        s_ml.ir_scale[1] = 1.0f;
        s_ml.ir_scale[2] = 1.0f;
        s_ml.initialized = true;
    }

    /* 1. Atualização RLS 3x3 independente por motor (apenas quando há encoders saudáveis) */
    if (has_encoders) {
        prv_rls_step(&s_ml.motors[ML_MOTOR_LEFT], v_left_mm_s, u_left, slip_detected, dt);
        prv_rls_step(&s_ml.motors[ML_MOTOR_RIGHT], v_right_mm_s, u_right, slip_detected, dt);
    }

    /* 2. Estimativa online de atrito piso-pneu (mu_floor) */
    const float a_lat_g = fabsf(a_lat_m_s2) / g_safe;
    if (slip_detected && (a_lat_g > 0.15f)) {
        /* Escorregamento em curva: recua mu_floor imediatamente por segurança */
        s_ml.sustained_lat_cnt = 0U;
        s_ml.mu_floor = prv_clampf(fminf(s_ml.mu_floor, 0.90f * a_lat_g), ML_MU_MIN, ML_MU_MAX);
    } else if (!slip_detected && (fabsf(v_lin) > 150.0f) && (fabsf(omega_rad_s) > 1.0f)) {
        s_ml.sustained_lat_cnt++;
        if ((s_ml.sustained_lat_cnt >= 3U) && (a_lat_g > 0.70f * s_ml.mu_floor)) {
            float target_mu = prv_clampf(a_lat_g / 0.85f, ML_MU_MIN, ML_MU_MAX);
            s_ml.mu_floor = prv_clampf(s_ml.mu_floor + 0.02f * (target_mu - s_ml.mu_floor),
                                       ML_MU_MIN, ML_MU_MAX);
        }
    } else {
        s_ml.sustained_lat_cnt = 0U;
    }

    /* 3. Adaptação lenta da escala IR: ESTRITAMENTE bloqueada durante curvas (turn_gating)
     *    e restringida à nova margem construtiva de ±5 mm + folga de leitura (165 ± 14 mm). */
    const bool in_turn_block = turn_gating || (fabsf(omega_rad_s) > 0.25f) || (fabsf(psi_rad) > 0.12f);
    if (!in_turn_block && !slip_detected && left_valid && right_valid &&
        (fabsf(v_lin) > 40.0f) &&
        (d_left_perp_mm < WALL_DETECT_SIDE_THRESH_MM) &&
        (d_right_perp_mm < WALL_DETECT_SIDE_THRESH_MM)) {
        float gap = d_left_perp_mm + d_right_perp_mm;
        const float gap_band = (2.0f * MAZE_CONSTRUCT_TOL_MM) + 4.0f; /* 14 mm */
        if ((gap >= (MAZE_FREE_GAP_NOMINAL_MM - gap_band)) &&
            (gap <= (MAZE_FREE_GAP_NOMINAL_MM + gap_band))) {
            float ratio = prv_clampf(MAZE_FREE_GAP_NOMINAL_MM / gap, ML_IR_SCALE_MIN, ML_IR_SCALE_MAX);
            s_ml.ir_scale[IR_CH_LEFT] = prv_clampf(
                (1.0f - ML_IR_ADAPT_ETA) * s_ml.ir_scale[IR_CH_LEFT] + ML_IR_ADAPT_ETA * ratio,
                ML_IR_SCALE_MIN, ML_IR_SCALE_MAX);
            s_ml.ir_scale[IR_CH_RIGHT] = prv_clampf(
                (1.0f - ML_IR_ADAPT_ETA) * s_ml.ir_scale[IR_CH_RIGHT] + ML_IR_ADAPT_ETA * ratio,
                ML_IR_SCALE_MIN, ML_IR_SCALE_MAX);
        }
    }
    portEXIT_CRITICAL(&s_ml_mux);
}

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
                              float dt_s)
{
    ml_adaptive_update_100hz_ex(v_left_mm_s, v_right_mm_s, u_left, u_right,
                                a_lat_m_s2, omega_rad_s, g_local, slip_detected,
                                true, (fabsf(omega_rad_s) > 0.25f),
                                d_left_perp_mm, left_valid,
                                d_right_perp_mm, right_valid,
                                psi_rad, dt_s);
}

void ml_adaptive_get_rls_kv(float *out_kv_left, float *out_kv_right)
{
    portENTER_CRITICAL(&s_ml_mux);
    if (out_kv_left != NULL) {
        *out_kv_left = s_ml.initialized ? s_ml.motors[ML_MOTOR_LEFT].theta[1] : RLS_KV_INIT;
    }
    if (out_kv_right != NULL) {
        *out_kv_right = s_ml.initialized ? s_ml.motors[ML_MOTOR_RIGHT].theta[1] : RLS_KV_INIT;
    }
    portEXIT_CRITICAL(&s_ml_mux);
}

float ml_adaptive_get_mu_floor(void)
{
    float mu = MU_FLOOR_DEFAULT;
    portENTER_CRITICAL(&s_ml_mux);
    if (s_ml.initialized) {
        mu = s_ml.mu_floor;
    }
    portEXIT_CRITICAL(&s_ml_mux);
    return mu;
}

void ml_adaptive_get_ir_scales(float out_scales[3])
{
    if (out_scales == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_ml_mux);
    for (uint32_t i = 0U; i < IR_CH_COUNT; i++) {
        out_scales[i] = s_ml.initialized ? s_ml.ir_scale[i] : 1.0f;
    }
    portEXIT_CRITICAL(&s_ml_mux);
}

esp_err_t ml_adaptive_get_snapshot(ml_adaptive_state_t *out_state)
{
    if (out_state == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    portENTER_CRITICAL(&s_ml_mux);
    for (uint32_t side = 0U; side < ML_MOTOR_COUNT; side++) {
        out_state->rls[side].ks = s_ml.motors[side].theta[0];
        out_state->rls[side].kv = s_ml.motors[side].theta[1];
        out_state->rls[side].ka = s_ml.motors[side].theta[2];
        out_state->rls_updates[side] = s_ml.motors[side].updates;
    }
    out_state->mu_floor = s_ml.mu_floor;
    for (uint32_t i = 0U; i < IR_CH_COUNT; i++) {
        out_state->ir_scale[i] = s_ml.ir_scale[i];
    }
    portEXIT_CRITICAL(&s_ml_mux);
    return ESP_OK;
}
