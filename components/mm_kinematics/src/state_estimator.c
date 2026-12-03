/**
 * @file state_estimator.c
 * @brief Estimador de estado EKF 6-DOF + Fusão Multi-Modal "Verdade" (IMU 3D +
 *        Encoders + APDS-9960 ±5 mm + Verdade da Pista `CELL_TRUTH`) em 1 kHz.
 *
 * @details
 * Características centrais:
 * 1. **Projeção 3D e Preservação Estrita de Referência Angular**: utiliza a matriz
 *    `R_imu_to_body`, gravidade `g_body` e braço `r_imu_m` descobertos na autocalibração,
 *    combinados ao filtro adaptativo/ML anti-tremor (`ml_heading_vib_step`) que inflaciona
 *    `R_gyro` sob vibração e **congela o bias `b_wz`** durante curvas/tremores com janela
 *    ZUPT segura — garantindo que o robô NUNCA perca a referência na pista.
 * 2. **Bloqueio Estrito em Curvas (`turn_gating_active`)**: durante pivôs de 90° e
 *    acomodação pós-giro, bloqueia atualizações ópticas laterais, slope de parede,
 *    bordas de célula e mapeamento para não ingerir dados corrompidos.
 * 3. **Fusão Multi-Modal "Verdade" com Tolerância de 5 mm**: funde dados dos 3 APDS-9960
 *    com o início/fim de cada bloco, vão entre paredes (`165 ± 10 mm`) e conexões
 *    vizinhas (`TOPIC_CELL_TRUTH`).
 * 4. **Degradação Graciosa Completa**: funciona e publica `ROBOT_POSE` coerente até
 *    a chegada mesmo sem paredes, sem APDS-9960, sem giroscópio ou sem encoders,
 *    usando o modelo motor calibrado N20 100:1 como observador de contingência.
 */

#include "state_estimator.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "imu_auto_calib.h"
#include "ml_adaptive.h"
#include "robot_params.h"
#include "topic_bus.h"

static const char *TAG = "mm_state_est";

/* ============================================================================
 * Constantes Matemáticas e Sintonização do EKF / Domínio Espacial
 * ========================================================================== */

#define EST_PI_F                    3.14159265f
#define EST_HALF_PI_F               1.57079633f
#define EST_TASK_STACK_WORDS        6144U
#define EST_TASK_PRIO               9U
#define EST_TASK_CORE               1

#define EST_SG_LEN                  5U
#define EST_SPATIAL_DS_MM           2.0f
#define EST_SPATIAL_RING_LEN        128U    /**< 128 * 2 mm = 256 mm (> 1 célula) */
#define EST_EDGE_SLOPE_THRESH       3.5f    /**< Limiar |dd_perp / ds| em mm/mm em 2 passos */
#define EST_EDGE_MIN_GAP_MM         80.0f   /**< Distância mínima entre resets longitudinais */

/* Limiares de frescor sensorial (us) para detectar ausência em tempo real */
#define EST_IMU_STALE_US            80000LL
#define EST_ODOM_STALE_US           90000LL
#define EST_IR_STALE_US             140000LL

/* Variâncias base dos sensores para N20 100:1 (2800 CPR) + tolerância de 5 mm */
#define EST_R_V_ENC_BASE            (16.0f * 16.0f)    /**< (mm/s)² (resolução 0,0746 mm/tick) */
#define EST_R_W_ENC_BASE            (0.09f * 0.09f)    /**< (rad/s)² com IMU ativa */
#define EST_R_W_ENC_NO_IMU          (0.03f * 0.03f)    /**< (rad/s)² fallback sem IMU */
#define EST_R_V_MODEL_FALLBACK      (45.0f * 45.0f)    /**< (mm/s)² modelo motor sem encoders */
#define EST_R_W_MODEL_FALLBACK      (0.28f * 0.28f)    /**< (rad/s)² modelo motor sem IMU/encoders */
#define EST_R_GYRO_Z                (0.010f * 0.010f)  /**< (rad/s)² */
#define EST_R_WALL_2_LAT            (4.5f * 4.5f)      /**< mm² corredor com 2 paredes (±5 mm) */
#define EST_R_WALL_1_LAT            (10.0f * 10.0f)    /**< mm² corredor com 1 parede confirmada */
#define EST_R_WALL_FRONT_LONG       (5.0f * 5.0f)      /**< mm² bloqueio longitudinal por parede frontal */
#define EST_R_WALL_THETA            (0.040f * 0.040f)  /**< rad² inclinação espacial em corredor reto */
#define EST_R_EDGE_LONG             (4.0f * 4.0f)      /**< mm² reset longitudinal por borda de bloco */
#define EST_SLIP_INFLATE_FACTOR     25.0f

/* ============================================================================
 * Estado Estático em BSS (Zero Alocação na Stack)
 * ========================================================================== */

typedef struct {
    float x[6];       /**< Vetor de estados [x, y, theta, v, omega, b_wz] */
    float P[6][6];    /**< Matriz de covariância 6x6 */
    float A[6][6];    /**< Temporária I - KH para forma de Joseph */
    float AP[6][6];   /**< Temporária (I - KH) * P */
    float FP[6][6];   /**< Temporária F * P */
} ekf_ctx_t;

typedef struct {
    float s_mm;
    float x_mm;
    float y_mm;
    float d_perp_left_mm;
    float d_perp_right_mm;
    bool left_valid;
    bool right_valid;
    float a_cm_x_m_s2;
    float v_mm_s;
} spatial_bin_t;

typedef struct {
    spatial_bin_t bins[EST_SPATIAL_RING_LEN];
    uint16_t head;
    uint16_t count;
    float s_total_mm;
    float s_last_bin_mm;
    float s_last_edge_left_mm;
    float s_last_edge_right_mm;
    float s_last_cell_edge_mm;
    float measured_cell_len_mm;
    float kinetic_window_m2_s2;
    float kinetic_residual_m2_s2;
} spatial_ctx_t;

static ekf_ctx_t s_ekf;
static spatial_ctx_t s_spatial;
static state_est_spatial_metrics_t s_metrics_pub;
static ml_heading_vib_filter_t s_vib_filter;
static ml_heading_vib_out_t s_vib_out;

/* Savitzky-Golay 3D (IMU) e âncora de referência angular livre de deriva */
static float s_w_sg[EST_SG_LEN][3];
static float s_dt_sg[EST_SG_LEN];
static uint32_t s_sg_fill = 0U;
static int64_t s_last_imu_ts = 0;
static int64_t s_last_valid_imu_us = 0;
static int64_t s_last_odom_ts = 0;
static float s_alpha_body[3] = {0.0f, 0.0f, 0.0f};
static float s_alpha_z = 0.0f;
static float s_a_cm_x = 0.0f;
static float s_a_cm_y = 0.0f;
static float s_w_body_z = 0.0f;
static bool s_imu_fresh = false;
static double s_theta_gyro_anchor_rad = EST_HALF_PI_F;
static float s_b_wz_zupt = 0.0f;

/* Acumuladores anti-quantização dos encoders + detectores individuais de falha */
static float s_enc_ds_acc_mm = 0.0f;
static float s_enc_dth_acc_rad = 0.0f;
static float s_enc_dt_acc_s = 0.0f;
static uint32_t s_enc_ticks_acc = 0U;
static uint32_t s_enc_dead_l_ms = 0U;
static uint32_t s_enc_dead_r_ms = 0U;
static bool s_last_slip_now = false;
static bool s_prev_turn_gating = false;

/* Rastreamento de eventos discretos de célula */
static uint8_t s_last_cell_x = 0xFFU;
static uint8_t s_last_cell_y = 0xFFU;
static bool s_center_event_emitted = false;

/* Sincronização de reset/offset entre Core 0 e Core 1 */
static portMUX_TYPE s_state_mux = portMUX_INITIALIZER_UNLOCKED;
static float s_pending_dx_mm = 0.0f;
static float s_pending_dy_mm = 0.0f;
static bool s_pending_reset = false;
static float s_reset_x_mm = 90.0f;
static float s_reset_y_mm = 90.0f;
static float s_reset_theta_rad = EST_HALF_PI_F;

static bool s_initialized = false;
static TaskHandle_t s_task_handle = NULL;

/* ============================================================================
 * Helpers Matemáticos e EKF (Forma de Joseph + RK2)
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
    while (a > EST_PI_F) {
        a -= 2.0f * EST_PI_F;
    }
    while (a < -EST_PI_F) {
        a += 2.0f * EST_PI_F;
    }
    return a;
}

static maze_dir_t prv_heading_to_dir(float theta_rad)
{
    const float th = prv_wrap_pi(theta_rad);
    if ((th >= -0.25f * EST_PI_F) && (th < 0.25f * EST_PI_F)) {
        return DIR_EAST;
    }
    if ((th >= 0.25f * EST_PI_F) && (th < 0.75f * EST_PI_F)) {
        return DIR_NORTH;
    }
    if ((th >= -0.75f * EST_PI_F) && (th < -0.25f * EST_PI_F)) {
        return DIR_SOUTH;
    }
    return DIR_WEST;
}

static float prv_dir_to_angle(maze_dir_t dir)
{
    switch (dir) {
    case DIR_NORTH: return EST_HALF_PI_F;
    case DIR_EAST:  return 0.0f;
    case DIR_SOUTH: return -EST_HALF_PI_F;
    case DIR_WEST:
    default:        return EST_PI_F;
    }
}

static void prv_ekf_reset_internal(float x_mm, float y_mm, float theta_rad)
{
    memset(&s_ekf, 0, sizeof(s_ekf));
    s_ekf.x[0] = x_mm;
    s_ekf.x[1] = y_mm;
    s_ekf.x[2] = prv_wrap_pi(theta_rad);

    s_ekf.P[0][0] = 20.0f;
    s_ekf.P[1][1] = 20.0f;
    s_ekf.P[2][2] = 0.015f;
    s_ekf.P[3][3] = 80.0f;
    s_ekf.P[4][4] = 0.20f;
    s_ekf.P[5][5] = 0.0008f;

    s_theta_gyro_anchor_rad = (double)s_ekf.x[2];
    s_b_wz_zupt = 0.0f;

    s_enc_ds_acc_mm = 0.0f;
    s_enc_dth_acc_rad = 0.0f;
    s_enc_dt_acc_s = 0.0f;
    s_enc_ticks_acc = 0U;
    s_enc_dead_l_ms = 0U;
    s_enc_dead_r_ms = 0U;
    s_last_slip_now = false;
    s_prev_turn_gating = false;

    memset(&s_spatial, 0, sizeof(s_spatial));
    s_spatial.measured_cell_len_mm = MAZE_CELL_SIZE_MM;
    s_spatial.s_last_edge_left_mm = -1000.0f;
    s_spatial.s_last_edge_right_mm = -1000.0f;
    s_spatial.s_last_cell_edge_mm = -1000.0f;

    ml_heading_vib_reset(&s_vib_filter);
    memset(&s_vib_out, 0, sizeof(s_vib_out));
    s_vib_out.r_gyro_scale = 1.0f;
    s_vib_out.r_accel_scale = 1.0f;
    s_vib_out.kp_heading_scale = 1.0f;
    s_vib_out.kd_heading_scale = 1.0f;

    s_last_cell_x = 0xFFU;
    s_last_cell_y = 0xFFU;
    s_center_event_emitted = false;
}

static void prv_ekf_predict_rk2(float dt, float a_x_mm_s2, float accel_noise_scale)
{
    const float th = s_ekf.x[2];
    const float v = s_ekf.x[3];
    const float w = s_ekf.x[4];

    const float th_mid = th + (0.5f * dt * w);
    const float v_mid = v + (0.5f * dt * a_x_mm_s2);
    const float c_mid = cosf(th_mid);
    const float s_mid = sinf(th_mid);

    s_ekf.x[0] += dt * v_mid * c_mid;
    s_ekf.x[1] += dt * v_mid * s_mid;
    s_ekf.x[2] = prv_wrap_pi(th + (dt * w));
    s_ekf.x[3] = v + (dt * a_x_mm_s2);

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
                acc += F[i][k] * s_ekf.P[k][j];
            }
            s_ekf.FP[i][j] = acc;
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
                acc += s_ekf.FP[i][k] * F[j][k];
            }
            if (i == j) {
                acc += q_diag[i];
            }
            s_ekf.P[i][j] = acc;
            s_ekf.P[j][i] = acc;
        }
    }
}

static void prv_ekf_update_scalar_joseph(float innov, const float h[6], float R)
{
    if (!isfinite(innov) || !isfinite(R) || (R <= 1e-9f)) {
        return;
    }

    float ph[6];
    float S = R;
    for (int i = 0; i < 6; i++) {
        float acc = 0.0f;
        for (int j = 0; j < 6; j++) {
            acc += s_ekf.P[i][j] * h[j];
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
        s_ekf.x[i] += k_gain[i] * innov;
    }
    s_ekf.x[2] = prv_wrap_pi(s_ekf.x[2]);
    /* Regra inviolável de preservação de referência: b_wz limitado estritamente em caixa fechada */
    s_ekf.x[5] = prv_clampf(s_ekf.x[5], -IMU_BIAS_WZ_MAX_ABS_RAD_S, IMU_BIAS_WZ_MAX_ABS_RAD_S);

    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            s_ekf.A[i][j] = ((i == j) ? 1.0f : 0.0f) - (k_gain[i] * h[j]);
        }
    }

    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            float acc = 0.0f;
            for (int c = 0; c < 6; c++) {
                acc += s_ekf.A[i][c] * s_ekf.P[c][j];
            }
            s_ekf.AP[i][j] = acc;
        }
    }

    for (int i = 0; i < 6; i++) {
        for (int j = i; j < 6; j++) {
            float acc = k_gain[i] * R * k_gain[j];
            for (int c = 0; c < 6; c++) {
                acc += s_ekf.AP[i][c] * s_ekf.A[j][c];
            }
            if ((i == j) && (acc < 1e-7f)) {
                acc = 1e-7f;
            }
            s_ekf.P[i][j] = acc;
            s_ekf.P[j][i] = acc;
        }
    }
}

/* ============================================================================
 * Helpers do Domínio Espacial (ds = 2,0 mm) — Com Gating Estrito em Curvas
 * ========================================================================== */

static const spatial_bin_t *prv_spatial_get_back(uint16_t steps_back)
{
    if (steps_back >= s_spatial.count) {
        return NULL;
    }
    const uint16_t idx = (uint16_t)((s_spatial.head + EST_SPATIAL_RING_LEN - 1U - steps_back) % EST_SPATIAL_RING_LEN);
    return &s_spatial.bins[idx];
}

static void prv_spatial_push_and_analyze(float d_left_perp, bool left_wall,
                                         float d_right_perp, bool right_wall,
                                         maze_dir_t heading_dir, float psi_rad,
                                         bool turn_gating, bool has_walls_env,
                                         bool has_cell_truth, const msg_cell_truth_t *truth)
{
    const uint16_t h = s_spatial.head;
    s_spatial.bins[h].s_mm = s_spatial.s_total_mm;
    s_spatial.bins[h].x_mm = s_ekf.x[0];
    s_spatial.bins[h].y_mm = s_ekf.x[1];
    s_spatial.bins[h].d_perp_left_mm = left_wall ? d_left_perp : 240.0f;
    s_spatial.bins[h].d_perp_right_mm = right_wall ? d_right_perp : 240.0f;
    s_spatial.bins[h].left_valid = left_wall;
    s_spatial.bins[h].right_valid = right_wall;
    s_spatial.bins[h].a_cm_x_m_s2 = s_a_cm_x;
    s_spatial.bins[h].v_mm_s = s_ekf.x[3];

    s_spatial.head = (uint16_t)((h + 1U) % EST_SPATIAL_RING_LEN);
    if (s_spatial.count < EST_SPATIAL_RING_LEN) {
        s_spatial.count++;
    }

    /* Integração espacial Trabalho–Energia \int a_cm_x ds (janela deslizante de 40 mm) */
    const uint16_t win = (s_spatial.count < 20U) ? s_spatial.count : 20U;
    if (win >= 2U) {
        float integral_m2_s2 = 0.0f;
        const float ds_m = EST_SPATIAL_DS_MM * 1e-3f;
        for (uint16_t k = 0U; k < (win - 1U); k++) {
            const spatial_bin_t *b0 = prv_spatial_get_back(k);
            const spatial_bin_t *b1 = prv_spatial_get_back((uint16_t)(k + 1U));
            if ((b0 != NULL) && (b1 != NULL)) {
                integral_m2_s2 += 0.5f * (b0->a_cm_x_m_s2 + b1->a_cm_x_m_s2) * ds_m;
            }
        }
        const spatial_bin_t *b_oldest = prv_spatial_get_back((uint16_t)(win - 1U));
        const float v_now_m_s = s_ekf.x[3] * 1e-3f;
        const float v_old_m_s = (b_oldest != NULL) ? (b_oldest->v_mm_s * 1e-3f) : v_now_m_s;
        const float d_ke = 0.5f * ((v_now_m_s * v_now_m_s) - (v_old_m_s * v_old_m_s));
        s_spatial.kinetic_window_m2_s2 = integral_m2_s2;
        s_spatial.kinetic_residual_m2_s2 = fabsf(2.0f * (integral_m2_s2 - d_ke));
    }

    /* Trava estrita: JAMAIS usa borda ou inclinação de parede durante pivôs ou em área sem paredes */
    if (turn_gating || !has_walls_env || (s_spatial.count < 4U) ||
        (fabsf(psi_rad) >= 0.16f) || (fabsf(s_ekf.x[3]) <= 35.0f)) {
        return;
    }

    const spatial_bin_t *b_cur = prv_spatial_get_back(0U);
    const spatial_bin_t *b_2 = prv_spatial_get_back(2U);
    if ((b_cur == NULL) || (b_2 == NULL)) {
        return;
    }

    const float span_ds = 2.0f * EST_SPATIAL_DS_MM;
    const float dir_sign = ((heading_dir == DIR_EAST) || (heading_dir == DIR_NORTH)) ? 1.0f : -1.0f;
    const bool axis_is_x = ((heading_dir == DIR_EAST) || (heading_dir == DIR_WEST));
    const float cos_psi = cosf(psi_rad);
    const float edge_gate_mm = MAZE_CONSTRUCT_TOL_MM + 10.0f; /* 5 mm parede + 10 mm folga medição = 15 mm */

    for (int side = 0; side < 2; side++) {
        const float d0 = (side == 0) ? b_cur->d_perp_left_mm : b_cur->d_perp_right_mm;
        const float d2 = (side == 0) ? b_2->d_perp_left_mm : b_2->d_perp_right_mm;
        const float slope = (d0 - d2) / span_ds;
        float *last_edge_s = (side == 0) ? &s_spatial.s_last_edge_left_mm : &s_spatial.s_last_edge_right_mm;

        const bool is_rising = (slope > EST_EDGE_SLOPE_THRESH);
        const bool is_falling = (slope < -EST_EDGE_SLOPE_THRESH);
        if ((is_rising || is_falling) && ((s_spatial.s_total_mm - *last_edge_s) >= EST_EDGE_MIN_GAP_MM)) {
            *last_edge_s = s_spatial.s_total_mm;

            const float cell_step = (has_cell_truth && (truth->width_x_mm > 150.0f) && axis_is_x)
                                        ? truth->width_x_mm
                                        : ((has_cell_truth && (truth->length_y_mm > 150.0f) && !axis_is_x)
                                               ? truth->length_y_mm
                                               : MAZE_CELL_SIZE_MM);

            const float pos_wheel = axis_is_x ? s_ekf.x[0] : s_ekf.x[1];
            const float pos_sensor = pos_wheel + (dir_sign * L_SIDE_MM * cos_psi);
            const float nearest_boundary = roundf(pos_sensor / cell_step) * cell_step;
            const float edge_offset = is_rising ? (-0.5f * MAZE_WALL_THICKNESS_MM) : (+0.5f * MAZE_WALL_THICKNESS_MM);
            const float expected_sensor_pos = nearest_boundary + (dir_sign * edge_offset);
            const float expected_wheel_pos = expected_sensor_pos - (dir_sign * L_SIDE_MM * cos_psi);
            const float innov = expected_wheel_pos - pos_wheel;

            if (fabsf(innov) <= edge_gate_mm) {
                float h_long[6] = {0};
                h_long[axis_is_x ? 0 : 1] = 1.0f;
                prv_ekf_update_scalar_joseph(innov, h_long, EST_R_EDGE_LONG);
            }

            if (s_spatial.s_last_cell_edge_mm > 0.0f) {
                const float delta_cell = s_spatial.s_total_mm - s_spatial.s_last_cell_edge_mm;
                if ((delta_cell >= (MAZE_CELL_SIZE_MM - (MAZE_CONSTRUCT_TOL_MM + 5.0f))) &&
                    (delta_cell <= (MAZE_CELL_SIZE_MM + (MAZE_CONSTRUCT_TOL_MM + 5.0f)))) {
                    s_spatial.measured_cell_len_mm =
                        (0.7f * s_spatial.measured_cell_len_mm) + (0.3f * delta_cell);
                }
            }
            s_spatial.s_last_cell_edge_mm = s_spatial.s_total_mm;
        } else if (fabsf(slope) < 0.28f) {
            const bool valid_both = (side == 0) ? (b_cur->left_valid && b_2->left_valid)
                                                : (b_cur->right_valid && b_2->right_valid);
            if (valid_both && (fabsf(s_ekf.x[4]) < 0.35f) && (s_vib_out.vib_level < 0.45f)) {
                const float sin_psi_meas = (side == 0) ? -slope : slope;
                const float psi_meas = asinf(prv_clampf(sin_psi_meas, -0.25f, 0.25f));
                const float z_theta = prv_wrap_pi(prv_dir_to_angle(heading_dir) + psi_meas);
                const float innov_th = prv_wrap_pi(z_theta - s_ekf.x[2]);
                if (fabsf(innov_th) < 0.18f) {
                    const float h_th[6] = {0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f};
                    prv_ekf_update_scalar_joseph(innov_th, h_th, EST_R_WALL_THETA * (1.0f + 4.0f * s_vib_out.vib_level));
                }
            }
        }
    }
}

/* ============================================================================
 * Tarefa Principal `task_state_estimator` (Core 1, Prio 9, 1 kHz)
 * ========================================================================== */

static void task_state_estimator(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(TASK_CTRL_PERIOD_MS);

    msg_odom_raw_t odom = {0};
    msg_imu_raw_t imu = {0};
    msg_ir_dist_t ir = {0};
    msg_system_state_t sys_state = {0};
    msg_motor_telem_t mot = {0};
    msg_cell_truth_t cell_truth = {0};
    calib_blob_t calib;

    while (true) {
        (void)xTaskDelayUntil(&last_wake, period_ticks);

        /* 1. Drena comandos pendentes de reset de pose ou correção de quiralidade */
        bool do_reset = false;
        float rx = 0.0f, ry = 0.0f, rth = 0.0f;
        float odx = 0.0f, ody = 0.0f;

        portENTER_CRITICAL(&s_state_mux);
        if (s_pending_reset) {
            do_reset = true;
            rx = s_reset_x_mm;
            ry = s_reset_y_mm;
            rth = s_reset_theta_rad;
            s_pending_reset = false;
            s_pending_dx_mm = 0.0f;
            s_pending_dy_mm = 0.0f;
        } else {
            odx = s_pending_dx_mm;
            ody = s_pending_dy_mm;
            s_pending_dx_mm = 0.0f;
            s_pending_dy_mm = 0.0f;
        }
        portEXIT_CRITICAL(&s_state_mux);

        if (do_reset) {
            prv_ekf_reset_internal(rx, ry, rth);
            memset(s_w_sg, 0, sizeof(s_w_sg));
            memset(s_alpha_body, 0, sizeof(s_alpha_body));
            s_sg_fill = 0U;
            s_alpha_z = 0.0f;
        } else if ((odx != 0.0f) || (ody != 0.0f)) {
            s_ekf.x[0] += odx;
            s_ekf.x[1] += ody;
            for (uint16_t i = 0U; i < s_spatial.count; i++) {
                s_spatial.bins[i].x_mm += odx;
                s_spatial.bins[i].y_mm += ody;
            }
        }

        (void)imu_auto_calib_get_active(&calib);
        const int64_t now_us = esp_timer_get_time();

        const bool has_sys = (topic_bus_peek_system_state(&sys_state) == ESP_OK);
        const bool has_mot = (topic_bus_peek_motor_telem(&mot) == ESP_OK);
        const bool has_cell_truth = (topic_bus_peek_cell_truth(&cell_truth) == ESP_OK);

        const bool ctrl_turning = has_mot && mot.turn_gating_active;
        const bool turn_gating_now = ctrl_turning || (fabsf(s_ekf.x[4]) > 0.30f);

        /* Ao sair de curva/pivô, limpa ring buffer espacial para não contaminar derivadas dd/ds */
        if (s_prev_turn_gating && !turn_gating_now) {
            s_spatial.count = 0U;
            s_spatial.s_last_bin_mm = s_spatial.s_total_mm;
        }
        s_prev_turn_gating = turn_gating_now;

        /* 2. Leitura da IMU 3D, filtro ML anti-tremor e corpo rígido r_imu_m */
        s_imu_fresh = false;
        if ((topic_bus_peek_imu_raw(&imu) == ESP_OK) && imu.valid) {
            s_last_valid_imu_us = now_us;
            if (imu.timestamp_us != s_last_imu_ts) {
                float dt_imu = (s_last_imu_ts > 0) ? ((float)(imu.timestamp_us - s_last_imu_ts) * 1e-6f) : 0.0025f;
                dt_imu = prv_clampf(dt_imu, 0.001f, 0.015f);
                s_last_imu_ts = imu.timestamp_us;
                s_imu_fresh = true;

                float w_body[3], a_body[3];
                imu_auto_calib_transform_imu(&imu, w_body, a_body);

                ml_heading_vib_step(&s_vib_filter, a_body, w_body, dt_imu, turn_gating_now, &s_vib_out);
                s_w_body_z = s_vib_out.omega_ekf_rad_s;

                /* Atualiza âncora absoluta de orientação via integração trapezoidal sem retardo */
                s_theta_gyro_anchor_rad = (double)prv_wrap_pi(
                    (float)(s_theta_gyro_anchor_rad + ((double)(s_w_body_z - s_b_wz_zupt) * (double)dt_imu)));

                for (uint32_t j = 0U; j < (EST_SG_LEN - 1U); j++) {
                    s_w_sg[j][0] = s_w_sg[j + 1U][0];
                    s_w_sg[j][1] = s_w_sg[j + 1U][1];
                    s_w_sg[j][2] = s_w_sg[j + 1U][2];
                    s_dt_sg[j] = s_dt_sg[j + 1U];
                }
                s_w_sg[4][0] = w_body[0];
                s_w_sg[4][1] = w_body[1];
                s_w_sg[4][2] = s_w_body_z;
                s_dt_sg[4] = dt_imu;
                if (s_sg_fill < EST_SG_LEN) {
                    s_sg_fill++;
                }
                if (s_sg_fill >= EST_SG_LEN) {
                    const float dt_avg = 0.2f * (s_dt_sg[0] + s_dt_sg[1] + s_dt_sg[2] + s_dt_sg[3] + s_dt_sg[4]);
                    const float denom = 10.0f * fmaxf(dt_avg, 1e-4f);
                    for (uint32_t ax = 0U; ax < 3U; ax++) {
                        s_alpha_body[ax] = (-2.0f * s_w_sg[0][ax] - s_w_sg[1][ax] +
                                            s_w_sg[3][ax] + 2.0f * s_w_sg[4][ax]) / denom;
                    }
                    s_alpha_z = s_alpha_body[2];
                }

                const float rx_m = calib.r_imu_m[0];
                const float ry_m = calib.r_imu_m[1];
                const float rz_m = calib.r_imu_m[2];

                const float alpha_x_r_x = (s_alpha_body[1] * rz_m) - (s_alpha_body[2] * ry_m);
                const float alpha_x_r_y = (s_alpha_body[2] * rx_m) - (s_alpha_body[0] * rz_m);
                const float w_x_r[3] = {
                    (w_body[1] * rz_m) - (w_body[2] * ry_m),
                    (w_body[2] * rx_m) - (w_body[0] * rz_m),
                    (w_body[0] * ry_m) - (w_body[1] * rx_m),
                };
                const float w_x_wxr_x = (w_body[1] * w_x_r[2]) - (w_body[2] * w_x_r[1]);
                const float w_x_wxr_y = (w_body[2] * w_x_r[0]) - (w_body[0] * w_x_r[2]);

                s_a_cm_x = a_body[0] - alpha_x_r_x - w_x_wxr_x;
                s_a_cm_y = a_body[1] - alpha_x_r_y - w_x_wxr_y;
            }
        }
        const bool has_imu = (s_last_valid_imu_us > 0) && ((now_us - s_last_valid_imu_us) < EST_IMU_STALE_US);
        if (!has_imu) {
            s_a_cm_x = 0.0f;
            s_a_cm_y = 0.0f;
            s_alpha_z = 0.0f;
            s_vib_out.vib_level = 0.0f;
            s_vib_out.r_gyro_scale = 1.0f;
            s_vib_out.r_accel_scale = 1.0f;
        }

        /* 3. Leitura da Odometria PCNT e avaliação de saúde independente L/R */
        bool odom_fresh = false;
        float dt_step = CTRL_LOOP_DT_S;
        if (topic_bus_peek_odom_raw(&odom) == ESP_OK) {
            if (odom.timestamp_us != s_last_odom_ts) {
                s_last_odom_ts = odom.timestamp_us;
                odom_fresh = true;
                dt_step = prv_clampf(odom.dt_s, 0.0005f, 0.015f);
            }
        }
        const bool odom_alive = (s_last_odom_ts > 0) && ((now_us - s_last_odom_ts) < EST_ODOM_STALE_US);

        const float u_l_cmd = has_mot ? mot.u_left : 0.0f;
        const float u_r_cmd = has_mot ? mot.u_right : 0.0f;
        if (odom_fresh) {
            const bool motion_evidence = (has_imu && ((fabsf(s_a_cm_x) > 0.35f) || (fabsf(s_w_body_z) > 0.45f)));
            if ((odom.delta_ticks_left == 0) && (fabsf(u_l_cmd) > 0.45f) &&
                (motion_evidence || (fabsf(odom.vel_right_mm_s) > 40.0f))) {
                if (s_enc_dead_l_ms < 5000U) { s_enc_dead_l_ms++; }
            } else if (odom.delta_ticks_left != 0) {
                s_enc_dead_l_ms = 0U;
            }
            if ((odom.delta_ticks_right == 0) && (fabsf(u_r_cmd) > 0.45f) &&
                (motion_evidence || (fabsf(odom.vel_left_mm_s) > 40.0f))) {
                if (s_enc_dead_r_ms < 5000U) { s_enc_dead_r_ms++; }
            } else if (odom.delta_ticks_right != 0) {
                s_enc_dead_r_ms = 0U;
            }
        }
        const bool has_enc_l = odom_alive && (s_enc_dead_l_ms < 220U);
        const bool has_enc_r = odom_alive && (s_enc_dead_r_ms < 220U);
        const bool has_any_enc = has_enc_l || has_enc_r;

        /* 4. Predição EKF RK2 + Proteção ZUPT sem drift */
        const bool static_state = !has_sys ||
                                  (sys_state.state == STATE_IDLE) ||
                                  (sys_state.state == STATE_ARMED_EXPLORE) ||
                                  (sys_state.state == STATE_READY_FAST_RUN) ||
                                  (sys_state.state == STATE_COUNTDOWN) ||
                                  (sys_state.state == STATE_GOAL_STOPPED) ||
                                  (sys_state.state == STATE_FAULT);
        const bool wheels_still = (!odom_fresh) || ((odom.delta_ticks_left == 0) && (odom.delta_ticks_right == 0));
        const bool motors_idle = (fabsf(u_l_cmd) < 0.04f) && (fabsf(u_r_cmd) < 0.04f);

        /* Se não há encoders, também zera aceleração IMU quando comandos estiverem em repouso para evitar deriva */
        const float a_pred_mm_s2 = ((static_state && wheels_still) || (!has_any_enc && motors_idle))
                                       ? 0.0f
                                       : (has_imu ? (s_a_cm_x * 1000.0f) : 0.0f);
        prv_ekf_predict_rk2(dt_step, a_pred_mm_s2, s_vib_out.r_accel_scale);

        if ((static_state && wheels_still) || (!has_any_enc && motors_idle)) {
            const float h_zupt_v[6] = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f};
            const float h_zupt_w[6] = {0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f};
            prv_ekf_update_scalar_joseph(0.0f - s_ekf.x[3], h_zupt_v, 4.0f);
            prv_ekf_update_scalar_joseph(0.0f - s_ekf.x[4], h_zupt_w, 1e-4f);
            if (has_imu && (s_vib_out.vib_level < 0.15f)) {
                /* Atualiza lentamente bias ZUPT seguro apenas com robô comprovadamente imóvel */
                s_b_wz_zupt = prv_clampf((0.995f * s_b_wz_zupt) + (0.005f * s_w_body_z),
                                         -IMU_BIAS_WZ_MAX_ABS_RAD_S, IMU_BIAS_WZ_MAX_ABS_RAD_S);
                s_theta_gyro_anchor_rad = (double)s_ekf.x[2];
            }
        }

        /* 5. Atualização IMU Z-gyro com congelamento inviolável de bias sob tremor/curva */
        if (has_imu && s_imu_fresh) {
            const float r_gyro = EST_R_GYRO_Z * s_vib_out.r_gyro_scale;
            if (s_vib_out.bias_freeze || turn_gating_now || s_last_slip_now) {
                /* Congela b_wz (K[5] == 0): corrige apenas omega, jamais corrompe a referência */
                const float h_gyro_frozen[6] = {0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f};
                const float z_w = s_w_body_z - s_ekf.x[5];
                prv_ekf_update_scalar_joseph(z_w - s_ekf.x[4], h_gyro_frozen, r_gyro);
            } else {
                const float h_gyro[6] = {0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f};
                prv_ekf_update_scalar_joseph(s_w_body_z - (s_ekf.x[4] + s_ekf.x[5]), h_gyro, r_gyro);
            }
        }

        /* 6. Atualização Encoders L/R ou Fallback Dinâmico N20 100:1 (Sem Encoders / Sem IMU) */
        const float v_mod = 0.5f * (ml_rls_predict_vel_mm_s(ML_MOTOR_LEFT, u_l_cmd) +
                                    ml_rls_predict_vel_mm_s(ML_MOTOR_RIGHT, u_r_cmd));
        const float w_mod = (ml_rls_predict_vel_mm_s(ML_MOTOR_RIGHT, u_r_cmd) -
                             ml_rls_predict_vel_mm_s(ML_MOTOR_LEFT, u_l_cmd)) / fmaxf(calib.track_width_mm, 30.0f);

        if (odom_fresh && has_any_enc) {
            float ds_inc = 0.0f;
            float dth_inc = 0.0f;
            const float track_safe = fmaxf(calib.track_width_mm, 30.0f);
            if (has_enc_l && has_enc_r) {
                ds_inc = 0.5f * (odom.dist_left_mm + odom.dist_right_mm);
                dth_inc = (odom.dist_right_mm - odom.dist_left_mm) / track_safe;
            } else if (has_enc_l) {
                /* Fallback de encoder único esquerdo + giroscópio (ou modelo angular) */
                const float w_ref = has_imu ? s_ekf.x[4] : w_mod;
                dth_inc = w_ref * dt_step;
                ds_inc = odom.dist_left_mm + (0.5f * track_safe * dth_inc);
            } else {
                const float w_ref = has_imu ? s_ekf.x[4] : w_mod;
                dth_inc = w_ref * dt_step;
                ds_inc = odom.dist_right_mm - (0.5f * track_safe * dth_inc);
            }

            s_enc_ds_acc_mm += ds_inc;
            s_enc_dth_acc_rad += dth_inc;
            s_enc_dt_acc_s += dt_step;
            s_enc_ticks_acc += (uint32_t)(labs((long)odom.delta_ticks_left) + labs((long)odom.delta_ticks_right));
            s_spatial.s_total_mm += fabsf(ds_inc);

            if ((s_enc_ticks_acc >= 4U) || (s_enc_dt_acc_s >= 0.008f)) {
                const float dt_acc = fmaxf(s_enc_dt_acc_s, 1e-4f);
                const float v_enc = s_enc_ds_acc_mm / dt_acc;
                const float w_enc = s_enc_dth_acc_rad / dt_acc;

                const bool slip_now = has_imu && (fabsf(v_enc - s_ekf.x[3]) > SLIP_RESIDUAL_THRESH_MM_S);
                s_last_slip_now = slip_now;

                const float r_mult = (slip_now ? EST_SLIP_INFLATE_FACTOR : 1.0f) *
                                     (1.0f + (4.0f * s_vib_out.vib_level));
                const float h_v[6] = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f};
                prv_ekf_update_scalar_joseph(v_enc - s_ekf.x[3], h_v, EST_R_V_ENC_BASE * r_mult);

                if (has_enc_l && has_enc_r) {
                    const float h_w[6] = {0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f};
                    const float r_w = has_imu ? (EST_R_W_ENC_BASE * r_mult) : EST_R_W_ENC_NO_IMU;
                    prv_ekf_update_scalar_joseph(w_enc - s_ekf.x[4], h_w, r_w);
                }

                s_enc_ds_acc_mm = 0.0f;
                s_enc_dth_acc_rad = 0.0f;
                s_enc_dt_acc_s = 0.0f;
                s_enc_ticks_acc = 0U;
            }
        } else if (!has_any_enc) {
            /* MODO DEGRADADO SEM ENCODERS: funde modelo motor N20 100:1 (v_mod, w_mod) no EKF */
            s_last_slip_now = false;
            const float h_v[6] = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f};
            prv_ekf_update_scalar_joseph(v_mod - s_ekf.x[3], h_v,
                                         has_imu ? (EST_R_V_MODEL_FALLBACK * 2.0f) : EST_R_V_MODEL_FALLBACK);
            if (!has_imu) {
                const float h_w[6] = {0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f};
                prv_ekf_update_scalar_joseph(w_mod - s_ekf.x[4], h_w, EST_R_W_MODEL_FALLBACK);
            }
            s_spatial.s_total_mm += fabsf(s_ekf.x[3] * dt_step);
        }

        /* 7. Leitura e compensação geométrica dos 3 APDS-9960 (com validação de saúde por canal) */
        const maze_dir_t heading_dir = prv_heading_to_dir(s_ekf.x[2]);
        const float psi = prv_wrap_pi(s_ekf.x[2] - prv_dir_to_angle(heading_dir));
        const float cos_psi = cosf(psi);
        const float sin_psi = sinf(psi);

        (void)topic_bus_peek_ir_dist(&ir);
        const bool has_ir_f = ir.front.valid && ((now_us - ir.front.timestamp_us) < EST_IR_STALE_US);
        const bool has_ir_l = ir.left.valid && ((now_us - ir.left.timestamp_us) < EST_IR_STALE_US);
        const bool has_ir_r = ir.right.valid && ((now_us - ir.right.timestamp_us) < EST_IR_STALE_US);

        float d_front_c = SENSOR_IR_MAX_VALID_MM + L_FRONT_MM;
        float d_left_c = SENSOR_IR_MAX_VALID_MM + W_SIDE_MM;
        float d_right_c = SENSOR_IR_MAX_VALID_MM + W_SIDE_MM;

        if (has_ir_f) {
            d_front_c = (L_FRONT_MM + ir.front.dist_mm) * cos_psi;
        }
        if (has_ir_l) {
            d_left_c = ((W_SIDE_MM + ir.left.dist_mm) * cos_psi) + (L_SIDE_MM * sin_psi);
        }
        if (has_ir_r) {
            d_right_c = ((W_SIDE_MM + ir.right.dist_mm) * cos_psi) - (L_SIDE_MM * sin_psi);
        }

        const bool front_wall = has_ir_f && (d_front_c < WALL_DETECT_FRONT_THRESH_MM);
        const bool left_wall = has_ir_l && (d_left_c < WALL_DETECT_SIDE_THRESH_MM);
        const bool right_wall = has_ir_r && (d_right_c < WALL_DETECT_SIDE_THRESH_MM);

        /* Presença de paredes físicas na pista ("Verdade"): mapa confirma ou IR próximo detecta */
        const bool has_walls_env = (has_cell_truth && cell_truth.has_any_walls) ||
                                   front_wall || left_wall || right_wall;

        /* 8. Fusão Multi-Modal "Verdade" (APDS-9960 ±5 mm + Início/Fim de Bloco + Passagens) */
        uint8_t grid_size = MAZE_MAX_SIZE;
        if (has_sys && (sys_state.grid_size >= 2U) && (sys_state.grid_size <= MAZE_MAX_SIZE)) {
            grid_size = sys_state.grid_size;
        }

        int cx_i = (int)floorf(s_ekf.x[0] / MAZE_CELL_SIZE_MM);
        int cy_i = (int)floorf(s_ekf.x[1] / MAZE_CELL_SIZE_MM);
        if (cx_i < 0) { cx_i = 0; }
        if (cx_i >= (int)grid_size) { cx_i = (int)grid_size - 1; }
        if (cy_i < 0) { cy_i = 0; }
        if (cy_i >= (int)grid_size) { cy_i = (int)grid_size - 1; }
        const uint8_t cell_x = (uint8_t)cx_i;
        const uint8_t cell_y = (uint8_t)cy_i;

        /* BLOQUEIO DE CURVAS: NUNCA corrige pose lateral/frontal/slope durante pivô 90° */
        bool wall_pose_updated = false;
        if (!turn_gating_now && has_walls_env && (fabsf(psi) < 0.16f) && (fabsf(s_ekf.x[4]) < 0.40f)) {
            const float cell_cx = (has_cell_truth && (cell_truth.cell_x == cell_x) && (cell_truth.cell_y == cell_y))
                                      ? cell_truth.center_x_mm
                                      : (((float)cell_x + 0.5f) * MAZE_CELL_SIZE_MM);
            const float cell_cy = (has_cell_truth && (cell_truth.cell_x == cell_x) && (cell_truth.cell_y == cell_y))
                                      ? cell_truth.center_y_mm
                                      : (((float)cell_y + 0.5f) * MAZE_CELL_SIZE_MM);
            const bool axis_is_x = ((heading_dir == DIR_EAST) || (heading_dir == DIR_WEST));
            const float nominal_gap = (has_cell_truth && (cell_truth.cell_x == cell_x) && (cell_truth.cell_y == cell_y))
                                          ? (axis_is_x ? cell_truth.free_gap_y_mm : cell_truth.free_gap_x_mm)
                                          : MAZE_FREE_GAP_NOMINAL_MM;
            const float half_gap = 0.5f * nominal_gap;
            const float gap_tol = (2.0f * MAZE_CONSTRUCT_TOL_MM) + 4.0f; /* 14 mm considerando ruído IR */

            /* Verifica com a topologia do bloco se os lados não são passagens abertas já confirmadas */
            const maze_dir_t left_dir = (maze_dir_t)(((uint8_t)heading_dir + 3U) % 4U);
            const maze_dir_t right_dir = (maze_dir_t)(((uint8_t)heading_dir + 1U) % 4U);
            const bool truth_match = has_cell_truth && (cell_truth.cell_x == cell_x) && (cell_truth.cell_y == cell_y);
            const bool left_known_open = truth_match &&
                                         ((cell_truth.known_mask & (1U << left_dir)) != 0U) &&
                                         ((cell_truth.walls_mask & (1U << left_dir)) == 0U);
            const bool right_known_open = truth_match &&
                                          ((cell_truth.known_mask & (1U << right_dir)) != 0U) &&
                                          ((cell_truth.walls_mask & (1U << right_dir)) == 0U);

            const bool use_l_wall = left_wall && !left_known_open;
            const bool use_r_wall = right_wall && !right_known_open;

            bool use_lat = false;
            float e_lat = 0.0f;
            float r_lat = EST_R_WALL_1_LAT;

            if (use_l_wall && use_r_wall) {
                const float gap = d_left_c + d_right_c;
                if ((gap >= (nominal_gap - gap_tol)) && (gap <= (nominal_gap + gap_tol))) {
                    e_lat = 0.5f * (d_right_c - d_left_c);
                    r_lat = EST_R_WALL_2_LAT;
                    use_lat = true;
                }
            } else if (use_l_wall) {
                e_lat = half_gap - d_left_c;
                use_lat = (fabsf(e_lat) < (MAZE_CONSTRUCT_TOL_MM + 12.0f));
            } else if (use_r_wall) {
                e_lat = d_right_c - half_gap;
                use_lat = (fabsf(e_lat) < (MAZE_CONSTRUCT_TOL_MM + 12.0f));
            }

            if (use_lat) {
                float z_coord = 0.0f;
                int state_idx = 0;
                switch (heading_dir) {
                case DIR_NORTH: state_idx = 0; z_coord = cell_cx - e_lat; break;
                case DIR_SOUTH: state_idx = 0; z_coord = cell_cx + e_lat; break;
                case DIR_EAST:  state_idx = 1; z_coord = cell_cy + e_lat; break;
                case DIR_WEST:
                default:        state_idx = 1; z_coord = cell_cy - e_lat; break;
                }
                const float innov_lat = z_coord - s_ekf.x[state_idx];
                if (fabsf(innov_lat) < 20.0f) {
                    float h_lat[6] = {0};
                    h_lat[state_idx] = 1.0f;
                    prv_ekf_update_scalar_joseph(innov_lat, h_lat, r_lat);
                    wall_pose_updated = true;
                }
            }

            /* Correção longitudinal via parede frontal (fim do bloco) com margem de 5 mm */
            const bool front_known_open = truth_match &&
                                          ((cell_truth.known_mask & (1U << heading_dir)) != 0U) &&
                                          ((cell_truth.walls_mask & (1U << heading_dir)) == 0U);
            if (front_wall && !front_known_open && (d_front_c >= (L_FRONT_MM + 6.0f)) && (d_front_c <= 115.0f)) {
                const float wall_half_t = 0.5f * MAZE_WALL_THICKNESS_MM;
                float z_long = 0.0f;
                int long_idx = axis_is_x ? 0 : 1;
                switch (heading_dir) {
                case DIR_EAST:  z_long = (((float)cell_x + 1.0f) * MAZE_CELL_SIZE_MM) - wall_half_t - d_front_c; break;
                case DIR_WEST:  z_long = ((float)cell_x * MAZE_CELL_SIZE_MM) + wall_half_t + d_front_c; break;
                case DIR_NORTH: z_long = (((float)cell_y + 1.0f) * MAZE_CELL_SIZE_MM) - wall_half_t - d_front_c; break;
                case DIR_SOUTH:
                default:        z_long = ((float)cell_y * MAZE_CELL_SIZE_MM) + wall_half_t + d_front_c; break;
                }
                const float innov_f = z_long - s_ekf.x[long_idx];
                if (fabsf(innov_f) < (MAZE_CONSTRUCT_TOL_MM + 12.0f)) {
                    float h_f[6] = {0};
                    h_f[long_idx] = 1.0f;
                    prv_ekf_update_scalar_joseph(innov_f, h_f, EST_R_WALL_FRONT_LONG);
                }
            }
        }

        /* 9. Domínio Espacial ds = 2,0 mm (respeita estritamente turn_gating_now e has_walls_env) */
        if ((s_spatial.s_total_mm - s_spatial.s_last_bin_mm) >= EST_SPATIAL_DS_MM) {
            s_spatial.s_last_bin_mm = s_spatial.s_total_mm;
            prv_spatial_push_and_analyze(d_left_c, left_wall, d_right_c, right_wall,
                                         heading_dir, psi, turn_gating_now,
                                         has_walls_env, has_cell_truth, &cell_truth);
        }

        /* Watchdog anti-desorientação da referência angular:
         * Caso a IMU esteja saudável, sincroniza a âncora durante trechos retilíneos com parede
         * e impede que deriva ou falhas externas puxem theta para longe da referência do giroscópio. */
        if (has_imu) {
            if (wall_pose_updated && !turn_gating_now && (s_vib_out.vib_level < 0.30f)) {
                const float anchor_diff = prv_wrap_pi(s_ekf.x[2] - (float)s_theta_gyro_anchor_rad);
                s_theta_gyro_anchor_rad = (double)prv_wrap_pi((float)s_theta_gyro_anchor_rad + (0.02f * anchor_diff));
            } else {
                const float err_anchor = prv_wrap_pi((float)s_theta_gyro_anchor_rad - s_ekf.x[2]);
                if (fabsf(err_anchor) > 0.05f) {
                    const float h_anchor[6] = {0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f};
                    prv_ekf_update_scalar_joseph(err_anchor, h_anchor, 0.02f * 0.02f);
                }
            }
        }

        /* Monta máscara completa de saúde sensorial */
        uint8_t health_mask = 0U;
        if (has_imu)      { health_mask |= SENSOR_HEALTH_IMU; }
        if (has_enc_l)    { health_mask |= SENSOR_HEALTH_ENC_L; }
        if (has_enc_r)    { health_mask |= SENSOR_HEALTH_ENC_R; }
        if (has_ir_f)     { health_mask |= SENSOR_HEALTH_IR_FRONT; }
        if (has_ir_l)     { health_mask |= SENSOR_HEALTH_IR_LEFT; }
        if (has_ir_r)     { health_mask |= SENSOR_HEALTH_IR_RIGHT; }
        if (has_walls_env){ health_mask |= SENSOR_HEALTH_WALLS; }

        /* 10. Publica métricas espaciais e `TOPIC_ROBOT_POSE` ("Verdade" unificada) */
        const float a_decel_ref = fmaxf(calib.mu_floor * calib.g_local * 1000.0f * 0.75f, 800.0f);
        const float braking_mm = (s_ekf.x[3] * s_ekf.x[3]) / (2.0f * a_decel_ref);

        portENTER_CRITICAL(&s_state_mux);
        s_metrics_pub.s_total_mm = s_spatial.s_total_mm;
        s_metrics_pub.kinetic_integral_m2_s2 = s_spatial.kinetic_window_m2_s2;
        s_metrics_pub.kinetic_residual_m2_s2 = s_spatial.kinetic_residual_m2_s2;
        s_metrics_pub.braking_dist_mm = braking_mm;
        s_metrics_pub.measured_cell_len_mm = s_spatial.measured_cell_len_mm;
        s_metrics_pub.d_perp_front_mm = d_front_c;
        s_metrics_pub.d_perp_left_mm = d_left_c;
        s_metrics_pub.d_perp_right_mm = d_right_c;
        s_metrics_pub.front_wall_present = front_wall;
        s_metrics_pub.left_wall_present = left_wall;
        s_metrics_pub.right_wall_present = right_wall;
        s_metrics_pub.slip_detected = s_last_slip_now;
        s_metrics_pub.a_cm_x_m_s2 = s_a_cm_x;
        s_metrics_pub.a_cm_y_m_s2 = s_a_cm_y;
        s_metrics_pub.alpha_z_rad_s2 = s_alpha_z;
        s_metrics_pub.omega_ctrl_rad_s = has_imu ? s_vib_out.omega_ctrl_rad_s : s_ekf.x[4];
        s_metrics_pub.vib_level = s_vib_out.vib_level;
        s_metrics_pub.sensor_health_mask = health_mask;
        s_metrics_pub.turn_gating_active = turn_gating_now;
        portEXIT_CRITICAL(&s_state_mux);

        const msg_robot_pose_t pose_msg = {
            .timestamp_us = now_us,
            .x_mm = s_ekf.x[0],
            .y_mm = s_ekf.x[1],
            .theta_rad = s_ekf.x[2],
            .v_mm_s = s_ekf.x[3],
            .omega_rad_s = s_ekf.x[4],
            .a_lat_m_s2 = s_a_cm_y,
            .cell_x = cell_x,
            .cell_y = cell_y,
            .heading_dir = heading_dir,
            .sensor_health_mask = health_mask,
            .turn_gating_active = turn_gating_now,
            .vib_level = s_vib_out.vib_level,
        };
        (void)topic_bus_pub_robot_pose(&pose_msg);

        /* 11. Emite `TOPIC_CELL_EVENT` apenas quando FORA de curva (ou na troca de célula em reta) */
        const float dx_c = s_ekf.x[0] - (((float)cell_x + 0.5f) * MAZE_CELL_SIZE_MM);
        const float dy_c = s_ekf.x[1] - (((float)cell_y + 0.5f) * MAZE_CELL_SIZE_MM);
        const bool in_center_zone = ((dx_c * dx_c + dy_c * dy_c) < (28.0f * 28.0f));
        const bool cell_changed = (cell_x != s_last_cell_x) || (cell_y != s_last_cell_y);

        if (cell_changed) {
            s_last_cell_x = cell_x;
            s_last_cell_y = cell_y;
            s_center_event_emitted = false;
        }

        if ((cell_changed || (in_center_zone && !s_center_event_emitted)) && !turn_gating_now) {
            if (in_center_zone) {
                s_center_event_emitted = true;
            }
            const msg_cell_event_t cevt = {
                .timestamp_us = now_us,
                .cell_x = cell_x,
                .cell_y = cell_y,
                .entry_dir = heading_dir,
                .dist_front_mm = ir.front.dist_mm,
                .dist_left_mm = ir.left.dist_mm,
                .dist_right_mm = ir.right.dist_mm,
                .front_valid = has_ir_f,
                .left_valid = has_ir_l,
                .right_valid = has_ir_r,
                .pose_x_mm = s_ekf.x[0],
                .pose_y_mm = s_ekf.x[1],
                .pose_theta_rad = s_ekf.x[2],
                .at_cell_center = in_center_zone,
            };
            (void)topic_bus_send_cell_event(&cevt, 0);
        }
    }
}

/* ============================================================================
 * APIs Públicas do Estimador
 * ========================================================================== */

esp_err_t state_estimator_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }

    (void)topic_bus_init();
    ml_heading_vib_init(&s_vib_filter);
    prv_ekf_reset_internal(0.5f * MAZE_CELL_SIZE_MM, 0.5f * MAZE_CELL_SIZE_MM, EST_HALF_PI_F);
    memset(&s_metrics_pub, 0, sizeof(s_metrics_pub));
    s_metrics_pub.measured_cell_len_mm = MAZE_CELL_SIZE_MM;
    s_initialized = true;
    ESP_LOGI(TAG, "Estimador EKF 6-DOF + Fusao Verdade Multi-Modal inicializado");
    return ESP_OK;
}

esp_err_t state_estimator_start_task(void)
{
    if (!s_initialized) {
        const esp_err_t err = state_estimator_init();
        if (err != ESP_OK) {
            return err;
        }
    }

    if (s_task_handle != NULL) {
        return ESP_OK;
    }

    const BaseType_t ok = xTaskCreatePinnedToCore(
        task_state_estimator,
        "task_state_est",
        EST_TASK_STACK_WORDS,
        NULL,
        EST_TASK_PRIO,
        &s_task_handle,
        EST_TASK_CORE
    );
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "Falha ao criar task_state_estimator no Core %d", EST_TASK_CORE);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "task_state_estimator iniciada no Core %d (prio %u, %u Hz)",
             EST_TASK_CORE, (unsigned)EST_TASK_PRIO, (unsigned)CTRL_LOOP_HZ);
    return ESP_OK;
}

void state_estimator_reset_pose(float x_mm, float y_mm, float theta_rad)
{
    portENTER_CRITICAL(&s_state_mux);
    s_reset_x_mm = x_mm;
    s_reset_y_mm = y_mm;
    s_reset_theta_rad = prv_wrap_pi(theta_rad);
    s_pending_reset = true;
    portEXIT_CRITICAL(&s_state_mux);

    if (s_task_handle == NULL) {
        prv_ekf_reset_internal(x_mm, y_mm, theta_rad);
    }
}

void state_estimator_apply_pose_offset(float dx_mm, float dy_mm)
{
    portENTER_CRITICAL(&s_state_mux);
    s_pending_dx_mm += dx_mm;
    s_pending_dy_mm += dy_mm;
    portEXIT_CRITICAL(&s_state_mux);
}

esp_err_t state_estimator_get_spatial_metrics(state_est_spatial_metrics_t *out_metrics)
{
    if (out_metrics == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    portENTER_CRITICAL(&s_state_mux);
    memcpy(out_metrics, &s_metrics_pub, sizeof(*out_metrics));
    portEXIT_CRITICAL(&s_state_mux);
    return ESP_OK;
}

bool state_estimator_is_slip_detected(void)
{
    bool slip = false;
    portENTER_CRITICAL(&s_state_mux);
    slip = s_metrics_pub.slip_detected;
    portEXIT_CRITICAL(&s_state_mux);
    return slip;
}
