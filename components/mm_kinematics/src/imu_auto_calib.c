/**
 * @file imu_auto_calib.c
 * @brief Implementação da autocalibração 3D arbitrária da IMU, metrologia longa das
 *        rodas (2880 mm) e calibração dos 3 sensores APDS-9960 para o robô MicroRato.
 *
 * @details
 * Diferente de implementações que pressupõem eixo Z físico alinhado à placa ou usam
 * coordenadas CAD fixas para a posição da IMU, este módulo descobre do zero:
 * 1. Todos os valores de referência estáticos (bias dos 3 eixos do giroscópio, vetor
 *    gravidade projetado em `(x, y, z)` e leituras basais IR);
 * 2. O vetor unitário exato do eixo de guinada da pista projetado sobre os 3 eixos do
 *    chip IMU via correlação assinalada + Jacobi 3x3 durante giros no próprio eixo;
 * 3. A direção frontal `+x_b` em pulso linear, garantindo matriz ortonormal direta
 *    `R_imu_to_body ∈ SO(3)` e gravidade compensada `g_body[3]`;
 * 4. A posição 3D arbitrária `r_imu_m = [rx, ry, rz]` por OLS puro em rotação;
 * 5. As escalas individuais das rodas N20 100:1 (`ticks/bloco`, `voltas/bloco`) via
 *    corrida retilínea de longa distância (`18 * 16 = 2880 mm`) com compensação ativa de
 *    desalinhamento, detecção de derrapagens e rejeição estatística de tremores.
 */

#include "imu_auto_calib.h"

#include <math.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "drv_drv8833.h"
#include "drv_encoder_pcnt.h"
#include "robot_params.h"
#include "storage_nvs.h"
#include "topic_bus.h"

static const char *TAG = "mm_imu_calib";

/* ============================================================================
 * Constantes Matemáticas e Limites da Calibração
 * ========================================================================== */

#define CALIB_PI_F                  3.14159265f
#define CALIB_HALF_PI_F             1.57079633f
#define CALIB_REST_DURATION_MS      1200U
#define CALIB_REST_MAX_GYRO_VAR     2e-4f     /**< Limite de variância angular em repouso (rad²/s²) */
#define CALIB_ROTATE_RAD            CALIB_HALF_PI_F /**< Giros de ±90° no próprio eixo */
#define CALIB_LINEAR_PULSE_MM       70.0f     /**< Pulso linear controlado ±70 mm para descobrir +X */
#define CALIB_IR_MAX_SAMPLES        256U
#define CALIB_SG_LEN                5U        /**< Janela Savitzky-Golay de 5 pontos */

/* ============================================================================
 * Estado Estático em BSS (Zero Alocação na Stack)
 * ========================================================================== */

static calib_blob_t s_active_calib;
static bool s_active_ready = false;
static portMUX_TYPE s_calib_mux = portMUX_INITIALIZER_UNLOCKED;

static SemaphoreHandle_t s_run_mutex = NULL;
static StaticSemaphore_t s_run_mutex_buf;

/** @brief Buffer estático de amostras para ajuste Levenberg-Marquardt dos APDS-9960. */
typedef struct {
    float s_mm[CALIB_IR_MAX_SAMPLES];
    uint16_t front_prox[CALIB_IR_MAX_SAMPLES];
    uint16_t front_amb[CALIB_IR_MAX_SAMPLES];
    bool front_valid[CALIB_IR_MAX_SAMPLES];
    uint16_t count;

    /* Acumuladores das leituras laterais estáticas na célula */
    double sum_left_prox;
    double sum_left_sq;
    double sum_left_amb;
    uint32_t cnt_left;

    double sum_right_prox;
    double sum_right_sq;
    double sum_right_amb;
    uint32_t cnt_right;
} calib_ir_capture_t;

static calib_ir_capture_t s_ir_cap;
static wheel_metrology_acc_t s_wheel_met_acc;
static bool s_wheel_met_ready = false;

/* ============================================================================
 * Helpers Internos de Controle de Motores para Rotinas de Calibração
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
    while (a > CALIB_PI_F) {
        a -= 2.0f * CALIB_PI_F;
    }
    while (a < -CALIB_PI_F) {
        a += 2.0f * CALIB_PI_F;
    }
    return a;
}

static void prv_ensure_active_init(void)
{
    bool need_init = false;
    portENTER_CRITICAL(&s_calib_mux);
    need_init = !s_active_ready;
    portEXIT_CRITICAL(&s_calib_mux);

    if (need_init) {
        calib_blob_t def;
        imu_auto_calib_init_defaults(&def);
        (void)imu_auto_calib_set_active(&def);
    }
}

static esp_err_t prv_take_run_mutex(void)
{
    if (s_run_mutex == NULL) {
        s_run_mutex = xSemaphoreCreateMutexStatic(&s_run_mutex_buf);
        if (s_run_mutex == NULL) {
            return ESP_ERR_INVALID_STATE;
        }
    }
    if (xSemaphoreTake(s_run_mutex, pdMS_TO_TICKS(150)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

/** @brief Calcula feedforward simples para N20 100:1 / 150 RPM durante calibrações. */
static float prv_calib_motor_ff(float v_wheel_mm_s)
{
    if (fabsf(v_wheel_mm_s) < 3.0f) {
        return 0.0f;
    }
    return (0.09f * tanhf(v_wheel_mm_s / 30.0f)) + (RLS_KV_INIT * v_wheel_mm_s);
}

/* ============================================================================
 * APIs Públicas de Inicialização e Ativação
 * ========================================================================== */

void imu_auto_calib_init_defaults(calib_blob_t *out_calib)
{
    if (out_calib == NULL) {
        return;
    }

    memset(out_calib, 0, sizeof(*out_calib));
    out_calib->magic = CALIB_BLOB_MAGIC;
    out_calib->version = CALIB_BLOB_VERSION;

    /* Identidade nominal antes da descoberta 3D em campo */
    out_calib->R_imu_to_body[0][0] = 1.0f;
    out_calib->R_imu_to_body[1][1] = 1.0f;
    out_calib->R_imu_to_body[2][2] = 1.0f;

    out_calib->yaw_axis_chip[0] = 0.0f;
    out_calib->yaw_axis_chip[1] = 0.0f;
    out_calib->yaw_axis_chip[2] = 1.0f;

    out_calib->g_local = GRAVITY_DEFAULT_M_S2;
    out_calib->g_body[0] = 0.0f;
    out_calib->g_body[1] = 0.0f;
    out_calib->g_body[2] = GRAVITY_DEFAULT_M_S2;
    out_calib->gyro_yaw_scale = 1.0f;

    /* Sem posição hardcoded: zero até identificação OLS */
    out_calib->r_imu_m[0] = 0.0f;
    out_calib->r_imu_m[1] = 0.0f;
    out_calib->r_imu_m[2] = 0.0f;

    const calib_ir_curve_t ir_def = {
        .alpha = 160000.0f,
        .beta = 1.90f,
        .c_offset = 2.0f,
        .d0_mm = 12.0f,
        .k_amb = 0.002f,
        .p_crosstalk = 3.0f,
    };
    for (uint32_t i = 0U; i < IR_CH_COUNT; i++) {
        out_calib->ir[i] = ir_def;
    }

    out_calib->wheel_diam_mm = WHEEL_DIAMETER_MM_DEFAULT;
    out_calib->gear_ratio_eff = N20_GEAR_RATIO;
    out_calib->mm_per_count_left = MM_PER_COUNT_DEFAULT;
    out_calib->mm_per_count_right = MM_PER_COUNT_DEFAULT;
    out_calib->ticks_per_cell_left = TICKS_PER_CELL_DEFAULT;
    out_calib->ticks_per_cell_right = TICKS_PER_CELL_DEFAULT;
    out_calib->motor_revs_per_cell = MOTOR_REVS_PER_CELL_DEFAULT;
    out_calib->track_width_mm = TRACK_WIDTH_MM_DEFAULT;
    out_calib->mu_floor = MU_FLOOR_DEFAULT;
    out_calib->calib_flags = 0U;
}

esp_err_t imu_auto_calib_set_active(const calib_blob_t *calib)
{
    if (calib == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!isfinite(calib->g_local) || (calib->g_local < 7.0f) || (calib->g_local > 13.0f)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!imu_math_is_valid_so3(calib->R_imu_to_body, 0.03f)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!isfinite(calib->gyro_yaw_scale) || (calib->gyro_yaw_scale < 0.80f) || (calib->gyro_yaw_scale > 1.20f)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!isfinite(calib->wheel_diam_mm) || (calib->wheel_diam_mm < 10.0f) || (calib->wheel_diam_mm > 150.0f) ||
        !isfinite(calib->gear_ratio_eff) || (calib->gear_ratio_eff < 5.0f) || (calib->gear_ratio_eff > 300.0f) ||
        !isfinite(calib->mm_per_count_left) || (calib->mm_per_count_left < 0.01f) || (calib->mm_per_count_left > 2.0f) ||
        !isfinite(calib->mm_per_count_right) || (calib->mm_per_count_right < 0.01f) || (calib->mm_per_count_right > 2.0f) ||
        !isfinite(calib->track_width_mm) || (calib->track_width_mm < 30.0f) || (calib->track_width_mm > 200.0f)) {
        return ESP_ERR_INVALID_ARG;
    }

    portENTER_CRITICAL(&s_calib_mux);
    memcpy(&s_active_calib, calib, sizeof(s_active_calib));
    s_active_ready = true;
    portEXIT_CRITICAL(&s_calib_mux);
    return ESP_OK;
}

esp_err_t imu_auto_calib_get_active(calib_blob_t *out_calib)
{
    if (out_calib == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    prv_ensure_active_init();
    portENTER_CRITICAL(&s_calib_mux);
    memcpy(out_calib, &s_active_calib, sizeof(*out_calib));
    portEXIT_CRITICAL(&s_calib_mux);
    return ESP_OK;
}

esp_err_t imu_auto_calib_load_or_defaults(calib_blob_t *out_calib)
{
    calib_blob_t loaded;
    esp_err_t err = storage_nvs_load_calib(&loaded);
    if (err == ESP_OK) {
        esp_err_t set_err = imu_auto_calib_set_active(&loaded);
        if (set_err == ESP_OK) {
            if (out_calib != NULL) {
                memcpy(out_calib, &loaded, sizeof(loaded));
            }
            ESP_LOGI(TAG,
                     "Calibracao NVS (calib_v3) carregada: flags=0x%lX yaw=[%.3f,%.3f,%.3f] "
                     "r=[%.4f,%.4f,%.4f]m ticks/cel=%.1f",
                     (unsigned long)loaded.calib_flags,
                     (double)loaded.yaw_axis_chip[0],
                     (double)loaded.yaw_axis_chip[1],
                     (double)loaded.yaw_axis_chip[2],
                     (double)loaded.r_imu_m[0],
                     (double)loaded.r_imu_m[1],
                     (double)loaded.r_imu_m[2],
                     (double)(0.5f * (loaded.ticks_per_cell_left + loaded.ticks_per_cell_right)));
            return ESP_OK;
        }
        err = set_err;
    }

    calib_blob_t def;
    imu_auto_calib_init_defaults(&def);
    (void)imu_auto_calib_set_active(&def);
    if (out_calib != NULL) {
        memcpy(out_calib, &def, sizeof(def));
    }
    ESP_LOGW(TAG, "Usando calibracao padrao N20 100:1 em RAM (NVS: %s)", esp_err_to_name(err));
    return err;
}

void imu_auto_calib_transform_imu(const msg_imu_raw_t *raw,
                                  float out_gyro_body[3],
                                  float out_accel_body[3])
{
    if ((raw == NULL) || (out_gyro_body == NULL) || (out_accel_body == NULL)) {
        return;
    }

    prv_ensure_active_init();
    calib_blob_t c;
    portENTER_CRITICAL(&s_calib_mux);
    memcpy(&c, &s_active_calib, sizeof(c));
    portEXIT_CRITICAL(&s_calib_mux);

    imu_math_transform_sample(&c, raw->gyro_rad_s, raw->accel_m_s2, out_gyro_body, out_accel_body);
}

float imu_auto_calib_eval_ir_mm(ir_channel_t ch, uint16_t raw_prox, uint16_t raw_amb)
{
    if ((uint32_t)ch >= (uint32_t)IR_CH_COUNT) {
        return SENSOR_IR_MAX_VALID_MM;
    }

    prv_ensure_active_init();
    calib_ir_curve_t curve;
    portENTER_CRITICAL(&s_calib_mux);
    curve = s_active_calib.ir[(uint32_t)ch];
    portEXIT_CRITICAL(&s_calib_mux);

    return imu_math_eval_ir_mm(&curve, raw_prox, raw_amb);
}

/* ============================================================================
 * Pipeline Completo de Autocalibração 3D Arbitrária da IMU + IR (4 Fases)
 * ========================================================================== */

/**
 * @brief Fase 1: Captura todas as referências estáticas em repouso (1,2 s):
 *        bias do giroscópio `[bx, by, bz]`, vetor gravidade `[ax, ay, az]` nos 3 eixos
 *        do chip (via Welford online) e baseline dos APDS-9960.
 */
static esp_err_t prv_phase1_static_references(calib_blob_t *calib, float out_a_rest[3])
{
    ESP_LOGI(TAG, "Fase 1: Captura das referencias estaticas (1,2 s) em repouso...");

    msg_imu_raw_t imu = {0};
    msg_ir_dist_t ir = {0};
    int64_t last_imu_ts = 0;

    const int64_t wait_start_us = esp_timer_get_time();
    while ((esp_timer_get_time() - wait_start_us) < 600000LL) {
        if ((topic_bus_peek_imu_raw(&imu) == ESP_OK) && imu.valid) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (!imu.valid) {
        ESP_LOGE(TAG, "Fase 1 falhou: IMU_RAW indisponivel no barramento");
        return ESP_ERR_TIMEOUT;
    }

    for (int attempt = 0; attempt < 2; attempt++) {
        double g_mean[3] = {0.0, 0.0, 0.0};
        double g_m2[3] = {0.0, 0.0, 0.0};
        double a_mean[3] = {0.0, 0.0, 0.0};
        uint32_t n = 0U;

        memset(&s_ir_cap, 0, sizeof(s_ir_cap));
        TickType_t last_wake = xTaskGetTickCount();
        const int64_t t_start_us = esp_timer_get_time();

        while ((esp_timer_get_time() - t_start_us) < ((int64_t)CALIB_REST_DURATION_MS * 1000LL)) {
            if ((topic_bus_peek_imu_raw(&imu) == ESP_OK) && imu.valid && (imu.timestamp_us != last_imu_ts)) {
                last_imu_ts = imu.timestamp_us;
                n++;
                for (int k = 0; k < 3; k++) {
                    const double gx = (double)imu.gyro_rad_s[k];
                    const double dg1 = gx - g_mean[k];
                    g_mean[k] += dg1 / (double)n;
                    const double dg2 = gx - g_mean[k];
                    g_m2[k] += dg1 * dg2;

                    const double ax = (double)imu.accel_m_s2[k];
                    a_mean[k] += (ax - a_mean[k]) / (double)n;
                }
            }

            if (topic_bus_peek_ir_dist(&ir) == ESP_OK) {
                if (ir.left.valid) {
                    const double lp = (double)ir.left.raw_prox;
                    s_ir_cap.sum_left_prox += lp;
                    s_ir_cap.sum_left_sq += lp * lp;
                    s_ir_cap.sum_left_amb += (double)ir.left.raw_ambient;
                    s_ir_cap.cnt_left++;
                }
                if (ir.right.valid) {
                    const double rp = (double)ir.right.raw_prox;
                    s_ir_cap.sum_right_prox += rp;
                    s_ir_cap.sum_right_sq += rp * rp;
                    s_ir_cap.sum_right_amb += (double)ir.right.raw_ambient;
                    s_ir_cap.cnt_right++;
                }
            }

            (void)xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2));
        }

        if (n < 60U) {
            ESP_LOGE(TAG, "Fase 1 falhou: poucas amostras IMU (%lu)", (unsigned long)n);
            return ESP_ERR_TIMEOUT;
        }

        float max_var = 0.0f;
        for (int k = 0; k < 3; k++) {
            const float var_k = (float)(g_m2[k] / (double)(n - 1U));
            if (var_k > max_var) {
                max_var = var_k;
            }
            calib->gyro_bias[k] = (float)g_mean[k];
            out_a_rest[k] = (float)a_mean[k];
        }

        if (max_var < CALIB_REST_MAX_GYRO_VAR) {
            const float g_norm = sqrtf((out_a_rest[0] * out_a_rest[0]) +
                                       (out_a_rest[1] * out_a_rest[1]) +
                                       (out_a_rest[2] * out_a_rest[2]));
            if ((g_norm < 7.5f) || (g_norm > 12.5f)) {
                ESP_LOGE(TAG, "Fase 1 falhou: |g| fora da faixa fisica (%.3f m/s2)", (double)g_norm);
                return ESP_ERR_INVALID_STATE;
            }
            calib->g_local = g_norm;
            ESP_LOGI(TAG,
                     "Fase 1 OK (n=%lu, var=%.2e): bias=[%.4f,%.4f,%.4f] rad/s | a_rest=[%.3f,%.3f,%.3f] (|g|=%.4f)",
                     (unsigned long)n, (double)max_var,
                     (double)calib->gyro_bias[0], (double)calib->gyro_bias[1], (double)calib->gyro_bias[2],
                     (double)out_a_rest[0], (double)out_a_rest[1], (double)out_a_rest[2], (double)g_norm);
            return ESP_OK;
        }

        ESP_LOGW(TAG, "Fase 1 tentativa %d instavel (var=%.2e); repetindo...", attempt + 1, (double)max_var);
    }

    ESP_LOGE(TAG, "Fase 1 falhou: robo nao permaneceu estatico durante captura de referencia");
    return ESP_ERR_INVALID_STATE;
}

/**
 * @brief Fase 2: Executa giros simétricos no próprio eixo (`+90°`, `-180°`, `+90°`) controlados
 *        pelos encoders para descobrir em 3D o eixo de guinada da pista projetado sobre os 3
 *        eixos do chip (`yaw_axis_chip[3]`), seu sinal exato e o fator de escala `gyro_yaw_scale`.
 */
static esp_err_t prv_phase2_discover_yaw_axis_3d(calib_blob_t *calib)
{
    ESP_LOGI(TAG, "Fase 2: Descoberta 3D do vetor de guinada sobre [x, y, z] via giros no proprio eixo (+90/-180/+90 deg)...");

    imu_yaw_axis_acc_t yaw_acc;
    imu_math_yaw_acc_init(&yaw_acc);

    msg_odom_raw_t odom = {0};
    msg_imu_raw_t imu = {0};
    (void)topic_bus_peek_odom_raw(&odom);
    int64_t last_odom_ts = odom.timestamp_us;
    int64_t prev_ticks_l = odom.total_ticks_left;
    int64_t prev_ticks_r = odom.total_ticks_right;
    int64_t last_imu_ts = 0;

    /* Três pernas fechando soma total nula (+90° -> -90° -> 0°): minimiza deriva residual */
    const float leg_targets_rad[3] = { +CALIB_ROTATE_RAD, -CALIB_ROTATE_RAD, 0.0f };
    float theta_enc = 0.0f;
    float s_lin_mm = 0.0f;
    const float track_nom = fmaxf(calib->track_width_mm, 30.0f);

    (void)drv_drv8833_enable(true);

    for (int leg = 0; leg < 3; leg++) {
        const float target_th = leg_targets_rad[leg];
        const int64_t leg_start_us = esp_timer_get_time();
        TickType_t last_wake = xTaskGetTickCount();
        uint32_t settle_ticks = 0U;
        float w_cmd = 0.0f;
        float w_enc_filt = 0.0f;

        while (true) {
            if ((esp_timer_get_time() - leg_start_us) > 2200000LL) {
                ESP_LOGW(TAG, "Fase 2 perna %d: timeout parcial (theta_enc=%.2f rad)", leg + 1, (double)theta_enc);
                break;
            }

            float v_enc = 0.0f;
            float w_enc_raw = 0.0f;
            if ((topic_bus_peek_odom_raw(&odom) == ESP_OK) && (odom.timestamp_us != last_odom_ts)) {
                last_odom_ts = odom.timestamp_us;
                const int64_t diff_l = odom.total_ticks_left - prev_ticks_l;
                const int64_t diff_r = odom.total_ticks_right - prev_ticks_r;
                const int32_t d_l = ((diff_l >= -10000LL) && (diff_l <= 10000LL))
                                        ? (int32_t)diff_l : odom.delta_ticks_left;
                const int32_t d_r = ((diff_r >= -10000LL) && (diff_r <= 10000LL))
                                        ? (int32_t)diff_r : odom.delta_ticks_right;
                prev_ticks_l = odom.total_ticks_left;
                prev_ticks_r = odom.total_ticks_right;

                const float dl_mm = (float)d_l * calib->mm_per_count_left;
                const float dr_mm = (float)d_r * calib->mm_per_count_right;
                const float ds = 0.5f * (dl_mm + dr_mm);
                const float dth = (dr_mm - dl_mm) / track_nom;
                s_lin_mm += ds;
                theta_enc += dth;
                v_enc = 0.5f * (odom.vel_left_mm_s + odom.vel_right_mm_s);
                w_enc_raw = (odom.vel_right_mm_s - odom.vel_left_mm_s) / track_nom;
                w_enc_filt += 0.30f * (w_enc_raw - w_enc_filt);
            } else {
                v_enc = 0.5f * (odom.vel_left_mm_s + odom.vel_right_mm_s);
                w_enc_raw = (odom.vel_right_mm_s - odom.vel_left_mm_s) / track_nom;
                w_enc_filt += 0.15f * (w_enc_raw - w_enc_filt);
            }

            if ((topic_bus_peek_imu_raw(&imu) == ESP_OK) && imu.valid && (imu.timestamp_us != last_imu_ts)) {
                last_imu_ts = imu.timestamp_us;
                imu_math_yaw_acc_push(&yaw_acc, imu.gyro_rad_s, calib->gyro_bias, w_enc_filt);
            }

            const float err_th = target_th - theta_enc;
            if (fabsf(err_th) < 0.025f) {
                settle_ticks++;
                if (settle_ticks >= 25U) {
                    break;
                }
            } else {
                settle_ticks = 0U;
            }

            /* Perfil trapezoidal angular controlado exclusivamente por encoders na Fase 2,
             * pois a matriz R_imu_to_body ainda está sendo descoberta neste exato momento! */
            const float w_lim = 3.2f;
            const float alpha_lim = 14.0f;
            float w_mag = fminf(w_lim, sqrtf(2.0f * alpha_lim * fabsf(err_th)));
            if (fabsf(err_th) < 0.02f) {
                w_mag = 0.0f;
            }
            const float w_goal = (err_th >= 0.0f) ? w_mag : -w_mag;
            const float dw = alpha_lim * 0.002f;
            if (w_cmd < w_goal) {
                w_cmd = fminf(w_goal, w_cmd + dw);
            } else {
                w_cmd = fmaxf(w_goal, w_cmd - dw);
            }

            /* Trava linear mantendo o robô girando exatamente sobre o próprio eixo */
            const float u_lin = prv_clampf((-0.008f * s_lin_mm) - (0.0015f * v_enc), -0.18f, 0.18f);
            const float v_rot = 0.5f * track_nom * w_cmd;
            const float u_rot_ff = prv_calib_motor_ff(v_rot);
            const float u_rot_fb = KP_OMEGA_INIT * (w_cmd - w_enc_filt);
            const float u_l = prv_clampf(u_lin - (u_rot_ff + u_rot_fb), -0.65f, 0.65f);
            const float u_r = prv_clampf(u_lin + (u_rot_ff + u_rot_fb), -0.65f, 0.65f);
            (void)drv_drv8833_set_motors(u_l, u_r);

            (void)xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2));
        }

        (void)drv_drv8833_brake_all();
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    float yaw_axis[3] = {0.0f, 0.0f, 1.0f};
    float yaw_scale = 1.0f;
    if (!imu_math_solve_yaw_axis_3d(&yaw_acc, yaw_axis, &yaw_scale)) {
        (void)drv_drv8833_enable(false);
        ESP_LOGE(TAG, "Fase 2 falhou: excitacao giroscopica insuficiente para descobrir eixo de guinada 3D");
        return ESP_ERR_INVALID_STATE;
    }

    calib->yaw_axis_chip[0] = yaw_axis[0];
    calib->yaw_axis_chip[1] = yaw_axis[1];
    calib->yaw_axis_chip[2] = yaw_axis[2];
    calib->gyro_yaw_scale = prv_clampf(yaw_scale, 0.85f, 1.15f);

    ESP_LOGI(TAG, "Fase 2 OK (%lu amostras): yaw_axis_chip=[%.4f, %.4f, %.4f], gyro_yaw_scale=%.4f",
             (unsigned long)yaw_acc.sample_count,
             (double)yaw_axis[0], (double)yaw_axis[1], (double)yaw_axis[2],
             (double)calib->gyro_yaw_scale);
    return ESP_OK;
}

/**
 * @brief Fase 3: Executa pulso linear ±70 mm (mantendo rumo usando `yaw_axis_chip` já
 *        descoberto) para identificar `+x_b`, construir `R_imu_to_body ∈ SO(3)` e `g_body[3]`,
 *        e depois realiza giros puros para identificar a posição 3D arbitrária `r_imu_m`.
 */
static esp_err_t prv_phase3_linear_and_lever_3d(calib_blob_t *calib, const float a_rest[3])
{
    ESP_LOGI(TAG, "Fase 3A: Pulso linear +-70 mm para construir SO(3) e capturar amostra IR frontal...");

    const float zb[3] = {
        calib->yaw_axis_chip[0],
        calib->yaw_axis_chip[1],
        calib->yaw_axis_chip[2],
    };

    msg_odom_raw_t odom = {0};
    msg_imu_raw_t imu = {0};
    msg_ir_dist_t ir = {0};
    (void)topic_bus_peek_odom_raw(&odom);
    (void)topic_bus_peek_ir_dist(&ir);

    const bool front_blocked_close = (ir.front.valid && ((ir.front.dist_mm < 55.0f) || (ir.front.raw_prox > 165U)));
    const float targets_mm[2] = {
        front_blocked_close ? -CALIB_LINEAR_PULSE_MM : +CALIB_LINEAR_PULSE_MM,
        0.0f
    };

    s_ir_cap.count = 0U;

    float s_rel_mm = 0.0f;
    float theta_yaw = 0.0f;
    int64_t last_odom_ts = odom.timestamp_us;
    int64_t prev_ticks_l = odom.total_ticks_left;
    int64_t prev_ticks_r = odom.total_ticks_right;
    int64_t last_imu_ts = 0;

    float v_enc_prev = 0.0f;
    float a_enc_lpf = 0.0f;
    float a_horiz_lpf[3] = {0.0f, 0.0f, 0.0f};
    double corr_dx[3] = {0.0, 0.0, 0.0};
    double sum_a_enc2 = 0.0;
    uint32_t imu_samples_lin = 0U;
    float wz_yaw_cur = 0.0f;

    (void)drv_drv8833_enable(true);

    for (int leg = 0; leg < 2; leg++) {
        const float target_s = targets_mm[leg];
        const int64_t leg_start_us = esp_timer_get_time();
        TickType_t last_wake = xTaskGetTickCount();
        float v_cmd = 0.0f;
        uint32_t settle_ticks = 0U;

        while (true) {
            if ((esp_timer_get_time() - leg_start_us) > 2000000LL) {
                if ((fabsf(s_rel_mm) < 10.0f) && (leg == 0)) {
                    (void)drv_drv8833_brake_all();
                    (void)drv_drv8833_enable(false);
                    ESP_LOGE(TAG, "Fase 3A falhou: encoders nao responderam ao comando linear");
                    return ESP_ERR_TIMEOUT;
                }
                break;
            }

            if ((topic_bus_peek_odom_raw(&odom) == ESP_OK) && (odom.timestamp_us != last_odom_ts)) {
                last_odom_ts = odom.timestamp_us;
                const int64_t diff_l = odom.total_ticks_left - prev_ticks_l;
                const int64_t diff_r = odom.total_ticks_right - prev_ticks_r;
                const int32_t d_l = ((diff_l >= -10000LL) && (diff_l <= 10000LL))
                                        ? (int32_t)diff_l : odom.delta_ticks_left;
                const int32_t d_r = ((diff_r >= -10000LL) && (diff_r <= 10000LL))
                                        ? (int32_t)diff_r : odom.delta_ticks_right;
                prev_ticks_l = odom.total_ticks_left;
                prev_ticks_r = odom.total_ticks_right;

                s_rel_mm += 0.5f * (((float)d_l * calib->mm_per_count_left) +
                                    ((float)d_r * calib->mm_per_count_right));
            }
            (void)topic_bus_peek_ir_dist(&ir);

            const float err_s = target_s - s_rel_mm;
            if ((err_s > 0.0f) && ir.front.valid &&
                ((ir.front.dist_mm < FRONT_STOP_DIST_MM) || (ir.front.raw_prox > 220U))) {
                ESP_LOGW(TAG, "Fase 3A: trava frontal IR acionada em d=%.1f mm", (double)ir.front.dist_mm);
                break;
            }

            if (fabsf(err_s) < 2.0f) {
                settle_ticks++;
                if (settle_ticks >= 25U) {
                    break;
                }
            } else {
                settle_ticks = 0U;
            }

            const float v_limit = 220.0f;
            const float a_lim = 1100.0f;
            float v_mag = fminf(v_limit, sqrtf(2.0f * a_lim * fabsf(err_s)));
            if (fabsf(err_s) < 1.5f) {
                v_mag = 0.0f;
            }
            const float v_goal = (err_s >= 0.0f) ? v_mag : -v_mag;
            const float dv = a_lim * 0.002f;
            if (v_cmd < v_goal) {
                v_cmd = fminf(v_goal, v_cmd + dv);
            } else {
                v_cmd = fmaxf(v_goal, v_cmd - dv);
            }

            const float v_enc = 0.5f * (odom.vel_left_mm_s + odom.vel_right_mm_s);
            if ((topic_bus_peek_imu_raw(&imu) == ESP_OK) && imu.valid && (imu.timestamp_us != last_imu_ts)) {
                float dt_imu = (last_imu_ts > 0) ? ((float)(imu.timestamp_us - last_imu_ts) * 1e-6f) : 0.0025f;
                dt_imu = prv_clampf(dt_imu, 0.001f, 0.015f);
                last_imu_ts = imu.timestamp_us;
                imu_samples_lin++;

                /* Projeta giro sobre yaw_axis_chip já descoberto na Fase 2 para manter linha reta perfeita */
                wz_yaw_cur = (((imu.gyro_rad_s[0] - calib->gyro_bias[0]) * zb[0]) +
                              ((imu.gyro_rad_s[1] - calib->gyro_bias[1]) * zb[1]) +
                              ((imu.gyro_rad_s[2] - calib->gyro_bias[2]) * zb[2])) * calib->gyro_yaw_scale;
                theta_yaw += wz_yaw_cur * dt_imu;

                const float alpha_lpf = (2.0f * CALIB_PI_F * 12.0f * dt_imu)
                                      / (1.0f + (2.0f * CALIB_PI_F * 12.0f * dt_imu));
                const float a_enc_raw = ((v_enc - v_enc_prev) / dt_imu) * 0.001f;
                v_enc_prev = v_enc;
                a_enc_lpf += alpha_lpf * (a_enc_raw - a_enc_lpf);

                const float a_delta[3] = {
                    imu.accel_m_s2[0] - a_rest[0],
                    imu.accel_m_s2[1] - a_rest[1],
                    imu.accel_m_s2[2] - a_rest[2],
                };
                const float proj_z = (a_delta[0] * zb[0]) + (a_delta[1] * zb[1]) + (a_delta[2] * zb[2]);
                for (int k = 0; k < 3; k++) {
                    const float a_h = a_delta[k] - (proj_z * zb[k]);
                    a_horiz_lpf[k] += alpha_lpf * (a_h - a_horiz_lpf[k]);
                    corr_dx[k] += (double)a_enc_lpf * (double)a_horiz_lpf[k];
                }
                sum_a_enc2 += (double)a_enc_lpf * (double)a_enc_lpf;

                if ((s_ir_cap.count < CALIB_IR_MAX_SAMPLES) && ir.front.valid) {
                    const uint16_t idx = s_ir_cap.count++;
                    s_ir_cap.s_mm[idx] = s_rel_mm;
                    s_ir_cap.front_prox[idx] = ir.front.raw_prox;
                    s_ir_cap.front_amb[idx] = ir.front.raw_ambient;
                    s_ir_cap.front_valid[idx] = true;
                }
            }

            const float w_hold = prv_clampf((-KP_HEADING_INIT * theta_yaw) - (KD_HEADING_INIT * wz_yaw_cur),
                                            -2.5f, 2.5f);
            const float u_lin = prv_calib_motor_ff(v_cmd) + (KP_VEL_LIN_INIT * (v_cmd - v_enc));
            const float u_rot = (KP_OMEGA_INIT * (w_hold - wz_yaw_cur));
            (void)drv_drv8833_set_motors(prv_clampf(u_lin - u_rot, -0.65f, 0.65f),
                                         prv_clampf(u_lin + u_rot, -0.65f, 0.65f));

            (void)xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2));
        }

        (void)drv_drv8833_brake_all();
        vTaskDelay(pdMS_TO_TICKS(120));
    }

    const float corr_f[3] = { (float)corr_dx[0], (float)corr_dx[1], (float)corr_dx[2] };
    const double corr_norm = sqrt((corr_dx[0] * corr_dx[0]) + (corr_dx[1] * corr_dx[1]) + (corr_dx[2] * corr_dx[2]));
    const double corr_gain = (sum_a_enc2 > 1e-3) ? (corr_norm / sum_a_enc2) : 0.0;
    if ((imu_samples_lin < 20U) || (sum_a_enc2 < 3.0) || (corr_gain < 0.20)) {
        (void)drv_drv8833_enable(false);
        ESP_LOGE(TAG, "Fase 3A falhou: aceleracao linear nao observada na IMU (gain=%.3f, E_enc=%.2f)",
                 corr_gain, sum_a_enc2);
        return ESP_ERR_INVALID_STATE;
    }

    if (!imu_math_build_so3_from_axes(zb, corr_f, a_rest, calib->R_imu_to_body, calib->g_body)) {
        (void)drv_drv8833_enable(false);
        ESP_LOGE(TAG, "Fase 3A falhou: eixos colineares ao montar SO(3)");
        return ESP_ERR_INVALID_STATE;
    }
    calib->calib_flags |= CALIB_FLAG_IMU_3D;

    ESP_LOGI(TAG,
             "Fase 3A OK: x_b=[%.3f,%.3f,%.3f] y_b=[%.3f,%.3f,%.3f] z_b=[%.3f,%.3f,%.3f] g_body=[%.3f,%.3f,%.3f]",
             (double)calib->R_imu_to_body[0][0], (double)calib->R_imu_to_body[0][1], (double)calib->R_imu_to_body[0][2],
             (double)calib->R_imu_to_body[1][0], (double)calib->R_imu_to_body[1][1], (double)calib->R_imu_to_body[1][2],
             (double)calib->R_imu_to_body[2][0], (double)calib->R_imu_to_body[2][1], (double)calib->R_imu_to_body[2][2],
             (double)calib->g_body[0], (double)calib->g_body[1], (double)calib->g_body[2]);

    /* Fase 3B: Agora com SO(3) pronta, executa rotação limpa +-90 deg para OLS puro de r_imu_m */
    ESP_LOGI(TAG, "Fase 3B: Rotacao in-place +-90 deg para OLS puro da posicao 3D r_imu_m...");

    imu_lever_arm_acc_t lever_acc;
    imu_math_lever_acc_init(&lever_acc);

    float w_hist[CALIB_SG_LEN][3] = { {0.0f} };
    float a_hist[CALIB_SG_LEN][3] = { {0.0f} };
    float dt_hist[CALIB_SG_LEN] = { 0.0f };
    uint32_t sg_fill = 0U;

    const float rot_targets[2] = { +CALIB_ROTATE_RAD, 0.0f };
    float theta_imu = 0.0f;
    float s_lin_rot = 0.0f;
    last_imu_ts = 0;
    prev_ticks_l = odom.total_ticks_left;
    prev_ticks_r = odom.total_ticks_right;

    for (int leg = 0; leg < 2; leg++) {
        const float target_th = rot_targets[leg];
        const int64_t leg_start_us = esp_timer_get_time();
        TickType_t last_wake = xTaskGetTickCount();
        uint32_t settle_ticks = 0U;
        float w_cmd = 0.0f;
        float wz_cur = 0.0f;

        while (true) {
            if ((esp_timer_get_time() - leg_start_us) > 2000000LL) {
                break;
            }

            float v_enc = 0.0f;
            if ((topic_bus_peek_odom_raw(&odom) == ESP_OK) && (odom.timestamp_us != last_odom_ts)) {
                last_odom_ts = odom.timestamp_us;
                const int64_t diff_l = odom.total_ticks_left - prev_ticks_l;
                const int64_t diff_r = odom.total_ticks_right - prev_ticks_r;
                const int32_t d_l = ((diff_l >= -10000LL) && (diff_l <= 10000LL))
                                        ? (int32_t)diff_l : odom.delta_ticks_left;
                const int32_t d_r = ((diff_r >= -10000LL) && (diff_r <= 10000LL))
                                        ? (int32_t)diff_r : odom.delta_ticks_right;
                prev_ticks_l = odom.total_ticks_left;
                prev_ticks_r = odom.total_ticks_right;

                s_lin_rot += 0.5f * (((float)d_l * calib->mm_per_count_left) +
                                     ((float)d_r * calib->mm_per_count_right));
                v_enc = 0.5f * (odom.vel_left_mm_s + odom.vel_right_mm_s);
            } else {
                v_enc = 0.5f * (odom.vel_left_mm_s + odom.vel_right_mm_s);
            }

            if ((topic_bus_peek_imu_raw(&imu) == ESP_OK) && imu.valid && (imu.timestamp_us != last_imu_ts)) {
                float dt_imu = (last_imu_ts > 0) ? ((float)(imu.timestamp_us - last_imu_ts) * 1e-6f) : 0.0025f;
                dt_imu = prv_clampf(dt_imu, 0.001f, 0.015f);
                last_imu_ts = imu.timestamp_us;

                float w_body[3], a_body[3];
                imu_math_transform_sample(calib, imu.gyro_rad_s, imu.accel_m_s2, w_body, a_body);
                wz_cur = w_body[2];
                theta_imu += wz_cur * dt_imu;

                for (uint32_t j = 0U; j < (CALIB_SG_LEN - 1U); j++) {
                    memcpy(w_hist[j], w_hist[j + 1U], sizeof(w_hist[0]));
                    memcpy(a_hist[j], a_hist[j + 1U], sizeof(a_hist[0]));
                    dt_hist[j] = dt_hist[j + 1U];
                }
                memcpy(w_hist[4], w_body, sizeof(w_body));
                memcpy(a_hist[4], a_body, sizeof(a_body));
                dt_hist[4] = dt_imu;
                if (sg_fill < CALIB_SG_LEN) {
                    sg_fill++;
                }

                if (sg_fill >= CALIB_SG_LEN) {
                    const float dt_avg = 0.2f * (dt_hist[0] + dt_hist[1] + dt_hist[2] + dt_hist[3] + dt_hist[4]);
                    const float denom = 10.0f * fmaxf(dt_avg, 1e-4f);
                    const float alpha_y = (-2.0f * w_hist[0][1] - w_hist[1][1] + w_hist[3][1] + 2.0f * w_hist[4][1]) / denom;
                    const float alpha_z = (-2.0f * w_hist[0][2] - w_hist[1][2] + w_hist[3][2] + 2.0f * w_hist[4][2]) / denom;
                    imu_math_lever_acc_push(&lever_acc, a_hist[2], w_hist[2], alpha_z, alpha_y, 0.0f);
                }
            }

            const float err_th = target_th - theta_imu;
            if (fabsf(err_th) < 0.025f) {
                settle_ticks++;
                if (settle_ticks >= 25U) {
                    break;
                }
            } else {
                settle_ticks = 0U;
            }

            const float w_lim = 4.0f;
            const float alpha_lim = 20.0f;
            float w_mag = fminf(w_lim, sqrtf(2.0f * alpha_lim * fabsf(err_th)));
            if (fabsf(err_th) < 0.02f) {
                w_mag = 0.0f;
            }
            const float w_goal = (err_th >= 0.0f) ? w_mag : -w_mag;
            const float dw = alpha_lim * 0.002f;
            if (w_cmd < w_goal) {
                w_cmd = fminf(w_goal, w_cmd + dw);
            } else {
                w_cmd = fmaxf(w_goal, w_cmd - dw);
            }

            const float u_lin = prv_clampf((-0.008f * s_lin_rot) - (0.0015f * v_enc), -0.18f, 0.18f);
            const float v_wheel = 0.5f * calib->track_width_mm * w_cmd;
            const float u_rot = prv_calib_motor_ff(v_wheel) + (KP_OMEGA_INIT * (w_cmd - wz_cur));
            (void)drv_drv8833_set_motors(prv_clampf(u_lin - u_rot, -0.65f, 0.65f),
                                         prv_clampf(u_lin + u_rot, -0.65f, 0.65f));

            (void)xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2));
        }

        (void)drv_drv8833_brake_all();
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    if (imu_math_solve_lever_arm_3d(&lever_acc, calib->r_imu_m)) {
        calib->calib_flags |= CALIB_FLAG_LEVER_3D;
        ESP_LOGI(TAG, "Fase 3B OK: r_imu_m=[%.4f, %.4f, %.4f] m (OLS puro, D=%.2f)",
                 (double)calib->r_imu_m[0], (double)calib->r_imu_m[1],
                 (double)calib->r_imu_m[2], lever_acc.sum_D_xy);
    } else {
        ESP_LOGW(TAG, "Fase 3B: excitacao angular baixa para alavanca (r_imu_m=[0,0,0])");
    }

    return ESP_OK;
}

/**
 * @brief Fase 4: Calibra os 3 sensores APDS-9960 via Levenberg-Marquardt (frontal dinâmico)
 *        e ganho estático em célula padrão (`165 mm ± 5 mm`).
 */
static void prv_phase4_ir_calibration(calib_blob_t *calib)
{
    ESP_LOGI(TAG, "Fase 4: Calibracao nao-linear Levenberg-Marquardt dos APDS-9960 (tolerancia 5 mm)...");

    /* 4A. Canal Frontal durante varredura linear da Fase 3A */
    if (s_ir_cap.count >= 12U) {
        float s_min = 1e6f, s_max = -1e6f;
        float p_at_min_s = 0.0f, p_at_max_s = 0.0f;
        uint16_t p_min_raw = 65535U, p_max_raw = 0U;

        for (uint16_t i = 0U; i < s_ir_cap.count; i++) {
            if (!s_ir_cap.front_valid[i]) {
                continue;
            }
            if (s_ir_cap.s_mm[i] < s_min) {
                s_min = s_ir_cap.s_mm[i];
                p_at_min_s = (float)s_ir_cap.front_prox[i];
            }
            if (s_ir_cap.s_mm[i] > s_max) {
                s_max = s_ir_cap.s_mm[i];
                p_at_max_s = (float)s_ir_cap.front_prox[i];
            }
            if (s_ir_cap.front_prox[i] < p_min_raw) {
                p_min_raw = s_ir_cap.front_prox[i];
            }
            if (s_ir_cap.front_prox[i] > p_max_raw) {
                p_max_raw = s_ir_cap.front_prox[i];
            }
        }

        const float span_s = s_max - s_min;
        const float p_base = calib->ir[CALIB_IR_IDX_FRONT].c_offset + calib->ir[CALIB_IR_IDX_FRONT].p_crosstalk;
        const float p1 = fmaxf(p_at_min_s - p_base, 1.0f);
        const float p2 = fmaxf(p_at_max_s - p_base, 1.0f);

        if ((span_s > 25.0f) && ((p_max_raw - p_min_raw) >= 12U) && (p2 > (p1 * 1.15f)) && (p_max_raw < 252U)) {
            const float ratio = sqrtf(p2 / p1);
            const float d0 = calib->ir[CALIB_IR_IDX_FRONT].d0_mm;
            const float D_est = (ratio * s_max - s_min) / fmaxf(ratio - 1.0f, 0.05f);
            const float d_ref = prv_clampf(D_est - d0, 25.0f, 200.0f);

            static imu_math_ir_sample_t lm_pts[CALIB_IR_MAX_SAMPLES];
            uint32_t lm_n = 0U;
            for (uint16_t i = 0U; i < s_ir_cap.count; i++) {
                if (!s_ir_cap.front_valid[i]) {
                    continue;
                }
                const float d_i = d_ref - s_ir_cap.s_mm[i];
                if ((d_i >= 8.0f) && (d_i <= 210.0f)) {
                    lm_pts[lm_n].dist_mm = d_i;
                    lm_pts[lm_n].raw_prox = s_ir_cap.front_prox[i];
                    lm_pts[lm_n].raw_ambient = s_ir_cap.front_amb[i];
                    lm_n++;
                }
            }
            if (imu_math_fit_ir_curve_lm(&calib->ir[CALIB_IR_IDX_FRONT], lm_pts, lm_n, 10U)) {
                calib->calib_flags |= CALIB_FLAG_IR_CURVE;
                ESP_LOGI(TAG, "Fase 4 Frontal LM OK (%lu pts): alpha=%.1f beta=%.3f c_off=%.2f",
                         (unsigned long)lm_n,
                         (double)calib->ir[CALIB_IR_IDX_FRONT].alpha,
                         (double)calib->ir[CALIB_IR_IDX_FRONT].beta,
                         (double)calib->ir[CALIB_IR_IDX_FRONT].c_offset);
            }
        } else {
            ESP_LOGW(TAG, "Fase 4 Frontal: sem parede proxima na frente (padrao preservado)");
        }
    }

    /* 4B. Canais Laterais (leitura estática em célula padrão 165,0 mm ± 5 mm) */
    const float d_nom_side = (0.5f * MAZE_FREE_GAP_NOMINAL_MM) - W_SIDE_MM; /* 46,5 mm nominal */
    for (int side = 0; side < 2; side++) {
        const uint32_t idx = (side == 0) ? CALIB_IR_IDX_LEFT : CALIB_IR_IDX_RIGHT;
        const uint32_t cnt = (side == 0) ? s_ir_cap.cnt_left : s_ir_cap.cnt_right;
        const double sum_p = (side == 0) ? s_ir_cap.sum_left_prox : s_ir_cap.sum_right_prox;
        const double sum_sq = (side == 0) ? s_ir_cap.sum_left_sq : s_ir_cap.sum_right_sq;
        const double sum_a = (side == 0) ? s_ir_cap.sum_left_amb : s_ir_cap.sum_right_amb;

        if (cnt < 20U) {
            continue;
        }
        const float mean_p = (float)(sum_p / (double)cnt);
        const float var_p = (float)((sum_sq / (double)cnt) - ((double)mean_p * (double)mean_p));
        const float mean_a = (float)(sum_a / (double)cnt);

        if ((mean_p >= 18.0f) && (mean_p <= 245.0f) && (var_p < 120.0f)) {
            if (imu_math_calibrate_ir_gain_at_distance(&calib->ir[idx], d_nom_side, mean_p, mean_a)) {
                calib->calib_flags |= CALIB_FLAG_IR_CURVE;
                ESP_LOGI(TAG, "Fase 4 Lateral %s OK (d_nom=%.1f mm): prox=%.1f -> alpha=%.1f",
                         (side == 0) ? "ESQ" : "DIR", (double)d_nom_side,
                         (double)mean_p, (double)calib->ir[idx].alpha);
            }
        } else {
            ESP_LOGW(TAG, "Fase 4 Lateral %s: sem parede lateral na celula (prox=%.1f)",
                     (side == 0) ? "ESQ" : "DIR", (double)mean_p);
        }
    }
}

esp_err_t imu_auto_calib_run(calib_blob_t *out_calib)
{
    esp_err_t err = prv_take_run_mutex();
    if (err != ESP_OK) {
        return err;
    }

    /* Preserva calibracoes longas de roda ('c') e crosstalk ('k') ja existentes */
    calib_blob_t prev_calib;
    (void)imu_auto_calib_get_active(&prev_calib);

    calib_blob_t calib;
    imu_auto_calib_init_defaults(&calib);
    if (isfinite(prev_calib.wheel_diam_mm) && (prev_calib.wheel_diam_mm >= 10.0f) && (prev_calib.wheel_diam_mm <= 150.0f)) {
        calib.wheel_diam_mm = prev_calib.wheel_diam_mm;
    }
    if (isfinite(prev_calib.gear_ratio_eff) && (prev_calib.gear_ratio_eff >= 5.0f) && (prev_calib.gear_ratio_eff <= 300.0f)) {
        calib.gear_ratio_eff = prev_calib.gear_ratio_eff;
    }
    if (isfinite(prev_calib.mm_per_count_left) && (prev_calib.mm_per_count_left >= 0.01f) && (prev_calib.mm_per_count_left <= 2.0f) &&
        isfinite(prev_calib.mm_per_count_right) && (prev_calib.mm_per_count_right >= 0.01f) && (prev_calib.mm_per_count_right <= 2.0f)) {
        calib.mm_per_count_left = prev_calib.mm_per_count_left;
        calib.mm_per_count_right = prev_calib.mm_per_count_right;
        calib.ticks_per_cell_left = prev_calib.ticks_per_cell_left;
        calib.ticks_per_cell_right = prev_calib.ticks_per_cell_right;
        calib.motor_revs_per_cell = prev_calib.motor_revs_per_cell;
    }
    for (uint32_t i = 0U; i < IR_CH_COUNT; i++) {
        if (isfinite(prev_calib.ir[i].p_crosstalk) && (prev_calib.ir[i].p_crosstalk >= 0.0f) && (prev_calib.ir[i].p_crosstalk <= 120.0f)) {
            calib.ir[i].p_crosstalk = prev_calib.ir[i].p_crosstalk;
        }
    }
    calib.calib_flags = prev_calib.calib_flags & (CALIB_FLAG_WHEELS_LONG | CALIB_FLAG_IR_XTALK);

    float a_rest[3] = {0.0f, 0.0f, GRAVITY_DEFAULT_M_S2};
    (void)drv_drv8833_brake_all();
    (void)drv_drv8833_enable(false);

    err = prv_phase1_static_references(&calib, a_rest);
    if (err == ESP_OK) {
        err = prv_phase2_discover_yaw_axis_3d(&calib);
    }
    if (err == ESP_OK) {
        err = prv_phase3_linear_and_lever_3d(&calib, a_rest);
    }
    if (err == ESP_OK) {
        prv_phase4_ir_calibration(&calib);
        (void)imu_auto_calib_set_active(&calib);
        const esp_err_t nvs_err = storage_nvs_save_calib(&calib);
        if (nvs_err != ESP_OK) {
            ESP_LOGW(TAG, "Calibracao 3D ativa em RAM, mas falha ao gravar na NVS: %s", esp_err_to_name(nvs_err));
        }
        if (out_calib != NULL) {
            memcpy(out_calib, &calib, sizeof(calib));
        }
    }

    (void)drv_drv8833_brake_all();
    (void)drv_drv8833_enable(false);
    xSemaphoreGive(s_run_mutex);
    return err;
}

/* ============================================================================
 * Calibração APDS-9960 (Crosstalk + Referência em Célula 165 mm ± 5 mm)
 * ========================================================================== */

esp_err_t imu_auto_calib_measure_ir_crosstalk(calib_blob_t *out_calib)
{
    esp_err_t err = prv_take_run_mutex();
    if (err != ESP_OK) {
        return err;
    }

    calib_blob_t calib;
    (void)imu_auto_calib_get_active(&calib);

    float sum_prox[IR_CH_COUNT] = {0.0f, 0.0f, 0.0f};
    float sum_amb[IR_CH_COUNT] = {0.0f, 0.0f, 0.0f};
    uint32_t cnt[IR_CH_COUNT] = {0U, 0U, 0U};
    int64_t last_ts[IR_CH_COUNT] = {0, 0, 0};

    msg_ir_dist_t ir = {0};
    const int64_t start_us = esp_timer_get_time();

    while ((esp_timer_get_time() - start_us) < 1000000LL) {
        if (topic_bus_peek_ir_dist(&ir) == ESP_OK) {
            const ir_sample_t *ch_samples[IR_CH_COUNT] = { &ir.front, &ir.left, &ir.right };
            for (uint32_t ch = 0U; ch < IR_CH_COUNT; ch++) {
                const ir_sample_t *s = ch_samples[ch];
                if ((s->timestamp_us > 0) && (s->timestamp_us != last_ts[ch])) {
                    last_ts[ch] = s->timestamp_us;
                    sum_prox[ch] += (float)s->raw_prox;
                    sum_amb[ch] += (float)s->raw_ambient;
                    cnt[ch]++;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    static const char *const k_ch_names[IR_CH_COUNT] = { "FRONT", "LEFT", "RIGHT" };
    for (uint32_t ch = 0U; ch < IR_CH_COUNT; ch++) {
        if (cnt[ch] < 10U) {
            ESP_LOGW(TAG, "Crosstalk IR [%s]: poucas amostras (%lu < 10); mantendo p_crosstalk=%.2f",
                     k_ch_names[ch], (unsigned long)cnt[ch], (double)calib.ir[ch].p_crosstalk);
            continue;
        }
        const float mean_prox = sum_prox[ch] / (float)cnt[ch];
        const float mean_amb = sum_amb[ch] / (float)cnt[ch];
        if (mean_prox >= 230.0f) {
            ESP_LOGW(TAG, "Crosstalk IR [%s]: reflexo/saturacao excessiva (prox=%.1f >= 230)",
                     k_ch_names[ch], (double)mean_prox);
            continue;
        }
        calib.ir[ch].p_crosstalk = prv_clampf(mean_prox - calib.ir[ch].c_offset - (calib.ir[ch].k_amb * mean_amb),
                                              0.0f, 120.0f);
        ESP_LOGI(TAG, "Crosstalk IR [%s]: prox=%.2f amb=%.2f -> p_crosstalk=%.2f",
                 k_ch_names[ch], (double)mean_prox, (double)mean_amb, (double)calib.ir[ch].p_crosstalk);
    }

    calib.calib_flags |= CALIB_FLAG_IR_XTALK;
    err = imu_auto_calib_set_active(&calib);
    if (err == ESP_OK) {
        (void)storage_nvs_save_calib(&calib);
    }
    if (out_calib != NULL) {
        memcpy(out_calib, &calib, sizeof(calib));
    }

    xSemaphoreGive(s_run_mutex);
    return err;
}

esp_err_t imu_auto_calib_calibrate_ir_cell_ref(calib_blob_t *out_calib)
{
    esp_err_t err = prv_take_run_mutex();
    if (err != ESP_OK) {
        return err;
    }

    calib_blob_t calib;
    (void)imu_auto_calib_get_active(&calib);

    double sp[IR_CH_COUNT] = {0.0, 0.0, 0.0};
    double sa[IR_CH_COUNT] = {0.0, 0.0, 0.0};
    uint32_t cnt[IR_CH_COUNT] = {0U, 0U, 0U};
    int64_t last_ts[IR_CH_COUNT] = {0, 0, 0};

    msg_ir_dist_t ir = {0};
    const int64_t t0 = esp_timer_get_time();
    while ((esp_timer_get_time() - t0) < 800000LL) {
        if (topic_bus_peek_ir_dist(&ir) == ESP_OK) {
            const ir_sample_t *s_arr[IR_CH_COUNT] = { &ir.front, &ir.left, &ir.right };
            for (uint32_t ch = 0U; ch < IR_CH_COUNT; ch++) {
                if (s_arr[ch]->valid && (s_arr[ch]->timestamp_us != last_ts[ch])) {
                    last_ts[ch] = s_arr[ch]->timestamp_us;
                    sp[ch] += (double)s_arr[ch]->raw_prox;
                    sa[ch] += (double)s_arr[ch]->raw_ambient;
                    cnt[ch]++;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    const float d_ref_arr[IR_CH_COUNT] = {
        (0.5f * MAZE_FREE_GAP_NOMINAL_MM) - L_FRONT_MM, /* Frontal no centro da célula: 82,5 - 68,0 = 14,5 mm */
        (0.5f * MAZE_FREE_GAP_NOMINAL_MM) - W_SIDE_MM,  /* Esquerdo no centro: 82,5 - 36,0 = 46,5 mm */
        (0.5f * MAZE_FREE_GAP_NOMINAL_MM) - W_SIDE_MM   /* Direito no centro: 82,5 - 36,0 = 46,5 mm */
    };
    static const char *const k_names[IR_CH_COUNT] = { "FRONT", "LEFT", "RIGHT" };

    for (uint32_t ch = 0U; ch < IR_CH_COUNT; ch++) {
        if (cnt[ch] < 15U) {
            ESP_LOGW(TAG, "Ref IR [%s]: offline ou sem amostras suficientes (%lu)",
                     k_names[ch], (unsigned long)cnt[ch]);
            continue;
        }
        const float mp = (float)(sp[ch] / (double)cnt[ch]);
        const float ma = (float)(sa[ch] / (double)cnt[ch]);
        if (imu_math_calibrate_ir_gain_at_distance(&calib.ir[ch], d_ref_arr[ch], mp, ma)) {
            calib.calib_flags |= CALIB_FLAG_IR_CURVE;
            ESP_LOGI(TAG, "Ref IR [%s] OK (d_ref=%.1f mm, prox=%.1f): alpha=%.1f",
                     k_names[ch], (double)d_ref_arr[ch], (double)mp, (double)calib.ir[ch].alpha);
        } else {
            ESP_LOGW(TAG, "Ref IR [%s]: sem parede dentro da janela valida (prox=%.1f)",
                     k_names[ch], (double)mp);
        }
    }

    err = imu_auto_calib_set_active(&calib);
    if (err == ESP_OK) {
        (void)storage_nvs_save_calib(&calib);
    }
    if (out_calib != NULL) {
        memcpy(out_calib, &calib, sizeof(calib));
    }

    xSemaphoreGive(s_run_mutex);
    return err;
}

/* ============================================================================
 * Aplicação Manual + Metrologia Longa das Rodas (18 * 16 = 2880 mm)
 * ========================================================================== */

esp_err_t imu_auto_calib_apply_wheel_scale(float mm_per_count_l,
                                           float mm_per_count_r,
                                           float gear_ratio_eff,
                                           float wheel_diam_mm)
{
    if (!isfinite(mm_per_count_l) || (mm_per_count_l < 0.01f) || (mm_per_count_l > 2.0f) ||
        !isfinite(mm_per_count_r) || (mm_per_count_r < 0.01f) || (mm_per_count_r > 2.0f) ||
        !isfinite(gear_ratio_eff) || (gear_ratio_eff < 5.0f) || (gear_ratio_eff > 300.0f) ||
        !isfinite(wheel_diam_mm) || (wheel_diam_mm < 10.0f) || (wheel_diam_mm > 150.0f)) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = prv_take_run_mutex();
    if (err != ESP_OK) {
        return err;
    }

    calib_blob_t calib;
    (void)imu_auto_calib_get_active(&calib);
    calib.mm_per_count_left = mm_per_count_l;
    calib.mm_per_count_right = mm_per_count_r;
    calib.ticks_per_cell_left = MAZE_CELL_SIZE_MM / mm_per_count_l;
    calib.ticks_per_cell_right = MAZE_CELL_SIZE_MM / mm_per_count_r;
    calib.motor_revs_per_cell = (0.5f * (calib.ticks_per_cell_left + calib.ticks_per_cell_right)) /
                                (N20_ENC_PPR_MOTOR * N20_QUADRATURE_FACTOR);
    calib.gear_ratio_eff = gear_ratio_eff;
    calib.wheel_diam_mm = wheel_diam_mm;
    calib.calib_flags |= CALIB_FLAG_WHEELS_LONG;

    err = imu_auto_calib_set_active(&calib);
    if (err == ESP_OK) {
        err = drv_encoder_pcnt_set_scale(mm_per_count_l, mm_per_count_r);
    }
    if (err == ESP_OK) {
        err = storage_nvs_save_calib(&calib);
    }

    xSemaphoreGive(s_run_mutex);
    return err;
}

esp_err_t imu_auto_calib_drive_wheel_metrology(float target_dist_mm,
                                               wheel_metrology_result_t *out_est_res)
{
    const float dist_target = (isfinite(target_dist_mm) && (target_dist_mm >= 180.0f))
                                  ? target_dist_mm
                                  : CALIB_WHEEL_LONG_DIST_MM;

    esp_err_t err = prv_take_run_mutex();
    if (err != ESP_OK) {
        return err;
    }

    calib_blob_t calib;
    (void)imu_auto_calib_get_active(&calib);

    const float nom_scale = 0.5f * (calib.mm_per_count_left + calib.mm_per_count_right);
    imu_math_wheel_metrology_init(&s_wheel_met_acc, nom_scale, calib.track_width_mm);
    s_wheel_met_ready = false;

    msg_odom_raw_t odom = {0};
    msg_imu_raw_t imu = {0};
    msg_ir_dist_t ir = {0};
    (void)topic_bus_peek_odom_raw(&odom);
    int64_t last_odom_ts = odom.timestamp_us;
    int64_t prev_ticks_l = odom.total_ticks_left;
    int64_t prev_ticks_r = odom.total_ticks_right;
    int64_t last_imu_ts = 0;

    float theta_rel = 0.0f;
    float s_est_mm = 0.0f;
    float v_cmd = 0.0f;
    float wz_cur = 0.0f;
    float ax_cm_cur = 0.0f;
    float w_hist[CALIB_SG_LEN] = {0.0f};
    uint32_t sg_n = 0U;
    bool imu_ok = false;

    ESP_LOGI(TAG, "Metrologia longa das rodas: iniciando percurso alvo de %.1f mm (%.0f blocos)...",
             (double)dist_target, (double)(dist_target / MAZE_CELL_SIZE_MM));

    (void)drv_drv8833_enable(true);
    TickType_t last_wake = xTaskGetTickCount();
    const int64_t run_start_us = esp_timer_get_time();
    uint32_t settle_ticks = 0U;

    while (true) {
        const int64_t now_us = esp_timer_get_time();
        /* Timeout proporcional à distância (50% folga sobre 200 mm/s + margem) */
        const int64_t max_us = (int64_t)(((dist_target / 110.0f) + 4.0f) * 1000000.0f);
        if ((now_us - run_start_us) > max_us) {
            ESP_LOGW(TAG, "Metrologia longa: timeout (s_est=%.1f / %.1f mm)",
                     (double)s_est_mm, (double)dist_target);
            break;
        }

        /* 1. Leitura IMU calibrada 3D para rumo exato + detecção de derrapagem */
        if ((topic_bus_peek_imu_raw(&imu) == ESP_OK) && imu.valid && (imu.timestamp_us != last_imu_ts)) {
            float dt_imu = (last_imu_ts > 0) ? ((float)(imu.timestamp_us - last_imu_ts) * 1e-6f) : 0.0025f;
            dt_imu = prv_clampf(dt_imu, 0.001f, 0.015f);
            last_imu_ts = imu.timestamp_us;
            imu_ok = true;

            float w_b[3], a_b[3];
            imu_math_transform_sample(&calib, imu.gyro_rad_s, imu.accel_m_s2, w_b, a_b);
            wz_cur = w_b[2];
            theta_rel = prv_wrap_pi(theta_rel + (wz_cur * dt_imu));

            for (uint32_t j = 0U; j < (CALIB_SG_LEN - 1U); j++) {
                w_hist[j] = w_hist[j + 1U];
            }
            w_hist[4] = wz_cur;
            if (sg_n < CALIB_SG_LEN) {
                sg_n++;
            }
            float alpha_z = 0.0f;
            if (sg_n >= CALIB_SG_LEN) {
                alpha_z = (-2.0f * w_hist[0] - w_hist[1] + w_hist[3] + 2.0f * w_hist[4]) / (10.0f * dt_imu);
            }
            /* Translada aceleração da IMU até o centro do eixo das rodas (alavanca r_imu_m) */
            ax_cm_cur = a_b[0] + (alpha_z * calib.r_imu_m[1]) + (wz_cur * wz_cur * calib.r_imu_m[0]);
        }

        /* 2. Acumulação metrológica sem perda de pulsos via total_ticks + compensação de slip/desalinhamento */
        float v_enc = 0.0f;
        if ((topic_bus_peek_odom_raw(&odom) == ESP_OK) && (odom.timestamp_us != last_odom_ts)) {
            const float dt_o = (last_odom_ts > 0)
                                   ? prv_clampf((float)(odom.timestamp_us - last_odom_ts) * 1e-6f, 0.0005f, 0.050f)
                                   : prv_clampf(odom.dt_s, 0.0005f, 0.020f);
            last_odom_ts = odom.timestamp_us;
            const int64_t diff_l = odom.total_ticks_left - prev_ticks_l;
            const int64_t diff_r = odom.total_ticks_right - prev_ticks_r;
            const int32_t d_l = ((diff_l >= -10000LL) && (diff_l <= 10000LL))
                                    ? (int32_t)diff_l : odom.delta_ticks_left;
            const int32_t d_r = ((diff_r >= -10000LL) && (diff_r <= 10000LL))
                                    ? (int32_t)diff_r : odom.delta_ticks_right;
            prev_ticks_l = odom.total_ticks_left;
            prev_ticks_r = odom.total_ticks_right;

            if (!imu_ok) {
                const float dl_mm = (float)d_l * calib.mm_per_count_left;
                const float dr_mm = (float)d_r * calib.mm_per_count_right;
                const float dth_enc = (dr_mm - dl_mm) / fmaxf(calib.track_width_mm, 30.0f);
                theta_rel = prv_wrap_pi(theta_rel + dth_enc);
                wz_cur = dth_enc / dt_o;
            }
            imu_math_wheel_metrology_push(&s_wheel_met_acc,
                                          d_l,
                                          d_r,
                                          theta_rel,
                                          wz_cur,
                                          ax_cm_cur,
                                          dt_o,
                                          imu_ok);
            s_est_mm = (float)s_wheel_met_acc.clean_est_dist_mm;
            v_enc = 0.5f * (odom.vel_left_mm_s + odom.vel_right_mm_s);
        } else {
            v_enc = 0.5f * (odom.vel_left_mm_s + odom.vel_right_mm_s);
        }

        /* 3. Segurança frontal APDS-9960 (abortar antes de colidir) */
        if ((topic_bus_peek_ir_dist(&ir) == ESP_OK) && ir.front.valid &&
            ((ir.front.dist_mm < FRONT_STOP_DIST_MM) || (ir.front.raw_prox > 225U))) {
            ESP_LOGW(TAG, "Metrologia longa: obstaculo frontal a %.1f mm; freando suavemente.",
                     (double)ir.front.dist_mm);
            break;
        }

        const float rem_mm = dist_target - s_est_mm;
        if (rem_mm <= 3.0f) {
            settle_ticks++;
            if (settle_ticks >= 30U) {
                break;
            }
        } else {
            settle_ticks = 0U;
        }

        /* 4. Perfil suave de cruzeiro com malha fechada de rumo (theta_rel -> 0) */
        const float v_cruise = 230.0f;
        const float dec_lim = 700.0f;
        float v_goal = (rem_mm > 0.0f) ? fminf(v_cruise, sqrtf(2.0f * dec_lim * rem_mm)) : 0.0f;
        if (rem_mm < 2.0f) {
            v_goal = 0.0f;
        }
        const float dv = 750.0f * 0.002f;
        if (v_cmd < v_goal) {
            v_cmd = fminf(v_goal, v_cmd + dv);
        } else {
            v_cmd = fmaxf(v_goal, v_cmd - dv);
        }

        const float w_hold = prv_clampf((-KP_HEADING_INIT * theta_rel) - (KD_HEADING_INIT * wz_cur), -2.2f, 2.2f);
        const float u_lin = prv_calib_motor_ff(v_cmd) + (KP_VEL_LIN_INIT * (v_cmd - v_enc));
        const float u_rot = KP_OMEGA_INIT * (w_hold - wz_cur);
        (void)drv_drv8833_set_motors(prv_clampf(u_lin - u_rot, -0.78f, 0.78f),
                                     prv_clampf(u_lin + u_rot, -0.78f, 0.78f));

        (void)xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2));
    }

    (void)drv_drv8833_brake_all();
    vTaskDelay(pdMS_TO_TICKS(180));
    (void)drv_drv8833_enable(false);

    /* Drena os últimos pulsos PCNT durante a frenagem final sem perda de ticks */
    for (int i = 0; i < 10; i++) {
        if ((topic_bus_peek_odom_raw(&odom) == ESP_OK) && (odom.timestamp_us != last_odom_ts)) {
            const float dt_o = (last_odom_ts > 0)
                                   ? prv_clampf((float)(odom.timestamp_us - last_odom_ts) * 1e-6f, 0.0005f, 0.050f)
                                   : prv_clampf(odom.dt_s, 0.0005f, 0.020f);
            last_odom_ts = odom.timestamp_us;
            const int64_t diff_l = odom.total_ticks_left - prev_ticks_l;
            const int64_t diff_r = odom.total_ticks_right - prev_ticks_r;
            const int32_t d_l = ((diff_l >= -10000LL) && (diff_l <= 10000LL))
                                    ? (int32_t)diff_l : odom.delta_ticks_left;
            const int32_t d_r = ((diff_r >= -10000LL) && (diff_r <= 10000LL))
                                    ? (int32_t)diff_r : odom.delta_ticks_right;
            prev_ticks_l = odom.total_ticks_left;
            prev_ticks_r = odom.total_ticks_right;
            imu_math_wheel_metrology_push(&s_wheel_met_acc,
                                          d_l,
                                          d_r,
                                          theta_rel,
                                          wz_cur,
                                          ax_cm_cur,
                                          dt_o,
                                          imu_ok);
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    s_wheel_met_ready = (s_wheel_met_acc.clean_ticks_l >= 100.0) && (s_wheel_met_acc.clean_ticks_r >= 100.0);
    if (s_wheel_met_ready && (out_est_res != NULL)) {
        (void)imu_math_wheel_metrology_finalize(&s_wheel_met_acc, dist_target, out_est_res);
    }

    xSemaphoreGive(s_run_mutex);
    return s_wheel_met_ready ? ESP_OK : ESP_ERR_INVALID_STATE;
}

esp_err_t imu_auto_calib_commit_wheel_metrology(float actual_measured_mm,
                                                wheel_metrology_result_t *out_res,
                                                calib_blob_t *out_calib)
{
    if (!isfinite(actual_measured_mm) || (actual_measured_mm < 100.0f) || (actual_measured_mm > 20000.0f)) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = prv_take_run_mutex();
    if (err != ESP_OK) {
        return err;
    }

    if (!s_wheel_met_ready) {
        xSemaphoreGive(s_run_mutex);
        return ESP_ERR_INVALID_STATE;
    }

    wheel_metrology_result_t res;
    if (!imu_math_wheel_metrology_finalize(&s_wheel_met_acc, actual_measured_mm, &res)) {
        xSemaphoreGive(s_run_mutex);
        return ESP_ERR_INVALID_ARG;
    }

    calib_blob_t calib;
    (void)imu_auto_calib_get_active(&calib);
    calib.mm_per_count_left = res.mm_per_count_left;
    calib.mm_per_count_right = res.mm_per_count_right;
    calib.ticks_per_cell_left = res.ticks_per_cell_left;
    calib.ticks_per_cell_right = res.ticks_per_cell_right;
    calib.motor_revs_per_cell = res.motor_revs_per_cell;
    calib.wheel_diam_mm = res.wheel_diam_mm;
    calib.gear_ratio_eff = res.gear_ratio_eff;
    calib.calib_flags |= CALIB_FLAG_WHEELS_LONG;

    err = imu_auto_calib_set_active(&calib);
    if (err == ESP_OK) {
        err = drv_encoder_pcnt_set_scale(res.mm_per_count_left, res.mm_per_count_right);
    }
    if (err == ESP_OK) {
        err = storage_nvs_save_calib(&calib);
    }

    if (out_res != NULL) {
        *out_res = res;
    }
    if (out_calib != NULL) {
        *out_calib = calib;
    }

    ESP_LOGI(TAG,
             "Metrologia N20 salva (calib_v3): dist=%.1f mm | ticks/bloco L=%.2f R=%.2f | "
             "voltas/bloco=%.3f | mm/tick L=%.6f R=%.6f | slip=%lu tremor=%lu err_max=%.2f deg",
             (double)res.actual_dist_mm,
             (double)res.ticks_per_cell_left, (double)res.ticks_per_cell_right,
             (double)res.motor_revs_per_cell,
             (double)res.mm_per_count_left, (double)res.mm_per_count_right,
             (unsigned long)res.slip_events, (unsigned long)res.tremor_outliers,
             (double)res.max_heading_err_deg);

    xSemaphoreGive(s_run_mutex);
    return err;
}
