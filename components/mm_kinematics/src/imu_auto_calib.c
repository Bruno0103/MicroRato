/**
 * @file imu_auto_calib.c
 * @brief Implementação da rotina automática de calibração 3D (IMU + Alavanca + IR)
 *        para o robô MicroRato em C17 sobre ESP-IDF v6.1.0.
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
 * Constantes Matemáticas e Limites Físicos da Calibração
 * ========================================================================== */

#define CALIB_PI_F                  3.14159265f
#define CALIB_HALF_PI_F             1.57079633f
#define CALIB_REST_DURATION_MS      1000U
#define CALIB_REST_MAX_GYRO_VAR     1e-4f     /**< Limite de variância angular em repouso (rad²/s²) */
#define CALIB_LINEAR_PULSE_MM       40.0f     /**< Deslocamento controlado +-40 mm na Fase 2 */
#define CALIB_ROTATE_RAD            CALIB_HALF_PI_F /**< Giro +-90 deg na Fase 3 */
#define CALIB_IR_MAX_SAMPLES        256U
#define CALIB_GN_ITERS              5U        /**< Iterações Gauss-Newton para curvas IR */
#define CALIB_SG_LEN                5U        /**< Janela Savitzky-Golay de 5 pontos */

/* ============================================================================
 * Estado Estático em BSS (Sem Alocações Grandes na Stack)
 * ========================================================================== */

static calib_blob_t s_active_calib;
static bool s_active_ready = false;
static portMUX_TYPE s_calib_mux = portMUX_INITIALIZER_UNLOCKED;

static SemaphoreHandle_t s_run_mutex = NULL;
static StaticSemaphore_t s_run_mutex_buf;

/** @brief Buffer estático de amostras para ajuste Gauss-Newton das curvas IR (Fase 4). */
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

/* ============================================================================
 * Helpers Matemáticos Locais (Álgebra Vetorial 3D e Sistema Linear 3x3)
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

static inline float prv_dot3(const float a[3], const float b[3])
{
    return (a[0] * b[0]) + (a[1] * b[1]) + (a[2] * b[2]);
}

static inline float prv_norm3(const float v[3])
{
    return sqrtf(prv_dot3(v, v));
}

static bool prv_normalize3(float v[3])
{
    float n = prv_norm3(v);
    if (n < 1e-6f) {
        return false;
    }
    float inv = 1.0f / n;
    v[0] *= inv;
    v[1] *= inv;
    v[2] *= inv;
    return true;
}

static void prv_cross3(const float a[3], const float b[3], float out[3])
{
    out[0] = (a[1] * b[2]) - (a[2] * b[1]);
    out[1] = (a[2] * b[0]) - (a[0] * b[2]);
    out[2] = (a[0] * b[1]) - (a[1] * b[0]);
}

static float prv_det3x3(const float R[3][3])
{
    return R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1])
         - R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0])
         + R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]);
}

/**
 * @brief Resolve sistema linear 3x3 simétrico `A * dx = b` por eliminação Gaussiana
 *        com pivoteamento parcial.
 */
static bool prv_solve_3x3(float A[3][3], float b[3], float dx[3])
{
    for (int col = 0; col < 3; col++) {
        int piv = col;
        float max_val = fabsf(A[col][col]);
        for (int r = col + 1; r < 3; r++) {
            float av = fabsf(A[r][col]);
            if (av > max_val) {
                max_val = av;
                piv = r;
            }
        }
        if (max_val < 1e-9f) {
            return false;
        }
        if (piv != col) {
            for (int c = col; c < 3; c++) {
                float tmp = A[col][c];
                A[col][c] = A[piv][c];
                A[piv][c] = tmp;
            }
            float tmpb = b[col];
            b[col] = b[piv];
            b[piv] = tmpb;
        }

        float inv_diag = 1.0f / A[col][col];
        for (int r = col + 1; r < 3; r++) {
            float factor = A[r][col] * inv_diag;
            for (int c = col; c < 3; c++) {
                A[r][c] -= factor * A[col][c];
            }
            b[r] -= factor * b[col];
        }
    }

    for (int i = 2; i >= 0; i--) {
        float sum = b[i];
        for (int c = i + 1; c < 3; c++) {
            sum -= A[i][c] * dx[c];
        }
        dx[i] = sum / A[i][i];
    }
    return isfinite(dx[0]) && isfinite(dx[1]) && isfinite(dx[2]);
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

/* ============================================================================
 * APIs Públicas de Inicialização e Aplicação da Calibração
 * ========================================================================== */

void imu_auto_calib_init_defaults(calib_blob_t *out_calib)
{
    if (out_calib == NULL) {
        return;
    }

    memset(out_calib, 0, sizeof(*out_calib));
    out_calib->magic = CALIB_BLOB_MAGIC;
    out_calib->version = CALIB_BLOB_VERSION;

    /* Matriz identidade como montagem nominal e prior CAD 3D da alavanca da IMU */
    out_calib->R_imu_to_body[0][0] = 1.0f;
    out_calib->R_imu_to_body[1][1] = 1.0f;
    out_calib->R_imu_to_body[2][2] = 1.0f;

    out_calib->r_imu_m[0] = IMU_LEVER_X_CAD_M;
    out_calib->r_imu_m[1] = IMU_LEVER_Y_CAD_M;
    out_calib->r_imu_m[2] = IMU_LEVER_Z_CAD_M;

    out_calib->g_local = GRAVITY_DEFAULT_M_S2;

    /* Curva padrão conservadora compatível com APDS-9960 (LDRIVE=50mA, PGAIN=2x) */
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
    out_calib->track_width_mm = TRACK_WIDTH_MM_DEFAULT;
    out_calib->mu_floor = MU_FLOOR_DEFAULT;
}

esp_err_t imu_auto_calib_set_active(const calib_blob_t *calib)
{
    if (calib == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Valida finitude e limites físicos dos campos críticos antes de ativar na malha de 1 kHz */
    if (!isfinite(calib->g_local) || (calib->g_local < 7.0f) || (calib->g_local > 13.0f)) {
        return ESP_ERR_INVALID_ARG;
    }
    float det = prv_det3x3(calib->R_imu_to_body);
    if (!isfinite(det) || (fabsf(det - 1.0f) > 0.05f)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!isfinite(calib->wheel_diam_mm) || (calib->wheel_diam_mm < 10.0f) || (calib->wheel_diam_mm > 150.0f) ||
        !isfinite(calib->gear_ratio_eff) || (calib->gear_ratio_eff < 5.0f) || (calib->gear_ratio_eff > 200.0f) ||
        !isfinite(calib->mm_per_count_left) || (calib->mm_per_count_left < 0.02f) || (calib->mm_per_count_left > 2.0f) ||
        !isfinite(calib->mm_per_count_right) || (calib->mm_per_count_right < 0.02f) || (calib->mm_per_count_right > 2.0f) ||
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
            ESP_LOGI(TAG, "Calibração carregada da NVS (g=%.4f, rx=%.3f, ry=%.3f, track=%.2f mm)",
                     loaded.g_local, loaded.r_imu_m[0], loaded.r_imu_m[1], loaded.track_width_mm);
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
    ESP_LOGW(TAG, "Usando calibração padrão em RAM (NVS retornou: %s)", esp_err_to_name(err));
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

    /* 1. Subtrai bias estacionário no referencial nativo do chip */
    const float w_chip[3] = {
        raw->gyro_rad_s[0] - c.gyro_bias[0],
        raw->gyro_rad_s[1] - c.gyro_bias[1],
        raw->gyro_rad_s[2] - c.gyro_bias[2],
    };

    /* 2. Aplica rotação ortogonal SO(3): v_body = R_imu_to_body * v_chip */
    for (int i = 0; i < 3; i++) {
        out_gyro_body[i] = c.R_imu_to_body[i][0] * w_chip[0]
                         + c.R_imu_to_body[i][1] * w_chip[1]
                         + c.R_imu_to_body[i][2] * w_chip[2];
        out_accel_body[i] = c.R_imu_to_body[i][0] * raw->accel_m_s2[0]
                          + c.R_imu_to_body[i][1] * raw->accel_m_s2[1]
                          + c.R_imu_to_body[i][2] * raw->accel_m_s2[2];
    }

    /* 3. Subtrai gravidade local ao longo de +Z do corpo */
    out_accel_body[2] -= c.g_local;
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

    float p_eff = (float)raw_prox - curve.c_offset - curve.k_amb * (float)raw_amb - curve.p_crosstalk;
    if (p_eff < 0.5f) {
        return SENSOR_IR_MAX_VALID_MM;
    }

    float beta_inv = 1.0f / fmaxf(curve.beta, 0.5f);
    float d_mm = powf(fmaxf(curve.alpha, 1.0f) / p_eff, beta_inv) - curve.d0_mm;
    return prv_clampf(d_mm, SENSOR_IR_MIN_VALID_MM, SENSOR_IR_MAX_VALID_MM);
}

/* ============================================================================
 * Helpers Internos das 4 Fases de Autocalibração
 * ========================================================================== */

/**
 * @brief Fase 1: Amostragem estática por 1,0 s usando algoritmo online de Welford
 *        para validar estabilidade (variância < 1e-4) e obter `gyro_bias`, `g_local` e `+z_b`.
 */
static esp_err_t prv_phase1_rest(calib_blob_t *calib, float out_a_mean[3])
{
    ESP_LOGI(TAG, "Fase 1: Repouso por 1,0 s (estimando bias giroscópio e gravidade)...");

    msg_imu_raw_t imu = {0};
    msg_ir_dist_t ir = {0};
    int64_t last_imu_ts = 0;

    /* Aguarda primeira amostra válida da IMU por até 500 ms */
    const int64_t wait_start_us = esp_timer_get_time();
    while ((esp_timer_get_time() - wait_start_us) < 500000LL) {
        if ((topic_bus_peek_imu_raw(&imu) == ESP_OK) && imu.valid) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (!imu.valid) {
        ESP_LOGE(TAG, "Fase 1 falhou: IMU_RAW indisponível");
        return ESP_ERR_TIMEOUT;
    }

    /* Até 2 tentativas caso o operador tenha acabado de soltar o robô */
    for (int attempt = 0; attempt < 2; attempt++) {
        double g_mean[3] = {0.0, 0.0, 0.0};
        double g_m2[3] = {0.0, 0.0, 0.0};
        double a_mean[3] = {0.0, 0.0, 0.0};
        uint32_t n = 0U;

        s_ir_cap.sum_left_prox = 0.0;
        s_ir_cap.sum_left_sq = 0.0;
        s_ir_cap.sum_left_amb = 0.0;
        s_ir_cap.cnt_left = 0U;
        s_ir_cap.sum_right_prox = 0.0;
        s_ir_cap.sum_right_sq = 0.0;
        s_ir_cap.sum_right_amb = 0.0;
        s_ir_cap.cnt_right = 0U;

        TickType_t last_wake = xTaskGetTickCount();
        const int64_t t_start_us = esp_timer_get_time();

        while ((esp_timer_get_time() - t_start_us) < ((int64_t)CALIB_REST_DURATION_MS * 1000LL)) {
            if ((topic_bus_peek_imu_raw(&imu) == ESP_OK) && imu.valid && (imu.timestamp_us != last_imu_ts)) {
                last_imu_ts = imu.timestamp_us;
                n++;
                for (int k = 0; k < 3; k++) {
                    double gx = (double)imu.gyro_rad_s[k];
                    double dg1 = gx - g_mean[k];
                    g_mean[k] += dg1 / (double)n;
                    double dg2 = gx - g_mean[k];
                    g_m2[k] += dg1 * dg2;

                    double ax = (double)imu.accel_m_s2[k];
                    a_mean[k] += (ax - a_mean[k]) / (double)n;
                }
            }

            if (topic_bus_peek_ir_dist(&ir) == ESP_OK) {
                if (ir.left.valid) {
                    double lp = (double)ir.left.raw_prox;
                    s_ir_cap.sum_left_prox += lp;
                    s_ir_cap.sum_left_sq += lp * lp;
                    s_ir_cap.sum_left_amb += (double)ir.left.raw_ambient;
                    s_ir_cap.cnt_left++;
                }
                if (ir.right.valid) {
                    double rp = (double)ir.right.raw_prox;
                    s_ir_cap.sum_right_prox += rp;
                    s_ir_cap.sum_right_sq += rp * rp;
                    s_ir_cap.sum_right_amb += (double)ir.right.raw_ambient;
                    s_ir_cap.cnt_right++;
                }
            }

            (void)xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2));
        }

        if (n < 50U) {
            ESP_LOGE(TAG, "Fase 1 falhou: poucas amostras IMU (%u)", (unsigned)n);
            return ESP_ERR_TIMEOUT;
        }

        float max_var = 0.0f;
        for (int k = 0; k < 3; k++) {
            float var_k = (float)(g_m2[k] / (double)(n - 1U));
            if (var_k > max_var) {
                max_var = var_k;
            }
            calib->gyro_bias[k] = (float)g_mean[k];
            out_a_mean[k] = (float)a_mean[k];
        }

        if (max_var < CALIB_REST_MAX_GYRO_VAR) {
            float g_norm = prv_norm3(out_a_mean);
            if ((g_norm < 7.5f) || (g_norm > 12.5f)) {
                ESP_LOGE(TAG, "Fase 1 falhou: |g_local| fora da faixa fisica (%.3f m/s²)", g_norm);
                return ESP_ERR_INVALID_STATE;
            }
            calib->g_local = g_norm;
            /* +z_b aponta no sentido da reação normal (a_mean / ||a_mean||) */
            float zb[3] = {
                out_a_mean[0] / g_norm,
                out_a_mean[1] / g_norm,
                out_a_mean[2] / g_norm,
            };
            calib->R_imu_to_body[2][0] = zb[0];
            calib->R_imu_to_body[2][1] = zb[1];
            calib->R_imu_to_body[2][2] = zb[2];

            ESP_LOGI(TAG, "Fase 1 OK: n=%u, var_max=%.2e, g=%.4f, z_b=[%.3f, %.3f, %.3f]",
                     (unsigned)n, max_var, g_norm, zb[0], zb[1], zb[2]);
            return ESP_OK;
        }

        ESP_LOGW(TAG, "Fase 1 tentativa %d instável (var=%.2e >= 1e-4); repetindo...",
                 attempt + 1, max_var);
    }

    ESP_LOGE(TAG, "Fase 1 falhou: robô em movimento durante repouso");
    return ESP_ERR_INVALID_STATE;
}

/**
 * @brief Fase 2: Executa pulso linear ida-e-volta (+-50 mm) com proteção frontal IR
 *        e correlaciona aceleração horizontal da IMU com encoders para extrair `+x_b`
 *        e montar a matriz ortogonal `R_imu_to_body` em SO(3) (`det = +1`).
 */
static esp_err_t prv_phase2_linear_pulse(calib_blob_t *calib, const float a_mean[3])
{
    ESP_LOGI(TAG, "Fase 2: Pulso linear +-50 mm para descoberta de +x_b e coleta IR...");

    const float zb[3] = {
        calib->R_imu_to_body[2][0],
        calib->R_imu_to_body[2][1],
        calib->R_imu_to_body[2][2],
    };

    msg_odom_raw_t odom = {0};
    msg_imu_raw_t imu = {0};
    msg_ir_dist_t ir = {0};
    (void)topic_bus_peek_odom_raw(&odom);
    (void)topic_bus_peek_ir_dist(&ir);

    /* Decide sentido inicial com segurança: para L_FRONT=68 mm em célula padrão, 45 mm já indica obstáculo próximo */
    bool front_blocked_close = (ir.front.valid && ((ir.front.dist_mm < 45.0f) || (ir.front.raw_prox > 170U)));
    const float targets_mm[2] = {
        front_blocked_close ? -CALIB_LINEAR_PULSE_MM : +CALIB_LINEAR_PULSE_MM,
        0.0f
    };

    s_ir_cap.count = 0U;

    float s_rel_mm = 0.0f;
    float s_diff_mm = 0.0f; /* Para manter trajeto retilíneo via trim diferencial */
    int64_t last_odom_ts = odom.timestamp_us;
    int64_t last_imu_ts = 0;

    float v_enc_prev = 0.0f;
    float a_enc_lpf = 0.0f;
    float a_horiz_lpf[3] = {0.0f, 0.0f, 0.0f};
    float corr_dx[3] = {0.0f, 0.0f, 0.0f};
    float sum_a_enc2 = 0.0f;
    uint32_t imu_samples_phase2 = 0U;

    (void)drv_drv8833_enable(true);

    for (int leg = 0; leg < 2; leg++) {
        const float target_s = targets_mm[leg];
        const int64_t leg_start_us = esp_timer_get_time();
        TickType_t last_wake = xTaskGetTickCount();
        float v_cmd = 0.0f;
        uint32_t settle_ticks = 0U;

        while (true) {
            const int64_t now_us = esp_timer_get_time();
            if ((now_us - leg_start_us) > 1500000LL) {
                if (fabsf(s_rel_mm) < 8.0f && leg == 0) {
                    (void)drv_drv8833_brake_all();
                    (void)drv_drv8833_enable(false);
                    ESP_LOGE(TAG, "Fase 2 falhou: encoders não responderam ao comando motor");
                    return ESP_ERR_TIMEOUT;
                }
                break;
            }

            if ((topic_bus_peek_odom_raw(&odom) == ESP_OK) && (odom.timestamp_us != last_odom_ts)) {
                last_odom_ts = odom.timestamp_us;
                float ds = 0.5f * (odom.dist_left_mm + odom.dist_right_mm);
                s_rel_mm += ds;
                s_diff_mm += (odom.dist_right_mm - odom.dist_left_mm);
            }

            (void)topic_bus_peek_ir_dist(&ir);

            /* Proteção frontal ativa contra colisão se estiver avançando (+s) */
            float err_s = target_s - s_rel_mm;
            if ((err_s > 0.0f) && ir.front.valid &&
                ((ir.front.dist_mm < FRONT_STOP_DIST_MM) || (ir.front.raw_prox > 220U))) {
                ESP_LOGW(TAG, "Fase 2: trava frontal IR acionada em d=%.1f mm (prox=%u)",
                         ir.front.dist_mm, (unsigned)ir.front.raw_prox);
                break;
            }

            if (fabsf(err_s) < 2.0f) {
                settle_ticks++;
                if (settle_ticks >= 30U) {
                    break;
                }
            } else {
                settle_ticks = 0U;
            }

            /* Perfil trapezoidal suave de velocidade proporcional à distância restante */
            const float v_limit = 260.0f;
            const float a_lim = 1600.0f;
            float v_mag = fminf(v_limit, sqrtf(2.0f * a_lim * fabsf(err_s)));
            if (fabsf(err_s) < 1.5f) {
                v_mag = 0.0f;
            }
            float v_goal = (err_s >= 0.0f) ? v_mag : -v_mag;
            float dv_step = a_lim * 0.002f;
            if (v_cmd < v_goal) {
                v_cmd = fminf(v_goal, v_cmd + dv_step);
            } else {
                v_cmd = fmaxf(v_goal, v_cmd - dv_step);
            }

            float v_enc = 0.5f * (odom.vel_left_mm_s + odom.vel_right_mm_s);
            float u_ff = (fabsf(v_cmd) > 5.0f) ? (0.08f * tanhf(v_cmd / 30.0f) + RLS_KV_INIT * v_cmd) : 0.0f;
            float u_fb = KP_VEL_LIN_INIT * (v_cmd - v_enc);
            float u_diff = prv_clampf(-0.012f * s_diff_mm, -0.15f, 0.15f);
            float u_l = prv_clampf(u_ff + u_fb - u_diff, -0.58f, 0.58f);
            float u_r = prv_clampf(u_ff + u_fb + u_diff, -0.58f, 0.58f);
            (void)drv_drv8833_set_motors(u_l, u_r);

            /* Correlação síncrona na chegada de amostra IMU (400 Hz) */
            if ((topic_bus_peek_imu_raw(&imu) == ESP_OK) && imu.valid && (imu.timestamp_us != last_imu_ts)) {
                float dt_imu = (last_imu_ts > 0) ? ((float)(imu.timestamp_us - last_imu_ts) * 1e-6f) : 0.0025f;
                dt_imu = prv_clampf(dt_imu, 0.001f, 0.015f);
                last_imu_ts = imu.timestamp_us;
                imu_samples_phase2++;

                /* Mesmo filtro passa-baixa (15 Hz) em a_enc e a_horiz elimina defasagem relativa */
                const float alpha_lpf = (2.0f * CALIB_PI_F * 15.0f * dt_imu)
                                      / (1.0f + 2.0f * CALIB_PI_F * 15.0f * dt_imu);

                float a_enc_raw = ((v_enc - v_enc_prev) / dt_imu) * 0.001f; /* mm/s² -> m/s² */
                v_enc_prev = v_enc;
                a_enc_lpf += alpha_lpf * (a_enc_raw - a_enc_lpf);

                float a_delta[3] = {
                    imu.accel_m_s2[0] - a_mean[0],
                    imu.accel_m_s2[1] - a_mean[1],
                    imu.accel_m_s2[2] - a_mean[2],
                };
                float proj_z = prv_dot3(a_delta, zb);
                for (int k = 0; k < 3; k++) {
                    float a_h = a_delta[k] - proj_z * zb[k];
                    a_horiz_lpf[k] += alpha_lpf * (a_h - a_horiz_lpf[k]);
                    corr_dx[k] += a_enc_lpf * a_horiz_lpf[k];
                }
                sum_a_enc2 += a_enc_lpf * a_enc_lpf;

                /* Registra pares (s_mm, raw_prox, raw_amb) para a Fase 4 */
                if ((s_ir_cap.count < CALIB_IR_MAX_SAMPLES) && ir.front.valid) {
                    uint16_t idx = s_ir_cap.count++;
                    s_ir_cap.s_mm[idx] = s_rel_mm;
                    s_ir_cap.front_prox[idx] = ir.front.raw_prox;
                    s_ir_cap.front_amb[idx] = ir.front.raw_ambient;
                    s_ir_cap.front_valid[idx] = true;
                }
            }

            (void)xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2));
        }

        (void)drv_drv8833_brake_all();
        vTaskDelay(pdMS_TO_TICKS(150));
    }

    /* Exige excitação linear mínima e ganho normalizado significativo entre encoder e IMU,
     * impedindo aceitar vibrações espúrias com o robô suspenso no ar como eixo +X válido. */
    const float corr_norm = prv_norm3(corr_dx);
    const float corr_gain = (sum_a_enc2 > 1e-3f) ? (corr_norm / sum_a_enc2) : 0.0f;
    if ((imu_samples_phase2 < 20U) || (sum_a_enc2 < 5.0f) || (corr_gain < 0.25f)) {
        (void)drv_drv8833_enable(false);
        ESP_LOGE(TAG, "Fase 2 falhou: aceleracao linear nao observada pela IMU (gain=%.3f, E_enc=%.2f — robo suspenso no ar?)",
                 (double)corr_gain, (double)sum_a_enc2);
        return ESP_ERR_INVALID_STATE;
    }

    /* Ortonormalização em SO(3): garante x_b . z_b = 0, y_b = z_b x x_b, x_b = y_b x z_b */
    float xb[3] = {corr_dx[0], corr_dx[1], corr_dx[2]};
    float proj = prv_dot3(xb, zb);
    for (int k = 0; k < 3; k++) {
        xb[k] -= proj * zb[k];
    }
    if (!prv_normalize3(xb)) {
        (void)drv_drv8833_enable(false);
        return ESP_ERR_INVALID_STATE;
    }

    float yb[3];
    prv_cross3(zb, xb, yb);
    if (!prv_normalize3(yb)) {
        (void)drv_drv8833_enable(false);
        return ESP_ERR_INVALID_STATE;
    }
    prv_cross3(yb, zb, xb);
    (void)prv_normalize3(xb);

    for (int c = 0; c < 3; c++) {
        calib->R_imu_to_body[0][c] = xb[c];
        calib->R_imu_to_body[1][c] = yb[c];
        calib->R_imu_to_body[2][c] = zb[c];
    }

    float det = prv_det3x3(calib->R_imu_to_body);
    ESP_LOGI(TAG, "Fase 2 OK: x_b=[%.3f, %.3f, %.3f], det(R)=%.5f, amostras IR=%u",
             xb[0], xb[1], xb[2], det, (unsigned)s_ir_cap.count);
    return ESP_OK;
}

/**
 * @brief Fase 3: Giro in-place +-90 deg para validar yaw vs encoders e estimar
 *        o braço de alavanca `r_imu_m = [rx, ry, 0]^T` via OLS fechado:
 *        `[-wz^2, -az; az, -wz^2] * [rx; ry] = [ax_b; ay_b]`, `D = sum(wz^4 + az^2)`.
 */
static esp_err_t prv_phase3_inplace_rotation(calib_blob_t *calib)
{
    ESP_LOGI(TAG, "Fase 3: Giro in-place +-90 deg para OLS de r_imu_m e ganho de yaw...");

    msg_odom_raw_t odom = {0};
    msg_imu_raw_t imu = {0};
    (void)topic_bus_peek_odom_raw(&odom);
    int64_t last_odom_ts = odom.timestamp_us;
    int64_t last_imu_ts = 0;

    /* Ring buffer de 5 pontos para Savitzky-Golay e alinhamento temporal sem atraso */
    float wz_hist[CALIB_SG_LEN] = {0};
    float ax_hist[CALIB_SG_LEN] = {0};
    float ay_hist[CALIB_SG_LEN] = {0};
    float dt_hist[CALIB_SG_LEN] = {0};
    uint32_t sg_fill = 0U;

    double sum_D = 0.0;
    double sum_num_x = 0.0;
    double sum_num_y = 0.0;
    double sum_yaw_cross = 0.0;
    double sum_abs_wz = 0.0;
    double sum_abs_w_enc = 0.0;
    double sum_s_lin = 0.0;

    const float targets_rad[2] = {+CALIB_ROTATE_RAD, 0.0f};
    float theta_est = 0.0f;

    (void)drv_drv8833_enable(true);

    for (int leg = 0; leg < 2; leg++) {
        const float target_th = targets_rad[leg];
        const int64_t leg_start_us = esp_timer_get_time();
        TickType_t last_wake = xTaskGetTickCount();
        uint32_t settle_ticks = 0U;
        float w_cmd = 0.0f;

        while (true) {
            if ((esp_timer_get_time() - leg_start_us) > 2000000LL) {
                ESP_LOGW(TAG, "Fase 3: timeout parcial no giro (theta=%.2f rad)", theta_est);
                break;
            }

            float v_enc = 0.0f;
            float w_enc = 0.0f;
            if ((topic_bus_peek_odom_raw(&odom) == ESP_OK) && (odom.timestamp_us != last_odom_ts)) {
                last_odom_ts = odom.timestamp_us;
                sum_s_lin += 0.5f * (odom.dist_left_mm + odom.dist_right_mm);
                v_enc = 0.5f * (odom.vel_left_mm_s + odom.vel_right_mm_s);
                w_enc = (odom.vel_right_mm_s - odom.vel_left_mm_s) / fmaxf(calib->track_width_mm, 20.0f);
            } else {
                v_enc = 0.5f * (odom.vel_left_mm_s + odom.vel_right_mm_s);
                w_enc = (odom.vel_right_mm_s - odom.vel_left_mm_s) / fmaxf(calib->track_width_mm, 20.0f);
            }

            float wz_cur = w_enc;
            if ((topic_bus_peek_imu_raw(&imu) == ESP_OK) && imu.valid && (imu.timestamp_us != last_imu_ts)) {
                float dt_imu = (last_imu_ts > 0) ? ((float)(imu.timestamp_us - last_imu_ts) * 1e-6f) : 0.0025f;
                dt_imu = prv_clampf(dt_imu, 0.001f, 0.015f);
                last_imu_ts = imu.timestamp_us;

                float w_body[3], a_body[3];
                const float w_chip[3] = {
                    imu.gyro_rad_s[0] - calib->gyro_bias[0],
                    imu.gyro_rad_s[1] - calib->gyro_bias[1],
                    imu.gyro_rad_s[2] - calib->gyro_bias[2],
                };
                for (int i = 0; i < 3; i++) {
                    w_body[i] = calib->R_imu_to_body[i][0] * w_chip[0]
                              + calib->R_imu_to_body[i][1] * w_chip[1]
                              + calib->R_imu_to_body[i][2] * w_chip[2];
                    a_body[i] = calib->R_imu_to_body[i][0] * imu.accel_m_s2[0]
                              + calib->R_imu_to_body[i][1] * imu.accel_m_s2[1]
                              + calib->R_imu_to_body[i][2] * imu.accel_m_s2[2];
                }

                wz_cur = w_body[2];
                theta_est += wz_cur * dt_imu;

                sum_yaw_cross += (double)(wz_cur * w_enc);
                sum_abs_wz += (double)fabsf(wz_cur) * (double)dt_imu;
                sum_abs_w_enc += (double)fabsf(w_enc) * (double)dt_imu;

                /* Desloca janela Savitzky-Golay de 5 pontos */
                for (uint32_t j = 0U; j < (CALIB_SG_LEN - 1U); j++) {
                    wz_hist[j] = wz_hist[j + 1U];
                    ax_hist[j] = ax_hist[j + 1U];
                    ay_hist[j] = ay_hist[j + 1U];
                    dt_hist[j] = dt_hist[j + 1U];
                }
                wz_hist[4] = wz_cur;
                ax_hist[4] = a_body[0];
                ay_hist[4] = a_body[1];
                dt_hist[4] = dt_imu;
                if (sg_fill < CALIB_SG_LEN) {
                    sg_fill++;
                }

                /* Quando janela está cheia, avalia no ponto central [2] (atraso relativo nulo) */
                if (sg_fill >= CALIB_SG_LEN) {
                    float dt_avg = 0.2f * (dt_hist[0] + dt_hist[1] + dt_hist[2] + dt_hist[3] + dt_hist[4]);
                    float az = (-2.0f * wz_hist[0] - wz_hist[1] + wz_hist[3] + 2.0f * wz_hist[4])
                             / (10.0f * fmaxf(dt_avg, 1e-4f));
                    float wz_m = wz_hist[2];
                    float ax_m = ax_hist[2];
                    float ay_m = ay_hist[2];

                    double wz2 = (double)wz_m * (double)wz_m;
                    double denom_i = wz2 * wz2 + (double)az * (double)az;
                    sum_D += denom_i;
                    sum_num_x += (-wz2 * (double)ax_m + (double)az * (double)ay_m);
                    sum_num_y += (-(double)az * (double)ax_m - wz2 * (double)ay_m);
                }
            }

            float err_th = target_th - theta_est;
            if (fabsf(err_th) < 0.03f) {
                settle_ticks++;
                if (settle_ticks >= 30U) {
                    break;
                }
            } else {
                settle_ticks = 0U;
            }

            float w_lim = 4.2f;
            float alpha_lim = 25.0f;
            float w_mag = fminf(w_lim, sqrtf(2.0f * alpha_lim * fabsf(err_th)));
            if (fabsf(err_th) < 0.025f) {
                w_mag = 0.0f;
            }
            float w_goal = (err_th >= 0.0f) ? w_mag : -w_mag;
            float dw_step = alpha_lim * 0.002f;
            if (w_cmd < w_goal) {
                w_cmd = fminf(w_goal, w_cmd + dw_step);
            } else {
                w_cmd = fmaxf(w_goal, w_cmd - dw_step);
            }

            /* Mantém centro das rodas estacionário (a_cm ~ 0) durante rotação pura */
            float u_lin = prv_clampf(-0.006f * (float)sum_s_lin - 0.001f * v_enc, -0.18f, 0.18f);
            float v_wheel = 0.5f * calib->track_width_mm * w_cmd;
            float u_rot_ff = (fabsf(w_cmd) > 0.1f) ? (0.08f * tanhf(v_wheel / 30.0f) + RLS_KV_INIT * v_wheel) : 0.0f;
            float u_rot_fb = KP_OMEGA_INIT * (w_cmd - wz_cur);
            float u_l = prv_clampf(u_lin - (u_rot_ff + u_rot_fb), -0.60f, 0.60f);
            float u_r = prv_clampf(u_lin + (u_rot_ff + u_rot_fb), -0.60f, 0.60f);
            (void)drv_drv8833_set_motors(u_l, u_r);

            (void)xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2));
        }

        (void)drv_drv8833_brake_all();
        vTaskDelay(pdMS_TO_TICKS(150));
    }

    /* Valida polaridade e ajusta bitola efetiva se houver rotação consistente */
    if (sum_yaw_cross < 0.0) {
        ESP_LOGW(TAG, "Fase 3 alerta: polaridade yaw IMU vs encoder invertida (verifique fiação)");
    } else if (sum_abs_wz > 1.2 && sum_abs_w_enc > 0.5) {
        float ratio = (float)(sum_abs_w_enc / sum_abs_wz);
        float new_track = prv_clampf(calib->track_width_mm * ratio,
                                     0.85f * TRACK_WIDTH_MM_DEFAULT,
                                     1.15f * TRACK_WIDTH_MM_DEFAULT);
        calib->track_width_mm = new_track;
    }

    /* Preserva a cota vertical física rz=-15,7 mm medida no CAD (não identificável em rotação planar Z) */
    calib->r_imu_m[2] = IMU_LEVER_Z_CAD_M;
    if (sum_D > 1.0) {
        /* Regularização Tikhonov leve em torno do prior CAD evita viés quando a excitação angular é moderada */
        const double lambda_r = 2.0;
        const float rx = prv_clampf((float)((sum_num_x + lambda_r * (double)IMU_LEVER_X_CAD_M) / (sum_D + lambda_r)),
                                    -0.08f, 0.08f);
        const float ry = prv_clampf((float)((sum_num_y + lambda_r * (double)IMU_LEVER_Y_CAD_M) / (sum_D + lambda_r)),
                                    -0.08f, 0.08f);
        calib->r_imu_m[0] = rx;
        calib->r_imu_m[1] = ry;
        ESP_LOGI(TAG, "Fase 3 OK: r_imu_m=[%.4f, %.4f, %.4f] m (D=%.1f), track=%.2f mm",
                 rx, ry, calib->r_imu_m[2], (float)sum_D, calib->track_width_mm);
    } else {
        calib->r_imu_m[0] = IMU_LEVER_X_CAD_M;
        calib->r_imu_m[1] = IMU_LEVER_Y_CAD_M;
        ESP_LOGW(TAG, "Fase 3: excitação angular insuficiente (D=%.2f); mantendo prior CAD r_imu_m=[%.4f, %.4f, %.4f]",
                 (float)sum_D, calib->r_imu_m[0], calib->r_imu_m[1], calib->r_imu_m[2]);
    }

    return ESP_OK;
}

/**
 * @brief Fase 4: Ajusta curvas não-lineares dos 3 sensores APDS-9960 via Gauss-Newton
 *        em 5 iterações com amortecimento Levenberg-Marquardt e fallback seguro.
 */
static void prv_phase4_ir_curves(calib_blob_t *calib)
{
    ESP_LOGI(TAG, "Fase 4: Ajuste Gauss-Newton (5 iterações) das curvas IR APDS-9960...");

    /* --- 4A. Canal Frontal (dados dinâmicos coletados durante Fase 2) --- */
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

        /* Verifica parede frontal real (sinal cresce significativamente ao aproximar +s) */
        if ((span_s > 20.0f) && ((p_max_raw - p_min_raw) >= 12U) && (p2 > p1 * 1.15f) && (p_max_raw < 252U)) {
            float ratio = sqrtf(p2 / p1);
            float d0 = calib->ir[CALIB_IR_IDX_FRONT].d0_mm;
            float D_est = (ratio * s_max - s_min) / fmaxf(ratio - 1.0f, 0.05f);
            float d_ref = prv_clampf(D_est - d0, 20.0f, 200.0f);

            float theta[3] = {
                calib->ir[CALIB_IR_IDX_FRONT].alpha,
                calib->ir[CALIB_IR_IDX_FRONT].beta,
                calib->ir[CALIB_IR_IDX_FRONT].c_offset,
            };
            const float k_amb = calib->ir[CALIB_IR_IDX_FRONT].k_amb;
            const float p_xtalk = calib->ir[CALIB_IR_IDX_FRONT].p_crosstalk;
            const float lambda_lm = 1e-2f;

            for (uint32_t it = 0U; it < CALIB_GN_ITERS; it++) {
                float H[3][3] = {{0}};
                float g[3] = {0};

                for (uint16_t i = 0U; i < s_ir_cap.count; i++) {
                    if (!s_ir_cap.front_valid[i]) {
                        continue;
                    }
                    float d_i = d_ref - s_ir_cap.s_mm[i];
                    if ((d_i < 6.0f) || (d_i > 220.0f) || (s_ir_cap.front_prox[i] >= 252U)) {
                        continue;
                    }

                    float u = d_i + d0;
                    float u_neg_beta = powf(u, -theta[1]);
                    float f_val = theta[0] * u_neg_beta + theta[2];
                    float y_meas = (float)s_ir_cap.front_prox[i] - k_amb * (float)s_ir_cap.front_amb[i] - p_xtalk;
                    float res = y_meas - f_val;

                    /* Jacobiana [df/dalpha, df/dbeta, df/dc_offset] */
                    float J[3] = {
                        u_neg_beta,
                        -theta[0] * u_neg_beta * logf(u),
                        1.0f,
                    };

                    for (int r = 0; r < 3; r++) {
                        g[r] += J[r] * res;
                        for (int c = 0; c < 3; c++) {
                            H[r][c] += J[r] * J[c];
                        }
                    }
                }

                /* Amortecimento Levenberg-Marquardt na diagonal */
                for (int r = 0; r < 3; r++) {
                    H[r][r] += lambda_lm * (1.0f + H[r][r]);
                }

                float delta[3] = {0};
                if (!prv_solve_3x3(H, g, delta)) {
                    break;
                }
                theta[0] = prv_clampf(theta[0] + delta[0], 5000.0f, 2000000.0f);
                theta[1] = prv_clampf(theta[1] + delta[1], 1.2f, 3.0f);
                theta[2] = prv_clampf(theta[2] + delta[2], 0.0f, 40.0f);
            }

            calib->ir[CALIB_IR_IDX_FRONT].alpha = theta[0];
            calib->ir[CALIB_IR_IDX_FRONT].beta = theta[1];
            calib->ir[CALIB_IR_IDX_FRONT].c_offset = theta[2];
            ESP_LOGI(TAG, "Fase 4 Frontal GN OK: alpha=%.1f, beta=%.3f, c_off=%.2f (d_ref=%.1f mm)",
                     theta[0], theta[1], theta[2], d_ref);
        } else {
            ESP_LOGW(TAG, "Fase 4 Frontal: sem parede próxima válida (fallback padrão mantido)");
        }
    }

    /* --- 4B. Canais Laterais (leitura estática em célula da Fase 1) --- */
    const float d_nom_side = 0.5f * MAZE_FREE_GAP_NOMINAL_MM - W_SIDE_MM; /* 38,5 mm nominal */
    for (int side = 0; side < 2; side++) {
        uint32_t idx = (side == 0) ? CALIB_IR_IDX_LEFT : CALIB_IR_IDX_RIGHT;
        uint32_t cnt = (side == 0) ? s_ir_cap.cnt_left : s_ir_cap.cnt_right;
        double sum_p = (side == 0) ? s_ir_cap.sum_left_prox : s_ir_cap.sum_right_prox;
        double sum_sq = (side == 0) ? s_ir_cap.sum_left_sq : s_ir_cap.sum_right_sq;
        double sum_a = (side == 0) ? s_ir_cap.sum_left_amb : s_ir_cap.sum_right_amb;

        if (cnt < 20U) {
            continue;
        }
        float mean_p = (float)(sum_p / (double)cnt);
        float var_p = (float)((sum_sq / (double)cnt) - ((double)mean_p * (double)mean_p));
        float mean_a = (float)(sum_a / (double)cnt);

        if ((mean_p >= 20.0f) && (mean_p <= 245.0f) && (var_p < 100.0f)) {
            calib_ir_curve_t *c = &calib->ir[idx];
            float u = d_nom_side + c->d0_mm;
            float basis = powf(u, -c->beta);
            float y_meas = mean_p - c->c_offset - c->k_amb * mean_a - c->p_crosstalk;
            float alpha_cur = c->alpha;
            const float alpha_prior = c->alpha;
            const float reg = 1e-6f;

            /* 5 passos Gauss-Newton regularizados para o ganho óptico alpha lateral */
            for (uint32_t it = 0U; it < CALIB_GN_ITERS; it++) {
                float res = y_meas - alpha_cur * basis;
                float grad = basis * res - reg * (alpha_cur - alpha_prior);
                float hess = basis * basis + reg;
                alpha_cur = prv_clampf(alpha_cur + grad / hess, 5000.0f, 2000000.0f);
            }
            c->alpha = alpha_cur;
            ESP_LOGI(TAG, "Fase 4 Lateral %s GN OK: mean_prox=%.1f -> alpha=%.1f",
                     (side == 0) ? "ESQ" : "DIR", mean_p, alpha_cur);
        } else {
            ESP_LOGW(TAG, "Fase 4 Lateral %s: sem parede na célula (mean_prox=%.1f, fallback mantido)",
                     (side == 0) ? "ESQ" : "DIR", mean_p);
        }
    }
}

/* ============================================================================
 * Orquestrador Público `imu_auto_calib_run`
 * ========================================================================== */

esp_err_t imu_auto_calib_run(calib_blob_t *out_calib)
{
    if (s_run_mutex == NULL) {
        s_run_mutex = xSemaphoreCreateMutexStatic(&s_run_mutex_buf);
        if (s_run_mutex == NULL) {
            return ESP_ERR_INVALID_STATE;
        }
    }

    if (xSemaphoreTake(s_run_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    /* Preserva escalas de encoder ('c') e crosstalk óptico ('k') já calibrados anteriormente */
    calib_blob_t prev_calib;
    (void)imu_auto_calib_get_active(&prev_calib);

    calib_blob_t calib;
    imu_auto_calib_init_defaults(&calib);
    if (isfinite(prev_calib.wheel_diam_mm) && (prev_calib.wheel_diam_mm >= 10.0f) && (prev_calib.wheel_diam_mm <= 150.0f)) {
        calib.wheel_diam_mm = prev_calib.wheel_diam_mm;
    }
    if (isfinite(prev_calib.gear_ratio_eff) && (prev_calib.gear_ratio_eff >= 5.0f) && (prev_calib.gear_ratio_eff <= 200.0f)) {
        calib.gear_ratio_eff = prev_calib.gear_ratio_eff;
    }
    if (isfinite(prev_calib.mm_per_count_left) && (prev_calib.mm_per_count_left >= 0.02f) && (prev_calib.mm_per_count_left <= 2.0f) &&
        isfinite(prev_calib.mm_per_count_right) && (prev_calib.mm_per_count_right >= 0.02f) && (prev_calib.mm_per_count_right <= 2.0f)) {
        calib.mm_per_count_left = prev_calib.mm_per_count_left;
        calib.mm_per_count_right = prev_calib.mm_per_count_right;
    }
    for (uint32_t i = 0U; i < IR_CH_COUNT; i++) {
        if (isfinite(prev_calib.ir[i].p_crosstalk) &&
            (prev_calib.ir[i].p_crosstalk >= 0.0f) &&
            (prev_calib.ir[i].p_crosstalk <= 120.0f)) {
            calib.ir[i].p_crosstalk = prev_calib.ir[i].p_crosstalk;
        }
    }

    float a_mean[3] = {0.0f, 0.0f, GRAVITY_DEFAULT_M_S2};

    /* Garante motores freados e desabilitados antes da Fase 1 */
    (void)drv_drv8833_brake_all();
    (void)drv_drv8833_enable(false);

    esp_err_t err = prv_phase1_rest(&calib, a_mean);
    if (err == ESP_OK) {
        err = prv_phase2_linear_pulse(&calib, a_mean);
    }
    if (err == ESP_OK) {
        err = prv_phase3_inplace_rotation(&calib);
    }
    if (err == ESP_OK) {
        prv_phase4_ir_curves(&calib);
        (void)imu_auto_calib_set_active(&calib);
        esp_err_t nvs_err = storage_nvs_save_calib(&calib);
        if (nvs_err != ESP_OK) {
            ESP_LOGW(TAG, "Calibração ativa em RAM, mas falha ao gravar na NVS: %s",
                     esp_err_to_name(nvs_err));
        } else {
            ESP_LOGI(TAG, "Calibração salva com sucesso na NVS!");
        }
        if (out_calib != NULL) {
            memcpy(out_calib, &calib, sizeof(calib));
        }
    }

    /* Caminho único de limpeza segura dos motores */
    (void)drv_drv8833_brake_all();
    (void)drv_drv8833_enable(false);

    xSemaphoreGive(s_run_mutex);
    return err;
}

esp_err_t imu_auto_calib_measure_ir_crosstalk(calib_blob_t *out_calib)
{
    if (s_run_mutex == NULL) {
        s_run_mutex = xSemaphoreCreateMutexStatic(&s_run_mutex_buf);
        if (s_run_mutex == NULL) {
            return ESP_ERR_INVALID_STATE;
        }
    }

    if (xSemaphoreTake(s_run_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    calib_blob_t calib;
    (void)imu_auto_calib_get_active(&calib);

    float sum_prox[IR_CH_COUNT] = {0.0f, 0.0f, 0.0f};
    float sum_amb[IR_CH_COUNT] = {0.0f, 0.0f, 0.0f};
    uint32_t cnt[IR_CH_COUNT] = {0U, 0U, 0U};
    int64_t last_ts[IR_CH_COUNT] = {0, 0, 0};

    msg_ir_dist_t ir = {0};
    const int64_t start_us = esp_timer_get_time();

    /* Coleta amostras contínuas em campo aberto durante 1000 ms aceitando apenas timestamps novos */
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
                     k_ch_names[ch], (unsigned long)cnt[ch], calib.ir[ch].p_crosstalk);
            continue;
        }
        const float mean_prox = sum_prox[ch] / (float)cnt[ch];
        const float mean_amb = sum_amb[ch] / (float)cnt[ch];
        if (mean_prox >= 230.0f) {
            ESP_LOGW(TAG, "Crosstalk IR [%s]: reflexo/saturacao excessiva (prox=%.1f >= 230); mantendo p_crosstalk=%.2f",
                     k_ch_names[ch], mean_prox, calib.ir[ch].p_crosstalk);
            continue;
        }

        /* Remove c_offset e componente ambiente k_amb*CDATA para isolar apenas o vazamento estrutural */
        const float p_xtalk = prv_clampf(mean_prox - calib.ir[ch].c_offset - (calib.ir[ch].k_amb * mean_amb),
                                         0.0f, 120.0f);
        calib.ir[ch].p_crosstalk = p_xtalk;
        ESP_LOGI(TAG, "Crosstalk IR [%s] (%lu amostras): prox=%.2f amb=%.2f -> p_crosstalk=%.2f",
                 k_ch_names[ch], (unsigned long)cnt[ch], mean_prox, mean_amb, p_xtalk);
    }

    esp_err_t err = imu_auto_calib_set_active(&calib);
    if (err == ESP_OK) {
        esp_err_t nvs_err = storage_nvs_save_calib(&calib);
        if (nvs_err != ESP_OK) {
            ESP_LOGW(TAG, "Crosstalk IR ativo em RAM, mas falha ao gravar NVS: %s", esp_err_to_name(nvs_err));
            err = nvs_err;
        }
    }
    if (out_calib != NULL) {
        memcpy(out_calib, &calib, sizeof(calib));
    }

    xSemaphoreGive(s_run_mutex);
    return err;
}

esp_err_t imu_auto_calib_apply_wheel_scale(float mm_per_count_l,
                                           float mm_per_count_r,
                                           float gear_ratio_eff,
                                           float wheel_diam_mm)
{
    if (!isfinite(mm_per_count_l) || (mm_per_count_l < 0.02f) || (mm_per_count_l > 2.0f) ||
        !isfinite(mm_per_count_r) || (mm_per_count_r < 0.02f) || (mm_per_count_r > 2.0f) ||
        !isfinite(gear_ratio_eff) || (gear_ratio_eff < 5.0f) || (gear_ratio_eff > 200.0f) ||
        !isfinite(wheel_diam_mm) || (wheel_diam_mm < 10.0f) || (wheel_diam_mm > 150.0f)) {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_run_mutex == NULL) {
        s_run_mutex = xSemaphoreCreateMutexStatic(&s_run_mutex_buf);
        if (s_run_mutex == NULL) {
            return ESP_ERR_INVALID_STATE;
        }
    }

    if (xSemaphoreTake(s_run_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    calib_blob_t calib;
    (void)imu_auto_calib_get_active(&calib);
    calib.mm_per_count_left = mm_per_count_l;
    calib.mm_per_count_right = mm_per_count_r;
    calib.gear_ratio_eff = gear_ratio_eff;
    calib.wheel_diam_mm = wheel_diam_mm;

    esp_err_t err = imu_auto_calib_set_active(&calib);
    if (err == ESP_OK) {
        err = drv_encoder_pcnt_set_scale(mm_per_count_l, mm_per_count_r);
    }
    if (err == ESP_OK) {
        err = storage_nvs_save_calib(&calib);
    }

    xSemaphoreGive(s_run_mutex);
    return err;
}
