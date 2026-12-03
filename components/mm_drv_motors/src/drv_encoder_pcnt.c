/**
 * @file drv_encoder_pcnt.c
 * @brief Implementação do driver de encoders em quadratura 4x via PCNT (ESP-IDF v6.1.0).
 *
 * @details
 * Decodificação em quadratura completa (4x):
 * - Canal 0 (`edge = A`, `level = B`): `pos = DECREASE`, `neg = INCREASE`; `high = KEEP`, `low = INVERSE`.
 * - Canal 1 (`edge = B`, `level = A`): `pos = INCREASE`, `neg = DECREASE`; `high = KEEP`, `low = INVERSE`.
 * Dessa forma, quando A avança 90° à frente de B, todas as 4 transições por ciclo
 * incrementam o contador (`+4 ticks/ciclo`), e no sentido inverso decrementam (`-4 ticks/ciclo`).
 *
 * Conversão para deslocamento linear:
 * \f[
 *   \text{mm\_per\_count} = \frac{\pi \cdot D_{\text{wheel\_mm}}}{7 \cdot 4 \cdot \text{N20\_GEAR\_RATIO}}
 * \f]
 */

#include "drv_encoder_pcnt.h"

#include <math.h>
#include <string.h>
#include "board_pins.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "robot_params.h"
#include "topic_bus.h"

static const char *TAG = "mm_drv_enc_pcnt";

/* ============================================================================
 * Constantes de Hardware PCNT e Tarefa 1 kHz
 * ========================================================================== */

#define PCNT_ENC_LOW_LIMIT      (-30000)
#define PCNT_ENC_HIGH_LIMIT     (30000)
#define PCNT_ENC_GLITCH_NS      1000U
#define PCNT_PI_F               3.14159265f

#define ENC_TASK_STACK_BYTES    3584U
#define ENC_TASK_CORE           1
#define ENC_TASK_PRIO           10

/**
 * @brief Tamanho da janela deslizante para cálculo de velocidade nos encoders (8 amostras = ~8 ms).
 * @note  Para redução 100:1 e roda Ø66,5 mm (~0,07461 mm/tick, 2800 CPR), a resolução
 *        é quase 5x mais fina (~9,3 mm/s na janela de 8 ms), garantindo feedback suave na malha 1 kHz.
 */
#define ENC_VEL_WIN_LEN         8U

/* ============================================================================
 * Estado Interno Estático
 * ========================================================================== */

static bool s_initialized = false;
static pcnt_unit_handle_t s_unit_left = NULL;
static pcnt_unit_handle_t s_unit_right = NULL;

static float s_wheel_diam_mm = WHEEL_DIAMETER_MM_DEFAULT;
static float s_mm_per_count_left = MM_PER_COUNT_DEFAULT;
static float s_mm_per_count_right = MM_PER_COUNT_DEFAULT;
/* Sinais lógicos padrão provenientes da redução N20 100:1 (garantem +ticks ao avançar em +X). */
static int8_t s_sign_left = ENC_LEFT_DIR_SIGN;
static int8_t s_sign_right = ENC_RIGHT_DIR_SIGN;

static int s_prev_hw_left = 0;
static int s_prev_hw_right = 0;
static int64_t s_total_ticks_left = 0;
static int64_t s_total_ticks_right = 0;
static int64_t s_prev_sample_us = 0;

/* Ring buffer estático em BSS para estimativa suavizada de velocidade por janela de 8 ms */
static int64_t s_win_ts_us[ENC_VEL_WIN_LEN];
static int64_t s_win_tot_l[ENC_VEL_WIN_LEN];
static int64_t s_win_tot_r[ENC_VEL_WIN_LEN];
static uint8_t s_win_head = 0U;
static uint8_t s_win_fill = 0U;

static portMUX_TYPE s_enc_mux = portMUX_INITIALIZER_UNLOCKED;

static TaskHandle_t s_odom_task_handle = NULL;
static StackType_t s_odom_task_stack[ENC_TASK_STACK_BYTES];
static StaticTask_t s_odom_task_tcb;

/* ============================================================================
 * Helpers Internos
 * ========================================================================== */

/**
 * @brief Cria e habilita uma unidade PCNT em quadratura 4x com filtro e pull-ups.
 */
static esp_err_t prv_setup_quadrature_unit(gpio_num_t pin_a,
                                           gpio_num_t pin_b,
                                           pcnt_unit_handle_t *out_unit)
{
    const pcnt_unit_config_t unit_cfg = {
        .group_id = 0,
        .clk_src = PCNT_CLK_SRC_DEFAULT,
        .low_limit = PCNT_ENC_LOW_LIMIT,
        .high_limit = PCNT_ENC_HIGH_LIMIT,
        .intr_priority = 0,
        .flags = {
            .accum_count = 1,
        },
    };
    pcnt_unit_handle_t unit = NULL;
    ESP_RETURN_ON_ERROR(pcnt_new_unit(&unit_cfg, &unit), TAG, "pcnt_new_unit");

    const pcnt_glitch_filter_config_t filter_cfg = {
        .max_glitch_ns = PCNT_ENC_GLITCH_NS,
    };
    ESP_RETURN_ON_ERROR(pcnt_unit_set_glitch_filter(unit, &filter_cfg), TAG, "glitch_filter");

    /* Canal A: borda em A controlada pelo nível de B */
    const pcnt_chan_config_t chan_a_cfg = {
        .edge_gpio_num = (int)pin_a,
        .level_gpio_num = (int)pin_b,
    };
    pcnt_channel_handle_t chan_a = NULL;
    ESP_RETURN_ON_ERROR(pcnt_new_channel(unit, &chan_a_cfg, &chan_a), TAG, "new_channel A");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(chan_a,
                                                      PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                                      PCNT_CHANNEL_EDGE_ACTION_INCREASE),
                        TAG, "edge_action A");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(chan_a,
                                                       PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                       PCNT_CHANNEL_LEVEL_ACTION_INVERSE),
                        TAG, "level_action A");

    /* Canal B: borda em B controlada pelo nível de A (sinais invertidos para quadratura 4x) */
    const pcnt_chan_config_t chan_b_cfg = {
        .edge_gpio_num = (int)pin_b,
        .level_gpio_num = (int)pin_a,
    };
    pcnt_channel_handle_t chan_b = NULL;
    ESP_RETURN_ON_ERROR(pcnt_new_channel(unit, &chan_b_cfg, &chan_b), TAG, "new_channel B");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(chan_b,
                                                      PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                      PCNT_CHANNEL_EDGE_ACTION_DECREASE),
                        TAG, "edge_action B");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(chan_b,
                                                       PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                       PCNT_CHANNEL_LEVEL_ACTION_INVERSE),
                        TAG, "level_action B");

    /* Habilita pull-up interno nos dois pinos de quadratura após associação aos canais PCNT. */
    ESP_RETURN_ON_ERROR(gpio_set_pull_mode(pin_a, GPIO_PULLUP_ONLY), TAG, "pullup pin_a");
    ESP_RETURN_ON_ERROR(gpio_set_pull_mode(pin_b, GPIO_PULLUP_ONLY), TAG, "pullup pin_b");

    /* Watch points obrigatórios nos limites para acionar accum_count antes de pcnt_unit_enable(). */
    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(unit, PCNT_ENC_HIGH_LIMIT), TAG, "watch high");
    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(unit, PCNT_ENC_LOW_LIMIT), TAG, "watch low");

    ESP_RETURN_ON_ERROR(pcnt_unit_enable(unit), TAG, "unit_enable");
    ESP_RETURN_ON_ERROR(pcnt_unit_clear_count(unit), TAG, "clear_count");
    ESP_RETURN_ON_ERROR(pcnt_unit_start(unit), TAG, "unit_start");

    *out_unit = unit;
    return ESP_OK;
}

static void prv_task_odom_pcnt(void *arg)
{
    (void)arg;
    const TickType_t period_ticks = pdMS_TO_TICKS(TASK_CTRL_PERIOD_MS);
    TickType_t last_wake = xTaskGetTickCount();

    ESP_LOGI(TAG, "task_odom_pcnt iniciada (Core=%d, Prio=%d, Periodo=%u ms)",
             ENC_TASK_CORE, ENC_TASK_PRIO, (unsigned)TASK_CTRL_PERIOD_MS);

    for (;;) {
        msg_odom_raw_t odom = {0};
        if (drv_encoder_pcnt_sample(&odom) == ESP_OK) {
            (void)topic_bus_pub_odom_raw(&odom);
        }
        (void)xTaskDelayUntil(&last_wake, (period_ticks > 0) ? period_ticks : 1);
    }
}

/* ============================================================================
 * API Pública do Driver de Encoders PCNT
 * ========================================================================== */

esp_err_t drv_encoder_pcnt_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }

    ESP_RETURN_ON_ERROR(prv_setup_quadrature_unit(PIN_ENC_L_A, PIN_ENC_L_B, &s_unit_left),
                        TAG, "setup PCNT esquerdo");
    ESP_RETURN_ON_ERROR(prv_setup_quadrature_unit(PIN_ENC_R_A, PIN_ENC_R_B, &s_unit_right),
                        TAG, "setup PCNT direito");

    portENTER_CRITICAL(&s_enc_mux);
    s_wheel_diam_mm = WHEEL_DIAMETER_MM_DEFAULT;
    s_mm_per_count_left = MM_PER_COUNT_DEFAULT;
    s_mm_per_count_right = MM_PER_COUNT_DEFAULT;
    s_sign_left = ENC_LEFT_DIR_SIGN;
    s_sign_right = ENC_RIGHT_DIR_SIGN;
    s_prev_hw_left = 0;
    s_prev_hw_right = 0;
    s_total_ticks_left = 0;
    s_total_ticks_right = 0;
    s_prev_sample_us = esp_timer_get_time();
    s_win_head = 0U;
    s_win_fill = 0U;
    memset(s_win_ts_us, 0, sizeof(s_win_ts_us));
    memset(s_win_tot_l, 0, sizeof(s_win_tot_l));
    memset(s_win_tot_r, 0, sizeof(s_win_tot_r));
    portEXIT_CRITICAL(&s_enc_mux);

    s_initialized = true;
    ESP_LOGI(TAG, "Encoders PCNT 4x prontos (L=%d/%d, R=%d/%d, signs=%d/%d, CPR=%.0f, mm/tick=%.5f/%.5f)",
             PIN_ENC_L_A, PIN_ENC_L_B, PIN_ENC_R_A, PIN_ENC_R_B,
             (int)s_sign_left, (int)s_sign_right,
             ENCODER_CPR_WHEEL, s_mm_per_count_left, s_mm_per_count_right);
    return ESP_OK;
}

esp_err_t drv_encoder_pcnt_set_scale(float mm_per_count_left, float mm_per_count_right)
{
    /* Valida faixa física ampla (0,01..2,0 mm/tick) cobrindo reduções ~10:1 a 200:1 (ex.: N20 100:1). */
    ESP_RETURN_ON_FALSE(isfinite(mm_per_count_left) && isfinite(mm_per_count_right) &&
                        (mm_per_count_left >= 0.01f) && (mm_per_count_left <= 2.0f) &&
                        (mm_per_count_right >= 0.01f) && (mm_per_count_right <= 2.0f),
                        ESP_ERR_INVALID_ARG, TAG, "escala mm/tick invalida");

    /* Diâmetro equivalente apenas para telemetria/compatibilidade assumindo ENCODER_CPR_WHEEL nominal */
    const float equiv_diam_mm = (0.5f * (mm_per_count_left + mm_per_count_right) * ENCODER_CPR_WHEEL) / PCNT_PI_F;

    portENTER_CRITICAL(&s_enc_mux);
    s_mm_per_count_left = mm_per_count_left;
    s_mm_per_count_right = mm_per_count_right;
    s_wheel_diam_mm = equiv_diam_mm;
    portEXIT_CRITICAL(&s_enc_mux);

    ESP_LOGI(TAG, "Escalas PCNT atualizadas: L=%.6f R=%.6f mm/tick (D_eq=%.2f mm)",
             mm_per_count_left, mm_per_count_right, equiv_diam_mm);
    return ESP_OK;
}

void drv_encoder_pcnt_get_scale(float *out_left, float *out_right)
{
    portENTER_CRITICAL(&s_enc_mux);
    const float l = s_mm_per_count_left;
    const float r = s_mm_per_count_right;
    portEXIT_CRITICAL(&s_enc_mux);

    if (out_left != NULL) {
        *out_left = l;
    }
    if (out_right != NULL) {
        *out_right = r;
    }
}

esp_err_t drv_encoder_pcnt_set_wheel_params(float wheel_diam_mm)
{
    ESP_RETURN_ON_FALSE(isfinite(wheel_diam_mm) && (wheel_diam_mm >= 5.0f) && (wheel_diam_mm <= 150.0f),
                        ESP_ERR_INVALID_ARG, TAG, "wheel_diam_mm invalido");

    const float mm_per_cnt = (PCNT_PI_F * wheel_diam_mm) / ENCODER_CPR_WHEEL;
    return drv_encoder_pcnt_set_scale(mm_per_cnt, mm_per_cnt);
}

esp_err_t drv_encoder_pcnt_set_signs(int8_t left_sign, int8_t right_sign)
{
    ESP_RETURN_ON_FALSE(((left_sign == 1) || (left_sign == -1)) &&
                        ((right_sign == 1) || (right_sign == -1)),
                        ESP_ERR_INVALID_ARG, TAG, "sinal deve ser +1 ou -1");

    portENTER_CRITICAL(&s_enc_mux);
    s_sign_left = left_sign;
    s_sign_right = right_sign;
    portEXIT_CRITICAL(&s_enc_mux);
    return ESP_OK;
}

esp_err_t drv_encoder_pcnt_reset_counts(void)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "nao inicializado");

    ESP_RETURN_ON_ERROR(pcnt_unit_clear_count(s_unit_left), TAG, "clear L");
    ESP_RETURN_ON_ERROR(pcnt_unit_clear_count(s_unit_right), TAG, "clear R");

    portENTER_CRITICAL(&s_enc_mux);
    s_prev_hw_left = 0;
    s_prev_hw_right = 0;
    s_total_ticks_left = 0;
    s_total_ticks_right = 0;
    s_prev_sample_us = esp_timer_get_time();
    s_win_head = 0U;
    s_win_fill = 0U;
    memset(s_win_ts_us, 0, sizeof(s_win_ts_us));
    memset(s_win_tot_l, 0, sizeof(s_win_tot_l));
    memset(s_win_tot_r, 0, sizeof(s_win_tot_r));
    portEXIT_CRITICAL(&s_enc_mux);
    return ESP_OK;
}

esp_err_t drv_encoder_pcnt_sample(msg_odom_raw_t *out)
{
    ESP_RETURN_ON_FALSE(out != NULL, ESP_ERR_INVALID_ARG, TAG, "out nulo");
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "nao inicializado");

    int raw_left = 0;
    int raw_right = 0;
    ESP_RETURN_ON_ERROR(pcnt_unit_get_count(s_unit_left, &raw_left), TAG, "get_count L");
    ESP_RETURN_ON_ERROR(pcnt_unit_get_count(s_unit_right, &raw_right), TAG, "get_count R");

    const int64_t now_us = esp_timer_get_time();

    portENTER_CRITICAL(&s_enc_mux);
    const int32_t dl = (int32_t)((uint32_t)raw_left - (uint32_t)s_prev_hw_left) * (int32_t)s_sign_left;
    const int32_t dr = (int32_t)((uint32_t)raw_right - (uint32_t)s_prev_hw_right) * (int32_t)s_sign_right;
    s_prev_hw_left = raw_left;
    s_prev_hw_right = raw_right;

    s_total_ticks_left += (int64_t)dl;
    s_total_ticks_right += (int64_t)dr;

    float dt_s = (s_prev_sample_us > 0)
                     ? ((float)(now_us - s_prev_sample_us) * 1e-6f)
                     : ((float)TASK_CTRL_PERIOD_MS * 0.001f);
    if (dt_s < 1e-4f) {
        dt_s = 1e-4f;
    }
    s_prev_sample_us = now_us;

    const float mm_l = s_mm_per_count_left;
    const float mm_r = s_mm_per_count_right;
    const int64_t tot_l = s_total_ticks_left;
    const int64_t tot_r = s_total_ticks_right;

    /* Insere a leitura corrente no ring buffer circular de 8 amostras (~8 ms a 1 kHz)
     * e obtém o par mais antigo para diferenciar velocidade sem saltos de 1 tick/ms. */
    s_win_ts_us[s_win_head] = now_us;
    s_win_tot_l[s_win_head] = tot_l;
    s_win_tot_r[s_win_head] = tot_r;
    s_win_head = (uint8_t)((s_win_head + 1U) % ENC_VEL_WIN_LEN);
    if (s_win_fill < ENC_VEL_WIN_LEN) {
        s_win_fill++;
    }

    int64_t oldest_ts = now_us;
    int64_t oldest_l = tot_l;
    int64_t oldest_r = tot_r;
    const uint8_t win_fill = s_win_fill;
    if (win_fill >= 2U) {
        const uint8_t oldest_idx = (uint8_t)((s_win_head + ENC_VEL_WIN_LEN - win_fill) % ENC_VEL_WIN_LEN);
        oldest_ts = s_win_ts_us[oldest_idx];
        oldest_l = s_win_tot_l[oldest_idx];
        oldest_r = s_win_tot_r[oldest_idx];
    }
    portEXIT_CRITICAL(&s_enc_mux);

    /* Deslocamentos continuam rigorosamente instantâneos (1 ms) para integração exata no EKF */
    const float dist_l_mm = (float)dl * mm_l;
    const float dist_r_mm = (float)dr * mm_r;

    /* Velocidade usa a janela deslizante de 8 amostras sempre que dt_win >= 100 us */
    float vel_l_mm_s = dist_l_mm / dt_s;
    float vel_r_mm_s = dist_r_mm / dt_s;
    if (win_fill >= 2U) {
        const float dt_win_s = (float)(now_us - oldest_ts) * 1e-6f;
        if (dt_win_s >= 1e-4f) {
            vel_l_mm_s = ((float)(tot_l - oldest_l) * mm_l) / dt_win_s;
            vel_r_mm_s = ((float)(tot_r - oldest_r) * mm_r) / dt_win_s;
        }
    }

    out->timestamp_us = now_us;
    out->delta_ticks_left = dl;
    out->delta_ticks_right = dr;
    out->total_ticks_left = tot_l;
    out->total_ticks_right = tot_r;
    out->dist_left_mm = dist_l_mm;
    out->dist_right_mm = dist_r_mm;
    out->vel_left_mm_s = vel_l_mm_s;
    out->vel_right_mm_s = vel_r_mm_s;
    out->dt_s = dt_s;

    return ESP_OK;
}

esp_err_t drv_encoder_pcnt_start_task(void)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "drv_encoder_pcnt_init nao executado");

    if (s_odom_task_handle != NULL) {
        return ESP_OK;
    }

    s_odom_task_handle = xTaskCreateStaticPinnedToCore(
        prv_task_odom_pcnt,
        "task_odom_pcnt",
        ENC_TASK_STACK_BYTES,
        NULL,
        ENC_TASK_PRIO,
        s_odom_task_stack,
        &s_odom_task_tcb,
        ENC_TASK_CORE
    );
    if (s_odom_task_handle == NULL) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
