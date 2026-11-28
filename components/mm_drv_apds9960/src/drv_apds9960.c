/**
 * @file drv_apds9960.c
 * @brief Implementação do driver e pipeline anti-outliers dos 3 sensores APDS-9960.
 *
 * @details
 * Mapa de registradores relevantes do APDS-9960 (Broadcom / Avago):
 * - `0x80 ENABLE`     : `0x05` = `PON (bit0) | PEN (bit2)` (WEN=0, GEN=0)
 * - `0x81 ATIME`      : `0xFF` = 1 ciclo ALS (2,78 ms) para amostragem periódica de `CDATA`
 * - `0x83 WTIME`      : `0xFF` = valor padrão (inativo com `WEN=0`)
 * - `0x8E PPULSE`     : `0x47` = `PPLEN=8us (01b << 6)` | `7` -> 8 pulsos IR
 * - `0x8F CONTROL`    : `0x44` = `LDRIVE=50mA (01b << 6)` | `PGAIN=2x (01b << 2)` | `AGAIN=1x`
 * - `0x90 CONFIG2`    : `0x01` = configuração padrão sem boost LED ou interrupções de saturação
 * - `0x92 ID`         : `0xAB` = identificador fixo de silício APDS-9960
 * - `0x93 STATUS`     : `bit0=AVALID`, `bit1=PVALID`, `bit6=PGSAT`, `bit7=CPSAT`
 * - `0x94..0x95 CDATA`: contagem ALS Clear de 16 bits little-endian (`CDATAL/CDATAH`)
 * - `0x9C PDATA`      : contagem de proximidade de 8 bits (`0..255`)
 * - `0x9D POFFSET_UR` : compensação de offset superior/direito (`0x00`)
 * - `0x9E POFFSET_DL` : compensação de offset inferior/esquerdo (`0x00`)
 * - `0x9F CONFIG3`    : `0x00` = todos os 4 fotodiodos habilitados sem mascaramento
 * - `0xE5 PICLEAR`    : escrita limpa flags de interrupção/saturação de proximidade
 */

#include "drv_apds9960.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "board_pins.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal_i2c_bus.h"
#include "robot_params.h"
#include "topic_bus.h"

static const char *TAG = "mm_drv_apds9960";

/* ============================================================================
 * Registradores e Constantes do APDS-9960
 * ========================================================================== */

#define APDS_REG_ENABLE             0x80U
#define APDS_REG_ATIME              0x81U
#define APDS_REG_WTIME              0x83U
#define APDS_REG_PPULSE             0x8EU
#define APDS_REG_CONTROL            0x8FU
#define APDS_REG_CONFIG2            0x90U
#define APDS_REG_ID                 0x92U
#define APDS_REG_STATUS             0x93U
#define APDS_REG_CDATAL             0x94U
#define APDS_REG_PDATA              0x9CU
#define APDS_REG_POFFSET_UR         0x9DU
#define APDS_REG_POFFSET_DL         0x9EU
#define APDS_REG_CONFIG3            0x9FU
#define APDS_REG_PICLEAR            0xE5U

/* Identificadores de silício suportados no registrador ID (0x92):
 * - 0xAB: Broadcom/Avago APDS-9960 original
 * - 0xA8: módulo compatível comum encontrado em lotes de terceiros
 * - 0x9C: revisão alternativa documentada em drivers de referência (ex.: SparkFun)
 * - 0x9E: módulo compatível presente nos canais FRONT/RIGHT desta bancada */
#define APDS_CHIP_ID_BROADCOM       0xABU
#define APDS_CHIP_ID_CLONE_A8       0xA8U
#define APDS_CHIP_ID_REV_9C         0x9CU
#define APDS_CHIP_ID_CLONE_9E       0x9EU

#define APDS_ENABLE_PROX_ONLY       0x05U /**< PON (0x01) | PEN (0x04) */
#define APDS_ENABLE_PROX_AND_ALS    0x07U /**< PON (0x01) | AEN (0x02) | PEN (0x04) */
#define APDS_ATIME_1_CYCLE          0xFFU /**< 2,78 ms para leitura periódica opcional de CDATA */
#define APDS_WTIME_DEFAULT          0xFFU
#define APDS_PPULSE_8US_8PULSES     0x47U /**< PPLEN=8us (0x40) | 8 pulsos (0x07) */
#define APDS_CONTROL_50MA_2X        0x44U /**< LDRIVE=50mA (0x40) | PGAIN=2x (0x04) | AGAIN=1x */
#define APDS_CONFIG2_DEFAULT        0x01U
#define APDS_CONFIG3_DEFAULT        0x00U
#define APDS_POFFSET_DEFAULT        0x00U

#define APDS_STATUS_AVALID          (1U << 0)
#define APDS_STATUS_PVALID          (1U << 1)
#define APDS_STATUS_PGSAT           (1U << 6)

#define APDS_I2C_TIMEOUT_MS         5     /**< Timeout estrito de transação I2C (5 ms) */
#define APDS_ERR_STREAK_RECOVER     3U    /**< Dispara bus recovery após 3 falhas seguidas */
#define APDS_ALS_POLL_DIVIDER       40U   /**< Atualiza CDATA a ~5 Hz (a cada 40 ciclos de 200 Hz) */
#define APDS_GLITCH_DELTA_MIN       20    /**< Salto mínimo para classificar 0x00/0xFF como glitch */

#define APDS_TASK_STACK_BYTES       4096U
#define APDS_TASK_CORE              1
#define APDS_TASK_PRIO              8

/* ============================================================================
 * Estado Interno por Canal e Memória Estática da Tarefa
 * ========================================================================== */

typedef struct {
    bool initialized;
    bool online;
    bool is_i2c0;
    i2c_master_dev_handle_t i2c0_dev;
    hal_i2c1_dev_t i2c1_dev;

    /* Controle de falhas e cadência ALS */
    uint8_t err_streak;
    uint8_t pvalid_miss_streak;
    uint16_t als_cycle_cnt;
    bool als_armed;
    uint16_t last_ambient;

    /* Filtro anti-glitch (0x00/0xFF) */
    bool has_prev_raw;
    uint8_t prev_raw;
    uint8_t extreme_pending_cnt;
    uint8_t extreme_pending_val;

    /* Buffer circular mediana-3 */
    uint8_t med_buf[3];
    uint8_t med_count;
    uint8_t med_idx;

    /* Gate de inovação cinemática */
    bool has_filtered_dist;
    float filtered_dist_mm;
    bool jump_pending;
    float jump_candidate_mm;
    int64_t last_sample_us;

    /* Última amostra publicada */
    ir_sample_t latest;
} apds_channel_ctx_t;

static apds_channel_ctx_t s_ch[IR_CH_COUNT];
static calib_ir_curve_t s_calib[IR_CH_COUNT];
static portMUX_TYPE s_state_mux = portMUX_INITIALIZER_UNLOCKED;

static bool s_driver_ready = false;
static TaskHandle_t s_sides_task_handle = NULL;
static StackType_t s_sides_task_stack[APDS_TASK_STACK_BYTES];
static StaticTask_t s_sides_task_tcb;

/* ============================================================================
 * Helpers Internos de I2C, Filtro e Linearização
 * ========================================================================== */

static const char *prv_ch_name(ir_channel_t ch)
{
    switch (ch) {
    case IR_CH_FRONT: return "FRONT";
    case IR_CH_LEFT:  return "LEFT";
    case IR_CH_RIGHT: return "RIGHT";
    default:          return "UNKNOWN";
    }
}

/**
 * @brief Define curva física padrão conservadora antes da calibração em NVS/auto-calib.
 */
static void prv_set_default_curves(void)
{
    /* Alinha a curva padrão inicial com imu_auto_calib_init_defaults() para leitura consistente
     * antes mesmo de carregar ou executar a calibração NVS. */
    const calib_ir_curve_t def = {
        .alpha = 160000.0f,
        .beta = 1.90f,
        .c_offset = 2.0f,
        .d0_mm = 12.0f,
        .k_amb = 0.002f,
        .p_crosstalk = 3.0f,
    };
    portENTER_CRITICAL(&s_state_mux);
    for (size_t i = 0; i < IR_CH_COUNT; i++) {
        s_calib[i] = def;
    }
    portEXIT_CRITICAL(&s_state_mux);
}

/**
 * @brief Calcula a mediana de 3 valores de 8 bits sem alocação nem ordenação pesada.
 */
static uint8_t prv_med3_u8(uint8_t a, uint8_t b, uint8_t c)
{
    if (a > b) {
        uint8_t t = a;
        a = b;
        b = t;
    }
    if (b > c) {
        uint8_t t = b;
        b = c;
        c = t;
    }
    if (a > b) {
        b = a;
    }
    return b;
}

/**
 * @brief Abstrai escrita de registrador sobre I2C0 ou I2C1 SDA-Mux para evitar duplicação.
 */
static esp_err_t prv_write_reg(const apds_channel_ctx_t *ctx, uint8_t reg, uint8_t val)
{
    if (ctx->is_i2c0) {
        return hal_i2c0_write_reg(ctx->i2c0_dev, reg, val, APDS_I2C_TIMEOUT_MS);
    }
    return hal_i2c1_write_reg(&ctx->i2c1_dev, reg, val, APDS_I2C_TIMEOUT_MS);
}

/**
 * @brief Abstrai envio de comando de 1 byte (ex.: PICLEAR 0xE5) sobre I2C0 ou I2C1.
 */
static esp_err_t prv_write_cmd(const apds_channel_ctx_t *ctx, uint8_t cmd)
{
    if (ctx->is_i2c0) {
        return hal_i2c0_write_cmd(ctx->i2c0_dev, cmd, APDS_I2C_TIMEOUT_MS);
    }
    return hal_i2c1_write_cmd(&ctx->i2c1_dev, cmd, APDS_I2C_TIMEOUT_MS);
}

/**
 * @brief Abstrai leitura burst de registradores sobre I2C0 ou I2C1 SDA-Mux.
 */
static esp_err_t prv_burst_read(const apds_channel_ctx_t *ctx, uint8_t start_reg, uint8_t *buf, size_t len)
{
    if (ctx->is_i2c0) {
        return hal_i2c0_burst_read(ctx->i2c0_dev, start_reg, buf, len, APDS_I2C_TIMEOUT_MS);
    }
    return hal_i2c1_burst_read(&ctx->i2c1_dev, start_reg, buf, len, APDS_I2C_TIMEOUT_MS);
}

/**
 * @brief Verifica se o byte lido no registrador `ID (0x92)` pertence à lista de
 *        chips APDS-9960 originais ou compatíveis validados neste projeto.
 *
 * @note Rejeita explicitamente `0x00` e `0xFF` (barramento flutuante/preso) e
 *       qualquer código desconhecido fora da lista explícita.
 */
static bool prv_is_supported_chip_id(uint8_t chip_id)
{
    return (chip_id == APDS_CHIP_ID_BROADCOM) ||
           (chip_id == APDS_CHIP_ID_CLONE_A8) ||
           (chip_id == APDS_CHIP_ID_REV_9C) ||
           (chip_id == APDS_CHIP_ID_CLONE_9E);
}

/**
 * @brief Verifica ID (`0x92`) e aplica toda a tabela de registradores do APDS-9960.
 */
static esp_err_t prv_config_sensor(ir_channel_t ch)
{
    apds_channel_ctx_t *ctx = &s_ch[ch];
    uint8_t chip_id = 0U;

    esp_err_t ret = prv_burst_read(ctx, APDS_REG_ID, &chip_id, 1U);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "APDS9960 [%s]: falha ao ler ID (0x92): %s",
                 prv_ch_name(ch), esp_err_to_name(ret));
        return ret;
    }
    if (!prv_is_supported_chip_id(chip_id)) {
        ESP_LOGE(TAG, "APDS9960 [%s]: ID invalido 0x%02X (suportados: 0xAB, 0xA8, 0x9C, 0x9E)",
                 prv_ch_name(ch), chip_id);
        return ESP_ERR_INVALID_RESPONSE;
    }

    if (chip_id != APDS_CHIP_ID_BROADCOM) {
        ESP_LOGW(TAG, "APDS9960 [%s]: chip compativel detectado (ID=0x%02X; nominal Broadcom=0xAB)",
                 prv_ch_name(ch), chip_id);
    } else {
        ESP_LOGI(TAG, "APDS9960 [%s]: chip Broadcom original detectado (ID=0x%02X)",
                 prv_ch_name(ch), chip_id);
    }

    /* Coloca em sleep/PON antes de ajustar ganhos e temporização. */
    ESP_RETURN_ON_ERROR(prv_write_reg(ctx, APDS_REG_ENABLE, 0x00U), TAG, "ENABLE=0x00");
    ESP_RETURN_ON_ERROR(prv_write_reg(ctx, APDS_REG_ATIME, APDS_ATIME_1_CYCLE), TAG, "ATIME");
    ESP_RETURN_ON_ERROR(prv_write_reg(ctx, APDS_REG_WTIME, APDS_WTIME_DEFAULT), TAG, "WTIME");
    ESP_RETURN_ON_ERROR(prv_write_reg(ctx, APDS_REG_PPULSE, APDS_PPULSE_8US_8PULSES), TAG, "PPULSE");
    ESP_RETURN_ON_ERROR(prv_write_reg(ctx, APDS_REG_CONTROL, APDS_CONTROL_50MA_2X), TAG, "CONTROL");
    ESP_RETURN_ON_ERROR(prv_write_reg(ctx, APDS_REG_CONFIG2, APDS_CONFIG2_DEFAULT), TAG, "CONFIG2");
    ESP_RETURN_ON_ERROR(prv_write_reg(ctx, APDS_REG_POFFSET_UR, APDS_POFFSET_DEFAULT), TAG, "POFFSET_UR");
    ESP_RETURN_ON_ERROR(prv_write_reg(ctx, APDS_REG_POFFSET_DL, APDS_POFFSET_DEFAULT), TAG, "POFFSET_DL");
    ESP_RETURN_ON_ERROR(prv_write_reg(ctx, APDS_REG_CONFIG3, APDS_CONFIG3_DEFAULT), TAG, "CONFIG3");

    /* Limpa eventuais flags pendentes e habilita apenas PON | PEN (0x05). */
    (void)prv_write_cmd(ctx, APDS_REG_PICLEAR);
    ESP_RETURN_ON_ERROR(prv_write_reg(ctx, APDS_REG_ENABLE, APDS_ENABLE_PROX_ONLY), TAG, "ENABLE=0x05");

    ctx->online = true;
    ctx->als_armed = false;
    ctx->als_cycle_cnt = 0U;
    return ESP_OK;
}

/**
 * @brief Converte contagem de proximidade e luz ambiente em distância calibrada (mm).
 *
 * @details
 * Fórmula inversa do modelo óptico definido em `calib_types.h`:
 * `P_eff = max(P_raw - c_offset - k_amb * C_raw - p_crosstalk, 0.5f)`
 * `d_mm  = (alpha / P_eff)^(1 / beta) - d0_mm`
 */
static float prv_raw_to_dist_mm(ir_channel_t ch, uint8_t med_raw_p, uint16_t raw_ambient)
{
    calib_ir_curve_t curve;
    portENTER_CRITICAL(&s_state_mux);
    curve = s_calib[ch];
    portEXIT_CRITICAL(&s_state_mux);

    if ((curve.alpha <= 1.0f) || (curve.beta <= 0.1f)) {
        return SENSOR_IR_MAX_VALID_MM;
    }

    float p_eff = (float)med_raw_p - curve.c_offset
                  - (curve.k_amb * (float)raw_ambient)
                  - curve.p_crosstalk;
    if (p_eff < 0.5f) {
        p_eff = 0.5f;
    }

    float d_mm = powf(curve.alpha / p_eff, 1.0f / curve.beta) - curve.d0_mm;
    if (!isfinite(d_mm)) {
        d_mm = SENSOR_IR_MAX_VALID_MM;
    }
    d_mm = fmaxf(SENSOR_IR_MIN_VALID_MM, fminf(SENSOR_IR_MAX_VALID_MM, d_mm));
    return d_mm;
}

/**
 * @brief Calcula o passo máximo fisicamente admissível entre duas amostras (gate cinemático).
 */
static float prv_compute_max_step_mm(ir_channel_t ch, float dt_s)
{
    msg_robot_pose_t pose;
    float v_chan_mm_s = EXPLORE_V_MAX_MM_S;

    if (topic_bus_peek_robot_pose(&pose) == ESP_OK) {
        const float v_lin = fabsf(pose.v_mm_s);
        const float omega = fabsf(pose.omega_rad_s);
        if (ch == IR_CH_FRONT) {
            v_chan_mm_s = v_lin + (omega * 40.0f);
        } else {
            /* Sensores laterais ficam deslocados L_SIDE_MM à frente do eixo: guinada
             * gera componente aparente lateral proporcional a omega * L_SIDE_MM. */
            v_chan_mm_s = (0.4f * v_lin) + (omega * (L_SIDE_MM + 40.0f));
        }
    }

    /* Margem base de 15 mm absorve ruído residual de quantização e pequenas inclinações. */
    return ((v_chan_mm_s + 300.0f) * dt_s) + 15.0f;
}

/**
 * @brief Zera o histórico de filtragem de um canal sem perder a referência I2C/calibração.
 */
static void prv_reset_channel_filter(apds_channel_ctx_t *ctx)
{
    ctx->pvalid_miss_streak = 0U;
    ctx->has_prev_raw = false;
    ctx->prev_raw = 0U;
    ctx->extreme_pending_cnt = 0U;
    ctx->extreme_pending_val = 0U;
    ctx->med_count = 0U;
    ctx->med_idx = 0U;
    ctx->has_filtered_dist = false;
    ctx->filtered_dist_mm = SENSOR_IR_MAX_VALID_MM;
    ctx->jump_pending = false;
    ctx->jump_candidate_mm = SENSOR_IR_MAX_VALID_MM;
    ctx->last_sample_us = 0;
    memset(&ctx->latest, 0, sizeof(ctx->latest));
}

/**
 * @brief Executa leitura, recuperação de falhas e pipeline completo de filtragem de 1 canal.
 */
static esp_err_t prv_read_and_filter_channel(ir_channel_t ch, ir_sample_t *out_sample)
{
    apds_channel_ctx_t *ctx = &s_ch[ch];
    const int64_t now_us = esp_timer_get_time();

    if (!ctx->initialized || !ctx->online) {
        out_sample->valid = false;
        out_sample->timestamp_us = now_us;
        return ESP_ERR_INVALID_STATE;
    }

    /* Burst único de 10 bytes: STATUS(0x93), CDATA(0x94..0x95), RGB(0x96..0x9B), PDATA(0x9C). */
    uint8_t burst[10] = {0};
    esp_err_t ret = prv_burst_read(ctx, APDS_REG_STATUS, burst, sizeof(burst));
    if (ret != ESP_OK) {
        ctx->err_streak++;
        if (ctx->err_streak >= APDS_ERR_STREAK_RECOVER) {
            ESP_LOGW(TAG, "APDS9960 [%s]: %u falhas seguidas (%s) -> bus recovery",
                     prv_ch_name(ch), (unsigned)ctx->err_streak, esp_err_to_name(ret));
            ctx->err_streak = 0U;
            if (ctx->is_i2c0) {
                (void)hal_i2c0_recover_bus();
            } else {
                (void)hal_i2c1_recover_bus();
            }
            (void)prv_config_sensor(ch);
        }
        *out_sample = ctx->latest;
        out_sample->timestamp_us = now_us;
        out_sample->valid = false;
        return ret;
    }
    ctx->err_streak = 0U;

    const uint8_t status = burst[0];
    const uint16_t cdata = (uint16_t)burst[1] | ((uint16_t)burst[2] << 8);
    const uint8_t raw_p = burst[9];

    /* Captura opcional periódica de luz ambiente (CDATA) quando ciclo ALS concluir. */
    if ((status & APDS_STATUS_AVALID) != 0U) {
        ctx->last_ambient = cdata;
        if (ctx->als_armed) {
            (void)prv_write_reg(ctx, APDS_REG_ENABLE, APDS_ENABLE_PROX_ONLY);
            ctx->als_armed = false;
        }
    } else if (!ctx->als_armed) {
        ctx->als_cycle_cnt++;
        if (ctx->als_cycle_cnt >= APDS_ALS_POLL_DIVIDER) {
            ctx->als_cycle_cnt = 0U;
            if (prv_write_reg(ctx, APDS_REG_ENABLE, APDS_ENABLE_PROX_AND_ALS) == ESP_OK) {
                ctx->als_armed = true;
            }
        }
    } else {
        /* Aguardando conclusão de ATIME=2,78ms; se passar de 3 ciclos, restaura PON|PEN. */
        ctx->als_cycle_cnt++;
        if (ctx->als_cycle_cnt > 3U) {
            ctx->als_cycle_cnt = 0U;
            (void)prv_write_reg(ctx, APDS_REG_ENABLE, APDS_ENABLE_PROX_ONLY);
            ctx->als_armed = false;
        }
    }

    /* 1. Descarte obrigatório em saturação do fotodiodo de proximidade (PGSAT bit 6). */
    if ((status & APDS_STATUS_PGSAT) != 0U) {
        (void)prv_write_cmd(ctx, APDS_REG_PICLEAR);
        *out_sample = ctx->latest;
        out_sample->timestamp_us = now_us;
        out_sample->valid = false;
        return ESP_ERR_INVALID_RESPONSE;
    }

    /* 2. Verifica PVALID (bit 1): se conversão ainda não terminou, preserva saída anterior. */
    if ((status & APDS_STATUS_PVALID) == 0U) {
        ctx->pvalid_miss_streak++;
        *out_sample = ctx->latest;
        out_sample->timestamp_us = now_us;
        if (ctx->pvalid_miss_streak > 4U) {
            out_sample->valid = false;
        }
        return ESP_OK;
    }
    ctx->pvalid_miss_streak = 0U;

    /* 3. Rejeição de glitch isolado 0x00 / 0xFF (exige confirmação em 2 amostras seguidas). */
    if ((raw_p == 0x00U) || (raw_p == 0xFFU)) {
        const int delta = ctx->has_prev_raw ? abs((int)raw_p - (int)ctx->prev_raw) : 0;
        if (ctx->has_prev_raw && (delta > APDS_GLITCH_DELTA_MIN)) {
            if ((ctx->extreme_pending_cnt == 0U) || (ctx->extreme_pending_val != raw_p)) {
                ctx->extreme_pending_cnt = 1U;
                ctx->extreme_pending_val = raw_p;
                *out_sample = ctx->latest;
                out_sample->timestamp_us = now_us;
                return ESP_OK;
            }
        }
        ctx->extreme_pending_cnt = 0U;
    } else {
        ctx->extreme_pending_cnt = 0U;
    }
    ctx->prev_raw = raw_p;
    ctx->has_prev_raw = true;

    /* 4. Filtro mediana-3 (med3) sobre PDATA bruto. */
    ctx->med_buf[ctx->med_idx] = raw_p;
    ctx->med_idx = (uint8_t)((ctx->med_idx + 1U) % 3U);
    if (ctx->med_count < 3U) {
        ctx->med_count++;
    }

    uint8_t med_p = raw_p;
    if (ctx->med_count == 3U) {
        med_p = prv_med3_u8(ctx->med_buf[0], ctx->med_buf[1], ctx->med_buf[2]);
    } else if (ctx->med_count == 2U) {
        med_p = (uint8_t)(((uint16_t)ctx->med_buf[0] + (uint16_t)ctx->med_buf[1]) >> 1);
    }

    /* 5. Conversão física com curva calibrada + compensação CDATA. */
    const float raw_dist_mm = prv_raw_to_dist_mm(ch, med_p, ctx->last_ambient);

    /* 6. Gate de inovação cinemática: saltos bruscos (ex.: borda de parede ou mão)
     *    só são aceitos mediante confirmação em 2 amostras consecutivas. */
    float dt_s = (ctx->last_sample_us > 0) ? ((float)(now_us - ctx->last_sample_us) * 1e-6f) : 0.005f;
    if ((dt_s < 0.001f) || (dt_s > 0.1f)) {
        dt_s = 0.005f;
    }
    ctx->last_sample_us = now_us;

    if (!ctx->has_filtered_dist) {
        ctx->filtered_dist_mm = raw_dist_mm;
        ctx->has_filtered_dist = true;
        ctx->jump_pending = false;
    } else {
        const float max_step_mm = prv_compute_max_step_mm(ch, dt_s);
        const float innov = fabsf(raw_dist_mm - ctx->filtered_dist_mm);
        if (innov > max_step_mm) {
            if (ctx->jump_pending &&
                (fabsf(raw_dist_mm - ctx->jump_candidate_mm) <= fmaxf(max_step_mm, 25.0f))) {
                ctx->filtered_dist_mm = raw_dist_mm;
                ctx->jump_pending = false;
            } else {
                ctx->jump_pending = true;
                ctx->jump_candidate_mm = raw_dist_mm;
            }
        } else {
            ctx->filtered_dist_mm = raw_dist_mm;
            ctx->jump_pending = false;
        }
    }

    const float d_mm = ctx->filtered_dist_mm;
    const bool wall = (ch == IR_CH_FRONT)
                          ? ((d_mm + L_FRONT_MM) <= WALL_DETECT_FRONT_THRESH_MM)
                          : ((d_mm + W_SIDE_MM) <= WALL_DETECT_SIDE_THRESH_MM);

    ir_sample_t sample = {
        .dist_mm = d_mm,
        .raw_prox = (uint16_t)med_p,
        .raw_ambient = ctx->last_ambient,
        .timestamp_us = now_us,
        .wall_present = wall,
        .valid = true,
    };

    portENTER_CRITICAL(&s_state_mux);
    ctx->latest = sample;
    portEXIT_CRITICAL(&s_state_mux);

    *out_sample = sample;
    return ESP_OK;
}

/* ============================================================================
 * Tarefa RTOS Dedicada aos Sensores Laterais (I2C1 @ 200 Hz, Core 1)
 * ========================================================================== */

/**
 * @brief Lê um canal lateral apenas se estiver online, mantendo amostra inválida
 *        silenciosa caso o sensor correspondente tenha falhado no boot.
 */
static void prv_read_channel_if_online(ir_channel_t ch, ir_sample_t *out_sample)
{
    if (s_ch[ch].online) {
        (void)prv_read_and_filter_channel(ch, out_sample);
        return;
    }
    memset(out_sample, 0, sizeof(*out_sample));
    out_sample->timestamp_us = esp_timer_get_time();
    out_sample->valid = false;
}

static void prv_task_i2c1_ir_sides(void *arg)
{
    (void)arg;
    const TickType_t period_ticks = pdMS_TO_TICKS(TASK_I2C1_PERIOD_MS);
    TickType_t last_wake = xTaskGetTickCount();

    ESP_LOGI(TAG, "task_i2c1_ir_sides iniciada (Core=%d, Prio=%d, Periodo=%u ms, L=%s, R=%s)",
             APDS_TASK_CORE, APDS_TASK_PRIO, (unsigned)TASK_I2C1_PERIOD_MS,
             s_ch[IR_CH_LEFT].online ? "ON" : "OFF",
             s_ch[IR_CH_RIGHT].online ? "ON" : "OFF");

    for (;;) {
        ir_sample_t left_sample = {0};
        ir_sample_t right_sample = {0};

        prv_read_channel_if_online(IR_CH_LEFT, &left_sample);
        prv_read_channel_if_online(IR_CH_RIGHT, &right_sample);
        (void)topic_bus_pub_ir_sides(&left_sample, &right_sample);

        (void)xTaskDelayUntil(&last_wake, (period_ticks > 0) ? period_ticks : 1);
    }
}

/* ============================================================================
 * API Pública do Driver APDS-9960
 * ========================================================================== */

esp_err_t drv_apds9960_init(void)
{
    if (s_driver_ready) {
        return ESP_OK;
    }

    ESP_RETURN_ON_ERROR(hal_i2c_bus_init(), TAG, "hal_i2c_bus_init falhou");
    prv_set_default_curves();

    memset(s_ch, 0, sizeof(s_ch));
    for (size_t i = 0; i < IR_CH_COUNT; i++) {
        prv_reset_channel_filter(&s_ch[i]);
    }

    /* Registro do canal FRONT em I2C_NUM_0 */
    s_ch[IR_CH_FRONT].is_i2c0 = true;
    ESP_RETURN_ON_ERROR(hal_i2c0_add_device(I2C_ADDR_APDS9960, I2C0_FREQ_HZ,
                                            &s_ch[IR_CH_FRONT].i2c0_dev),
                        TAG, "add FRONT I2C0");
    s_ch[IR_CH_FRONT].initialized = true;

    /* Registro dos canais LEFT e RIGHT em I2C_NUM_1 (mesmo endereço 0x39 via SDA-Mux) */
    s_ch[IR_CH_LEFT].is_i2c0 = false;
    ESP_RETURN_ON_ERROR(hal_i2c1_add_device(HAL_I2C1_CH_LEFT, I2C_ADDR_APDS9960, I2C1_FREQ_HZ,
                                            &s_ch[IR_CH_LEFT].i2c1_dev),
                        TAG, "add LEFT I2C1");
    s_ch[IR_CH_LEFT].initialized = true;

    s_ch[IR_CH_RIGHT].is_i2c0 = false;
    ESP_RETURN_ON_ERROR(hal_i2c1_add_device(HAL_I2C1_CH_RIGHT, I2C_ADDR_APDS9960, I2C1_FREQ_HZ,
                                            &s_ch[IR_CH_RIGHT].i2c1_dev),
                        TAG, "add RIGHT I2C1");
    s_ch[IR_CH_RIGHT].initialized = true;

    /* Sonda e configura os 3 sensores, registrando diagnóstico de cada um antes de retornar erro. */
    esp_err_t first_err = ESP_OK;
    for (size_t i = 0; i < IR_CH_COUNT; i++) {
        const ir_channel_t ch = (ir_channel_t)i;
        esp_err_t ch_ret = prv_config_sensor(ch);
        if (ch_ret != ESP_OK) {
            /* Tenta uma recuperação de barramento + 2a tentativa de inicialização. */
            if (s_ch[i].is_i2c0) {
                (void)hal_i2c0_recover_bus();
            } else {
                (void)hal_i2c1_recover_bus();
            }
            ch_ret = prv_config_sensor(ch);
        }
        if ((ch_ret != ESP_OK) && (first_err == ESP_OK)) {
            first_err = ch_ret;
        }
    }

    s_driver_ready = (first_err == ESP_OK);
    if (s_driver_ready) {
        ESP_LOGI(TAG, "Todos os 3 sensores APDS-9960 (FRONT, LEFT, RIGHT) inicializados com sucesso");
    }
    return first_err;
}

esp_err_t drv_apds9960_set_calib(const calib_ir_curve_t curves[IR_CH_COUNT])
{
    ESP_RETURN_ON_FALSE(curves != NULL, ESP_ERR_INVALID_ARG, TAG, "curves nulo");

    for (size_t i = 0; i < IR_CH_COUNT; i++) {
        if (!isfinite(curves[i].alpha) || !isfinite(curves[i].beta) ||
            !isfinite(curves[i].c_offset) || !isfinite(curves[i].d0_mm) ||
            !isfinite(curves[i].k_amb) || !isfinite(curves[i].p_crosstalk) ||
            (curves[i].alpha <= 1.0f) || (curves[i].beta <= 0.1f)) {
            ESP_LOGE(TAG, "Curva IR[%u] invalida (alpha=%.2f, beta=%.2f)",
                     (unsigned)i, curves[i].alpha, curves[i].beta);
            return ESP_ERR_INVALID_ARG;
        }
    }

    portENTER_CRITICAL(&s_state_mux);
    for (size_t i = 0; i < IR_CH_COUNT; i++) {
        s_calib[i] = curves[i];
    }
    portEXIT_CRITICAL(&s_state_mux);

    drv_apds9960_reset_filters();
    return ESP_OK;
}

void drv_apds9960_reset_filters(void)
{
    portENTER_CRITICAL(&s_state_mux);
    for (size_t i = 0; i < IR_CH_COUNT; i++) {
        prv_reset_channel_filter(&s_ch[i]);
    }
    portEXIT_CRITICAL(&s_state_mux);
}

esp_err_t drv_apds9960_read_front(void)
{
    ir_sample_t front_sample = {0};
    esp_err_t ret = prv_read_and_filter_channel(IR_CH_FRONT, &front_sample);
    (void)topic_bus_pub_ir_front(&front_sample);
    return ret;
}

bool drv_apds9960_is_channel_online(ir_channel_t ch)
{
    if ((uint32_t)ch >= (uint32_t)IR_CH_COUNT) {
        return false;
    }
    return s_ch[ch].initialized && s_ch[ch].online;
}

esp_err_t drv_apds9960_start_sides_task(void)
{
    const bool any_side_online = drv_apds9960_is_channel_online(IR_CH_LEFT) ||
                                 drv_apds9960_is_channel_online(IR_CH_RIGHT);
    ESP_RETURN_ON_FALSE(s_ch[IR_CH_LEFT].initialized && s_ch[IR_CH_RIGHT].initialized && any_side_online,
                        ESP_ERR_INVALID_STATE, TAG, "nenhum APDS lateral online");

    if (s_sides_task_handle != NULL) {
        return ESP_OK;
    }

    s_sides_task_handle = xTaskCreateStaticPinnedToCore(
        prv_task_i2c1_ir_sides,
        "task_i2c1_ir_sides",
        APDS_TASK_STACK_BYTES,
        NULL,
        APDS_TASK_PRIO,
        s_sides_task_stack,
        &s_sides_task_tcb,
        APDS_TASK_CORE
    );
    if (s_sides_task_handle == NULL) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

esp_err_t drv_apds9960_get_latest(ir_channel_t ch, ir_sample_t *out_sample)
{
    ESP_RETURN_ON_FALSE((ch < IR_CH_COUNT) && (out_sample != NULL),
                        ESP_ERR_INVALID_ARG, TAG, "argumentos invalidos");
    if (!s_ch[ch].initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    portENTER_CRITICAL(&s_state_mux);
    *out_sample = s_ch[ch].latest;
    portEXIT_CRITICAL(&s_state_mux);

    return out_sample->valid ? ESP_OK : ESP_ERR_NOT_FOUND;
}
