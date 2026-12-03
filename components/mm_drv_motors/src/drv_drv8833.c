/**
 * @file drv_drv8833.c
 * @brief Implementação do driver DRV8833 com PWM Slow Decay em MCPWM (ESP-IDF v6.1.0).
 *
 * @details
 * Arquitetura de temporização determinística no Grupo 0 do MCPWM:
 * - Clock de entrada do timer: `MCPWM_TIMER_CLK_SRC_DEFAULT` (PLL_F160M = 160 MHz).
 * - Resolução configurada: `20 MHz` (`resolution_hz = 20000000`), divisor inteiro 8.
 * - Período: `800 ticks` para `MOTOR_PWM_FREQ_HZ = 25000 Hz` (exatos 25 kHz, acima
 *   da faixa audível humana), com fallback para `1000 ticks` (20 kHz) caso a macro
 *   seja alterada para valor não divisível.
 * - Comparadores configurados com `update_cmp_on_tez = 1` para evitar pulsos
 *   espúrios (glitches) no meio do ciclo PWM ao atualizar o duty cycle a 1 kHz.
 */

#include "drv_drv8833.h"

#include <math.h>
#include "board_pins.h"
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "robot_params.h"

static const char *TAG = "mm_drv_drv8833";

/* ============================================================================
 * Constantes de Temporização MCPWM (20–25 kHz Exatos)
 * ========================================================================== */

#define DRV8833_MCPWM_GROUP_ID      0
#define DRV8833_MCPWM_RES_HZ        20000000UL

#if ((DRV8833_MCPWM_RES_HZ % MOTOR_PWM_FREQ_HZ) == 0U) && \
    (MOTOR_PWM_FREQ_HZ >= 20000U) && (MOTOR_PWM_FREQ_HZ <= 25000U)
#define DRV8833_PWM_PERIOD_TICKS    (DRV8833_MCPWM_RES_HZ / MOTOR_PWM_FREQ_HZ)
#else
#define DRV8833_PWM_PERIOD_TICKS    1000UL
#endif

#define DRV8833_DEADBAND_U          1e-3f
#define DRV8833_FULL_DUTY_U         0.9995f

/* ============================================================================
 * Estado Interno Estático do Driver
 * ========================================================================== */

typedef struct {
    mcpwm_oper_handle_t oper;
    mcpwm_cmpr_handle_t cmpr;
    mcpwm_gen_handle_t gen_in1;
    mcpwm_gen_handle_t gen_in2;
} drv8833_channel_t;

static bool s_initialized = false;
static bool s_enabled = false;
static mcpwm_timer_handle_t s_timer = NULL;
static drv8833_channel_t s_ch_left = {0};
static drv8833_channel_t s_ch_right = {0};

static SemaphoreHandle_t s_drv_mutex = NULL;
static StaticSemaphore_t s_drv_mutex_buf;

/* ============================================================================
 * Helpers Internos de Configuração e Tabela Verdade Slow Decay
 * ========================================================================== */

/**
 * @brief Configura um gerador MCPWM para PWM ativo-LOW: LOW em TEZ, HIGH em Compare.
 */
static esp_err_t prv_setup_generator_active_low(mcpwm_oper_handle_t oper,
                                                mcpwm_cmpr_handle_t cmpr,
                                                gpio_num_t gpio_num,
                                                mcpwm_gen_handle_t *out_gen)
{
    const mcpwm_generator_config_t gen_cfg = {
        .gen_gpio_num = (int)gpio_num,
        .flags = {
            .invert_pwm = 0,
        },
    };
    ESP_RETURN_ON_ERROR(mcpwm_new_generator(oper, &gen_cfg, out_gen), TAG, "new_generator");

    /* Habilita buffer de entrada (FUN_IE) no pad para permitir leitura diagnóstica real
     * via gpio_get_level() sem interferir na saída MCPWM roteada pela GPIO Matrix. */
    (void)gpio_input_enable(gpio_num);

    /* Início do período (TEZ): saída vai a LOW (ativa o ramo da ponte-H). */
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_action_on_timer_event(
                            *out_gen,
                            MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                                         MCPWM_TIMER_EVENT_EMPTY,
                                                         MCPWM_GEN_ACTION_LOW)),
                        TAG, "gen timer action");

    /* Ao atingir cmp_ticks: saída vai a HIGH (entra em Slow Decay até o fim do período). */
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_action_on_compare_event(
                            *out_gen,
                            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                                           cmpr,
                                                           MCPWM_GEN_ACTION_HIGH)),
                        TAG, "gen compare action");

    /* Estado inicial seguro (LOW) enquanto nSLEEP permanecer desativado. */
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(*out_gen, 0, true), TAG, "force low");
    return ESP_OK;
}

/**
 * @brief Inicializa um canal completo da ponte-H (1 operador, 1 comparador, 2 geradores).
 */
static esp_err_t prv_init_channel(gpio_num_t pin_in1, gpio_num_t pin_in2, drv8833_channel_t *ch)
{
    const mcpwm_operator_config_t oper_cfg = {
        .group_id = DRV8833_MCPWM_GROUP_ID,
        .intr_priority = 0,
        .flags = {
            .update_gen_action_on_tez = 1,
        },
    };
    ESP_RETURN_ON_ERROR(mcpwm_new_operator(&oper_cfg, &ch->oper), TAG, "new_operator");
    ESP_RETURN_ON_ERROR(mcpwm_operator_connect_timer(ch->oper, s_timer), TAG, "connect_timer");

    const mcpwm_comparator_config_t cmpr_cfg = {
        .intr_priority = 0,
        .flags = {
            .update_cmp_on_tez = 1,
        },
    };
    ESP_RETURN_ON_ERROR(mcpwm_new_comparator(ch->oper, &cmpr_cfg, &ch->cmpr), TAG, "new_comparator");
    ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(ch->cmpr, 0U), TAG, "init cmp=0");

    ESP_RETURN_ON_ERROR(prv_setup_generator_active_low(ch->oper, ch->cmpr, pin_in1, &ch->gen_in1),
                        TAG, "gen_in1");
    ESP_RETURN_ON_ERROR(prv_setup_generator_active_low(ch->oper, ch->cmpr, pin_in2, &ch->gen_in2),
                        TAG, "gen_in2");
    return ESP_OK;
}

/**
 * @brief Aplica um esforço normalizado `u` em um canal respeitando Slow Decay (Brake).
 */
static esp_err_t prv_apply_channel_u(const drv8833_channel_t *ch, float u)
{
    if (!isfinite(u)) {
        u = 0.0f;
    }
    if (u > MOTOR_PWM_MAX_DUTY) {
        u = MOTOR_PWM_MAX_DUTY;
    } else if (u < -MOTOR_PWM_MAX_DUTY) {
        u = -MOTOR_PWM_MAX_DUTY;
    }

    /* Zona morta / parada: freio Slow Decay (IN1=1, IN2=1). */
    if (fabsf(u) < DRV8833_DEADBAND_U) {
        ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(ch->gen_in1, 1, true), TAG, "brake in1");
        ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(ch->gen_in2, 1, true), TAG, "brake in2");
        return ESP_OK;
    }

    const float mag = fabsf(u);
    const mcpwm_gen_handle_t gen_hi = (u > 0.0f) ? ch->gen_in1 : ch->gen_in2;
    const mcpwm_gen_handle_t gen_pwm = (u > 0.0f) ? ch->gen_in2 : ch->gen_in1;

    /* Ramo fixo em HIGH e ramo complementar em PWM ativo-LOW (0 = tracao, 1 = slow decay). */
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(gen_hi, 1, true), TAG, "set gen_hi=1");
    if (mag >= DRV8833_FULL_DUTY_U) {
        ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(gen_pwm, 0, true), TAG, "duty 100%");
    } else {
        uint32_t cmp_ticks = (uint32_t)((mag * (float)DRV8833_PWM_PERIOD_TICKS) + 0.5f);
        if (cmp_ticks < 1U) {
            cmp_ticks = 1U;
        } else if (cmp_ticks >= DRV8833_PWM_PERIOD_TICKS) {
            cmp_ticks = DRV8833_PWM_PERIOD_TICKS - 1U;
        }
        ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(ch->cmpr, cmp_ticks), TAG, "set cmp");
        ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(gen_pwm, -1, true), TAG, "release pwm");
    }

    return ESP_OK;
}

/**
 * @brief Força todas as 4 entradas da ponte-H para nível especificado (`0` ou `1`).
 */
static esp_err_t prv_force_all_inputs(int level)
{
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(s_ch_left.gen_in1, level, true), TAG, "l1");
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(s_ch_left.gen_in2, level, true), TAG, "l2");
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(s_ch_right.gen_in1, level, true), TAG, "r1");
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(s_ch_right.gen_in2, level, true), TAG, "r2");
    return ESP_OK;
}

/* ============================================================================
 * API Pública do Driver DRV8833
 * ========================================================================== */

esp_err_t drv_drv8833_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }

    /* 1. Segurança prioritária: força PIN_DRV_NSLEEP (GPIO4) em LOW antes de tudo.
     *    Utiliza GPIO_MODE_INPUT_OUTPUT para que gpio_get_level(PIN_DRV_NSLEEP)
     *    leia o estado elétrico real do pino durante diagnósticos de bancada. */
    const gpio_config_t nsleep_cfg = {
        .pin_bit_mask = (1ULL << PIN_DRV_NSLEEP),
        .mode = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&nsleep_cfg), TAG, "gpio_config nSLEEP");
    ESP_RETURN_ON_ERROR(gpio_set_level(PIN_DRV_NSLEEP, 0), TAG, "nSLEEP=0");

    /* Configura também o pino opcional nFAULT (GPIO36, input-only sem pull interno)
     * para leitura diagnóstica direta em tempo real durante testes dos motores. */
    const gpio_config_t nfault_cfg = {
        .pin_bit_mask = (1ULL << PIN_DRV_NFAULT_OPT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    (void)gpio_config(&nfault_cfg);

    s_drv_mutex = xSemaphoreCreateMutexStatic(&s_drv_mutex_buf);
    if (s_drv_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    /* 2. Configura Timer MCPWM Grupo 0 @ 20 MHz, período 800 ticks (25 kHz exato). */
    const mcpwm_timer_config_t timer_cfg = {
        .group_id = DRV8833_MCPWM_GROUP_ID,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = DRV8833_MCPWM_RES_HZ,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
        .period_ticks = DRV8833_PWM_PERIOD_TICKS,
        .intr_priority = 0,
        .flags = {
            .update_period_on_empty = 0,
            .update_period_on_sync = 0,
            .allow_pd = 0,
        },
    };
    ESP_RETURN_ON_ERROR(mcpwm_new_timer(&timer_cfg, &s_timer), TAG, "mcpwm_new_timer");

    /* 3. Inicializa canais A (Motor Esquerdo: AIN1=25, AIN2=33) e B (Direito: BIN1=26, BIN2=32). */
    ESP_RETURN_ON_ERROR(prv_init_channel(PIN_DRV_AIN1, PIN_DRV_AIN2, &s_ch_left), TAG, "init left");
    ESP_RETURN_ON_ERROR(prv_init_channel(PIN_DRV_BIN1, PIN_DRV_BIN2, &s_ch_right), TAG, "init right");

    ESP_RETURN_ON_ERROR(mcpwm_timer_enable(s_timer), TAG, "timer_enable");
    ESP_RETURN_ON_ERROR(mcpwm_timer_start_stop(s_timer, MCPWM_TIMER_START_NO_STOP), TAG, "timer_start");

    s_enabled = false;
    s_initialized = true;

    ESP_LOGI(TAG,
             "DRV8833 inicializado (MCPWM G0 @ %lu Hz, period=%lu ticks, dir_sign=%+.0f/%+.0f, AIN=%d/%d, BIN=%d/%d, nSLEEP=GPIO%d[%d], nFAULT=GPIO%d[%d])",
             (unsigned long)(DRV8833_MCPWM_RES_HZ / DRV8833_PWM_PERIOD_TICKS),
             (unsigned long)DRV8833_PWM_PERIOD_TICKS,
             (double)MOTOR_LEFT_DIR_SIGN, (double)MOTOR_RIGHT_DIR_SIGN,
             (int)PIN_DRV_AIN1, (int)PIN_DRV_AIN2,
             (int)PIN_DRV_BIN1, (int)PIN_DRV_BIN2,
             (int)PIN_DRV_NSLEEP, gpio_get_level(PIN_DRV_NSLEEP),
             (int)PIN_DRV_NFAULT_OPT, gpio_get_level(PIN_DRV_NFAULT_OPT));
    return ESP_OK;
}

esp_err_t drv_drv8833_enable(bool enable)
{
    ESP_RETURN_ON_FALSE(s_initialized && (s_drv_mutex != NULL),
                        ESP_ERR_INVALID_STATE, TAG, "nao inicializado");

    if (xSemaphoreTake(s_drv_mutex, pdMS_TO_TICKS(20)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    esp_err_t ret = ESP_OK;
    if (enable) {
        /* Antes de tirar o driver de sleep, garante estado de freio Slow Decay (1, 1). */
        ret = prv_force_all_inputs(1);
        if (ret == ESP_OK) {
            ret = gpio_set_level(PIN_DRV_NSLEEP, 1);
            if (ret == ESP_OK) {
                s_enabled = true;
            }
        }
    } else {
        /* Desabilitação imediata: derruba nSLEEP e zera todas as saídas (IN1=0, IN2=0). */
        s_enabled = false;
        (void)gpio_set_level(PIN_DRV_NSLEEP, 0);
        ret = prv_force_all_inputs(0);
    }

    (void)xSemaphoreGive(s_drv_mutex);
    return ret;
}

esp_err_t drv_drv8833_set_motors(float u_left, float u_right)
{
    ESP_RETURN_ON_FALSE(s_initialized && (s_drv_mutex != NULL),
                        ESP_ERR_INVALID_STATE, TAG, "nao inicializado");

    if (xSemaphoreTake(s_drv_mutex, pdMS_TO_TICKS(10)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    esp_err_t ret = ESP_OK;
    if (!s_enabled) {
        (void)gpio_set_level(PIN_DRV_NSLEEP, 0);
        ret = prv_force_all_inputs(0);
    } else {
        /* Aplica os fatores de polaridade física da caixa de redução (MOTOR_*_DIR_SIGN)
         * para garantir que comandos positivos u > 0 sempre impulsionem o robô em +X. */
        const float u_l_hw = u_left * MOTOR_LEFT_DIR_SIGN;
        const float u_r_hw = u_right * MOTOR_RIGHT_DIR_SIGN;
        ret = prv_apply_channel_u(&s_ch_left, u_l_hw);
        if (ret == ESP_OK) {
            ret = prv_apply_channel_u(&s_ch_right, u_r_hw);
        }
    }

    (void)xSemaphoreGive(s_drv_mutex);
    return ret;
}

esp_err_t drv_drv8833_brake_all(void)
{
    ESP_RETURN_ON_FALSE(s_initialized && (s_drv_mutex != NULL),
                        ESP_ERR_INVALID_STATE, TAG, "nao inicializado");

    if (xSemaphoreTake(s_drv_mutex, pdMS_TO_TICKS(10)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    esp_err_t ret = s_enabled ? prv_force_all_inputs(1) : prv_force_all_inputs(0);
    (void)xSemaphoreGive(s_drv_mutex);
    return ret;
}

bool drv_drv8833_is_enabled(void)
{
    return s_enabled;
}

bool drv_drv8833_is_nfault_low(void)
{
    /* nFAULT do DRV8833 é coletor aberto ativo-baixo: nível 0 indica OCP, TSD ou UVLO. */
    return s_initialized && (gpio_get_level(PIN_DRV_NFAULT_OPT) == 0);
}
