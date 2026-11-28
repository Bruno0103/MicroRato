/**
 * @file hmi_manager.c
 * @brief Implementação da IHM (Botão Key1 com debounce/multiclique/long press + LED RGB reativo).
 */

#include "hmi_manager.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include "board_pins.h"
#include "driver/gpio.h"
#include "drv_ws2812_rmt.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "robot_params.h"
#include "topic_bus.h"

static const char *TAG = "mm_hmi";

/* ============================================================================
 * Constantes de Tarefa e Temporização de Animações RGB
 * ========================================================================== */

#define HMI_TASK_STACK_BYTES        3584U
#define HMI_TASK_CORE               0
#define HMI_TASK_PRIO               4

#define HMI_GOAL_FLASH_TOTAL_MS     480U   /**< 3 pulsos rápidos (80 ms ON + 80 ms OFF) */
#define HMI_GOAL_FLASH_PERIOD_MS    160U
#define HMI_GOAL_FLASH_ON_MS        80U
#define HMI_GOAL_STROBE_MS          1500U  /**< Duração do strobe inicial em STATE_GOAL_STOPPED */
#define HMI_LED_REFRESH_MAX_MS      200U   /**< Reenvio periódico de segurança para o WS2812 */
#define HMI_TWO_PI_F                6.2831853f

/* ============================================================================
 * Estado Interno Estático
 * ========================================================================== */

static bool s_initialized = false;
static TaskHandle_t s_hmi_task_handle = NULL;
static StackType_t s_hmi_task_stack[HMI_TASK_STACK_BYTES];
static StaticTask_t s_hmi_task_tcb;

static portMUX_TYPE s_flash_mux = portMUX_INITIALIZER_UNLOCKED;
static int64_t s_flash_start_us = 0;
static int64_t s_flash_until_us = 0;
static maze_goal_mode_t s_flash_mode = GOAL_MODE_CENTER;

typedef struct {
    bool raw_pressed;
    int64_t raw_change_ms;
    bool debounced_pressed;
    bool boot_release_seen; /**< Garante soltura estável de GPIO0 (>= 25 ms HIGH) antes de aceitar cliques/DTR */
    int64_t press_start_ms;
    bool long_press_emitted;
    uint8_t pending_clicks;
    int64_t last_release_ms;
} hmi_btn_fsm_t;

/* ============================================================================
 * Helpers de Botão e Renderização de Cores
 * ========================================================================== */

/**
 * @brief Publica um evento de botão no FIFO `TOPIC_HMI_EVENT` sem bloquear a tarefa IHM.
 */
static void prv_emit_btn_event(hmi_event_type_t type, uint8_t clicks, uint32_t hold_ms)
{
    const msg_hmi_event_t evt = {
        .timestamp_us = esp_timer_get_time(),
        .type = type,
        .click_count = clicks,
        .hold_ms = hold_ms,
    };
    if (topic_bus_send_hmi_event(&evt, 0) != ESP_OK) {
        ESP_LOGW(TAG, "Fila HMI_EVENT cheia; evento %d descartado", (int)type);
    }
}

/**
 * @brief Processa amostragem, debounce (25 ms), clique longo (1000 ms) e multiclique (380 ms).
 */
static void prv_process_button(hmi_btn_fsm_t *btn, int64_t now_ms)
{
    /* Botão Key1 em GPIO0 é ativo em nível LOW (pressionado == 0). */
    const bool sample_pressed = (gpio_get_level(PIN_BTN_BOOT) == 0);

    if (sample_pressed != btn->raw_pressed) {
        btn->raw_pressed = sample_pressed;
        btn->raw_change_ms = now_ms;
    }

    const bool prev_debounced = btn->debounced_pressed;
    if ((btn->debounced_pressed != btn->raw_pressed) &&
        ((now_ms - btn->raw_change_ms) >= (int64_t)HMI_BTN_DEBOUNCE_MS)) {
        btn->debounced_pressed = btn->raw_pressed;
    }

    /* Bloqueia eventos até GPIO0 permanecer continuamente solto (HIGH) por >= 25 ms,
     * evitando falso LONG_PRESS ou clique espúrio gerado pelo sinal DTR/boot na UART0. */
    if (!btn->boot_release_seen) {
        if (!btn->debounced_pressed && !btn->raw_pressed &&
            ((now_ms - btn->raw_change_ms) >= (int64_t)HMI_BTN_DEBOUNCE_MS)) {
            btn->boot_release_seen = true;
        }
        return;
    }

    /* Borda de pressionamento (solto -> pressionado) */
    if (!prev_debounced && btn->debounced_pressed) {
        btn->press_start_ms = now_ms;
        btn->long_press_emitted = false;
    }

    /* Verificação contínua de pressão longa >= 1000 ms */
    if (btn->debounced_pressed && !btn->long_press_emitted) {
        const int64_t held_ms = now_ms - btn->press_start_ms;
        if (held_ms >= (int64_t)HMI_LONG_PRESS_MS) {
            btn->long_press_emitted = true;
            btn->pending_clicks = 0U;
            prv_emit_btn_event(HMI_EVT_LONG_PRESS, 0U, (uint32_t)held_ms);
        }
    }

    /* Borda de liberação (pressionado -> solto) */
    if (prev_debounced && !btn->debounced_pressed) {
        if (!btn->long_press_emitted) {
            if (btn->pending_clicks < 4U) {
                btn->pending_clicks++;
            }
            btn->last_release_ms = now_ms;
        }
    }

    /* Expiração da janela de multiclique (380 ms sem novo toque após soltar) */
    if (!btn->debounced_pressed && (btn->pending_clicks > 0U)) {
        if ((now_ms - btn->last_release_ms) >= (int64_t)HMI_MULTICLICK_WINDOW_MS) {
            const uint8_t clicks = btn->pending_clicks;
            btn->pending_clicks = 0U;
            prv_emit_btn_event((hmi_event_type_t)clicks, clicks, 0U);
        }
    }
}

/**
 * @brief Avalia onda senoidal normalizada em `[min_lvl, 1.0f]` para animações suaves.
 */
static float prv_pulse_factor(uint32_t t_ms, uint32_t period_ms, float min_lvl)
{
    const float phase = (float)(t_ms % period_ms) / (float)period_ms;
    const float wave = 0.5f * (1.0f - cosf(HMI_TWO_PI_F * phase));
    return min_lvl + ((1.0f - min_lvl) * wave);
}

/**
 * @brief Calcula a cor RGB nominal `(0..255)` para o estado atual e sobreposição de flash.
 */
static void prv_render_rgb(const msg_system_state_t *sys,
                           int64_t now_us,
                           int64_t state_elapsed_ms,
                           uint8_t *out_r,
                           uint8_t *out_g,
                           uint8_t *out_b)
{
    /* 1. Verifica overlay flash prioritário para feedback de GOAL_MODE_CENTER / OPPOSITE_CORNER. */
    int64_t flash_start_us = 0;
    int64_t flash_until_us = 0;
    maze_goal_mode_t flash_mode = GOAL_MODE_CENTER;

    portENTER_CRITICAL(&s_flash_mux);
    flash_start_us = s_flash_start_us;
    flash_until_us = s_flash_until_us;
    flash_mode = s_flash_mode;
    portEXIT_CRITICAL(&s_flash_mux);

    if (now_us < flash_until_us) {
        const uint32_t dt_ms = (uint32_t)((now_us - flash_start_us) / 1000LL);
        const bool on = ((dt_ms % HMI_GOAL_FLASH_PERIOD_MS) < HMI_GOAL_FLASH_ON_MS);
        if (!on) {
            *out_r = 0U;
            *out_g = 0U;
            *out_b = 0U;
            return;
        }
        switch (flash_mode) {
        case GOAL_MODE_CENTER:
            /* Ciano para meta no CENTRO */
            *out_r = 0U;
            *out_g = 255U;
            *out_b = 255U;
            break;
        case GOAL_MODE_OPPOSITE_CORNER:
            /* Magenta para meta na QUINA OPOSTA */
            *out_r = 255U;
            *out_g = 0U;
            *out_b = 255U;
            break;
        case GOAL_MODE_AUTO_2X2:
        default:
            /* Âmbar para descoberta autônoma de sala aberta 2x2 */
            *out_r = 255U;
            *out_g = 180U;
            *out_b = 0U;
            break;
        }
        return;
    }

    /* 2. Renderização base conforme estado global da máquina de estados. */
    const uint32_t t_ms = (uint32_t)(now_us / 1000LL);
    const uint32_t st_ms = (state_elapsed_ms > 0) ? (uint32_t)state_elapsed_ms : 0U;

    switch (sys->state) {
    case STATE_IDLE:
        /* Branco suave */
        *out_r = 90U;
        *out_g = 90U;
        *out_b = 90U;
        break;

    case STATE_CALIBRATING: {
        /* Amarelo pulsante (~2 Hz) */
        const float f = prv_pulse_factor(t_ms, 500U, 0.15f);
        *out_r = (uint8_t)(255.0f * f);
        *out_g = (uint8_t)(190.0f * f);
        *out_b = 0U;
        break;
    }

    case STATE_ARMED_EXPLORE:
        if (sys->grid_size <= 6U) {
            /* Azul = ARMED 6x6 */
            *out_r = 0U;
            *out_g = 60U;
            *out_b = 255U;
        } else {
            /* Roxo = ARMED 16x16 */
            *out_r = 180U;
            *out_g = 0U;
            *out_b = 255U;
        }
        break;

    case STATE_COUNTDOWN: {
        /* Laranja piscando (5 Hz) */
        const bool on = ((st_ms % 200U) < 100U);
        *out_r = on ? 255U : 0U;
        *out_g = on ? 90U : 0U;
        *out_b = 0U;
        break;
    }

    case STATE_EXPLORING: {
        /* Ciano respirando (~0,83 Hz) */
        const float f = prv_pulse_factor(t_ms, 1200U, 0.12f);
        *out_r = 0U;
        *out_g = (uint8_t)(255.0f * f);
        *out_b = (uint8_t)(255.0f * f);
        break;
    }

    case STATE_RETURNING_HOME: {
        /* Transição suave Azul <-> Verde (~1,4 Hz) */
        const float f = prv_pulse_factor(t_ms, 700U, 0.0f);
        *out_r = 0U;
        *out_g = (uint8_t)(80.0f + (175.0f * f));
        *out_b = (uint8_t)(255.0f * (1.0f - f));
        break;
    }

    case STATE_READY_FAST_RUN: {
        /* Verde pulsante lento (~0,45 Hz) */
        const float f = prv_pulse_factor(t_ms, 2200U, 0.12f);
        *out_r = 0U;
        *out_g = (uint8_t)(255.0f * f);
        *out_b = 0U;
        break;
    }

    case STATE_FAST_RUNNING:
        /* Verde sólido */
        *out_r = 0U;
        *out_g = 255U;
        *out_b = 0U;
        break;

    case STATE_GOAL_STOPPED:
        if (st_ms < HMI_GOAL_STROBE_MS) {
            /* Verde/Branco strobe durante 1,5 s iniciais após cruzar a meta */
            const bool white = ((st_ms % 120U) < 60U);
            *out_r = white ? 255U : 0U;
            *out_g = 255U;
            *out_b = white ? 255U : 0U;
        } else {
            /* Fixo em Verde brilhante após strobe inicial */
            *out_r = 0U;
            *out_g = 220U;
            *out_b = 0U;
        }
        break;

    case STATE_FAULT:
    default: {
        /* Vermelho piscando (4 Hz) */
        const bool on = ((t_ms % 250U) < 125U);
        *out_r = on ? 255U : 0U;
        *out_g = 0U;
        *out_b = 0U;
        break;
    }
    }
}

/* ============================================================================
 * Tarefa `task_hmi_led_btn` (Core 0, Prio 4, 100 Hz)
 * ========================================================================== */

static void prv_task_hmi_led_btn(void *arg)
{
    (void)arg;
    const TickType_t period_ticks = pdMS_TO_TICKS(TASK_HMI_PERIOD_MS);
    TickType_t last_wake = xTaskGetTickCount();

    const bool init_pressed = (gpio_get_level(PIN_BTN_BOOT) == 0);
    hmi_btn_fsm_t btn = {
        .raw_pressed = init_pressed,
        .raw_change_ms = esp_timer_get_time() / 1000LL,
        .debounced_pressed = init_pressed,
        .boot_release_seen = false,
        .press_start_ms = 0,
        .long_press_emitted = false,
        .pending_clicks = 0U,
        .last_release_ms = 0,
    };

    msg_system_state_t sys = {
        .state = STATE_IDLE,
        .grid_size = 16U,
        .goal_mode = GOAL_MODE_CENTER,
        .profile = PROFILE_EXPLORE,
    };
    bool has_prev_sys = false;
    robot_sys_state_t prev_state = STATE_IDLE;
    maze_goal_mode_t prev_goal_mode = GOAL_MODE_CENTER;
    int64_t state_enter_us = esp_timer_get_time();

    uint8_t last_r = 255U;
    uint8_t last_g = 255U;
    uint8_t last_b = 255U;
    int64_t last_led_tx_us = 0;

    ESP_LOGI(TAG, "task_hmi_led_btn iniciada (Core=%d, Prio=%d, Periodo=%u ms)",
             HMI_TASK_CORE, HMI_TASK_PRIO, (unsigned)TASK_HMI_PERIOD_MS);

    for (;;) {
        const int64_t now_us = esp_timer_get_time();
        const int64_t now_ms = now_us / 1000LL;

        /* 1. Leitura e decodificação do botão Key1 (GPIO0) */
        prv_process_button(&btn, now_ms);

        /* 2. Reação imediata a atualizações de TOPIC_SYSTEM_STATE */
        msg_system_state_t latest_sys;
        if (topic_bus_peek_system_state(&latest_sys) == ESP_OK) {
            sys = latest_sys;
            if (!has_prev_sys) {
                has_prev_sys = true;
                prev_state = sys.state;
                prev_goal_mode = sys.goal_mode;
                state_enter_us = now_us;
            } else {
                if (sys.state != prev_state) {
                    prev_state = sys.state;
                    state_enter_us = now_us;
                }
                if (sys.goal_mode != prev_goal_mode) {
                    prev_goal_mode = sys.goal_mode;
                    /* Dispara flash automático se supervisor não acabou de acionar manualmente */
                    int64_t last_flash_start = 0;
                    portENTER_CRITICAL(&s_flash_mux);
                    last_flash_start = s_flash_start_us;
                    portEXIT_CRITICAL(&s_flash_mux);
                    if ((now_us - last_flash_start) > 500000LL) {
                        hmi_flash_goal_feedback(sys.goal_mode);
                    }
                }
            }
        }

        /* 3. Renderiza padrão RGB e transmite apenas se houver mudança ou refresh periódico */
        uint8_t r = 0U;
        uint8_t g = 0U;
        uint8_t b = 0U;
        prv_render_rgb(&sys, now_us, (now_us - state_enter_us) / 1000LL, &r, &g, &b);

        if ((r != last_r) || (g != last_g) || (b != last_b) ||
            ((now_us - last_led_tx_us) >= ((int64_t)HMI_LED_REFRESH_MAX_MS * 1000LL))) {
            if (drv_ws2812_set_rgb(r, g, b) == ESP_OK) {
                last_r = r;
                last_g = g;
                last_b = b;
                last_led_tx_us = now_us;
            }
        }

        (void)xTaskDelayUntil(&last_wake, (period_ticks > 0) ? period_ticks : 1);
    }
}

/* ============================================================================
 * API Pública do Gerenciador IHM
 * ========================================================================== */

esp_err_t hmi_manager_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }

    /* Configura botão Key1 (GPIO0, ativo LOW) mantendo pull-up interno de reforço ao R10. */
    const gpio_config_t btn_cfg = {
        .pin_bit_mask = (1ULL << PIN_BTN_BOOT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&btn_cfg), TAG, "gpio_config PIN_BTN_BOOT");
    ESP_RETURN_ON_ERROR(drv_ws2812_init(), TAG, "drv_ws2812_init");

    s_initialized = true;
    ESP_LOGI(TAG, "HMI Manager inicializado (Key1=GPIO%d, WS2812=GPIO%d)",
             PIN_BTN_BOOT, PIN_RGB_WS2812);
    return ESP_OK;
}

esp_err_t hmi_manager_start_task(void)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "hmi_manager_init nao executado");

    if (s_hmi_task_handle != NULL) {
        return ESP_OK;
    }

    s_hmi_task_handle = xTaskCreateStaticPinnedToCore(
        prv_task_hmi_led_btn,
        "task_hmi_led_btn",
        HMI_TASK_STACK_BYTES,
        NULL,
        HMI_TASK_PRIO,
        s_hmi_task_stack,
        &s_hmi_task_tcb,
        HMI_TASK_CORE
    );
    if (s_hmi_task_handle == NULL) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void hmi_flash_goal_feedback(maze_goal_mode_t mode)
{
    const int64_t now_us = esp_timer_get_time();
    portENTER_CRITICAL(&s_flash_mux);
    s_flash_mode = mode;
    s_flash_start_us = now_us;
    s_flash_until_us = now_us + ((int64_t)HMI_GOAL_FLASH_TOTAL_MS * 1000LL);
    portEXIT_CRITICAL(&s_flash_mux);
}
