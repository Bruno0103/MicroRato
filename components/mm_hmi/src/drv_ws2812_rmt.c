/**
 * @file drv_ws2812_rmt.c
 * @brief Implementação do driver WS2812B via RMT TX + encoder composto (ESP-IDF v6.1.0).
 */

#include "drv_ws2812_rmt.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include "board_pins.h"
#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "mm_drv_ws2812";

/* ============================================================================
 * Constantes de Temporização (XL-0807RGBC-WS2812B @ 10 MHz)
 * ========================================================================== */

#define WS2812_RMT_RES_HZ       10000000U /**< 0,1 us/tick */
#define WS2812_MEM_SYMBOLS      64U       /**< 1 bloco de memória RMT (suficiente para 24 bits + reset) */
#define WS2812_TX_TIMEOUT_MS    50
#define WS2812_MAX_BRIGHTNESS   64U       /**< Teto de 25% (64 / 255) */

/* ============================================================================
 * Encoder Composto WS2812 (bytes_encoder + copy_encoder para reset >= 50 us)
 * ========================================================================== */

typedef struct {
    rmt_encoder_t base;
    rmt_encoder_handle_t bytes_encoder;
    rmt_encoder_handle_t copy_encoder;
    int state;
    rmt_symbol_word_t reset_code;
} ws2812_encoder_t;

static bool s_initialized = false;
static rmt_channel_handle_t s_tx_chan = NULL;
static rmt_encoder_handle_t s_encoder = NULL;
static uint8_t s_grb_buf[3] = {0U, 0U, 0U};

static SemaphoreHandle_t s_led_mutex = NULL;
static StaticSemaphore_t s_led_mutex_buf;

static inline ws2812_encoder_t *prv_to_ws2812_enc(rmt_encoder_t *base_enc)
{
    return (ws2812_encoder_t *)(void *)((uint8_t *)base_enc - offsetof(ws2812_encoder_t, base));
}

RMT_ENCODER_FUNC_ATTR
static size_t prv_ws2812_encode(rmt_encoder_t *encoder,
                                rmt_channel_handle_t channel,
                                const void *primary_data,
                                size_t data_size,
                                rmt_encode_state_t *ret_state)
{
    ws2812_encoder_t *enc = prv_to_ws2812_enc(encoder);
    rmt_encode_state_t session_state = RMT_ENCODING_RESET;
    rmt_encode_state_t out_state = RMT_ENCODING_RESET;
    size_t encoded_symbols = 0U;

    switch (enc->state) {
    case 0:
        encoded_symbols += enc->bytes_encoder->encode(enc->bytes_encoder, channel,
                                                      primary_data, data_size, &session_state);
        if ((session_state & RMT_ENCODING_COMPLETE) != 0) {
            enc->state = 1;
        }
        if ((session_state & RMT_ENCODING_MEM_FULL) != 0) {
            out_state |= RMT_ENCODING_MEM_FULL;
            goto out;
        }
        /* Prossegue intencionalmente para emitir o pulso de reset logo após os 24 bits GRB. */
        __attribute__((fallthrough));
    case 1:
        encoded_symbols += enc->copy_encoder->encode(enc->copy_encoder, channel,
                                                     &enc->reset_code, sizeof(enc->reset_code),
                                                     &session_state);
        if ((session_state & RMT_ENCODING_COMPLETE) != 0) {
            enc->state = RMT_ENCODING_RESET;
            out_state |= RMT_ENCODING_COMPLETE;
        }
        if ((session_state & RMT_ENCODING_MEM_FULL) != 0) {
            out_state |= RMT_ENCODING_MEM_FULL;
            goto out;
        }
        break;
    default:
        enc->state = RMT_ENCODING_RESET;
        break;
    }

out:
    *ret_state = out_state;
    return encoded_symbols;
}

static esp_err_t prv_ws2812_del_encoder(rmt_encoder_t *encoder)
{
    ws2812_encoder_t *enc = prv_to_ws2812_enc(encoder);
    if (enc->bytes_encoder != NULL) {
        (void)rmt_del_encoder(enc->bytes_encoder);
    }
    if (enc->copy_encoder != NULL) {
        (void)rmt_del_encoder(enc->copy_encoder);
    }
    free(enc);
    return ESP_OK;
}

RMT_ENCODER_FUNC_ATTR
static esp_err_t prv_ws2812_reset_encoder(rmt_encoder_t *encoder)
{
    ws2812_encoder_t *enc = prv_to_ws2812_enc(encoder);
    (void)rmt_encoder_reset(enc->bytes_encoder);
    (void)rmt_encoder_reset(enc->copy_encoder);
    enc->state = RMT_ENCODING_RESET;
    return ESP_OK;
}

static esp_err_t prv_new_ws2812_encoder(rmt_encoder_handle_t *ret_encoder)
{
    esp_err_t ret = ESP_OK;
    ws2812_encoder_t *enc = (ws2812_encoder_t *)rmt_alloc_encoder_mem(sizeof(ws2812_encoder_t));
    ESP_RETURN_ON_FALSE(enc != NULL, ESP_ERR_NO_MEM, TAG, "sem memoria para encoder WS2812");

    memset(enc, 0, sizeof(*enc));
    enc->base.encode = prv_ws2812_encode;
    enc->base.del = prv_ws2812_del_encoder;
    enc->base.reset = prv_ws2812_reset_encoder;

    /* Timings EXATOS do datasheet XL-0807RGBC-WS2812B.pdf a 10 MHz (0,1 us/tick):
     * - bit0 = { level0=1, duration0=3 (0,3us), level1=0, duration1=16 (1,6us) }
     * - bit1 = { level0=1, duration0=8 (0,8us), level1=0, duration1=12 (1,2us) } */
    const rmt_bytes_encoder_config_t bytes_cfg = {
        .bit0 = {
            .duration0 = 3,
            .level0 = 1,
            .duration1 = 16,
            .level1 = 0,
        },
        .bit1 = {
            .duration0 = 8,
            .level0 = 1,
            .duration1 = 12,
            .level1 = 0,
        },
        .flags = {
            .msb_first = 1, /* MSB-first em ordem GRB */
        },
    };
    ESP_GOTO_ON_ERROR(rmt_new_bytes_encoder(&bytes_cfg, &enc->bytes_encoder), err, TAG, "bytes_encoder");

    rmt_copy_encoder_config_t copy_cfg;
    memset(&copy_cfg, 0, sizeof(copy_cfg));
    ESP_GOTO_ON_ERROR(rmt_new_copy_encoder(&copy_cfg, &enc->copy_encoder), err, TAG, "copy_encoder");

    /* Pulso de reset de 60 us (300 + 300 ticks * 0,1 us = 60 us >= 50 us exigidos). */
    enc->reset_code = (rmt_symbol_word_t) {
        .duration0 = 300,
        .level0 = 0,
        .duration1 = 300,
        .level1 = 0,
    };

    *ret_encoder = &enc->base;
    return ESP_OK;

err:
    if (enc->bytes_encoder != NULL) {
        (void)rmt_del_encoder(enc->bytes_encoder);
    }
    if (enc->copy_encoder != NULL) {
        (void)rmt_del_encoder(enc->copy_encoder);
    }
    free(enc);
    return ret;
}

/**
 * @brief Escala linearmente cada canal de cor para respeitar o teto máximo de 25% (64/255).
 */
static inline uint8_t prv_cap_brightness_25pct(uint8_t val)
{
    uint16_t scaled = (((uint16_t)val * (uint16_t)WS2812_MAX_BRIGHTNESS) + 127U) / 255U;
    if (scaled > WS2812_MAX_BRIGHTNESS) {
        scaled = WS2812_MAX_BRIGHTNESS;
    }
    return (uint8_t)scaled;
}

/* ============================================================================
 * API Pública do Driver WS2812B
 * ========================================================================== */

esp_err_t drv_ws2812_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }

    s_led_mutex = xSemaphoreCreateMutexStatic(&s_led_mutex_buf);
    if (s_led_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    const rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = PIN_RGB_WS2812,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = WS2812_RMT_RES_HZ,
        .mem_block_symbols = WS2812_MEM_SYMBOLS,
        .trans_queue_depth = 4U,
        .intr_priority = 0,
        .flags = {
            .invert_out = 0,
            .with_dma = 0,
            .allow_pd = 0,
            .init_level = 0,
        },
    };
    ESP_RETURN_ON_ERROR(rmt_new_tx_channel(&tx_cfg, &s_tx_chan), TAG, "rmt_new_tx_channel");
    ESP_RETURN_ON_ERROR(prv_new_ws2812_encoder(&s_encoder), TAG, "ws2812_encoder");
    ESP_RETURN_ON_ERROR(rmt_enable(s_tx_chan), TAG, "rmt_enable");

    s_initialized = true;
    ESP_RETURN_ON_ERROR(drv_ws2812_off(), TAG, "ws2812_off inicial");

    ESP_LOGI(TAG, "WS2812B RMT TX inicializado (GPIO=%d, 10 MHz, GRB, max=%u/255)",
             PIN_RGB_WS2812, (unsigned)WS2812_MAX_BRIGHTNESS);
    return ESP_OK;
}

esp_err_t drv_ws2812_set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    ESP_RETURN_ON_FALSE(s_initialized && (s_led_mutex != NULL),
                        ESP_ERR_INVALID_STATE, TAG, "nao inicializado");

    if (xSemaphoreTake(s_led_mutex, pdMS_TO_TICKS(WS2812_TX_TIMEOUT_MS)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    /* Ordem GRB obrigatória para XL-0807RGBC-WS2812B com limite de brilho 25%. */
    s_grb_buf[0] = prv_cap_brightness_25pct(g);
    s_grb_buf[1] = prv_cap_brightness_25pct(r);
    s_grb_buf[2] = prv_cap_brightness_25pct(b);

    const rmt_transmit_config_t tx_cfg = {
        .loop_count = 0,
        .flags = {
            .eot_level = 0,
            .queue_nonblocking = 0,
        },
    };

    esp_err_t ret = rmt_transmit(s_tx_chan, s_encoder, s_grb_buf, sizeof(s_grb_buf), &tx_cfg);
    if (ret == ESP_OK) {
        ret = rmt_tx_wait_all_done(s_tx_chan, WS2812_TX_TIMEOUT_MS);
    }

    (void)xSemaphoreGive(s_led_mutex);
    return ret;
}

esp_err_t drv_ws2812_off(void)
{
    return drv_ws2812_set_rgb(0U, 0U, 0U);
}
