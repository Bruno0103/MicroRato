/**
 * @file hal_i2c_bus.c
 * @brief Implementação da camada HAL I2C0 e I2C1 (SDA-Mux via GPIO Matrix) em ESP-IDF v6.1.0.
 *
 * @details
 * Arquitetura anti-travamento e zero alocação dinâmica em runtime:
 * - `I2C_NUM_0` (GPIO21/22 @ 400 kHz, glitch filter = 7 ciclos APB, pull-ups internos ativos):
 *   atende LSM6DS3 (400 Hz) e APDS-9960 frontal (200 Hz).
 * - `I2C_NUM_1` (SCL = GPIO23, SDA_LEFT = GPIO5, SDA_RIGHT = GPIO15 @ 400 kHz, pull-ups internos ativos):
 *   resolve o conflito de endereço fixo `0x39` dos dois APDS-9960 laterais chaveando
 *   apenas os sinais de saída/entrada da GPIO Matrix (`I2CEXT1_SDA_OUT_IDX` e
 *   `I2CEXT1_SDA_IN_IDX`), mantendo o pino inativo em dreno-aberto HIGH (`SIG_GPIO_OUT_IDX`)
 *   e invalidando explicitamente o estado do mux após qualquer falha I2C.
 */

#include "hal_i2c_bus.h"

#include "board_pins.h"
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_gpio.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "soc/gpio_pins.h"
#include "soc/gpio_sig_map.h"

static const char *TAG = "mm_hal_i2c";

/** @brief Tempo máximo padrão de espera para obtenção dos mutexes dos barramentos I2C. */
#define HAL_I2C_MUTEX_WAIT_MS 50U

/** @brief Tempo mínimo para meio ciclo de clock manual (~100 kHz) em recuperação SDA-Mux. */
#define HAL_I2C_RECOVER_HALF_US 5U

/* ============================================================================
 * Estado Interno Estático (Zero Alocação Dinâmica de Primitivas RTOS)
 * ========================================================================== */

static i2c_master_bus_handle_t s_i2c0_bus = NULL;
static i2c_master_bus_handle_t s_i2c1_bus = NULL;

static SemaphoreHandle_t s_i2c0_mutex = NULL;
static StaticSemaphore_t s_i2c0_mutex_buf;

static SemaphoreHandle_t s_i2c1_mutex = NULL;
static StaticSemaphore_t s_i2c1_mutex_buf;

/** @brief Pino SDA físico atualmente roteado ao periférico I2C1 (`GPIO_NUM_NC` se nenhum). */
static gpio_num_t s_active_sda = GPIO_NUM_NC;

/** @brief Controle idempotente e thread-safe da inicialização. */
static volatile int s_init_state = 0;
static portMUX_TYPE s_init_mux = portMUX_INITIALIZER_UNLOCKED;

/* ============================================================================
 * Helpers Internos de GPIO Matrix e Bloqueio
 * ========================================================================== */

/**
 * @brief Retorna o pino GPIO físico correspondente ao canal SDA do I2C1.
 */
static inline gpio_num_t prv_channel_to_gpio(hal_i2c1_channel_t ch)
{
    return (ch == HAL_I2C1_CH_LEFT) ? PIN_I2C1_SDA_LEFT : PIN_I2C1_SDA_RIGHT;
}

/**
 * @brief Configura um pino SDA de I2C1 para estado ocioso seguro em dreno-aberto HIGH.
 *
 * @details
 * Desconecta o pino do sinal periférico I2C (`SIG_GPIO_OUT_IDX`), força o registro
 * de saída GPIO para `1` em dreno-aberto, mantém o pull-up interno habilitado como
 * reforço paralelo ao pull-up externo (evitando flutuação ou subida lenta durante o
 * chaveamento da GPIO Matrix) e conserva o buffer de entrada ativo para diagnóstico
 * e recuperação de travamento.
 */
static void prv_set_sda_gpio_idle_od(gpio_num_t pin)
{
    (void)gpio_set_level(pin, 1);
    esp_rom_gpio_connect_out_signal(pin, SIG_GPIO_OUT_IDX, false, false);
    (void)gpio_od_enable(pin);
    (void)gpio_output_enable(pin);
    (void)gpio_input_enable(pin);
    (void)gpio_pullup_en(pin);
    (void)gpio_pulldown_dis(pin);
}

/**
 * @brief Coloca ambos os pinos SDA do I2C1 em repouso seguro e invalida o cache do mux.
 *
 * @pre `s_i2c1_mutex` DEVE estar adquirido pelo chamador.
 *
 * @details
 * No ESP-IDF v6.1 (`i2c_master.c`), após erro ou timeout de transação o driver executa
 * `s_i2c_hw_fsm_reset(..., true)` -> `i2c_common_set_pins()`, o que reconecta
 * silenciosamente o `sda_io_num` base configurado em `bus1_cfg` (`GPIO5` / LEFT) ao
 * periférico `I2C_NUM_1` sem que o cache `s_active_sda` da HAL saiba. Sem esta
 * invalidação explícita, se o erro tivesse ocorrido no canal direito (`GPIO15`),
 * `s_active_sda` permaneceria como `GPIO15` e a próxima chamada a
 * `hal_i2c1_select_sda_locked(HAL_I2C1_CH_RIGHT)` retornaria cedo deixando o barramento
 * apontado para o sensor errado ou em estado corrompido.
 */
static void prv_i2c1_invalidate_mux_locked(void)
{
    prv_set_sda_gpio_idle_od(PIN_I2C1_SDA_LEFT);
    prv_set_sda_gpio_idle_od(PIN_I2C1_SDA_RIGHT);
    esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, I2CEXT1_SDA_IN_IDX, false);
    s_active_sda = GPIO_NUM_NC;
}

/**
 * @brief Seleciona dinamicamente o pino SDA ativo em `I2C_NUM_1` via GPIO Matrix.
 *
 * @pre `s_i2c1_mutex` DEVE estar adquirido pelo chamador.
 *
 * @details
 * Sequência determinística sem alocação de memória:
 * 1. Se `s_active_sda == target`, retorna imediatamente sem atraso extra (seguro porque
 *    toda falha I2C invalida `s_active_sda = GPIO_NUM_NC`).
 * 2. Desconecta sempre de forma explícita o pino SDA oposto (`other`), elevando-o para
 *    `1` em modo dreno-aberto com `SIG_GPIO_OUT_IDX` (nunca assumindo que `GPIO5` não
 *    tenha sido reconectado por um reset interno do IDF).
 * 3. Garante dreno-aberto, pull-up interno e buffer de entrada no pino `target` e conecta
 *    `I2CEXT1_SDA_OUT_IDX` e `I2CEXT1_SDA_IN_IDX` na GPIO Matrix do ESP32.
 * 4. Aguarda `10 us` (`esp_rom_delay_us(10)`) para estabilização elétrica da linha SDA
 *    acima da janela de filtragem de glitch de 7 ciclos APB.
 */
static esp_err_t hal_i2c1_select_sda_locked(hal_i2c1_channel_t ch)
{
    if ((ch != HAL_I2C1_CH_LEFT) && (ch != HAL_I2C1_CH_RIGHT)) {
        return ESP_ERR_INVALID_ARG;
    }

    const gpio_num_t target = prv_channel_to_gpio(ch);
    if (s_active_sda == target) {
        return ESP_OK;
    }

    /* Desconecta sempre o pino SDA oposto para evitar colisão após eventual i2c_common_set_pins(). */
    const gpio_num_t other = (target == PIN_I2C1_SDA_LEFT) ? PIN_I2C1_SDA_RIGHT : PIN_I2C1_SDA_LEFT;
    prv_set_sda_gpio_idle_od(other);

    /* Garante configuração elétrica open-drain + pull-up interno no pino destino antes do roteamento I2C. */
    (void)gpio_set_level(target, 1);
    (void)gpio_od_enable(target);
    (void)gpio_output_enable(target);
    (void)gpio_input_enable(target);
    (void)gpio_pullup_en(target);
    (void)gpio_pulldown_dis(target);

    esp_rom_gpio_connect_out_signal(target, I2CEXT1_SDA_OUT_IDX, false, false);
    esp_rom_gpio_connect_in_signal(target, I2CEXT1_SDA_IN_IDX, false);
    esp_rom_delay_us(10);

    s_active_sda = target;
    return ESP_OK;
}

/**
 * @brief Libera manualmente uma linha SDA específica caso um escravo a mantenha em LOW.
 *
 * @details
 * Utilizada exclusivamente durante `hal_i2c1_recover_bus()` para desbloquear `GPIO15`
 * (`PIN_I2C1_SDA_RIGHT`) caso o sensor direito tenha travado em meio a uma leitura,
 * visto que `i2c_master_bus_reset()` do IDF monitora apenas o `sda_io_num` base (GPIO5).
 */
static void prv_bitbang_clear_sda_if_stuck(gpio_num_t sda_pin, gpio_num_t scl_pin)
{
    if (gpio_get_level(sda_pin) != 0) {
        return;
    }

    /* Assume controle manual temporário de SCL em open-drain HIGH para gerar pulsos de clock. */
    (void)gpio_set_level(scl_pin, 1);
    esp_rom_gpio_connect_out_signal(scl_pin, SIG_GPIO_OUT_IDX, false, false);
    (void)gpio_od_enable(scl_pin);
    (void)gpio_output_enable(scl_pin);
    (void)gpio_input_enable(scl_pin);

    (void)gpio_set_level(sda_pin, 1);
    esp_rom_delay_us(HAL_I2C_RECOVER_HALF_US);

    for (int pulse = 0; (pulse < 9) && (gpio_get_level(sda_pin) == 0); pulse++) {
        (void)gpio_set_level(scl_pin, 0);
        esp_rom_delay_us(HAL_I2C_RECOVER_HALF_US);
        (void)gpio_set_level(scl_pin, 1);
        esp_rom_delay_us(HAL_I2C_RECOVER_HALF_US);
    }

    /* Gera condição STOP explícita (SDA 0 -> 1 enquanto SCL = 1). */
    (void)gpio_set_level(scl_pin, 0);
    esp_rom_delay_us(HAL_I2C_RECOVER_HALF_US);
    (void)gpio_set_level(sda_pin, 0);
    esp_rom_delay_us(HAL_I2C_RECOVER_HALF_US);
    (void)gpio_set_level(scl_pin, 1);
    esp_rom_delay_us(HAL_I2C_RECOVER_HALF_US);
    (void)gpio_set_level(sda_pin, 1);
    esp_rom_delay_us(HAL_I2C_RECOVER_HALF_US);
}

/**
 * @brief Adquire mutex de um barramento com verificação de estado inicializado.
 */
static esp_err_t prv_lock_bus(SemaphoreHandle_t mtx, int timeout_ms)
{
    if ((s_init_state != 2) || (mtx == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }
    const TickType_t wait_ticks = (timeout_ms < 0)
                                      ? portMAX_DELAY
                                      : pdMS_TO_TICKS((uint32_t)timeout_ms + HAL_I2C_MUTEX_WAIT_MS);
    if (xSemaphoreTake(mtx, wait_ticks) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

/* ============================================================================
 * Inicialização dos Barramentos I2C0 e I2C1
 * ========================================================================== */

esp_err_t hal_i2c_bus_init(void)
{
    for (;;) {
        portENTER_CRITICAL(&s_init_mux);
        if (s_init_state == 2) {
            portEXIT_CRITICAL(&s_init_mux);
            return ESP_OK;
        }
        if (s_init_state == 0) {
            s_init_state = 1;
            portEXIT_CRITICAL(&s_init_mux);
            break;
        }
        portEXIT_CRITICAL(&s_init_mux);
        vTaskDelay(1);
    }

    esp_err_t ret = ESP_OK;

    s_i2c0_mutex = xSemaphoreCreateMutexStatic(&s_i2c0_mutex_buf);
    s_i2c1_mutex = xSemaphoreCreateMutexStatic(&s_i2c1_mutex_buf);
    if ((s_i2c0_mutex == NULL) || (s_i2c1_mutex == NULL)) {
        ret = ESP_ERR_NO_MEM;
        goto fail;
    }

    /* 1. Configuração do barramento I2C_NUM_0 (LSM6DS3 + APDS-9960 frontal @ 400 kHz).
     *    Habilita pull-up interno como reforço paralelo aos resistores externos do módulo
     *    (compatível com o comportamento do Wire/Arduino usado no diagnóstico). */
    const i2c_master_bus_config_t bus0_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C0_SDA,
        .scl_io_num = PIN_I2C0_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .trans_queue_depth = 0, /* Modo puramente síncrono */
        .flags = {
            .enable_internal_pullup = true,
            .allow_pd = false,
        },
    };
    ret = i2c_new_master_bus(&bus0_cfg, &s_i2c0_bus);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao inicializar I2C_NUM_0 (SDA=%d, SCL=%d): %s",
                 PIN_I2C0_SDA, PIN_I2C0_SCL, esp_err_to_name(ret));
        goto fail;
    }
    ESP_LOGI(TAG, "I2C0 niveis iniciais: SDA(GPIO%d)=%d, SCL(GPIO%d)=%d",
             PIN_I2C0_SDA, gpio_get_level(PIN_I2C0_SDA),
             PIN_I2C0_SCL, gpio_get_level(PIN_I2C0_SCL));

    /* 2. Pré-configuração elétrica dos dois pinos SDA do I2C1 (GPIO5 e GPIO15).
     *    Os módulos APDS-9960 laterais possuem pull-ups externos; além disso,
     *    os pull-ups internos são habilitados como reforço paralelo seguro para
     *    impedir flutuação durante o chaveamento dinâmico via GPIO Matrix. */
    const gpio_config_t sda_mux_gpio_cfg = {
        .pin_bit_mask = (1ULL << PIN_I2C1_SDA_LEFT) | (1ULL << PIN_I2C1_SDA_RIGHT),
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ret = gpio_config(&sda_mux_gpio_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao pre-configurar GPIOs SDA do I2C1: %s", esp_err_to_name(ret));
        goto fail;
    }
    (void)gpio_set_level(PIN_I2C1_SDA_LEFT, 1);
    (void)gpio_set_level(PIN_I2C1_SDA_RIGHT, 1);

    /* 3. Inicialização do barramento I2C_NUM_1 sobre GPIO23 (SCL) e GPIO5 (SDA base). */
    const i2c_master_bus_config_t bus1_cfg = {
        .i2c_port = I2C_NUM_1,
        .sda_io_num = PIN_I2C1_SDA_LEFT,
        .scl_io_num = PIN_I2C1_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .trans_queue_depth = 0,
        .flags = {
            .enable_internal_pullup = true,
            .allow_pd = false,
        },
    };
    ret = i2c_new_master_bus(&bus1_cfg, &s_i2c1_bus);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao inicializar I2C_NUM_1 (SCL=%d, SDA_L=%d, SDA_R=%d): %s",
                 PIN_I2C1_SCL, PIN_I2C1_SDA_LEFT, PIN_I2C1_SDA_RIGHT, esp_err_to_name(ret));
        goto fail;
    }

    /* Deixa ambos os pinos SDA do mux desconectados em repouso até a 1a seleção. */
    prv_i2c1_invalidate_mux_locked();
    ESP_LOGI(TAG, "I2C1 niveis iniciais: SCL(GPIO%d)=%d, SDA_L(GPIO%d)=%d, SDA_R(GPIO%d)=%d",
             PIN_I2C1_SCL, gpio_get_level(PIN_I2C1_SCL),
             PIN_I2C1_SDA_LEFT, gpio_get_level(PIN_I2C1_SDA_LEFT),
             PIN_I2C1_SDA_RIGHT, gpio_get_level(PIN_I2C1_SDA_RIGHT));

    portENTER_CRITICAL(&s_init_mux);
    s_init_state = 2;
    portEXIT_CRITICAL(&s_init_mux);

    ESP_LOGI(TAG, "I2C0 (SDA=%d,SCL=%d @ %u Hz) e I2C1 SDA-Mux (SCL=%d,L=%d,R=%d @ %u Hz) prontos",
             PIN_I2C0_SDA, PIN_I2C0_SCL, (unsigned)I2C0_FREQ_HZ,
             PIN_I2C1_SCL, PIN_I2C1_SDA_LEFT, PIN_I2C1_SDA_RIGHT, (unsigned)I2C1_FREQ_HZ);
    return ESP_OK;

fail:
    if (s_i2c1_bus != NULL) {
        (void)i2c_del_master_bus(s_i2c1_bus);
        s_i2c1_bus = NULL;
    }
    if (s_i2c0_bus != NULL) {
        (void)i2c_del_master_bus(s_i2c0_bus);
        s_i2c0_bus = NULL;
    }
    portENTER_CRITICAL(&s_init_mux);
    s_init_state = 0;
    portEXIT_CRITICAL(&s_init_mux);
    return ret;
}

/* ============================================================================
 * Gerenciamento de Dispositivos e Sonda (Probe)
 * ========================================================================== */

esp_err_t hal_i2c0_add_device(uint16_t addr_7bit, uint32_t scl_hz, i2c_master_dev_handle_t *out_dev)
{
    ESP_RETURN_ON_FALSE(out_dev != NULL, ESP_ERR_INVALID_ARG, TAG, "out_dev nulo");
    ESP_RETURN_ON_FALSE(scl_hz > 0U, ESP_ERR_INVALID_ARG, TAG, "scl_hz invalido");

    esp_err_t ret = prv_lock_bus(s_i2c0_mutex, 50);
    if (ret != ESP_OK) {
        return ret;
    }

    /* Timeout SCL de 10 ms (abaixo do teto de ~13,1 ms do contador de 20 bits do ESP32 @ 80 MHz)
     * para tolerar clock stretching sem disparar falso I2C hardware timeout. */
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr_7bit,
        .scl_speed_hz = scl_hz,
        .scl_wait_us = 10000,
        .flags = {
            .disable_ack_check = false,
        },
    };
    ret = i2c_master_bus_add_device(s_i2c0_bus, &dev_cfg, out_dev);
    (void)xSemaphoreGive(s_i2c0_mutex);
    return ret;
}

esp_err_t hal_i2c1_add_device(hal_i2c1_channel_t ch, uint16_t addr_7bit, uint32_t scl_hz, hal_i2c1_dev_t *out_dev)
{
    ESP_RETURN_ON_FALSE(out_dev != NULL, ESP_ERR_INVALID_ARG, TAG, "out_dev nulo");
    ESP_RETURN_ON_FALSE((ch == HAL_I2C1_CH_LEFT) || (ch == HAL_I2C1_CH_RIGHT),
                        ESP_ERR_INVALID_ARG, TAG, "canal I2C1 invalido");
    ESP_RETURN_ON_FALSE(scl_hz > 0U, ESP_ERR_INVALID_ARG, TAG, "scl_hz invalido");

    esp_err_t ret = prv_lock_bus(s_i2c1_mutex, 50);
    if (ret != ESP_OK) {
        return ret;
    }

    /* Timeout SCL de 10 ms (abaixo do teto de ~13,1 ms do contador de 20 bits do ESP32 @ 80 MHz)
     * para tolerar clock stretching sem disparar falso I2C hardware timeout. */
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr_7bit,
        .scl_speed_hz = scl_hz,
        .scl_wait_us = 10000,
        .flags = {
            .disable_ack_check = false,
        },
    };
    i2c_master_dev_handle_t handle = NULL;
    ret = i2c_master_bus_add_device(s_i2c1_bus, &dev_cfg, &handle);
    if (ret == ESP_OK) {
        out_dev->dev = handle;
        out_dev->channel = ch;
    }
    (void)xSemaphoreGive(s_i2c1_mutex);
    return ret;
}

esp_err_t hal_i2c0_probe(uint16_t addr_7bit, int timeout_ms)
{
    esp_err_t ret = prv_lock_bus(s_i2c0_mutex, timeout_ms);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = i2c_master_probe(s_i2c0_bus, addr_7bit, timeout_ms);
    (void)xSemaphoreGive(s_i2c0_mutex);
    return ret;
}

esp_err_t hal_i2c1_probe(hal_i2c1_channel_t ch, uint16_t addr_7bit, int timeout_ms)
{
    ESP_RETURN_ON_FALSE((ch == HAL_I2C1_CH_LEFT) || (ch == HAL_I2C1_CH_RIGHT),
                        ESP_ERR_INVALID_ARG, TAG, "canal I2C1 invalido");

    esp_err_t ret = prv_lock_bus(s_i2c1_mutex, timeout_ms);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = hal_i2c1_select_sda_locked(ch);
    if (ret == ESP_OK) {
        ret = i2c_master_probe(s_i2c1_bus, addr_7bit, timeout_ms);
        if (ret != ESP_OK) {
            /* Em erro, i2c_master_probe pode resetar a FSM e religar GPIO5 via i2c_common_set_pins(). */
            prv_i2c1_invalidate_mux_locked();
        }
    }
    (void)xSemaphoreGive(s_i2c1_mutex);
    return ret;
}

/* ============================================================================
 * Operações de Escrita e Leitura Thread-Safe em I2C_NUM_0
 * ========================================================================== */

esp_err_t hal_i2c0_write_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val, int timeout_ms)
{
    ESP_RETURN_ON_FALSE(dev != NULL, ESP_ERR_INVALID_ARG, TAG, "dev nulo");

    esp_err_t ret = prv_lock_bus(s_i2c0_mutex, timeout_ms);
    if (ret != ESP_OK) {
        return ret;
    }

    const uint8_t tx[2] = { reg, val };
    ret = i2c_master_transmit(dev, tx, sizeof(tx), timeout_ms);
    (void)xSemaphoreGive(s_i2c0_mutex);
    return ret;
}

esp_err_t hal_i2c0_write_cmd(i2c_master_dev_handle_t dev, uint8_t cmd, int timeout_ms)
{
    ESP_RETURN_ON_FALSE(dev != NULL, ESP_ERR_INVALID_ARG, TAG, "dev nulo");

    esp_err_t ret = prv_lock_bus(s_i2c0_mutex, timeout_ms);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = i2c_master_transmit(dev, &cmd, 1U, timeout_ms);
    (void)xSemaphoreGive(s_i2c0_mutex);
    return ret;
}

esp_err_t hal_i2c0_read_regs(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *buf, size_t len, int timeout_ms)
{
    ESP_RETURN_ON_FALSE((dev != NULL) && (buf != NULL) && (len > 0U),
                        ESP_ERR_INVALID_ARG, TAG, "argumentos invalidos");

    esp_err_t ret = prv_lock_bus(s_i2c0_mutex, timeout_ms);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = i2c_master_transmit_receive(dev, &reg, 1U, buf, len, timeout_ms);
    (void)xSemaphoreGive(s_i2c0_mutex);
    return ret;
}

esp_err_t hal_i2c0_read_raw(i2c_master_dev_handle_t dev, uint8_t *buf, size_t len, int timeout_ms)
{
    ESP_RETURN_ON_FALSE((dev != NULL) && (buf != NULL) && (len > 0U),
                        ESP_ERR_INVALID_ARG, TAG, "argumentos invalidos");

    esp_err_t ret = prv_lock_bus(s_i2c0_mutex, timeout_ms);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = i2c_master_receive(dev, buf, len, timeout_ms);
    (void)xSemaphoreGive(s_i2c0_mutex);
    return ret;
}

esp_err_t hal_i2c0_burst_read(i2c_master_dev_handle_t dev, uint8_t start_reg, uint8_t *buf, size_t len, int timeout_ms)
{
    return hal_i2c0_read_regs(dev, start_reg, buf, len, timeout_ms);
}

/* ============================================================================
 * Operações de Escrita e Leitura Thread-Safe em I2C_NUM_1 (com SDA-Mux)
 * ========================================================================== */

esp_err_t hal_i2c1_write_reg(const hal_i2c1_dev_t *dev, uint8_t reg, uint8_t val, int timeout_ms)
{
    ESP_RETURN_ON_FALSE((dev != NULL) && (dev->dev != NULL), ESP_ERR_INVALID_ARG, TAG, "dev nulo");

    esp_err_t ret = prv_lock_bus(s_i2c1_mutex, timeout_ms);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = hal_i2c1_select_sda_locked(dev->channel);
    if (ret == ESP_OK) {
        const uint8_t tx[2] = { reg, val };
        ret = i2c_master_transmit(dev->dev, tx, sizeof(tx), timeout_ms);
        if (ret != ESP_OK) {
            /* Invalida o mux pois o reset interno do IDF reconecta GPIO5 via i2c_common_set_pins(). */
            prv_i2c1_invalidate_mux_locked();
        }
    }
    (void)xSemaphoreGive(s_i2c1_mutex);
    return ret;
}

esp_err_t hal_i2c1_write_cmd(const hal_i2c1_dev_t *dev, uint8_t cmd, int timeout_ms)
{
    ESP_RETURN_ON_FALSE((dev != NULL) && (dev->dev != NULL), ESP_ERR_INVALID_ARG, TAG, "dev nulo");

    esp_err_t ret = prv_lock_bus(s_i2c1_mutex, timeout_ms);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = hal_i2c1_select_sda_locked(dev->channel);
    if (ret == ESP_OK) {
        ret = i2c_master_transmit(dev->dev, &cmd, 1U, timeout_ms);
        if (ret != ESP_OK) {
            prv_i2c1_invalidate_mux_locked();
        }
    }
    (void)xSemaphoreGive(s_i2c1_mutex);
    return ret;
}

esp_err_t hal_i2c1_read_regs(const hal_i2c1_dev_t *dev, uint8_t reg, uint8_t *buf, size_t len, int timeout_ms)
{
    ESP_RETURN_ON_FALSE((dev != NULL) && (dev->dev != NULL) && (buf != NULL) && (len > 0U),
                        ESP_ERR_INVALID_ARG, TAG, "argumentos invalidos");

    esp_err_t ret = prv_lock_bus(s_i2c1_mutex, timeout_ms);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = hal_i2c1_select_sda_locked(dev->channel);
    if (ret == ESP_OK) {
        ret = i2c_master_transmit_receive(dev->dev, &reg, 1U, buf, len, timeout_ms);
        if (ret != ESP_OK) {
            prv_i2c1_invalidate_mux_locked();
        }
    }
    (void)xSemaphoreGive(s_i2c1_mutex);
    return ret;
}

esp_err_t hal_i2c1_burst_read(const hal_i2c1_dev_t *dev, uint8_t start_reg, uint8_t *buf, size_t len, int timeout_ms)
{
    return hal_i2c1_read_regs(dev, start_reg, buf, len, timeout_ms);
}

/* ============================================================================
 * Recuperação de Barramento (Bus Recovery)
 * ========================================================================== */

esp_err_t hal_i2c0_recover_bus(void)
{
    esp_err_t ret = prv_lock_bus(s_i2c0_mutex, 50);
    if (ret != ESP_OK) {
        return ret;
    }

    ESP_LOGW(TAG, "Executando bus recovery em I2C_NUM_0");
    ret = i2c_master_bus_reset(s_i2c0_bus);
    (void)xSemaphoreGive(s_i2c0_mutex);
    return ret;
}

esp_err_t hal_i2c1_recover_bus(void)
{
    esp_err_t ret = prv_lock_bus(s_i2c1_mutex, 50);
    if (ret != ESP_OK) {
        return ret;
    }

    ESP_LOGW(TAG, "Executando bus recovery em I2C_NUM_1 (GPIO5 + GPIO15)");

    /* 1. Desconecta ambos os pinos SDA antes de tentar recuperar qualquer escravo preso. */
    prv_set_sda_gpio_idle_od(PIN_I2C1_SDA_LEFT);
    prv_set_sda_gpio_idle_od(PIN_I2C1_SDA_RIGHT);

    /* 2. Se o canal direito (GPIO15) estiver sendo mantido em LOW pelo escravo,
     *    emite ate 9 pulsos de SCL + STOP manualmente antes do reset do driver. */
    prv_bitbang_clear_sda_if_stuck(PIN_I2C1_SDA_RIGHT, PIN_I2C1_SCL);

    /* 3. Reseta a FSM de hardware do controlador I2C1 e desbloqueia GPIO5.
     *    Internamente i2c_master_bus_reset() também reconecta PIN_I2C1_SCL ao periférico. */
    ret = i2c_master_bus_reset(s_i2c1_bus);
    if (ret != ESP_OK) {
        /* Garante reconexão de SCL mesmo se o reset interno falhar antes de i2c_common_set_pins. */
        (void)gpio_set_level(PIN_I2C1_SCL, 1);
        (void)gpio_od_enable(PIN_I2C1_SCL);
        (void)gpio_input_enable(PIN_I2C1_SCL);
        esp_rom_gpio_connect_out_signal(PIN_I2C1_SCL, I2CEXT1_SCL_OUT_IDX, false, false);
        esp_rom_gpio_connect_in_signal(PIN_I2C1_SCL, I2CEXT1_SCL_IN_IDX, false);
    }

    /* 4. Restaura ambos GPIO5 e GPIO15 ao estado ocioso dreno-aberto HIGH e invalida
     *    obrigatoriamente s_active_sda para garantir reconexão explícita na próxima leitura. */
    prv_i2c1_invalidate_mux_locked();

    (void)xSemaphoreGive(s_i2c1_mutex);
    return ret;
}
