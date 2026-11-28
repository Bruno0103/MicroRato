/**
 * @file drv_lsm6ds3.c
 * @brief Implementação do driver LSM6DS3 / LSM6DS3TR-C e da tarefa `task_i2c0_imu_front`.
 *
 * @details
 * Fórmulas de conversão para unidades SI (datasheet ST LSM6DS3 / LSM6DS3TR-C):
 * - Giroscópio (±1000 dps, `CTRL2_G = 0x68`):
 *   `sens = 35,0 mdps/LSB = 0,035 * (pi / 180) = 6,10865238e-4 rad/s/LSB`
 * - Acelerômetro (±4 g, `CTRL1_XL = 0x6A`):
 *   `sens = 0,122 mg/LSB = 0,122e-3 * 9,80665 = 0,0011964113 m/s²/LSB`
 * - Temperatura (`OUT_TEMP_L/H = 0x20..0x21`):
 *   - LSM6DS3 (`WHO_AM_I = 0x69`): `T(°C) = 25,0 + raw_temp / 16,0`
 *   - LSM6DS3TR-C (`WHO_AM_I = 0x6A`): `T(°C) = 25,0 + raw_temp / 256,0`
 */

#include "drv_lsm6ds3.h"

#include <math.h>
#include <string.h>
#include "board_pins.h"
#include "drv_apds9960.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal_i2c_bus.h"
#include "robot_params.h"
#include "sdkconfig.h"
#include "topic_bus.h"

static const char *TAG = "mm_drv_lsm6ds3";

/* ============================================================================
 * Registradores e Constantes da IMU LSM6DS3 / LSM6DS3TR-C
 * ========================================================================== */

#define LSM6_REG_WHO_AM_I           0x0FU
#define LSM6_REG_CTRL1_XL           0x10U
#define LSM6_REG_CTRL2_G            0x11U
#define LSM6_REG_CTRL3_C            0x12U
#define LSM6_REG_CTRL6_C            0x15U
#define LSM6_REG_CTRL7_G            0x16U
#define LSM6_REG_OUT_TEMP_L         0x20U
#define LSM6_REG_OUTX_L_G           0x22U

#define LSM6_WHO_AM_I_DS3           0x69U /**< ID do silício LSM6DS3 */
#define LSM6_WHO_AM_I_DS3_TRC       0x6AU /**< ID do silício LSM6DS3TR-C */

#define LSM6_CTRL3_SW_RESET         0x01U
#define LSM6_CTRL3_BDU_IF_INC       0x44U /**< BDU=1 (bit6) | IF_INC=1 (bit2) */
#define LSM6_CTRL6_HIGH_PERF_XL     0x00U /**< XL_HM_MODE=0 -> high-performance */
#define LSM6_CTRL7_HIGH_PERF_G      0x00U /**< G_HM_MODE=0 -> high-performance */
#define LSM6_CTRL1_XL_416HZ_4G      0x6AU /**< ODR=416Hz (0110), FS=±4g (10), BW=100Hz (10) */
#define LSM6_CTRL2_G_416HZ_1000DPS  0x68U /**< ODR=416Hz (0110), FS=±1000dps (10), FS_125=0 */

/** @brief Fatores de conversão exatos para SI em ±1000 dps e ±4 g. */
#define LSM6_GYRO_SENS_RAD_S_LSB    6.108652e-4f
#define LSM6_ACCEL_SENS_M_S2_LSB    0.00119641f

#define LSM6_I2C_TIMEOUT_MS         5
#define LSM6_ERR_STREAK_RECOVER     3U
#define LSM6_TEMP_DIVIDER           40U   /**< Lê temperatura a ~10 Hz (a cada 40 amostras de 400 Hz) */
#define LSM6_TIMER_PERIOD_US        2500ULL /**< 400 Hz exatos */

#define LSM6_TASK_STACK_BYTES       4096U
#define LSM6_TASK_CORE              1
#define LSM6_TASK_PRIO              9

/* ============================================================================
 * Estado Interno Estático
 * ========================================================================== */

static bool s_initialized = false;
static i2c_master_dev_handle_t s_imu_dev = NULL;
static uint8_t s_imu_addr = 0U;
static uint8_t s_who_am_i = 0U;
static bool s_use_split_read = false;        /**< true se o escravo exigir STOP+START em vez de Repeated START */
static uint32_t s_imu_scl_hz = I2C0_FREQ_HZ; /**< Frequência efetiva negociada para a IMU no I2C0 */
static uint8_t s_err_streak = 0U;
static uint32_t s_temp_cycle_cnt = 0U;
static float s_last_temp_c = 25.0f;

static TaskHandle_t s_imu_task_handle = NULL;
static StackType_t s_imu_task_stack[LSM6_TASK_STACK_BYTES];
static StaticTask_t s_imu_task_tcb;
static esp_timer_handle_t s_imu_timer = NULL;

/* ============================================================================
 * Helpers Internos
 * ========================================================================== */

static inline int16_t prv_le_i16(uint8_t lo, uint8_t hi)
{
    return (int16_t)((uint16_t)lo | ((uint16_t)hi << 8));
}

/**
 * @brief Aplica configuração operacional de 416 Hz após reset ou recuperação de barramento.
 */
static esp_err_t prv_apply_config(void)
{
    ESP_RETURN_ON_ERROR(hal_i2c0_write_reg(s_imu_dev, LSM6_REG_CTRL3_C, LSM6_CTRL3_BDU_IF_INC,
                                           LSM6_I2C_TIMEOUT_MS),
                        TAG, "CTRL3_C");
    ESP_RETURN_ON_ERROR(hal_i2c0_write_reg(s_imu_dev, LSM6_REG_CTRL6_C, LSM6_CTRL6_HIGH_PERF_XL,
                                           LSM6_I2C_TIMEOUT_MS),
                        TAG, "CTRL6_C");
    ESP_RETURN_ON_ERROR(hal_i2c0_write_reg(s_imu_dev, LSM6_REG_CTRL7_G, LSM6_CTRL7_HIGH_PERF_G,
                                           LSM6_I2C_TIMEOUT_MS),
                        TAG, "CTRL7_G");
    ESP_RETURN_ON_ERROR(hal_i2c0_write_reg(s_imu_dev, LSM6_REG_CTRL1_XL, LSM6_CTRL1_XL_416HZ_4G,
                                           LSM6_I2C_TIMEOUT_MS),
                        TAG, "CTRL1_XL");
    ESP_RETURN_ON_ERROR(hal_i2c0_write_reg(s_imu_dev, LSM6_REG_CTRL2_G, LSM6_CTRL2_G_416HZ_1000DPS,
                                           LSM6_I2C_TIMEOUT_MS),
                        TAG, "CTRL2_G");
    return ESP_OK;
}

/**
 * @brief Lê `len` bytes a partir de `reg` usando Repeated START (`split_read=false`)
 *        ou escrita+leitura separadas por STOP+START (`split_read=true`).
 */
static esp_err_t prv_imu_read_regs(i2c_master_dev_handle_t dev,
                                   uint8_t reg,
                                   uint8_t *buf,
                                   size_t len,
                                   int timeout_ms,
                                   bool split_read)
{
    if (!split_read) {
        return hal_i2c0_read_regs(dev, reg, buf, len, timeout_ms);
    }

    esp_err_t ret = hal_i2c0_write_cmd(dev, reg, timeout_ms);
    if (ret != ESP_OK) {
        return ret;
    }
    return hal_i2c0_read_raw(dev, buf, len, timeout_ms);
}

/**
 * @brief Tenta registrar e validar a IMU em um endereço candidato (`0x6A` ou `0x6B`)
 *        testando sequencialmente perfis adaptativos (`400kHz/rstart`, `100kHz/rstart`,
 *        `100kHz/split`) com promoção opcional para `200 kHz`.
 *
 * @details
 * Evita `hal_i2c0_probe()` (`i2c_master_probe`) porque a leitura direta de `WHO_AM_I`
 * verifica simultaneamente ACK e identidade do chip. Caso o módulo exija clock menor
 * ou transação sem `Repeated START` (como alguns barramentos com capacitância/pull-up
 * assimétrico ou sensores compatíveis), os perfis adaptativos diagnosticam e escolhem
 * automaticamente a melhor combinação estável.
 */
static esp_err_t prv_try_probe_addr(uint16_t addr)
{
    typedef struct {
        uint32_t scl_hz;
        bool split_read;
        const char *label;
    } imu_probe_profile_t;

    const imu_probe_profile_t profiles[3] = {
        { .scl_hz = I2C0_FREQ_HZ, .split_read = false, .label = "400kHz/rstart" },
        { .scl_hz = 100000U,      .split_read = false, .label = "100kHz/rstart" },
        { .scl_hz = 100000U,      .split_read = true,  .label = "100kHz/split"  },
    };

    esp_err_t last_err = ESP_ERR_NOT_FOUND;

    for (size_t i = 0; i < 3U; i++) {
        const imu_probe_profile_t prof = profiles[i];
        i2c_master_dev_handle_t dev = NULL;
        esp_err_t ret = hal_i2c0_add_device(addr, prof.scl_hz, &dev);
        if (ret != ESP_OK) {
            last_err = ret;
            continue;
        }

        uint8_t who = 0U;
        ret = prv_imu_read_regs(dev, LSM6_REG_WHO_AM_I, &who, 1U, 30, prof.split_read);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "Probe IMU 0x%02X [%s] falhou: %s",
                     (unsigned)addr, prof.label, esp_err_to_name(ret));
            last_err = ret;
            (void)i2c_master_bus_rm_device(dev);
            (void)hal_i2c0_recover_bus();
            continue;
        }

        ESP_LOGI(TAG, "Dispositivo em 0x%02X respondeu [%s]: reg 0x0F = 0x%02X",
                 (unsigned)addr, prof.label, (unsigned)who);

        if ((who == LSM6_WHO_AM_I_DS3) || (who == LSM6_WHO_AM_I_DS3_TRC)) {
            uint32_t effective_hz = prof.scl_hz;
            /* Se respondeu a 100 kHz, tenta promover para 200 kHz mantendo folga na malha de 400 Hz. */
            if (prof.scl_hz == 100000U) {
                i2c_master_dev_handle_t dev_200k = NULL;
                if (hal_i2c0_add_device(addr, 200000U, &dev_200k) == ESP_OK) {
                    uint8_t who_200k = 0U;
                    if ((prv_imu_read_regs(dev_200k, LSM6_REG_WHO_AM_I, &who_200k, 1U, 30, prof.split_read) == ESP_OK) &&
                        (who_200k == who)) {
                        (void)i2c_master_bus_rm_device(dev);
                        dev = dev_200k;
                        effective_hz = 200000U;
                        ESP_LOGI(TAG, "IMU 0x%02X promovida com sucesso para 200 kHz (%s)",
                                 (unsigned)addr, prof.split_read ? "split" : "rstart");
                    } else {
                        (void)i2c_master_bus_rm_device(dev_200k);
                        (void)hal_i2c0_recover_bus();
                    }
                }
            }

            s_imu_dev = dev;
            s_imu_addr = (uint8_t)addr;
            s_who_am_i = who;
            s_use_split_read = prof.split_read;
            s_imu_scl_hz = effective_hz;
            return ESP_OK;
        }

        /* Outro chip respondeu em 0x6A/0x6B: lê registradores 0x00 e 0x75 para identificação imediata. */
        uint8_t r00 = 0xFFU;
        uint8_t r75 = 0xFFU;
        (void)prv_imu_read_regs(dev, 0x00U, &r00, 1U, 30, prof.split_read);
        (void)prv_imu_read_regs(dev, 0x75U, &r75, 1U, 30, prof.split_read);
        ESP_LOGW(TAG, "Chip desconhecido em 0x%02X: reg0F=0x%02X reg00=0x%02X reg75=0x%02X",
                 (unsigned)addr, (unsigned)who, (unsigned)r00, (unsigned)r75);
        (void)i2c_master_bus_rm_device(dev);
        return ESP_ERR_INVALID_RESPONSE;
    }

    return last_err;
}

/**
 * @brief Atualiza a leitura opcional de temperatura (`OUT_TEMP_L 0x20..0x21`).
 */
static void prv_update_temperature_optional(void)
{
    uint8_t tbuf[2] = {0};
    if (prv_imu_read_regs(s_imu_dev, LSM6_REG_OUT_TEMP_L, tbuf, sizeof(tbuf),
                          LSM6_I2C_TIMEOUT_MS, s_use_split_read) == ESP_OK) {
        const int16_t raw_t = prv_le_i16(tbuf[0], tbuf[1]);
        const float lsb_per_c = (s_who_am_i == LSM6_WHO_AM_I_DS3_TRC) ? 256.0f : 16.0f;
        s_last_temp_c = 25.0f + ((float)raw_t / lsb_per_c);
    }
}

/* ============================================================================
 * Callback do esp_timer (2500 us) e Tarefa `task_i2c0_imu_front`
 * ========================================================================== */

#if CONFIG_ESP_TIMER_SUPPORTS_ISR_DISPATCH_METHOD
static void IRAM_ATTR prv_imu_timer_cb(void *arg)
{
    TaskHandle_t task = (TaskHandle_t)arg;
    if (task != NULL) {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(task, &woken);
        if (woken == pdTRUE) {
            esp_timer_isr_dispatch_need_yield();
        }
    }
}
#else
static void prv_imu_timer_cb(void *arg)
{
    TaskHandle_t task = (TaskHandle_t)arg;
    if (task != NULL) {
        xTaskNotifyGive(task);
    }
}
#endif

static void prv_task_i2c0_imu_front(void *arg)
{
    (void)arg;
    uint32_t cycle = 0U;

    ESP_LOGI(TAG, "task_i2c0_imu_front iniciada (Core=%d, Prio=%d, IMU=%s, IR_FRONT=%s)",
             LSM6_TASK_CORE, LSM6_TASK_PRIO,
             s_initialized ? "400Hz" : "OFF",
             drv_apds9960_is_channel_online(IR_CH_FRONT) ? "200Hz" : "OFF");

    for (;;) {
        /* Aguarda notificação do timer periódico de 2500 us (timeout de 10 ms como guarda). */
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));

        /* 1. Todo ciclo (400 Hz): lê IMU somente se inicializada e publica em TOPIC_IMU_RAW. */
        if (s_initialized) {
            msg_imu_raw_t imu_msg = {0};
            (void)drv_lsm6ds3_read_once(&imu_msg);
            (void)topic_bus_pub_imu_raw(&imu_msg);
        }

        /* 2. Ciclos alternados (200 Hz): lê sensor IR frontal no mesmo barramento I2C0
         *    sempre que o canal frontal estiver online (inclusive em modo degradado). */
        if (((cycle & 1U) == 0U) && drv_apds9960_is_channel_online(IR_CH_FRONT)) {
            (void)drv_apds9960_read_front();
        }
        cycle++;
    }
}

/* ============================================================================
 * API Pública do Driver LSM6DS3
 * ========================================================================== */

esp_err_t drv_lsm6ds3_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }

    ESP_RETURN_ON_ERROR(hal_i2c_bus_init(), TAG, "hal_i2c_bus_init falhou");

    /* Sonda 0x6B (SA0=HIGH) e 0x6A (SA0=LOW) por leitura direta de WHO_AM_I,
     * aceitando LSM6DS3 (0x69) e LSM6DS3TR-C (0x6A). Testar 0x6B primeiro evita
     * NACK desnecessário na placa com SA0 ligado ao barramento de 3,3 V. */
    const esp_err_t ret_high = prv_try_probe_addr(I2C_ADDR_LSM6DS3_HIGH);
    esp_err_t ret = ret_high;
    if (ret != ESP_OK) {
        const esp_err_t ret_low = prv_try_probe_addr(I2C_ADDR_LSM6DS3_LOW);
        ret = ret_low;
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "LSM6DS3 nao encontrada no I2C0 (0x%02X=%s, 0x%02X=%s)",
                     I2C_ADDR_LSM6DS3_HIGH, esp_err_to_name(ret_high),
                     I2C_ADDR_LSM6DS3_LOW, esp_err_to_name(ret_low));
            return ret;
        }
    }

    /* Soft reset via CTRL3_C = 0x01 + espera de 20 ms antes da configuração. */
    ESP_RETURN_ON_ERROR(hal_i2c0_write_reg(s_imu_dev, LSM6_REG_CTRL3_C, LSM6_CTRL3_SW_RESET, 20),
                        TAG, "soft reset CTRL3_C");
    vTaskDelay(pdMS_TO_TICKS(20));

    ESP_RETURN_ON_ERROR(prv_apply_config(), TAG, "configuracao LSM6DS3 falhou");

    s_err_streak = 0U;
    s_temp_cycle_cnt = 0U;
    prv_update_temperature_optional();
    s_initialized = true;

    ESP_LOGI(TAG, "IMU %s inicializada em 0x%02X (WHO_AM_I=0x%02X, I2C=%lu Hz/%s, ODR=416Hz, +-4g, +-1000dps)",
             (s_who_am_i == LSM6_WHO_AM_I_DS3_TRC) ? "LSM6DS3TR-C" : "LSM6DS3",
             s_imu_addr, s_who_am_i,
             (unsigned long)s_imu_scl_hz,
             s_use_split_read ? "split" : "rstart");
    return ESP_OK;
}

esp_err_t drv_lsm6ds3_read_once(msg_imu_raw_t *out_msg)
{
    ESP_RETURN_ON_FALSE(out_msg != NULL, ESP_ERR_INVALID_ARG, TAG, "out_msg nulo");
    if (!s_initialized || (s_imu_dev == NULL)) {
        out_msg->valid = false;
        out_msg->timestamp_us = esp_timer_get_time();
        return ESP_ERR_INVALID_STATE;
    }

    /* Leitura burst única de 12 bytes: OUTX_L_G (0x22) até OUTZ_H_XL (0x2D). */
    uint8_t raw[12] = {0};
    const int64_t now_us = esp_timer_get_time();
    esp_err_t ret = prv_imu_read_regs(s_imu_dev, LSM6_REG_OUTX_L_G, raw, sizeof(raw),
                                      LSM6_I2C_TIMEOUT_MS, s_use_split_read);
    if (ret != ESP_OK) {
        s_err_streak++;
        if (s_err_streak >= LSM6_ERR_STREAK_RECOVER) {
            ESP_LOGW(TAG, "LSM6DS3: %u falhas seguidas (%s) -> bus recovery I2C0",
                     (unsigned)s_err_streak, esp_err_to_name(ret));
            s_err_streak = 0U;
            (void)hal_i2c0_recover_bus();
            (void)prv_apply_config();
        }
        memset(out_msg, 0, sizeof(*out_msg));
        out_msg->timestamp_us = now_us;
        out_msg->temp_c = s_last_temp_c;
        out_msg->valid = false;
        return ret;
    }
    s_err_streak = 0U;

    /* Atualiza temperatura periodicamente (0x20..0x21) sem onerar todo ciclo de 400 Hz. */
    s_temp_cycle_cnt++;
    if ((s_temp_cycle_cnt % LSM6_TEMP_DIVIDER) == 0U) {
        prv_update_temperature_optional();
    }

    const int16_t gx_raw = prv_le_i16(raw[0], raw[1]);
    const int16_t gy_raw = prv_le_i16(raw[2], raw[3]);
    const int16_t gz_raw = prv_le_i16(raw[4], raw[5]);
    const int16_t ax_raw = prv_le_i16(raw[6], raw[7]);
    const int16_t ay_raw = prv_le_i16(raw[8], raw[9]);
    const int16_t az_raw = prv_le_i16(raw[10], raw[11]);

    /* Publica estritamente em SI no referencial nativo do chip LSM6DS3. */
    out_msg->timestamp_us = now_us;
    out_msg->gyro_rad_s[0] = (float)gx_raw * LSM6_GYRO_SENS_RAD_S_LSB;
    out_msg->gyro_rad_s[1] = (float)gy_raw * LSM6_GYRO_SENS_RAD_S_LSB;
    out_msg->gyro_rad_s[2] = (float)gz_raw * LSM6_GYRO_SENS_RAD_S_LSB;
    out_msg->accel_m_s2[0] = (float)ax_raw * LSM6_ACCEL_SENS_M_S2_LSB;
    out_msg->accel_m_s2[1] = (float)ay_raw * LSM6_ACCEL_SENS_M_S2_LSB;
    out_msg->accel_m_s2[2] = (float)az_raw * LSM6_ACCEL_SENS_M_S2_LSB;
    out_msg->temp_c = s_last_temp_c;
    out_msg->valid = true;
    return ESP_OK;
}

esp_err_t drv_lsm6ds3_start_task(void)
{
    const bool front_online = drv_apds9960_is_channel_online(IR_CH_FRONT);
    ESP_RETURN_ON_FALSE(s_initialized || front_online, ESP_ERR_INVALID_STATE,
                        TAG, "nem IMU nem APDS frontal inicializados");

    if (s_imu_task_handle != NULL) {
        return ESP_OK;
    }

    s_imu_task_handle = xTaskCreateStaticPinnedToCore(
        prv_task_i2c0_imu_front,
        "task_i2c0_imu_front",
        LSM6_TASK_STACK_BYTES,
        NULL,
        LSM6_TASK_PRIO,
        s_imu_task_stack,
        &s_imu_task_tcb,
        LSM6_TASK_CORE
    );
    if (s_imu_task_handle == NULL) {
        return ESP_ERR_NO_MEM;
    }

    const esp_timer_create_args_t timer_args = {
        .callback = prv_imu_timer_cb,
        .arg = (void *)s_imu_task_handle,
#if CONFIG_ESP_TIMER_SUPPORTS_ISR_DISPATCH_METHOD
        .dispatch_method = ESP_TIMER_ISR,
#else
        .dispatch_method = ESP_TIMER_TASK,
#endif
        .name = "imu_400hz",
        .skip_unhandled_events = true,
    };

    esp_err_t ret = esp_timer_create(&timer_args, &s_imu_timer);
    if (ret != ESP_OK) {
        vTaskDelete(s_imu_task_handle);
        s_imu_task_handle = NULL;
        return ret;
    }

    ret = esp_timer_start_periodic(s_imu_timer, LSM6_TIMER_PERIOD_US);
    if (ret != ESP_OK) {
        (void)esp_timer_delete(s_imu_timer);
        s_imu_timer = NULL;
        vTaskDelete(s_imu_task_handle);
        s_imu_task_handle = NULL;
        return ret;
    }

    return ESP_OK;
}

uint8_t drv_lsm6ds3_get_i2c_addr(void)
{
    return s_imu_addr;
}

uint8_t drv_lsm6ds3_get_who_am_i(void)
{
    return s_who_am_i;
}
