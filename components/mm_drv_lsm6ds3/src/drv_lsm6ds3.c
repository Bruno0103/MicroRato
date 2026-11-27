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
 * @brief Tenta registrar e validar a IMU em um endereço candidato (`0x6A` ou `0x6B`).
 */
static esp_err_t prv_try_probe_addr(uint16_t addr)
{
    esp_err_t ret = hal_i2c0_probe(addr, 20);
    if (ret != ESP_OK) {
        return ret;
    }

    i2c_master_dev_handle_t dev = NULL;
    ESP_RETURN_ON_ERROR(hal_i2c0_add_device(addr, I2C0_FREQ_HZ, &dev), TAG, "add_device");

    uint8_t who = 0U;
    ret = hal_i2c0_read_regs(dev, LSM6_REG_WHO_AM_I, &who, 1U, 20);
    if (ret != ESP_OK) {
        (void)i2c_master_bus_rm_device(dev);
        return ret;
    }

    if ((who != LSM6_WHO_AM_I_DS3) && (who != LSM6_WHO_AM_I_DS3_TRC)) {
        ESP_LOGW(TAG, "Dispositivo em 0x%02X retornou WHO_AM_I=0x%02X (nao e LSM6DS3)", addr, who);
        (void)i2c_master_bus_rm_device(dev);
        return ESP_ERR_INVALID_RESPONSE;
    }

    s_imu_dev = dev;
    s_imu_addr = (uint8_t)addr;
    s_who_am_i = who;
    return ESP_OK;
}

/**
 * @brief Atualiza a leitura opcional de temperatura (`OUT_TEMP_L 0x20..0x21`).
 */
static void prv_update_temperature_optional(void)
{
    uint8_t tbuf[2] = {0};
    if (hal_i2c0_burst_read(s_imu_dev, LSM6_REG_OUT_TEMP_L, tbuf, sizeof(tbuf), LSM6_I2C_TIMEOUT_MS) == ESP_OK) {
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

    ESP_LOGI(TAG, "task_i2c0_imu_front iniciada (Core=%d, Prio=%d, 400Hz IMU / 200Hz IR_FRONT)",
             LSM6_TASK_CORE, LSM6_TASK_PRIO);

    for (;;) {
        /* Aguarda notificação do timer periódico de 2500 us (timeout de 10 ms como guarda). */
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));

        /* 1. Todo ciclo (400 Hz): lê IMU e publica em TOPIC_IMU_RAW no frame nativo do chip. */
        msg_imu_raw_t imu_msg = {0};
        (void)drv_lsm6ds3_read_once(&imu_msg);
        (void)topic_bus_pub_imu_raw(&imu_msg);

        /* 2. Ciclos alternados (200 Hz): lê sensor IR frontal no mesmo barramento I2C0. */
        if ((cycle & 1U) == 0U) {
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

    /* Sonda 0x6A e 0x6B no I2C_NUM_0 aceitando LSM6DS3 (0x69) e LSM6DS3TR-C (0x6A). */
    esp_err_t ret = prv_try_probe_addr(I2C_ADDR_LSM6DS3_LOW);
    if (ret != ESP_OK) {
        ret = prv_try_probe_addr(I2C_ADDR_LSM6DS3_HIGH);
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "LSM6DS3 nao encontrada em 0x%02X nem 0x%02X no I2C0",
                 I2C_ADDR_LSM6DS3_LOW, I2C_ADDR_LSM6DS3_HIGH);
        return ret;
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

    ESP_LOGI(TAG, "IMU %s inicializada em 0x%02X (WHO_AM_I=0x%02X, ODR=416Hz, +-4g, +-1000dps)",
             (s_who_am_i == LSM6_WHO_AM_I_DS3_TRC) ? "LSM6DS3TR-C" : "LSM6DS3",
             s_imu_addr, s_who_am_i);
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
    esp_err_t ret = hal_i2c0_burst_read(s_imu_dev, LSM6_REG_OUTX_L_G, raw, sizeof(raw),
                                        LSM6_I2C_TIMEOUT_MS);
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
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "drv_lsm6ds3_init nao executado");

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
