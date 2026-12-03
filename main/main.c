/**
 * @file main.c
 * @brief Ponto de entrada (`app_main`) e sequência ordenada de inicialização do
 *        firmware Micromouse MicroRato para o torneio X TUR (UFU 2026).
 *
 * @details
 * Arquitetura Dual-Core (ESP32-WROVER-E @ 240 MHz sobre ESP-IDF v6.1.0):
 * - **Core 1 (Tempo Real Crítico)**:
 *   - `task_odom_pcnt` (Prio 10, 1 kHz): leitura em quadratura 4x dos encoders N20.
 *   - `task_motion_ctrl` (Prio 10, 1 kHz): controle cascata PID + RLS + Fuzzy + DRV8833.
 *   - `task_i2c0_imu_front` (Prio 9, 400 Hz / 200 Hz): IMU LSM6DS3 + IR frontal.
 *   - `task_state_estimator` (Prio 9, 1 kHz): EKF 6-estados + domínio espacial ds=2mm.
 *   - `task_i2c1_ir_sides` (Prio 8, 200 Hz): IR laterais via SDA-Mux GPIO Matrix.
 * - **Core 0 (Planejamento, Supervisão e IHM)**:
 *   - `task_supervisor` (Prio 7, 50 Hz): FSM completa, aceno frontal e budget 10 min.
 *   - `task_mapper` (Prio 6, 100 Hz): mapa Bayesiano, quiralidade e geometria ±30 mm.
 *   - `task_nav_planner` (Prio 5, 50 Hz): Flood Fill, Dijkstra/A* e calibração.
 *   - `task_hmi_led_btn` (Prio 4, 100 Hz): botão Key1 (GPIO0) e LED WS2812B (GPIO27).
 *   - `task_console_viz` (Prio 2, <=10 Hz): painel ANSI VT100 sem flicker via UART.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_psram.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "board_pins.h"
#include "calib_types.h"
#include "console_viz.h"
#include "drv_apds9960.h"
#include "drv_drv8833.h"
#include "drv_encoder_pcnt.h"
#include "drv_lsm6ds3.h"
#include "hal_i2c_bus.h"
#include "hmi_manager.h"
#include "imu_auto_calib.h"
#include "maze_map.h"
#include "ml_adaptive.h"
#include "motion_ctrl.h"
#include "robot_params.h"
#include "state_estimator.h"
#include "storage_nvs.h"
#include "supervisor.h"
#include "topic_bus.h"

static const char *TAG = "app_main";

/**
 * @brief Tenta restaurar um mapa salvo em NVS diretamente para o mapa central em BSS.
 *
 * @details
 * Evita alocar `maze_map_t` (~15 KB) na stack de `app_main`, operando diretamente
 * sobre o ponteiro protegido por mutex retornado por `topic_bus_maze_acquire_write()`.
 * Caso não exista mapa válido na NVS, reinicializa a grade padrão 16x16 em `GOAL_MODE_CENTER`.
 */
static bool prv_restore_maze_or_reset_default(void)
{
    maze_map_t *map = NULL;
    if (topic_bus_maze_acquire_write(&map) != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao adquirir mapa central em BSS no boot");
        return false;
    }

    const esp_err_t load_err = storage_nvs_load_maze(map);
    if (load_err == ESP_OK) {
        topic_bus_maze_release_write(true);
        ESP_LOGI(TAG, "Mapa anterior encontrado na NVS (disponivel via 4 cliques em Key1)");
        return true;
    }

    topic_bus_maze_release_write(false);
    ESP_LOGI(TAG, "Sem mapa previo valido na NVS (%s); iniciando grade padrao 16x16",
             esp_err_to_name(load_err));
    (void)maze_map_reset(MAZE_MAX_SIZE, GOAL_MODE_CENTER);
    return false;
}

void app_main(void)
{
    bool hw_fault = false;

    ESP_LOGI(TAG, "==================================================================");
    ESP_LOGI(TAG, " MicroRato Firmware — X TUR (UFU 2026) | ESP-IDF v6.1.0 / C17");
    ESP_LOGI(TAG, "==================================================================");

    if (esp_psram_is_initialized()) {
        ESP_LOGI(TAG, "PSRAM Quad detectada e ativa: %u KB",
                 (unsigned)(esp_psram_get_size() / 1024U));
    } else {
        ESP_LOGW(TAG, "PSRAM nao inicializada; buffers criticos seguem estaticos em DRAM BSS");
    }

    /* ------------------------------------------------------------------------
     * FASE 1: Infraestrutura Base (NVS e Barramento de Tópicos Estático)
     * ---------------------------------------------------------------------- */
    esp_err_t err = storage_nvs_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Falha critica em storage_nvs_init(): %s", esp_err_to_name(err));
        hw_fault = true;
    }

    err = topic_bus_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Falha critica em topic_bus_init(): %s", esp_err_to_name(err));
        return;
    }

    /* ------------------------------------------------------------------------
     * FASE 2: Hardware de Potência Seguro Primeiro (nSLEEP=LOW) e Sensores
     * ---------------------------------------------------------------------- */
    err = drv_drv8833_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao inicializar ponte-H DRV8833: %s", esp_err_to_name(err));
        hw_fault = true;
    }

    err = hal_i2c_bus_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao inicializar barramentos I2C0/I2C1: %s", esp_err_to_name(err));
        hw_fault = true;
    }

    err = drv_encoder_pcnt_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Encoders PCNT indisponiveis (%s); operando em modo degradado por modelo motor/IMU",
                 esp_err_to_name(err));
    }
    const bool enc_init_ok = (err == ESP_OK);

    const esp_err_t imu_err = drv_lsm6ds3_init();
    if (imu_err != ESP_OK) {
        ESP_LOGW(TAG, "IMU LSM6DS3 ausente/falhou (%s); operando em degradacao graciosa (odometria/paredes/modelo)",
                 esp_err_to_name(imu_err));
    }

    const esp_err_t ir_err = drv_apds9960_init();
    if (ir_err != ESP_OK) {
        ESP_LOGW(TAG, "APDS-9960 parcialmente ou totalmente ausente (%s); navegacao sem paredes/IR habilitada",
                 esp_err_to_name(ir_err));
    }

    err = hmi_manager_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao inicializar IHM (Key1/WS2812B): %s", esp_err_to_name(err));
        hw_fault = true;
    }

    /* ------------------------------------------------------------------------
     * FASE 3: Carregamento de Calibração NVS e Inicialização dos Módulos Lógicos
     * ---------------------------------------------------------------------- */
    calib_blob_t boot_calib;
    memset(&boot_calib, 0, sizeof(boot_calib));
    const esp_err_t calib_load_err = imu_auto_calib_load_or_defaults(&boot_calib);
    const bool calib_loaded = (calib_load_err == ESP_OK);

    /* Propaga parâmetros calibrados aos drivers de distância IR e odometria (escala L/R independente) */
    (void)drv_apds9960_set_calib(boot_calib.ir);
    if (enc_init_ok) {
        (void)drv_encoder_pcnt_set_scale(boot_calib.mm_per_count_left, boot_calib.mm_per_count_right);
    }

    if (ml_adaptive_init(boot_calib.mu_floor) != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao inicializar modulo ml_adaptive");
        hw_fault = true;
    }
    if (state_estimator_init() != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao inicializar state_estimator");
        hw_fault = true;
    }
    if (motion_ctrl_init() != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao inicializar motion_ctrl");
        hw_fault = true;
    }
    if (console_viz_init() != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao inicializar console_viz");
    }
    if (supervisor_init() != ESP_OK) {
        ESP_LOGE(TAG, "Falha critica ao inicializar supervisor");
        hw_fault = true;
    }

    supervisor_set_calib_ok(calib_loaded);

    /* Restaura mapa salvo da NVS (ou inicializa grade padrão 16x16).
     * Mantém estado inicial em STATE_IDLE permitindo recarregar rota via 4 cliques. */
    if (prv_restore_maze_or_reset_default()) {
        supervisor_on_nvs_maze_loaded(false);
    }

    /* ------------------------------------------------------------------------
     * FASE 4: Partida Ordenada das Tarefas FreeRTOS — Core 1 (Tempo Real)
     * ---------------------------------------------------------------------- */
    if (enc_init_ok && (drv_encoder_pcnt_start_task() != ESP_OK)) {
        ESP_LOGW(TAG, "task_odom_pcnt nao iniciada; modo sem encoders ativo");
    }
    /* Desacopla a leitura dos sensores APDS-9960 que responderam no boot mesmo se
     * a IMU ou outro canal tiver falhado, permitindo operacao em degradacao graciosa. */
    const bool ir_front_ok = drv_apds9960_is_channel_online(IR_CH_FRONT);
    if (((imu_err == ESP_OK) || ir_front_ok) && (drv_lsm6ds3_start_task() != ESP_OK)) {
        ESP_LOGW(TAG, "task_i2c0_imu_front nao iniciada; operando sem barramento I2C0");
    }
    const bool ir_sides_ok = drv_apds9960_is_channel_online(IR_CH_LEFT) ||
                             drv_apds9960_is_channel_online(IR_CH_RIGHT);
    if (ir_sides_ok && (drv_apds9960_start_sides_task() != ESP_OK)) {
        ESP_LOGW(TAG, "task_i2c1_ir_sides nao iniciada; operando sem sensores laterais");
    }
    if (state_estimator_start_task() != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao iniciar task_state_estimator (Core 1)");
        hw_fault = true;
    }
    if (motion_ctrl_start_task() != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao iniciar task_motion_ctrl (Core 1)");
        hw_fault = true;
    }

    /* Aguarda brevemente as tarefas do Core 1 publicarem as primeiras amostras
     * de IMU e IR para registrar o diagnóstico objetivo antes de o console VT100
     * assumir a tela serial. */
    vTaskDelay(pdMS_TO_TICKS(150));
    {
        msg_imu_raw_t imu_diag = {0};
        msg_ir_dist_t ir_diag = {0};
        (void)topic_bus_peek_imu_raw(&imu_diag);
        (void)topic_bus_peek_ir_dist(&ir_diag);

        ESP_LOGI(TAG,
                 "Diagnostico IMU_RAW: valid=%d addr=0x%02X who=0x%02X acc=[%.2f, %.2f, %.2f]m/s2 gyro=[%.3f, %.3f, %.3f]rad/s",
                 (int)imu_diag.valid,
                 (unsigned)drv_lsm6ds3_get_i2c_addr(),
                 (unsigned)drv_lsm6ds3_get_who_am_i(),
                 (double)imu_diag.accel_m_s2[0],
                 (double)imu_diag.accel_m_s2[1],
                 (double)imu_diag.accel_m_s2[2],
                 (double)imu_diag.gyro_rad_s[0],
                 (double)imu_diag.gyro_rad_s[1],
                 (double)imu_diag.gyro_rad_s[2]);

        ESP_LOGI(TAG,
                 "Diagnostico IR_DIST: FRONT(v=%d prox=%u d=%.1fmm) | LEFT(v=%d prox=%u d=%.1fmm) | RIGHT(v=%d prox=%u d=%.1fmm)",
                 (int)ir_diag.front.valid,
                 (unsigned)ir_diag.front.raw_prox,
                 (double)ir_diag.front.dist_mm,
                 (int)ir_diag.left.valid,
                 (unsigned)ir_diag.left.raw_prox,
                 (double)ir_diag.left.dist_mm,
                 (int)ir_diag.right.valid,
                 (unsigned)ir_diag.right.raw_prox,
                 (double)ir_diag.right.dist_mm);
    }

    /* ------------------------------------------------------------------------
     * FASE 5: Partida das Tarefas FreeRTOS — Core 0 (IHM, Mapeamento, Viz, FSM)
     * ---------------------------------------------------------------------- */
    if (hmi_manager_start_task() != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao iniciar task_hmi_led_btn (Core 0)");
    }
    if (maze_map_start_task() != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao iniciar task_mapper (Core 0)");
        hw_fault = true;
    }
    if (console_viz_start_task() != ESP_OK) {
        ESP_LOGW(TAG, "Falha ao iniciar task_console_viz (Core 0)");
    }
    if (supervisor_start_tasks() != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao iniciar task_supervisor/task_nav_planner (Core 0)");
        hw_fault = true;
    }

    if (hw_fault) {
        ESP_LOGE(TAG, "Boot finalizado com falha de hardware; entrando em STATE_FAULT");
        supervisor_trigger_fault(SUP_FAULT_BOOT_HW);
    } else {
        ESP_LOGI(TAG, "Boot completo! Use Key1 (GPIO0): 1=Meta(Centro/Quina/Auto2x2), 2=6x6, 3=16x16, 4=FastNVS, Longo=Calib");
        ESP_LOGI(TAG, "UART0 diag (em IDLE/FAULT): 'e'=sensores/encoders/GPIOs | 'm'=teste motores | 'c'=calib longa 2880mm/N20 | 'k'=calib IR APDS-9960 | 'r'=iniciar corrida | 'z'=reset calib_v3 | 'p'=pausa tela | '?'=ajuda");
    }
}
