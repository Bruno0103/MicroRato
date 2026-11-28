/**
 * @file motion_ctrl.c
 * @brief Implementação da malha de controle unificada (1 kHz) em C17 sobre ESP-IDF v6.1.0.
 */

#include "motion_ctrl.h"

#include <math.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "drv_drv8833.h"
#include "imu_auto_calib.h"
#include "ml_adaptive.h"
#include "robot_params.h"
#include "state_estimator.h"
#include "topic_bus.h"

static const char *TAG = "mm_motion_ctrl";

/* ============================================================================
 * Constantes da Malha de Controle (1 kHz) e Filtros
 * ========================================================================== */

#define MC_PI_F                     3.14159265f
#define MC_TASK_STACK_WORDS         5120U
#define MC_TASK_PRIO                10U
#define MC_TASK_CORE                1

/* Coeficiente IIR de 1a ordem para passa-baixa a 40 Hz com dt = 0,001 s:
 * alpha = (2*pi*40*0.001) / (1 + 2*pi*40*0.001) = 0,200852 */
#define MC_LPF_40HZ_ALPHA           0.200852f
#define MC_ANTI_WINDUP_KB           12.0f
#define MC_INTEGRAL_MAX_U           0.60f

/* Travas de segurança frontal (distância face do sensor -> parede, mm) para L_FRONT=68,0 mm */
#define MC_FRONT_HARD_STOP_MM           8.5f
#define MC_FRONT_LOCK_ENGAGE_MM         58.0f
#define MC_FRONT_GOAL_TARGET_MM         (0.5f * MAZE_FREE_GAP_NOMINAL_MM - SENSOR_IR_L_FRONT_MM + ROBOT_ENVELOPE_OFFSET_X_MM)

/* Pré-recuo automático antes de pivô quando a face frontal está muito próxima da parede */
#define MC_PIVOT_FRONT_CLEAR_ENGAGE_MM  18.0f
#define MC_PIVOT_FRONT_CLEAR_TARGET_MM  24.0f
#define MC_PIVOT_PREBACK_MAX_MM         20.0f

#define MC_PIVOT_TOL_RAD            0.025f
#define MC_PIVOT_TIMEOUT_US         2500000LL
#define MC_GOAL_STOP_VEL_MM_S       18.0f
#define MC_GOAL_STOP_OMEGA_RAD_S    0.25f

/* ============================================================================
 * Estado Estático em BSS (Zero Structs Grandes na Stack)
 * ========================================================================== */

typedef struct {
    bool active;
    motion_segment_t seg;

    /* Âncoras cinemáticas no início do segmento */
    float start_theta_rad;
    float delta_theta_rad;
    float line_ux;
    float line_uy;
    float s_progress_mm;
    int64_t seg_start_us;

    /* Continuidade de velocidade / aceleração entre segmentos */
    float v_ref_mm_s;
    float a_ref_mm_s2;

    /* Integradores PID e derivadas filtradas (somente sobre medição!) */
    float int_v;
    float int_w;
    float prev_v_meas;
    float prev_w_meas;
    float dv_meas_lpf;
    float dw_meas_lpf;
    float prev_e_lat;
    float de_lat_lpf;
    float prev_v_ref_l;
    float prev_v_ref_r;
    float a_ref_l_lpf;
    float a_ref_r_lpf;

    /* Supervisão de stall, atualização RLS 100 Hz, pré-recuo pré-pivô e sequência */
    uint32_t stall_ms;
    bool stall_latched;
    bool goal_hold_brake;
    float pivot_preback_mm;
    bool pivot_prebacking;
    uint32_t rls_div_cnt;
    uint32_t seg_seq_done;
    bool abort_req;
    bool clear_stall_req;
    bool motors_enabled;
} motion_ctrl_ctx_t;

static motion_ctrl_ctx_t s_mc;
static portMUX_TYPE s_mc_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_initialized = false;
static TaskHandle_t s_task_handle = NULL;

/* ============================================================================
 * Helpers Matemáticos e de Inicialização de Segmentos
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

static inline float prv_wrap_pi(float a)
{
    while (a > MC_PI_F) {
        a -= 2.0f * MC_PI_F;
    }
    while (a < -MC_PI_F) {
        a += 2.0f * MC_PI_F;
    }
    return a;
}

/**
 * @brief Limitador preditivo de corrente de armadura para proteção da ponte-H DRV8833.
 * @note  Modela a força contra-eletromotriz real `V_emf = K_e * v_roda` e limita a tensão
 *        aplicada em 2S cheia (`BATTERY_MAX_V = 8,4 V`) de forma que
 *        `|V_app - V_emf| / R_a <= DRV8833_MAX_SAFE_CURRENT_A` (1,45 A < 2,0 A OCP).
 */
static inline float prv_clamp_current_u(float u_raw, float v_wheel_mm_s)
{
    const float v_emf = MOTOR_KE_V_PER_MM_S * v_wheel_mm_s;
    const float dv_i = DRV8833_MAX_SAFE_CURRENT_A * MOTOR_RA_OHM;
    const float u_hi = fminf(MOTOR_PWM_MAX_DUTY, (v_emf + dv_i) / BATTERY_MAX_V);
    const float u_lo = fmaxf(-MOTOR_PWM_MAX_DUTY, (v_emf - dv_i) / BATTERY_MAX_V);
    return prv_clampf(u_raw, u_lo, u_hi);
}

static inline bool prv_is_arc_seg(const motion_segment_t *seg)
{
    if ((seg->type == SEG_ARC_90) || (seg->type == SEG_ARC_180)) {
        return true;
    }
    if (((seg->type == SEG_DIAG_45) || (seg->type == SEG_DIAG_135)) && (seg->radius_mm > 1.0f)) {
        return true;
    }
    return false;
}

static void prv_reset_pid_state(void)
{
    s_mc.int_v = 0.0f;
    s_mc.int_w = 0.0f;
    s_mc.dv_meas_lpf = 0.0f;
    s_mc.dw_meas_lpf = 0.0f;
    s_mc.prev_e_lat = 0.0f;
    s_mc.de_lat_lpf = 0.0f;
    s_mc.prev_v_ref_l = 0.0f;
    s_mc.prev_v_ref_r = 0.0f;
    s_mc.a_ref_l_lpf = 0.0f;
    s_mc.a_ref_r_lpf = 0.0f;
    s_mc.stall_ms = 0U;
}

static void prv_disengage_motors(bool keep_brake)
{
    if (keep_brake) {
        (void)drv_drv8833_brake_all();
    } else if (s_mc.motors_enabled) {
        (void)drv_drv8833_brake_all();
        (void)drv_drv8833_enable(false);
        s_mc.motors_enabled = false;
    }
}

/**
 * @brief Prepara âncoras geométricas ao ativar um novo `motion_segment_t`.
 * @param chained `true` quando concatenado imediatamente após outro segmento sem parada.
 */
static void prv_setup_segment(const motion_segment_t *seg, const msg_robot_pose_t *pose, bool chained)
{
    /* Quando encadeado, start_theta herda a orientação alvo do segmento anterior */
    float base_theta;
    if (chained) {
        base_theta = prv_wrap_pi(s_mc.start_theta_rad + s_mc.delta_theta_rad);
    } else {
        base_theta = pose->theta_rad;
        s_mc.v_ref_mm_s = fabsf(pose->v_mm_s);
    }

    s_mc.seg = *seg;
    s_mc.active = true;
    s_mc.goal_hold_brake = false;
    s_mc.pivot_preback_mm = 0.0f;
    s_mc.pivot_prebacking = false;
    s_mc.s_progress_mm = 0.0f;
    s_mc.seg_start_us = esp_timer_get_time();

    s_mc.start_theta_rad = base_theta;

    const float dx = seg->end_x_mm - seg->start_x_mm;
    const float dy = seg->end_y_mm - seg->start_y_mm;
    const float chord = hypotf(dx, dy);

    if (seg->type == SEG_ARC_180) {
        /* Resolve ambiguidade +/-pi do arco de 180 deg usando produto vetorial até (end) */
        float cross = cosf(base_theta) * dy - sinf(base_theta) * dx;
        if (fabsf(cross) > 1.0f) {
            s_mc.delta_theta_rad = (cross >= 0.0f) ? MC_PI_F : -MC_PI_F;
        } else {
            s_mc.delta_theta_rad = prv_wrap_pi(seg->target_heading_rad - base_theta);
        }
    } else {
        s_mc.delta_theta_rad = prv_wrap_pi(seg->target_heading_rad - base_theta);
    }

    if ((seg->type == SEG_STRAIGHT) || (seg->type == SEG_DIAG_45) ||
        (seg->type == SEG_DIAG_135) || (seg->type == SEG_STOP_GOAL)) {
        if (chord > 2.0f) {
            s_mc.line_ux = dx / chord;
            s_mc.line_uy = dy / chord;
        } else {
            s_mc.line_ux = cosf(seg->target_heading_rad);
            s_mc.line_uy = sinf(seg->target_heading_rad);
        }
    } else if (seg->type == SEG_RECOVERY_BACK) {
        s_mc.line_ux = cosf(pose->theta_rad);
        s_mc.line_uy = sinf(pose->theta_rad);
    } else {
        s_mc.line_ux = cosf(base_theta);
        s_mc.line_uy = sinf(base_theta);
    }
}

/**
 * @brief Calcula distância de progresso `s`, curvatura `kappa`, referência angular e
 *        critério de término no domínio espacial `s` (sem dependência de tempo).
 */
static void prv_eval_segment_kinematics(const msg_robot_pose_t *pose,
                                        float dt,
                                        float *out_s,
                                        float *out_len,
                                        float *out_kappa,
                                        float *out_theta_ref,
                                        float *out_e_ct_mm,
                                        bool *out_finished)
{
    const motion_segment_t *seg = &s_mc.seg;
    *out_kappa = 0.0f;
    *out_e_ct_mm = 0.0f;
    *out_finished = false;

    if (seg->type == SEG_PIVOT) {
        *out_s = 0.0f;
        *out_len = 0.0f;
        *out_theta_ref = seg->target_heading_rad;
        float e_th = prv_wrap_pi(seg->target_heading_rad - pose->theta_rad);
        if (!s_mc.pivot_prebacking && (fabsf(e_th) <= MC_PIVOT_TOL_RAD) && (fabsf(pose->omega_rad_s) < 0.25f)) {
            *out_finished = true;
        }
        return;
    }

    if (seg->length_mm <= 1.0f) {
        *out_s = 0.0f;
        *out_len = 0.0f;
        *out_theta_ref = seg->target_heading_rad;
        if (seg->stop_at_end || (seg->type == SEG_STOP_GOAL)) {
            if ((fabsf(pose->v_mm_s) <= MC_GOAL_STOP_VEL_MM_S) &&
                (fabsf(pose->omega_rad_s) <= MC_GOAL_STOP_OMEGA_RAD_S)) {
                *out_finished = true;
            } else {
                s_mc.goal_hold_brake = true;
            }
        } else {
            *out_finished = true;
        }
        return;
    }

    const float L = seg->length_mm;
    *out_len = L;

    if (seg->type == SEG_RECOVERY_BACK) {
        s_mc.s_progress_mm += fabsf(fminf(pose->v_mm_s, 0.0f)) * dt;
        *out_s = prv_clampf(s_mc.s_progress_mm, 0.0f, L);
        *out_theta_ref = s_mc.start_theta_rad;
        if (*out_s >= (L - 1.0f)) {
            *out_finished = true;
        }
        return;
    }

    if (prv_is_arc_seg(seg)) {
        s_mc.s_progress_mm += fabsf(pose->v_mm_s) * dt;
        const float s = prv_clampf(s_mc.s_progress_mm, 0.0f, L);
        *out_s = s;

        /* Perfil simétrico clotoide - arco circular - clotoide */
        const float sc = prv_clampf(seg->clothoid_mm, 0.0f, 0.45f * L);
        const float denom_l = fmaxf(L - sc, 1.0f);
        const float k_max = s_mc.delta_theta_rad / denom_l;

        float kappa_s = k_max;
        float theta_s = s_mc.start_theta_rad;

        if ((sc > 0.5f) && (s < sc)) {
            kappa_s = k_max * (s / sc);
            theta_s += 0.5f * k_max * (s * s) / sc;
        } else if ((sc > 0.5f) && (s > (L - sc))) {
            float u = L - s;
            kappa_s = k_max * (u / sc);
            theta_s += s_mc.delta_theta_rad - 0.5f * k_max * (u * u) / sc;
        } else {
            kappa_s = k_max;
            theta_s += k_max * (s - 0.5f * sc);
        }

        *out_kappa = kappa_s;
        *out_theta_ref = prv_wrap_pi(theta_s);

        float rem_th = fabsf(prv_wrap_pi(seg->target_heading_rad - pose->theta_rad));
        if ((s >= (L - 1.0f)) || ((s >= 0.85f * L) && (rem_th < 0.035f))) {
            *out_finished = true;
        }
        return;
    }

    /* Retas ortogonais, diagonais 45/135 e parada final na meta */
    const float rx = pose->x_mm - seg->start_x_mm;
    const float ry = pose->y_mm - seg->start_y_mm;
    const float chord = hypotf(seg->end_x_mm - seg->start_x_mm, seg->end_y_mm - seg->start_y_mm);

    float s_proj = 0.0f;
    if (chord > 5.0f) {
        s_proj = rx * s_mc.line_ux + ry * s_mc.line_uy;
        *out_e_ct_mm = (-s_mc.line_uy * rx) + (s_mc.line_ux * ry);
    } else {
        s_mc.s_progress_mm += fmaxf(pose->v_mm_s, 0.0f) * dt;
        s_proj = s_mc.s_progress_mm;
    }

    const float s = prv_clampf(s_proj, 0.0f, L);
    *out_s = s;
    *out_theta_ref = seg->target_heading_rad;

    const float d_rem = L - s;
    if (seg->stop_at_end || (seg->type == SEG_STOP_GOAL)) {
        if ((d_rem <= 2.5f) &&
            (fabsf(pose->v_mm_s) <= MC_GOAL_STOP_VEL_MM_S) &&
            (fabsf(pose->omega_rad_s) <= MC_GOAL_STOP_OMEGA_RAD_S)) {
            *out_finished = true;
        } else if (d_rem <= 0.5f) {
            /* Atingiu distância limite; entra em retenção de freio até v -> 0 */
            s_mc.goal_hold_brake = true;
        }
    } else if (d_rem <= 1.0f) {
        *out_finished = true;
    }
}

/* ============================================================================
 * Tarefa Principal `task_motion_ctrl` (Core 1, Prio 10, 1 kHz)
 * ========================================================================== */

static void task_motion_ctrl(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(TASK_CTRL_PERIOD_MS);
    const float dt = CTRL_LOOP_DT_S;

    msg_robot_pose_t pose = {0};
    msg_odom_raw_t odom = {0};
    msg_ir_dist_t ir = {0};
    msg_system_state_t sys_state = {0};
    state_est_spatial_metrics_t sp_metrics = {0};
    calib_blob_t calib;

    while (true) {
        (void)xTaskDelayUntil(&last_wake, period_ticks);

        /* 1. Verifica requisições assíncronas de abort / limpeza de stall */
        bool do_abort = false;
        bool do_clear_stall = false;
        portENTER_CRITICAL(&s_mc_mux);
        do_abort = s_mc.abort_req;
        s_mc.abort_req = false;
        do_clear_stall = s_mc.clear_stall_req;
        s_mc.clear_stall_req = false;
        portEXIT_CRITICAL(&s_mc_mux);

        if (do_clear_stall) {
            s_mc.stall_latched = false;
            s_mc.stall_ms = 0U;
        }

        if (do_abort) {
            s_mc.active = false;
            s_mc.goal_hold_brake = false;
            prv_reset_pid_state();
            (void)topic_bus_reset_trajectory_cmd();
            prv_disengage_motors(false);
        }

        /* 2. Respeita estado global do supervisor (especialmente CALIBRATING e FAULT) */
        bool sys_valid = (topic_bus_peek_system_state(&sys_state) == ESP_OK);
        if (sys_valid) {
            if (sys_state.state == STATE_CALIBRATING) {
                /* Cede posse exclusiva do drv_drv8833 para imu_auto_calib_run() */
                s_mc.active = false;
                s_mc.motors_enabled = false;
                prv_reset_pid_state();
                continue;
            }
            if ((sys_state.state == STATE_FAULT) ||
                (sys_state.state == STATE_IDLE) ||
                (sys_state.state == STATE_ARMED_EXPLORE) ||
                (sys_state.state == STATE_COUNTDOWN) ||
                (sys_state.state == STATE_READY_FAST_RUN)) {
                if (s_mc.active || s_mc.motors_enabled) {
                    s_mc.active = false;
                    s_mc.goal_hold_brake = false;
                    prv_reset_pid_state();
                    prv_disengage_motors(false);
                }
                if (sys_state.state == STATE_FAULT) {
                    (void)topic_bus_reset_trajectory_cmd();
                }

                float kv_l = RLS_KV_INIT, kv_r = RLS_KV_INIT;
                ml_adaptive_get_rls_kv(&kv_l, &kv_r);
                const msg_motor_telem_t telem_idle = {
                    .timestamp_us = esp_timer_get_time(),
                    .u_left = 0.0f,
                    .u_right = 0.0f,
                    .rls_kv_left = kv_l,
                    .rls_kv_right = kv_r,
                    .slip_detected = false,
                    .stall_detected = s_mc.stall_latched,
                    .seg_seq_done = s_mc.seg_seq_done,
                    .seg_active = 0U,
                    .battery_v = BATTERY_NOMINAL_V,
                };
                (void)topic_bus_pub_motor_telem(&telem_idle);
                continue;
            }
        }

        /* 3. Coleta feedback de pose, odometria, IR, calibração e métricas espaciais */
        (void)topic_bus_peek_robot_pose(&pose);
        (void)topic_bus_peek_odom_raw(&odom);
        (void)topic_bus_peek_ir_dist(&ir);
        (void)state_estimator_get_spatial_metrics(&sp_metrics);
        (void)imu_auto_calib_get_active(&calib);

        const int64_t now_us = esp_timer_get_time();

        /* 4. Consome próximo segmento se ocioso (e sem stall travado) */
        if (!s_mc.active && !s_mc.stall_latched) {
            motion_segment_t next_seg;
            if (topic_bus_recv_trajectory_cmd(&next_seg, 0) == ESP_OK) {
                prv_setup_segment(&next_seg, &pose, false);
            }
        }

        /* Se parado em meta (`STATE_GOAL_STOPPED`), mantém freio Slow Decay absoluto */
        if (!s_mc.active) {
            bool hold_goal_brake = sys_valid && (sys_state.state == STATE_GOAL_STOPPED);
            prv_disengage_motors(hold_goal_brake);

            float kv_l = RLS_KV_INIT, kv_r = RLS_KV_INIT;
            ml_adaptive_get_rls_kv(&kv_l, &kv_r);
            const msg_motor_telem_t telem_wait = {
                .timestamp_us = now_us,
                .u_left = 0.0f,
                .u_right = 0.0f,
                .rls_kv_left = kv_l,
                .rls_kv_right = kv_r,
                .slip_detected = sp_metrics.slip_detected,
                .stall_detected = s_mc.stall_latched,
                .seg_seq_done = s_mc.seg_seq_done,
                .seg_active = 0U,
                .battery_v = BATTERY_NOMINAL_V,
            };
            (void)topic_bus_pub_motor_telem(&telem_wait);
            continue;
        }

        /* 5. Avalia cinemática no domínio espacial `s` e verifica conclusão do segmento */
        float s_cur = 0.0f, seg_len = 1.0f, kappa = 0.0f, theta_ref = pose.theta_rad, e_ct = 0.0f;
        bool seg_done = false;
        prv_eval_segment_kinematics(&pose, dt, &s_cur, &seg_len, &kappa, &theta_ref, &e_ct, &seg_done);

        /* Timeout específico de proteção no pivô */
        if ((s_mc.seg.type == SEG_PIVOT) && ((now_us - s_mc.seg_start_us) > MC_PIVOT_TIMEOUT_US)) {
            ESP_LOGW(TAG, "Timeout no segmento PIVOT seq=%u", (unsigned)s_mc.seg.seq_id);
            seg_done = true;
        }

        if (seg_done) {
            s_mc.seg_seq_done = s_mc.seg.seq_id;
            const bool want_stop = s_mc.seg.stop_at_end || (s_mc.seg.type == SEG_STOP_GOAL);

            if (!want_stop) {
                motion_segment_t chained_seg;
                if (topic_bus_recv_trajectory_cmd(&chained_seg, 0) == ESP_OK) {
                    /* Transição contínua sem zerar integradores nem parar o robô */
                    prv_setup_segment(&chained_seg, &pose, true);
                    prv_eval_segment_kinematics(&pose, dt, &s_cur, &seg_len, &kappa, &theta_ref, &e_ct, &seg_done);
                } else {
                    s_mc.active = false;
                    s_mc.goal_hold_brake = false;
                    s_mc.v_ref_mm_s = 0.0f;
                    prv_reset_pid_state();
                    prv_disengage_motors(false);
                    float kv_l = RLS_KV_INIT, kv_r = RLS_KV_INIT;
                    ml_adaptive_get_rls_kv(&kv_l, &kv_r);
                    const msg_motor_telem_t telem_empty = {
                        .timestamp_us = now_us,
                        .u_left = 0.0f,
                        .u_right = 0.0f,
                        .rls_kv_left = kv_l,
                        .rls_kv_right = kv_r,
                        .slip_detected = sp_metrics.slip_detected,
                        .stall_detected = s_mc.stall_latched,
                        .seg_seq_done = s_mc.seg_seq_done,
                        .seg_active = 0U,
                        .battery_v = BATTERY_NOMINAL_V,
                    };
                    (void)topic_bus_pub_motor_telem(&telem_empty);
                    continue;
                }
            } else {
                /* Parada absoluta garantida com Slow Decay Brake (Regra 6.3 X TUR) */
                s_mc.active = false;
                s_mc.v_ref_mm_s = 0.0f;
                prv_reset_pid_state();
                (void)drv_drv8833_brake_all();
                if (s_mc.seg.type != SEG_STOP_GOAL) {
                    prv_disengage_motors(false);
                }

                float kv_l = RLS_KV_INIT, kv_r = RLS_KV_INIT;
                ml_adaptive_get_rls_kv(&kv_l, &kv_r);
                const msg_motor_telem_t telem_done = {
                    .timestamp_us = now_us,
                    .u_left = 0.0f,
                    .u_right = 0.0f,
                    .rls_kv_left = kv_l,
                    .rls_kv_right = kv_r,
                    .slip_detected = sp_metrics.slip_detected,
                    .stall_detected = s_mc.stall_latched,
                    .seg_seq_done = s_mc.seg_seq_done,
                    .seg_active = 0U,
                    .battery_v = BATTERY_NOMINAL_V,
                };
                (void)topic_bus_pub_motor_telem(&telem_done);
                continue;
            }
        }

        /* Retenção terminal em freio Slow Decay quando alcançou posição da meta e v está caindo */
        if (s_mc.goal_hold_brake) {
            if (!s_mc.motors_enabled) {
                (void)drv_drv8833_enable(true);
                s_mc.motors_enabled = true;
            }
            (void)drv_drv8833_brake_all();

            float kv_l = RLS_KV_INIT, kv_r = RLS_KV_INIT;
            ml_adaptive_get_rls_kv(&kv_l, &kv_r);
            const msg_motor_telem_t telem_brk = {
                .timestamp_us = now_us,
                .u_left = 0.0f,
                .u_right = 0.0f,
                .rls_kv_left = kv_l,
                .rls_kv_right = kv_r,
                .slip_detected = sp_metrics.slip_detected,
                .stall_detected = s_mc.stall_latched,
                .seg_seq_done = s_mc.seg_seq_done,
                .seg_active = s_mc.seg.seq_id,
                .battery_v = BATTERY_NOMINAL_V,
            };
            (void)topic_bus_pub_motor_telem(&telem_brk);
            continue;
        }

        /* 6. Gerador de velocidade v_target(s) trapezoidal / S-curve + trava frontal IR */
        float v_target = 0.0f;
        const bool is_fast = sys_valid && (sys_state.profile == PROFILE_FAST_RUN);
        const float v_prof_max = is_fast ? FAST_V_MAX_MM_S : EXPLORE_V_MAX_MM_S;
        const float omega_prof_max = is_fast ? FAST_OMEGA_MAX_RAD_S : EXPLORE_OMEGA_MAX_RAD_S;
        const float alpha_prof_max = is_fast ? FAST_ALPHA_MAX_RAD_S2 : EXPLORE_ALPHA_MAX_RAD_S2;
        const float j_max = is_fast ? FAST_JERK_MAX_MM_S3 : 18000.0f;

        if (s_mc.seg.type == SEG_PIVOT) {
            /* Pré-recuo de segurança antes do pivô caso L_FRONT=68 mm esteja muito próximo da parede */
            float ir_scales_piv[3] = {1.0f, 1.0f, 1.0f};
            ml_adaptive_get_ir_scales(ir_scales_piv);
            const float d_front_face = ir.front.valid ? (ir.front.dist_mm * ir_scales_piv[IR_CH_FRONT]) : 999.0f;

            if (ir.front.valid &&
                (d_front_face < MC_PIVOT_FRONT_CLEAR_ENGAGE_MM) &&
                (s_mc.pivot_preback_mm < MC_PIVOT_PREBACK_MAX_MM)) {
                s_mc.pivot_prebacking = true;
            } else if (s_mc.pivot_prebacking &&
                       (!ir.front.valid ||
                        (d_front_face >= MC_PIVOT_FRONT_CLEAR_TARGET_MM) ||
                        (s_mc.pivot_preback_mm >= MC_PIVOT_PREBACK_MAX_MM))) {
                s_mc.pivot_prebacking = false;
            }

            if (s_mc.pivot_prebacking) {
                v_target = -80.0f;
                s_mc.v_ref_mm_s = 80.0f;
                s_mc.pivot_preback_mm += fabsf(fminf(pose.v_mm_s, 0.0f)) * dt;
            } else {
                v_target = 0.0f;
                s_mc.v_ref_mm_s = 0.0f;
            }
        } else {
            const float d_rem = fmaxf(seg_len - s_cur, 0.0f);
            const float a_acc = fmaxf(s_mc.seg.a_acc_mm_s2, 500.0f);
            const float a_dec = fmaxf(s_mc.seg.a_dec_mm_s2, 500.0f);
            const float v_ent = fabsf(s_mc.seg.v_entry_mm_s);
            const float v_ex = (s_mc.seg.stop_at_end || (s_mc.seg.type == SEG_STOP_GOAL))
                             ? 0.0f : fabsf(s_mc.seg.v_exit_mm_s);
            const float v_max_seg = fmaxf(fabsf(s_mc.seg.v_max_mm_s), 50.0f);

            const float v_acc = sqrtf(fmaxf(v_ent * v_ent + 2.0f * a_acc * (s_cur + 2.0f), 45.0f * 45.0f));
            const float v_brk = sqrtf(fmaxf(v_ex * v_ex + 2.0f * a_dec * d_rem, 0.0f));
            float v_des = fminf(v_max_seg, fminf(v_acc, v_brk));

            /* Trava de segurança frontal por IR_CH_FRONT durante deslocamento para frente */
            if ((s_mc.seg.type != SEG_RECOVERY_BACK) && ir.front.valid) {
                float ir_scales[3] = {1.0f, 1.0f, 1.0f};
                ml_adaptive_get_ir_scales(ir_scales);
                const float d_front_face = ir.front.dist_mm * ir_scales[IR_CH_FRONT];

                if (d_front_face <= MC_FRONT_HARD_STOP_MM) {
                    v_des = 0.0f;
                } else if (d_front_face < FRONT_STOP_DIST_MM) {
                    float v_safe = KP_FRONT_DIST_INIT * (d_front_face - MC_FRONT_HARD_STOP_MM) * 4.0f;
                    v_des = fminf(v_des, fmaxf(v_safe, 0.0f));
                } else if (s_mc.seg.use_walls &&
                           (s_mc.seg.stop_at_end || (s_mc.seg.type == SEG_STOP_GOAL)) &&
                           (d_front_face < MC_FRONT_LOCK_ENGAGE_MM)) {
                    float v_goal_ir = KP_FRONT_DIST_INIT * (d_front_face - MC_FRONT_GOAL_TARGET_MM) * 3.0f;
                    v_des = fminf(v_des, fmaxf(v_goal_ir, 0.0f));
                }
            }

            /* Slew S-curve na aceleração; resposta imediata limitada por a_dec na frenagem */
            if (v_des >= s_mc.v_ref_mm_s) {
                float a_next = fminf(a_acc, s_mc.a_ref_mm_s2 + j_max * dt);
                s_mc.a_ref_mm_s2 = a_next;
                s_mc.v_ref_mm_s = fminf(v_des, s_mc.v_ref_mm_s + a_next * dt);
            } else {
                s_mc.a_ref_mm_s2 = -a_dec;
                s_mc.v_ref_mm_s = fmaxf(v_des, s_mc.v_ref_mm_s - a_dec * dt);
            }

            v_target = (s_mc.seg.type == SEG_RECOVERY_BACK) ? -s_mc.v_ref_mm_s : s_mc.v_ref_mm_s;
        }

        /* 7. Centralização por paredes (2/1/0 paredes, tolerante a +-30 mm) + Fuzzy-PID */
        float e_lat = 0.0f;
        float ir_scales[3] = {1.0f, 1.0f, 1.0f};
        ml_adaptive_get_ir_scales(ir_scales);

        const float d_left = sp_metrics.d_perp_left_mm * ir_scales[IR_CH_LEFT];
        const float d_right = sp_metrics.d_perp_right_mm * ir_scales[IR_CH_RIGHT];
        const float psi = prv_wrap_pi(theta_ref - pose.theta_rad);

        if (s_mc.seg.use_walls &&
            ((s_mc.seg.type == SEG_STRAIGHT) || (s_mc.seg.type == SEG_STOP_GOAL)) &&
            (fabsf(psi) < 0.35f)) {
            const float half_nom = 0.5f * MAZE_FREE_GAP_NOMINAL_MM;
            if (sp_metrics.left_wall_present && sp_metrics.right_wall_present) {
                /* Centraliza no meio do vão livre real (independente de variações +-30 mm) */
                e_lat = prv_clampf(0.5f * (d_right - d_left), -MAZE_CONSTRUCT_TOL_MM, MAZE_CONSTRUCT_TOL_MM);
            } else if (sp_metrics.left_wall_present) {
                e_lat = prv_clampf(half_nom - d_left, -MAZE_CONSTRUCT_TOL_MM, MAZE_CONSTRUCT_TOL_MM);
            } else if (sp_metrics.right_wall_present) {
                e_lat = prv_clampf(d_right - half_nom, -MAZE_CONSTRUCT_TOL_MM, MAZE_CONSTRUCT_TOL_MM);
            }
        }

        float de_lat_raw = (e_lat - s_mc.prev_e_lat) / dt;
        s_mc.prev_e_lat = e_lat;
        s_mc.de_lat_lpf += MC_LPF_40HZ_ALPHA * (de_lat_raw - s_mc.de_lat_lpf);

        ml_fuzzy_gains_t fuzzy = {1.0f, 1.0f, 1.0f};
        ml_fuzzy_pid_compute(fabsf(e_lat), fabsf(s_mc.de_lat_lpf),
                             fabsf(pose.v_mm_s), v_prof_max, fabsf(kappa), &fuzzy);

        /* 8. Malha externa de orientação e velocidade angular de referência */
        float omega_ref = 0.0f;
        if (s_mc.seg.type == SEG_PIVOT) {
            if (s_mc.pivot_prebacking) {
                omega_ref = 0.0f;
            } else {
                float e_th = prv_wrap_pi(s_mc.seg.target_heading_rad - pose.theta_rad);
                float w_mag = fminf(omega_prof_max, sqrtf(2.0f * alpha_prof_max * fabsf(e_th)));
                if (fabsf(e_th) < 0.020f) {
                    w_mag = 0.0f;
                }
                float w_trapez = (e_th >= 0.0f) ? w_mag : -w_mag;
                omega_ref = prv_clampf(0.5f * w_trapez + (KP_HEADING_INIT * 0.8f) * e_th,
                                       -omega_prof_max, omega_prof_max);
            }
        } else {
            const float omega_ff = v_target * kappa;
            const float omega_wall = prv_clampf(
                -(KP_WALL_ALIGN_INIT * fuzzy.gamma_p * e_lat + KD_WALL_ALIGN_INIT * fuzzy.gamma_d * s_mc.de_lat_lpf),
                -WALL_ALIGN_MAX_OMEGA_RAD_S, WALL_ALIGN_MAX_OMEGA_RAD_S);

            /* Correção suave cross-track quando não há paredes guiando (ex.: diagonais retas / sala 2x2) */
            float theta_ct = 0.0f;
            if (!sp_metrics.left_wall_present && !sp_metrics.right_wall_present &&
                !prv_is_arc_seg(&s_mc.seg) &&
                (s_mc.seg.type != SEG_RECOVERY_BACK)) {
                theta_ct = prv_clampf(atan2f(-0.8f * e_ct, fmaxf(fabsf(v_target), 180.0f)), -0.20f, 0.20f);
            }

            const float e_th = prv_wrap_pi((theta_ref + theta_ct) - pose.theta_rad);
            omega_ref = omega_ff
                      + (KP_HEADING_INIT * fuzzy.gamma_p) * e_th
                      - (KD_HEADING_INIT * fuzzy.gamma_d) * (pose.omega_rad_s - omega_ff)
                      + omega_wall;
            omega_ref = prv_clampf(omega_ref, -omega_prof_max, omega_prof_max);
        }

        /* 9. PID Cascata (derivada na medição com LPF 40 Hz + anti-windup) + RLS FF */
        const float dv_raw = (pose.v_mm_s - s_mc.prev_v_meas) / dt;
        const float dw_raw = (pose.omega_rad_s - s_mc.prev_w_meas) / dt;
        s_mc.prev_v_meas = pose.v_mm_s;
        s_mc.prev_w_meas = pose.omega_rad_s;
        s_mc.dv_meas_lpf += MC_LPF_40HZ_ALPHA * (dv_raw - s_mc.dv_meas_lpf);
        s_mc.dw_meas_lpf += MC_LPF_40HZ_ALPHA * (dw_raw - s_mc.dw_meas_lpf);

        const float e_v = v_target - pose.v_mm_s;
        const float e_w = omega_ref - pose.omega_rad_s;

        const float u_lin_unsat = (KP_VEL_LIN_INIT * fuzzy.gamma_p) * e_v
                                + s_mc.int_v
                                - (KD_VEL_LIN_INIT * fuzzy.gamma_d) * s_mc.dv_meas_lpf;
        const float u_ang_unsat = (KP_OMEGA_INIT * fuzzy.gamma_p) * e_w
                                + s_mc.int_w
                                - (KD_OMEGA_INIT * fuzzy.gamma_d) * s_mc.dw_meas_lpf;

        /* Feedforward RLS independente por roda */
        const float half_track = 0.5f * fmaxf(calib.track_width_mm, 20.0f);
        const float v_ref_l = v_target - half_track * omega_ref;
        const float v_ref_r = v_target + half_track * omega_ref;
        s_mc.a_ref_l_lpf += MC_LPF_40HZ_ALPHA * (((v_ref_l - s_mc.prev_v_ref_l) / dt) - s_mc.a_ref_l_lpf);
        s_mc.a_ref_r_lpf += MC_LPF_40HZ_ALPHA * (((v_ref_r - s_mc.prev_v_ref_r) / dt) - s_mc.a_ref_r_lpf);
        s_mc.prev_v_ref_l = v_ref_l;
        s_mc.prev_v_ref_r = v_ref_r;

        const float u_ff_l = ml_rls_predict_ff(ML_MOTOR_LEFT, v_ref_l, s_mc.a_ref_l_lpf);
        const float u_ff_r = ml_rls_predict_ff(ML_MOTOR_RIGHT, v_ref_r, s_mc.a_ref_r_lpf);

        float u_l_raw = u_ff_l + u_lin_unsat - u_ang_unsat;
        float u_r_raw = u_ff_r + u_lin_unsat + u_ang_unsat;

        /* Prioriza autoridade de esterçamento em caso de saturação diferencial */
        const float max_mag = fmaxf(fabsf(u_l_raw), fabsf(u_r_raw));
        if (max_mag > MOTOR_PWM_MAX_DUTY) {
            float excess = max_mag - MOTOR_PWM_MAX_DUTY;
            float u_common = 0.5f * (u_l_raw + u_r_raw);
            if (u_common > 0.0f) {
                float shift = fminf(excess, u_common);
                u_l_raw -= shift;
                u_r_raw -= shift;
            } else if (u_common < 0.0f) {
                float shift = fminf(excess, -u_common);
                u_l_raw += shift;
                u_r_raw += shift;
            }
        }

        /* Saturação física conjunta com limitador preditivo de corrente EMF no DRV8833 (<= 1,45 A) */
        const float u_l_sat = prv_clamp_current_u(u_l_raw, odom.vel_left_mm_s);
        const float u_r_sat = prv_clamp_current_u(u_r_raw, odom.vel_right_mm_s);

        /* Anti-windup por back-calculation nos dois integradores */
        const float u_lin_sat = 0.5f * (u_l_sat + u_r_sat) - 0.5f * (u_ff_l + u_ff_r);
        const float u_ang_sat = 0.5f * (u_r_sat - u_l_sat) - 0.5f * (u_ff_r - u_ff_l);
        s_mc.int_v = prv_clampf(
            s_mc.int_v + ((KI_VEL_LIN_INIT * fuzzy.gamma_i) * e_v + MC_ANTI_WINDUP_KB * (u_lin_sat - u_lin_unsat)) * dt,
            -MC_INTEGRAL_MAX_U, MC_INTEGRAL_MAX_U);
        s_mc.int_w = prv_clampf(
            s_mc.int_w + ((KI_OMEGA_INIT * fuzzy.gamma_i) * e_w + MC_ANTI_WINDUP_KB * (u_ang_sat - u_ang_unsat)) * dt,
            -MC_INTEGRAL_MAX_U, MC_INTEGRAL_MAX_U);

        /* 10. Detecção de stall (motor energizado sem giro das rodas) */
        const bool l_stalled = (fabsf(u_l_sat) >= STALL_PWM_MIN) && (fabsf(odom.vel_left_mm_s) <= STALL_VEL_MAX_MM_S);
        const bool r_stalled = (fabsf(u_r_sat) >= STALL_PWM_MIN) && (fabsf(odom.vel_right_mm_s) <= STALL_VEL_MAX_MM_S);
        if (l_stalled || r_stalled) {
            s_mc.stall_ms += TASK_CTRL_PERIOD_MS;
            if (s_mc.stall_ms >= STALL_TIMEOUT_MS) {
                s_mc.stall_latched = true;
                s_mc.active = false;
                prv_reset_pid_state();
                prv_disengage_motors(true);
                ESP_LOGE(TAG, "STALL detectado (u=[%.2f, %.2f], v=[%.1f, %.1f])!",
                         u_l_sat, u_r_sat, odom.vel_left_mm_s, odom.vel_right_mm_s);
            }
        } else {
            s_mc.stall_ms = 0U;
        }

        if (!s_mc.stall_latched) {
            if (!s_mc.motors_enabled) {
                (void)drv_drv8833_enable(true);
                s_mc.motors_enabled = true;
            }
            (void)drv_drv8833_set_motors(u_l_sat, u_r_sat);
        }

        /* 11. Atualização online do RLS, mu_floor e escala IR a 100 Hz */
        s_mc.rls_div_cnt++;
        if (s_mc.rls_div_cnt >= 10U) {
            s_mc.rls_div_cnt = 0U;
            ml_adaptive_update_100hz(
                odom.vel_left_mm_s, odom.vel_right_mm_s,
                u_l_sat, u_r_sat,
                pose.a_lat_m_s2, pose.omega_rad_s, calib.g_local,
                sp_metrics.slip_detected,
                sp_metrics.d_perp_left_mm, sp_metrics.left_wall_present,
                sp_metrics.d_perp_right_mm, sp_metrics.right_wall_present,
                psi, 0.010f
            );
        }

        /* 12. Publica telemetria dos motores e RLS em `TOPIC_MOTOR_TELEM` */
        float kv_l = RLS_KV_INIT, kv_r = RLS_KV_INIT;
        ml_adaptive_get_rls_kv(&kv_l, &kv_r);
        const msg_motor_telem_t telem = {
            .timestamp_us = now_us,
            .u_left = s_mc.stall_latched ? 0.0f : u_l_sat,
            .u_right = s_mc.stall_latched ? 0.0f : u_r_sat,
            .rls_kv_left = kv_l,
            .rls_kv_right = kv_r,
            .slip_detected = sp_metrics.slip_detected,
            .stall_detected = s_mc.stall_latched,
            .seg_seq_done = s_mc.seg_seq_done,
            .seg_active = s_mc.active ? s_mc.seg.seq_id : 0U,
            .battery_v = BATTERY_NOMINAL_V,
        };
        (void)topic_bus_pub_motor_telem(&telem);
    }
}

/* ============================================================================
 * APIs Públicas do Controlador de Movimento
 * ========================================================================== */

esp_err_t motion_ctrl_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }

    (void)topic_bus_init();
    (void)state_estimator_init();
    calib_blob_t calib;
    (void)imu_auto_calib_get_active(&calib);
    (void)ml_adaptive_init(calib.mu_floor);

    memset(&s_mc, 0, sizeof(s_mc));
    s_initialized = true;
    ESP_LOGI(TAG, "Controlador de movimento unificado inicializado");
    return ESP_OK;
}

esp_err_t motion_ctrl_start_task(void)
{
    if (!s_initialized) {
        esp_err_t err = motion_ctrl_init();
        if (err != ESP_OK) {
            return err;
        }
    }

    if (s_task_handle != NULL) {
        return ESP_OK;
    }

    BaseType_t ok = xTaskCreatePinnedToCore(
        task_motion_ctrl,
        "task_motion_ctrl",
        MC_TASK_STACK_WORDS,
        NULL,
        MC_TASK_PRIO,
        &s_task_handle,
        MC_TASK_CORE
    );
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "Falha ao criar task_motion_ctrl no Core %d", MC_TASK_CORE);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "task_motion_ctrl iniciada no Core %d (prio %u, %u Hz)",
             MC_TASK_CORE, (unsigned)MC_TASK_PRIO, (unsigned)CTRL_LOOP_HZ);
    return ESP_OK;
}

void motion_ctrl_abort(void)
{
    portENTER_CRITICAL(&s_mc_mux);
    s_mc.abort_req = true;
    portEXIT_CRITICAL(&s_mc_mux);

    (void)topic_bus_reset_trajectory_cmd();
    (void)drv_drv8833_brake_all();
    (void)drv_drv8833_enable(false);
}

void motion_ctrl_clear_stall(void)
{
    portENTER_CRITICAL(&s_mc_mux);
    s_mc.clear_stall_req = true;
    portEXIT_CRITICAL(&s_mc_mux);
}

bool motion_ctrl_is_idle(void)
{
    bool active = false;
    portENTER_CRITICAL(&s_mc_mux);
    active = s_mc.active;
    portEXIT_CRITICAL(&s_mc_mux);
    return (!active) && (topic_bus_trajectory_cmd_waiting() == 0U);
}

bool motion_ctrl_is_stall_detected(void)
{
    bool stall = false;
    portENTER_CRITICAL(&s_mc_mux);
    stall = s_mc.stall_latched;
    portEXIT_CRITICAL(&s_mc_mux);
    return stall;
}

uint32_t motion_ctrl_get_last_done_seq(void)
{
    uint32_t seq = 0U;
    portENTER_CRITICAL(&s_mc_mux);
    seq = s_mc.seg_seq_done;
    portEXIT_CRITICAL(&s_mc_mux);
    return seq;
}
