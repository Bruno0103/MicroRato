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

#define MC_PIVOT_TOL_RAD            0.016f   /**< Tolerância precisa de fim de pivô (~0,9 deg) */
#define MC_PIVOT_SETTLE_MS          20U      /**< Estabilidade mínima antes de encerrar pivô */
#define MC_PIVOT_TIMEOUT_US         2600000LL /**< Folga segura para giros suaves de 90° (até 7,2 V) */
#define MC_GOAL_STOP_VEL_MM_S       14.0f
#define MC_GOAL_STOP_OMEGA_RAD_S    0.18f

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
    float pivot_anchor_x_mm;
    float pivot_anchor_y_mm;
    uint32_t pivot_settle_ms;
    uint32_t post_turn_settle_ms;
    float s_progress_mm;
    int64_t seg_start_us;

    /* Continuidade de velocidade / aceleração linear e angular (S-curve suave) */
    float v_ref_mm_s;
    float a_ref_mm_s2;
    float omega_ref_rad_s;
    float alpha_ref_rad_s2;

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

    /* Supervisão de stall/colisão, atualização RLS 100 Hz, pré-recuo pré-pivô e sequência */
    uint32_t stall_ms;
    bool stall_latched;
    bool collision_latched;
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
    s_mc.omega_ref_rad_s = 0.0f;
    s_mc.alpha_ref_rad_s2 = 0.0f;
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

    if (!chained || (seg->type == SEG_PIVOT)) {
        /* Reinicia gerador S-curve angular ao iniciar pivô para partida sem trancos */
        s_mc.omega_ref_rad_s = 0.0f;
        s_mc.alpha_ref_rad_s2 = 0.0f;
    }

    s_mc.seg = *seg;
    s_mc.active = true;
    s_mc.goal_hold_brake = false;
    s_mc.pivot_preback_mm = 0.0f;
    s_mc.pivot_prebacking = false;
    s_mc.pivot_anchor_x_mm = pose->x_mm;
    s_mc.pivot_anchor_y_mm = pose->y_mm;
    s_mc.pivot_settle_ms = 0U;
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

    if ((seg->type == SEG_STRAIGHT) || (seg->type == SEG_STOP_GOAL)) {
        /* Eixo unitário cardeal fixo ao rumo alvo para medir erro transversal absoluto `e_ct`
         * em relação à linha central da grade mesmo após desvios laterais em buracos. */
        s_mc.line_ux = cosf(seg->target_heading_rad);
        s_mc.line_uy = sinf(seg->target_heading_rad);
    } else if ((seg->type == SEG_DIAG_45) || (seg->type == SEG_DIAG_135)) {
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
        const float e_th = prv_wrap_pi(seg->target_heading_rad - pose->theta_rad);
        if (!s_mc.pivot_prebacking && (fabsf(e_th) <= MC_PIVOT_TOL_RAD) && (fabsf(pose->omega_rad_s) < 0.18f)) {
            s_mc.pivot_settle_ms++;
            if ((s_mc.pivot_settle_ms >= MC_PIVOT_SETTLE_MS) ||
                ((fabsf(e_th) <= 0.010f) && (fabsf(pose->omega_rad_s) < 0.10f))) {
                *out_finished = true;
            }
        } else {
            s_mc.pivot_settle_ms = 0U;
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

    /* Retas ortogonais (linha central cardeal de destino), diagonais e parada na meta */
    const float dx_end = pose->x_mm - seg->end_x_mm;
    const float dy_end = pose->y_mm - seg->end_y_mm;
    const float chord = hypotf(seg->end_x_mm - seg->start_x_mm, seg->end_y_mm - seg->start_y_mm);

    float s_proj = 0.0f;
    if (chord > 2.0f) {
        /* Projeta distância restante ao longo do eixo cardeal passando pelo centro destino;
         * preserva e_ct != 0 desde o início quando um buraco ou relocalização deslocou o chassi. */
        const float d_rem_proj = -((dx_end * s_mc.line_ux) + (dy_end * s_mc.line_uy));
        s_proj = L - d_rem_proj;
        *out_e_ct_mm = (-s_mc.line_uy * dx_end) + (s_mc.line_ux * dy_end);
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
            s_mc.collision_latched = false;
            s_mc.stall_ms = 0U;
        }

        if (do_abort) {
            s_mc.active = false;
            s_mc.goal_hold_brake = false;
            s_mc.collision_latched = false;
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
                    .collision_detected = s_mc.collision_latched,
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

        /* 4. Consome próximo segmento se ocioso (e sem stall/colisão travada) */
        if (!s_mc.active && !s_mc.stall_latched && !s_mc.collision_latched) {
            motion_segment_t next_seg;
            if (topic_bus_recv_trajectory_cmd(&next_seg, 0) == ESP_OK) {
                prv_setup_segment(&next_seg, &pose, false);
            }
        }

        if (s_mc.post_turn_settle_ms > 0U) {
            s_mc.post_turn_settle_ms--;
        }
        const bool turn_gating_idle = (s_mc.post_turn_settle_ms > 0U);

        /* Se parado em meta (`STATE_GOAL_STOPPED`) ou sob colisão travada, mantém freio Slow Decay */
        if (!s_mc.active) {
            bool hold_goal_brake = s_mc.collision_latched ||
                                   (sys_valid && (sys_state.state == STATE_GOAL_STOPPED));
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
                .collision_detected = s_mc.collision_latched,
                .stall_detected = s_mc.stall_latched,
                .turn_gating_active = turn_gating_idle,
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
            if (s_mc.seg.type == SEG_PIVOT) {
                /* Mantém janela de proteção pós-pivô bloqueando IR/parede até o chassi estabilizar */
                s_mc.post_turn_settle_ms = MOTION_POST_TURN_SETTLE_MS;
            }
            const bool tg_done = (s_mc.seg.type == SEG_PIVOT) || (s_mc.post_turn_settle_ms > 0U);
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
                        .collision_detected = s_mc.collision_latched,
                        .stall_detected = s_mc.stall_latched,
                        .turn_gating_active = tg_done,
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
                    .collision_detected = s_mc.collision_latched,
                    .stall_detected = s_mc.stall_latched,
                    .turn_gating_active = tg_done,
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
                .collision_detected = s_mc.collision_latched,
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
                /* Controle ativo de deriva linear zero para girar estritamente sobre o próprio eixo */
                const float dx_piv = pose.x_mm - s_mc.pivot_anchor_x_mm;
                const float dy_piv = pose.y_mm - s_mc.pivot_anchor_y_mm;
                const float s_drift = (dx_piv * cosf(pose.theta_rad)) + (dy_piv * sinf(pose.theta_rad));
                v_target = prv_clampf(-3.5f * s_drift, -50.0f, 50.0f);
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

            /* Redução progressiva cossenoidal de velocidade nos últimos TURN_APPROACH_SLOW_DIST_MM
             * antes de parar para um pivô de 90° (deixa a entrada da curva muito mais suave) */
            if (s_mc.seg.stop_at_end && (s_mc.seg.type != SEG_RECOVERY_BACK) &&
                (d_rem < TURN_APPROACH_SLOW_DIST_MM)) {
                const float v_turn_lim = is_fast ? FAST_V_TURN_90_MM_S : EXPLORE_V_TURN_MM_S;
                if (v_max_seg > v_turn_lim) {
                    const float u_app = prv_clampf(d_rem / TURN_APPROACH_SLOW_DIST_MM, 0.0f, 1.0f);
                    const float v_taper = v_turn_lim +
                                          ((v_max_seg - v_turn_lim) * 0.5f * (1.0f - cosf(MC_PI_F * u_app)));
                    v_des = fminf(v_des, v_taper);
                }
            }

            /* Trava de segurança frontal por IR_CH_FRONT durante deslocamento para frente */
            bool front_hard_stop = false;
            if ((s_mc.seg.type != SEG_RECOVERY_BACK) && ir.front.valid) {
                float ir_scales[3] = {1.0f, 1.0f, 1.0f};
                ml_adaptive_get_ir_scales(ir_scales);
                const float d_front_face = ir.front.dist_mm * ir_scales[IR_CH_FRONT];

                if (d_front_face <= MC_FRONT_HARD_STOP_MM) {
                    v_des = 0.0f;
                    front_hard_stop = true;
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

            /* Slew S-curve na aceleração E na desaceleração normal (freio imediato só em parada de emergência IR) */
            if (v_des >= s_mc.v_ref_mm_s) {
                float a_next = fminf(a_acc, s_mc.a_ref_mm_s2 + j_max * dt);
                s_mc.a_ref_mm_s2 = a_next;
                s_mc.v_ref_mm_s = fminf(v_des, s_mc.v_ref_mm_s + a_next * dt);
            } else if (front_hard_stop || (s_mc.v_ref_mm_s > (v_brk + 15.0f))) {
                s_mc.a_ref_mm_s2 = -a_dec;
                s_mc.v_ref_mm_s = fmaxf(v_des, s_mc.v_ref_mm_s - a_dec * dt);
            } else {
                float a_next = fmaxf(-a_dec, s_mc.a_ref_mm_s2 - (1.5f * j_max * dt));
                s_mc.a_ref_mm_s2 = a_next;
                s_mc.v_ref_mm_s = fminf(v_max_seg, fmaxf(v_des, s_mc.v_ref_mm_s + a_next * dt));
            }

            v_target = (s_mc.seg.type == SEG_RECOVERY_BACK) ? -s_mc.v_ref_mm_s : s_mc.v_ref_mm_s;
        }

        /* 7. Centralização por paredes (margem 5 mm, BLOQUEADA em curvas/área aberta) + Fuzzy-PID */
        const bool turn_gating_now = (s_mc.seg.type == SEG_PIVOT) || (s_mc.post_turn_settle_ms > 0U) ||
                                     (fabsf(pose.omega_rad_s) > 0.30f);
        float e_lat = 0.0f;
        float ir_scales[3] = {1.0f, 1.0f, 1.0f};
        ml_adaptive_get_ir_scales(ir_scales);

        const float d_left = sp_metrics.d_perp_left_mm * ir_scales[IR_CH_LEFT];
        const float d_right = sp_metrics.d_perp_right_mm * ir_scales[IR_CH_RIGHT];
        const float psi = prv_wrap_pi(theta_ref - pose.theta_rad);

        if (!turn_gating_now && s_mc.seg.use_walls &&
            ((s_mc.seg.type == SEG_STRAIGHT) || (s_mc.seg.type == SEG_STOP_GOAL)) &&
            (fabsf(psi) < 0.22f)) {
            const float half_nom = 0.5f * MAZE_FREE_GAP_NOMINAL_MM;
            const float lat_band = MAZE_CONSTRUCT_TOL_MM + 12.0f;
            if (sp_metrics.left_wall_present && sp_metrics.right_wall_present) {
                const float gap = d_left + d_right;
                if ((gap >= (MAZE_FREE_GAP_NOMINAL_MM - (2.0f * lat_band))) &&
                    (gap <= (MAZE_FREE_GAP_NOMINAL_MM + (2.0f * lat_band)))) {
                    e_lat = prv_clampf(0.5f * (d_right - d_left), -lat_band, lat_band);
                }
            } else if (sp_metrics.left_wall_present) {
                e_lat = prv_clampf(half_nom - d_left, -lat_band, lat_band);
            } else if (sp_metrics.right_wall_present) {
                e_lat = prv_clampf(d_right - half_nom, -lat_band, lat_band);
            }
        }

        float de_lat_raw = (e_lat - s_mc.prev_e_lat) / dt;
        s_mc.prev_e_lat = e_lat;
        s_mc.de_lat_lpf += MC_LPF_40HZ_ALPHA * (de_lat_raw - s_mc.de_lat_lpf);

        ml_fuzzy_gains_t fuzzy = {1.0f, 1.0f, 1.0f};
        ml_fuzzy_pid_compute(fabsf(e_lat), fabsf(s_mc.de_lat_lpf),
                             fabsf(pose.v_mm_s), v_prof_max, fabsf(kappa), &fuzzy);

        /* 8. Malha externa de orientação e velocidade angular (com atenuação anti-tremor) */
        const float w_meas_pid = ((pose.sensor_health_mask & SENSOR_HEALTH_IMU) != 0U)
                                     ? sp_metrics.omega_ctrl_rad_s
                                     : pose.omega_rad_s;
        const float kp_vib_scale = 1.0f - (0.30f * prv_clampf(pose.vib_level, 0.0f, 1.0f));
        const float kd_vib_scale = 1.0f - (0.45f * prv_clampf(pose.vib_level, 0.0f, 1.0f));

        float omega_ref = 0.0f;
        if (s_mc.seg.type == SEG_PIVOT) {
            if (s_mc.pivot_prebacking) {
                s_mc.omega_ref_rad_s = 0.0f;
                s_mc.alpha_ref_rad_s2 = 0.0f;
                omega_ref = 0.0f;
            } else {
                /* Perfil angular suave em S-curve com variação gradual de velocidade no giro de 90°:
                 * - Limita velocidade de pico a `EXPLORE/FAST_PIVOT_OMEGA_MAX_RAD_S` (com escala anti-tremor);
                 * - Rampa de partida senoidal espacial no início da rotação (sem degrau inicial);
                 * - Frenagem parabólica e zona de pouso linear (`PIVOT_CREEP_ZONE_RAD`) até zerar em 90°;
                 * - Slew limitado por jerk angular (`PIVOT_JERK_MAX_RAD_S3`) para suavizar o PID. */
                const float omega_piv_max = fmaxf(
                    1.4f,
                    (is_fast ? FAST_PIVOT_OMEGA_MAX_RAD_S : EXPLORE_PIVOT_OMEGA_MAX_RAD_S) * kp_vib_scale);
                const float alpha_piv_max = fmaxf(
                    5.0f,
                    (is_fast ? FAST_PIVOT_ALPHA_MAX_RAD_S2 : EXPLORE_PIVOT_ALPHA_MAX_RAD_S2) * kp_vib_scale);

                const float e_th = prv_wrap_pi(s_mc.seg.target_heading_rad - pose.theta_rad);
                const float abs_e = fabsf(e_th);
                const float alpha_brk = 0.65f * alpha_piv_max;
                const float w_creep_edge = fminf(
                    omega_piv_max,
                    sqrtf(2.0f * alpha_brk * fmaxf(PIVOT_CREEP_ZONE_RAD - 0.010f, 0.01f)));

                float w_mag = 0.0f;
                if (abs_e < 0.004f) {
                    w_mag = 0.0f;
                } else if (abs_e <= PIVOT_CREEP_ZONE_RAD) {
                    w_mag = w_creep_edge * (abs_e / PIVOT_CREEP_ZONE_RAD);
                } else {
                    const float u_prog = prv_clampf(
                        1.0f - (abs_e / fmaxf(fabsf(s_mc.delta_theta_rad), 0.35f)),
                        0.0f, 1.0f);
                    const float w_start = PIVOT_MIN_START_OMEGA_RAD_S +
                                          ((omega_piv_max - PIVOT_MIN_START_OMEGA_RAD_S) *
                                           sinf(0.5f * MC_PI_F * prv_clampf(u_prog / 0.25f, 0.0f, 1.0f)));
                    /* Antecipa 45 ms de atraso eletromecânico + reversão de jerk para parar sem overshoot */
                    const float d_avail = fmaxf(0.0f, abs_e - 0.008f - (0.045f * fabsf(s_mc.omega_ref_rad_s)));
                    const float w_brk = sqrtf(2.0f * alpha_brk * d_avail);
                    w_mag = fminf(omega_piv_max, fminf(w_start, w_brk));
                }

                const float w_goal = (e_th >= 0.0f) ? w_mag : -w_mag;
                const float err_w_cmd = w_goal - s_mc.omega_ref_rad_s;
                const float abs_ew = fabsf(err_w_cmd);

                /* Na reversão de aceleração -> frenagem ou cruzamento do alvo, dobra autoridade de jerk */
                const bool braking_or_reversing = (fabsf(w_goal) < fabsf(s_mc.omega_ref_rad_s)) ||
                                                  ((w_goal * s_mc.omega_ref_rad_s) < 0.0f);
                const float j_step = braking_or_reversing ? (2.0f * PIVOT_JERK_MAX_RAD_S3) : PIVOT_JERK_MAX_RAD_S3;

                if ((abs_ew < (alpha_piv_max * dt * 0.5f)) && (fabsf(s_mc.alpha_ref_rad_s2) < (j_step * dt * 2.0f))) {
                    s_mc.omega_ref_rad_s = w_goal;
                    s_mc.alpha_ref_rad_s2 = 0.0f;
                } else {
                    const float a_mag_des = fminf(alpha_piv_max, sqrtf(2.0f * j_step * abs_ew));
                    const float a_des = (err_w_cmd >= 0.0f) ? a_mag_des : -a_mag_des;
                    const float da = j_step * dt;
                    if (s_mc.alpha_ref_rad_s2 < a_des) {
                        s_mc.alpha_ref_rad_s2 = fminf(a_des, s_mc.alpha_ref_rad_s2 + da);
                    } else {
                        s_mc.alpha_ref_rad_s2 = fmaxf(a_des, s_mc.alpha_ref_rad_s2 - da);
                    }
                    s_mc.alpha_ref_rad_s2 = prv_clampf(s_mc.alpha_ref_rad_s2, -alpha_piv_max, alpha_piv_max);
                    s_mc.omega_ref_rad_s = prv_clampf(
                        s_mc.omega_ref_rad_s + (s_mc.alpha_ref_rad_s2 * dt),
                        -omega_piv_max, omega_piv_max);
                }

                omega_ref = s_mc.omega_ref_rad_s;
            }
        } else {
            const float omega_ff = v_target * kappa;
            const float omega_wall = prv_clampf(
                -(KP_WALL_ALIGN_INIT * fuzzy.gamma_p * e_lat + KD_WALL_ALIGN_INIT * fuzzy.gamma_d * s_mc.de_lat_lpf),
                -WALL_ALIGN_MAX_OMEGA_RAD_S, WALL_ALIGN_MAX_OMEGA_RAD_S);

            /* Correção cross-track reforçada quando sem paredes (área aberta ou saída de corredor):
             * devolve o robô suavemente à linha central cardeal mesmo após desvios em buracos. */
            float theta_ct = 0.0f;
            if (!sp_metrics.left_wall_present && !sp_metrics.right_wall_present &&
                !prv_is_arc_seg(&s_mc.seg) &&
                (s_mc.seg.type != SEG_RECOVERY_BACK)) {
                theta_ct = prv_clampf(
                    atan2f(-CT_GAIN_K_OPEN * e_ct, fmaxf(fabsf(v_target), CT_SOFT_VEL_MM_S)),
                    -CT_MAX_ANGLE_RAD, CT_MAX_ANGLE_RAD);
            }

            const float e_th = prv_wrap_pi((theta_ref + theta_ct) - pose.theta_rad);
            omega_ref = omega_ff
                      + (KP_HEADING_INIT * fuzzy.gamma_p * kp_vib_scale) * e_th
                      - (KD_HEADING_INIT * fuzzy.gamma_d * kd_vib_scale) * (w_meas_pid - omega_ff)
                      + omega_wall;
            omega_ref = prv_clampf(omega_ref, -omega_prof_max, omega_prof_max);
        }

        /* 9. PID Cascata (derivada na medição com LPF 40 Hz + anti-windup) + RLS FF */
        const float dv_raw = (pose.v_mm_s - s_mc.prev_v_meas) / dt;
        const float dw_raw = (w_meas_pid - s_mc.prev_w_meas) / dt;
        s_mc.prev_v_meas = pose.v_mm_s;
        s_mc.prev_w_meas = w_meas_pid;
        s_mc.dv_meas_lpf += MC_LPF_40HZ_ALPHA * (dv_raw - s_mc.dv_meas_lpf);
        s_mc.dw_meas_lpf += MC_LPF_40HZ_ALPHA * (dw_raw - s_mc.dw_meas_lpf);

        const float e_v = v_target - pose.v_mm_s;
        const float e_w = omega_ref - w_meas_pid;

        /* Durante o pivô 90°, utiliza ganhos PID angulares suavizados para evitar trancos */
        const float kp_w_eff = (s_mc.seg.type == SEG_PIVOT)
                                   ? (KP_OMEGA_INIT * PIVOT_PID_KP_SCALE * kp_vib_scale)
                                   : (KP_OMEGA_INIT * fuzzy.gamma_p);
        const float ki_w_eff = (s_mc.seg.type == SEG_PIVOT)
                                   ? (KI_OMEGA_INIT * PIVOT_PID_KI_SCALE)
                                   : (KI_OMEGA_INIT * fuzzy.gamma_i);
        const float kd_w_eff = (s_mc.seg.type == SEG_PIVOT)
                                   ? (KD_OMEGA_INIT * PIVOT_PID_KD_SCALE * kd_vib_scale)
                                   : (KD_OMEGA_INIT * fuzzy.gamma_d);

        const float u_lin_unsat = (KP_VEL_LIN_INIT * fuzzy.gamma_p) * e_v
                                + s_mc.int_v
                                - (KD_VEL_LIN_INIT * fuzzy.gamma_d) * s_mc.dv_meas_lpf;
        const float u_ang_unsat = kp_w_eff * e_w
                                + s_mc.int_w
                                - kd_w_eff * s_mc.dw_meas_lpf;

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

        /* Saturação física conjunta com limitador preditivo de corrente EMF no DRV8833 (usa pose se sem encoder) */
        const bool has_enc_l = (pose.sensor_health_mask & SENSOR_HEALTH_ENC_L) != 0U;
        const bool has_enc_r = (pose.sensor_health_mask & SENSOR_HEALTH_ENC_R) != 0U;
        const float v_wheel_l_est = has_enc_l ? odom.vel_left_mm_s : (pose.v_mm_s - half_track * pose.omega_rad_s);
        const float v_wheel_r_est = has_enc_r ? odom.vel_right_mm_s : (pose.v_mm_s + half_track * pose.omega_rad_s);
        const float u_l_sat = prv_clamp_current_u(u_l_raw, v_wheel_l_est);
        const float u_r_sat = prv_clamp_current_u(u_r_raw, v_wheel_r_est);

        /* Anti-windup por back-calculation nos dois integradores */
        const float u_lin_sat = 0.5f * (u_l_sat + u_r_sat) - 0.5f * (u_ff_l + u_ff_r);
        const float u_ang_sat = 0.5f * (u_r_sat - u_l_sat) - 0.5f * (u_ff_r - u_ff_l);
        s_mc.int_v = prv_clampf(
            s_mc.int_v + ((KI_VEL_LIN_INIT * fuzzy.gamma_i) * e_v + MC_ANTI_WINDUP_KB * (u_lin_sat - u_lin_unsat)) * dt,
            -MC_INTEGRAL_MAX_U, MC_INTEGRAL_MAX_U);
        s_mc.int_w = prv_clampf(
            s_mc.int_w + (ki_w_eff * e_w + MC_ANTI_WINDUP_KB * (u_ang_sat - u_ang_unsat)) * dt,
            -MC_INTEGRAL_MAX_U, MC_INTEGRAL_MAX_U);

        /* 10A. Parada instantânea por colisão física confirmada (IMU vs derivada encoder ou empurrão em parede) */
        if (sp_metrics.collision_detected &&
            (s_mc.seg.type != SEG_RECOVERY_BACK) &&
            (s_mc.seg.type != SEG_PIVOT)) {
            s_mc.collision_latched = true;
            s_mc.active = false;
            s_mc.v_ref_mm_s = 0.0f;
            prv_reset_pid_state();
            prv_disengage_motors(true);
            ESP_LOGW(TAG, "COLISAO fisica detectada (a_res=%.2f m/s2, u=[%.2f, %.2f]) -> freio imediato!",
                     (double)sp_metrics.acc_residual_m_s2, (double)u_l_sat, (double)u_r_sat);
        }

        /* 10B. Detecção de stall tolerante à ausência de encoders (evita falso stall em modo degradado) */
        const bool l_stalled = has_enc_l && (fabsf(u_l_sat) >= STALL_PWM_MIN) && (fabsf(odom.vel_left_mm_s) <= STALL_VEL_MAX_MM_S);
        const bool r_stalled = has_enc_r && (fabsf(u_r_sat) >= STALL_PWM_MIN) && (fabsf(odom.vel_right_mm_s) <= STALL_VEL_MAX_MM_S);
        const bool imu_only_stall = !has_enc_l && !has_enc_r &&
                                    ((pose.sensor_health_mask & SENSOR_HEALTH_IMU) != 0U) &&
                                    (fmaxf(fabsf(u_l_sat), fabsf(u_r_sat)) >= 0.45f) &&
                                    (fabsf(sp_metrics.a_cm_x_m_s2) < 0.08f) &&
                                    (fabsf(w_meas_pid) < 0.08f);
        if (!s_mc.collision_latched && (l_stalled || r_stalled || imu_only_stall)) {
            s_mc.stall_ms += TASK_CTRL_PERIOD_MS;
            if (s_mc.stall_ms >= (imu_only_stall ? (STALL_TIMEOUT_MS + 180U) : STALL_TIMEOUT_MS)) {
                s_mc.stall_latched = true;
                s_mc.active = false;
                prv_reset_pid_state();
                prv_disengage_motors(true);
                ESP_LOGE(TAG, "STALL detectado (u=[%.2f, %.2f], v=[%.1f, %.1f])!",
                         (double)u_l_sat, (double)u_r_sat,
                         (double)v_wheel_l_est, (double)v_wheel_r_est);
            }
        } else {
            s_mc.stall_ms = 0U;
        }

        if (!s_mc.stall_latched && !s_mc.collision_latched) {
            if (!s_mc.motors_enabled) {
                (void)drv_drv8833_enable(true);
                s_mc.motors_enabled = true;
            }
            (void)drv_drv8833_set_motors(u_l_sat, u_r_sat);
        }

        /* 11. Atualização online do RLS, mu_floor e escala IR a 100 Hz (com guarda de curva e encoders) */
        s_mc.rls_div_cnt++;
        if (s_mc.rls_div_cnt >= 10U) {
            s_mc.rls_div_cnt = 0U;
            ml_adaptive_update_100hz_ex(
                odom.vel_left_mm_s, odom.vel_right_mm_s,
                u_l_sat, u_r_sat,
                pose.a_lat_m_s2, pose.omega_rad_s, calib.g_local,
                sp_metrics.slip_detected || sp_metrics.collision_detected,
                (has_enc_l && has_enc_r),
                turn_gating_now || sp_metrics.bump_detected,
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
            .u_left = (s_mc.stall_latched || s_mc.collision_latched) ? 0.0f : u_l_sat,
            .u_right = (s_mc.stall_latched || s_mc.collision_latched) ? 0.0f : u_r_sat,
            .rls_kv_left = kv_l,
            .rls_kv_right = kv_r,
            .slip_detected = sp_metrics.slip_detected,
            .collision_detected = s_mc.collision_latched,
            .stall_detected = s_mc.stall_latched,
            .turn_gating_active = turn_gating_now,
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

bool motion_ctrl_is_collision_detected(void)
{
    bool coll = false;
    portENTER_CRITICAL(&s_mc_mux);
    coll = s_mc.collision_latched;
    portEXIT_CRITICAL(&s_mc_mux);
    return coll;
}

uint32_t motion_ctrl_get_last_done_seq(void)
{
    uint32_t seq = 0U;
    portENTER_CRITICAL(&s_mc_mux);
    seq = s_mc.seg_seq_done;
    portEXIT_CRITICAL(&s_mc_mux);
    return seq;
}
