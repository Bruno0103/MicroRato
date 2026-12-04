/**
 * @file test_micromouse_suite.c
 * @brief Suíte completa de verificação matemática, física e algorítmica no host (C17/GCC)
 *        para o firmware MicroRato (X TUR — UFU 2026).
 *
 * @details
 * Compila diretamente os módulos reais de produção (`imu_math.c`, `ml_adaptive.c`,
 * `maze_solver.c`, `trajectory_planner.c`) validando todos os requisitos críticos:
 * 1. Calibração 3D da IMU em 12 orientações e posições arbitrárias sem prior de CAD (`imu_math`).
 * 2. Filtro ML + PID anti-tremor sob vibração severa + spikes sem perda da referência angular.
 * 3. Calibração metrológica longa das rodas (`18 * 16 = 2880 mm`) com motor N20 `100:1 / 150 RPM`
 *    sob derrapagens, tremores e desalinhamento de rumo.
 * 4. Ajuste óptico não-linear LM + Huber dos sensores APDS-9960 e tolerância de parede `±5 mm`.
 * 5. Geração de trajetórias exclusivamente por retas e pivôs estritos de 90° (zero arcos/diagonais).
 * 6. Bloqueio de coleta e adaptação durante curvas (`turn_gating`) e ausência de encoders.
 * 7. Navegação em malha fechada em labirintos 6×6 e 16×16 (`CENTER` e `AUTO_2X2`) até a chegada.
 * 8. Operação em área aberta sem paredes e degradação graciosa em 6 cenários sem sensores.
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "calib_types.h"
#include "kinematics_fusion.h"
#include "maze_reloc.h"
#include "maze_solver.h"
#include "maze_types.h"
#include "ml_adaptive.h"
#include "motion_types.h"
#include "robot_params.h"
#include "imu_math.h"
#include "trajectory_planner.h"

#define TEST_PI         3.14159265358979323846
#define TEST_RAD2DEG    (180.0 / TEST_PI)
#define TEST_DEG2RAD    (TEST_PI / 180.0)
#define TEST_G_EARTH    9.80665

/* Contadores globais de asserções da suíte */
static int g_checks_passed = 0;
static int g_checks_failed = 0;

/**
 * @brief Macro determinística de asserção que reporta arquivo, linha e falha sem abortar precocemente.
 */
#define TEST_ASSERT(cond, fmt, ...)                                                        \
    do {                                                                                   \
        if (cond) {                                                                        \
            g_checks_passed++;                                                             \
        } else {                                                                           \
            g_checks_failed++;                                                             \
            (void)fprintf(stderr, "  [FALHA] %s:%d: " fmt "\n", __FILE__, __LINE__,        \
                          ##__VA_ARGS__);                                                  \
        }                                                                                  \
    } while (0)

/* ============================================================================
 * Gerador Pseudo-Aleatório Determinístico (xorshift32) + Ruído Gaussiano
 * ========================================================================== */

static uint32_t s_rng_state = 0x13572468UL;

static uint32_t prv_rng_u32(void)
{
    uint32_t x = s_rng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    s_rng_state = x;
    return x;
}

static double prv_rng_uniform(double lo, double hi)
{
    const double u = (double)(prv_rng_u32() & 0x00FFFFFFUL) / 16777215.0;
    return lo + (hi - lo) * u;
}

static double prv_rng_gauss(double sigma)
{
    /* Soma de 6 uniformes centradas (Box-Muller leve e livre de log(0)) */
    double acc = 0.0;
    for (int i = 0; i < 6; i++) {
        acc += prv_rng_uniform(-1.0, 1.0);
    }
    return acc * (sigma / sqrt(2.0));
}

/* ============================================================================
 * Utilitários Matemáticos 3D e Simulação Física do Corpo Rígido
 * ========================================================================== */

static double prv_wrap_pi_d(double a)
{
    while (a > TEST_PI) {
        a -= 2.0 * TEST_PI;
    }
    while (a < -TEST_PI) {
        a += 2.0 * TEST_PI;
    }
    return a;
}

/**
 * @brief Constrói matriz de rotação `R_imu_to_body` verdadeira a partir de ângulos de Euler ZYX (rad).
 */
static void prv_euler_zyx_to_so3(double roll, double pitch, double yaw, float out_R[3][3])
{
    const double cr = cos(roll), sr = sin(roll);
    const double cp = cos(pitch), sp = sin(pitch);
    const double cy = cos(yaw), sy = sin(yaw);

    out_R[0][0] = (float)(cy * cp);
    out_R[0][1] = (float)((cy * sp * sr) - (sy * cr));
    out_R[0][2] = (float)((cy * sp * cr) + (sy * sr));

    out_R[1][0] = (float)(sy * cp);
    out_R[1][1] = (float)((sy * sp * sr) + (cy * cr));
    out_R[1][2] = (float)((sy * sp * cr) - (cy * sr));

    out_R[2][0] = (float)(-sp);
    out_R[2][1] = (float)(cp * sr);
    out_R[2][2] = (float)(cp * cr);
}

/**
 * @brief Gera leitura bruta no referencial do chip IMU dada cinemática verdadeira do corpo rígido.
 */
static void prv_sim_imu_chip_sample(const float R_true[3][3],
                                    const double bias_chip[3],
                                    double true_yaw_scale,
                                    const double r_imu_m[3],
                                    const double a_cm_body[3],
                                    const double w_body[3],
                                    const double alpha_body[3],
                                    double noise_g,
                                    double noise_a,
                                    float out_gyro_chip[3],
                                    float out_accel_chip[3])
{
    /* a_spec_body = a_cm + [0, 0, g] + alpha x r + w x (w x r) */
    const double alpha_x_r[3] = {
        (alpha_body[1] * r_imu_m[2]) - (alpha_body[2] * r_imu_m[1]),
        (alpha_body[2] * r_imu_m[0]) - (alpha_body[0] * r_imu_m[2]),
        (alpha_body[0] * r_imu_m[1]) - (alpha_body[1] * r_imu_m[0])
    };
    const double w_x_r[3] = {
        (w_body[1] * r_imu_m[2]) - (w_body[2] * r_imu_m[1]),
        (w_body[2] * r_imu_m[0]) - (w_body[0] * r_imu_m[2]),
        (w_body[0] * r_imu_m[1]) - (w_body[1] * r_imu_m[0])
    };
    const double w_x_wxr[3] = {
        (w_body[1] * w_x_r[2]) - (w_body[2] * w_x_r[1]),
        (w_body[2] * w_x_r[0]) - (w_body[0] * w_x_r[2]),
        (w_body[0] * w_x_r[1]) - (w_body[1] * w_x_r[0])
    };

    const double a_spec_body[3] = {
        a_cm_body[0] + alpha_x_r[0] + w_x_wxr[0],
        a_cm_body[1] + alpha_x_r[1] + w_x_wxr[1],
        a_cm_body[2] + TEST_G_EARTH + alpha_x_r[2] + w_x_wxr[2]
    };

    /* Erro de fator de escala no eixo Z de guinada da pista: sensor lê wz / true_yaw_scale */
    const double w_body_scaled[3] = {
        w_body[0],
        w_body[1],
        w_body[2] / true_yaw_scale
    };

    /* v_chip = R_true^T * v_body */
    for (int j = 0; j < 3; j++) {
        const double g_ideal = ((double)R_true[0][j] * w_body_scaled[0]) +
                               ((double)R_true[1][j] * w_body_scaled[1]) +
                               ((double)R_true[2][j] * w_body_scaled[2]);
        const double a_ideal = ((double)R_true[0][j] * a_spec_body[0]) +
                               ((double)R_true[1][j] * a_spec_body[1]) +
                               ((double)R_true[2][j] * a_spec_body[2]);

        out_gyro_chip[j] = (float)(g_ideal + bias_chip[j] + prv_rng_gauss(noise_g));
        out_accel_chip[j] = (float)(a_ideal + prv_rng_gauss(noise_a));
    }
}

/* ============================================================================
 * SUÍTE 1: Calibração 3D da IMU em 12 Orientações e Posições Arbitrárias
 * ========================================================================== */

static void test_suite1_imu_3d_arbitrary_pose(void)
{
    printf("[Suite 1] Calibracao 3D arbitraria da IMU (12 orientacoes + posicao sem CAD)...\n");

    const double orientations_deg[12][3] = {
        {   0.0,   0.0,   0.0 },   /* 1. Nominal direita */
        { 180.0,   0.0,   0.0 },   /* 2. De ponta-cabeca (roll 180) */
        {   0.0, 180.0,  90.0 },   /* 3. Invertida + girada 90 */
        {  90.0,   0.0,   0.0 },   /* 4. Em pe de lado (roll +90) */
        { -90.0,   0.0, 180.0 },   /* 5. Em pe outro lado + yaw 180 */
        {   0.0,  90.0, -90.0 },   /* 6. Em pe frontal (pitch +90) */
        {   0.0, -90.0,  45.0 },   /* 7. Em pe inclinada diagonal */
        {  37.0, -52.0, 118.0 },   /* 8. Inclinacao 3D arbitraria A */
        {-124.0,  41.0, -63.0 },   /* 9. Inclinacao 3D arbitraria B */
        {  88.0, -19.0, 203.0 },   /* 10. Inclinacao 3D arbitraria C */
        { -65.0, -78.0,  35.0 },   /* 11. Inclinacao 3D arbitraria D */
        { 142.0,  66.0,-155.0 }    /* 12. Inclinacao 3D arbitraria E */
    };

    const double lever_positions_m[12][3] = {
        { +0.048, -0.029, +0.014 },
        { -0.042, +0.036, -0.018 },
        { +0.025, +0.041, +0.012 },
        { -0.051, -0.024, +0.022 },
        { +0.060,  0.000, -0.015 },
        {  0.000, -0.045, +0.019 },
        { +0.033, +0.033, -0.021 },
        { -0.038, +0.047, +0.008 },
        { +0.055, -0.037, -0.016 },
        { -0.027, -0.044, +0.025 },
        { +0.044, +0.018, -0.010 },
        { -0.062, +0.028, +0.013 }
    };

    double worst_yaw_axis_deg = 0.0;
    double worst_turn90_deg = 0.0;
    double worst_lever_mm = 0.0;

    for (int idx = 0; idx < 12; idx++) {
        float R_true[3][3];
        prv_euler_zyx_to_so3(orientations_deg[idx][0] * TEST_DEG2RAD,
                             orientations_deg[idx][1] * TEST_DEG2RAD,
                             orientations_deg[idx][2] * TEST_DEG2RAD,
                             R_true);

        const double bias_true[3] = {
            0.016 - (0.002 * idx),
            -0.021 + (0.003 * (idx % 4)),
            0.012 - (0.002 * (idx % 5))
        };
        const double yaw_scale_true = (idx % 2 == 0) ? 1.025 : 0.975;
        const double r_true[3] = {
            lever_positions_m[idx][0],
            lever_positions_m[idx][1],
            lever_positions_m[idx][2]
        };

        calib_blob_t calib;
        memset(&calib, 0, sizeof(calib));
        calib.g_local = (float)TEST_G_EARTH;
        calib.gyro_yaw_scale = 1.0f;

        /* Fase 1: Captura estática de todas as referências (400 amostras @ 400 Hz) */
        double sum_g[3] = {0.0, 0.0, 0.0};
        double sum_a[3] = {0.0, 0.0, 0.0};
        const double zero3[3] = {0.0, 0.0, 0.0};
        for (int s = 0; s < 400; s++) {
            float gc[3], ac[3];
            prv_sim_imu_chip_sample(R_true, bias_true, yaw_scale_true, r_true,
                                    zero3, zero3, zero3, 0.003, 0.02, gc, ac);
            for (int k = 0; k < 3; k++) {
                sum_g[k] += (double)gc[k];
                sum_a[k] += (double)ac[k];
            }
        }
        float a_rest_chip[3];
        for (int k = 0; k < 3; k++) {
            calib.gyro_bias[k] = (float)(sum_g[k] / 400.0);
            a_rest_chip[k] = (float)(sum_a[k] / 400.0);
        }

        /* Fase 2: Giros puros no próprio eixo (+90° / -180° / +90°) p/ eixo 3D de guinada */
        imu_yaw_axis_acc_t yaw_acc;
        imu_math_yaw_acc_init(&yaw_acc);
        const double dt = 0.0025;
        for (int s = 0; s < 800; s++) {
            const double t = s * dt;
            const double wz = 3.2 * sin(2.0 * TEST_PI * 0.75 * t);
            const double az = 3.2 * (2.0 * TEST_PI * 0.75) * cos(2.0 * TEST_PI * 0.75 * t);
            const double w_b[3] = {0.0, 0.0, wz};
            const double a_b[3] = {0.0, 0.0, az};
            float gc[3], ac[3];
            prv_sim_imu_chip_sample(R_true, bias_true, yaw_scale_true, r_true,
                                    zero3, w_b, a_b, 0.006, 0.05, gc, ac);
            imu_math_yaw_acc_push(&yaw_acc, gc, calib.gyro_bias, (float)(wz + prv_rng_gauss(0.015)));
        }

        const bool yaw_ok = imu_math_solve_yaw_axis_3d(&yaw_acc, calib.yaw_axis_chip, &calib.gyro_yaw_scale);
        TEST_ASSERT(yaw_ok, "Caso %d: solve_yaw_axis_3d falhou", idx);

        /* Verifica erro angular do vetor de guinada 3D descoberto contra z_true */
        const double dot_z = ((double)calib.yaw_axis_chip[0] * (double)R_true[2][0]) +
                             ((double)calib.yaw_axis_chip[1] * (double)R_true[2][1]) +
                             ((double)calib.yaw_axis_chip[2] * (double)R_true[2][2]);
        const double yaw_err_deg = acos(fmin(1.0, fmax(-1.0, dot_z))) * TEST_RAD2DEG;
        if (yaw_err_deg > worst_yaw_axis_deg) {
            worst_yaw_axis_deg = yaw_err_deg;
        }
        TEST_ASSERT(yaw_err_deg < 0.5, "Caso %d: erro eixo guinada 3D = %.3f deg (>= 0.5)", idx, yaw_err_deg);

        /* Fase 3A: Pulso linear (+X / -X) p/ descobrir +x_b e montar SO(3) + g_body */
        double corr_dx[3] = {0.0, 0.0, 0.0};
        for (int s = 0; s < 320; s++) {
            const double t = s * dt;
            const double ax_cm = 2.6 * sin(2.0 * TEST_PI * 1.25 * t);
            const double acm_b[3] = {ax_cm, 0.0, 0.0};
            float gc[3], ac[3];
            prv_sim_imu_chip_sample(R_true, bias_true, yaw_scale_true, r_true,
                                    acm_b, zero3, zero3, 0.004, 0.04, gc, ac);
            double delta_a[3] = {
                (double)ac[0] - (double)a_rest_chip[0],
                (double)ac[1] - (double)a_rest_chip[1],
                (double)ac[2] - (double)a_rest_chip[2]
            };
            const double proj_z = (delta_a[0] * (double)calib.yaw_axis_chip[0]) +
                                  (delta_a[1] * (double)calib.yaw_axis_chip[1]) +
                                  (delta_a[2] * (double)calib.yaw_axis_chip[2]);
            for (int k = 0; k < 3; k++) {
                const double ah = delta_a[k] - (proj_z * (double)calib.yaw_axis_chip[k]);
                corr_dx[k] += ax_cm * ah;
            }
        }
        const float corr_f[3] = {(float)corr_dx[0], (float)corr_dx[1], (float)corr_dx[2]};
        const bool so3_ok = imu_math_build_so3_from_axes(calib.yaw_axis_chip, corr_f, a_rest_chip,
                                                         calib.R_imu_to_body, calib.g_body);
        calib.calib_flags |= CALIB_FLAG_IMU_3D;
        TEST_ASSERT(so3_ok && imu_math_is_valid_so3(calib.R_imu_to_body, 1e-4f),
                    "Caso %d: matriz R_imu_to_body invalida em SO(3)", idx);

        /* Fase 3B: Identificação OLS pura de r_imu_m (incluindo excitação de arfagem p/ rz) */
        imu_lever_arm_acc_t lev_acc;
        imu_math_lever_acc_init(&lev_acc);
        for (int s = 0; s < 1000; s++) {
            const double t = s * dt;
            const double wz = 4.2 * sin(2.0 * TEST_PI * 1.1 * t);
            const double az = 4.2 * (2.0 * TEST_PI * 1.1) * cos(2.0 * TEST_PI * 1.1 * t);
            /* Leve oscilação de arfagem na frenagem/arranque permite excitar e identificar rz sem CAD */
            const double wy = 0.35 * sin(2.0 * TEST_PI * 2.4 * t);
            const double ay_p = 0.35 * (2.0 * TEST_PI * 2.4) * cos(2.0 * TEST_PI * 2.4 * t);
            const double w_b[3] = {0.0, wy, wz};
            const double alp_b[3] = {0.0, ay_p, az};

            float gc[3], ac[3], wb_m[3], ab_m[3];
            prv_sim_imu_chip_sample(R_true, bias_true, yaw_scale_true, r_true,
                                    zero3, w_b, alp_b, 0.005, 0.03, gc, ac);
            imu_math_transform_sample(&calib, gc, ac, wb_m, ab_m);
            imu_math_lever_acc_push(&lev_acc, ab_m, wb_m, (float)az, (float)ay_p, 0.0f);
        }

        const bool lev_ok = imu_math_solve_lever_arm_3d(&lev_acc, calib.r_imu_m);
        TEST_ASSERT(lev_ok, "Caso %d: solve_lever_arm_3d falhou", idx);

        const double err_r_mm = 1000.0 * sqrt(
            pow((double)calib.r_imu_m[0] - r_true[0], 2.0) +
            pow((double)calib.r_imu_m[1] - r_true[1], 2.0) +
            pow((double)calib.r_imu_m[2] - r_true[2], 2.0));
        if (err_r_mm > worst_lever_mm) {
            worst_lever_mm = err_r_mm;
        }
        TEST_ASSERT(err_r_mm < 3.0, "Caso %d: erro posicao 3D r_imu_m = %.2f mm (>= 3.0 mm)", idx, err_r_mm);

        /* Valida precisão de um giro completo de +90° pós-calibração */
        double th_int = 0.0;
        const double T_turn = 0.5;
        const int n_turn = (int)(T_turn / dt);
        for (int s = 0; s < n_turn; s++) {
            const double t = s * dt;
            const double th_rate = ((0.5 * TEST_PI) / T_turn) * (1.0 - cos(2.0 * TEST_PI * t / T_turn));
            const double w_b[3] = {0.0, 0.0, th_rate};
            const double a_b[3] = {0.0, 0.0, 0.0};
            float gc[3], ac[3], wb_m[3], ab_m[3];
            prv_sim_imu_chip_sample(R_true, bias_true, yaw_scale_true, r_true,
                                    zero3, w_b, a_b, 0.005, 0.02, gc, ac);
            imu_math_transform_sample(&calib, gc, ac, wb_m, ab_m);
            th_int += (double)wb_m[2] * dt;
        }
        const double err_90_deg = fabs((th_int * TEST_RAD2DEG) - 90.0);
        if (err_90_deg > worst_turn90_deg) {
            worst_turn90_deg = err_90_deg;
        }
        TEST_ASSERT(err_90_deg < 0.5, "Caso %d: erro giro 90 deg = %.3f deg (>= 0.5)", idx, err_90_deg);
    }

    printf("  -> Pior erro eixo 3D: %.3f deg | Pior giro 90: %.3f deg | Pior alavanca 3D: %.2f mm\n",
           worst_yaw_axis_deg, worst_turn90_deg, worst_lever_mm);
}

/* ============================================================================
 * SUÍTE 2: Filtro ML + PID Anti-Tremor com Preservação Estrita de Referência
 * ========================================================================== */

static void test_suite2_ml_anti_tremor_zero_ref_loss(void)
{
    printf("[Suite 2] Filtro ML anti-tremor + PID com preservacao de referencia...\n");

    ml_heading_vib_filter_t filt;
    ml_heading_vib_init(&filt);

    const float dt = 0.0025f; /* 400 Hz */
    const int n_learn = 400;  /* 1,0 s em reta calma aprendendo piso basal LMS */
    const int n_run = 2400;   /* 6,0 s com tremores intensos + 8 giros alternados de +-90 deg + spikes */

    for (int i = 0; i < n_learn; i++) {
        ml_heading_vib_out_t out;
        const float a_calm[3] = { (float)prv_rng_gauss(0.05), (float)prv_rng_gauss(0.05), (float)prv_rng_gauss(0.05) };
        const float w_calm[3] = { (float)prv_rng_gauss(0.01), (float)prv_rng_gauss(0.01), (float)prv_rng_gauss(0.012) };
        ml_heading_vib_step(&filt, a_calm, w_calm, dt, false, &out);
    }

    double sum_raw_noise2 = 0.0;
    double sum_ctrl_noise2 = 0.0;
    int straight_samples = 0;
    int freeze_hits_under_tremor = 0;
    int freeze_total_under_tremor = 0;

    double true_theta = 0.0;
    double ekf_theta = 0.0;
    double ctrl_theta = 0.0;

    /* Alterna 8 giros estritos de +-90° (somando 0° líquido com trajetórias longas) */
    for (int i = 0; i < n_run; i++) {
        const float t = (float)i * dt;
        const int block = i / 300; /* 8 blocos de 0,75 s: primeiros 0,35 s retos, seguintes 0,40 s pivô 90° */
        const int local = i % 300;
        const bool is_turn = (local >= 140);
        const double sign_turn = (block % 2 == 0) ? 1.0 : -1.0;

        double wz_true = 0.0;
        if (is_turn) {
            const double u = (double)(local - 140) / 160.0;
            /* Perfil levantado com cosseno integrando exatamente +/- 90 deg no bloco */
            wz_true = sign_turn * (0.5 * TEST_PI / (160.0 * (double)dt)) * (1.0 - cos(2.0 * TEST_PI * u));
        }

        /* Tremores mecânicos multi-tonais de engrenagem e piso (38 Hz, 74 Hz, 115 Hz) */
        const double vib_w = 0.85 * sin(2.0 * TEST_PI * 38.0 * (double)t) +
                             0.70 * sin(2.0 * TEST_PI * 74.0 * (double)t) +
                             0.45 * cos(2.0 * TEST_PI * 115.0 * (double)t);
        const double vib_a = 4.5 * sin(2.0 * TEST_PI * 46.0 * (double)t) +
                             3.2 * cos(2.0 * TEST_PI * 92.0 * (double)t);

        /* Picos espúrios isolados de impacto em junta de piso (winsorizados no canal EKF) */
        double spike_w = 0.0;
        if (!is_turn && ((i % 247) == 50)) {
            spike_w = 3.2;
        } else if (!is_turn && ((i % 247) == 100)) {
            spike_w = -3.2;
        }

        const float a_b[3] = {
            (float)(vib_a + prv_rng_gauss(0.10)),
            (float)(0.8 * vib_a + prv_rng_gauss(0.10)),
            (float)(0.5 * vib_a + prv_rng_gauss(0.10))
        };
        const float w_b[3] = {
            (float)(0.4 * vib_w + prv_rng_gauss(0.02)),
            (float)(0.5 * vib_w + prv_rng_gauss(0.02)),
            (float)(wz_true + vib_w + spike_w + prv_rng_gauss(0.015))
        };

        ml_heading_vib_out_t out;
        ml_heading_vib_step(&filt, a_b, w_b, dt, is_turn, &out);

        TEST_ASSERT(isfinite(out.omega_ctrl_rad_s) && isfinite(out.omega_ekf_rad_s) &&
                    isfinite(out.vib_level), "Saida NaN/Inf em ml_heading_vib_step");

        if (!is_turn && (local > 20)) {
            sum_raw_noise2 += (double)w_b[2] * (double)w_b[2];
            sum_ctrl_noise2 += (double)out.omega_ctrl_rad_s * (double)out.omega_ctrl_rad_s;
            straight_samples++;
        }

        if ((i > 60) && (out.vib_level > 0.25f)) {
            freeze_total_under_tremor++;
            if (out.bias_freeze) {
                freeze_hits_under_tremor++;
            }
        }
        if (is_turn) {
            TEST_ASSERT(out.bias_freeze == true, "bias_freeze precisa ser true durante pivôs");
        }

        true_theta = prv_wrap_pi_d(true_theta + (wz_true * (double)dt));
        ekf_theta = prv_wrap_pi_d(ekf_theta + ((double)out.omega_ekf_rad_s * (double)dt));
        ctrl_theta = prv_wrap_pi_d(ctrl_theta + ((double)out.omega_ctrl_rad_s * (double)dt));
    }

    const double rms_raw = sqrt(sum_raw_noise2 / (double)straight_samples);
    const double rms_ctrl = sqrt(sum_ctrl_noise2 / (double)straight_samples);
    const double atten_pct = 100.0 * (1.0 - (rms_ctrl / rms_raw));
    const double err_ekf_deg = fabs(prv_wrap_pi_d(ekf_theta - true_theta)) * TEST_RAD2DEG;
    const double err_ctrl_deg = fabs(prv_wrap_pi_d(ctrl_theta - true_theta)) * TEST_RAD2DEG;

    printf("  -> Atenuacao ruido PID: %.1f%% (RMS %.3f -> %.3f rad/s) | Deriva EKF: %.3f deg | Deriva Ctrl: %.3f deg\n",
           atten_pct, rms_raw, rms_ctrl, err_ekf_deg, err_ctrl_deg);

    TEST_ASSERT(atten_pct > 60.0, "Atenuacao de tremor %.1f%% abaixo de 60%%", atten_pct);
    TEST_ASSERT(freeze_total_under_tremor > 100 && freeze_hits_under_tremor == freeze_total_under_tremor,
                "Congelamento de bias sob tremor falhou (%d/%d)",
                freeze_hits_under_tremor, freeze_total_under_tremor);
    TEST_ASSERT(err_ekf_deg < 1.0, "Perda de referencia EKF = %.3f deg (>= 1.0)", err_ekf_deg);
    TEST_ASSERT(err_ctrl_deg < 1.0, "Perda de ganho DC no canal PID = %.3f deg (>= 1.0)", err_ctrl_deg);
}

/* ============================================================================
 * SUÍTE 3: Metrologia Longa das Rodas (18 * 16 = 2880 mm, N20 100:1 / 150 RPM)
 * ========================================================================== */

static void test_suite3_long_wheel_metrology_2880mm(void)
{
    printf("[Suite 3] Metrologia longa das rodas (2880 mm = 18*16 cm, N20 100:1)...\n");

    const float nom_scale = MM_PER_COUNT_DEFAULT;
    const float track = TRACK_WIDTH_MM_DEFAULT;

    /* 3A. Subtestes limpos quantizados a 1 ms (1 kHz) e 2 ms (500 Hz) */
    const double clean_dts[2] = { 0.001, 0.002 };
    for (int r = 0; r < 2; r++) {
        const double dt = clean_dts[r];
        const double mm_l_true = (double)nom_scale * 1.020;
        const double mm_r_true = (double)nom_scale * 0.985;

        wheel_metrology_acc_t acc;
        imu_math_wheel_metrology_init(&acc, nom_scale, track);

        double s_mm = 0.0;
        double v_mm_s = 0.0;
        double ticks_l_cont = 0.0, ticks_r_cont = 0.0;
        int64_t ticks_l_prev = 0, ticks_r_prev = 0;

        while (s_mm < (double)CALIB_WHEEL_LONG_DIST_MM) {
            const double rem = (double)CALIB_WHEEL_LONG_DIST_MM - s_mm;
            double a_cm = 0.0;
            if ((s_mm < 50.0) && (v_mm_s < 230.0)) {
                a_cm = 0.65;
            } else if ((rem < 42.0) && (v_mm_s > 40.0)) {
                a_cm = -0.65;
            }
            v_mm_s += a_cm * 1000.0 * dt;
            if (v_mm_s > 230.0) {
                v_mm_s = 230.0;
                a_cm = 0.0;
            }
            if (v_mm_s < 35.0 && s_mm > 50.0) {
                v_mm_s = 35.0;
                a_cm = 0.0;
            }
            const double ds = v_mm_s * dt;
            s_mm += ds;

            ticks_l_cont += ds / mm_l_true;
            ticks_r_cont += ds / mm_r_true;
            const int64_t cur_l = (int64_t)llround(ticks_l_cont);
            const int64_t cur_r = (int64_t)llround(ticks_r_cont);
            const int32_t dl = (int32_t)(cur_l - ticks_l_prev);
            const int32_t dr = (int32_t)(cur_r - ticks_r_prev);
            ticks_l_prev = cur_l;
            ticks_r_prev = cur_r;

            imu_math_wheel_metrology_push(&acc, dl, dr, 0.0f,
                                          (float)prv_rng_gauss(0.012),
                                          (float)(a_cm + prv_rng_gauss(0.08)),
                                          (float)dt, true);
        }

        wheel_metrology_result_t res;
        const bool ok = imu_math_wheel_metrology_finalize(&acc, CALIB_WHEEL_LONG_DIST_MM, &res);
        const double err_l_pct = 100.0 * fabs((double)res.mm_per_count_left - mm_l_true) / mm_l_true;
        const double err_r_pct = 100.0 * fabs((double)res.mm_per_count_right - mm_r_true) / mm_r_true;
        TEST_ASSERT(ok, "Subteste limpo dt=%.3f falhou finalize", dt);
        TEST_ASSERT(res.slip_events == 0U && res.tremor_outliers == 0U,
                    "Subteste limpo dt=%.3f gerou falsos slip=%lu tremor=%lu",
                    dt, (unsigned long)res.slip_events, (unsigned long)res.tremor_outliers);
        TEST_ASSERT(err_l_pct < 0.15 && err_r_pct < 0.15,
                    "Subteste limpo dt=%.3f erro excessivo L=%.3f%% R=%.3f%%", dt, err_l_pct, err_r_pct);
    }

    /* 3B. Subteste de estresse realístico: caixas assimétricas + 4 episódios de 28% slip +
     *     desalinhamento +-6 deg + rajadas de tremor mecânico nos encoders */
    const double dt = 0.002;
    const double mm_l_true = (double)nom_scale * 1.035;
    const double mm_r_true = (double)nom_scale * 0.972;

    wheel_metrology_acc_t acc;
    imu_math_wheel_metrology_init(&acc, nom_scale, track);

    double s_x_mm = 0.0;
    double v_x_mm_s = 220.0;
    double ticks_l_cont = 0.0, ticks_r_cont = 0.0;
    int64_t ticks_l_prev = 0, ticks_r_prev = 0;
    double psi_prev = 0.0;
    uint32_t step_idx = 0U;

    while (s_x_mm < (double)CALIB_WHEEL_LONG_DIST_MM) {
        const double dx = v_x_mm_s * dt;
        s_x_mm += dx;

        /* Desalinhamento sinuoso ocasional de até ±6,0 graus ao longo da pista longa */
        const double psi = (6.0 * TEST_DEG2RAD) * sin(2.0 * TEST_PI * (s_x_mm / 720.0));
        const double dpsi = psi - psi_prev;
        psi_prev = psi;
        const double w_z_true = dpsi / dt;

        /* Distância física percorrida pelo centro e por cada roda ao longo da curva suave */
        const double ds_path = dx / cos(psi);
        double ds_l = ds_path - (0.5 * (double)track * dpsi);
        double ds_r = ds_path + (0.5 * (double)track * dpsi);

        /* 4 episódios sintéticos de derrapagem severa (+28% / -28%) espalhados pelos 2880 mm */
        const bool in_slip_ep =
            ((s_x_mm >= 420.0) && (s_x_mm <= 465.0)) ||
            ((s_x_mm >= 1050.0) && (s_x_mm <= 1095.0)) ||
            ((s_x_mm >= 1750.0) && (s_x_mm <= 1800.0)) ||
            ((s_x_mm >= 2350.0) && (s_x_mm <= 2395.0));
        if (in_slip_ep) {
            /* Patinagem ou travamento temporário sem movimento real proporcional do chassi */
            if (s_x_mm < 1500.0) {
                ds_l *= 1.28;
                ds_r *= 1.28;
            } else {
                ds_l *= 0.72;
                ds_r *= 0.72;
            }
        }

        ticks_l_cont += ds_l / mm_l_true;
        ticks_r_cont += ds_r / mm_r_true;
        const int64_t cur_l = (int64_t)llround(ticks_l_cont);
        const int64_t cur_r = (int64_t)llround(ticks_r_cont);
        int32_t dl = (int32_t)(cur_l - ticks_l_prev);
        int32_t dr = (int32_t)(cur_r - ticks_r_prev);
        ticks_l_prev = cur_l;
        ticks_r_prev = cur_r;

        /* Picos espúrios de tremor mecânico/chatter nos pulsos (média aproximada 0 em L/R) */
        if (!in_slip_ep && ((step_idx % 190U) == 40U)) {
            dl += 8;
            dr -= 7;
        } else if (!in_slip_ep && ((step_idx % 190U) == 41U)) {
            dl -= 8;
            dr += 7;
        }

        imu_math_wheel_metrology_push(&acc, dl, dr, (float)psi,
                                      (float)(w_z_true + prv_rng_gauss(0.015)),
                                      (float)prv_rng_gauss(0.10),
                                      (float)dt, true);
        step_idx++;
    }

    wheel_metrology_result_t res;
    const bool ok = imu_math_wheel_metrology_finalize(&acc, CALIB_WHEEL_LONG_DIST_MM, &res);

    const double true_tpc_l = (double)MAZE_CELL_SIZE_MM / mm_l_true;
    const double true_tpc_r = (double)MAZE_CELL_SIZE_MM / mm_r_true;
    const double true_revs = (0.5 * (true_tpc_l + true_tpc_r)) / (double)(N20_ENC_PPR_MOTOR * N20_QUADRATURE_FACTOR);

    const double err_l_pct = 100.0 * fabs((double)res.mm_per_count_left - mm_l_true) / mm_l_true;
    const double err_r_pct = 100.0 * fabs((double)res.mm_per_count_right - mm_r_true) / mm_r_true;
    const double err_revs_pct = 100.0 * fabs((double)res.motor_revs_per_cell - true_revs) / true_revs;

    printf("  -> Stress 2880 mm: slip=%lu tremor=%lu err_ang=%.2f deg | err_L=%.3f%% err_R=%.3f%% err_voltas=%.3f%% (voltas=%.3f)\n",
           (unsigned long)res.slip_events, (unsigned long)res.tremor_outliers, (double)res.max_heading_err_deg,
           err_l_pct, err_r_pct, err_revs_pct, (double)res.motor_revs_per_cell);

    TEST_ASSERT(ok, "Finalize da metrologia longa de estresse falhou");
    TEST_ASSERT(res.slip_events > 0U, "Nao detectou os episodios de derrapagem");
    TEST_ASSERT(res.tremor_outliers > 0U, "Nao detectou picos de tremor mecanico");
    TEST_ASSERT(res.max_heading_err_deg >= 5.5f, "Nao registrou desalinhamento +-6 deg");
    TEST_ASSERT(err_l_pct < 0.8 && err_r_pct < 0.8 && err_revs_pct < 0.8,
                "Erro residual da metrologia longa excedeu 0.8%% (L=%.3f R=%.3f revs=%.3f)",
                err_l_pct, err_r_pct, err_revs_pct);
}

/* ============================================================================
 * SUÍTE 4: Calibração Não-Linear APDS-9960 (LM) e Margem Construtiva de 5 mm
 * ========================================================================== */

static void test_suite4_apds9960_lm_and_5mm_margin(void)
{
    printf("[Suite 4] Calibracao LM/Huber APDS-9960 e margem construtiva de 5 mm...\n");

    TEST_ASSERT(fabsf(MAZE_CONSTRUCT_TOL_MM - 5.0f) < 1e-4f, "MAZE_CONSTRUCT_TOL_MM precisa ser 5.0f");
    TEST_ASSERT(fabsf(MAZE_GAP_MIN_VALID_MM - 155.0f) < 1e-4f, "MAZE_GAP_MIN_VALID_MM precisa ser 155.0f");
    TEST_ASSERT(fabsf(MAZE_GAP_MAX_VALID_MM - 175.0f) < 1e-4f, "MAZE_GAP_MAX_VALID_MM precisa ser 175.0f");

    const calib_ir_curve_t truth = {
        .alpha = 185000.0f,
        .beta = 1.95f,
        .c_offset = 7.5f,
        .d0_mm = 12.0f,
        .k_amb = 0.002f,
        .p_crosstalk = 4.5f
    };

    imu_math_ir_sample_t samples[20];
    for (int i = 0; i < 20; i++) {
        /* Faixa física útil de parede em célula X TUR (15 mm a 110 mm a partir da face do sensor) */
        const float d = 15.0f + (5.0f * (float)i);
        const uint16_t amb = (uint16_t)(120 + (i * 95));
        double p_ideal = ((double)truth.alpha / pow((double)d + (double)truth.d0_mm, (double)truth.beta)) +
                         (double)truth.c_offset + ((double)truth.k_amb * (double)amb) + (double)truth.p_crosstalk;
        /* Injeta 2 outliers grosseiros (reflexo espúrio / poste) que o Huber deve rejeitar */
        if ((i == 5) || (i == 13)) {
            p_ideal += 55.0;
        }
        if (p_ideal < 1.0) { p_ideal = 1.0; }
        if (p_ideal > 247.0) { p_ideal = 247.0; }
        samples[i].dist_mm = d;
        samples[i].raw_ambient = amb;
        samples[i].raw_prox = (uint16_t)llround(p_ideal);
    }

    calib_ir_curve_t fit = {
        .alpha = 110000.0f,
        .beta = 1.65f,
        .c_offset = 0.0f,
        .d0_mm = 12.0f,
        .k_amb = 0.002f,
        .p_crosstalk = 4.5f
    };

    const bool fit_ok = imu_math_fit_ir_curve_lm(&fit, samples, 20U, 15U);
    TEST_ASSERT(fit_ok, "imu_math_fit_ir_curve_lm nao convergiu");

    double sse = 0.0;
    int inliers = 0;
    for (int i = 0; i < 20; i++) {
        if ((i == 5) || (i == 13)) {
            continue;
        }
        const float d_est = imu_math_eval_ir_mm(&fit, samples[i].raw_prox, samples[i].raw_ambient);
        const double err = (double)d_est - (double)samples[i].dist_mm;
        sse += err * err;
        inliers++;
    }
    const double rms_mm = sqrt(sse / (double)inliers);

    /* Calibração de ganho em vão de célula nominal (165 mm => d_ref lateral = 46,5 mm) */
    calib_ir_curve_t ref_curve = truth;
    ref_curve.alpha = 140000.0f;
    const float d_ref_lat = (0.5f * MAZE_FREE_GAP_NOMINAL_MM) - W_SIDE_MM; /* 46.5 mm */
    const double p_at_ref = ((double)truth.alpha / pow((double)d_ref_lat + (double)truth.d0_mm, (double)truth.beta)) +
                            (double)truth.c_offset + ((double)truth.k_amb * 300.0) + (double)truth.p_crosstalk;
    const bool gain_ok = imu_math_calibrate_ir_gain_at_distance(&ref_curve, d_ref_lat, (float)p_at_ref, 300.0f);
    const float d_check = imu_math_eval_ir_mm(&ref_curve, (uint16_t)llround(p_at_ref), 300U);

    printf("  -> RMS ajuste LM Huber: %.2f mm | Ref 165 mm (d_lat=%.1f mm): medido %.2f mm\n",
           rms_mm, (double)d_ref_lat, (double)d_check);

    TEST_ASSERT(rms_mm < 2.5, "Erro RMS IR apos LM = %.2f mm (>= 2.5 mm)", rms_mm);
    TEST_ASSERT(gain_ok && (fabsf(d_check - d_ref_lat) < 0.5f),
                "Calibracao de ganho em referencia X TUR falhou (d_check=%.2f)", (double)d_check);
}

/* ============================================================================
 * Helpers de Construção e Simulação de Labirinto X TUR
 * ========================================================================== */

static void prv_init_clean_maze(maze_map_t *m, uint8_t size, maze_goal_mode_t mode)
{
    memset(m, 0, sizeof(*m));
    m->size = size;
    m->goal_mode = mode;
    m->handedness = HANDEDNESS_RIGHT;
    m->start_x = 0U;
    m->start_y = 0U;
    for (uint8_t x = 0U; x < size; x++) {
        for (uint8_t y = 0U; y < size; y++) {
            maze_cell_t *c = &m->grid[x][y];
            c->center_x_mm = ((float)x + 0.5f) * MAZE_CELL_SIZE_MM;
            c->center_y_mm = ((float)y + 0.5f) * MAZE_CELL_SIZE_MM;
            c->width_x_mm = MAZE_CELL_SIZE_MM;
            c->length_y_mm = MAZE_CELL_SIZE_MM;
            c->free_gap_x_mm = MAZE_FREE_GAP_NOMINAL_MM;
            c->free_gap_y_mm = MAZE_FREE_GAP_NOMINAL_MM;
            c->max_safe_v_mm_s = FAST_V_MAX_MM_S;
            if (x == 0U) { c->walls_mask |= WALL_W; c->known_mask |= WALL_W; }
            if (x == (size - 1U)) { c->walls_mask |= WALL_E; c->known_mask |= WALL_E; }
            if (y == 0U) { c->walls_mask |= WALL_S; c->known_mask |= WALL_S; }
            if (y == (size - 1U)) { c->walls_mask |= WALL_N; c->known_mask |= WALL_N; }
        }
    }
    m->grid[0][0].flags |= CELL_FLAG_START;

    if (mode == GOAL_MODE_OPPOSITE_CORNER) {
        m->goal_cells[0][0] = size - 1U;
        m->goal_cells[0][1] = size - 1U;
        m->goal_count = 1U;
        m->grid[size - 1U][size - 1U].flags |= CELL_FLAG_GOAL;
    } else if ((size % 2U) == 0U) {
        const uint8_t g = (uint8_t)(size / 2U - 1U);
        m->goal_cells[0][0] = g;      m->goal_cells[0][1] = g;
        m->goal_cells[1][0] = g + 1U; m->goal_cells[1][1] = g;
        m->goal_cells[2][0] = g;      m->goal_cells[2][1] = g + 1U;
        m->goal_cells[3][0] = g + 1U; m->goal_cells[3][1] = g + 1U;
        m->goal_count = 4U;
        for (uint8_t i = 0U; i < 4U; i++) {
            m->grid[m->goal_cells[i][0]][m->goal_cells[i][1]].flags |= CELL_FLAG_GOAL;
        }
    }
}

static void prv_set_wall_sym(maze_map_t *m, uint8_t x, uint8_t y, maze_dir_t dir)
{
    static const int8_t dx[4] = {0, 1, 0, -1};
    static const int8_t dy[4] = {1, 0, -1, 0};
    m->grid[x][y].walls_mask |= (uint8_t)(1U << dir);
    m->grid[x][y].known_mask |= (uint8_t)(1U << dir);
    const int nx = (int)x + dx[dir];
    const int ny = (int)y + dy[dir];
    if ((nx >= 0) && (nx < (int)m->size) && (ny >= 0) && (ny < (int)m->size)) {
        const maze_dir_t opp = (maze_dir_t)(((uint8_t)dir + 2U) & 0x03U);
        m->grid[nx][ny].walls_mask |= (uint8_t)(1U << opp);
        m->grid[nx][ny].known_mask |= (uint8_t)(1U << opp);
    }
}

static void prv_clear_wall_sym(maze_map_t *m, uint8_t x, uint8_t y, maze_dir_t dir)
{
    static const int8_t dx[4] = {0, 1, 0, -1};
    static const int8_t dy[4] = {1, 0, -1, 0};
    m->grid[x][y].walls_mask &= (uint8_t)~(1U << dir);
    m->grid[x][y].known_mask |= (uint8_t)(1U << dir);
    const int nx = (int)x + dx[dir];
    const int ny = (int)y + dy[dir];
    if ((nx >= 0) && (nx < (int)m->size) && (ny >= 0) && (ny < (int)m->size)) {
        const maze_dir_t opp = (maze_dir_t)(((uint8_t)dir + 2U) & 0x03U);
        m->grid[nx][ny].walls_mask &= (uint8_t)~(1U << opp);
        m->grid[nx][ny].known_mask |= (uint8_t)(1U << opp);
    }
}

/**
 * @brief Constrói um labirinto físico sintético coerente de dimensão `size` com sala central aberta 2x2
 *        e desvios geométricos construtivos dentro da nova margem `±4,8 mm`.
 */
static void prv_build_ground_truth_maze(maze_map_t *gt, uint8_t size, bool build_walls)
{
    prv_init_clean_maze(gt, size, GOAL_MODE_CENTER);
    for (uint8_t x = 0U; x < size; x++) {
        for (uint8_t y = 0U; y < size; y++) {
            gt->grid[x][y].known_mask = WALL_ALL;
            /* Aplica variação construtiva real dentro da margem de ±5 mm por parede */
            const float d_w = (float)prv_rng_uniform(-4.5, 4.5);
            const float d_l = (float)prv_rng_uniform(-4.5, 4.5);
            gt->grid[x][y].width_x_mm = MAZE_CELL_SIZE_MM + d_w;
            gt->grid[x][y].length_y_mm = MAZE_CELL_SIZE_MM + d_l;
            gt->grid[x][y].free_gap_x_mm = MAZE_FREE_GAP_NOMINAL_MM + d_w;
            gt->grid[x][y].free_gap_y_mm = MAZE_FREE_GAP_NOMINAL_MM + d_l;
        }
    }

    if (!build_walls) {
        return; /* Campo aberto sem nenhuma parede interna */
    }

    /* Gera labirinto solúvel garantido com múltiplas rotas e obstáculos:
     * parede de saída leste na largada (0,0) como no regulamento oficial, corredor norte,
     * serpentina com atalho central e sala 2x2 aberta em (size/2 - 1, size/2 - 1) */
    prv_set_wall_sym(gt, 0U, 0U, DIR_EAST);
    for (uint8_t y = 0U; y < (size - 2U); y++) {
        if ((y % 2U) == 0U && (y > 0U)) {
            prv_set_wall_sym(gt, 1U, y, DIR_NORTH);
        }
    }
    /* Bloqueios estratégicos criando decisões entre caminhos alternativos */
    for (uint8_t x = 1U; x < (size - 1U); x++) {
        if ((x % 2U) == 1U) {
            prv_set_wall_sym(gt, x, 1U, DIR_EAST);
        }
        if ((x + 1U) < (size / 2U - 1U)) {
            prv_set_wall_sym(gt, x, 2U, DIR_NORTH);
        }
    }
    if (size >= 8U) {
        for (uint8_t x = 2U; x < (size - 2U); x += 2U) {
            for (uint8_t y = 3U; y < (size - 3U); y += 3U) {
                prv_set_wall_sym(gt, x, y, DIR_NORTH);
            }
        }
    }

    /* Garante sala 2x2 aberta no centro e ao menos uma entrada livre vindo do oeste/sul */
    const uint8_t g = (uint8_t)(size / 2U - 1U);
    prv_clear_wall_sym(gt, g, g, DIR_EAST);
    prv_clear_wall_sym(gt, g, g, DIR_NORTH);
    prv_clear_wall_sym(gt, g + 1U, g + 1U, DIR_WEST);
    prv_clear_wall_sym(gt, g + 1U, g + 1U, DIR_SOUTH);
    prv_clear_wall_sym(gt, g, g, DIR_SOUTH);
    prv_clear_wall_sym(gt, g, g - 1U, DIR_WEST);
    prv_clear_wall_sym(gt, 0U, 0U, DIR_NORTH);
    prv_clear_wall_sym(gt, 0U, 1U, DIR_NORTH);
    prv_clear_wall_sym(gt, 0U, 2U, DIR_EAST);
}

static bool prv_is_goal_cell(const maze_map_t *m, uint8_t x, uint8_t y)
{
    for (uint8_t i = 0U; i < m->goal_count; i++) {
        if ((m->goal_cells[i][0] == x) && (m->goal_cells[i][1] == y)) {
            return true;
        }
    }
    return false;
}

/* ============================================================================
 * SUÍTE 5: Planejamento Estrito por Pivôs de 90° (Zero Arcos/Diagonais)
 * ========================================================================== */

static void test_suite5_strict_90_pivot_trajectories(void)
{
    printf("[Suite 5] Trajetorias ortogonais estritas (apenas retas e pivos de 90 deg)...\n");

    maze_map_t map;
    prv_init_clean_maze(&map, 6U, GOAL_MODE_CENTER);

    /* Caminho artificial incluindo: reta, curva +90°, curva -90° e reversão 180° */
    maze_path_t path;
    memset(&path, 0, sizeof(path));
    const uint8_t coords[6][2] = { {0, 0}, {0, 1}, {1, 1}, {1, 0}, {1, 1}, {2, 2} };
    const maze_dir_t dirs[6]   = { DIR_NORTH, DIR_EAST, DIR_SOUTH, DIR_NORTH, DIR_EAST, DIR_NORTH };
    /* Nota: trecho (1,0)->(1,1)->(2,1)->(2,2) para manter adjacência 4-conexa exata */
    const uint8_t c2[7][2] = { {0,0}, {0,1}, {1,1}, {1,0}, {1,1}, {2,1}, {2,2} };
    const maze_dir_t d2[7] = { DIR_NORTH, DIR_EAST, DIR_SOUTH, DIR_NORTH, DIR_EAST, DIR_NORTH, DIR_NORTH };
    (void)coords;
    (void)dirs;
    path.length = 7U;
    for (int i = 0; i < 7; i++) {
        path.cells[i][0] = c2[i][0];
        path.cells[i][1] = c2[i][1];
        path.dirs[i] = d2[i];
    }

    motion_segment_t segs[64];
    uint16_t count = 0U;
    uint32_t seq = 1U;
    TEST_ASSERT(trajectory_compile_path(&map, &path, PROFILE_FAST_RUN, 0.85f, &seq, segs, 64U, &count) == ESP_OK,
                "trajectory_compile_path FAST_RUN falhou");
    TEST_ASSERT(count >= 6U, "Quantidade de segmentos insuficiente (%u)", (unsigned)count);

    int pivot_count = 0;
    for (uint16_t i = 0U; i < count; i++) {
        TEST_ASSERT(segs[i].type != SEG_ARC_90 && segs[i].type != SEG_ARC_180 &&
                    segs[i].type != SEG_DIAG_45 && segs[i].type != SEG_DIAG_135,
                    "Segmento proibido em curva/diagonal gerado no indice %u (tipo=%d)",
                    (unsigned)i, (int)segs[i].type);
        TEST_ASSERT(isfinite(segs[i].length_mm) && isfinite(segs[i].v_max_mm_s) &&
                    isfinite(segs[i].target_heading_rad), "NaN em segmento %u", (unsigned)i);
        if (segs[i].type == SEG_PIVOT) {
            pivot_count++;
        }
    }
    TEST_ASSERT(pivot_count == 6, "Esperados 6 pivos de 90 deg (N->E->S->N[2x]->E->N), gerados %d", pivot_count);
    TEST_ASSERT(segs[count - 1U].type == SEG_STOP_GOAL &&
                segs[count - 1U].stop_at_end &&
                segs[count - 1U].v_exit_mm_s == 0.0f,
                "Segmento terminal de FAST_RUN precisa ser SEG_STOP_GOAL parado");

    /* Valida `trajectory_build_explore_step` mesmo com allow_smooth_arc=true */
    motion_segment_t estep[6];
    uint16_t ecount = 0U;
    TEST_ASSERT(trajectory_build_explore_step(&map, 1U, 1U, DIR_NORTH, 1U, 0U, DIR_SOUTH,
                                              270.0f, 270.0f, 180.0f, true, true,
                                              &seq, estep, 6U, &ecount) == ESP_OK,
                "trajectory_build_explore_step 180 deg falhou");
    TEST_ASSERT(ecount == 3U && estep[0].type == SEG_PIVOT && estep[1].type == SEG_PIVOT &&
                estep[2].type == SEG_STRAIGHT,
                "Meia-volta em exploracao deve gerar 2x SEG_PIVOT + 1x SEG_STRAIGHT");
}

/* ============================================================================
 * SUÍTE 6: Trava Estrita de Curva e Ausência de Encoders no ML Adaptativo
 * ========================================================================== */

static void test_suite6_turn_data_gating(void)
{
    printf("[Suite 6] Bloqueio de adaptacao em curvas (turn_gating) e sem encoders...\n");

    TEST_ASSERT(ml_adaptive_init(MU_FLOOR_DEFAULT) == ESP_OK, "ml_adaptive_init falhou");
    ml_adaptive_reset(MU_FLOOR_DEFAULT);

    /* 1. Sob turn_gating=true e has_encoders=false, leituras distorcidas NÃO podem sujar IR nem RLS */
    for (int i = 0; i < 200; i++) {
        ml_adaptive_update_100hz_ex(45.0f, -45.0f, 0.25f, -0.25f,
                                    0.0f, 2.8f, 9.81f, false,
                                    false, true,
                                    40.0f, true, 120.0f, true, 0.35f, 0.01f);
    }

    float scales[3] = {0.0f};
    ml_adaptive_state_t snap;
    ml_adaptive_get_ir_scales(scales);
    TEST_ASSERT(ml_adaptive_get_snapshot(&snap) == ESP_OK, "snapshot falhou");
    TEST_ASSERT(fabsf(scales[1] - 1.0f) < 1e-6f && fabsf(scales[2] - 1.0f) < 1e-6f,
                "Escala IR contaminada durante turn_gating (L=%.5f R=%.5f)",
                (double)scales[1], (double)scales[2]);
    TEST_ASSERT(snap.rls_updates[0] == 0U && snap.rls_updates[1] == 0U,
                "RLS atualizou sem encoders ativos");

    /* 2. Em reta limpa com corredores dentro da nova margem ±5 mm, adaptação opera */
    for (int i = 0; i < 200; i++) {
        const float v = 220.0f;
        const float u = ml_rls_predict_ff(ML_MOTOR_LEFT, v, 0.0f) + 0.02f;
        ml_adaptive_update_100hz_ex(v, v, u, u,
                                    0.0f, 0.0f, 9.81f, false,
                                    true, false,
                                    82.0f, true, 83.5f, true, 0.01f, 0.01f);
    }
    TEST_ASSERT(ml_adaptive_get_snapshot(&snap) == ESP_OK, "snapshot 2 falhou");
    ml_adaptive_get_ir_scales(scales);
    TEST_ASSERT(snap.rls_updates[0] > 50U && snap.rls_updates[1] > 50U,
                "RLS nao aprendeu em trecho reto limpo");
    TEST_ASSERT(scales[1] >= 0.95f && scales[1] <= 1.05f && scales[2] >= 0.95f && scales[2] <= 1.05f,
                "Escala IR divergiu em corredor nominal");
}

/* ============================================================================
 * SUÍTE 7: Simulação Completa em Malha Fechada (X TUR 6×6 e 16×16, ±5 mm)
 * ========================================================================== */

static void prv_sense_from_truth(const maze_map_t *gt, maze_map_t *map, uint8_t x, uint8_t y, bool has_ir)
{
    static const int8_t dx[4] = {0, 1, 0, -1};
    static const int8_t dy[4] = {1, 0, -1, 0};

    map->grid[x][y].visited_count++;
    if (!has_ir) {
        return;
    }
    for (uint8_t d = 0U; d < 4U; d++) {
        const bool wall = (gt->grid[x][y].walls_mask & (1U << d)) != 0U;
        if (wall) {
            prv_set_wall_sym(map, x, y, (maze_dir_t)d);
        } else {
            prv_clear_wall_sym(map, x, y, (maze_dir_t)d);
        }
        (void)dx;
        (void)dy;
    }
    map->grid[x][y].width_x_mm = gt->grid[x][y].width_x_mm;
    map->grid[x][y].length_y_mm = gt->grid[x][y].length_y_mm;
    map->grid[x][y].free_gap_x_mm = gt->grid[x][y].free_gap_x_mm;
    map->grid[x][y].free_gap_y_mm = gt->grid[x][y].free_gap_y_mm;
}

static bool prv_run_full_maze_mission(uint8_t size, int *out_explore_steps, uint16_t *out_fast_segs)
{
    static maze_map_t gt, map;
    static maze_path_t fast_path;
    static motion_segment_t segs[512];

    prv_build_ground_truth_maze(&gt, size, true);
    prv_init_clean_maze(&map, size, GOAL_MODE_CENTER);

    uint8_t cx = 0U, cy = 0U;
    maze_dir_t cdir = DIR_NORTH;
    uint32_t seq = 1U;
    int steps = 0;

    /* Fase A: Exploração Flood Fill até confirmar a zona objetivo */
    prv_sense_from_truth(&gt, &map, cx, cy, true);
    while (!prv_is_goal_cell(&map, cx, cy) && (steps < 1200)) {
        uint8_t nx = 0U, ny = 0U;
        maze_dir_t ndir = cdir;
        if (solver_flood_fill(&map, cx, cy, cdir, true, &nx, &ny, &ndir) != ESP_OK) {
            return false;
        }
        motion_segment_t step_segs[6];
        uint16_t n_step = 0U;
        if (trajectory_build_explore_step(&map, cx, cy, cdir, nx, ny, ndir,
                                          map.grid[cx][cy].center_x_mm,
                                          map.grid[cx][cy].center_y_mm,
                                          150.0f, true, false,
                                          &seq, step_segs, 6U, &n_step) != ESP_OK) {
            return false;
        }
        for (uint16_t k = 0U; k < n_step; k++) {
            if ((step_segs[k].type == SEG_ARC_90) || (step_segs[k].type == SEG_ARC_180) ||
                (step_segs[k].type == SEG_DIAG_45) || (step_segs[k].type == SEG_DIAG_135)) {
                return false;
            }
        }
        /* Garante que a transição escolhida não atravessa parede verdadeira */
        if ((gt.grid[cx][cy].walls_mask & (1U << ndir)) != 0U) {
            return false;
        }
        cx = nx;
        cy = ny;
        cdir = ndir;
        prv_sense_from_truth(&gt, &map, cx, cy, true);
        steps++;
    }
    if (!prv_is_goal_cell(&map, cx, cy)) {
        return false;
    }
    map.goal_confirmed = true;

    /* Fase B: Retorno inteligente à largada `(0,0)` */
    while (((cx != 0U) || (cy != 0U)) && (steps < 2000)) {
        uint8_t nx = 0U, ny = 0U;
        maze_dir_t ndir = cdir;
        if (solver_return_explore_step(&map, cx, cy, cdir, &nx, &ny, &ndir) != ESP_OK) {
            return false;
        }
        if ((gt.grid[cx][cy].walls_mask & (1U << ndir)) != 0U) {
            return false;
        }
        cx = nx;
        cy = ny;
        cdir = ndir;
        prv_sense_from_truth(&gt, &map, cx, cy, true);
        steps++;
    }
    if ((cx != 0U) || (cy != 0U)) {
        return false;
    }

    /* Fase C: Checagem de otimalidade e compilação Fast Run por pivôs de 90° */
    uint8_t exp_tx = 0U, exp_ty = 0U;
    bool ready_fast = false;
    if (solver_check_optimality(&map, 0U, 0U, DIR_NORTH, &fast_path, &exp_tx, &exp_ty, &ready_fast) != ESP_OK) {
        return false;
    }
    /* Se há atalhos promissores não visitados, faz uma varredura direcionada rápida */
    while (!ready_fast && (steps < 2800)) {
        while (((cx != exp_tx) || (cy != exp_ty)) && (steps < 2800)) {
            uint8_t nx = 0U, ny = 0U;
            maze_dir_t ndir = cdir;
            if (solver_flood_fill_to_target(&map, cx, cy, cdir, exp_tx, exp_ty, &nx, &ny, &ndir) != ESP_OK) {
                break;
            }
            if ((gt.grid[cx][cy].walls_mask & (1U << ndir)) != 0U) {
                break;
            }
            cx = nx; cy = ny; cdir = ndir;
            prv_sense_from_truth(&gt, &map, cx, cy, true);
            steps++;
        }
        while (((cx != 0U) || (cy != 0U)) && (steps < 2800)) {
            uint8_t nx = 0U, ny = 0U;
            maze_dir_t ndir = cdir;
            if (solver_return_explore_step(&map, cx, cy, cdir, &nx, &ny, &ndir) != ESP_OK) {
                break;
            }
            cx = nx; cy = ny; cdir = ndir;
            prv_sense_from_truth(&gt, &map, cx, cy, true);
            steps++;
        }
        if (solver_check_optimality(&map, 0U, 0U, DIR_NORTH, &fast_path, &exp_tx, &exp_ty, &ready_fast) != ESP_OK) {
            return false;
        }
        if (!ready_fast && ((exp_tx == cx) && (exp_ty == cy))) {
            break;
        }
    }

    if (solver_dijkstra_weighted(&map, 0U, 0U, DIR_NORTH, map.goal_cells, map.goal_count, false, &fast_path) != ESP_OK) {
        return false;
    }
    uint16_t fast_count = 0U;
    if (trajectory_compile_path(&map, &fast_path, PROFILE_FAST_RUN, 0.85f, &seq, segs, 512U, &fast_count) != ESP_OK) {
        return false;
    }

    /* Executa verificação física do caminho compilado garantindo chegada e parada dentro da meta */
    for (uint16_t i = 0U; i < fast_count; i++) {
        if ((segs[i].type == SEG_ARC_90) || (segs[i].type == SEG_ARC_180) ||
            (segs[i].type == SEG_DIAG_45) || (segs[i].type == SEG_DIAG_135)) {
            return false;
        }
    }
    const motion_segment_t *last = &segs[fast_count - 1U];
    const uint8_t end_cell_x = (uint8_t)floorf(last->end_x_mm / MAZE_CELL_SIZE_MM);
    const uint8_t end_cell_y = (uint8_t)floorf(last->end_y_mm / MAZE_CELL_SIZE_MM);
    if ((last->type != SEG_STOP_GOAL) || !last->stop_at_end || (last->v_exit_mm_s != 0.0f) ||
        !prv_is_goal_cell(&gt, end_cell_x, end_cell_y)) {
        return false;
    }

    if (out_explore_steps != NULL) { *out_explore_steps = steps; }
    if (out_fast_segs != NULL) { *out_fast_segs = fast_count; }
    return true;
}

static void test_suite7_closed_loop_xtur_6x6_and_16x16(void)
{
    printf("[Suite 7] Missao fechada X TUR 6x6 e 16x16 com margem construtiva +-5 mm...\n");

    int steps6 = 0, steps16 = 0;
    uint16_t fast6 = 0U, fast16 = 0U;
    const bool ok6 = prv_run_full_maze_mission(6U, &steps6, &fast6);
    const bool ok16 = prv_run_full_maze_mission(16U, &steps16, &fast16);

    printf("  -> 6x6 OK=%d (passos=%d, fast_segs=%u) | 16x16 OK=%d (passos=%d, fast_segs=%u)\n",
           ok6 ? 1 : 0, steps6, (unsigned)fast6,
           ok16 ? 1 : 0, steps16, (unsigned)fast16);

    TEST_ASSERT(ok6, "Missao completa X TUR 6x6 falhou");
    TEST_ASSERT(ok16, "Missao completa X TUR 16x16 falhou");
}

/* ============================================================================
 * SUÍTE 8: Área Aberta (Sem Paredes) e 6 Cenários Sem Sensores
 * ========================================================================== */

typedef enum {
    SCENARIO_OPEN_FIELD_ALL_SENSORS = 0,
    SCENARIO_NO_APDS_IN_MAZE         = 1,
    SCENARIO_NO_IMU_OPEN_AND_MAZE    = 2,
    SCENARIO_NO_ENCODERS_WITH_MODEL  = 3,
    SCENARIO_NO_APDS_NO_IMU          = 4,
    SCENARIO_BLIND_ALL_ABSENT_OPEN   = 5,
    SCENARIO_COUNT                   = 6
} degraded_scenario_t;

static void test_suite8_open_field_and_degraded_sensors(void)
{
    printf("[Suite 8] Area aberta sem paredes e 6 cenarios degradados sem sensores...\n");

    static const char *names[SCENARIO_COUNT] = {
        "Area aberta (0 paredes)",
        "Sem APDS-9960 (labirinto)",
        "Sem IMU",
        "Sem Encoders (modelo RLS N20)",
        "Sem APDS-9960 + Sem IMU",
        "Sem APDS + IMU + Encoders + Paredes"
    };

    TEST_ASSERT(ml_adaptive_init(MU_FLOOR_DEFAULT) == ESP_OK, "ml_adaptive_init falhou");
    ml_adaptive_reset(MU_FLOOR_DEFAULT);

    for (int sc = 0; sc < SCENARIO_COUNT; sc++) {
        static maze_map_t map;
        static maze_path_t path;
        static motion_segment_t segs[128];

        /* Labirinto sem paredes para área aberta / cenário cego total, e com paredes reais no 1 */
        const bool with_walls = (sc == SCENARIO_NO_APDS_IN_MAZE) || (sc == SCENARIO_NO_ENCODERS_WITH_MODEL);
        if (with_walls) {
            prv_build_ground_truth_maze(&map, 6U, true);
            /* Se sem APDS-9960, zera todas as paredes internas no conhecimento do robô inicialmente */
            if (sc == SCENARIO_NO_APDS_IN_MAZE) {
                prv_init_clean_maze(&map, 6U, GOAL_MODE_CENTER);
            }
        } else {
            /* Pista totalmente aberta: inclusive limpa bordas para simular local aberto sem piso fechado */
            prv_init_clean_maze(&map, 6U, GOAL_MODE_CENTER);
            for (uint8_t x = 0U; x < 6U; x++) {
                for (uint8_t y = 0U; y < 6U; y++) {
                    map.grid[x][y].walls_mask = 0U;
                    map.grid[x][y].known_mask = 0U;
                }
            }
        }

        uint32_t seq = 1U;
        uint16_t seg_count = 0U;
        const bool optimistic = !with_walls || (sc == SCENARIO_NO_APDS_IN_MAZE);

        /* Gera melhor rota ortogonal rumo à chegada */
        const esp_err_t d_err = solver_dijkstra_weighted(&map, 0U, 0U, DIR_NORTH,
                                                         map.goal_cells, map.goal_count,
                                                         optimistic, &path);
        TEST_ASSERT(d_err == ESP_OK, "Cenario %d (%s): Dijkstra falhou", sc, names[sc]);

        const esp_err_t c_err = trajectory_compile_path(&map, &path, PROFILE_EXPLORE, 0.80f,
                                                        &seq, segs, 128U, &seg_count);
        TEST_ASSERT(c_err == ESP_OK && seg_count > 0U, "Cenario %d (%s): compilacao falhou", sc, names[sc]);

        /* Simula execução física da rota até a meta validando o modo degradado específico */
        double x_mm = 90.0;
        double y_mm = 90.0;
        double theta = 0.5 * TEST_PI;
        bool nan_found = false;

        for (uint16_t k = 0U; k < seg_count; k++) {
            const motion_segment_t *seg = &segs[k];
            TEST_ASSERT(seg->type != SEG_ARC_90 && seg->type != SEG_ARC_180 &&
                        seg->type != SEG_DIAG_45 && seg->type != SEG_DIAG_135,
                        "Cenario %d: segmento de curva em arco proibido", sc);
            if (!isfinite(seg->length_mm) || !isfinite(seg->target_heading_rad)) {
                nan_found = true;
                break;
            }
            if (seg->type == SEG_PIVOT) {
                theta = (double)seg->target_heading_rad;
            } else {
                double dist = (double)seg->length_mm;
                if ((sc == SCENARIO_NO_ENCODERS_WITH_MODEL) || (sc == SCENARIO_BLIND_ALL_ABSENT_OPEN)) {
                    /* Simula propagação via modelo invertido `ml_rls_predict_vel_mm_s` sem encoders */
                    const float u_cruise = ml_rls_predict_ff(ML_MOTOR_LEFT, 220.0f, 0.0f);
                    const float v_pred = ml_rls_predict_vel_mm_s(ML_MOTOR_LEFT, u_cruise);
                    if (!isfinite(v_pred) || (fabsf(v_pred - 220.0f) > 25.0f)) {
                        nan_found = true;
                    }
                    const double t_seg = (double)seg->length_mm / (double)v_pred;
                    dist = (double)v_pred * t_seg;
                }
                x_mm += dist * cos(theta);
                y_mm += dist * sin(theta);
            }
        }

        const uint8_t end_x = (uint8_t)floor(x_mm / (double)MAZE_CELL_SIZE_MM);
        const uint8_t end_y = (uint8_t)floor(y_mm / (double)MAZE_CELL_SIZE_MM);
        const bool reached_goal = !nan_found && prv_is_goal_cell(&map, end_x, end_y);

        printf("  -> Cenario %d (%s): segs=%u -> chegada (%u,%u) OK=%d\n",
               sc, names[sc], (unsigned)seg_count, (unsigned)end_x, (unsigned)end_y, reached_goal ? 1 : 0);

        TEST_ASSERT(reached_goal, "Cenario %d (%s) nao atingiu a chegada (%u,%u)",
                    sc, names[sc], (unsigned)end_x, (unsigned)end_y);
    }
}

/* ============================================================================
 * SUÍTE 9: Polaridade dos Motores 100:1 e Variação Suave + PID Macio em Curvas 90°
 * ========================================================================== */

/**
 * @brief Valida a correção de sentido para a caixa N20 100:1, a redução progressiva
 *        de velocidade linear antes/depois de curvas de 90° e a resposta em malha
 *        fechada do perfil angular S-curve + PID suavizado no pivô de 90°.
 */
static void test_suite9_motor_polarity_and_smooth_90_pivots(void)
{
    printf("[Suite 9] Polaridade motores N20 100:1 e suavidade S-curve/PID em pivos 90 deg...\n");

    /* 1. Valida constantes de inversão lógica de motor e encoder para caixa 100:1 */
    TEST_ASSERT(MOTOR_LEFT_DIR_SIGN == -1.0f && MOTOR_RIGHT_DIR_SIGN == -1.0f,
                "MOTOR_*_DIR_SIGN deve compensar caixa 100:1 invertida (-1.0f)");
    TEST_ASSERT(ENC_LEFT_DIR_SIGN == -1 && ENC_RIGHT_DIR_SIGN == -1,
                "ENC_*_DIR_SIGN deve acompanhar a inversao (-1) para +ticks em +X");

    /* Modelo físico da planta invertida (caixa 100:1 inverte eixo de saída vs induzido) */
    const double gearbox_phys_sign = -1.0;
    const double enc_phys_sign = -1.0;
    const double u_fwd = 0.45;
    const double u_hw_l = u_fwd * (double)MOTOR_LEFT_DIR_SIGN;
    const double u_hw_r = u_fwd * (double)MOTOR_RIGHT_DIR_SIGN;
    const double wheel_vel_l = gearbox_phys_sign * u_hw_l * 400.0;
    const double wheel_vel_r = gearbox_phys_sign * u_hw_r * 400.0;
    const double enc_signed_l = (enc_phys_sign * wheel_vel_l) * (double)ENC_LEFT_DIR_SIGN;
    const double enc_signed_r = (enc_phys_sign * wheel_vel_r) * (double)ENC_RIGHT_DIR_SIGN;
    TEST_ASSERT((wheel_vel_l > 0.0) && (wheel_vel_r > 0.0) &&
                (enc_signed_l > 0.0) && (enc_signed_r > 0.0),
                "Realimentacao fisica apos compensacao 100:1 incoerente");

    /* Rotação anti-horária (+omega): u_left < 0, u_right > 0 -> omega físico > 0 */
    const double u_turn_l = -0.30 * (double)MOTOR_LEFT_DIR_SIGN;
    const double u_turn_r = +0.30 * (double)MOTOR_RIGHT_DIR_SIGN;
    const double v_turn_l = gearbox_phys_sign * u_turn_l * 400.0;
    const double v_turn_r = gearbox_phys_sign * u_turn_r * 400.0;
    const double w_phys = (v_turn_r - v_turn_l) / (double)TRACK_WIDTH_MM_DEFAULT;
    TEST_ASSERT((w_phys > 1.0) && (v_turn_r > 0.0) && (v_turn_l < 0.0),
                "Polaridade diferencial anti-horaria incoerente (w=%.2f)", w_phys);

    /* 2. Valida variação de velocidade em retas curtas/saídas de curvas de 90° no planejador */
    maze_map_t map;
    prv_init_clean_maze(&map, 6U, GOAL_MODE_CENTER);

    /* Trecho reto curto de 1 célula entre dois pivôs: (0,0)->(0,1)->(1,1)->(1,2)->(2,2) */
    maze_path_t path;
    memset(&path, 0, sizeof(path));
    const uint8_t cells[5][2] = { {0, 0}, {0, 1}, {1, 1}, {1, 2}, {2, 2} };
    const maze_dir_t dirs[5]  = { DIR_NORTH, DIR_EAST, DIR_NORTH, DIR_EAST, DIR_EAST };
    path.length = 5U;
    for (int i = 0; i < 5; i++) {
        path.cells[i][0] = cells[i][0];
        path.cells[i][1] = cells[i][1];
        path.dirs[i] = dirs[i];
    }

    motion_segment_t segs[32];
    uint16_t count = 0U;
    uint32_t seq = 1U;
    TEST_ASSERT(trajectory_compile_path(&map, &path, PROFILE_FAST_RUN, 0.85f,
                                        &seq, segs, 32U, &count) == ESP_OK,
                "Compilacao FAST_RUN p/ curvas suaves falhou");

    int soft_turn_straights = 0;
    for (uint16_t i = 0U; i < count; i++) {
        if ((segs[i].type == SEG_STRAIGHT) && (i > 0U) && (segs[i].length_mm <= (1.25f * MAZE_CELL_SIZE_MM))) {
            TEST_ASSERT(segs[i].v_max_mm_s <= (FAST_V_TURN_90_MM_S + 0.1f),
                        "Reta curta entre curvas excedeu FAST_V_TURN_90_MM_S (%.1f)",
                        (double)segs[i].v_max_mm_s);
            TEST_ASSERT(segs[i].a_dec_mm_s2 < FAST_DECEL_MM_S2 &&
                        segs[i].a_acc_mm_s2 < FAST_ACCEL_MM_S2,
                        "Rampas de entrada/saida de curva nao foram suavizadas");
            soft_turn_straights++;
        }
    }
    TEST_ASSERT(soft_turn_straights >= 2,
                "Esperados pelo menos 2 trechos curtos suavizados ao redor de pivos (%d)",
                soft_turn_straights);

    /* Valida também passo unitário de exploração dobrando a esquina */
    motion_segment_t estep[6];
    uint16_t ecount = 0U;
    TEST_ASSERT(trajectory_build_explore_step(&map, 0U, 1U, DIR_NORTH, 1U, 1U, DIR_EAST,
                                              90.0f, 230.0f, 220.0f, false, false,
                                              &seq, estep, 6U, &ecount) == ESP_OK,
                "Explore step em curva 90 falhou");
    TEST_ASSERT(ecount == 3U &&
                estep[0].type == SEG_STRAIGHT && estep[0].v_max_mm_s <= (EXPLORE_V_TURN_MM_S + 0.1f) &&
                estep[1].type == SEG_PIVOT &&
                estep[2].type == SEG_STRAIGHT && estep[2].v_max_mm_s <= (EXPLORE_V_TURN_MM_S + 0.1f),
                "Passo de curva Explore deve reduzir velocidade na entrada e saida para <= %.1f mm/s",
                (double)EXPLORE_V_TURN_MM_S);

    /* 3. Simulação em malha fechada 1 kHz do perfil S-curve + PID suavizado em pivô de +90° */
    TEST_ASSERT(ml_adaptive_init(MU_FLOOR_DEFAULT) == ESP_OK, "ml_adaptive_init falhou");
    ml_adaptive_reset(MU_FLOOR_DEFAULT);

    for (int mode_idx = 0; mode_idx < 2; mode_idx++) {
        const float omega_piv_max = (mode_idx == 0) ? EXPLORE_PIVOT_OMEGA_MAX_RAD_S : FAST_PIVOT_OMEGA_MAX_RAD_S;
        const float alpha_piv_max = (mode_idx == 0) ? EXPLORE_PIVOT_ALPHA_MAX_RAD_S2 : FAST_PIVOT_ALPHA_MAX_RAD_S2;
        const float target_th = 0.5f * (float)TEST_PI;
        const float dt = CTRL_LOOP_DT_S;
        const float half_track = 0.5f * TRACK_WIDTH_MM_DEFAULT;

        float theta = 0.0f;
        float v_l = 0.0f, v_r = 0.0f;
        float omega_meas = 0.0f, prev_w = 0.0f, dw_lpf = 0.0f;
        float omega_ref = 0.0f, alpha_ref = 0.0f;
        float int_w = 0.0f;
        float prev_vr = 0.0f, a_ref_r_lpf = 0.0f;
        float max_w_obs = 0.0f, max_th_obs = 0.0f;
        float first_step_w = 0.0f;
        uint32_t settle_ms = 0U;

        for (int ms = 0; ms < 2500; ms++) {
            const float e_th = target_th - theta;
            const float abs_e = fabsf(e_th);
            if ((abs_e <= 0.016f) && (fabsf(omega_meas) < 0.18f)) {
                settle_ms++;
                if (settle_ms >= 20U) {
                    break;
                }
            } else {
                settle_ms = 0U;
            }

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
                const float u_prog = fminf(1.0f, fmaxf(0.0f, 1.0f - (abs_e / target_th)));
                const float w_start = PIVOT_MIN_START_OMEGA_RAD_S +
                                      ((omega_piv_max - PIVOT_MIN_START_OMEGA_RAD_S) *
                                       sinf(0.5f * (float)TEST_PI * fminf(1.0f, u_prog / 0.25f)));
                const float d_avail = fmaxf(0.0f, abs_e - 0.008f - (0.045f * fabsf(omega_ref)));
                const float w_brk = sqrtf(2.0f * alpha_brk * d_avail);
                w_mag = fminf(omega_piv_max, fminf(w_start, w_brk));
            }
            const float w_goal = (e_th >= 0.0f) ? w_mag : -w_mag;
            const float err_w_cmd = w_goal - omega_ref;
            const float abs_ew = fabsf(err_w_cmd);
            const bool braking_or_reversing = (fabsf(w_goal) < fabsf(omega_ref)) || ((w_goal * omega_ref) < 0.0f);
            const float j_step = braking_or_reversing ? (2.0f * PIVOT_JERK_MAX_RAD_S3) : PIVOT_JERK_MAX_RAD_S3;

            if ((abs_ew < (alpha_piv_max * dt * 0.5f)) && (fabsf(alpha_ref) < (j_step * dt * 2.0f))) {
                omega_ref = w_goal;
                alpha_ref = 0.0f;
            } else {
                const float a_mag = fminf(alpha_piv_max, sqrtf(2.0f * j_step * abs_ew));
                const float a_des = (err_w_cmd >= 0.0f) ? a_mag : -a_mag;
                const float da = j_step * dt;
                alpha_ref = (alpha_ref < a_des) ? fminf(a_des, alpha_ref + da) : fmaxf(a_des, alpha_ref - da);
                if (alpha_ref > alpha_piv_max) { alpha_ref = alpha_piv_max; }
                if (alpha_ref < -alpha_piv_max) { alpha_ref = -alpha_piv_max; }
                omega_ref += alpha_ref * dt;
                if (omega_ref > omega_piv_max) { omega_ref = omega_piv_max; }
                if (omega_ref < -omega_piv_max) { omega_ref = -omega_piv_max; }
            }
            if (ms == 0) {
                first_step_w = fabsf(omega_ref);
            }

            /* PID angular suavizado idêntico ao de motion_ctrl.c */
            const float dw_raw = (omega_meas - prev_w) / dt;
            prev_w = omega_meas;
            dw_lpf += 0.200852f * (dw_raw - dw_lpf);
            const float e_w = omega_ref - omega_meas;
            const float u_ang = (KP_OMEGA_INIT * PIVOT_PID_KP_SCALE) * e_w +
                                int_w -
                                (KD_OMEGA_INIT * PIVOT_PID_KD_SCALE) * dw_lpf;

            const float vr_ref = half_track * omega_ref;
            a_ref_r_lpf += 0.200852f * (((vr_ref - prev_vr) / dt) - a_ref_r_lpf);
            prev_vr = vr_ref;

            const float u_ff_r = ml_rls_predict_ff(ML_MOTOR_RIGHT, vr_ref, a_ref_r_lpf);
            const float u_ff_l = ml_rls_predict_ff(ML_MOTOR_LEFT, -vr_ref, -a_ref_r_lpf);
            const float u_r = fminf(MOTOR_PWM_MAX_DUTY, fmaxf(-MOTOR_PWM_MAX_DUTY, u_ff_r + u_ang));
            const float u_l = fminf(MOTOR_PWM_MAX_DUTY, fmaxf(-MOTOR_PWM_MAX_DUTY, u_ff_l - u_ang));
            const float u_ang_sat = 0.5f * (u_r - u_l) - 0.5f * (u_ff_r - u_ff_l);
            int_w += ((KI_OMEGA_INIT * PIVOT_PID_KI_SCALE) * e_w + 12.0f * (u_ang_sat - u_ang)) * dt;

            /* Planta eletromecânica N20 100:1 (incluindo atrito estático + constante de tempo 32 ms) */
            const float v_ss_l = ml_rls_predict_vel_mm_s(ML_MOTOR_LEFT, u_l);
            const float v_ss_r = ml_rls_predict_vel_mm_s(ML_MOTOR_RIGHT, u_r);
            v_l += (v_ss_l - v_l) * (dt / 0.032f);
            v_r += (v_ss_r - v_r) * (dt / 0.032f);
            omega_meas = (v_r - v_l) / TRACK_WIDTH_MM_DEFAULT;
            theta += omega_meas * dt;
            if (fabsf(omega_meas) > max_w_obs) { max_w_obs = fabsf(omega_meas); }
            if (theta > max_th_obs) { max_th_obs = theta; }
        }

        const double err_deg = fabs((double)(target_th - theta)) * TEST_RAD2DEG;
        const double over_deg = fmax(0.0, (double)(max_th_obs - target_th) * TEST_RAD2DEG);
        printf("  -> Pivo 90 (%s): w(1ms)=%.5f rad/s | pico=%.2f rad/s | erro=%.2f deg | overshoot=%.2f deg\n",
               (mode_idx == 0) ? "EXPLORE" : "FAST",
               (double)first_step_w, (double)max_w_obs, err_deg, over_deg);

        TEST_ASSERT(first_step_w < 0.05f, "Partida do pivo gerou degrau brusco (w=%.4f)", (double)first_step_w);
        TEST_ASSERT(max_w_obs <= (omega_piv_max + 0.12f), "Pico angular excedeu teto suave");
        TEST_ASSERT(err_deg < 1.0 && over_deg < 1.0,
                    "Pivo 90 nao assentou suavemente (err=%.2f over=%.2f deg)", err_deg, over_deg);
    }
}

/* ============================================================================
 * Ponto de Entrada Principal da Suíte de Testes
 * ========================================================================== */

/* ============================================================================
 * SUÍTE 10: Detecção Colisão/Patinagem, Buracos (a_z), ZUPT e Cross-Track Aberto
 * ========================================================================== */

static void test_suite10_collision_slip_bump_zupt_and_open_ct(void)
{
    printf("[Suite 10] Colisao, patinagem, buraco vertical, ZUPT e seguimento CT sem paredes...\n");

    /* 10A. Filtro ML anti-spike + conservação integral de guinada durante impacto contínuo */
    ml_heading_vib_filter_t filt;
    ml_heading_vib_init(&filt);
    const float a_zero[3] = {0.0f, 0.0f, 0.0f};
    const float w_zero[3] = {0.0f, 0.0f, 0.0f};
    ml_heading_vib_out_t vout = {0};

    for (int i = 0; i < 60; i++) {
        ml_heading_vib_step(&filt, a_zero, w_zero, 0.001f, false, &vout);
    }

    /* Glitch de 1 ms (+6.5 rad/s): deve ser suprimido e congelar adaptação de bias */
    const float w_glitch[3] = {0.0f, 0.0f, 6.5f};
    ml_heading_vib_step(&filt, a_zero, w_glitch, 0.001f, false, &vout);
    TEST_ASSERT(vout.bias_freeze, "Glitch de 1 amostra deve congelar bias_wz no EKF");
    TEST_ASSERT(fabsf(vout.omega_ekf_rad_s) < 1.0f,
                "Glitch de 1 amostra suprimido na saida EKF (ekf=%.3f rad/s)",
                (double)vout.omega_ekf_rad_s);

    for (int i = 0; i < 30; i++) {
        ml_heading_vib_step(&filt, a_zero, w_zero, 0.001f, false, &vout);
    }

    /* Impacto multi-amostra real (8 ms a +0.50 rad/s = +0.0040 rad): deve conservar integral */
    const float w_impact[3] = {0.0f, 0.0f, 0.50f};
    float int_ekf_rad = 0.0f;
    const float int_raw_rad = 8.0f * 0.50f * 0.001f;
    for (int i = 0; i < 8; i++) {
        ml_heading_vib_step(&filt, a_zero, w_impact, 0.001f, false, &vout);
        int_ekf_rad += vout.omega_ekf_rad_s * 0.001f;
    }
    for (int i = 0; i < 35; i++) {
        ml_heading_vib_step(&filt, a_zero, w_zero, 0.001f, false, &vout);
        int_ekf_rad += vout.omega_ekf_rad_s * 0.001f;
    }
    TEST_ASSERT(fabsf(int_ekf_rad - int_raw_rad) < 0.0008f,
                "Integral angular preservada em impacto continuo (ekf=%.5f vs raw=%.5f rad)",
                (double)int_ekf_rad, (double)int_raw_rad);

    /* 10B. Buraco vertical no piso (a_body_z > limiar): protege theta_3D e congela b_wz mesmo com w_enc espúrio */
    kin_fusion_ctx_t kf_bump;
    kin_fusion_init(&kf_bump, 90.0f, 90.0f, (float)(TEST_PI * 0.5));
    kin_fusion_in_t kin = {
        .dt_s = 0.001f,
        .has_imu = true,
        .imu_fresh = true,
        .a_cm_x_m_s2 = 0.0f,
        .a_cm_y_m_s2 = 0.0f,
        .a_body_z_m_s2 = 0.0f,
        .w_body_z_rad_s = 0.0f,
        .vib_level = 0.05f,
        .r_gyro_scale = 1.0f,
        .r_accel_scale = 1.0f,
        .bias_freeze = false,
        .has_any_enc = true,
        .has_enc_l = true,
        .has_enc_r = true,
        .enc_step_valid = true,
        .ds_enc_step_mm = 0.26f,
        .delta_ticks_abs = 6U,
        .enc_vel_valid = true,
        .v_enc_mm_s = 260.0f,
        .w_enc_rad_s = 0.0f,
        .enc_vel_dt_s = 0.001f,
        .has_model_fallback = false,
        .u_avg_cmd = 0.40f,
        .motors_idle = false,
        .static_state = false,
        .turn_gating = false,
        .is_recovery_back = false,
        .front_wall_close = false
    };
    kin_fusion_out_t kout = {0};

    for (int i = 0; i < 80; i++) {
        kin_fusion_step(&kf_bump, &kin, &kout);
    }
    const float theta_pre_bump = kf_bump.x[2];
    const float bwz_pre_bump = kf_bump.x[5];

    /* Passagem por buraco de 15 ms com picos em a_body_z e w_enc espúrio de +3.2 rad/s */
    kin.a_body_z_m_s2 = 6.5f;
    kin.w_body_z_rad_s = 0.02f;
    kin.w_enc_rad_s = 3.20f;
    kin.bias_freeze = true;
    bool bump_seen = false;
    for (int i = 0; i < 15; i++) {
        kin_fusion_step(&kf_bump, &kin, &kout);
        if (kout.bump_detected) {
            bump_seen = true;
        }
    }
    TEST_ASSERT(bump_seen, "Buraco vertical (|a_z|=6.5 m/s^2) deve ativar bump_detected");
    TEST_ASSERT(fabsf(kf_bump.x[5] - bwz_pre_bump) < 1e-4f,
                "Bias b_wz congelado durante buraco (delta=%.6f rad/s)",
                (double)fabsf(kf_bump.x[5] - bwz_pre_bump));
    TEST_ASSERT(fabsf(kf_bump.x[2] - theta_pre_bump) < 0.015f,
                "w_enc espurio (3.2 rad/s) no buraco nao deve desorientar theta_3D (delta=%.4f rad)",
                (double)fabsf(kf_bump.x[2] - theta_pre_bump));

    /* 10C. Convergência cross-track (CT_GAIN_K_OPEN) em pista sem paredes */
    float open_x = 102.0f; /* +12 mm fora do eixo X=90.0 mm */
    float open_th = (float)(TEST_PI * 0.5);
    const float open_v = 240.0f;
    const float open_ux = 0.0f;
    const float open_uy = 1.0f;
    for (int i = 0; i < 1500; i++) {
        const float e_ct = (open_x - 90.0f) * open_uy - (0.0f) * open_ux;
        float theta_ct = atanf((CT_GAIN_K_OPEN * e_ct) / fmaxf(open_v, CT_SOFT_VEL_MM_S));
        if (theta_ct > CT_MAX_ANGLE_RAD) theta_ct = CT_MAX_ANGLE_RAD;
        if (theta_ct < -CT_MAX_ANGLE_RAD) theta_ct = -CT_MAX_ANGLE_RAD;
        const float theta_ref = (float)(TEST_PI * 0.5) + theta_ct;
        float err_th = theta_ref - open_th;
        while (err_th > (float)TEST_PI) err_th -= (float)(2.0 * TEST_PI);
        while (err_th < -(float)TEST_PI) err_th += (float)(2.0 * TEST_PI);
        open_th += 12.0f * err_th * 0.001f;
        open_x += open_v * cosf(open_th) * 0.001f;
    }
    TEST_ASSERT(fabsf(open_x - 90.0f) < 1.0f,
                "Controle cross-track sem paredes converge ao centro (|e_ct|=%.2f mm < 1.0 mm)",
                (double)fabsf(open_x - 90.0f));

    /* 10D-1. Detecção de patinagem longitudinal pura (rodas disparam, IMU quase parada, sem parede frontal) */
    kin_fusion_ctx_t kf_slip;
    kin_fusion_init(&kf_slip, 90.0f, 180.0f, (float)(TEST_PI * 0.5));
    kin.a_body_z_m_s2 = 0.0f;
    kin.w_body_z_rad_s = 0.0f;
    kin.w_enc_rad_s = 0.0f;
    kin.bias_freeze = false;
    kin.v_enc_mm_s = 240.0f;
    kin.ds_enc_step_mm = 0.24f;
    kin.u_avg_cmd = 0.45f;
    kin.front_wall_close = false;
    for (int i = 0; i < 60; i++) {
        kin_fusion_step(&kf_slip, &kin, &kout);
    }

    bool slip_seen = false;
    bool false_col_on_slip = false;
    kin.u_avg_cmd = 0.75f;
    kin.a_cm_x_m_s2 = 0.15f;
    for (int i = 0; i < 80; i++) {
        kin.v_enc_mm_s = 240.0f + ((float)(i + 1) * 4.5f); /* +4.5 m/s^2 no encoder */
        kin.ds_enc_step_mm = kin.v_enc_mm_s * 0.001f;
        kin_fusion_step(&kf_slip, &kin, &kout);
        if (kout.slip_detected) slip_seen = true;
        if (kout.collision_detected) false_col_on_slip = true;
    }
    TEST_ASSERT(slip_seen && !false_col_on_slip,
                "Patinagem pura deve acusar slip_detected sem falso alarme de colisao (slip=%d, col=%d)",
                (int)slip_seen, (int)false_col_on_slip);

    /* 10D-2. Detecção rápida (< 30 ms) de colisão em parede com wheelspin */
    kin_fusion_ctx_t kf_col;
    kin_fusion_init(&kf_col, 90.0f, 250.0f, (float)(TEST_PI * 0.5));
    kin.u_avg_cmd = 0.45f;
    kin.a_cm_x_m_s2 = 0.0f;
    kin.v_enc_mm_s = 240.0f;
    kin.ds_enc_step_mm = 0.24f;
    kin.front_wall_close = false;
    for (int i = 0; i < 60; i++) {
        kin_fusion_step(&kf_col, &kin, &kout);
    }

    int detect_ms = -1;
    kin.u_avg_cmd = 0.55f;
    kin.a_cm_x_m_s2 = -9.5f;   /* Impacto frontal severo na parede */
    kin.v_enc_mm_s = 320.0f;   /* Rodas continuam patinando contra a parede! */
    kin.ds_enc_step_mm = 0.32f;
    kin.front_wall_close = true;
    for (int ms = 1; ms <= 30; ms++) {
        kin_fusion_step(&kf_col, &kin, &kout);
        if (kout.collision_detected && (detect_ms < 0)) {
            detect_ms = ms;
        }
    }
    TEST_ASSERT((detect_ms >= 1) && (detect_ms < 30),
                "Colisao com wheelspin detectada em %d ms (< 30 ms exigidos)",
                detect_ms);

    /* 10E. ZUPT oportunístico: zera velocidade residual e refina b_ax / b_wz sem derivar posição */
    kin_fusion_ctx_t kf_zupt;
    kin_fusion_init(&kf_zupt, 90.0f, 90.0f, (float)(TEST_PI * 0.5));
    kf_zupt.x[3] = 4.0f;
    kf_zupt.x[4] = 0.03f;

    const kin_fusion_in_t kin_stop = {
        .dt_s = 0.001f,
        .has_imu = true,
        .imu_fresh = true,
        .a_cm_x_m_s2 = 0.26f,
        .a_cm_y_m_s2 = 0.0f,
        .a_body_z_m_s2 = 0.0f,
        .w_body_z_rad_s = 0.022f,
        .vib_level = 0.01f,
        .r_gyro_scale = 1.0f,
        .r_accel_scale = 1.0f,
        .bias_freeze = false,
        .has_any_enc = true,
        .has_enc_l = true,
        .has_enc_r = true,
        .enc_step_valid = true,
        .ds_enc_step_mm = 0.0f,
        .delta_ticks_abs = 0U,
        .enc_vel_valid = true,
        .v_enc_mm_s = 0.0f,
        .w_enc_rad_s = 0.0f,
        .enc_vel_dt_s = 0.001f,
        .has_model_fallback = false,
        .u_avg_cmd = 0.0f,
        .motors_idle = true,
        .static_state = true,
        .turn_gating = false,
        .is_recovery_back = false,
        .front_wall_close = false
    };
    for (int i = 0; i < 150; i++) {
        kin_fusion_step(&kf_zupt, &kin_stop, &kout);
    }
    TEST_ASSERT(kout.zupt_active, "ZUPT oportunistico deve ativar apos ZUPT_HOLD_MS de repouso");
    TEST_ASSERT(fabsf(kf_zupt.x[3]) < 0.05f,
                "ZUPT deve zerar velocidade linear (v=%.4f mm/s)", (double)kf_zupt.x[3]);
    TEST_ASSERT(kf_zupt.accel_bias_x_m_s2 > 0.10f,
                "ZUPT deve calibrar bias b_ax residual (b_ax=%.4f m/s^2)",
                (double)kf_zupt.accel_bias_x_m_s2);
    TEST_ASSERT(kf_zupt.x[5] > 0.008f,
                "ZUPT deve refinar bias giroscopio b_wz em repouso (b_wz=%.5f rad/s)",
                (double)kf_zupt.x[5]);
    TEST_ASSERT((fabsf(kf_zupt.x[0] - 90.0f) < 0.5f) && (fabsf(kf_zupt.x[1] - 90.0f) < 0.5f),
                "ZUPT deve manter posicao sem deriva por dupla integracao (x=%.2f, y=%.2f)",
                (double)kf_zupt.x[0], (double)kf_zupt.x[1]);
}

/* ============================================================================
 * SUÍTE 11: Relocalização Topológica HMM + Reconstrução Métrica APDS-9960
 * ========================================================================== */

static void test_suite11_topological_relocalization(void)
{
    printf("[Suite 11] Relocalizacao topologica HMM (6x6 e 16x16 sem encoders) + trava sem paredes...\n");

    /* 11A. Mapa 6x6 conhecido até a região do trajeto com erro odômico de 1 célula em X */
    maze_map_t map6;
    prv_init_clean_maze(&map6, 6U, GOAL_MODE_CENTER);
    /* Corredor (0,0)->(0,1)->(0,2) dobrando Leste para (1,2)->(2,2) com canto em (2,2) */
    prv_set_wall_sym(&map6, 0U, 0U, DIR_EAST);
    prv_set_wall_sym(&map6, 0U, 1U, DIR_EAST);
    prv_set_wall_sym(&map6, 0U, 2U, DIR_NORTH);
    prv_set_wall_sym(&map6, 1U, 2U, DIR_NORTH);
    prv_set_wall_sym(&map6, 1U, 2U, DIR_SOUTH);
    prv_set_wall_sym(&map6, 2U, 2U, DIR_NORTH);
    prv_set_wall_sym(&map6, 2U, 2U, DIR_EAST);
    for (uint8_t x = 0U; x <= 2U; x++) {
        for (uint8_t y = 0U; y <= 2U; y++) {
            map6.grid[x][y].known_mask = WALL_ALL;
            map6.grid[x][y].visited_count = 1U;
        }
    }

    maze_reloc_t reloc6;
    maze_reloc_reset(&reloc6, 6U, 0U, 0U);
    maze_reloc_update_ir(&reloc6, &map6, DIR_NORTH, true, false, true, true, true, true);
    maze_reloc_predict_move(&reloc6, &map6, DIR_NORTH, false); /* (0,1) */
    maze_reloc_update_ir(&reloc6, &map6, DIR_NORTH, true, false, true, true, true, true);
    maze_reloc_predict_move(&reloc6, &map6, DIR_NORTH, false); /* (0,2) */
    maze_reloc_update_ir(&reloc6, &map6, DIR_NORTH, true, true, true, true, true, false);
    maze_reloc_predict_move(&reloc6, &map6, DIR_EAST, false);  /* (1,2) */
    maze_reloc_update_ir(&reloc6, &map6, DIR_EAST, true, false, true, true, true, true);
    maze_reloc_predict_move(&reloc6, &map6, DIR_EAST, true);   /* (2,2) após anomalia! */
    /* Em (2,2) virado para DIR_EAST: frente=Leste(1), esquerda=Norte(1), direita=Sul(0) */
    maze_reloc_update_ir(&reloc6, &map6, DIR_EAST, true, true, true, true, true, false);

    /* Posição real dentro de (2,2): centro (450, 450) + (+3.2, -2.5) mm => (453.2, 447.5).
     * Borda interna da parede em (2,2) fica em 3*180 - half_wall. */
    const float half_wall = 0.5f * MAZE_WALL_THICKNESS_MM;
    const float true_x6 = ((2.0f + 0.5f) * MAZE_CELL_SIZE_MM) + 3.2f;
    const float true_y6 = ((2.0f + 0.5f) * MAZE_CELL_SIZE_MM) - 2.5f;
    const float d_front_c6 = ((3.0f * MAZE_CELL_SIZE_MM) - half_wall) - true_x6;
    const float d_left_c6  = ((3.0f * MAZE_CELL_SIZE_MM) - half_wall) - true_y6;

    maze_reloc_result_t res6 = {0};
    const bool ok6 = maze_reloc_evaluate(&reloc6, &map6, 1U, 2U, DIR_EAST,
                                         d_front_c6, true,
                                         d_left_c6, true,
                                         250.0f, false,
                                         true, &res6);
    TEST_ASSERT(ok6 && res6.pose_corrected,
                "Relocalizador HMM deve corrigir erro odometrico de 1 celula em 6x6 (conf=%.2f, margin=%.2f)",
                (double)res6.confidence, (double)res6.margin);
    TEST_ASSERT((res6.best_x == 2U) && (res6.best_y == 2U),
                "Celula relocalizada esperada (2,2), obtida (%u,%u)",
                (unsigned)res6.best_x, (unsigned)res6.best_y);
    TEST_ASSERT((fabsf(res6.fix_x_mm - true_x6) < 5.0f) && (fabsf(res6.fix_y_mm - true_y6) < 5.0f),
                "Pose metrica reconstruida pelos APDS-9960 deve ficar < 5 mm (fix=(%.1f,%.1f) vs true=(%.1f,%.1f))",
                (double)res6.fix_x_mm, (double)res6.fix_y_mm, (double)true_x6, (double)true_y6);

    /* 11B. Mapa 16x16 com paredes distintas: recuperação de célula após deslize de 1 célula em Y */
    static maze_map_t map16;
    prv_init_clean_maze(&map16, 16U, GOAL_MODE_CENTER);
    prv_set_wall_sym(&map16, 0U, 0U, DIR_EAST);
    prv_set_wall_sym(&map16, 0U, 1U, DIR_EAST);
    prv_set_wall_sym(&map16, 0U, 2U, DIR_EAST);
    prv_set_wall_sym(&map16, 0U, 3U, DIR_NORTH);
    prv_set_wall_sym(&map16, 1U, 3U, DIR_NORTH);
    prv_set_wall_sym(&map16, 1U, 3U, DIR_EAST);
    for (uint8_t x = 0U; x <= 2U; x++) {
        for (uint8_t y = 0U; y <= 4U; y++) {
            map16.grid[x][y].known_mask = WALL_ALL;
            map16.grid[x][y].visited_count = 1U;
        }
    }

    maze_reloc_t reloc16;
    maze_reloc_reset(&reloc16, 16U, 0U, 0U);
    maze_reloc_update_ir(&reloc16, &map16, DIR_NORTH, true, false, true, true, true, true);
    maze_reloc_predict_move(&reloc16, &map16, DIR_NORTH, false); /* (0,1) */
    maze_reloc_update_ir(&reloc16, &map16, DIR_NORTH, true, false, true, true, true, true);
    maze_reloc_predict_move(&reloc16, &map16, DIR_NORTH, false); /* (0,2) */
    maze_reloc_update_ir(&reloc16, &map16, DIR_NORTH, true, false, true, true, true, true);
    maze_reloc_predict_move(&reloc16, &map16, DIR_NORTH, true);  /* (0,3) após buraco/patinagem */
    maze_reloc_update_ir(&reloc16, &map16, DIR_NORTH, true, true, true, true, true, false);

    const float true_x16 = (0.5f * MAZE_CELL_SIZE_MM) + 2.1f;
    const float true_y16 = (3.5f * MAZE_CELL_SIZE_MM) - 3.4f;
    const float d_front16 = ((4.0f * MAZE_CELL_SIZE_MM) - half_wall) - true_y16;
    const float d_left16  = true_x16 - half_wall;

    maze_reloc_result_t res16 = {0};
    const bool ok16 = maze_reloc_evaluate(&reloc16, &map16, 0U, 2U, DIR_NORTH,
                                          d_front16, true,
                                          d_left16, true,
                                          250.0f, false,
                                          true, &res16);
    TEST_ASSERT(ok16 && (res16.best_x == 0U) && (res16.best_y == 3U),
                "Relocalizacao 16x16 deve recuperar (0,3) a partir de estimativa (0,2) (obtido (%u,%u))",
                (unsigned)res16.best_x, (unsigned)res16.best_y);
    TEST_ASSERT((fabsf(res16.fix_x_mm - true_x16) < 5.0f) && (fabsf(res16.fix_y_mm - true_y16) < 5.0f),
                "Pose 16x16 reconstruida dentro de 5 mm (fix=(%.1f,%.1f) vs true=(%.1f,%.1f))",
                (double)res16.fix_x_mm, (double)res16.fix_y_mm, (double)true_x16, (double)true_y16);

    /* 11C. Pista 16x16 sem paredes: HMM nunca deve gerar teleporte falso */
    static maze_map_t open16;
    prv_build_ground_truth_maze(&open16, 16U, false);
    maze_reloc_t reloc_open;
    maze_reloc_reset(&reloc_open, 16U, 0U, 0U);
    maze_reloc_predict_move(&reloc_open, &open16, DIR_EAST, false);
    maze_reloc_update_ir(&reloc_open, &open16, DIR_EAST, true, false, true, false, true, true);
    maze_reloc_predict_move(&reloc_open, &open16, DIR_NORTH, false);
    maze_reloc_update_ir(&reloc_open, &open16, DIR_NORTH, true, false, true, false, true, false);
    maze_reloc_predict_move(&reloc_open, &open16, DIR_NORTH, true);
    maze_reloc_update_ir(&reloc_open, &open16, DIR_NORTH, true, false, true, false, true, false);

    maze_reloc_result_t res_open = {0};
    const bool ok_open = maze_reloc_evaluate(&reloc_open, &open16, 1U, 2U, DIR_NORTH,
                                             250.0f, false, 250.0f, false, 250.0f, false,
                                             true, &res_open);
    TEST_ASSERT(!ok_open && !res_open.pose_corrected,
                "Pista sem paredes nao deve disparar falso teleporte topologico (conf=%.2f, margin=%.2f)",
                (double)res_open.confidence, (double)res_open.margin);
}

/* ============================================================================
 * SUÍTE 12: Exploração Ótima Direcionada e Retorno Exato pela Melhor Rota
 * ========================================================================== */

static void test_suite12_optimal_explore_and_exact_return(void)
{
    printf("[Suite 12] Exploracao otima direcionada e retorno exato pela inversa da melhor rota...\n");

    /* 12A. 6x6 e 16x16 sem paredes: convergência imediata e retorno inverso exato <= 4 segmentos */
    static maze_map_t m6;
    prv_build_ground_truth_maze(&m6, 6U, false);
    m6.goal_confirmed = true;
    m6.fast_run_ready = true;

    maze_path_t best6 = {0};
    uint8_t exp_tx = 0U, exp_ty = 0U;
    bool ready6 = false;
    TEST_ASSERT(solver_check_optimality(&m6, 0U, 0U, DIR_NORTH, &best6, &exp_tx, &exp_ty, &ready6) == ESP_OK && ready6,
                "6x6 sem paredes deve confirmar otimalidade imediatamente sem exploracoes extras");

    maze_path_t ret6 = {0};
    const uint8_t g6_x = best6.cells[best6.length - 1U][0];
    const uint8_t g6_y = best6.cells[best6.length - 1U][1];
    TEST_ASSERT(solver_plan_return_path(&m6, &best6, g6_x, g6_y, DIR_EAST, &ret6) == ESP_OK,
                "solver_plan_return_path deve retornar ESP_OK em 6x6 aberto");
    bool exact_rev6 = (ret6.length == best6.length) && (ret6.length >= 2U);
    if (exact_rev6) {
        for (uint16_t k = 0U; k < ret6.length; k++) {
            const uint16_t rk = (uint16_t)(best6.length - 1U - k);
            if ((ret6.cells[k][0] != best6.cells[rk][0]) ||
                (ret6.cells[k][1] != best6.cells[rk][1])) {
                exact_rev6 = false;
                break;
            }
        }
    }
    TEST_ASSERT(exact_rev6, "Retorno 6x6 sem paredes deve inverter celula a celula a melhor rota");

    static maze_map_t m16;
    prv_build_ground_truth_maze(&m16, 16U, false);
    m16.goal_confirmed = true;
    m16.fast_run_ready = true;

    maze_path_t best16 = {0};
    bool ready16 = false;
    TEST_ASSERT(solver_check_optimality(&m16, 0U, 0U, DIR_NORTH, &best16, &exp_tx, &exp_ty, &ready16) == ESP_OK && ready16,
                "16x16 sem paredes deve confirmar otimalidade sem explorar outras rotas");

    maze_path_t ret16 = {0};
    const uint8_t g16_x = best16.cells[best16.length - 1U][0];
    const uint8_t g16_y = best16.cells[best16.length - 1U][1];
    TEST_ASSERT(solver_plan_return_path(&m16, &best16, g16_x, g16_y, DIR_EAST, &ret16) == ESP_OK,
                "solver_plan_return_path deve retornar ESP_OK em 16x16 aberto");

    bool exact_rev16 = (ret16.length == best16.length) && (ret16.length >= 2U);
    if (exact_rev16) {
        for (uint16_t k = 0U; k < ret16.length; k++) {
            const uint16_t rk = (uint16_t)(best16.length - 1U - k);
            if ((ret16.cells[k][0] != best16.cells[rk][0]) ||
                (ret16.cells[k][1] != best16.cells[rk][1])) {
                exact_rev16 = false;
                break;
            }
        }
    }
    TEST_ASSERT(exact_rev16, "Retorno 16x16 sem paredes deve ser o reverso exato da melhor rota (len=%u)",
                (unsigned)ret16.length);

    /* Compilação contínua do retorno em 16x16 aberto: apenas reta + pivo 90° + reta + parada (<= 4 segs) */
    motion_segment_t segs[128];
    uint16_t seg_cnt = 0U;
    uint32_t seq = 100U;
    TEST_ASSERT(trajectory_compile_path(&m16, &ret16, PROFILE_EXPLORE, 0.70f, &seq, segs, 128U, &seg_cnt) == ESP_OK,
                "trajectory_compile_path deve compilar o retorno 16x16 com sucesso");
    TEST_ASSERT((seg_cnt >= 2U) && (seg_cnt <= 4U),
                "Retorno continuo em 16x16 sem paredes deve usar <= 4 segmentos (obtido %u)",
                (unsigned)seg_cnt);

    uint8_t rnx = 0U, rny = 0U;
    maze_dir_t rnd = DIR_NORTH;
    TEST_ASSERT(solver_return_explore_step(&m16, 4U, 4U, DIR_WEST, &rnx, &rny, &rnd) == ESP_OK,
                "solver_return_explore_step deve sugerir passo valido em fast_run_ready");
    TEST_ASSERT((rnx + rny) < (4U + 4U),
                "Com fast_run_ready=true, retorno deve aproximar da largada sem desvios (para (%u,%u))",
                (unsigned)rnx, (unsigned)rny);

    /* 12B. 6x6 com paredes: identifica o no desconhecido mais proximo no caminho otimista (atalho)
     * e para de explorar imediatamente apos confirmar que o atalho nao melhora a rota conhecida */
    static maze_map_t m_short;
    prv_init_clean_maze(&m_short, 6U, GOAL_MODE_CENTER);
    m_short.goal_confirmed = true;
    /* Marca toda a grade como conhecida/cercada exceto a rota longa pela esquerda e o atalho inferior */
    for (uint8_t x = 0U; x < 6U; x++) {
        for (uint8_t y = 0U; y < 6U; y++) {
            m_short.grid[x][y].known_mask = WALL_ALL;
            m_short.grid[x][y].visited_count = 1U;
        }
    }
    /* Isola o corredor longo conhecido (0,0)->(0,4)->(2,4)->(2,3) das colunas internas */
    prv_set_wall_sym(&m_short, 0U, 1U, DIR_EAST);
    prv_set_wall_sym(&m_short, 0U, 2U, DIR_EAST);
    prv_set_wall_sym(&m_short, 0U, 3U, DIR_EAST);
    prv_set_wall_sym(&m_short, 1U, 4U, DIR_SOUTH);
    prv_set_wall_sym(&m_short, 2U, 4U, DIR_EAST);
    prv_set_wall_sym(&m_short, 1U, 3U, DIR_EAST);
    prv_set_wall_sym(&m_short, 1U, 2U, DIR_EAST);
    prv_set_wall_sym(&m_short, 1U, 1U, DIR_EAST);
    /* Deixa apenas uma célula desconhecida no atalho direto (1,0)->(2,0)->(2,1)->(2,2) */
    m_short.grid[2][1].known_mask = 0U;
    m_short.grid[2][1].visited_count = 0U;

    maze_path_t best_sh = {0};
    bool ready_sh = false;
    TEST_ASSERT(solver_check_optimality(&m_short, 0U, 0U, DIR_NORTH, &best_sh, &exp_tx, &exp_ty, &ready_sh) == ESP_OK,
                "solver_check_optimality deve executar em 6x6 com atalho oculto");
    TEST_ASSERT(!ready_sh, "Com atalho curto ainda desconhecido em (2,1), otimalidade deve aguardar verificacao");

    uint8_t unk_x = 0U, unk_y = 0U;
    TEST_ASSERT(solver_find_nearest_unknown_on_opt_path(&m_short, 0U, 0U, DIR_NORTH, 2U, 3U, &unk_x, &unk_y) == ESP_OK,
                "solver_find_nearest_unknown_on_opt_path deve localizar o no desconhecido do atalho");
    TEST_ASSERT((unk_x == 2U) && (unk_y == 1U),
                "Alvo de atalho esperado (2,1), obtido (%u,%u)",
                (unsigned)unk_x, (unsigned)unk_y);

    /* Revela que ha parede bloqueando o atalho entre (2,0) e (2,1): nao existe mais atalho melhor */
    prv_set_wall_sym(&m_short, 2U, 0U, DIR_NORTH);
    m_short.grid[2][1].known_mask = WALL_ALL;
    m_short.grid[2][1].visited_count = 1U;
    TEST_ASSERT(solver_check_optimality(&m_short, 0U, 0U, DIR_NORTH, &best_sh, &exp_tx, &exp_ty, &ready_sh) == ESP_OK && ready_sh,
                "Apos descartar atalho desconhecido, fast_run_ready deve convergir imediatamente");
}

int main(void)
{
    printf("========================================================================\n");
    printf(" SUÍTE DE VERIFICAÇÃO HOST C17 — MICROMOUSE MICRORATO (X TUR UFU 2026)  \n");
    printf(" N20 100:1 / 150 RPM (2800 CPR) | Margem +-5 mm | Pivôs Estritos 90 deg  \n");
    printf("========================================================================\n\n");

    test_suite1_imu_3d_arbitrary_pose();
    test_suite2_ml_anti_tremor_zero_ref_loss();
    test_suite3_long_wheel_metrology_2880mm();
    test_suite4_apds9960_lm_and_5mm_margin();
    test_suite5_strict_90_pivot_trajectories();
    test_suite6_turn_data_gating();
    test_suite7_closed_loop_xtur_6x6_and_16x16();
    test_suite8_open_field_and_degraded_sensors();
    test_suite9_motor_polarity_and_smooth_90_pivots();
    test_suite10_collision_slip_bump_zupt_and_open_ct();
    test_suite11_topological_relocalization();
    test_suite12_optimal_explore_and_exact_return();

    printf("\n========================================================================\n");
    printf(" RESUMO FINAL: %d verificacoes APROVADAS | %d FALHAS\n",
           g_checks_passed, g_checks_failed);
    printf("========================================================================\n");

    return (g_checks_failed == 0) ? 0 : 1;
}
