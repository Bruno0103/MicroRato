/**
 * @file imu_math.c
 * @brief Implementação da matemática pura de calibração 3D arbitrária da IMU,
 *        metrologia longa das rodas e ajuste óptico APDS-9960.
 */

#include "imu_math.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* ============================================================================
 * Helpers Vetoriais e Matriciais em Precisão Dupla/Simples
 * ========================================================================== */

static inline double prv_clampd(double v, double lo, double hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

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

static double prv_dot3d(const double a[3], const double b[3])
{
    return (a[0] * b[0]) + (a[1] * b[1]) + (a[2] * b[2]);
}

static double prv_norm3d(const double a[3])
{
    return sqrt(prv_dot3d(a, a));
}

static bool prv_normalize3d(double v[3])
{
    const double n = prv_norm3d(v);
    if (!isfinite(n) || (n < 1e-12)) {
        return false;
    }
    v[0] /= n;
    v[1] /= n;
    v[2] /= n;
    return true;
}

static void prv_cross3d(const double a[3], const double b[3], double out[3])
{
    out[0] = (a[1] * b[2]) - (a[2] * b[1]);
    out[1] = (a[2] * b[0]) - (a[0] * b[2]);
    out[2] = (a[0] * b[1]) - (a[1] * b[0]);
}

/**
 * @brief Extrai o autovetor unitário associado ao maior autovalor de uma matriz
 *        simétrica 3x3 usando o método clássico de rotações de Jacobi.
 * @note  Totalmente determinístico, sem dependências externas e imune a singularidades.
 */
static void prv_jacobi_principal_eigenvector_3x3(const double C_in[3][3],
                                                 double out_vec[3],
                                                 double *out_lambda1,
                                                 double *out_lambda2)
{
    double A[3][3];
    double V[3][3] = {
        {1.0, 0.0, 0.0},
        {0.0, 1.0, 0.0},
        {0.0, 0.0, 1.0}
    };
    memcpy(A, C_in, sizeof(A));

    /* 24 rotações de Jacobi garantem precisão de máquina em 3x3 simétrica */
    for (int iter = 0; iter < 24; iter++) {
        int p = 0;
        int q = 1;
        double max_off = fabs(A[0][1]);
        if (fabs(A[0][2]) > max_off) {
            max_off = fabs(A[0][2]);
            p = 0;
            q = 2;
        }
        if (fabs(A[1][2]) > max_off) {
            max_off = fabs(A[1][2]);
            p = 1;
            q = 2;
        }
        if (max_off < 1e-15) {
            break;
        }

        const double app = A[p][p];
        const double aqq = A[q][q];
        const double apq = A[p][q];
        const double tau = (aqq - app) / (2.0 * apq);
        const double t = (tau >= 0.0)
                             ? (1.0 / (tau + sqrt(1.0 + (tau * tau))))
                             : (-1.0 / (-tau + sqrt(1.0 + (tau * tau))));
        const double c = 1.0 / sqrt(1.0 + (t * t));
        const double s = t * c;

        A[p][p] = app - (t * apq);
        A[q][q] = aqq + (t * apq);
        A[p][q] = 0.0;
        A[q][p] = 0.0;

        for (int r = 0; r < 3; r++) {
            if ((r != p) && (r != q)) {
                const double arp = A[r][p];
                const double arq = A[r][q];
                A[r][p] = (c * arp) - (s * arq);
                A[p][r] = A[r][p];
                A[r][q] = (s * arp) + (c * arq);
                A[q][r] = A[r][q];
            }
            const double vrp = V[r][p];
            const double vrq = V[r][q];
            V[r][p] = (c * vrp) - (s * vrq);
            V[r][q] = (s * vrp) + (c * vrq);
        }
    }

    /* Ordena autovalores de forma decrescente para identificar o 1o e o 2o modos */
    int idx0 = 0;
    int idx1 = 1;
    if (A[1][1] > A[idx0][idx0]) {
        idx0 = 1;
        idx1 = 0;
    }
    if (A[2][2] > A[idx0][idx0]) {
        idx1 = idx0;
        idx0 = 2;
    } else if (A[2][2] > A[idx1][idx1]) {
        idx1 = 2;
    }

    out_vec[0] = V[0][idx0];
    out_vec[1] = V[1][idx0];
    out_vec[2] = V[2][idx0];
    (void)prv_normalize3d(out_vec);

    if (out_lambda1 != NULL) {
        *out_lambda1 = A[idx0][idx0];
    }
    if (out_lambda2 != NULL) {
        *out_lambda2 = A[idx1][idx1];
    }
}

/**
 * @brief Calcula a mediana de um vetor pequeno em double sem alterar o original.
 */
static double prv_median_small(const double *vals, uint16_t count)
{
    double tmp[IMU_MATH_WHEEL_MAX_BLOCKS];
    const uint16_t n = (count > IMU_MATH_WHEEL_MAX_BLOCKS) ? IMU_MATH_WHEEL_MAX_BLOCKS : count;
    if (n == 0U) {
        return 0.0;
    }
    memcpy(tmp, vals, (size_t)n * sizeof(double));
    for (uint16_t i = 1U; i < n; i++) {
        const double key = tmp[i];
        int j = (int)i - 1;
        while ((j >= 0) && (tmp[j] > key)) {
            tmp[j + 1] = tmp[j];
            j--;
        }
        tmp[j + 1] = key;
    }
    if ((n % 2U) == 1U) {
        return tmp[n / 2U];
    }
    return 0.5 * (tmp[(n / 2U) - 1U] + tmp[n / 2U]);
}

/* ============================================================================
 * 1. Descoberta do Vetor de Guinada 3D, SO(3) e Transformação Inercial
 * ========================================================================== */

void imu_math_yaw_acc_init(imu_yaw_axis_acc_t *acc)
{
    if (acc != NULL) {
        memset(acc, 0, sizeof(*acc));
    }
}

void imu_math_yaw_acc_push(imu_yaw_axis_acc_t *acc,
                           const float w_chip_raw[3],
                           const float gyro_bias[3],
                           float w_enc_rad_s)
{
    if ((acc == NULL) || (w_chip_raw == NULL) || (gyro_bias == NULL)) {
        return;
    }
    if (!isfinite(w_enc_rad_s) ||
        !isfinite(w_chip_raw[0]) || !isfinite(w_chip_raw[1]) || !isfinite(w_chip_raw[2]) ||
        !isfinite(gyro_bias[0]) || !isfinite(gyro_bias[1]) || !isfinite(gyro_bias[2])) {
        return;
    }

    const double wt[3] = {
        (double)w_chip_raw[0] - (double)gyro_bias[0],
        (double)w_chip_raw[1] - (double)gyro_bias[1],
        (double)w_chip_raw[2] - (double)gyro_bias[2]
    };
    const double we = (double)w_enc_rad_s;

    /* Descarta amostras quase estáticas para evitar acumular ruído térmico na matriz C_gyro */
    if ((fabs(we) < 0.15) && (prv_norm3d(wt) < 0.15)) {
        return;
    }

    for (int i = 0; i < 3; i++) {
        acc->sum_w_enc_w_chip[i] += we * wt[i];
        for (int j = 0; j < 3; j++) {
            acc->C_gyro[i][j] += wt[i] * wt[j];
        }
    }
    acc->sum_w_enc2 += we * we;
    acc->sum_abs_w_enc += fabs(we);
    acc->sample_count++;
}

bool imu_math_solve_yaw_axis_3d(const imu_yaw_axis_acc_t *acc,
                                float out_yaw_axis_chip[3],
                                float *out_yaw_scale)
{
    if ((acc == NULL) || (out_yaw_axis_chip == NULL)) {
        return false;
    }
    if ((acc->sample_count < 20U) || (acc->sum_w_enc2 < 2.0)) {
        return false;
    }

    /* Vetor de correlação cruzada assinalada:
     * Como ruídos/vibrações mecânicas têm média nula e não se correlacionam com w_enc,
     * v_corr = sum(w_enc * w_tilde) converge diretamente para k * z_yaw_chip com sinal exato! */
    double v_corr[3] = {
        acc->sum_w_enc_w_chip[0],
        acc->sum_w_enc_w_chip[1],
        acc->sum_w_enc_w_chip[2]
    };
    const double norm_corr = prv_norm3d(v_corr);
    if (!isfinite(norm_corr) || (norm_corr < (0.20 * acc->sum_w_enc2))) {
        return false;
    }

    double v_corr_unit[3] = { v_corr[0], v_corr[1], v_corr[2] };
    (void)prv_normalize3d(v_corr_unit);

    /* Autovetor principal de C_gyro via Jacobi 3x3: extrai o eixo dominante de energia */
    double u1[3] = {0.0, 0.0, 1.0};
    double lambda1 = 0.0;
    double lambda2 = 0.0;
    prv_jacobi_principal_eigenvector_3x3(acc->C_gyro, u1, &lambda1, &lambda2);

    /* Desambigua o sinal de u1 comparando com o produto interno assinalado de v_corr */
    double align = prv_dot3d(u1, v_corr_unit);
    if (align < 0.0) {
        u1[0] = -u1[0];
        u1[1] = -u1[1];
        u1[2] = -u1[2];
        align = -align;
    }

    /* Se o modo principal está bem separado de vibrações transversais e concorda com v_corr,
     * u1 reduz qualquer leve erro de escala assimétrico dos encoders; caso contrário, v_corr_unit
     * é estritamente imune a modos de vibração espúrios nos eixos ortogonais. */
    double z_yaw[3];
    if ((lambda1 > (4.0 * (lambda2 + 1e-6))) && (align > 0.94)) {
        z_yaw[0] = (0.5 * u1[0]) + (0.5 * v_corr_unit[0]);
        z_yaw[1] = (0.5 * u1[1]) + (0.5 * v_corr_unit[1]);
        z_yaw[2] = (0.5 * u1[2]) + (0.5 * v_corr_unit[2]);
        (void)prv_normalize3d(z_yaw);
    } else {
        z_yaw[0] = v_corr_unit[0];
        z_yaw[1] = v_corr_unit[1];
        z_yaw[2] = v_corr_unit[2];
    }

    out_yaw_axis_chip[0] = (float)z_yaw[0];
    out_yaw_axis_chip[1] = (float)z_yaw[1];
    out_yaw_axis_chip[2] = (float)z_yaw[2];

    if (out_yaw_scale != NULL) {
        /* Usa v_corr · z_yaw no denominador porque E[sum(w_enc * eta)] = 0 (zero viés de ruído!). */
        const double proj_corr = prv_dot3d(v_corr, z_yaw);
        if (proj_corr > (0.25 * acc->sum_w_enc2)) {
            const double scale_est = acc->sum_w_enc2 / proj_corr;
            *out_yaw_scale = (float)prv_clampd(scale_est, 0.85, 1.15);
        } else {
            *out_yaw_scale = 1.0f;
        }
    }

    return true;
}

bool imu_math_build_so3_from_axes(const float z_yaw_chip[3],
                                  const float corr_dx_chip[3],
                                  const float a_rest_chip[3],
                                  float out_R[3][3],
                                  float out_g_body[3])
{
    if ((corr_dx_chip == NULL) || (a_rest_chip == NULL) || (out_R == NULL)) {
        return false;
    }

    /* 1. Determina o vetor +z_b (eixo de guinada da pista) em coordenadas nativas do chip */
    double z_b[3] = {0.0, 0.0, 1.0};
    bool has_yaw = false;
    if (z_yaw_chip != NULL) {
        z_b[0] = (double)z_yaw_chip[0];
        z_b[1] = (double)z_yaw_chip[1];
        z_b[2] = (double)z_yaw_chip[2];
        has_yaw = prv_normalize3d(z_b);
    }
    if (!has_yaw) {
        z_b[0] = (double)a_rest_chip[0];
        z_b[1] = (double)a_rest_chip[1];
        z_b[2] = (double)a_rest_chip[2];
        if (!prv_normalize3d(z_b)) {
            return false;
        }
    }

    /* 2. Projeta o vetor de aceleração linear frontal sobre o plano perpendicular a z_b */
    const double dx[3] = {
        (double)corr_dx_chip[0],
        (double)corr_dx_chip[1],
        (double)corr_dx_chip[2]
    };
    const double dx_dot_z = prv_dot3d(dx, z_b);
    double x_b[3] = {
        dx[0] - (dx_dot_z * z_b[0]),
        dx[1] - (dx_dot_z * z_b[1]),
        dx[2] - (dx_dot_z * z_b[2])
    };
    if (!prv_normalize3d(x_b)) {
        return false;
    }

    /* 3. Regra da mão direita (+X frente, +Z cima -> +Y esquerda = +Z x +X) */
    double y_b[3];
    prv_cross3d(z_b, x_b, y_b);
    if (!prv_normalize3d(y_b)) {
        return false;
    }

    /* 4. Re-ortogonalização dupla de Gram-Schmidt para garantir R ∈ SO(3) exata */
    prv_cross3d(y_b, z_b, x_b);
    if (!prv_normalize3d(x_b)) {
        return false;
    }
    prv_cross3d(z_b, x_b, y_b);
    if (!prv_normalize3d(y_b)) {
        return false;
    }

    for (int j = 0; j < 3; j++) {
        out_R[0][j] = (float)x_b[j];
        out_R[1][j] = (float)y_b[j];
        out_R[2][j] = (float)z_b[j];
    }

    /* 5. Projeta o vetor estático de gravidade no chassi (subtração exata em X, Y e Z) */
    if (out_g_body != NULL) {
        const double ar[3] = {
            (double)a_rest_chip[0],
            (double)a_rest_chip[1],
            (double)a_rest_chip[2]
        };
        out_g_body[0] = (float)prv_dot3d(x_b, ar);
        out_g_body[1] = (float)prv_dot3d(y_b, ar);
        out_g_body[2] = (float)prv_dot3d(z_b, ar);
    }

    return imu_math_is_valid_so3(out_R, 1e-3f);
}

bool imu_math_is_valid_so3(const float R[3][3], float ortho_tol)
{
    if (R == NULL) {
        return false;
    }
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            if (!isfinite(R[i][j])) {
                return false;
            }
        }
    }

    const float det =
        R[0][0] * ((R[1][1] * R[2][2]) - (R[1][2] * R[2][1])) -
        R[0][1] * ((R[1][0] * R[2][2]) - (R[1][2] * R[2][0])) +
        R[0][2] * ((R[1][0] * R[2][1]) - (R[1][1] * R[2][0]));
    if (!isfinite(det) || (fabsf(det - 1.0f) > ortho_tol)) {
        return false;
    }

    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            const float dot_row = (R[i][0] * R[j][0]) + (R[i][1] * R[j][1]) + (R[i][2] * R[j][2]);
            const float target = (i == j) ? 1.0f : 0.0f;
            if (fabsf(dot_row - target) > ortho_tol) {
                return false;
            }
        }
    }
    return true;
}

void imu_math_transform_sample(const calib_blob_t *calib,
                               const float gyro_chip[3],
                               const float accel_chip[3],
                               float out_gyro_body[3],
                               float out_accel_body[3])
{
    if ((calib == NULL) || (gyro_chip == NULL) || (accel_chip == NULL) ||
        (out_gyro_body == NULL) || (out_accel_body == NULL)) {
        return;
    }

    const float wx_c = gyro_chip[0] - calib->gyro_bias[0];
    const float wy_c = gyro_chip[1] - calib->gyro_bias[1];
    const float wz_c = gyro_chip[2] - calib->gyro_bias[2];

    const float ax_c = accel_chip[0];
    const float ay_c = accel_chip[1];
    const float az_c = accel_chip[2];

    for (int i = 0; i < 3; i++) {
        out_gyro_body[i] =
            (calib->R_imu_to_body[i][0] * wx_c) +
            (calib->R_imu_to_body[i][1] * wy_c) +
            (calib->R_imu_to_body[i][2] * wz_c);

        const float a_spec_i =
            (calib->R_imu_to_body[i][0] * ax_c) +
            (calib->R_imu_to_body[i][1] * ay_c) +
            (calib->R_imu_to_body[i][2] * az_c);

        /* Se g_body não foi populado (retrocompatibilidade), usa [0, 0, g_local] */
        const float g_i = (isfinite(calib->g_body[i]) &&
                           ((calib->calib_flags & CALIB_FLAG_IMU_3D) != 0U))
                              ? calib->g_body[i]
                              : ((i == 2) ? calib->g_local : 0.0f);
        out_accel_body[i] = a_spec_i - g_i;
    }

    /* Aplica fator de escala metrológico apenas no eixo Z de guinada da pista */
    if (isfinite(calib->gyro_yaw_scale) &&
        (calib->gyro_yaw_scale >= 0.80f) &&
        (calib->gyro_yaw_scale <= 1.20f)) {
        out_gyro_body[2] *= calib->gyro_yaw_scale;
    }
}

/* ============================================================================
 * 2. Identificação OLS Pura do Braço de Alavanca 3D (Sem Prior CAD Fixo)
 * ========================================================================== */

void imu_math_lever_acc_init(imu_lever_arm_acc_t *acc)
{
    if (acc != NULL) {
        memset(acc, 0, sizeof(*acc));
    }
}

void imu_math_lever_acc_push(imu_lever_arm_acc_t *acc,
                             const float a_body[3],
                             const float w_body[3],
                             float alpha_z,
                             float alpha_y,
                             float a_cm_x_est)
{
    if ((acc == NULL) || (a_body == NULL) || (w_body == NULL)) {
        return;
    }
    if (!isfinite(a_body[0]) || !isfinite(a_body[1]) || !isfinite(a_body[2]) ||
        !isfinite(w_body[2]) || !isfinite(alpha_z)) {
        return;
    }

    /* Equação exata de corpo rígido 3D para (ax - a_cm_x, ay) acoplando todos os eixos:
     *   ax - a_cm_x = -(wy^2 + wz^2)*rx + (wx*wy - alpha_z)*ry + (wx*wz + alpha_y)*rz
     *   ay          =  (wx*wy + alpha_z)*rx - (wx^2 + wz^2)*ry + (wy*wz)*rz
     * Resolve o sistema normal completo 3x3 (H^T H) r = H^T y eliminando erro cruzado entre (rx,ry) e rz. */
    const double wx = isfinite(w_body[0]) ? (double)w_body[0] : 0.0;
    const double wy = isfinite(w_body[1]) ? (double)w_body[1] : 0.0;
    const double wz = (double)w_body[2];
    const double az = (double)alpha_z;
    const double ay_pitch = isfinite(alpha_y) ? (double)alpha_y : 0.0;
    const double ax_cm = isfinite(a_cm_x_est) ? (double)a_cm_x_est : 0.0;
    const double ax = (double)a_body[0] - ax_cm;
    const double ay = (double)a_body[1];

    /* Atenuação Huber suave em amostras com picos de vibração anormal (> 15 m/s²) */
    const double a_norm_xy = hypot(ax, ay);
    if (a_norm_xy > 20.0) {
        return;
    }
    const double weight = (a_norm_xy > 6.0) ? (6.0 / a_norm_xy) : 1.0;

    const double wz2 = wz * wz;
    const double D_k = (wz2 * wz2) + (az * az);
    const double h0[3] = { -((wy * wy) + wz2), (wx * wy) - az, (wx * wz) + ay_pitch };
    const double h1[3] = { (wx * wy) + az, -((wx * wx) + wz2), (wy * wz) };

    if ((D_k > 1e-4) || (fabs(ay_pitch) > 0.35)) {
        for (int i = 0; i < 3; i++) {
            acc->ATb[i] += weight * ((h0[i] * ax) + (h1[i] * ay));
            for (int j = 0; j < 3; j++) {
                acc->ATA[i][j] += weight * ((h0[i] * h0[j]) + (h1[i] * h1[j]));
            }
        }
        acc->sum_D_xy += weight * D_k;
        acc->sum_num_x += weight * ((-wz2 * ax) + (az * ay));
        acc->sum_num_y += weight * ((-az * ax) - (wz2 * ay));
    }

    if (fabs(ay_pitch) > 0.35) {
        acc->sum_num_z += weight * (ay_pitch * ax);
        acc->sum_D_z += weight * (ay_pitch * ay_pitch);
    }

    acc->sample_count++;
}

bool imu_math_solve_lever_arm_3d(const imu_lever_arm_acc_t *acc, float out_r_imu_m[3])
{
    if ((acc == NULL) || (out_r_imu_m == NULL)) {
        return false;
    }

    /* Sem viés CAD! Usa apenas regularização numérica mínima para condicionamento */
    if (acc->sum_D_xy > 0.5) {
        double A[3][3];
        double b[3];
        const bool solve_z = (acc->sum_D_z > 0.5) && (acc->ATA[2][2] > 0.5);
        const int dim = solve_z ? 3 : 2;

        for (int i = 0; i < dim; i++) {
            b[i] = acc->ATb[i];
            for (int j = 0; j < dim; j++) {
                A[i][j] = acc->ATA[i][j];
            }
            A[i][i] += (i == 2) ? 1e-3 : 1e-4;
        }

        for (int p = 0; p < dim; p++) {
            int piv = p;
            double maxv = fabs(A[p][p]);
            for (int r = p + 1; r < dim; r++) {
                if (fabs(A[r][p]) > maxv) {
                    maxv = fabs(A[r][p]);
                    piv = r;
                }
            }
            if (maxv < 1e-12) {
                break;
            }
            if (piv != p) {
                for (int c = p; c < dim; c++) {
                    const double tmp = A[p][c];
                    A[p][c] = A[piv][c];
                    A[piv][c] = tmp;
                }
                const double tb = b[p];
                b[p] = b[piv];
                b[piv] = tb;
            }
            for (int r = p + 1; r < dim; r++) {
                const double f = A[r][p] / A[p][p];
                b[r] -= f * b[p];
                for (int c = p; c < dim; c++) {
                    A[r][c] -= f * A[p][c];
                }
            }
        }

        double r_sol[3] = {0.0, 0.0, 0.0};
        for (int r = dim - 1; r >= 0; r--) {
            if (fabs(A[r][r]) < 1e-12) {
                continue;
            }
            double s = b[r];
            for (int c = r + 1; c < dim; c++) {
                s -= A[r][c] * r_sol[c];
            }
            r_sol[r] = s / A[r][r];
        }

        out_r_imu_m[0] = prv_clampf((float)r_sol[0], -0.12f, 0.12f);
        out_r_imu_m[1] = prv_clampf((float)r_sol[1], -0.12f, 0.12f);
        out_r_imu_m[2] = solve_z ? prv_clampf((float)r_sol[2], -0.08f, 0.08f) : 0.0f;
        return true;
    }

    out_r_imu_m[0] = 0.0f;
    out_r_imu_m[1] = 0.0f;
    out_r_imu_m[2] = 0.0f;
    return false;
}

/* ============================================================================
 * 3. Metrologia Longa das Rodas (18 * 16 = 2880 mm) — Anti-Slip/Tremor/Desalinhamento
 * ========================================================================== */

void imu_math_wheel_metrology_init(wheel_metrology_acc_t *acc,
                                   float mm_per_count_nom,
                                   float track_width_mm)
{
    if (acc == NULL) {
        return;
    }
    memset(acc, 0, sizeof(*acc));
    acc->mm_per_count_nom = (isfinite(mm_per_count_nom) && (mm_per_count_nom > 0.01f))
                                ? (double)mm_per_count_nom
                                : (double)MM_PER_COUNT_DEFAULT;
    acc->track_width_mm = (isfinite(track_width_mm) && (track_width_mm > 30.0f))
                              ? (double)track_width_mm
                              : (double)TRACK_WIDTH_MM_DEFAULT;
    acc->block_dist_target_mm = (double)MAZE_CELL_SIZE_MM;
}

void imu_math_wheel_metrology_push(wheel_metrology_acc_t *acc,
                                   int32_t d_ticks_l,
                                   int32_t d_ticks_r,
                                   float psi_rad,
                                   float w_z_imu,
                                   float a_x_imu,
                                   float dt_s,
                                   bool has_imu)
{
    if ((acc == NULL) || !isfinite(dt_s) || (dt_s <= 1e-5f) || (dt_s > 0.1f)) {
        return;
    }

    const double dl = (double)d_ticks_l;
    const double dr = (double)d_ticks_r;
    const double dt = (double)dt_s;
    const double nom = acc->mm_per_count_nom;

    acc->raw_ticks_l += dl;
    acc->raw_ticks_r += dr;

    /* Desalinhamento instantâneo em relação à trajetória reta alvo:
     * projeta o incremento da curva sobre a reta por cos(psi) e cancela o arco diferencial */
    double psi = isfinite(psi_rad) ? (double)psi_rad : 0.0;
    const double abs_psi = fabs(psi);
    if (abs_psi > acc->max_heading_err_rad) {
        acc->max_heading_err_rad = abs_psi;
    }
    const double cos_psi = cos(prv_clampd(psi, -0.78, 0.78));

    const double tick_v_quant = nom / dt;
    const double v_l_nom = (dl * nom) / dt;
    const double v_r_nom = (dr * nom) / dt;
    const double v_enc_nom = 0.5 * (v_l_nom + v_r_nom);
    const double w_enc_nom = (v_r_nom - v_l_nom) / acc->track_width_mm;

    /* Compensação diferencial exata do arco rotacional entre roda interna e externa:
     * em uma deflexão dtheta = w * dt, o centro anda ds, mas esquerda anda ds - (B/2)*dtheta
     * e direita anda ds + (B/2)*dtheta -> somar +(B/2)*dtheta em L e -(B/2)*dtheta em R reduz
     * ambas as rodas ao percurso linear do centro do eixo antes de projetar por cos(psi)! */
    const double w_ref = (has_imu && isfinite(w_z_imu)) ? (double)w_z_imu : w_enc_nom;
    const double d_arc_ticks = (0.5 * acc->track_width_mm * w_ref * dt) / nom;

    const double dl_lin = dl + d_arc_ticks;
    const double dr_lin = dr - d_arc_ticks;

    acc->proj_ticks_l += dl_lin * cos_psi;
    acc->proj_ticks_r += dr_lin * cos_psi;

    /* Inicializa suavizadores internos na primeira amostra válida sem transiente */
    if (!acc->has_prev_vel) {
        acc->prev_v_enc_l_mm_s = v_l_nom;
        acc->prev_v_enc_r_mm_s = v_r_nom;
        acc->imu_vel_track_mm_s = v_enc_nom;
        acc->has_prev_vel = true;
    }

    const double prev_v_enc_s = 0.5 * (acc->prev_v_enc_l_mm_s + acc->prev_v_enc_r_mm_s);
    const double v_ref_clean = (has_imu && isfinite(a_x_imu)) ? acc->imu_vel_track_mm_s : prev_v_enc_s;

    /* Razão limpa L/R preservada para reconstrução neutra sob slip/tremor */
    const double sum_clean = acc->clean_ticks_l + acc->clean_ticks_r;
    const double rl_ratio = (sum_clean > 200.0) ? ((2.0 * acc->clean_ticks_l) / sum_clean) : 1.0;
    const double rr_ratio = 2.0 - rl_ratio;

    /* Detecção de pico instantâneo de tremor ANTES de atualizar os suavizadores (imune a 1 tick):
     * analisa velocidade linear compensada pelo arco para não confundir curvas leves (±6°) com tremor. */
    const double v_l_lin = (dl_lin * nom) / dt;
    const double v_r_lin = (dr_lin * nom) / dt;
    const double tremor_thresh = fmax(2.6 * tick_v_quant, (0.35 * fabs(v_ref_clean)) + 55.0);

    double clean_dl = dl_lin * cos_psi;
    double clean_dr = dr_lin * cos_psi;
    bool is_slip = false;
    bool is_tremor = false;

    if ((fabs(v_l_lin - v_ref_clean) > tremor_thresh) || (fabs(v_r_lin - v_ref_clean) > tremor_thresh)) {
        is_tremor = true;
        acc->tremor_outliers++;

        if (has_imu && isfinite(a_x_imu)) {
            acc->imu_vel_track_mm_s += (double)a_x_imu * 1000.0 * dt;
        }
        const double ref_ticks = (v_ref_clean * dt * cos_psi) / nom;
        clean_dl = ref_ticks * rl_ratio;
        clean_dr = ref_ticks * rr_ratio;
    } else {
        /* Suavização exponencial (tau = 15 ms) para cancelar ruído de quantização 1-tick */
        const double alpha_v = prv_clampd(dt / (0.015 + dt), 0.03, 0.50);
        const double v_l_s = acc->prev_v_enc_l_mm_s + (alpha_v * (v_l_nom - acc->prev_v_enc_l_mm_s));
        const double v_r_s = acc->prev_v_enc_r_mm_s + (alpha_v * (v_r_nom - acc->prev_v_enc_r_mm_s));
        const double v_enc_s = 0.5 * (v_l_s + v_r_s);
        const double w_enc_s = (v_r_s - v_l_s) / acc->track_width_mm;
        const double a_enc_s = (v_enc_s - prev_v_enc_s) / dt;

        /* Mantém prev_v_enc_l/r atualizado mesmo durante slip para detectar retorno imediato à aderência */
        acc->prev_v_enc_l_mm_s = v_l_s;
        acc->prev_v_enc_r_mm_s = v_r_s;

        if (has_imu && isfinite(a_x_imu) && isfinite(w_z_imu)) {
            const double ax_mm_s2 = (double)a_x_imu * 1000.0;
            const double v_pred_imu = acc->imu_vel_track_mm_s + (ax_mm_s2 * dt);
            const double vel_gap = fabs(v_enc_s - v_pred_imu);
            const double vel_gate = 20.0 + (0.10 * fabs(v_pred_imu));
            const double w_diff = fabs(w_enc_s - (double)w_z_imu);
            const double a_diff_m_s2 = fabs(a_enc_s - ax_mm_s2) * 0.001;
            const double a_quant_gate = fmax(4.5, (1.6 * tick_v_quant * alpha_v * 0.001) / dt);

            /* Gatilho de derrapagem continuada (patinagem assimétrica ou descolamento de velocidade) */
            if ((vel_gap > vel_gate) || (w_diff > 0.45) || (a_diff_m_s2 > a_quant_gate)) {
                is_slip = true;
                acc->slip_events++;
                acc->imu_vel_track_mm_s = v_pred_imu;

                const double expected_ticks = (acc->imu_vel_track_mm_s * dt * cos_psi) / nom;
                clean_dl = expected_ticks * rl_ratio;
                clean_dr = expected_ticks * rr_ratio;
            } else {
                /* Regime aderente limpo: ancora suavemente o rastreador inercial sem deriva */
                const double alpha_anchor = prv_clampd(dt / 0.06, 0.015, 0.20);
                acc->imu_vel_track_mm_s = v_pred_imu + (alpha_anchor * (v_enc_s - v_pred_imu));
            }
        }
    }

    acc->clean_ticks_l += clean_dl;
    acc->clean_ticks_r += clean_dr;

    const double est_ds_mm = 0.5 * (clean_dl + clean_dr) * nom;
    acc->clean_est_dist_mm += est_ds_mm;

    /* Acumulação estatística por sub-blocos (para filtro robusto Mediana/MAD entre os 16 blocos) */
    if (acc->block_count < IMU_MATH_WHEEL_MAX_BLOCKS) {
        if ((acc->block_count == 0U) && (acc->total_samples == 0U)) {
            acc->block_count = 1U;
        }
        wheel_met_block_t *blk = &acc->blocks[acc->block_count - 1U];
        blk->clean_ticks_l += clean_dl;
        blk->clean_ticks_r += clean_dr;
        blk->dt_s += dt;
        if (abs_psi > blk->max_abs_psi_rad) {
            blk->max_abs_psi_rad = abs_psi;
        }
        if (is_slip) {
            blk->slip_count++;
        }
        if (is_tremor) {
            blk->tremor_count++;
        }

        acc->cur_block_est_mm += est_ds_mm;
        if ((acc->cur_block_est_mm >= acc->block_dist_target_mm) &&
            (acc->block_count < IMU_MATH_WHEEL_MAX_BLOCKS)) {
            acc->cur_block_est_mm = 0.0;
            acc->block_count++;
        }
    }

    acc->total_samples++;
}

bool imu_math_wheel_metrology_finalize(const wheel_metrology_acc_t *acc,
                                       float actual_dist_mm,
                                       wheel_metrology_result_t *out_res)
{
    if ((acc == NULL) || (out_res == NULL) || !isfinite(actual_dist_mm) || (actual_dist_mm < 100.0f)) {
        return false;
    }
    if ((acc->clean_ticks_l < 100.0) || (acc->clean_ticks_r < 100.0)) {
        return false;
    }

    memset(out_res, 0, sizeof(*out_res));
    const double d_actual = (double)actual_dist_mm;

    /* Primeiro estima razão L/R e incerteza robusta entre os sub-blocos completos via Mediana/MAD.
     * Como os ticks são compensados por slip e arco, a razão L/R de cada sub-bloco permite
     * eliminar tremores espúrios que afetem assimetricamente um dos blocos! */
    double ratio_lr_blocks[IMU_MATH_WHEEL_MAX_BLOCKS];
    uint16_t valid_blocks = 0U;
    for (uint16_t i = 0U; i < acc->block_count; i++) {
        const wheel_met_block_t *blk = &acc->blocks[i];
        if ((blk->clean_ticks_l > 200.0) && (blk->clean_ticks_r > 200.0)) {
            ratio_lr_blocks[valid_blocks++] = blk->clean_ticks_l / blk->clean_ticks_r;
        }
    }

    double used_ticks_l = acc->clean_ticks_l;
    double used_ticks_r = acc->clean_ticks_r;
    double uncertainty_pct = 0.25;

    if (valid_blocks >= 4U) {
        const double med_ratio = prv_median_small(ratio_lr_blocks, valid_blocks);
        double abs_devs[IMU_MATH_WHEEL_MAX_BLOCKS];
        for (uint16_t i = 0U; i < valid_blocks; i++) {
            abs_devs[i] = fabs(ratio_lr_blocks[i] - med_ratio);
        }
        const double mad_ratio = 1.4826 * prv_median_small(abs_devs, valid_blocks);
        const double gate = fmax(3.0 * mad_ratio, 0.015 * med_ratio);

        double sum_w = 0.0;
        double sum_w_ratio = 0.0;
        for (uint16_t i = 0U; i < valid_blocks; i++) {
            const double diff = fabs(ratio_lr_blocks[i] - med_ratio);
            const double w = (diff <= gate) ? 1.0 : (gate / (diff + 1e-9));
            sum_w += w;
            sum_w_ratio += w * ratio_lr_blocks[i];
        }
        const double robust_lr_ratio = (sum_w > 1e-6) ? (sum_w_ratio / sum_w) : med_ratio;

        /* Mantém a soma total limpa de percurso e redistribui L/R pela razão robusta L/R */
        const double sum_ticks = acc->clean_ticks_l + acc->clean_ticks_r;
        used_ticks_r = sum_ticks / (1.0 + robust_lr_ratio);
        used_ticks_l = sum_ticks - used_ticks_r;

        uncertainty_pct = prv_clampd((mad_ratio / (fabs(med_ratio) + 1e-6)) * 100.0, 0.05, 5.0);
    }

    const double mm_per_tick_l = d_actual / used_ticks_l;
    const double mm_per_tick_r = d_actual / used_ticks_r;
    if ((mm_per_tick_l < 0.01) || (mm_per_tick_l > 2.0) ||
        (mm_per_tick_r < 0.01) || (mm_per_tick_r > 2.0)) {
        return false;
    }

    const double mm_per_tick_mean = 0.5 * (mm_per_tick_l + mm_per_tick_r);
    const double ticks_cell_l = (double)MAZE_CELL_SIZE_MM / mm_per_tick_l;
    const double ticks_cell_r = (double)MAZE_CELL_SIZE_MM / mm_per_tick_r;
    const double ticks_per_motor_rev = (double)(N20_ENC_PPR_MOTOR * N20_QUADRATURE_FACTOR);
    const double revs_per_cell = (0.5 * (ticks_cell_l + ticks_cell_r)) / ticks_per_motor_rev;

    out_res->actual_dist_mm = actual_dist_mm;
    out_res->mm_per_count_left = (float)mm_per_tick_l;
    out_res->mm_per_count_right = (float)mm_per_tick_r;
    out_res->ticks_per_cell_left = (float)ticks_cell_l;
    out_res->ticks_per_cell_right = (float)ticks_cell_r;
    out_res->motor_revs_per_cell = (float)revs_per_cell;
    out_res->wheel_diam_mm = (float)((mm_per_tick_mean * (double)ENCODER_CPR_WHEEL) / 3.141592653589793);
    out_res->gear_ratio_eff = (float)(WHEEL_CIRCUMFERENCE_MM_DEFAULT / (mm_per_tick_mean * ticks_per_motor_rev));
    out_res->raw_ticks_left = (float)acc->raw_ticks_l;
    out_res->raw_ticks_right = (float)acc->raw_ticks_r;
    out_res->slip_corrected_ticks_l = (float)used_ticks_l;
    out_res->slip_corrected_ticks_r = (float)used_ticks_r;
    out_res->max_heading_err_deg = (float)(acc->max_heading_err_rad * (180.0 / 3.141592653589793));
    out_res->slip_events = acc->slip_events;
    out_res->tremor_outliers = acc->tremor_outliers;
    out_res->estimated_uncertainty_pct = (float)uncertainty_pct;

    return true;
}

/* ============================================================================
 * 4. Calibração Não-Linear APDS-9960 (Levenberg-Marquardt + Huber + Ref 5 mm)
 * ========================================================================== */

float imu_math_eval_ir_mm(const calib_ir_curve_t *c, uint16_t raw_prox, uint16_t raw_amb)
{
    if (c == NULL) {
        return SENSOR_IR_MAX_VALID_MM;
    }
    const float p_eff = (float)raw_prox - c->c_offset - (c->k_amb * (float)raw_amb) - c->p_crosstalk;
    if (p_eff <= 0.5f) {
        return SENSOR_IR_MAX_VALID_MM;
    }
    const float inv_beta = 1.0f / prv_clampf(c->beta, 0.8f, 3.5f);
    const float dist = powf(prv_clampf(c->alpha, 100.0f, 5.0e6f) / p_eff, inv_beta) - c->d0_mm;
    return prv_clampf(dist, SENSOR_IR_MIN_VALID_MM, SENSOR_IR_MAX_VALID_MM);
}

bool imu_math_fit_ir_curve_lm(calib_ir_curve_t *curve,
                              const imu_math_ir_sample_t *samples,
                              uint32_t n_pts,
                              uint32_t max_iter)
{
    if ((curve == NULL) || (samples == NULL) || (n_pts < 6U)) {
        return false;
    }

    double alpha = prv_clampd((double)curve->alpha, 500.0, 2.0e6);
    double beta = prv_clampd((double)curve->beta, 1.0, 3.0);
    double coff = prv_clampd((double)curve->c_offset, 0.0, 60.0);
    const double d0 = (double)curve->d0_mm;
    const double k_amb = (double)curve->k_amb;
    const double p_xt = (double)curve->p_crosstalk;

    double lambda = 1e-3;
    const uint32_t iters = (max_iter == 0U) ? 12U : max_iter;

    for (uint32_t it = 0U; it < iters; it++) {
        double JTJ[3][3] = { {0.0} };
        double JTr[3] = {0.0, 0.0, 0.0};
        double cost_cur = 0.0;
        uint32_t used = 0U;

        for (uint32_t i = 0U; i < n_pts; i++) {
            if ((samples[i].raw_prox < 3U) || (samples[i].raw_prox > 248U)) {
                continue;
            }
            const double x = (double)samples[i].dist_mm + d0;
            if (x <= 5.0) {
                continue;
            }
            const double inv_xb = pow(x, -beta);
            const double p_pred = (alpha * inv_xb) + coff + (k_amb * (double)samples[i].raw_ambient) + p_xt;
            const double r = (double)samples[i].raw_prox - p_pred;

            /* Ponderação Huber-Cauchy progressiva: mantém bacia larga no início e anula outliers extremos */
            const double abs_r = fabs(r);
            double huber_w = 1.0;
            if (abs_r > 10.0) {
                huber_w = (it < 3U) ? (10.0 / abs_r) : (100.0 / (abs_r * abs_r));
            }

            const double j0 = inv_xb;
            const double j1 = -alpha * inv_xb * log(x);
            const double j2 = 1.0;
            const double j[3] = { j0, j1, j2 };

            for (int a = 0; a < 3; a++) {
                JTr[a] += huber_w * j[a] * r;
                for (int b = 0; b < 3; b++) {
                    JTJ[a][b] += huber_w * j[a] * j[b];
                }
            }
            cost_cur += huber_w * r * r;
            used++;
        }

        if (used < 4U) {
            return false;
        }

        /* Passo Levenberg-Marquardt: (J^T J + lambda * diag(J^T J)) * delta = J^T r */
        double A[3][3];
        double b_vec[3];
        for (int a = 0; a < 3; a++) {
            b_vec[a] = JTr[a];
            for (int c = 0; c < 3; c++) {
                A[a][c] = JTJ[a][c];
            }
            A[a][a] += lambda * (JTJ[a][a] + 1e-4);
        }

        /* Eliminação de Gauss 3x3 com pivoteamento parcial */
        for (int p = 0; p < 3; p++) {
            int piv = p;
            double maxv = fabs(A[p][p]);
            for (int r = p + 1; r < 3; r++) {
                if (fabs(A[r][p]) > maxv) {
                    maxv = fabs(A[r][p]);
                    piv = r;
                }
            }
            if (maxv < 1e-12) {
                break;
            }
            if (piv != p) {
                for (int c = p; c < 3; c++) {
                    const double tmp = A[p][c];
                    A[p][c] = A[piv][c];
                    A[piv][c] = tmp;
                }
                const double tb = b_vec[p];
                b_vec[p] = b_vec[piv];
                b_vec[piv] = tb;
            }
            for (int r = p + 1; r < 3; r++) {
                const double f = A[r][p] / A[p][p];
                b_vec[r] -= f * b_vec[p];
                for (int c = p; c < 3; c++) {
                    A[r][c] -= f * A[p][c];
                }
            }
        }

        double delta[3] = {0.0, 0.0, 0.0};
        for (int r = 2; r >= 0; r--) {
            if (fabs(A[r][r]) < 1e-12) {
                continue;
            }
            double s = b_vec[r];
            for (int c = r + 1; c < 3; c++) {
                s -= A[r][c] * delta[c];
            }
            delta[r] = s / A[r][r];
        }

        const double alpha_try = prv_clampd(alpha + prv_clampd(delta[0], -0.5 * alpha, 0.5 * alpha),
                                            500.0, 2.0e6);
        const double beta_try = prv_clampd(beta + prv_clampd(delta[1], -0.35, 0.35),
                                           1.1, 2.9);
        const double coff_try = prv_clampd(coff + prv_clampd(delta[2], -8.0, 8.0),
                                           0.0, 45.0);

        double cost_try = 0.0;
        for (uint32_t i = 0U; i < n_pts; i++) {
            if ((samples[i].raw_prox < 3U) || (samples[i].raw_prox > 248U)) {
                continue;
            }
            const double x = (double)samples[i].dist_mm + d0;
            if (x <= 5.0) {
                continue;
            }
            const double p_pred = (alpha_try * pow(x, -beta_try)) + coff_try +
                                  (k_amb * (double)samples[i].raw_ambient) + p_xt;
            const double r = (double)samples[i].raw_prox - p_pred;
            const double abs_r = fabs(r);
            double w = 1.0;
            if (abs_r > 10.0) {
                w = (it < 3U) ? (10.0 / abs_r) : (100.0 / (abs_r * abs_r));
            }
            cost_try += w * r * r;
        }

        if (cost_try <= cost_cur) {
            alpha = alpha_try;
            beta = beta_try;
            coff = coff_try;
            lambda = fmax(lambda * 0.5, 1e-5);
            if (fabs(cost_cur - cost_try) < 1e-3) {
                break;
            }
        } else {
            lambda = fmin(lambda * 4.0, 1e4);
        }
    }

    curve->alpha = (float)alpha;
    curve->beta = (float)beta;
    curve->c_offset = (float)coff;
    return true;
}

bool imu_math_calibrate_ir_gain_at_distance(calib_ir_curve_t *curve,
                                            float d_ref_mm,
                                            float raw_prox,
                                            float raw_amb)
{
    if ((curve == NULL) || !isfinite(d_ref_mm) || (d_ref_mm < 10.0f) || (d_ref_mm > 190.0f)) {
        return false;
    }
    const float p_eff = raw_prox - curve->c_offset - (curve->k_amb * raw_amb) - curve->p_crosstalk;
    if (!isfinite(p_eff) || (p_eff < 4.0f) || (raw_prox >= 245.0f)) {
        return false;
    }

    const float x = d_ref_mm + curve->d0_mm;
    const float alpha_est = p_eff * powf(x, prv_clampf(curve->beta, 0.8f, 3.5f));
    if (!isfinite(alpha_est) || (alpha_est < 500.0f) || (alpha_est > 2.0e6f)) {
        return false;
    }
    curve->alpha = alpha_est;
    return true;
}
