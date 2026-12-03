/**
 * @file imu_math.h
 * @brief Biblioteca matemática pura de calibração 3D arbitrária da IMU, transformação
 *        inercial, metrologia de longa distância das rodas e ajuste óptico APDS-9960.
 *
 * @details
 * Projetada em C17 estrito **sem dependências de hardware ou FreeRTOS**, permitindo
 * sua execução determinística tanto no firmware ESP32-WROVER-E quanto em testes
 * unitários e simulações físicas no host (`gcc`).
 *
 * Funcionalidades matemáticas implementadas:
 * 1. **Descoberta do Vetor de Guinada 3D em Qualquer Orientação**: identifica em
 *    coordenadas nativas `[x, y, z]` do chip IMU o vetor unitário exato do eixo de
 *    guinada da pista (`yaw_axis_chip[3]`), seu sinal inequívoco e o fator de escala
 *    do giroscópio (`gyro_yaw_scale`), combinando análise espectral (Jacobi 3x3) e
 *    correlação assinalada com a velocidade angular das rodas (`w_enc`).
 * 2. **Construção Exata de Matriz de Rotação `SO(3)` e Referência Gravitacional**:
 *    gera `R_imu_to_body` com ortonormalização dupla de Gram-Schmidt (`det = +1.0`)
 *    a partir do eixo de guinada 3D + vetor de movimento frontal `+x_b`, e projeta o
 *    vetor gravidade estático para o frame do chassi (`g_body[3]`).
 * 3. **Identificação OLS Pura do Braço de Alavanca 3D (`r_imu_m`)**: determina a
 *    posição `[rx, ry, rz]` do sensor em qualquer ponto do chassi usando a equação
 *    cinemática de corpo rígido em rotação, sem nenhum viés CAD pré-fixado.
 * 4. **Metrologia Longa das Rodas (ex.: `18 * 16 = 2880 mm`)**: acumulador por bloco
 *    com projeção vetorial de desalinhamento (`cos(psi)`), compensação diferencial
 *    de arco (`±(B/2)*dtheta`), detecção/filtragem de derrapagens (slip via IMU) e
 *    ponderação robusta por Mediana/MAD contra tremores mecânicos.
 * 5. **Ajuste Não-Linear Levenberg–Marquardt para APDS-9960**: calibração robusta
 *    dos parâmetros `(alpha, beta, c_offset)` e ganho por ponto de referência de 165 mm ± 5 mm.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "calib_types.h"
#include "robot_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Número máximo de sub-blocos estatísticos na calibração metrológica longa. */
#define IMU_MATH_WHEEL_MAX_BLOCKS   32U

/**
 * @brief Acumuladores suficientes para identificar o eixo 3D de guinada e escala do giroscópio
 *        durante manobras puras de rotação no próprio eixo (`±90°`).
 */
typedef struct {
    double sum_w_enc_w_chip[3]; /**< Vetor correlação cruzada `sum(w_enc * (w_chip - b_g))` */
    double C_gyro[3][3];        /**< Matriz de energia angular `sum(w_tilde * w_tilde^T)` */
    double sum_w_enc2;          /**< Energia rotacional medida pelos encoders `sum(w_enc^2)` */
    double sum_abs_w_enc;       /**< Soma dos módulos de velocidade angular dos encoders */
    uint32_t sample_count;      /**< Total de amostras válidas acumuladas */
} imu_yaw_axis_acc_t;

/**
 * @brief Acumuladores OLS acoplados para identificação sem viés do braço de alavanca 3D `r_imu_m`.
 */
typedef struct {
    double ATA[3][3]; /**< Matriz normal acoplada `H^T H` do corpo rígido 3D para `[rx, ry, rz]` */
    double ATb[3];    /**< Vetor normal `H^T y` compensado de acoplamento cruzado yaw-pitch */
    double sum_num_x; /**< Compatibilidade diagnóstica: componente X */
    double sum_num_y; /**< Compatibilidade diagnóstica: componente Y */
    double sum_D_xy;  /**< Denominador de excitabilidade rotacional planar `sum(wz^4 + az^2)` */
    double sum_num_z; /**< Compatibilidade diagnóstica: componente Z */
    double sum_D_z;   /**< Excitabilidade de arfagem `sum(alpha_y^2)` */
    uint32_t sample_count;
} imu_lever_arm_acc_t;

/**
 * @brief Estatísticas individuais de um sub-bloco durante a corrida metrológica longa das rodas.
 */
typedef struct {
    double clean_ticks_l;  /**< Ticks projetados/filtrados acumulados na roda esquerda neste sub-bloco */
    double clean_ticks_r;  /**< Ticks projetados/filtrados acumulados na roda direita neste sub-bloco */
    double dt_s;           /**< Duração do sub-bloco em segundos */
    double max_abs_psi_rad;/**< Desalinhamento angular máximo observado neste sub-bloco (rad) */
    uint32_t slip_count;   /**< Quantidade de amostras marcadas como derrapagem neste sub-bloco */
    uint32_t tremor_count; /**< Quantidade de amostras marcadas como tremor severo neste sub-bloco */
} wheel_met_block_t;

/**
 * @brief Acumulador em tempo real para calibração metrológica de longa distância das rodas.
 */
typedef struct {
    double raw_ticks_l;        /**< Ticks brutos acumulados no encoder esquerdo */
    double raw_ticks_r;        /**< Ticks brutos acumulados no encoder direito */
    double proj_ticks_l;       /**< Ticks esquerdos compensados apenas por `cos(psi)` e arco `±B/2*dtheta` */
    double proj_ticks_r;       /**< Ticks direitos compensados apenas por `cos(psi)` e arco `±B/2*dtheta` */
    double clean_ticks_l;      /**< Ticks esquerdos compensados por desalinhamento, arco, slip e tremores */
    double clean_ticks_r;      /**< Ticks direitos compensados por desalinhamento, arco, slip e tremores */
    double clean_est_dist_mm;  /**< Distância longitudinal total estimada usando escala nominal inicial */
    double imu_vel_track_mm_s; /**< Rastreador interno de velocidade longitudinal via IMU com decaimento seguro */
    double track_width_mm;     /**< Bitola efetiva utilizada na compensação diferencial de arco */
    double mm_per_count_nom;   /**< Fator nominal inicial em mm/tick para normalização interna de velocidade */
    double max_heading_err_rad;/**< Pico de erro de orientação `|psi|` observado durante a corrida */
    double prev_v_enc_l_mm_s;  /**< Velocidade anterior da roda esquerda para derivada de aceleração */
    double prev_v_enc_r_mm_s;  /**< Velocidade anterior da roda direita para derivada de aceleração */
    bool has_prev_vel;         /**< Indica inicialização do histórico de velocidade */
    uint32_t total_samples;    /**< Total de amostras integradas */
    uint32_t slip_events;      /**< Total de amostras classificadas com derrapagem */
    uint32_t tremor_outliers;  /**< Total de amostras suavizadas por pico de tremor */
    double block_dist_target_mm; /**< Passo nominal de cada sub-bloco estatístico (padrão `180,0 mm`) */
    double cur_block_est_mm;   /**< Avanço dentro do sub-bloco corrente */
    uint16_t block_count;      /**< Quantidade de sub-blocos preenchidos em `blocks` */
    wheel_met_block_t blocks[IMU_MATH_WHEEL_MAX_BLOCKS]; /**< Histórico por bloco para filtro Mediana/MAD */
} wheel_metrology_acc_t;

/**
 * @brief Resultado final consolidado da calibração metrológica das rodas e caixa N20.
 */
typedef struct {
    float actual_dist_mm;         /**< Distância física real percorrida usada como referência (ex.: `2880,0 mm`) */
    float mm_per_count_left;      /**< Escala linear calibrada da roda esquerda (mm/tick) */
    float mm_per_count_right;     /**< Escala linear calibrada da roda direita (mm/tick) */
    float ticks_per_cell_left;    /**< Quantidade exata de ticks na roda esquerda por bloco de 180 mm */
    float ticks_per_cell_right;   /**< Quantidade exata de ticks na roda direita por bloco de 180 mm */
    float motor_revs_per_cell;    /**< Voltas médias do motor N20 por bloco de 180 mm */
    float wheel_diam_mm;          /**< Diâmetro efetivo equivalente dos pneus em mm */
    float gear_ratio_eff;         /**< Relação de redução efetiva estimada para o diâmetro nominal */
    float raw_ticks_left;         /**< Ticks brutos totais medidos à esquerda */
    float raw_ticks_right;        /**< Ticks brutos totais medidos à direita */
    float slip_corrected_ticks_l; /**< Ticks limpos efetivos utilizados no ajuste à esquerda */
    float slip_corrected_ticks_r; /**< Ticks limpos efetivos utilizados no ajuste à direita */
    float max_heading_err_deg;    /**< Desalinhamento máximo angular durante a coleta (graus) */
    uint32_t slip_events;         /**< Eventos de derrapagem compensados */
    uint32_t tremor_outliers;     /**< Picos de tremor suavizados */
    float estimated_uncertainty_pct; /**< Incerteza estatística estimada entre sub-blocos (%) */
} wheel_metrology_result_t;

/**
 * @brief Par de calibração óptica APDS-9960 (`dist_mm`, `raw_prox`, `raw_ambient`).
 */
typedef struct {
    float dist_mm;
    uint16_t raw_prox;
    uint16_t raw_ambient;
} imu_math_ir_sample_t;

/**
 * @brief Zera a estrutura acumuladora do eixo de guinada 3D.
 */
void imu_math_yaw_acc_init(imu_yaw_axis_acc_t *acc);

/**
 * @brief Acumula uma amostra sincrônica de giro no próprio eixo para descoberta 3D de `+z_b`.
 *
 * @param[in,out] acc         Estrutura acumuladora.
 * @param[in]     w_chip_raw  Leitura angular bruta `[wx, wy, wz]` em rad/s no referencial do chip.
 * @param[in]     gyro_bias   Bias estático previamente medido `[bx, by, bz]` em rad/s.
 * @param[in]     w_enc_rad_s Velocidade angular de guinada dos encoders `(v_r - v_l)/B` em rad/s.
 */
void imu_math_yaw_acc_push(imu_yaw_axis_acc_t *acc,
                           const float w_chip_raw[3],
                           const float gyro_bias[3],
                           float w_enc_rad_s);

/**
 * @brief Resolve o vetor unitário exato do eixo de guinada da pista projetado sobre os 3 eixos
 *        do chip IMU (`[x, y, z]`) e calcula o fator de escala metrológico `gyro_yaw_scale`.
 *
 * @param[in]  acc               Acumulador populado em giros no próprio eixo (`±90°`).
 * @param[out] out_yaw_axis_chip Vetor unitário 3D descoberto (sinal consistente com `w_enc > 0`).
 * @param[out] out_yaw_scale     Fator de escala multiplicativo de guinada (clampado em `[0.85, 1.15]`).
 * @return `true` se houve excitação angular suficiente e solução bem-condicionada.
 */
bool imu_math_solve_yaw_axis_3d(const imu_yaw_axis_acc_t *acc,
                                float out_yaw_axis_chip[3],
                                float *out_yaw_scale);

/**
 * @brief Constrói a matriz de rotação exata `R_imu_to_body ∈ SO(3)` e o vetor gravidade
 *        no referencial do chassi (`g_body[3]`) para montagem 3D totalmente arbitrária.
 *
 * @param[in]  z_yaw_chip   Vetor unitário do eixo de guinada descoberto nos giros (prioritário),
 *                          ou `NULL`/nulo para usar a gravidade estática `a_rest_chip`.
 * @param[in]  corr_dx_chip Vetor correlação de movimento frontal `+X` no referencial do chip.
 * @param[in]  a_rest_chip  Vetor gravidade estático médio medido em repouso no referencial do chip.
 * @param[out] out_R        Matriz 3x3 ortonormal resultante com `det(out_R) = +1.0`.
 * @param[out] out_g_body   Vetor gravidade rotacionado ao chassi (`out_R * a_rest_chip`).
 * @return `true` em sucesso; `false` se o vetor linear estiver colinear a `z_b` ou nulo.
 */
bool imu_math_build_so3_from_axes(const float z_yaw_chip[3],
                                  const float corr_dx_chip[3],
                                  const float a_rest_chip[3],
                                  float out_R[3][3],
                                  float out_g_body[3]);

/**
 * @brief Verifica se uma matriz 3x3 pertence a `SO(3)` dentro de tolerância numérica rigorosa.
 *
 * @param R Matriz 3x3.
 * @param ortho_tol Tolerância máxima de `||R^T R - I||` e `|det(R) - 1|`.
 * @return `true` se ortogonal direta válida.
 */
bool imu_math_is_valid_so3(const float R[3][3], float ortho_tol);

/**
 * @brief Transforma uma amostra bruta do chip LSM6DS3 para o referencial do chassi usando a
 *        calibração 3D completa (bias no chip + matriz `SO(3)` + escala de guinada + gravidade `g_body`).
 *
 * @param[in]  calib          Bloco de calibração ativo.
 * @param[in]  gyro_chip      Velocidade angular bruta `[wx, wy, wz]` em rad/s.
 * @param[in]  accel_chip     Aceleração específica bruta `[ax, ay, az]` em m/s².
 * @param[out] out_gyro_body  Velocidade angular compensada no corpo `[wx, wy, wz]` (rad/s).
 * @param[out] out_accel_body Aceleração linear no ponto da IMU `[ax, ay, az]` (m/s²).
 */
void imu_math_transform_sample(const calib_blob_t *calib,
                               const float gyro_chip[3],
                               const float accel_chip[3],
                               float out_gyro_body[3],
                               float out_accel_body[3]);

/**
 * @brief Zera os acumuladores OLS de identificação do braço de alavanca 3D `r_imu_m`.
 */
void imu_math_lever_acc_init(imu_lever_arm_acc_t *acc);

/**
 * @brief Acumula uma amostra rotacional no corpo já rotacionada por `R_imu_to_body`.
 *
 * @param[in,out] acc           Acumulador OLS.
 * @param[in]     a_body        Aceleração linear medida no ponto da IMU `[ax, ay, az]` (m/s²).
 * @param[in]     w_body        Velocidade angular medida no corpo `[wx, wy, wz]` (rad/s).
 * @param[in]     alpha_z       Aceleração angular de guinada (Savitzky-Golay) em rad/s².
 * @param[in]     alpha_y       Aceleração angular de arfagem em rad/s² (0 se indisponível).
 * @param[in]     a_cm_x_est    Aceleração longitudinal do centro de massa via encoders (m/s²).
 */
void imu_math_lever_acc_push(imu_lever_arm_acc_t *acc,
                             const float a_body[3],
                             const float w_body[3],
                             float alpha_z,
                             float alpha_y,
                             float a_cm_x_est);

/**
 * @brief Resolve por OLS puro a posição 3D arbitrária da IMU no chassi (`r_imu_m[3]`),
 *        sem qualquer pull ou prior para coordenadas CAD fixas.
 *
 * @param[in]  acc          Acumulador populado em movimento rotacional.
 * @param[out] out_r_imu_m  Posição estimada `[rx, ry, rz]` em metros, clampada ao chassi.
 * @return `true` se houve excitação angular planar suficiente para identificar `(rx, ry)`.
 */
bool imu_math_solve_lever_arm_3d(const imu_lever_arm_acc_t *acc, float out_r_imu_m[3]);

/**
 * @brief Inicializa o acumulador metrológico de longa distância para calibração das rodas.
 *
 * @param[out] acc             Estrutura acumuladora.
 * @param[in]  mm_per_count_nom Escala nominal inicial (ex.: `MM_PER_COUNT_DEFAULT`).
 * @param[in]  track_width_mm   Bitola calibrada em mm (para compensação diferencial de arco).
 */
void imu_math_wheel_metrology_init(wheel_metrology_acc_t *acc,
                                   float mm_per_count_nom,
                                   float track_width_mm);

/**
 * @brief Integra um passo temporal na calibração metrológica longa, rejeitando/compensando
 *        derrapagens (slip), tremores mecânicos e desalinhamentos ocasionais.
 *
 * @param[in,out] acc           Acumulador metrológico.
 * @param[in]     d_ticks_l     Variação de ticks do encoder esquerdo neste passo.
 * @param[in]     d_ticks_r     Variação de ticks do encoder direito neste passo.
 * @param[in]     psi_rad       Erro instantâneo de alinhamento angular `wrap(theta - theta_ref)` em rad.
 * @param[in]     w_z_imu       Velocidade angular de guinada pela IMU (rad/s).
 * @param[in]     a_x_imu       Aceleração longitudinal no eixo das rodas pela IMU (m/s²).
 * @param[in]     dt_s          Intervalo real entre amostras em segundos.
 * @param[in]     has_imu       `true` se há leitura inercial 3D válida disponível para detectar slip.
 */
void imu_math_wheel_metrology_push(wheel_metrology_acc_t *acc,
                                   int32_t d_ticks_l,
                                   int32_t d_ticks_r,
                                   float psi_rad,
                                   float w_z_imu,
                                   float a_x_imu,
                                   float dt_s,
                                   bool has_imu);

/**
 * @brief Consolida a corrida metrológica longa (`actual_dist_mm`, padrão `2880,0 mm` = 18*16 cm)
 *        aplicando filtro robusto por Mediana/MAD sobre os sub-blocos contra tremores.
 *
 * @param[in]  acc            Acumulador preenchido ao longo da corrida.
 * @param[in]  actual_dist_mm Distância real percorrida no piso em mm (`>= 100,0 mm`).
 * @param[out] out_res        Estrutura com escalas `mm/tick`, `ticks/bloco` e voltas do motor.
 * @return `true` se os dados são válidos e consistentes para atualização da calibração.
 */
bool imu_math_wheel_metrology_finalize(const wheel_metrology_acc_t *acc,
                                       float actual_dist_mm,
                                       wheel_metrology_result_t *out_res);

/**
 * @brief Avalia a curva calibrada do APDS-9960 convertendo `(PDATA, CDATA)` em distância (mm).
 */
float imu_math_eval_ir_mm(const calib_ir_curve_t *c, uint16_t raw_prox, uint16_t raw_amb);

/**
 * @brief Ajusta os parâmetros `(alpha, beta, c_offset)` de um sensor APDS-9960 via
 *        Levenberg-Marquardt com ponderação Huber contra outliers ópticos.
 *
 * @param[in,out] curve    Curva inicial (recebe parâmetros ajustados em caso de convergência).
 * @param[in]     samples  Vetor de pares `(dist_mm, raw_prox, raw_ambient)`.
 * @param[in]     n_pts    Quantidade de amostras válidas.
 * @param[in]     max_iter Número máximo de iterações LM (ex.: 10).
 * @return `true` se a otimização convergiu com parâmetros fisicamente válidos.
 */
bool imu_math_fit_ir_curve_lm(calib_ir_curve_t *curve,
                              const imu_math_ir_sample_t *samples,
                              uint32_t n_pts,
                              uint32_t max_iter);

/**
 * @brief Calibra o ganho óptico `alpha` de um sensor APDS-9960 a partir de uma referência
 *        conhecida de parede em célula X TUR (`d_ref_mm`, considerando margem de ±5 mm).
 *
 * @param[in,out] curve    Curva a ajustar (`beta`, `d0_mm`, `p_crosstalk` preservados).
 * @param[in]     d_ref_mm Distância geométrica real entre face do sensor e parede (mm).
 * @param[in]     raw_prox Média robusta (ex.: mediana/trimmed mean) de `PDATA`.
 * @param[in]     raw_amb  Média de luz ambiente `CDATA`.
 * @return `true` se a leitura tem sinal suficiente e o novo `alpha` é fisicamente válido.
 */
bool imu_math_calibrate_ir_gain_at_distance(calib_ir_curve_t *curve,
                                            float d_ref_mm,
                                            float raw_prox,
                                            float raw_amb);

#ifdef __cplusplus
}
#endif
