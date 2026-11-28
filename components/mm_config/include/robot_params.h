/**
 * @file robot_params.h
 * @brief Parâmetros físicos, geométricos, cinemáticos, de controle e regras do
 *        torneio X TUR (UFU 2026) para o robô Micromouse MicroRato.
 *
 * @details
 * Unidades padronizadas em todo o firmware:
 * - Distâncias e dimensões geométricas do labirinto/robô: milímetros (`mm`)
 * - Velocidades lineares: milímetros por segundo (`mm/s`)
 * - Acelerações lineares de trajetória: milímetros por segundo² (`mm/s²`)
 * - Medidas inerciais brutas/filtradas e gravidade: SI (`m/s²`, `rad`, `rad/s`, `rad/s²`)
 * - Temporização de controle e budgets de prova: milissegundos (`ms`) ou microssegundos (`us`)
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. Geometria e Tolerâncias da Arena — Regulamento X TUR (UFU 2026)
 * ========================================================================== */

/** @brief Dimensão máxima da grade do labirinto (16x16 células na categoria oficial). */
#define MAZE_MAX_SIZE               16U

/** @brief Passo nominal centro-a-centro de cada célula do labirinto em mm. */
#define MAZE_CELL_SIZE_MM           180.0f

/** @brief Espessura nominal das paredes do labirinto em mm. */
#define MAZE_WALL_THICKNESS_MM      15.0f

/**
 * @brief Vão livre nominal entre faces internas de paredes opostas em mm.
 * @note Cálculo: `MAZE_CELL_SIZE_MM - MAZE_WALL_THICKNESS_MM = 180.0 - 15.0 = 165.0 mm`.
 */
#define MAZE_FREE_GAP_NOMINAL_MM    (MAZE_CELL_SIZE_MM - MAZE_WALL_THICKNESS_MM)

/**
 * @brief Tolerância construtiva máxima admitida no regulamento X TUR em mm.
 * @note Paredes desalinhadas ou junções podem reduzir localmente o vão útil,
 *       justificando o mapeamento geométrico real por célula em `maze_cell_t`.
 */
#define MAZE_CONSTRUCT_TOL_MM       30.0f

/** @brief Altura padrão das paredes do labirinto Micromouse em mm (Regra X TUR 2026, p. 14). */
#define MAZE_WALL_HEIGHT_MM         60.0f

/* ============================================================================
 * 2. Dimensões do Chassi e Offsets dos Sensores APDS-9960 (Fusion 360 Montagem)
 * ========================================================================== */

/** @brief Limite máximo regulamentar de largura e comprimento do robô em mm (Regra X TUR). */
#define ROBOT_MAX_DIM_MM            160.0f

/** @brief Largura total externa entre as faces laterais dos pneus Ø65–68 mm em mm (CAD). */
#define ROBOT_WIDTH_MM              136.2f

/** @brief Comprimento total do envelope do chassi em mm (`ROBOT_FRONT_EXTENT_MM + ROBOT_REAR_EXTENT_MM`). */
#define ROBOT_LENGTH_MM             103.1f

/**
 * @brief Extensão longitudinal frontal e traseira medidas a partir da origem no ponto médio
 *        do eixo das rodas motrizes (referencial do corpo +X para frente, Fusion 360).
 * @note  Como `ROBOT_FRONT_EXTENT_MM != ROBOT_REAR_EXTENT_MM`, o centro geométrico do envelope
 *        fica deslocado `+ROBOT_ENVELOPE_OFFSET_X_MM` à frente do eixo das rodas.
 */
#define ROBOT_FRONT_EXTENT_MM        68.5f
#define ROBOT_REAR_EXTENT_MM         34.6f

/** @brief Deslocamento longitudinal do centro do envelope em relação ao eixo das rodas (mm). */
#define ROBOT_ENVELOPE_OFFSET_X_MM   (0.5f * (ROBOT_FRONT_EXTENT_MM - ROBOT_REAR_EXTENT_MM))

/** @brief Raio máximo de varredura rotacional medido a partir do eixo das rodas (mm, CAD). */
#define ROBOT_PIVOT_RADIUS_MM        77.3f

/** @brief Metade do comprimento longitudinal do pneu Ø65–68 mm em contato/projeção lateral (mm). */
#define ROBOT_TIRE_HALF_LEN_MM       34.5f

/** @brief Folga lateral nominal de cada lado dentro do corredor de 165 mm livres (mm). */
#define ROBOT_LAT_CLEARANCE_NOM_MM   (0.5f * (MAZE_FREE_GAP_NOMINAL_MM - ROBOT_WIDTH_MM))

/** @brief Gate geométrico universal de corredores diagonais a 45° entre postes de 15 mm. */
#define TRAJ_DIAG_CLEARANCE_MIN_MM   12.0f
#define ROBOT_DIAG_FREE_WIDTH_MM(gap_mm) (((gap_mm) * 0.70710678f) - (0.70710678f * MAZE_WALL_THICKNESS_MM))
#define ROBOT_CAN_DIAG_45(gap_mm)    ((ROBOT_DIAG_FREE_WIDTH_MM(gap_mm) - ROBOT_WIDTH_MM) >= TRAJ_DIAG_CLEARANCE_MIN_MM)

/**
 * @brief Prior CAD 3D da posição da IMU LSM6DS3 no referencial do corpo (metros),
 *        com origem no ponto médio do eixo das rodas (+X frente, +Y esquerda, +Z cima).
 * @note  Placa montada verticalmente na parede interna direita; preserva `rz = -15,7 mm`
 *        para compensar integralmente `alpha x r + omega x (omega x r)` na cinemática 3D.
 */
#define IMU_LEVER_X_CAD_M            (+0.0325f)
#define IMU_LEVER_Y_CAD_M            (-0.0319f)
#define IMU_LEVER_Z_CAD_M            (-0.0157f)

/**
 * @brief Offsets físicos dos 3 sensores APDS-9960 no referencial do corpo do robô.
 * @details
 * Origem `(0, 0)` no ponto médio do eixo das rodas motrizes:
 * - `+X`: sentido frontal do robô
 * - `+Y`: lado esquerdo do robô
 *
 * @note `L_FRONT_MM`: distância longitudinal da origem até a face do sensor frontal.
 * @note `L_SIDE_MM`: avanço longitudinal `+X` dos sensores laterais à frente do eixo
 *       (permite detectar aberturas laterais e postes antecipadamente em movimento).
 * @note `W_SIDE_MM`: afastamento lateral `|Y|` de cada sensor lateral em relação ao
 *       eixo de simetria longitudinal; a distância da linha central até a parede é
 *       `W_SIDE_MM + dist_lateral_mm`.
 */
#define SENSOR_IR_L_FRONT_MM        68.0f
#define SENSOR_IR_L_SIDE_MM         50.1f
#define SENSOR_IR_W_SIDE_MM         36.0f

/** @brief Altura do plano óptico dos 3 APDS-9960 em relação ao piso da arena (mm, CAD). */
#define SENSOR_IR_Z_GROUND_MM       25.3f

/** @brief Aliases curtos para os offsets dos sensores IR APDS-9960 (mm). */
#define L_FRONT_MM                  SENSOR_IR_L_FRONT_MM
#define L_SIDE_MM                   SENSOR_IR_L_SIDE_MM
#define W_SIDE_MM                   SENSOR_IR_W_SIDE_MM

/** @brief Ângulo nominal de apontamento lateral dos sensores laterais (0 = ortogonal). */
#define SENSOR_IR_SIDE_YAW_RAD      0.0f

/** @brief Faixa útil de medição calibrada para o APDS-9960 em mm. */
#define SENSOR_IR_MIN_VALID_MM      6.0f
#define SENSOR_IR_MAX_VALID_MM      220.0f

/**
 * @brief Limiar geométrico nominal da distância do centro do robô até uma parede (mm)
 *        utilizado como referência rápida na atualização de presença de parede.
 * @note Metade da célula = 90 mm; face interna nominal = 82,5 mm; com margem para
 *       abertura/desalinhamento, leituras abaixo de ~125 mm a partir do centro ou
 *       ~135 mm frontais indicam parede provável.
 */
#define WALL_DETECT_SIDE_THRESH_MM  125.0f
#define WALL_DETECT_FRONT_THRESH_MM 145.0f

/* ============================================================================
 * 3. Trem de Força (Micromotores N20 + Encoders + Cinemática Diferencial)
 * ========================================================================== */

/** @brief Pulsos por rotação (PPR) por canal no eixo traseiro do motor N20. */
#define N20_ENC_PPR_MOTOR           7.0f

/** @brief Fator de decodificação em quadratura completa (4x: bordas A↑, A↓, B↑, B↓). */
#define N20_QUADRATURE_FACTOR       4.0f

/**
 * @brief Relação de redução da caixa de engrenagens do N20 (configurável: ex. 30.0f ou 50.0f).
 * @note Pode ser sobrescrita via flag de compilação `-DN20_GEAR_RATIO=30.0f`.
 */
#ifndef N20_GEAR_RATIO
#define N20_GEAR_RATIO              20.5f
#endif

/** @brief Incerteza nominal de fabricação da caixa de redução planetária/metálica N20. */
#define N20_GEAR_RATIO_TOL          0.3f

/**
 * @brief Contagens totais do encoder por volta completa da roda motriz.
 * @note Fórmula: `7 PPR * 4x quadratura * N20_GEAR_RATIO`
 *       (Ex.: 20,5:1 -> 574,0 contagens/volta; faixa nominal ±0,3 -> 565,6..582,4 contagens/volta).
 */
#define ENCODER_CPR_WHEEL           (N20_ENC_PPR_MOTOR * N20_QUADRATURE_FACTOR * N20_GEAR_RATIO)

/** @brief Diâmetro nominal padrão das rodas Ø65–68 mm em mm (sobrescrito por calibração `'c'`). */
#define WHEEL_DIAMETER_MM_DEFAULT   66.5f
#define WHEEL_DIAMETER_MM           WHEEL_DIAMETER_MM_DEFAULT

/** @brief Circunferência nominal da roda em mm (`pi * D`). */
#define WHEEL_CIRCUMFERENCE_MM_DEFAULT (3.14159265f * WHEEL_DIAMETER_MM_DEFAULT)

/** @brief Bitola nominal padrão entre os centros dos pneus esquerdo e direito em mm (CAD). */
#define TRACK_WIDTH_MM_DEFAULT      111.2f
#define TRACK_WIDTH_MM              TRACK_WIDTH_MM_DEFAULT

/** @brief Fator nominal de conversão de contagens PCNT para deslocamento linear em mm/tick. */
#define MM_PER_COUNT_DEFAULT        (WHEEL_CIRCUMFERENCE_MM_DEFAULT / ENCODER_CPR_WHEEL)

/** @brief Frequência do sinal PWM aplicado ao driver DRV8833 em Hz (acima do espectro audível). */
#define MOTOR_PWM_FREQ_HZ           25000U

/**
 * @brief Parâmetros elétricos dos motores N20 6 V 750 RPM, bateria Li-Ion 2S 18650
 *        e limites de corrente seguros para o estágio de potência DRV8833.
 * @note  Datasheet DRV8833: 1,5 A RMS contínuos / 2,0 A pico por ponte H. Com R_a = 3,75 Ohm,
 *        limitar o esforço máximo a 0,85 e restringir a corrente preditiva a 1,45 A evita
 *        desarme por OCP (Sobrecorrente) em 2S cheia (8,4 V).
 */
#define MOTOR_NOMINAL_V             6.0f
#define BATTERY_NOMINAL_V           7.4f
#define BATTERY_MAX_V               8.4f
#define MOTOR_RA_OHM                3.75f
#define MOTOR_NO_LOAD_RPM_6V        750.0f
#define MOTOR_KE_V_PER_MM_S         (MOTOR_NOMINAL_V / ((MOTOR_NO_LOAD_RPM_6V / 60.0f) * WHEEL_CIRCUMFERENCE_MM_DEFAULT))
#define DRV8833_MAX_SAFE_CURRENT_A  1.45f
#define DRV8833_NFAULT_ENABLE_TRIP  0U

/** @brief Esforço normalizado máximo de atuação nos motores `[-0.85, +0.85]` (~6,3–7,1 V em 2S). */
#define MOTOR_PWM_MAX_DUTY          0.85f

/* ============================================================================
 * 4. Limites Dinâmicos e Cinemáticos — Modos EXPLORE vs FAST_RUN
 * ========================================================================== */

/** @name Perfil EXPLORE (Mapeamento seguro e determinístico para rodas Ø66,5 mm / 20,5:1) */
/** @{ */
#define EXPLORE_V_MAX_MM_S          400.0f
#define EXPLORE_V_TURN_MM_S         220.0f
#define EXPLORE_ACCEL_MM_S2         1400.0f
#define EXPLORE_DECEL_MM_S2         1600.0f
#define EXPLORE_OMEGA_MAX_RAD_S     5.5f
#define EXPLORE_ALPHA_MAX_RAD_S2    30.0f
/** @} */

/** @name Perfil FAST_RUN (Corrida de velocidade respeitando folga lateral reduzida e limite DRV8833) */
/** @{ */
#define FAST_V_MAX_MM_S             1350.0f
#define FAST_V_TURN_90_MM_S         450.0f
#define FAST_V_TURN_180_MM_S        400.0f
#define FAST_V_DIAG_MM_S            950.0f
#define FAST_ACCEL_MM_S2            2800.0f
#define FAST_DECEL_MM_S2            3200.0f
#define FAST_JERK_MAX_MM_S3         22000.0f
#define FAST_OMEGA_MAX_RAD_S        9.5f
#define FAST_ALPHA_MAX_RAD_S2       55.0f
/** @} */

/** @brief Coeficiente de atrito pneu-piso padrão usado para limitar `v² / R <= mu * g`. */
#define MU_FLOOR_DEFAULT            0.65f

/** @brief Aceleração gravitacional padrão em m/s² (usada antes da calibração local). */
#define GRAVITY_DEFAULT_M_S2        9.80665f

/* ============================================================================
 * 5. Ganhos Iniciais de Controle (PID, Alinhamento IR, RLS e Fusão Sensorial)
 * ========================================================================== */

/** @brief Frequência e passo da malha fechada de controle de movimento (1 kHz). */
#define CTRL_LOOP_HZ                1000U
#define CTRL_LOOP_DT_S              0.001f

/** @name Ganhos iniciais PID de velocidade linear (entrada: erro em mm/s, saída: esforço [-0.85, 0.85]) */
/** @{ */
#define KP_VEL_LIN_INIT             0.00045f
#define KI_VEL_LIN_INIT             0.0040f
#define KD_VEL_LIN_INIT             0.000008f
/** @} */

/** @name Ganhos iniciais PID de velocidade angular / yaw (entrada: erro rad/s, saída: esforço diferencial) */
/** @{ */
#define KP_OMEGA_INIT               0.030f
#define KI_OMEGA_INIT               0.200f
#define KD_OMEGA_INIT               0.00035f
/** @} */

/** @name Ganhos iniciais de malha externa de orientação e alinhamento em célula */
/** @{ */
#define KP_HEADING_INIT             6.0f
#define KD_HEADING_INIT             0.18f
#define KP_WALL_ALIGN_INIT          0.032f
#define KD_WALL_ALIGN_INIT          0.005f
#define WALL_ALIGN_MAX_OMEGA_RAD_S  2.2f
#define KP_FRONT_DIST_INIT          4.0f
#define FRONT_STOP_DIST_MM          24.0f
/** @} */

/** @name Parâmetros do estimador online RLS (Recursive Least Squares) e detecção de falha */
/** @{ */
#define RLS_LAMBDA_FORGET           0.995f   /**< Fator de esquecimento exponencial do RLS */
#define RLS_KV_INIT                 0.00032f /**< Estimativa inicial (esforço / (mm/s)) para 20,5:1 + Ø66,5 mm */
#define SLIP_RESIDUAL_THRESH_MM_S   220.0f   /**< Diferença máxima entre odometria e IMU/modelo */
#define STALL_PWM_MIN               0.35f    /**< Esforço mínimo para suspeitar de motor travado */
#define STALL_VEL_MAX_MM_S          20.0f    /**< Velocidade abaixo da qual caracteriza stall */
#define STALL_TIMEOUT_MS            220U     /**< Persistência contínua de stall para disparar proteção */
/** @} */

/* ============================================================================
 * 6. Temporização da IHM, Budgets de Prova (X TUR) e Períodos das Tasks RTOS
 * ========================================================================== */

/** @name Tempos da Interface Homem-Máquina (Botão Key1 + LED WS2812 + Gesto Frontal) */
/** @{ */
#define HMI_BTN_DEBOUNCE_MS         25U      /**< Debounce por software do botão Key1 */
#define HMI_MULTICLICK_WINDOW_MS    380U     /**< Janela para agrupar 1..4 cliques rápidos */
#define HMI_LONG_PRESS_MS           1000U    /**< Duração mínima para reconhecer pressão longa */
#define HMI_ARM_COUNTDOWN_MS        2000U    /**< Contagem regressiva visual antes da largada */
#define HMI_WAVE_TRIGGER_MM         60.0f    /**< Distância da mão no APDS9960 frontal para largada */
/** @} */

/** @name Orçamentos de Tempo da Competição X TUR (UFU 2026) */
/** @{ */
#define TUR_BUDGET_6X6_MS           90000U   /**< Budget de exploração alvo em arena 6x6 (90 s) */
#define TUR_BUDGET_16X16_MS         240000U  /**< Budget de exploração alvo em arena 16x16 (240 s) */
#define TUR_ROUND_LIMIT_MS          600000U  /**< Limite total regulamentar por tentativa (600 s = 10 min) */
/** @} */

/** @name Períodos nominais das tarefas FreeRTOS (ms / Hz) */
/** @{ */
#define TASK_CTRL_PERIOD_MS         1U       /**< Controle motor, PCNT e fusão EKF @ 1000 Hz */
#define TASK_I2C0_PERIOD_MS         2U       /**< Leitura IMU LSM6DS3 + APDS frontal @ ~500 Hz */
#define TASK_I2C1_PERIOD_MS         5U       /**< Leitura alternada APDS esquerdo/direito @ 100 Hz/lado */
#define TASK_NAV_PERIOD_MS          10U      /**< Mapeamento Bayesiano, Flood Fill e planejamento @ 100 Hz */
#define TASK_HMI_PERIOD_MS          10U      /**< Polling botão Key1 e efeitos LED WS2812 @ 100 Hz */
#define TASK_VIZ_PERIOD_MS          100U     /**< Telemetria UART ASCII e resumo do labirinto @ 10 Hz */
/** @} */

#ifdef __cplusplus
}
#endif
