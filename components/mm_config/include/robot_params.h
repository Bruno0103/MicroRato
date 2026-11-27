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

/** @brief Altura padrão das paredes do labirinto Micromouse em mm. */
#define MAZE_WALL_HEIGHT_MM         50.0f

/* ============================================================================
 * 2. Dimensões do Chassi e Offsets dos Sensores APDS-9960
 * ========================================================================== */

/** @brief Limite máximo regulamentar de largura e comprimento do robô em mm. */
#define ROBOT_MAX_DIM_MM            160.0f

/** @brief Largura total nominal do robô em mm (<= ROBOT_MAX_DIM_MM). */
#define ROBOT_WIDTH_MM              108.0f

/** @brief Comprimento total nominal do robô em mm (<= ROBOT_MAX_DIM_MM). */
#define ROBOT_LENGTH_MM             118.0f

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
#define SENSOR_IR_L_FRONT_MM        52.0f
#define SENSOR_IR_L_SIDE_MM         34.0f
#define SENSOR_IR_W_SIDE_MM         44.0f

/** @brief Aliases curtos para os offsets dos sensores IR APDS-9960 (mm). */
#define L_FRONT_MM                  SENSOR_IR_L_FRONT_MM
#define L_SIDE_MM                   SENSOR_IR_L_SIDE_MM
#define W_SIDE_MM                   SENSOR_IR_W_SIDE_MM

/** @brief Ângulo nominal de apontamento lateral dos sensores laterais (0 = ortogonal). */
#define SENSOR_IR_SIDE_YAW_RAD      0.0f

/** @brief Faixa útil de medição calibrada para o APDS-9960 em mm. */
#define SENSOR_IR_MIN_VALID_MM      8.0f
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
#define N20_GEAR_RATIO              50.0f
#endif

/**
 * @brief Contagens totais do encoder por volta completa da roda motriz.
 * @note Fórmula: `7 PPR * 4x quadratura * N20_GEAR_RATIO`
 *       (Ex.: 50:1 -> 1400 contagens/volta; 30:1 -> 840 contagens/volta).
 */
#define ENCODER_CPR_WHEEL           (N20_ENC_PPR_MOTOR * N20_QUADRATURE_FACTOR * N20_GEAR_RATIO)

/** @brief Diâmetro nominal padrão das rodas com pneu de silicone em mm (sobrescrito por calibração). */
#define WHEEL_DIAMETER_MM_DEFAULT   32.0f
#define WHEEL_DIAMETER_MM           WHEEL_DIAMETER_MM_DEFAULT

/** @brief Circunferência nominal da roda em mm (`pi * D`). */
#define WHEEL_CIRCUMFERENCE_MM_DEFAULT (3.14159265f * WHEEL_DIAMETER_MM_DEFAULT)

/** @brief Bitola nominal padrão entre os centros das rodas esquerda e direita em mm. */
#define TRACK_WIDTH_MM_DEFAULT      88.0f
#define TRACK_WIDTH_MM              TRACK_WIDTH_MM_DEFAULT

/** @brief Fator nominal de conversão de contagens PCNT para deslocamento linear em mm/tick. */
#define MM_PER_COUNT_DEFAULT        (WHEEL_CIRCUMFERENCE_MM_DEFAULT / ENCODER_CPR_WHEEL)

/** @brief Frequência do sinal PWM aplicado ao driver DRV8833 em Hz (acima do espectro audível). */
#define MOTOR_PWM_FREQ_HZ           25000U

/** @brief Esforço normalizado máximo de atuação nos motores `[-1.0, +1.0]`. */
#define MOTOR_PWM_MAX_DUTY          1.0f

/** @brief Tensão nominal da bateria LiPo 2S utilizada para compensação de ganho (V). */
#define BATTERY_NOMINAL_V           7.4f

/* ============================================================================
 * 4. Limites Dinâmicos e Cinemáticos — Modos EXPLORE vs FAST_RUN
 * ========================================================================== */

/** @name Perfil EXPLORE (Mapeamento seguro e determinístico) */
/** @{ */
#define EXPLORE_V_MAX_MM_S          450.0f
#define EXPLORE_V_TURN_MM_S         260.0f
#define EXPLORE_ACCEL_MM_S2         1800.0f
#define EXPLORE_DECEL_MM_S2         2000.0f
#define EXPLORE_OMEGA_MAX_RAD_S     8.0f
#define EXPLORE_ALPHA_MAX_RAD_S2    45.0f
/** @} */

/** @name Perfil FAST_RUN (Corrida de velocidade com curvas em clotoide/diagonais) */
/** @{ */
#define FAST_V_MAX_MM_S             1400.0f
#define FAST_V_TURN_90_MM_S         550.0f
#define FAST_V_TURN_180_MM_S        480.0f
#define FAST_V_DIAG_MM_S            1100.0f
#define FAST_ACCEL_MM_S2            4500.0f
#define FAST_DECEL_MM_S2            5000.0f
#define FAST_JERK_MAX_MM_S3         35000.0f
#define FAST_OMEGA_MAX_RAD_S        14.0f
#define FAST_ALPHA_MAX_RAD_S2       90.0f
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

/** @name Ganhos iniciais PID de velocidade linear (entrada: erro em mm/s, saída: esforço [-1, 1]) */
/** @{ */
#define KP_VEL_LIN_INIT             0.0014f
#define KI_VEL_LIN_INIT             0.0120f
#define KD_VEL_LIN_INIT             0.00002f
/** @} */

/** @name Ganhos iniciais PID de velocidade angular / yaw (entrada: erro rad/s, saída: esforço diferencial) */
/** @{ */
#define KP_OMEGA_INIT               0.065f
#define KI_OMEGA_INIT               0.450f
#define KD_OMEGA_INIT               0.0008f
/** @} */

/** @name Ganhos iniciais de malha externa de orientação e alinhamento em célula */
/** @{ */
#define KP_HEADING_INIT             6.0f
#define KD_HEADING_INIT             0.18f
#define KP_WALL_ALIGN_INIT          0.025f
#define KD_WALL_ALIGN_INIT          0.004f
#define WALL_ALIGN_MAX_OMEGA_RAD_S  2.5f
#define KP_FRONT_DIST_INIT          4.0f
#define FRONT_STOP_DIST_MM          42.0f
/** @} */

/** @name Parâmetros do estimador online RLS (Recursive Least Squares) e detecção de falha */
/** @{ */
#define RLS_LAMBDA_FORGET           0.995f   /**< Fator de esquecimento exponencial do RLS */
#define RLS_KV_INIT                 0.0011f  /**< Estimativa inicial (esforço / (mm/s)) por motor */
#define SLIP_RESIDUAL_THRESH_MM_S   180.0f   /**< Diferença máxima entre odometria e IMU/modelo */
#define STALL_PWM_MIN               0.45f    /**< Esforço mínimo para suspeitar de motor travado */
#define STALL_VEL_MAX_MM_S          15.0f    /**< Velocidade abaixo da qual caracteriza stall */
#define STALL_TIMEOUT_MS            250U     /**< Persistência contínua de stall para disparar proteção */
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
