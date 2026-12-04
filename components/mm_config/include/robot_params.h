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
 * @brief Tolerância construtiva máxima das paredes admitida no labirinto (5,0 mm).
 * @details Atualizada conforme nova especificação da arena X TUR (margem de erro
 *          de ±5 mm por parede, permitindo vão livre útil nominal entre 155 mm e 175 mm).
 */
#define MAZE_CONSTRUCT_TOL_MM       5.0f

/** @brief Vão livre mínimo e máximo fisicamente aceitos considerando tolerância de ±5 mm por parede. */
#define MAZE_GAP_MIN_VALID_MM       (MAZE_FREE_GAP_NOMINAL_MM - (2.0f * MAZE_CONSTRUCT_TOL_MM))
#define MAZE_GAP_MAX_VALID_MM       (MAZE_FREE_GAP_NOMINAL_MM + (2.0f * MAZE_CONSTRUCT_TOL_MM))

/** @brief Quantidade de blocos padrão e distância física alvo (2880 mm = 18*16 cm) da calibração longa das rodas. */
#define CALIB_WHEEL_LONG_CELLS      16U
#define CALIB_WHEEL_LONG_DIST_MM    ((float)CALIB_WHEEL_LONG_CELLS * MAZE_CELL_SIZE_MM)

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
 * @brief Coordenadas nominais de fábrica (apenas informativas) da IMU no chassi (metros).
 * @warning A autocalibração 3D (`imu_auto_calib`) NÃO força nem puxa a posição da IMU
 *          para estes valores — o sensor pode ser montado em QUALQUER lugar e sob
 *          QUALQUER orientação 3D no robô, sendo descobertos puramente por movimento e OLS.
 */
#define IMU_LEVER_X_CAD_M            (0.0f)
#define IMU_LEVER_Y_CAD_M            (0.0f)
#define IMU_LEVER_Z_CAD_M            (0.0f)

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
 * @brief Relação de redução da caixa de engrenagens do N20 (nova caixa: 100:1, 150 RPM @ 7,2–8,4 V).
 * @note Pode ser sobrescrita via flag de compilação `-DN20_GEAR_RATIO=100.0f`.
 */
#ifndef N20_GEAR_RATIO
#define N20_GEAR_RATIO              100.0f
#endif

/** @brief Incerteza nominal de fabricação da caixa de redução metálica N20 100:1. */
#define N20_GEAR_RATIO_TOL          1.5f

/**
 * @brief Contagens totais do encoder por volta completa da roda motriz.
 * @note Fórmula: `7 PPR * 4x quadratura * N20_GEAR_RATIO`
 *       (Para 100:1 -> `2800,0 contagens/volta da roda`, ou `0,074613 mm/tick` com pneu Ø66,5 mm).
 */
#define ENCODER_CPR_WHEEL           (N20_ENC_PPR_MOTOR * N20_QUADRATURE_FACTOR * N20_GEAR_RATIO)

/** @brief Diâmetro nominal padrão das rodas Ø65–68 mm em mm (sobrescrito por calibração longa `'c'`). */
#define WHEEL_DIAMETER_MM_DEFAULT   66.5f
#define WHEEL_DIAMETER_MM           WHEEL_DIAMETER_MM_DEFAULT

/** @brief Circunferência nominal da roda em mm (`pi * D` ≈ 208,916 mm). */
#define WHEEL_CIRCUMFERENCE_MM_DEFAULT (3.14159265f * WHEEL_DIAMETER_MM_DEFAULT)

/** @brief Bitola nominal padrão entre os centros dos pneus esquerdo e direito em mm (CAD). */
#define TRACK_WIDTH_MM_DEFAULT      111.2f
#define TRACK_WIDTH_MM              TRACK_WIDTH_MM_DEFAULT

/** @brief Fator nominal de conversão de contagens PCNT para deslocamento linear em mm/tick (`≈ 0,074613`). */
#define MM_PER_COUNT_DEFAULT        (WHEEL_CIRCUMFERENCE_MM_DEFAULT / ENCODER_CPR_WHEEL)

/** @brief Quantidade nominal de ticks de encoder e voltas do eixo do motor para percorrer 1 bloco (180 mm). */
#define TICKS_PER_CELL_DEFAULT      (MAZE_CELL_SIZE_MM / MM_PER_COUNT_DEFAULT)
#define MOTOR_REVS_PER_CELL_DEFAULT (TICKS_PER_CELL_DEFAULT / (N20_ENC_PPR_MOTOR * N20_QUADRATURE_FACTOR))

/** @brief Frequência do sinal PWM aplicado ao driver DRV8833 em Hz (acima do espectro audível). */
#define MOTOR_PWM_FREQ_HZ           25000U

/**
 * @brief Parâmetros eletromecânicos dos motores N20 100:1 (7,2 a 8,4 VDC, 150 RPM) e DRV8833.
 * @details
 * - Faixa de operação nominal do motor: `7,2 V` a `8,4 VDC` (casa diretamente com bateria Li-Ion 2S 18650).
 * - Velocidade angular sem carga: `150 RPM` na saída da redução `100:1` (`2,50 rot/s`).
 * - Com pneu Ø66,5 mm (`C = 208,92 mm`), a velocidade linear máxima em vazio é:
 *   `v_noload = (150 / 60) * 208,916 ≈ 522,29 mm/s`.
 * - Constante de força contra-eletromotriz linear equivalente:
 *   `Ke = 7,4 / 522,29 ≈ 0,01417 V/(mm/s)`.
 * - Esforço máximo permitido `0,95` aproveita a tensão total nominal sem saturar a modulação.
 */
#define MOTOR_MIN_OP_V              7.2f
#define MOTOR_NOMINAL_V             7.4f
#define MOTOR_MAX_OP_V              8.4f
#define BATTERY_NOMINAL_V           7.4f
#define BATTERY_MAX_V               8.4f
#define MOTOR_RA_OHM                6.5f
#define MOTOR_NO_LOAD_RPM           150.0f
#define MOTOR_NO_LOAD_RPM_6V        MOTOR_NO_LOAD_RPM
#define MOTOR_NOLOAD_V_MM_S         ((MOTOR_NO_LOAD_RPM / 60.0f) * WHEEL_CIRCUMFERENCE_MM_DEFAULT)
#define MOTOR_KE_V_PER_MM_S         (MOTOR_NOMINAL_V / MOTOR_NOLOAD_V_MM_S)
#define DRV8833_MAX_SAFE_CURRENT_A  1.45f
#define DRV8833_NFAULT_ENABLE_TRIP  0U

/** @brief Esforço normalizado máximo de atuação nos motores `[-0.95, +0.95]` em 2S (7,2–8,4 V). */
#define MOTOR_PWM_MAX_DUTY          0.95f

/**
 * @brief Fatores de inversão lógica de sentido dos motores e encoders para a caixa N20 100:1.
 * @details
 * A troca da caixa de redução (20,5:1 para 100:1) altera a paridade de engrenagens do
 * trem epicicloidal/planetário de redução, invertendo o sentido de rotação do eixo de
 * saída da roda em relação ao rotor traseiro onde o encoder magnético está montado.
 *
 * Para manter a convenção global do firmware (`+u` -> robô avança em `+X`; contagem
 * positiva de ticks -> rolamento frontal) sem alterar chicotes físicos nem o bootloader:
 * - `MOTOR_LEFT_DIR_SIGN` / `MOTOR_RIGHT_DIR_SIGN` invertem o sinal do comando PWM no DRV8833;
 * - `ENC_LEFT_DIR_SIGN` / `ENC_RIGHT_DIR_SIGN` invertem o sinal das contagens PCNT 4x na mesma
 *   proporção, preservando realimentação fechada coerente (`u > 0 <=> vel > 0 <=> +ticks`).
 */
#define MOTOR_LEFT_DIR_SIGN         (-1.0f)
#define MOTOR_RIGHT_DIR_SIGN        (-1.0f)
#define ENC_LEFT_DIR_SIGN           (-1)
#define ENC_RIGHT_DIR_SIGN          (-1)

/* ============================================================================
 * 4. Limites Dinâmicos e Cinemáticos — Modos EXPLORE vs FAST_RUN (N20 100:1 / 150 RPM)
 * ========================================================================== */

/** @name Perfil EXPLORE (Mapeamento seguro com giro estrito de 90° no próprio eixo) */
/** @{ */
#define EXPLORE_V_MAX_MM_S             260.0f
#define EXPLORE_V_TURN_MM_S            140.0f  /**< Teto de entrada/saída ao redor de pivôs de 90° */
#define EXPLORE_ACCEL_MM_S2            900.0f
#define EXPLORE_DECEL_MM_S2            1100.0f
#define EXPLORE_OMEGA_MAX_RAD_S        3.8f
#define EXPLORE_ALPHA_MAX_RAD_S2       18.0f
#define EXPLORE_PIVOT_OMEGA_MAX_RAD_S  2.20f   /**< Velocidade angular máxima suave em pivô de 90° (Explore) */
#define EXPLORE_PIVOT_ALPHA_MAX_RAD_S2 7.5f    /**< Aceleração angular máxima em pivô de 90° (Explore) */
/** @} */

/** @name Perfil FAST_RUN (Retas em máxima tração + pivôs estritos de 90° no próprio eixo) */
/** @{ */
#define FAST_V_MAX_MM_S                440.0f
#define FAST_V_TURN_90_MM_S            200.0f  /**< Teto de entrada/saída ao redor de pivôs de 90° (Fast) */
#define FAST_V_TURN_180_MM_S           160.0f
#define FAST_V_DIAG_MM_S               380.0f
#define FAST_ACCEL_MM_S2               1500.0f
#define FAST_DECEL_MM_S2               1800.0f
#define FAST_JERK_MAX_MM_S3            12000.0f
#define FAST_OMEGA_MAX_RAD_S           5.2f
#define FAST_ALPHA_MAX_RAD_S2          28.0f
#define FAST_PIVOT_OMEGA_MAX_RAD_S     2.80f   /**< Velocidade angular máxima suave em pivô de 90° (Fast Run) */
#define FAST_PIVOT_ALPHA_MAX_RAD_S2    10.5f   /**< Aceleração angular máxima em pivô de 90° (Fast Run) */
/** @} */

/** @name Variação de Velocidade em Curvas 90° e Suavização S-Curve / PID de Pivô */
/** @{ */
#define TURN_APPROACH_SLOW_DIST_MM     90.0f   /**< Janela espacial de desaceleração progressiva pré-pivô 90° */
#define TURN_APPROACH_DECEL_SCALE      0.72f   /**< Atenuação da desaceleração antes de curvas (mais macia) */
#define TURN_EXIT_ACCEL_SCALE          0.80f   /**< Atenuação da aceleração imediatamente após pivô 90° */
#define PIVOT_JERK_MAX_RAD_S3          85.0f   /**< Limite de jerk angular (S-curve) em pivôs de 90° */
#define PIVOT_MIN_START_OMEGA_RAD_S    0.45f   /**< Banda inicial suave de partida do pivô (rad/s) */
#define PIVOT_CREEP_ZONE_RAD           0.14f   /**< Zona final de pouso linear (~8,0 deg) sem overshoot */
#define PIVOT_PID_KP_SCALE             0.72f   /**< Reduz P em 28% no pivô para evitar degraus bruscos no PWM */
#define PIVOT_PID_KI_SCALE             0.45f   /**< Reduz I no pivô evitando windup durante aceleração/frenagem */
#define PIVOT_PID_KD_SCALE             1.15f   /**< Reforça D em +15% para amortecer o assentamento em 90° */
/** @} */

/** @brief Tempo de acomodação (ms) após pivô de 90° antes de liberar leituras IR e de mapeamento. */
#define MOTION_POST_TURN_SETTLE_MS  60U

/** @brief Limite máximo permitido para deriva do bias online do giroscópio (garantia de referência). */
#define IMU_BIAS_WZ_MAX_ABS_RAD_S   0.035f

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

/** @name Ganhos iniciais PID de velocidade linear (recalculados para N20 100:1 / 150 RPM) */
/** @{ */
#define KP_VEL_LIN_INIT             0.0022f
#define KI_VEL_LIN_INIT             0.0180f
#define KD_VEL_LIN_INIT             0.00003f
/** @} */

/** @name Ganhos iniciais PID de velocidade angular / yaw (entrada: erro rad/s, saída: esforço diferencial) */
/** @{ */
#define KP_OMEGA_INIT               0.140f
#define KI_OMEGA_INIT               0.900f
#define KD_OMEGA_INIT               0.0015f
/** @} */

/** @name Ganhos iniciais de malha externa de orientação e alinhamento em célula */
/** @{ */
#define KP_HEADING_INIT             5.5f
#define KD_HEADING_INIT             0.20f
#define KP_WALL_ALIGN_INIT          0.032f
#define KD_WALL_ALIGN_INIT          0.005f
#define WALL_ALIGN_MAX_OMEGA_RAD_S  2.0f
#define KP_FRONT_DIST_INIT          3.5f
#define FRONT_STOP_DIST_MM          24.0f
/** @} */

/** @name Parâmetros do estimador online RLS (Recursive Least Squares) e detecção de falha (100:1 / 150 RPM) */
/** @{ */
#define RLS_LAMBDA_FORGET           0.995f   /**< Fator de esquecimento exponencial do RLS */
#define RLS_KV_INIT                 0.00190f /**< Estimativa inicial (~1 / 522 mm/s) para 100:1 + Ø66,5 mm */
#define SLIP_RESIDUAL_THRESH_MM_S   95.0f    /**< Diferença máxima de velocidade entre odometria e IMU/modelo */
#define STALL_PWM_MIN               0.30f    /**< Esforço mínimo para suspeitar de motor travado */
#define STALL_VEL_MAX_MM_S          10.0f    /**< Velocidade abaixo da qual caracteriza stall */
#define STALL_TIMEOUT_MS            250U     /**< Persistência contínua de stall para disparar proteção */
/** @} */

/** @name Detecção Física de Colisão / Patinagem / Buraco, ZUPT, Controle Aberto e Relocalização */
/** @{ */
/** @brief Resíduo longitudinal `|a_imu_x - a_enc_x|` (m/s²) para identificar patinagem instantânea das rodas. */
#define ACC_SLIP_DIFF_THRESH_M_S2       2.2f
/** @brief Diferença angular `|omega_enc - omega_gyro|` (rad/s) indicativa de derrapagem diferencial ou roda no ar. */
#define OMEGA_SLIP_DIFF_THRESH_RAD_S    0.85f
/** @brief Desaceleração longitudinal de pico no referencial do corpo (m/s²) associada a choque mecânico frontal. */
#define COLLISION_ACC_PEAK_M_S2         4.8f
/** @brief Aceleração lateral de pico fora de curva (m/s²) indicativa de impacto lateral contra parede ou poste. */
#define COLLISION_ACC_LAT_PEAK_M_S2     5.5f
/** @brief Impulso de queda abrupta de velocidade (mm/s) auxiliar na confirmação de colisão em movimento. */
#define COLLISION_DV_IMPULSE_MM_S       110.0f
/** @brief Divergência `|a_imu - a_enc|` (m/s²) característica de rodas patinando contra obstáculo rígido. */
#define COLLISION_ACC_DIFF_THRESH_M_S2  3.8f
/** @brief Tempo mínimo de persistência (ms) para confirmar colisão evitando falsos positivos em pequenos solavancos. */
#define COLLISION_PERSIST_MS            18U
/** @brief Limiar vertical `|a_body_z|` (m/s², sem gravidade) para distinguir passagem em buraco/desnível de colisão. */
#define BUMP_ACC_Z_THRESH_M_S2          2.8f
/** @brief Janela de retenção (ms) após pico em Z protegendo o giroscópio 3D contra puxão pelos encoders/IR no buraco. */
#define BUMP_HOLD_MS                    80U

/** @brief Velocidade máxima dos encoders (mm/s) admitida para declarar repouso físico no ZUPT oportunístico. */
#define ZUPT_VEL_THRESH_MM_S            6.0f
/** @brief Taxa angular residual máxima (rad/s) em torno de `b_wz` para validar repouso inercial no ZUPT. */
#define ZUPT_GYRO_THRESH_RAD_S          0.06f
/** @brief Aceleração linear residual máxima (m/s²) tolerada durante estabilização para habilitar ZUPT seguro. */
#define ZUPT_ACC_THRESH_M_S2            0.45f
/** @brief Tempo de imobilidade contínua (ms) em movimento antes de ativar atualização ZUPT (bias + v=0). */
#define ZUPT_HOLD_MS                    35U
/** @brief Caixa fechada de saturação do bias longitudinal residual `b_ax` (m/s²) estimado em ZUPT/cruzeiro limpo. */
#define IMU_BIAS_AX_MAX_ABS_M_S2        0.85f

/** @brief Ganho transversal em área aberta sem paredes para retornar suavemente à linha central cardeal. */
#define CT_GAIN_K_OPEN                  2.6f
/** @brief Ângulo máximo de ataque transversal (rad, ~16 deg) imposto pela correção cross-track em pista aberta. */
#define CT_MAX_ANGLE_RAD                0.28f
/** @brief Velocidade mínima efetiva (mm/s) usada no denominador de `atan2` para evitar oscilações em baixa marcha. */
#define CT_SOFT_VEL_MM_S                120.0f

/** @brief Contagem consecutiva de divergência topológica entre APDS-9960 e mapa antes de disparar relocalização. */
#define RELOC_MISMATCH_TRIGGER_CNT      3U
/** @brief Confiança mínima a posteriori `[0..1]` da célula vencedora para aceitar relocalização sem encoders. */
#define RELOC_CONF_MIN                  0.62f
/** @brief Margem mínima entre a maior e a segunda maior probabilidade do filtro Bayesiano de posição discreta. */
#define RELOC_MARGIN_MIN                0.18f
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
