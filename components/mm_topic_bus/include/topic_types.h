/**
 * @file topic_types.h
 * @brief Definições de todas as mensagens trafegadas pelo barramento `mm_topic_bus`.
 *
 * @details
 * Todas as estruturas são projetadas como POD (Plain Old Data) de tamanho fixo,
 * permitindo tráfego determinístico por cópia em filas estáticas FreeRTOS sem
 * ponteiros pendentes ou alocação dinâmica em runtime.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "maze_types.h"
#include "motion_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Tópico `ODOM_RAW` — Leituras brutas e incrementais dos encoders em quadratura (PCNT).
 * @details Publicado a 1 kHz pela malha de controle após leitura e reset/diferença dos contadores.
 */
typedef struct {
    int64_t timestamp_us;     /**< Carimbo temporal em microssegundos (`esp_timer_get_time()`) */
    int32_t delta_ticks_left; /**< Variação de contagens no encoder esquerdo durante `dt_s` */
    int32_t delta_ticks_right;/**< Variação de contagens no encoder direito durante `dt_s` */
    int64_t total_ticks_left; /**< Acumulado absoluto de contagens no encoder esquerdo */
    int64_t total_ticks_right;/**< Acumulado absoluto de contagens no encoder direito */
    float dist_left_mm;       /**< Deslocamento incremental da roda esquerda em mm */
    float dist_right_mm;      /**< Deslocamento incremental da roda direita em mm */
    float vel_left_mm_s;      /**< Velocidade linear instantânea da roda esquerda em mm/s */
    float vel_right_mm_s;     /**< Velocidade linear instantânea da roda direita em mm/s */
    float dt_s;               /**< Intervalo real de amostragem em segundos (nominal 0,001 s) */
} msg_odom_raw_t;

/**
 * @brief Tópico `IMU_RAW` — Amostra da unidade inercial LSM6DS3 já rotacionada ao referencial do corpo.
 * @details Referencial do corpo: `+X` frente, `+Y` esquerda, `+Z` para cima (regra da mão direita).
 */
typedef struct {
    int64_t timestamp_us; /**< Carimbo temporal da aquisição I2C0 em microssegundos */
    float gyro_rad_s[3];  /**< Velocidade angular [gx, gy, gz] em rad/s (bias subtraído) */
    float accel_m_s2[3];  /**< Aceleração específica [ax, ay, az] em m/s² (compensada de rotação) */
    float temp_c;         /**< Temperatura interna do silício LSM6DS3 em °C */
    bool valid;           /**< `true` se a leitura via I2C0 teve sucesso e passou em sanity-check */
} msg_imu_raw_t;

/**
 * @brief Identificador dos três canais infravermelhos APDS-9960 instalados no robô.
 * @note Valores numéricos compatíveis com os índices `CALIB_IR_IDX_*` em `calib_types.h`.
 */
typedef enum {
    IR_CH_FRONT = 0, /**< Sensor frontal no barramento I2C0 (0x39) */
    IR_CH_LEFT  = 1, /**< Sensor lateral esquerdo no barramento I2C1 SDA_LEFT (0x39) */
    IR_CH_RIGHT = 2, /**< Sensor lateral direito no barramento I2C1 SDA_RIGHT (0x39) */
    IR_CH_COUNT = 3  /**< Total de canais IR */
} ir_channel_t;

/**
 * @brief Amostra individual calibrada de um canal APDS-9960.
 */
typedef struct {
    float dist_mm;        /**< Distância calibrada da face do sensor até o obstáculo/parede em mm */
    uint16_t raw_prox;    /**< Contagem bruta de proximidade (PDATA) antes da linearização */
    uint16_t raw_ambient; /**< Contagem bruta de luz ambiente (CDATA) usada para rejeição */
    int64_t timestamp_us; /**< Carimbo temporal específico desta amostra em microssegundos */
    bool wall_present;    /**< Indicação booleana rápida de parede dentro do limiar geométrico */
    bool valid;           /**< `true` se leitura I2C válida e dentro da faixa operacional */
} ir_sample_t;

/**
 * @brief Tópico `IR_DIST` — Estado agregado dos três canais infravermelhos.
 *
 * @details
 * Utiliza união anônima C11/C17 para permitir tanto acesso nominal (`msg.front`,
 * `msg.left`, `msg.right`) quanto acesso indexado (`msg.ch[IR_CH_FRONT]`).
 * Como `front` é atualizado pela task I2C0 e `left`/`right` pela task I2C1,
 * o barramento provê `topic_bus_pub_ir_front()` e `topic_bus_pub_ir_sides()` com
 * exclusão mútua por spinlock, eliminando sobrescrita concorrente entre barramentos.
 */
typedef struct {
    union {
        struct {
            ir_sample_t front; /**< Amostra mais recente do APDS-9960 frontal (I2C0) */
            ir_sample_t left;  /**< Amostra mais recente do APDS-9960 esquerdo (I2C1) */
            ir_sample_t right; /**< Amostra mais recente do APDS-9960 direito (I2C1) */
        };
        ir_sample_t ch[IR_CH_COUNT]; /**< Visão indexada por `ir_channel_t` */
    };
} msg_ir_dist_t;

/**
 * @brief Bits de saúde e disponibilidade instantânea de cada subsistema sensorial.
 * @details Permitem que o estimador de estado, controlador, mapeador e supervisor
 *          operem em **degradação graciosa** mesmo quando sensores ou paredes da
 *          pista estiverem ausentes, selecionando dinamicamente a melhor combinação
 *          disponível para construir a "verdade" de pose e navegação até a chegada.
 */
#define SENSOR_HEALTH_IMU       (1U << 0) /**< IMU LSM6DS3 online com amostras frescas */
#define SENSOR_HEALTH_ENC_L     (1U << 1) /**< Encoder esquerdo PCNT funcional */
#define SENSOR_HEALTH_ENC_R     (1U << 2) /**< Encoder direito PCNT funcional */
#define SENSOR_HEALTH_IR_FRONT  (1U << 3) /**< APDS-9960 frontal online com amostras válidas */
#define SENSOR_HEALTH_IR_LEFT   (1U << 4) /**< APDS-9960 esquerdo online com amostras válidas */
#define SENSOR_HEALTH_IR_RIGHT  (1U << 5) /**< APDS-9960 direito online com amostras válidas */
#define SENSOR_HEALTH_WALLS     (1U << 6) /**< Presença de paredes físicas detectada na pista */

/**
 * @brief Tópico `ROBOT_POSE` — Pose global fundida (IMU + Encoders + IR + Estrutura da Pista).
 * @details Convenção: `x_mm` cresce para Leste, `y_mm` cresce para Norte, `theta_rad = 0`
 *          aponta para `+X` (Leste) e `+pi/2` aponta para `+Y` (Norte).
 */
typedef struct {
    int64_t timestamp_us;         /**< Carimbo temporal da estimativa em microssegundos */
    float x_mm;                   /**< Coordenada global X do centro do eixo das rodas em mm */
    float y_mm;                   /**< Coordenada global Y do centro do eixo das rodas em mm */
    float theta_rad;              /**< Orientação global normalizada em `[-pi, +pi]` radianos */
    float v_mm_s;                 /**< Velocidade linear longitudinal estimada no corpo em mm/s */
    float omega_rad_s;            /**< Velocidade angular de guinada (yaw) estimada em rad/s */
    float a_lat_m_s2;             /**< Aceleração lateral estimada (`v * omega` / IMU) em m/s² */
    uint8_t cell_x;               /**< Índice X discreto da célula atual (`0..size-1`) */
    uint8_t cell_y;               /**< Índice Y discreto da célula atual (`0..size-1`) */
    maze_dir_t heading_dir;       /**< Direção cardeal mais alinhada com `theta_rad` */
    uint8_t sensor_health_mask;   /**< Máscara `SENSOR_HEALTH_*` dos sensores ativos na fusão */
    bool turn_gating_active;      /**< `true` durante pivô 90° ou janela pós-giro (bloqueia coleta IR/parede) */
    float vib_level;              /**< Nível normalizado de tremor/vibração mecânica `[0.0 .. 1.0]` */
    bool collision_detected;      /**< `true` quando impacto físico ou empurrão em parede é confirmado (IMU vs encoder) */
    bool bump_detected;           /**< `true` durante passagem por buraco/desnível vertical (protege referência angular) */
    bool zupt_active;             /**< `true` quando repouso físico está ativo via ZUPT oportunístico (`v=0, w=0`) */
} msg_robot_pose_t;

/**
 * @brief Tópico `MOTOR_TELEM` — Telemetria de atuação, estimação RLS e proteção de motores.
 */
typedef struct {
    int64_t timestamp_us;         /**< Carimbo temporal da malha de controle em microssegundos */
    float u_left;                 /**< Comando PWM normalizado aplicado ao motor esquerdo `[-1.0, +1.0]` */
    float u_right;                /**< Comando PWM normalizado aplicado ao motor direito `[-1.0, +1.0]` */
    float rls_kv_left;            /**< Ganho/constante de velocidade estimado por RLS para o motor esquerdo */
    float rls_kv_right;           /**< Ganho/constante de velocidade estimado por RLS para o motor direito */
    bool slip_detected;           /**< `true` quando há divergência significativa entre odometria e IMU */
    bool collision_detected;      /**< `true` quando a malha travou por colisão física confirmada */
    bool stall_detected;          /**< `true` quando há esforço elevado sustentado sem movimento das rodas */
    bool turn_gating_active;      /**< `true` enquanto executa pivô 90° ou janela de acomodação pós-giro */
    uint32_t seg_seq_done;        /**< `seq_id` do último `motion_segment_t` finalizado completamente */
    uint32_t seg_active;          /**< `seq_id` do segmento em execução no momento (`0` se ocioso) */
    float battery_v;              /**< Tensão medida/estimada da bateria em Volts */
} msg_motor_telem_t;

/**
 * @brief Tópico `SYSTEM_STATE` — Estado global da máquina de estados, configuração de arena e falhas.
 */
typedef struct {
    int64_t timestamp_us;          /**< Carimbo temporal da última transição/atualização (us) */
    robot_sys_state_t state;       /**< Estado operacional atual do firmware */
    uint8_t grid_size;             /**< Dimensão configurada da arena (`6`, `8` ou `16`) */
    maze_goal_mode_t goal_mode;    /**< Modo de objetivo selecionado (centro ou canto oposto) */
    motion_profile_mode_t profile; /**< Perfil cinemático ativo (`EXPLORE`, `FAST_RUN`, `CALIB`) */
    uint32_t countdown_ms;         /**< Tempo restante da contagem regressiva antes da largada (ms) */
    uint32_t explore_elapsed_ms;   /**< Tempo decorrido da tentativa atual para controle de budget (ms) */
    bool calib_ok;                 /**< `true` se calibração válida foi carregada da NVS ou concluída */
    uint32_t fault_code;           /**< Código/máscara de falha quando `state == STATE_FAULT` (`0` = OK) */
    uint8_t sensor_health_mask;    /**< Saúde instantânea dos sensores/paredes (`SENSOR_HEALTH_*`) */
} msg_system_state_t;

/**
 * @brief Tópico ultraleve `CELL_TRUTH` — Verdade estrutural da célula atual para fusão 1 kHz.
 * @details Trafegado por spinlock (cópia atômica em < 1 us, zero mutex) entre `task_mapper`
 *          e `task_state_est`, fornecendo ao EKF o início/fim real do bloco, o vão livre
 *          entre paredes (margem ±5 mm), paredes confirmadas e passagens/conexões vizinhas.
 */
typedef struct {
    int64_t timestamp_us;         /**< Instante de geração da verdade local (us) */
    uint8_t grid_size;            /**< Dimensão ativa da arena (`2..16`) */
    uint8_t cell_x;               /**< Índice X da célula de referência */
    uint8_t cell_y;               /**< Índice Y da célula de referência */
    uint8_t walls_mask;           /**< Paredes confirmadas na célula atual (`WALL_N/E/S/W`) */
    uint8_t known_mask;           /**< Arestas conhecidas na célula atual (`WALL_N/E/S/W`) */
    uint8_t nbr_walls_mask[4];    /**< Paredes das 4 células vizinhas `[N, E, S, W]` */
    uint8_t nbr_known_mask[4];    /**< Arestas conhecidas das 4 células vizinhas `[N, E, S, W]` */
    float center_x_mm;            /**< Centro X real calibrado do bloco atual (mm) */
    float center_y_mm;            /**< Centro Y real calibrado do bloco atual (mm) */
    float width_x_mm;             /**< Largura real medida do bloco ao longo de X (mm) */
    float length_y_mm;            /**< Comprimento real medida do bloco ao longo de Y (mm) */
    float free_gap_x_mm;          /**< Distância útil entre paredes no eixo X (mm) */
    float free_gap_y_mm;          /**< Distância útil entre paredes no eixo Y (mm) */
    bool has_any_walls;           /**< `false` quando o robô opera em área aberta sem paredes */
} msg_cell_truth_t;

/**
 * @brief Tópico `HMI_EVENT` — Eventos discretos de interação do operador (FIFO 16).
 */
typedef struct {
    int64_t timestamp_us;  /**< Instante de detecção do evento em microssegundos */
    hmi_event_type_t type; /**< Tipo do evento (`CLICK_1..4`, `LONG_PRESS`, `WAVE_START`) */
    uint8_t click_count;   /**< Quantidade de cliques na janela (`1..4`) ou `0` nos demais eventos */
    uint32_t hold_ms;      /**< Duração do pressionamento para eventos `LONG_PRESS` (ms) */
} msg_hmi_event_t;

/**
 * @brief Tópico `CELL_EVENT` — Evento de amostragem/transição de célula para o mapeador (FIFO 16).
 * @details Emitido pelo estimador/controle quando o robô atinge o ponto ótimo de leitura
 *          ou cruza a fronteira de uma célula, carregando o snapshot coerente de pose + IR.
 */
typedef struct {
    int64_t timestamp_us; /**< Instante da captura coerente em microssegundos */
    uint8_t cell_x;       /**< Coordenada X da célula observada */
    uint8_t cell_y;       /**< Coordenada Y da célula observada */
    maze_dir_t entry_dir; /**< Direção cardeal de deslocamento/orientação na célula */
    float dist_front_mm;  /**< Leitura IR frontal calibrada no momento do evento (mm) */
    float dist_left_mm;   /**< Leitura IR esquerda calibrada no momento do evento (mm) */
    float dist_right_mm;  /**< Leitura IR direita calibrada no momento do evento (mm) */
    bool front_valid;     /**< Validade da leitura IR frontal */
    bool left_valid;      /**< Validade da leitura IR esquerda */
    bool right_valid;     /**< Validade da leitura IR direita */
    float pose_x_mm;      /**< Posição X estimada do robô no instante da amostra (mm) */
    float pose_y_mm;      /**< Posição Y estimada do robô no instante da amostra (mm) */
    float pose_theta_rad; /**< Orientação estimada do robô no instante da amostra (rad) */
    bool at_cell_center;  /**< `true` se o robô estava alinhado ao centro nominal da célula */
} msg_cell_event_t;

/**
 * @brief Tópico `NAV_STATUS` — Estado de convergência e métricas temporais do planejador.
 */
typedef struct {
    int64_t timestamp_us; /**< Carimbo temporal da última atualização do Flood Fill (us) */
    uint32_t t_known_ms;  /**< Tempo estimado de corrida considerando apenas arestas conhecidas (ms) */
    uint32_t t_opt_ms;    /**< Tempo estimado otimista considerando não-exploradas abertas (ms) */
    bool fast_run_ready;  /**< `true` quando a rota conhecida convergiu para o ótimo global */
    bool goal_confirmed;  /**< `true` após confirmação física da chegada na zona objetivo */
    uint16_t path_len;    /**< Comprimento em células da rota planejada atual */
} msg_nav_status_t;

/**
 * @brief Tópico `MAZE_SUMMARY` — Resumo compacto do mapa central para telemetria e IHM.
 * @details Evita que tarefas como `console_viz` ou `hmi` tenham que travar o mutex
 *          do mapa completo (~15 KB) apenas para checar contadores ou flags gerais.
 */
typedef struct {
    int64_t timestamp_us;         /**< Carimbo temporal de geração do resumo (us) */
    uint8_t size;                 /**< Dimensão ativa do labirinto (`6`, `8` ou `16`) */
    maze_goal_mode_t goal_mode;   /**< Modo do objetivo configurado */
    maze_handedness_t handedness; /**< Lateralidade inferida */
    bool goal_confirmed;          /**< `true` se o objetivo já foi confirmado */
    bool fast_run_ready;          /**< `true` se o mapa convergiu para Fast Run */
    uint16_t visited_cells;       /**< Total de células visitadas (`visited_count > 0`) */
    uint32_t update_seq;          /**< Sequência monotônica incrementada a cada escrita no mapa */
} msg_maze_summary_t;

#ifdef __cplusplus
}
#endif
