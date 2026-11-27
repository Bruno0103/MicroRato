/**
 * @file motion_types.h
 * @brief Contratos de dados de segmentos de trajetória, perfis dinâmicos,
 *        estados globais do sistema e eventos de IHM para o robô MicroRato.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Modo de perfil cinemático/dinâmico ativo no gerador de trajetórias.
 */
typedef enum {
    PROFILE_EXPLORE  = 0, /**< Perfil conservador para mapeamento seguro */
    PROFILE_FAST_RUN = 1, /**< Perfil agressivo de corrida com curvas contínuas */
    PROFILE_CALIB    = 2  /**< Perfil lento e controlado para rotinas de calibração */
} motion_profile_mode_t;

/**
 * @brief Primitivas geométricas de movimento executadas pelo controlador de motores.
 */
typedef enum {
    SEG_STRAIGHT      = 0, /**< Reta ortogonal ao longo dos eixos do labirinto */
    SEG_ARC_90        = 1, /**< Curva suave contínua de 90° (com transição em clotoide) */
    SEG_ARC_180       = 2, /**< Curva em U contínua de 180° */
    SEG_DIAG_45       = 3, /**< Transição ou trecho diagonal de 45° */
    SEG_DIAG_135      = 4, /**< Transição diagonal fechada de 135° */
    SEG_PIVOT         = 5, /**< Giro estacionário no próprio eixo (velocidade linear nula) */
    SEG_STOP_GOAL     = 6, /**< Desaceleração terminal e parada dentro da zona de chegada */
    SEG_RECOVERY_BACK = 7  /**< Manobra controlada de recuo para recuperação após colisão/stall */
} motion_seg_type_t;

/**
 * @brief Segmento atômico de trajetória enfileirado em `TRAJECTORY_CMD`.
 *
 * @details
 * Descreve completamente a geometria e o perfil trapezoidal/S-curve de velocidade
 * entre dois pontos no referencial global do labirinto, permitindo concatenação
 * sem paradas intermediárias (`stop_at_end == false`) ou paradas exatas.
 */
typedef struct {
    motion_seg_type_t type;   /**< Tipo da primitiva de movimento */
    uint32_t seq_id;          /**< Identificador sequencial monotônico (rastreio de conclusão) */
    float start_x_mm;         /**< Coordenada X inicial esperada em mm */
    float start_y_mm;         /**< Coordenada Y inicial esperada em mm */
    float end_x_mm;           /**< Coordenada X final desejada em mm */
    float end_y_mm;           /**< Coordenada Y final desejada em mm */
    float length_mm;          /**< Comprimento total do arco ou reta em mm */
    float radius_mm;          /**< Raio mínimo do arco em mm (0 para retas/pivôs) */
    float clothoid_mm;        /**< Comprimento da espiral de Euler (clotoide) na entrada/saída em mm */
    float v_entry_mm_s;       /**< Velocidade linear de entrada no segmento em mm/s */
    float v_max_mm_s;         /**< Velocidade linear de cruzeiro máxima permitida em mm/s */
    float v_exit_mm_s;        /**< Velocidade linear alvo ao término do segmento em mm/s */
    float a_acc_mm_s2;        /**< Limite de aceleração longitudinal em mm/s² */
    float a_dec_mm_s2;        /**< Limite de desaceleração longitudinal em mm/s² */
    float target_heading_rad; /**< Orientação final desejada em radianos (`0 = +X`, `+pi/2 = +Y`) */
    bool use_walls;           /**< `true` habilita correção lateral/frontal via sensores IR */
    bool stop_at_end;         /**< `true` exige convergência a velocidade zero no término */
} motion_segment_t;

/**
 * @brief Máquina de estados principal do firmware MicroRato.
 */
typedef enum {
    STATE_IDLE           = 0, /**< Repouso seguro (motores em sleep), aguardando comandos IHM */
    STATE_CALIBRATING    = 1, /**< Executando rotina de calibração IMU/IR/odometria */
    STATE_ARMED_EXPLORE  = 2, /**< Armado para exploração; aguarda gesto frontal ou confirmação */
    STATE_COUNTDOWN      = 3, /**< Contagem regressiva visual (2 s) antes de acionar motores */
    STATE_EXPLORING      = 4, /**< Navegação exploratória e mapeamento Bayesiano em andamento */
    STATE_RETURNING_HOME = 5, /**< Retornando à célula inicial `(0, 0)` após confirmar objetivo */
    STATE_READY_FAST_RUN = 6, /**< Em `(0, 0)` com rota ótima consolidada, pronto para corrida rápida */
    STATE_FAST_RUNNING   = 7, /**< Executando corrida de velocidade (`PROFILE_FAST_RUN`) */
    STATE_GOAL_STOPPED   = 8, /**< Parada final registrada na zona objetivo */
    STATE_FAULT          = 9  /**< Modo de falha/proteção (motores desabilitados imediatamente) */
} robot_sys_state_t;

/**
 * @brief Eventos emitidos pela IHM (botão Key1 e detecção de gesto de largada).
 */
typedef enum {
    HMI_EVT_CLICK_1    = 1, /**< 1 clique curto em Key1 */
    HMI_EVT_CLICK_2    = 2, /**< 2 cliques curtos dentro da janela de multiclique */
    HMI_EVT_CLICK_3    = 3, /**< 3 cliques curtos dentro da janela de multiclique */
    HMI_EVT_CLICK_4    = 4, /**< 4 cliques curtos dentro da janela de multiclique */
    HMI_EVT_LONG_PRESS = 5, /**< Pressão contínua >= `HMI_LONG_PRESS_MS` (1000 ms) */
    HMI_EVT_WAVE_START = 6  /**< Aceno de mão detectado no APDS9960 frontal para largada sem toque */
} hmi_event_type_t;

#ifdef __cplusplus
}
#endif
