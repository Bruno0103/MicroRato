/**
 * @file console_viz.c
 * @brief Implementação do renderizador ANSI VT100 de labirinto e telemetria.
 *
 * @details
 * Estratégia de zero-flicker e baixo uso de RAM/CPU:
 * 1. Toda a memória de quadro (`s_viz_buf`, exatamente 8192 bytes), lookup da rota
 *    destacada (`s_highlight_grid`, 256 bytes) e stack/TCB da tarefa reside em
 *    seção BSS estática (zero alocação dinâmica em runtime).
 * 2. O mutex de leitura do mapa central (`topic_bus_maze_acquire_read`) é mantido
 *    apenas durante a montagem da matriz em memória (~centenas de microssegundos)
 *    e liberado imediatamente ANTES da chamada única `fwrite()` na `stdout`.
 * 3. Rastreamento de estilo ANSI ativo (`viz_style_t`): só emite sequências SGR
 *    quando a cor ou fundo realmente muda entre elementos adjacentes, permitindo
 *    que até o pior caso de grade 16x16 colorida caiba com folga nos 8 KB do
 *    buffer estático.
 */

#include "console_viz.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "maze_types.h"
#include "motion_types.h"
#include "robot_params.h"
#include "topic_bus.h"
#include "topic_types.h"

static const char *TAG = "mm_console_viz";

/* ============================================================================
 * Constantes de Alocação Estática e Parâmetros de Renderização
 * ========================================================================== */

/** @brief Buffer único de quadro VT100 em BSS (exatos 8 KB — nunca na stack). */
#define VIZ_FRAME_BUF_SIZE          8192U

/** @brief Configuração da tarefa FreeRTOS no Core 0 (baixa prioridade).
 *  @note No port ESP-IDF do FreeRTOS, `StackType_t` é `uint8_t`, portanto
 *        `ulStackDepth` em `xTaskCreateStaticPinnedToCore()` é expresso em BYTES. */
#define VIZ_TASK_STACK_BYTES        4096U
#define VIZ_TASK_PRIO               2U
#define VIZ_TASK_CORE               0
#define VIZ_IDLE_REFRESH_MS         500U  /* Refresh periódico mesmo sem eventos ativos */

/** @brief Máscara de tópicos observados por `task_console_viz` no barramento. */
#define VIZ_OBSERVED_TOPIC_MASK     (TOPIC_BIT_ROBOT_POSE |   \
                                     TOPIC_BIT_MOTOR_TELEM |  \
                                     TOPIC_BIT_SYSTEM_STATE | \
                                     TOPIC_BIT_NAV_STATUS |   \
                                     TOPIC_BIT_MAZE_SUMMARY | \
                                     TOPIC_BIT_MAZE_MAP)

/** @brief Bits privados de notificação interna da tarefa (acima dos `TOPIC_BIT_*`). */
#define VIZ_NOTIFY_FORCE_REFRESH    (1UL << 30)

/** @brief Fator de conversão rad -> graus para exibição no cabeçalho. */
#define RAD_TO_DEG_F                57.2957795f

/* ============================================================================
 * Estilos ANSI VT100 Compactos com Rastreamento de Estado
 * ========================================================================== */

/**
 * @brief Paleta semântica utilizada na renderização do cabeçalho, grade e legenda.
 * @note Estilos com fundo colorido (ex.: `[G]`) precisam que a próxima mudança
 *       emita um reset explícito `\033[0;...m` para não vazar a cor de fundo.
 */
typedef enum {
    VIZ_STYLE_DEFAULT = 0,     /**< Cor e fundo padrão do terminal (\033[0m) */
    VIZ_STYLE_HEADER_TITLE,    /**< Ciano brilhante negrito */
    VIZ_STYLE_DIM_TEXT,        /**< Cinza escuro para rótulos e separadores */
    VIZ_STYLE_INFO_CYAN,       /**< Ciano claro */
    VIZ_STYLE_INFO_MAGENTA,    /**< Magenta claro */
    VIZ_STYLE_INFO_YELLOW,     /**< Amarelo brilhante */
    VIZ_STYLE_INFO_GREEN,      /**< Verde brilhante */
    VIZ_STYLE_INFO_RED,        /**< Vermelho brilhante (falha/stall) */
    VIZ_STYLE_WALL_CONFIRMED,  /**< Parede confirmada: branco brilhante (\033[97m) */
    VIZ_STYLE_WALL_UNKNOWN,    /**< Parede desconhecida: cinza (\033[90m) */
    VIZ_STYLE_CELL_ROBOT,      /**< Robô atual: amarelo brilhante (\033[1;93m) */
    VIZ_STYLE_CELL_GOAL_CTR,   /**< Meta CENTRO: texto preto em fundo ciano */
    VIZ_STYLE_CELL_GOAL_CRN,   /**< Meta QUINA OPOSTA: texto branco em fundo magenta */
    VIZ_STYLE_CELL_GOAL_AUTO,  /**< Meta AUTO 2x2: texto preto em fundo amarelo/âmbar */
    VIZ_STYLE_CELL_START,      /**< Início 'S': azul brilhante (\033[1;94m) */
    VIZ_STYLE_CELL_PATH,       /**< Rota ótima '*': verde brilhante (\033[1;92m) */
    VIZ_STYLE_CELL_ANOMALY,    /**< Desvio dimensional '!': laranja 256-cores (\033[38;5;208m) */
    VIZ_STYLE_CELL_VISITED,    /**< Célula visitada '.': verde escuro (\033[32m) */
    VIZ_STYLE_CELL_UNKNOWN     /**< Célula desconhecida '?': cinza (\033[90m) */
} viz_style_t;

/** @brief Estrutura auxiliar de escrita sequencial segura no buffer BSS. */
typedef struct {
    char *buf;
    size_t cap;
    size_t len;
    viz_style_t cur_style;
    bool has_bg;
    bool bold_active;
} viz_writer_t;

/* ============================================================================
 * Estado Estático em BSS (Zero Alocação Dinâmica)
 * ========================================================================== */

/** @brief Buffer principal de 8 KB onde todo o quadro ANSI é montado antes do fwrite().
 *  @note Alocado em PSRAM (`.ext_ram.bss` via `EXT_RAM_BSS_ATTR`) por ser acessado apenas
 *        pela tarefa de baixa prioridade no Core 0 (fora de ISR/DMA), economizando 8 KB de DRAM. */
EXT_RAM_BSS_ATTR static char s_viz_buf[VIZ_FRAME_BUF_SIZE];

/** @brief Cache booleano O(1) das células pertencentes à rota ótima destacada. */
static uint8_t s_highlight_grid[MAZE_MAX_SIZE][MAZE_MAX_SIZE];
static bool s_highlight_active = false;
static SemaphoreHandle_t s_highlight_mutex = NULL;
static StaticSemaphore_t s_highlight_mutex_buf;

/** @brief Recursos estáticos da tarefa FreeRTOS `task_console_viz`. */
static TaskHandle_t s_viz_task_handle = NULL;
static StaticTask_t s_viz_task_tcb;
static StackType_t s_viz_task_stack[VIZ_TASK_STACK_BYTES];

/** @brief Controle de ciclo de vida e detecção de troca de modo/tamanho de tela. */
static volatile bool s_initialized = false;
static volatile bool s_viz_enabled = true;
static bool s_has_rendered = false;
static uint8_t s_prev_grid_size = 0U;
static maze_goal_mode_t s_prev_goal_mode = GOAL_MODE_CENTER;

/* ============================================================================
 * Helpers de Escrita Segura e Estilo ANSI
 * ========================================================================== */

/**
 * @brief Inicializa o escritor sequencial sobre o buffer estático `s_viz_buf`.
 */
static void prv_writer_init(viz_writer_t *w, char *buf, size_t cap)
{
    w->buf = buf;
    w->cap = cap;
    w->len = 0U;
    w->cur_style = VIZ_STYLE_DEFAULT;
    w->has_bg = false;
    w->bold_active = false;
}

/**
 * @brief Anexa uma string bruta ao buffer sem ultrapassar sua capacidade máxima.
 */
static void prv_append_raw(viz_writer_t *w, const char *str, size_t str_len)
{
    if ((w->buf == NULL) || (str == NULL) || (w->len >= w->cap)) {
        return;
    }

    size_t avail = w->cap - w->len;
    size_t to_copy = (str_len < avail) ? str_len : avail;
    if (to_copy > 0U) {
        memcpy(&w->buf[w->len], str, to_copy);
        w->len += to_copy;
    }
}

/**
 * @brief Anexa uma string literal terminada em NUL.
 */
static inline void prv_append_cstr(viz_writer_t *w, const char *s)
{
    prv_append_raw(w, s, strlen(s));
}

/**
 * @brief Anexa texto formatado (`vsnprintf`) diretamente ao buffer BSS.
 */
static void prv_append_fmt(viz_writer_t *w, const char *fmt, ...)
{
    if ((w->buf == NULL) || (w->len >= w->cap)) {
        return;
    }

    size_t avail = w->cap - w->len;
    va_list ap;
    va_start(ap, fmt);
    int written = vsnprintf(&w->buf[w->len], avail, fmt, ap);
    va_end(ap);

    if (written > 0) {
        size_t adv = (size_t)written;
        if (adv >= avail) {
            /* vsnprintf truncou no último byte reservado ao '\0' */
            w->len = w->cap;
        } else {
            w->len += adv;
        }
    }
}

/**
 * @brief Retorna a sequência SGR ANSI correspondente a um estilo semântico.
 * @param style      Estilo alvo.
 * @param need_reset `true` quando é necessário resetar atributos anteriores (ex.: fundo/negrito).
 * @param out_has_bg Recebe `true` se o estilo alvo ativa cor de fundo.
 * @param out_bold   Recebe `true` se o estilo alvo ativa negrito (`1;`).
 */
static const char *prv_style_seq(viz_style_t style,
                                 bool need_reset,
                                 bool *out_has_bg,
                                 bool *out_bold)
{
    *out_has_bg = false;
    *out_bold = false;

    switch (style) {
    case VIZ_STYLE_HEADER_TITLE:
        *out_bold = true;
        return need_reset ? "\033[0;1;96m" : "\033[1;96m";
    case VIZ_STYLE_DIM_TEXT:
        return need_reset ? "\033[0;37m" : "\033[37m";
    case VIZ_STYLE_INFO_CYAN:
        return need_reset ? "\033[0;96m" : "\033[96m";
    case VIZ_STYLE_INFO_MAGENTA:
        return need_reset ? "\033[0;95m" : "\033[95m";
    case VIZ_STYLE_INFO_YELLOW:
        *out_bold = true;
        return need_reset ? "\033[0;1;93m" : "\033[1;93m";
    case VIZ_STYLE_INFO_GREEN:
        *out_bold = true;
        return need_reset ? "\033[0;1;92m" : "\033[1;92m";
    case VIZ_STYLE_INFO_RED:
        *out_bold = true;
        return need_reset ? "\033[0;1;91m" : "\033[1;91m";
    case VIZ_STYLE_WALL_CONFIRMED:
        return need_reset ? "\033[0;97m" : "\033[97m";
    case VIZ_STYLE_WALL_UNKNOWN:
        return need_reset ? "\033[0;90m" : "\033[90m";
    case VIZ_STYLE_CELL_ROBOT:
        *out_bold = true;
        return need_reset ? "\033[0;1;93m" : "\033[1;93m";
    case VIZ_STYLE_CELL_GOAL_CTR:
        *out_has_bg = true;
        *out_bold = true;
        return "\033[0;1;46;30m";
    case VIZ_STYLE_CELL_GOAL_CRN:
        *out_has_bg = true;
        *out_bold = true;
        return "\033[0;1;45;97m";
    case VIZ_STYLE_CELL_GOAL_AUTO:
        *out_has_bg = true;
        *out_bold = true;
        return "\033[0;1;43;30m";
    case VIZ_STYLE_CELL_START:
        *out_bold = true;
        return need_reset ? "\033[0;1;94m" : "\033[1;94m";
    case VIZ_STYLE_CELL_PATH:
        *out_bold = true;
        return need_reset ? "\033[0;1;92m" : "\033[1;92m";
    case VIZ_STYLE_CELL_ANOMALY:
        return need_reset ? "\033[0;38;5;208m" : "\033[38;5;208m";
    case VIZ_STYLE_CELL_VISITED:
        return need_reset ? "\033[0;32m" : "\033[32m";
    case VIZ_STYLE_CELL_UNKNOWN:
        return need_reset ? "\033[0;90m" : "\033[90m";
    case VIZ_STYLE_DEFAULT:
    default:
        return "\033[0m";
    }
}

/**
 * @brief Troca o estilo ANSI apenas se for diferente do estilo ativo no escritor.
 */
static void prv_set_style(viz_writer_t *w, viz_style_t next_style)
{
    /* Otimização: se a sequência emitida for idêntica (ex.: WALL_UNKNOWN e CELL_UNKNOWN
     * usam ambos \033[90m sem negrito nem fundo), evita emitir escape redundante. */
    if (w->cur_style == next_style) {
        return;
    }

    if ((w->cur_style == VIZ_STYLE_WALL_UNKNOWN && next_style == VIZ_STYLE_CELL_UNKNOWN) ||
        (w->cur_style == VIZ_STYLE_CELL_UNKNOWN && next_style == VIZ_STYLE_WALL_UNKNOWN)) {
        w->cur_style = next_style;
        return;
    }

    if (next_style == VIZ_STYLE_DEFAULT) {
        prv_append_cstr(w, "\033[0m");
        w->cur_style = VIZ_STYLE_DEFAULT;
        w->has_bg = false;
        w->bold_active = false;
        return;
    }

    const bool need_reset = (w->has_bg || w->bold_active);
    bool next_has_bg = false;
    bool next_bold = false;
    const char *seq = prv_style_seq(next_style, need_reset, &next_has_bg, &next_bold);
    prv_append_cstr(w, seq);
    w->cur_style = next_style;
    w->has_bg = next_has_bg;
    w->bold_active = next_bold;
}

/**
 * @brief Emite um trecho curto aplicando o estilo desejado via rastreamento de estado.
 */
static void prv_emit_styled(viz_writer_t *w, viz_style_t style, const char *text)
{
    prv_set_style(w, style);
    prv_append_cstr(w, text);
}

/**
 * @brief Finaliza a linha atual limpando restos à direita (`\033[K`) com estilo limpo.
 */
static void prv_end_line(viz_writer_t *w)
{
    prv_set_style(w, VIZ_STYLE_DEFAULT);
    prv_append_cstr(w, "\033[K\n");
}

/* ============================================================================
 * Conversores de Enums para Strings Legíveis do Cabeçalho
 * ========================================================================== */

static const char *prv_state_name(robot_sys_state_t st)
{
    switch (st) {
    case STATE_IDLE:           return "IDLE";
    case STATE_CALIBRATING:    return "CALIBRATING";
    case STATE_ARMED_EXPLORE:  return "ARMED_EXPLORE";
    case STATE_COUNTDOWN:      return "COUNTDOWN";
    case STATE_EXPLORING:      return "EXPLORING";
    case STATE_RETURNING_HOME: return "RETURNING_HOME";
    case STATE_READY_FAST_RUN: return "READY_FAST_RUN";
    case STATE_FAST_RUNNING:   return "FAST_RUNNING";
    case STATE_GOAL_STOPPED:   return "GOAL_STOPPED";
    case STATE_FAULT:          return "FAULT";
    default:                   return "UNKNOWN";
    }
}

static viz_style_t prv_state_style(robot_sys_state_t st)
{
    switch (st) {
    case STATE_FAULT:          return VIZ_STYLE_INFO_RED;
    case STATE_CALIBRATING:
    case STATE_COUNTDOWN:      return VIZ_STYLE_INFO_YELLOW;
    case STATE_EXPLORING:
    case STATE_RETURNING_HOME: return VIZ_STYLE_INFO_CYAN;
    case STATE_READY_FAST_RUN:
    case STATE_FAST_RUNNING:
    case STATE_GOAL_STOPPED:   return VIZ_STYLE_INFO_GREEN;
    case STATE_ARMED_EXPLORE:  return VIZ_STYLE_INFO_MAGENTA;
    case STATE_IDLE:
    default:                   return VIZ_STYLE_WALL_CONFIRMED;
    }
}

static char prv_handedness_char(maze_handedness_t h)
{
    switch (h) {
    case HANDEDNESS_RIGHT: return 'R';
    case HANDEDNESS_LEFT:  return 'L';
    case HANDEDNESS_UNKNOWN:
    default:               return '?';
    }
}

static const char *prv_robot_glyph(maze_dir_t dir)
{
    switch (dir) {
    case DIR_NORTH: return " ^ ";
    case DIR_EAST:  return " > ";
    case DIR_SOUTH: return " v ";
    case DIR_WEST:
    default:        return " < ";
    }
}

/* ============================================================================
 * Consulta Topológica Simétrica de Paredes e Semântica de Células
 * ========================================================================== */

/**
 * @brief Estado consolidado de uma aresta do labirinto para renderização.
 */
typedef enum {
    EDGE_UNKNOWN = 0, /**< Aresta ainda não observada com confiança por nenhum lado */
    EDGE_OPEN    = 1, /**< Passagem aberta confirmada */
    EDGE_WALL    = 2  /**< Parede física confirmada */
} viz_edge_state_t;

/**
 * @brief Consulta uma aresta da célula `(x, y)` combinando simetricamente a célula vizinha.
 * @details Se a célula `(x, y)` ainda não marcou a aresta como conhecida, verifica
 *          a aresta oposta da vizinha correspondente para manter consistência visual.
 */
static viz_edge_state_t prv_query_edge(const maze_map_t *map, uint8_t x, uint8_t y, maze_dir_t dir)
{
    const uint8_t bit = (uint8_t)(1U << (uint8_t)dir);
    const maze_cell_t *cell = &map->grid[x][y];
    bool known = ((cell->known_mask & bit) != 0U);
    bool wall  = ((cell->walls_mask & bit) != 0U);

    int nx = (int)x;
    int ny = (int)y;
    maze_dir_t opp = DIR_NORTH;

    switch (dir) {
    case DIR_NORTH: ny += 1; opp = DIR_SOUTH; break;
    case DIR_EAST:  nx += 1; opp = DIR_WEST;  break;
    case DIR_SOUTH: ny -= 1; opp = DIR_NORTH; break;
    case DIR_WEST:  nx -= 1; opp = DIR_EAST;  break;
    default: break;
    }

    if ((nx >= 0) && (nx < (int)map->size) && (ny >= 0) && (ny < (int)map->size)) {
        const uint8_t opp_bit = (uint8_t)(1U << (uint8_t)opp);
        const maze_cell_t *nbr = &map->grid[nx][ny];
        if ((nbr->known_mask & opp_bit) != 0U) {
            if (!known) {
                known = true;
                wall = ((nbr->walls_mask & opp_bit) != 0U);
            } else {
                /* Se ambos conhecem, prioriza presença de parede se algum marcou */
                wall = wall || ((nbr->walls_mask & opp_bit) != 0U);
            }
        }
    }

    if (!known) {
        return EDGE_UNKNOWN;
    }
    return wall ? EDGE_WALL : EDGE_OPEN;
}

/**
 * @brief Verifica se a célula `(x, y)` pertence à zona de meta selecionada.
 */
static bool prv_is_goal_cell(const maze_map_t *map, uint8_t x, uint8_t y)
{
    if ((map->grid[x][y].flags & CELL_FLAG_GOAL) != 0U) {
        return true;
    }

    const uint8_t count = (map->goal_count <= 4U) ? map->goal_count : 4U;
    for (uint8_t i = 0U; i < count; i++) {
        if ((map->goal_cells[i][0] == x) && (map->goal_cells[i][1] == y)) {
            return true;
        }
    }
    return false;
}

/**
 * @brief Verifica sob snapshot rápido se `(x, y)` está na rota ótima em destaque.
 */
static bool prv_is_path_cell(const uint8_t highlight_copy[MAZE_MAX_SIZE][MAZE_MAX_SIZE],
                             bool highlight_active,
                             uint8_t x,
                             uint8_t y)
{
    if (!highlight_active || (x >= MAZE_MAX_SIZE) || (y >= MAZE_MAX_SIZE)) {
        return false;
    }
    return (highlight_copy[x][y] != 0U);
}

/* ============================================================================
 * Renderização do Cabeçalho, Grade e Legenda
 * ========================================================================== */

/**
 * @brief Renderiza o cabeçalho colorido com configuração, métricas e flags de proteção.
 */
static void prv_render_header(viz_writer_t *w,
                              bool has_sys, const msg_system_state_t *sys,
                              bool has_sum, const msg_maze_summary_t *sum,
                              bool has_pose, const msg_robot_pose_t *pose,
                              bool has_nav, const msg_nav_status_t *nav,
                              bool has_mot, const msg_motor_telem_t *mot,
                              uint8_t active_size,
                              maze_goal_mode_t active_goal,
                              maze_handedness_t active_hand)
{
    const robot_sys_state_t fsm_state = has_sys ? sys->state : STATE_IDLE;
    const bool calib_ok = has_sys ? sys->calib_ok : false;
    const bool fast_ready = has_nav ? nav->fast_run_ready : (has_sum ? sum->fast_run_ready : false);
    const bool goal_conf = has_nav ? nav->goal_confirmed : (has_sum ? sum->goal_confirmed : false);

    /* Linha 1: Identificação, tamanho da grade, modo de meta, quiralidade e FSM */
    prv_emit_styled(w, VIZ_STYLE_HEADER_TITLE, "MICROMOUSE X-TUR");
    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, " | Grade:");
    prv_set_style(w, (active_size >= 16U) ? VIZ_STYLE_INFO_MAGENTA : VIZ_STYLE_INFO_CYAN);
    prv_append_fmt(w, "%ux%u", (unsigned)active_size, (unsigned)active_size);

    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, " | Meta:");
    switch (active_goal) {
    case GOAL_MODE_OPPOSITE_CORNER:
        prv_emit_styled(w, VIZ_STYLE_INFO_MAGENTA, "QUINA OPOSTA");
        break;
    case GOAL_MODE_AUTO_2X2:
        prv_emit_styled(w, VIZ_STYLE_INFO_YELLOW, "AUTO (2x2)");
        break;
    case GOAL_MODE_CENTER:
    default:
        prv_emit_styled(w, VIZ_STYLE_INFO_CYAN, "CENTRO (2x2)");
        break;
    }

    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, " | Quir:");
    prv_set_style(w, VIZ_STYLE_INFO_YELLOW);
    prv_append_fmt(w, "%c", prv_handedness_char(active_hand));

    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, " | FSM:");
    prv_emit_styled(w, prv_state_style(fsm_state), prv_state_name(fsm_state));
    if (has_sys && (fsm_state == STATE_COUNTDOWN)) {
        prv_set_style(w, VIZ_STYLE_INFO_YELLOW);
        prv_append_fmt(w, "(%.1fs)", (double)sys->countdown_ms / 1000.0);
    } else if (has_sys && (fsm_state == STATE_FAULT)) {
        prv_set_style(w, VIZ_STYLE_INFO_RED);
        prv_append_fmt(w, "(0x%lX)", (unsigned long)sys->fault_code);
    }
    prv_end_line(w);

    /* Linha 2: Tempos T_known vs T_opt, pose instantânea e células visitadas */
    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, "T_known:");
    prv_set_style(w, VIZ_STYLE_INFO_GREEN);
    if (has_nav && (nav->t_known_ms < UINT32_MAX) && (nav->path_len > 0U)) {
        prv_append_fmt(w, "%5.2fs", (double)nav->t_known_ms / 1000.0);
    } else {
        prv_append_cstr(w, " --.--s");
    }

    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, " vs T_opt:");
    prv_set_style(w, VIZ_STYLE_INFO_CYAN);
    if (has_nav && (nav->t_opt_ms < UINT32_MAX) && (nav->path_len > 0U)) {
        prv_append_fmt(w, "%5.2fs", (double)nav->t_opt_ms / 1000.0);
    } else {
        prv_append_cstr(w, " --.--s");
    }

    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, " | Pose:");
    prv_set_style(w, VIZ_STYLE_WALL_CONFIRMED);
    if (has_pose) {
        const float deg = pose->theta_rad * RAD_TO_DEG_F;
        prv_append_fmt(w, "(%4.0f,%4.0f)%+4.0fdeg c(%u,%u) v=%4.0f",
                       (double)pose->x_mm, (double)pose->y_mm, (double)deg,
                       (unsigned)pose->cell_x, (unsigned)pose->cell_y,
                       (double)pose->v_mm_s);
    } else {
        prv_append_cstr(w, "(sem pose)");
    }

    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, " | Vis:");
    prv_set_style(w, VIZ_STYLE_INFO_YELLOW);
    prv_append_fmt(w, "%u", has_sum ? (unsigned)sum->visited_cells : 0U);
    prv_end_line(w);

    /* Linha 3: RLS Kv L/R e flags de calibração, stall, slip, meta e budget */
    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, "RLS Kv L/R:");
    prv_set_style(w, VIZ_STYLE_WALL_CONFIRMED);
    if (has_mot) {
        prv_append_fmt(w, "%.5f/%.5f",
                       (double)mot->rls_kv_left, (double)mot->rls_kv_right);
    } else {
        prv_append_cstr(w, "-.-----/-.-----");
    }

    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, " | Calib:");
    prv_emit_styled(w, calib_ok ? VIZ_STYLE_INFO_GREEN : VIZ_STYLE_INFO_YELLOW,
                    calib_ok ? "OK" : "PEND");

    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, " | Stall:");
    const bool stall = has_mot && mot->stall_detected;
    prv_emit_styled(w, stall ? VIZ_STYLE_INFO_RED : VIZ_STYLE_INFO_GREEN,
                    stall ? "STALL!" : "OK");

    if (has_mot && mot->slip_detected) {
        prv_emit_styled(w, VIZ_STYLE_INFO_YELLOW, " [SLIP]");
    }
    if (has_pose) {
        const uint8_t hm = pose->sensor_health_mask;
        if ((hm & SENSOR_HEALTH_IMU) == 0U) {
            prv_emit_styled(w, VIZ_STYLE_INFO_YELLOW, " [NO-IMU]");
        }
        if ((hm & (SENSOR_HEALTH_ENC_L | SENSOR_HEALTH_ENC_R)) == 0U) {
            prv_emit_styled(w, VIZ_STYLE_INFO_YELLOW, " [NO-ENC]");
        }
        if ((hm & (SENSOR_HEALTH_IR_FRONT | SENSOR_HEALTH_IR_LEFT | SENSOR_HEALTH_IR_RIGHT)) == 0U) {
            prv_emit_styled(w, VIZ_STYLE_INFO_YELLOW, " [NO-IR]");
        } else if ((hm & SENSOR_HEALTH_WALLS) == 0U) {
            prv_emit_styled(w, VIZ_STYLE_INFO_CYAN, " [OPEN]");
        }
    }

    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, " | Fast:");
    prv_emit_styled(w, fast_ready ? VIZ_STYLE_INFO_GREEN : VIZ_STYLE_DIM_TEXT,
                    fast_ready ? "READY" : (goal_conf ? "GOAL" : "NO"));

    if (has_sys) {
        const uint32_t elapsed_s = sys->explore_elapsed_ms / 1000U;
        prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, " | T:");
        prv_set_style(w, VIZ_STYLE_WALL_CONFIRMED);
        prv_append_fmt(w, "%02lu:%02lu",
                       (unsigned long)(elapsed_s / 60U),
                       (unsigned long)(elapsed_s % 60U));
    }
    prv_end_line(w);
}

/**
 * @brief Renderiza uma linha horizontal de paredes (arestas Norte ou Sul) para `y`.
 */
static void prv_render_horiz_walls(viz_writer_t *w,
                                   const maze_map_t *map,
                                   uint8_t y,
                                   maze_dir_t dir)
{
    const uint8_t size = map->size;
    /* Alinha com o prefixo "%2u " (3 espaços) antes do primeiro vértice '+' */
    prv_set_style(w, VIZ_STYLE_DEFAULT);
    prv_append_cstr(w, "   ");

    for (uint8_t x = 0U; x < size; x++) {
        const viz_edge_state_t edge = prv_query_edge(map, x, y, dir);
        const viz_edge_state_t prev_edge = (x > 0U) ? prv_query_edge(map, (uint8_t)(x - 1U), y, dir) : EDGE_UNKNOWN;
        const bool corner_lit = (edge == EDGE_WALL) || (prev_edge == EDGE_WALL);

        prv_emit_styled(w, corner_lit ? VIZ_STYLE_WALL_CONFIRMED : VIZ_STYLE_WALL_UNKNOWN, "+");

        if (edge == EDGE_WALL) {
            prv_emit_styled(w, VIZ_STYLE_WALL_CONFIRMED, "---");
        } else if (edge == EDGE_OPEN) {
            prv_append_cstr(w, "   ");
        } else {
            /* UTF-8 MIDDLE DOT (U+00B7) em cinza para parede horizontal desconhecida */
            prv_emit_styled(w, VIZ_STYLE_WALL_UNKNOWN, " \xC2\xB7 ");
        }
    }

    const viz_edge_state_t last_edge = prv_query_edge(map, (uint8_t)(size - 1U), y, dir);
    prv_emit_styled(w, (last_edge == EDGE_WALL) ? VIZ_STYLE_WALL_CONFIRMED : VIZ_STYLE_WALL_UNKNOWN, "+");
    prv_end_line(w);
}

/**
 * @brief Renderiza uma parede vertical única (1 caractere de largura).
 */
static void prv_render_vert_wall(viz_writer_t *w, viz_edge_state_t edge)
{
    if (edge == EDGE_WALL) {
        prv_emit_styled(w, VIZ_STYLE_WALL_CONFIRMED, "|");
    } else if (edge == EDGE_OPEN) {
        prv_append_cstr(w, " ");
    } else {
        /* UTF-8 MIDDLE DOT (U+00B7) em cinza para parede vertical desconhecida */
        prv_emit_styled(w, VIZ_STYLE_WALL_UNKNOWN, "\xC2\xB7");
    }
}

/**
 * @brief Renderiza a grade N x N completa de `y = N-1` (topo) até `y = 0` (base).
 */
static void prv_render_grid(viz_writer_t *w,
                            const maze_map_t *map,
                            bool has_pose,
                            const msg_robot_pose_t *pose,
                            maze_goal_mode_t active_goal,
                            const uint8_t highlight_copy[MAZE_MAX_SIZE][MAZE_MAX_SIZE],
                            bool highlight_active)
{
    const uint8_t size = map->size;

    for (int yi = (int)size - 1; yi >= 0; yi--) {
        const uint8_t y = (uint8_t)yi;

        /* Parede Norte da linha `y` (topo da grade e divisórias internas) */
        prv_render_horiz_walls(w, map, y, DIR_NORTH);

        /* Rótulo da coordenada Y à esquerda */
        prv_set_style(w, VIZ_STYLE_DIM_TEXT);
        prv_append_fmt(w, "%2u ", (unsigned)y);

        for (uint8_t x = 0U; x < size; x++) {
            /* Parede Oeste da célula (x, y) */
            prv_render_vert_wall(w, prv_query_edge(map, x, y, DIR_WEST));

            /* Seleção do conteúdo e cor da célula seguindo a hierarquia semântica */
            const maze_cell_t *cell = &map->grid[x][y];
            const bool is_robot = has_pose && (pose->cell_x == x) && (pose->cell_y == y);
            const bool is_goal  = prv_is_goal_cell(map, x, y);
            const bool is_start = ((cell->flags & CELL_FLAG_START) != 0U) ||
                                  ((x == map->start_x) && (y == map->start_y));
            const bool is_path  = prv_is_path_cell(highlight_copy, highlight_active, x, y);
            const bool is_anom  = ((cell->flags & CELL_FLAG_DIM_ANOMALY) != 0U);

            if (is_robot) {
                prv_emit_styled(w, VIZ_STYLE_CELL_ROBOT, prv_robot_glyph(pose->heading_dir));
            } else if (is_goal) {
                viz_style_t g_style = VIZ_STYLE_CELL_GOAL_CTR;
                switch (active_goal) {
                case GOAL_MODE_OPPOSITE_CORNER:
                    g_style = VIZ_STYLE_CELL_GOAL_CRN;
                    break;
                case GOAL_MODE_AUTO_2X2:
                    g_style = VIZ_STYLE_CELL_GOAL_AUTO;
                    break;
                case GOAL_MODE_CENTER:
                default:
                    g_style = VIZ_STYLE_CELL_GOAL_CTR;
                    break;
                }
                prv_emit_styled(w, g_style, "[G]");
            } else if (is_start) {
                prv_emit_styled(w, VIZ_STYLE_CELL_START, " S ");
            } else if (is_path) {
                prv_emit_styled(w, VIZ_STYLE_CELL_PATH, " * ");
            } else if (is_anom) {
                prv_emit_styled(w, VIZ_STYLE_CELL_ANOMALY, " ! ");
            } else if (cell->visited_count > 0U) {
                prv_emit_styled(w, VIZ_STYLE_CELL_VISITED, " . ");
            } else {
                prv_emit_styled(w, VIZ_STYLE_CELL_UNKNOWN, " ? ");
            }
        }

        /* Parede Leste da borda direita (`x = size - 1`) */
        prv_render_vert_wall(w, prv_query_edge(map, (uint8_t)(size - 1U), y, DIR_EAST));
        prv_end_line(w);
    }

    /* Parede Sul da base (`y = 0`) */
    prv_render_horiz_walls(w, map, 0U, DIR_SOUTH);

    /* Rótulos do eixo X alinhados sob o centro de cada célula */
    prv_set_style(w, VIZ_STYLE_DIM_TEXT);
    prv_append_cstr(w, "    ");
    for (uint8_t x = 0U; x < size; x++) {
        if (x < 10U) {
            prv_append_fmt(w, " %u  ", (unsigned)x);
        } else {
            prv_append_fmt(w, " %2u ", (unsigned)x);
        }
    }
    prv_end_line(w);
}

/**
 * @brief Renderiza a legenda compacta e colorida abaixo da grade do labirinto.
 */
static void prv_render_legend(viz_writer_t *w, maze_goal_mode_t active_goal)
{
    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, "Legenda: ");
    prv_emit_styled(w, VIZ_STYLE_CELL_ROBOT, "^>v<");
    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, "=Robo ");

    viz_style_t goal_leg_style = VIZ_STYLE_CELL_GOAL_CTR;
    switch (active_goal) {
    case GOAL_MODE_OPPOSITE_CORNER:
        goal_leg_style = VIZ_STYLE_CELL_GOAL_CRN;
        break;
    case GOAL_MODE_AUTO_2X2:
        goal_leg_style = VIZ_STYLE_CELL_GOAL_AUTO;
        break;
    case GOAL_MODE_CENTER:
    default:
        goal_leg_style = VIZ_STYLE_CELL_GOAL_CTR;
        break;
    }
    prv_emit_styled(w, goal_leg_style, "[G]");
    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, "=Meta ");

    prv_emit_styled(w, VIZ_STYLE_CELL_START, "S");
    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, "=Inicio ");

    prv_emit_styled(w, VIZ_STYLE_CELL_PATH, "*");
    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, "=RotaOtima ");

    prv_emit_styled(w, VIZ_STYLE_CELL_ANOMALY, "!");
    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, "=Anom>5mm ");

    prv_emit_styled(w, VIZ_STYLE_CELL_VISITED, ".");
    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, "=Visit ");

    prv_emit_styled(w, VIZ_STYLE_CELL_UNKNOWN, "?");
    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, "=Desc | ");

    prv_emit_styled(w, VIZ_STYLE_WALL_CONFIRMED, "---|");
    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, "=Parede ");

    prv_emit_styled(w, VIZ_STYLE_WALL_UNKNOWN, "\xC2\xB7");
    prv_emit_styled(w, VIZ_STYLE_DIM_TEXT, "=ParedeDesc");
    prv_end_line(w);
}

/* ============================================================================
 * Construção Completa de Um Quadro + Escrita Atômica Sem Flicker
 * ========================================================================== */

static void prv_render_and_flush_frame(void)
{
    msg_system_state_t sys = {0};
    msg_maze_summary_t sum = {0};
    msg_robot_pose_t pose = {0};
    msg_nav_status_t nav = {0};
    msg_motor_telem_t mot = {0};

    const bool has_sys  = (topic_bus_peek_system_state(&sys) == ESP_OK);
    const bool has_sum  = (topic_bus_peek_maze_summary(&sum) == ESP_OK);
    const bool has_pose = (topic_bus_peek_robot_pose(&pose) == ESP_OK);
    const bool has_nav  = (topic_bus_peek_nav_status(&nav) == ESP_OK);
    const bool has_mot  = (topic_bus_peek_motor_telem(&mot) == ESP_OK);

    /* Copia rápida do lookup de rota destacada (256 bytes) sob mutex próprio */
    static uint8_t s_hl_snapshot[MAZE_MAX_SIZE][MAZE_MAX_SIZE];
    bool hl_active = false;
    if ((s_highlight_mutex != NULL) && (xSemaphoreTake(s_highlight_mutex, pdMS_TO_TICKS(5)) == pdTRUE)) {
        hl_active = s_highlight_active;
        if (hl_active) {
            memcpy(s_hl_snapshot, s_highlight_grid, sizeof(s_hl_snapshot));
        }
        (void)xSemaphoreGive(s_highlight_mutex);
    }

    /* Adquire leitura do mapa central mantendo o bloqueio apenas durante a escrita no buffer */
    const maze_map_t *map = NULL;
    const bool map_locked = (topic_bus_maze_acquire_read(&map) == ESP_OK) && (map != NULL);
    const bool map_valid = map_locked && (map->size >= 2U) && (map->size <= MAZE_MAX_SIZE);

    uint8_t active_size = 16U;
    maze_goal_mode_t active_goal = GOAL_MODE_CENTER;
    maze_handedness_t active_hand = HANDEDNESS_UNKNOWN;

    if (map_valid) {
        active_size = map->size;
        active_goal = map->goal_mode;
        active_hand = map->handedness;
    } else {
        if (has_sum && (sum.size >= 2U) && (sum.size <= MAZE_MAX_SIZE)) {
            active_size = sum.size;
            active_goal = sum.goal_mode;
            active_hand = sum.handedness;
        } else if (has_sys && (sys.grid_size >= 2U) && (sys.grid_size <= MAZE_MAX_SIZE)) {
            active_size = sys.grid_size;
            active_goal = sys.goal_mode;
        }
    }

    viz_writer_t writer;
    prv_writer_init(&writer, s_viz_buf, sizeof(s_viz_buf));

    /* Limpeza completa somente na primeira execução ou quando tamanho/modo mudam */
    const bool mode_or_size_changed = (!s_has_rendered) ||
                                      (active_size != s_prev_grid_size) ||
                                      (active_goal != s_prev_goal_mode);
    if (mode_or_size_changed) {
        prv_append_cstr(&writer, "\033[2J\033[H");
        s_prev_grid_size = active_size;
        s_prev_goal_mode = active_goal;
        s_has_rendered = true;
    } else {
        prv_append_cstr(&writer, "\033[H");
    }

    prv_render_header(&writer,
                      has_sys, &sys,
                      has_sum, &sum,
                      has_pose, &pose,
                      has_nav, &nav,
                      has_mot, &mot,
                      active_size, active_goal, active_hand);

    if (map_valid) {
        prv_render_grid(&writer, map, has_pose, &pose, active_goal, s_hl_snapshot, hl_active);
    } else {
        prv_emit_styled(&writer, VIZ_STYLE_INFO_YELLOW,
                        "[Aguardando inicializacao do mapa central...]");
        prv_end_line(&writer);
    }

    /* Libera o mutex do mapa ANTES de enviar dados para a UART */
    if (map_locked) {
        topic_bus_maze_release_read();
    }

    prv_render_legend(&writer, active_goal);

    /* Garante reset de atributos e apaga linhas residuais abaixo do quadro */
    prv_set_style(&writer, VIZ_STYLE_DEFAULT);
    prv_append_cstr(&writer, "\033[J");

    /* Emissão única em stdout para eliminar flicker na UART @ 921600 bps */
    if (writer.len > 0U) {
        (void)fwrite(s_viz_buf, 1U, writer.len, stdout);
        (void)fflush(stdout);
    }
}

/* ============================================================================
 * Tarefa FreeRTOS `task_console_viz` (Core 0, Prioridade 2)
 * ========================================================================== */

static void prv_task_console_viz(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "task_console_viz iniciada no Core %d (Prio %u, max %u ms)",
             (int)xPortGetCoreID(), (unsigned)VIZ_TASK_PRIO, (unsigned)TASK_VIZ_PERIOD_MS);

    TickType_t last_render_tick = xTaskGetTickCount();
    const TickType_t min_period_ticks = pdMS_TO_TICKS(TASK_VIZ_PERIOD_MS);
    const TickType_t idle_wait_ticks = pdMS_TO_TICKS(VIZ_IDLE_REFRESH_MS);

    for (;;) {
        uint32_t notified_bits = 0U;
        (void)xTaskNotifyWait(0U, UINT32_MAX, &notified_bits, idle_wait_ticks);
        (void)topic_bus_consume_viz_flags();

        if (!s_viz_enabled) {
            last_render_tick = xTaskGetTickCount();
            continue;
        }

        /* Respeita a cadência mínima TASK_VIZ_PERIOD_MS para não saturar a UART mesmo
         * quando tópicos de 1 kHz (ROBOT_POSE/MOTOR_TELEM) notificam continuamente. */
        const TickType_t now_tick = xTaskGetTickCount();
        const TickType_t elapsed = now_tick - last_render_tick;
        if (((notified_bits & VIZ_NOTIFY_FORCE_REFRESH) == 0U) && (elapsed < min_period_ticks)) {
            (void)xTaskDelayUntil(&last_render_tick, min_period_ticks);
        } else {
            last_render_tick = now_tick;
        }

        /* Limpa eventuais notificações acumuladas durante o intervalo de espera */
        (void)xTaskNotifyWait(0U, UINT32_MAX, &notified_bits, 0U);
        (void)topic_bus_consume_viz_flags();

        prv_render_and_flush_frame();
    }
}

/* ============================================================================
 * API Pública do Componente `mm_console_viz`
 * ========================================================================== */

esp_err_t console_viz_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }

    if (s_highlight_mutex == NULL) {
        s_highlight_mutex = xSemaphoreCreateMutexStatic(&s_highlight_mutex_buf);
        if (s_highlight_mutex == NULL) {
            return ESP_ERR_INVALID_STATE;
        }
    }

    memset(s_viz_buf, 0, sizeof(s_viz_buf));
    memset(s_highlight_grid, 0, sizeof(s_highlight_grid));
    s_highlight_active = false;
    s_has_rendered = false;
    s_prev_grid_size = 0U;
    s_prev_goal_mode = GOAL_MODE_CENTER;
    s_viz_enabled = true;
    s_initialized = true;

    return ESP_OK;
}

esp_err_t console_viz_start_task(void)
{
    if (!s_initialized) {
        esp_err_t err = console_viz_init();
        if (err != ESP_OK) {
            return err;
        }
    }

    if (s_viz_task_handle != NULL) {
        return ESP_OK;
    }

    s_viz_task_handle = xTaskCreateStaticPinnedToCore(
        prv_task_console_viz,
        "task_console_viz",
        VIZ_TASK_STACK_BYTES,
        NULL,
        VIZ_TASK_PRIO,
        s_viz_task_stack,
        &s_viz_task_tcb,
        VIZ_TASK_CORE
    );

    if (s_viz_task_handle == NULL) {
        ESP_LOGE(TAG, "Falha ao criar task_console_viz estatica");
        return ESP_ERR_INVALID_STATE;
    }

    /* Registra listener no barramento para acordar apenas nos tópicos de interesse */
    esp_err_t err = topic_bus_register_viz_listener(s_viz_task_handle, VIZ_OBSERVED_TOPIC_MASK);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Falha ao registrar listener no topic_bus: %s", esp_err_to_name(err));
    }

    return ESP_OK;
}

esp_err_t console_viz_set_highlight_path(const maze_path_t *path)
{
    if (!s_initialized || (s_highlight_mutex == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }

    if ((path != NULL) && (path->length > MAZE_MAX_PATH_LEN)) {
        return ESP_ERR_INVALID_ARG;
    }

    if (xSemaphoreTake(s_highlight_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    memset(s_highlight_grid, 0, sizeof(s_highlight_grid));
    s_highlight_active = false;

    if ((path != NULL) && (path->length > 0U)) {
        for (uint16_t i = 0U; i < path->length; i++) {
            const uint8_t x = path->cells[i][0];
            const uint8_t y = path->cells[i][1];
            if ((x < MAZE_MAX_SIZE) && (y < MAZE_MAX_SIZE)) {
                s_highlight_grid[x][y] = 1U;
            }
        }
        s_highlight_active = true;
    }

    (void)xSemaphoreGive(s_highlight_mutex);

    if (s_viz_task_handle != NULL) {
        (void)xTaskNotify(s_viz_task_handle, VIZ_NOTIFY_FORCE_REFRESH, eSetBits);
    }

    return ESP_OK;
}

void console_viz_clear_highlight_path(void)
{
    (void)console_viz_set_highlight_path(NULL);
}

void console_viz_set_enabled(bool enabled)
{
    s_viz_enabled = enabled;
    if (enabled) {
        s_has_rendered = false;
        console_viz_force_refresh();
    }
}

bool console_viz_is_enabled(void)
{
    return s_viz_enabled;
}

void console_viz_force_refresh(void)
{
    if (s_viz_task_handle != NULL) {
        (void)xTaskNotify(s_viz_task_handle, VIZ_NOTIFY_FORCE_REFRESH, eSetBits);
    }
}
