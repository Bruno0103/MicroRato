/**
 * @file maze_solver.h
 * @brief Algoritmos de busca e otimização de rotas no labirinto (Flood Fill,
 *        Dijkstra/A* com custo físico em milissegundos e prova de otimalidade).
 *
 * @details
 * Projetado especificamente para restrições de DRAM/stack do ESP32 (ESP-IDF v6.1):
 * - Todos os buffers internos (`s_ff_dist`, `s_ff_queue` de 256 células, grafo
 *   de 1024 estados `(x, y, dir)`, min-heap binário e buffers auxiliares de caminho)
 *   residem estaticamente em seção BSS e são protegidos por mutex FreeRTOS.
 * - Nenhuma função aloca `maze_map_t` ou `maze_path_t` na stack da tarefa chamadora.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "maze_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Executa Flood Fill clássico (BFS com fila circular estática de 256 células)
 *        para escolher o próximo passo de exploração rumo à meta ou ao início.
 *
 * @details
 * Arestas desconhecidas são tratadas como abertas (otimismo exploratório), enquanto
 * paredes confirmadas bloqueiam passagem.
 * Critérios determinísticos de desempate entre vizinhos com mesma distância mínima:
 * 1. Manter a direção atual (`dir == cur_dir`, evitando curvas desnecessárias);
 * 2. Célula ainda não visitada (`visited_count == 0`);
 * 3. Curva de 90° preferida sobre meia-volta de 180°;
 * 4. Preferência compatível com `map->handedness`.
 *
 * @param[in]  map          Ponteiro `const` para o mapa adquirido do barramento.
 * @param[in]  cur_x        Coordenada X atual `[0 .. size-1]`.
 * @param[in]  cur_y        Coordenada Y atual `[0 .. size-1]`.
 * @param[in]  cur_dir      Orientação cardeal atual do robô.
 * @param[in]  to_goal      `true` busca `map->goal_cells`; `false` busca `(start_x, start_y)`.
 * @param[out] out_next_x   Próximo índice X escolhido.
 * @param[out] out_next_y   Próximo índice Y escolhido.
 * @param[out] out_next_dir Direção cardeal de deslocamento para a próxima célula.
 * @return `ESP_OK` em sucesso, `ESP_ERR_NOT_FOUND` se alvo inalcançável, ou `ESP_ERR_INVALID_ARG`.
 */
esp_err_t solver_flood_fill(const maze_map_t *map,
                            uint8_t cur_x, uint8_t cur_y, maze_dir_t cur_dir,
                            bool to_goal,
                            uint8_t *out_next_x, uint8_t *out_next_y,
                            maze_dir_t *out_next_dir);

/**
 * @brief Variante do Flood Fill direcionada a uma célula alvo arbitrária `(target_x, target_y)`.
 *
 * @details
 * Útil quando `solver_check_optimality()` indica uma célula desconhecida promissora
 * para investigar possível atalho oculto antes de liberar a Fast Run.
 *
 * @param[in]  map          Ponteiro `const` para o mapa.
 * @param[in]  cur_x        Coordenada X atual.
 * @param[in]  cur_y        Coordenada Y atual.
 * @param[in]  cur_dir      Orientação cardeal atual.
 * @param[in]  target_x     Coordenada X da célula alvo.
 * @param[in]  target_y     Coordenada Y da célula alvo.
 * @param[out] out_next_x   Próximo índice X escolhido.
 * @param[out] out_next_y   Próximo índice Y escolhido.
 * @param[out] out_next_dir Direção cardeal até a próxima célula.
 * @return `ESP_OK` em sucesso, `ESP_ERR_NOT_FOUND` se inalcançável, ou `ESP_ERR_INVALID_ARG`.
 */
esp_err_t solver_flood_fill_to_target(const maze_map_t *map,
                                      uint8_t cur_x, uint8_t cur_y, maze_dir_t cur_dir,
                                      uint8_t target_x, uint8_t target_y,
                                      uint8_t *out_next_x, uint8_t *out_next_y,
                                      maze_dir_t *out_next_dir);

/**
 * @brief Flood Fill multi-semente direcionado à célula ainda não visitada mais próxima.
 *
 * @details
 * Utilizado no modo `GOAL_MODE_AUTO_2X2` após o robô atingir a semente exploratória
 * sem localizar a sala aberta 2x2: coleta todas as células `(x, y)` com
 * `visited_count == 0` (e sem `CELL_FLAG_DEAD_END`) como sementes de distância 0 no
 * Flood Fill otimista e retorna o próximo passo até a fronteira desconhecida mais próxima.
 *
 * @param[in]  map          Ponteiro `const` para o mapa.
 * @param[in]  cur_x        Coordenada X atual.
 * @param[in]  cur_y        Coordenada Y atual.
 * @param[in]  cur_dir      Orientação cardeal atual.
 * @param[out] out_next_x   Próximo índice X escolhido.
 * @param[out] out_next_y   Próximo índice Y escolhido.
 * @param[out] out_next_dir Direção cardeal até a próxima célula.
 * @return `ESP_OK` em sucesso, `ESP_ERR_NOT_FOUND` se todas as células acessíveis já foram
 *         visitadas ou `ESP_ERR_INVALID_ARG`.
 */
esp_err_t solver_flood_fill_nearest_unvisited(const maze_map_t *map,
                                              uint8_t cur_x, uint8_t cur_y,
                                              maze_dir_t cur_dir,
                                              uint8_t *out_next_x, uint8_t *out_next_y,
                                              maze_dir_t *out_next_dir);

/**
 * @brief Planejador Dijkstra/A* em espaço de estados `(x, y, dir)` (1024 estados)
 *        com custo físico real em milissegundos.
 *
 * @details
 * Modela a física do robô e as tolerâncias reais medidas no mapa:
 * - Utiliza min-heap binário estático (`1024` nós) em BSS com heurística A* estritamente
 *   admissível (distância Manhattan x menor passo possível em diagonal/alta velocidade).
 * - **Retas consecutivas** recebem redução progressiva de custo (`c1 > c2 > c_cruise`)
 *   simulando ganho real de aceleração longitudinal até `max_safe_v_mm_s`.
 * - **Diagonais alternadas (`L-R-L-R`)** recebem custo intermediário compatível com
 *   corredores diagonais de 45°.
 * - **Curvas de 90°** recebem penalidade ajustada ao vão livre real (`free_gap_x/y`) e
 *   limite centrípeto da célula.
 * - **Meia-volta 180°** recebe penalidade severa.
 * - `optimistic_unknown_open == false`: percorre APENAS arestas conhecidas como livres
 *   (`(known_mask & bit) && !(walls_mask & bit)`).
 * - `optimistic_unknown_open == true`: trata arestas desconhecidas como abertas.
 *
 * @param[in]  map                     Ponteiro `const` para o mapa.
 * @param[in]  start_x                 Coordenada X inicial.
 * @param[in]  start_y                 Coordenada Y inicial.
 * @param[in]  start_dir               Orientação cardeal inicial.
 * @param[in]  targets                 Lista de coordenadas alvo `[][2]`.
 * @param[in]  target_count            Quantidade de alvos (`>= 1`).
 * @param[in]  optimistic_unknown_open `true` para rota otimista; `false` para rota conhecida segura.
 * @param[out] out_path                Preenchida com células, direções e tempo estimado (`t_known_ms` ou `t_opt_ms`).
 * @return `ESP_OK` em sucesso, `ESP_ERR_NOT_FOUND` se sem caminho, ou `ESP_ERR_INVALID_ARG`.
 */
esp_err_t solver_dijkstra_weighted(const maze_map_t *map,
                                   uint8_t start_x, uint8_t start_y,
                                   maze_dir_t start_dir,
                                   const uint8_t targets[][2],
                                   uint8_t target_count,
                                   bool optimistic_unknown_open,
                                   maze_path_t *out_path);

/**
 * @brief Verifica se a rota conhecida já convergiu para o ótimo global ou se existe
 *        possível atalho oculto em área não explorada que valha investigar.
 *
 * @details
 * Executa `solver_dijkstra_weighted()` em modo pessimista (`t_known_ms`) e em modo
 * otimista (`t_opt_ms`) a partir de `(cur_x, cur_y, cur_dir)` até `map->goal_cells`
 * (para testar prontidão global de Fast Run, passar `(map->start_x, map->start_y, DIR_NORTH)`):
 * - Se `t_opt_ms < 0.98f * t_known_ms` (ou se não houver rota conhecida válida):
 *   define `*out_ready_fast_run = false` e aponta em `(out_explore_target_x, out_explore_target_y)`
 *   a primeira célula/aresta desconhecida ao longo da rota otimista para exploração direcionada.
 * - Caso `t_opt_ms >= 0.98f * t_known_ms` com rota conhecida válida:
 *   define `*out_ready_fast_run = true`.
 *
 * @param[in]  map                  Ponteiro `const` para o mapa.
 * @param[in]  cur_x                Coordenada X de origem da avaliação.
 * @param[in]  cur_y                Coordenada Y de origem da avaliação.
 * @param[in]  cur_dir              Direção de origem da avaliação.
 * @param[out] out_best_known       Recebe a melhor rota conhecida e ambos tempos (`t_known_ms`, `t_opt_ms`).
 * @param[out] out_explore_target_x Alvo X sugerido caso ainda existam atalhos a investigar.
 * @param[out] out_explore_target_y Alvo Y sugerido caso ainda existam atalhos a investigar.
 * @param[out] out_ready_fast_run   `true` se Fast Run já é ótima dentro de 2% de margem.
 * @return `ESP_OK` em sucesso, `ESP_ERR_NOT_FOUND` se não existir nem rota otimista, ou `ESP_ERR_INVALID_ARG`.
 */
esp_err_t solver_check_optimality(const maze_map_t *map,
                                  uint8_t cur_x, uint8_t cur_y, maze_dir_t cur_dir,
                                  maze_path_t *out_best_known,
                                  uint8_t *out_explore_target_x,
                                  uint8_t *out_explore_target_y,
                                  bool *out_ready_fast_run);

/**
 * @brief Calcula o próximo passo no retorno à largada `(start_x, start_y)`,
 *        aproveitando desvios mínimos por células não visitadas com baixo `d_start + d_goal`.
 *
 * @details
 * Mantém dois campos de distância Flood Fill simultâneos (`d_start` e `d_goal`).
 * Caso haja um vizinho ainda não visitado (`visited_count == 0`, fora de beco sem saída)
 * que pertença a um corredor competitivo (`d_start + d_goal <= L_opt + 2`) sem afastar
 * significativamente do retorno (`d_start[nb] <= d_start[cur] + 1`), prioriza esse
 * desvio para eliminar incógnitas no caminho de volta. Caso contrário, segue o menor
 * `d_start` com os desempates padrão do Flood Fill (garantindo convergência sem ciclos).
 *
 * @param[in]  map          Ponteiro `const` para o mapa.
 * @param[in]  cur_x        Coordenada X atual.
 * @param[in]  cur_y        Coordenada Y atual.
 * @param[in]  cur_dir      Orientação cardeal atual.
 * @param[out] out_next_x   Próximo índice X escolhido.
 * @param[out] out_next_y   Próximo índice Y escolhido.
 * @param[out] out_next_dir Direção cardeal até a próxima célula.
 * @return `ESP_OK` em sucesso, `ESP_ERR_NOT_FOUND` se `(start_x, start_y)` inalcançável.
 */
esp_err_t solver_return_explore_step(const maze_map_t *map,
                                     uint8_t cur_x, uint8_t cur_y, maze_dir_t cur_dir,
                                     uint8_t *out_next_x, uint8_t *out_next_y,
                                     maze_dir_t *out_next_dir);

#ifdef __cplusplus
}
#endif
