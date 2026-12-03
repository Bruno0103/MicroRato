/**
 * @file esp_err.h
 * @brief Mock mínimo do sistema de códigos de erro do ESP-IDF para compilação e testes no host (GCC).
 *
 * @details
 * Permite compilar e validar os componentes C17 do firmware MicroRato (`imu_math.c`,
 * `ml_adaptive.c`, `maze_solver.c`, `trajectory_planner.c`) diretamente em computador
 * de desenvolvimento sem alterar o código-fonte de produção.
 */

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Tipo padrão de retorno de erro compatível com ESP-IDF v6.1.0. */
typedef int esp_err_t;

#define ESP_OK                  0       /**< Operação concluída com sucesso */
#define ESP_FAIL                -1      /**< Falha genérica */
#define ESP_ERR_NO_MEM          0x101   /**< Memória insuficiente */
#define ESP_ERR_INVALID_ARG     0x102   /**< Argumento inválido */
#define ESP_ERR_INVALID_STATE   0x103   /**< Estado inválido para a operação */
#define ESP_ERR_INVALID_SIZE    0x104   /**< Tamanho inválido */
#define ESP_ERR_NOT_FOUND       0x105   /**< Recurso ou rota não encontrado */
#define ESP_ERR_NOT_SUPPORTED   0x106   /**< Operação não suportada */
#define ESP_ERR_TIMEOUT         0x107   /**< Tempo limite excedido */
#define ESP_ERR_INVALID_RESPONSE 0x108  /**< Resposta inválida */

/**
 * @brief Macro auxiliar idêntica à do ESP-IDF que aborta silenciosamente no mock caso ocorra erro.
 */
#define ESP_ERROR_CHECK(x) do { (void)(x); } while (0)

#ifdef __cplusplus
}
#endif
