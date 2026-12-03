/**
 * @file esp_log.h
 * @brief Mock do subsistema de logging `esp_log` do ESP-IDF para testes unitários no host.
 *
 * @details
 * As macros mantêm verificação sintática de formato (`if (0) printf(...)`) e referenciam
 * o identificador `tag` para evitar falso-positivos de variáveis não utilizadas quando
 * os arquivos de produção são compilados no host com `-Wall -Wextra -Werror`.
 */

#pragma once

#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MM_HOST_LOG_NOP(tag, fmt, ...) \
    do { \
        (void)(tag); \
        if (0) { \
            (void)printf((fmt), ##__VA_ARGS__); \
        } \
    } while (0)

#define ESP_LOGE(tag, fmt, ...) MM_HOST_LOG_NOP(tag, fmt, ##__VA_ARGS__)
#define ESP_LOGW(tag, fmt, ...) MM_HOST_LOG_NOP(tag, fmt, ##__VA_ARGS__)
#define ESP_LOGI(tag, fmt, ...) MM_HOST_LOG_NOP(tag, fmt, ##__VA_ARGS__)
#define ESP_LOGD(tag, fmt, ...) MM_HOST_LOG_NOP(tag, fmt, ##__VA_ARGS__)
#define ESP_LOGV(tag, fmt, ...) MM_HOST_LOG_NOP(tag, fmt, ##__VA_ARGS__)

#ifdef __cplusplus
}
#endif
