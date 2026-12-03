/**
 * @file FreeRTOS.h
 * @brief Mock mínimo do kernel FreeRTOS (tipos, ticks e seções críticas `portMUX_TYPE`) no host.
 *
 * @details
 * Permite compilar módulos thread-safe do firmware (`ml_adaptive.c`, `maze_solver.c`) em
 * testes unitários sequenciais no host com semântica nula para seções críticas SMP.
 */

#pragma once

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef int BaseType_t;
typedef unsigned int UBaseType_t;
typedef uint32_t TickType_t;
typedef int portMUX_TYPE;

#define pdFALSE                     ((BaseType_t)0)
#define pdTRUE                      ((BaseType_t)1)
#define pdPASS                      (pdTRUE)
#define pdFAIL                      (pdFALSE)
#define portMAX_DELAY               ((TickType_t)0xFFFFFFFFUL)
#define configTICK_RATE_HZ          1000U
#define pdMS_TO_TICKS(ms)           ((TickType_t)(ms))

#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(mux)     do { (void)(mux); } while (0)
#define portEXIT_CRITICAL(mux)      do { (void)(mux); } while (0)
#define configASSERT(x)             do { (void)(x); } while (0)

#ifdef __cplusplus
}
#endif
