/**
 * @file semphr.h
 * @brief Mock mínimo de semáforos e mutexes estáticos do FreeRTOS para testes no host.
 */

#pragma once

#include "FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void *SemaphoreHandle_t;
typedef int StaticSemaphore_t;

static inline SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t *pxMutexBuffer)
{
    if (pxMutexBuffer != NULL) {
        *pxMutexBuffer = 1;
    }
    return (SemaphoreHandle_t)pxMutexBuffer;
}

static inline BaseType_t xSemaphoreTake(SemaphoreHandle_t xSemaphore, TickType_t xBlockTime)
{
    (void)xSemaphore;
    (void)xBlockTime;
    return pdTRUE;
}

static inline BaseType_t xSemaphoreGive(SemaphoreHandle_t xSemaphore)
{
    (void)xSemaphore;
    return pdTRUE;
}

#ifdef __cplusplus
}
#endif
