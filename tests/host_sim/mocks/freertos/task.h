/**
 * @file task.h
 * @brief Mock mínimo da API de tarefas e temporização do FreeRTOS para testes no host.
 */

#pragma once

#include "FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void *TaskHandle_t;
typedef int StaticTask_t;

static inline TickType_t xTaskGetTickCount(void)
{
    return 0U;
}

static inline void vTaskDelay(TickType_t ticks)
{
    (void)ticks;
}

static inline BaseType_t xTaskDelayUntil(TickType_t *pxPreviousWakeTime, TickType_t xTimeIncrement)
{
    if (pxPreviousWakeTime != NULL) {
        *pxPreviousWakeTime += xTimeIncrement;
    }
    return pdTRUE;
}

#ifdef __cplusplus
}
#endif
