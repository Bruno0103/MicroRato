/**
 * @file gpio.h
 * @brief Mock mínimo de `driver/gpio.h` exigido por `board_pins.h` em ambiente host.
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Enumeração mínima de pinos GPIO do ESP32 para compilação host. */
typedef enum {
    GPIO_NUM_NC = -1,
    GPIO_NUM_0  = 0,
    GPIO_NUM_1  = 1,
    GPIO_NUM_2  = 2,
    GPIO_NUM_3  = 3,
    GPIO_NUM_4  = 4,
    GPIO_NUM_5  = 5,
    GPIO_NUM_13 = 13,
    GPIO_NUM_14 = 14,
    GPIO_NUM_15 = 15,
    GPIO_NUM_18 = 18,
    GPIO_NUM_19 = 19,
    GPIO_NUM_21 = 21,
    GPIO_NUM_22 = 22,
    GPIO_NUM_23 = 23,
    GPIO_NUM_25 = 25,
    GPIO_NUM_26 = 26,
    GPIO_NUM_27 = 27,
    GPIO_NUM_32 = 32,
    GPIO_NUM_33 = 33,
    GPIO_NUM_34 = 34,
    GPIO_NUM_35 = 35,
    GPIO_NUM_36 = 36,
    GPIO_NUM_39 = 39
} gpio_num_t;

#ifdef __cplusplus
}
#endif
