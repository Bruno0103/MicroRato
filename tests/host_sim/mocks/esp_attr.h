/**
 * @file esp_attr.h
 * @brief Mock de atributos de seção de memória (IRAM/DRAM/PSRAM) do ESP-IDF no host.
 *
 * @details
 * Em testes de host, qualificadores como `EXT_RAM_BSS_ATTR` (que posicionam matrizes
 * pesadas do `maze_solver` em PSRAM externa no ESP32-WROVER-E) são mapeados para
 * vazio, alocando normalmente no segmento `.bss` do executável de teste.
 */

#pragma once

#define EXT_RAM_BSS_ATTR
#define IRAM_ATTR
#define DRAM_ATTR
#define RTC_DATA_ATTR
