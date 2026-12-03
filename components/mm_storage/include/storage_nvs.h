/**
 * @file storage_nvs.h
 * @brief Interface de persistência não-volátil (NVS) para calibração e mapa do labirinto.
 *
 * @details
 * Armazena e valida em memória Flash (partição `nvs` de 128 KB):
 * - Bloco de calibração `calib_blob_t` (IMU, curvas IR APDS-9960, odometria e atrito)
 * - Mapa completo `maze_map_t` (topologia Bayesiana e geometria real por célula)
 *
 * Todos os registros utilizam verificação de integridade por CRC-32 IEEE 802.3
 * little-endian via `esp_rom_crc32_le(0, ...)` de `esp_rom_crc.h` (ESP-IDF v6.1).
 */

#pragma once

#include "esp_err.h"
#include "calib_types.h"
#include "maze_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Inicializa a partição NVS padrão (`nvs`) e os recursos internos de sincronização.
 *
 * @details
 * Caso a partição NVS esteja sem páginas livres ou contenha versão incompatível
 * (`ESP_ERR_NVS_NO_FREE_PAGES` ou `ESP_ERR_NVS_NEW_VERSION_FOUND`), apaga e
 * reinicializa automaticamente a partição conforme prática oficial ESP-IDF v6.1.
 * Idempotente se já inicializada.
 *
 * @return `ESP_OK` em sucesso, ou código de erro `esp_err_t` da camada NVS.
 */
esp_err_t storage_nvs_init(void);

/**
 * @brief Salva o bloco de calibração `calib_blob_t` na NVS recalculando `magic`, `version` e `crc32`.
 * @param[in] calib Ponteiro para a estrutura preenchida a ser persistida.
 * @return `ESP_OK` em sucesso, `ESP_ERR_INVALID_ARG`, `ESP_ERR_INVALID_STATE`, ou erro NVS.
 */
esp_err_t storage_nvs_save_calib(const calib_blob_t *calib);

/**
 * @brief Carrega e valida o bloco de calibração `calib_blob_t` da NVS.
 * @param[out] out_calib Recebe os dados validados apenas se `magic`, `version`,
 *                       tamanho e `crc32` conferirem integralmente.
 * @return
 * - `ESP_OK` se válido e carregado;
 * - `ESP_ERR_NVS_NOT_FOUND` se ainda não houver calibração salva;
 * - `ESP_ERR_INVALID_SIZE` se o tamanho do blob na NVS divergir de `sizeof(calib_blob_t)`;
 * - `ESP_ERR_INVALID_VERSION` se `magic` ou `version` não corresponderem;
 * - `ESP_ERR_INVALID_CRC` se o checksum CRC-32 falhar.
 */
esp_err_t storage_nvs_load_calib(calib_blob_t *out_calib);

/**
 * @brief Salva o mapa completo do labirinto `maze_map_t` na NVS com CRC-32 atualizado.
 * @note Utiliza alocação transitória em DRAM interna protegida por mutex para evitar
 *       consumo permanente de ~15 KB em `.bss` e não sobrecarregar a stack das tasks.
 * @param[in] maze Ponteiro para o mapa válido (`size` entre 2 e `MAZE_MAX_SIZE`).
 * @return `ESP_OK` em sucesso, `ESP_ERR_NO_MEM` ou erro de validação/NVS.
 */
esp_err_t storage_nvs_save_maze(const maze_map_t *maze);

/**
 * @brief Carrega e valida o mapa completo `maze_map_t` armazenado na NVS.
 * @param[out] out_maze Recebe o mapa apenas se tamanho, dimensão e `crc32` forem válidos.
 * @return
 * - `ESP_OK` se válido e carregado;
 * - `ESP_ERR_NVS_NOT_FOUND` se não houver mapa salvo;
 * - `ESP_ERR_INVALID_SIZE` / `ESP_ERR_INVALID_RESPONSE` / `ESP_ERR_INVALID_CRC` em corrupção.
 */
esp_err_t storage_nvs_load_maze(maze_map_t *out_maze);

/**
 * @brief Remove da NVS o bloco de calibração (`calib_v3` e eventual legado `calib_v2`).
 * @note Caso não exista calibração persistida (`ESP_ERR_NVS_NOT_FOUND`), retorna `ESP_OK`.
 * @return `ESP_OK` em sucesso, ou código de erro NVS.
 */
esp_err_t storage_nvs_erase_calib(void);

/**
 * @brief Remove da NVS o mapa do labirinto salvo anteriormente.
 * @note Se não houver mapa salvo (`ESP_ERR_NVS_NOT_FOUND`), retorna `ESP_OK`.
 * @return `ESP_OK` em sucesso, ou código de erro NVS.
 */
esp_err_t storage_nvs_erase_maze(void);

#ifdef __cplusplus
}
#endif
