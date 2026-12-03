/**
 * @file storage_nvs.c
 * @brief Implementação da persistência NVS com validação por CRC-32 ROM no ESP-IDF v6.1.0.
 */

#include "storage_nvs.h"

#include <stddef.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "mm_storage";

/** @brief Namespace NVS dedicado ao MicroRato (máximo 15 caracteres + '\0'). */
#define STORAGE_NVS_NAMESPACE   "micromouse"

/** @brief Chaves dos blobs persistidos em Flash NVS (`calib_v3` inclui referência 3D completa e metrologia longa). */
#define STORAGE_KEY_CALIB       "calib_v3"
#define STORAGE_KEY_CALIB_OLD2  "calib_v2"
#define STORAGE_KEY_MAZE        "maze_v1"

static bool s_nvs_initialized = false;
static SemaphoreHandle_t s_nvs_mutex = NULL;
static StaticSemaphore_t s_nvs_mutex_buf;

/**
 * @brief Buffer estático de E/S de calibração protegido por `s_nvs_mutex` (~140 bytes).
 * @details Para `maze_map_t` (~15 KB), usa-se alocação transitória em DRAM interna
 *          (`MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT`) sob `s_nvs_mutex`, economizando
 *          ~15 KB permanentes de `.bss` e mantendo compatibilidade segura com SPI Flash.
 */
static calib_blob_t s_calib_io_buf;

/**
 * @brief Calcula CRC-32 little-endian via tabela em ROM (`esp_rom_crc32_le`).
 * @param data Ponteiro para o início da estrutura.
 * @param len_before_crc Quantidade de bytes anteriores ao campo `crc32` (`offsetof(T, crc32)`).
 */
static uint32_t prv_calc_crc32(const void *data, size_t len_before_crc)
{
    return esp_rom_crc32_le(0U, (const uint8_t *)data, (uint32_t)len_before_crc);
}

/**
 * @brief Helper genérico para gravar blob na NVS com `nvs_commit` garantido.
 */
static esp_err_t prv_nvs_write_blob(const char *key, const void *blob, size_t len)
{
    nvs_handle_t handle = 0U;
    esp_err_t err = nvs_open(STORAGE_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao abrir NVS (RW) para chave '%s': %s", key, esp_err_to_name(err));
        return err;
    }

    err = nvs_set_blob(handle, key, blob, len);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao gravar/commitar blob '%s': %s", key, esp_err_to_name(err));
    }

    nvs_close(handle);
    return err;
}

/**
 * @brief Helper genérico para ler blob de tamanho exato esperado da NVS.
 */
static esp_err_t prv_nvs_read_blob_exact(const char *key, void *out_blob, size_t expected_len)
{
    nvs_handle_t handle = 0U;
    esp_err_t err = nvs_open(STORAGE_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        /* Namespace ainda não criado equivale a chave não encontrada */
        return ESP_ERR_NVS_NOT_FOUND;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao abrir NVS (RO) para chave '%s': %s", key, esp_err_to_name(err));
        return err;
    }

    size_t required_len = 0U;
    err = nvs_get_blob(handle, key, NULL, &required_len);
    if (err != ESP_OK) {
        nvs_close(handle);
        return err;
    }

    if (required_len != expected_len) {
        ESP_LOGW(TAG, "Tamanho divergente para '%s': lido=%u esperado=%u",
                 key, (unsigned)required_len, (unsigned)expected_len);
        nvs_close(handle);
        return ESP_ERR_INVALID_SIZE;
    }

    err = nvs_get_blob(handle, key, out_blob, &required_len);
    nvs_close(handle);
    return err;
}

esp_err_t storage_nvs_init(void)
{
    if (s_nvs_initialized) {
        return ESP_OK;
    }

    if (s_nvs_mutex == NULL) {
        s_nvs_mutex = xSemaphoreCreateMutexStatic(&s_nvs_mutex_buf);
        if (s_nvs_mutex == NULL) {
            return ESP_ERR_INVALID_STATE;
        }
    }

    esp_err_t err = nvs_flash_init();
    if ((err == ESP_ERR_NVS_NO_FREE_PAGES) || (err == ESP_ERR_NVS_NEW_VERSION_FOUND)) {
        ESP_LOGW(TAG, "Particao NVS inconsistente/cheia (%s); apagando e reinicializando",
                 esp_err_to_name(err));
        esp_err_t erase_err = nvs_flash_erase();
        if (erase_err != ESP_OK) {
            ESP_LOGE(TAG, "Falha ao apagar particao NVS: %s", esp_err_to_name(erase_err));
            return erase_err;
        }
        err = nvs_flash_init();
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao inicializar NVS: %s", esp_err_to_name(err));
        return err;
    }

    s_nvs_initialized = true;
    ESP_LOGI(TAG, "NVS inicializada com sucesso (namespace '%s')", STORAGE_NVS_NAMESPACE);
    return ESP_OK;
}

esp_err_t storage_nvs_save_calib(const calib_blob_t *calib)
{
    if (calib == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_nvs_initialized || (s_nvs_mutex == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_nvs_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    memcpy(&s_calib_io_buf, calib, sizeof(calib_blob_t));
    s_calib_io_buf.magic = CALIB_BLOB_MAGIC;
    s_calib_io_buf.version = CALIB_BLOB_VERSION;
    s_calib_io_buf.crc32 = prv_calc_crc32(&s_calib_io_buf, offsetof(calib_blob_t, crc32));

    esp_err_t err = prv_nvs_write_blob(STORAGE_KEY_CALIB, &s_calib_io_buf, sizeof(calib_blob_t));
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Calibracao salva em NVS (%u bytes, CRC=0x%08lX)",
                 (unsigned)sizeof(calib_blob_t), (unsigned long)s_calib_io_buf.crc32);
    }

    (void)xSemaphoreGive(s_nvs_mutex);
    return err;
}

esp_err_t storage_nvs_load_calib(calib_blob_t *out_calib)
{
    if (out_calib == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_nvs_initialized || (s_nvs_mutex == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_nvs_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    esp_err_t err = prv_nvs_read_blob_exact(STORAGE_KEY_CALIB, &s_calib_io_buf, sizeof(calib_blob_t));
    if (err == ESP_OK) {
        if ((s_calib_io_buf.magic != CALIB_BLOB_MAGIC) ||
            (s_calib_io_buf.version != CALIB_BLOB_VERSION)) {
            ESP_LOGW(TAG, "Magic/versao de calibracao invalidos (magic=0x%08lX ver=%lu)",
                     (unsigned long)s_calib_io_buf.magic,
                     (unsigned long)s_calib_io_buf.version);
            err = ESP_ERR_INVALID_VERSION;
        } else {
            const uint32_t expected_crc =
                prv_calc_crc32(&s_calib_io_buf, offsetof(calib_blob_t, crc32));
            if (expected_crc != s_calib_io_buf.crc32) {
                ESP_LOGW(TAG, "CRC32 invalido na calibracao NVS (calc=0x%08lX lido=0x%08lX)",
                         (unsigned long)expected_crc,
                         (unsigned long)s_calib_io_buf.crc32);
                err = ESP_ERR_INVALID_CRC;
            } else {
                memcpy(out_calib, &s_calib_io_buf, sizeof(calib_blob_t));
            }
        }
    }

    (void)xSemaphoreGive(s_nvs_mutex);
    return err;
}

esp_err_t storage_nvs_save_maze(const maze_map_t *maze)
{
    if (maze == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if ((maze->size < 2U) || (maze->size > MAZE_MAX_SIZE)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_nvs_initialized || (s_nvs_mutex == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_nvs_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    /* Aloca buffer transitório em DRAM interna (8-bit acessível com cache desligado
     * durante escrita SPI Flash/NVS), evitando manter ~15 KB fixos em .bss. */
    maze_map_t *io_buf = (maze_map_t *)heap_caps_malloc(
        sizeof(maze_map_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (io_buf == NULL) {
        ESP_LOGE(TAG, "Sem DRAM interna transitória para salvar mapa (%u bytes)",
                 (unsigned)sizeof(maze_map_t));
        (void)xSemaphoreGive(s_nvs_mutex);
        return ESP_ERR_NO_MEM;
    }

    memcpy(io_buf, maze, sizeof(maze_map_t));
    io_buf->crc32 = prv_calc_crc32(io_buf, offsetof(maze_map_t, crc32));

    esp_err_t err = prv_nvs_write_blob(STORAGE_KEY_MAZE, io_buf, sizeof(maze_map_t));
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Mapa %ux%u salvo em NVS (%u bytes, CRC=0x%08lX)",
                 (unsigned)io_buf->size, (unsigned)io_buf->size,
                 (unsigned)sizeof(maze_map_t), (unsigned long)io_buf->crc32);
    }

    heap_caps_free(io_buf);
    (void)xSemaphoreGive(s_nvs_mutex);
    return err;
}

esp_err_t storage_nvs_load_maze(maze_map_t *out_maze)
{
    if (out_maze == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_nvs_initialized || (s_nvs_mutex == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_nvs_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    /* Aloca buffer transitório em DRAM interna para leitura e validação atômica do CRC. */
    maze_map_t *io_buf = (maze_map_t *)heap_caps_malloc(
        sizeof(maze_map_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (io_buf == NULL) {
        ESP_LOGE(TAG, "Sem DRAM interna transitória para carregar mapa (%u bytes)",
                 (unsigned)sizeof(maze_map_t));
        (void)xSemaphoreGive(s_nvs_mutex);
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = prv_nvs_read_blob_exact(STORAGE_KEY_MAZE, io_buf, sizeof(maze_map_t));
    if (err == ESP_OK) {
        const uint32_t expected_crc =
            prv_calc_crc32(io_buf, offsetof(maze_map_t, crc32));
        if (expected_crc != io_buf->crc32) {
            ESP_LOGW(TAG, "CRC32 invalido no mapa NVS (calc=0x%08lX lido=0x%08lX)",
                     (unsigned long)expected_crc,
                     (unsigned long)io_buf->crc32);
            err = ESP_ERR_INVALID_CRC;
        } else if ((io_buf->size < 2U) || (io_buf->size > MAZE_MAX_SIZE)) {
            ESP_LOGW(TAG, "Dimensao invalida no mapa NVS: size=%u", (unsigned)io_buf->size);
            err = ESP_ERR_INVALID_RESPONSE;
        } else {
            memcpy(out_maze, io_buf, sizeof(maze_map_t));
        }
    }

    heap_caps_free(io_buf);
    (void)xSemaphoreGive(s_nvs_mutex);
    return err;
}

/**
 * @brief Função auxiliar interna para remover uma chave específica da NVS com segurança.
 * @param[in] key Nome da chave NVS a apagar.
 * @param[in] desc Descrição legível do registro para mensagens de log.
 * @return `ESP_OK` em sucesso (inclusive quando a chave não existe), ou código de erro NVS.
 */
static esp_err_t prv_erase_key(const char *key, const char *desc)
{
    if (!s_nvs_initialized || (s_nvs_mutex == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_nvs_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    nvs_handle_t handle = 0U;
    esp_err_t err = nvs_open(STORAGE_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        (void)xSemaphoreGive(s_nvs_mutex);
        return ESP_OK;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao abrir NVS para apagar %s: %s", desc, esp_err_to_name(err));
        (void)xSemaphoreGive(s_nvs_mutex);
        return err;
    }

    err = nvs_erase_key(handle, key);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = ESP_OK;
    } else if (err == ESP_OK) {
        err = nvs_commit(handle);
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao apagar chave '%s': %s", key, esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "%s removido da NVS", desc);
    }

    nvs_close(handle);
    (void)xSemaphoreGive(s_nvs_mutex);
    return err;
}

esp_err_t storage_nvs_erase_calib(void)
{
    /* Remove tanto o layout atual (`calib_v3`) quanto eventual bloco legado (`calib_v2`). */
    (void)prv_erase_key(STORAGE_KEY_CALIB_OLD2, "Bloco legado calib_v2");
    return prv_erase_key(STORAGE_KEY_CALIB, "Bloco de calibracao");
}

esp_err_t storage_nvs_erase_maze(void)
{
    return prv_erase_key(STORAGE_KEY_MAZE, "Mapa");
}
