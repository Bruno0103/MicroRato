/**
 * @file hal_i2c_bus.h
 * @brief Interface HAL thread-safe para os barramentos I2C0 e I2C1 (SDA-Mux sem alocação).
 *
 * @details
 * Implementada sobre a API oficial `driver/i2c_master.h` do ESP-IDF v6.1.0:
 * - **I2C_NUM_0** (`PIN_I2C0_SDA` = GPIO21, `PIN_I2C0_SCL` = GPIO22, 400 kHz):
 *   barramento dedicado à IMU `LSM6DS3` e ao sensor infravermelho frontal `APDS-9960`.
 * - **I2C_NUM_1** (`PIN_I2C1_SCL` = GPIO23 compartilhado, `PIN_I2C1_SDA_LEFT` = GPIO5,
 *   `PIN_I2C1_SDA_RIGHT` = GPIO15, 400 kHz): implementa multiplexação temporal de SDA
 *   exclusivamente via GPIO Matrix (`esp_rom_gpio_connect_out_signal` / `in_signal`),
 *   sem realocar ou recriar instâncias `i2c_master_bus_handle_t` durante a execução.
 *
 * Todos os acessos são serializados por mutexes FreeRTOS estáticos (`s_i2c0_mutex`
 * e `s_i2c1_mutex`) com herança de prioridade, garantindo segurança entre núcleos SMP.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Canais lógicos do multiplexador SDA no barramento I2C1.
 */
typedef enum {
    HAL_I2C1_CH_LEFT  = 0, /**< Canal esquerdo conectado ao GPIO5 (`PIN_I2C1_SDA_LEFT`) */
    HAL_I2C1_CH_RIGHT = 1, /**< Canal direito conectado ao GPIO15 (`PIN_I2C1_SDA_RIGHT`) */
    HAL_I2C1_CH_COUNT = 2  /**< Quantidade total de canais SDA multiplexados em I2C1 */
} hal_i2c1_channel_t;

/**
 * @brief Descritor de dispositivo I2C acoplado ao barramento multiplexado I2C1.
 *
 * @note Permite que dois sensores com o mesmo endereço de 7 bits (`0x39`) sejam
 *       endereçados de forma transparente, chaveando automaticamente o pino SDA
 *       correspondente sob proteção de `s_i2c1_mutex` antes de cada transferência.
 */
typedef struct {
    i2c_master_dev_handle_t dev; /**< Handle do dispositivo criado pelo driver `i2c_master` */
    hal_i2c1_channel_t channel;  /**< Canal SDA físico ao qual o dispositivo pertence */
} hal_i2c1_dev_t;

/**
 * @brief Inicializa os barramentos `I2C_NUM_0` e `I2C_NUM_1` e suas primitivas estáticas.
 *
 * @details
 * Operação idempotente: chamadas subsequentes após inicialização bem-sucedida
 * retornam `ESP_OK`. Pré-configura ambos os pinos SDA do I2C1 em modo dreno-aberto
 * (`GPIO_MODE_INPUT_OUTPUT_OD`), nível lógico alto (`1`) e pull-ups/pull-downs
 * internos desabilitados, pois os módulos externos já possuem resistores de pull-up.
 *
 * @return `ESP_OK` em sucesso, ou código de erro do driver I2C/GPIO em caso de falha.
 */
esp_err_t hal_i2c_bus_init(void);

/**
 * @brief Adiciona um dispositivo escravo ao barramento `I2C_NUM_0`.
 *
 * @param[in]  addr_7bit Endereço I2C de 7 bits do dispositivo (sem bit R/W).
 * @param[in]  scl_hz    Frequência de clock desejada em Hz (ex.: `I2C0_FREQ_HZ`).
 * @param[out] out_dev   Recebe o handle `i2c_master_dev_handle_t` alocado.
 * @return `ESP_OK` em sucesso, `ESP_ERR_INVALID_ARG` ou `ESP_ERR_INVALID_STATE`.
 */
esp_err_t hal_i2c0_add_device(uint16_t addr_7bit, uint32_t scl_hz, i2c_master_dev_handle_t *out_dev);

/**
 * @brief Adiciona um dispositivo escravo a um canal SDA específico do barramento `I2C_NUM_1`.
 *
 * @param[in]  ch        Canal SDA do mux (`HAL_I2C1_CH_LEFT` ou `HAL_I2C1_CH_RIGHT`).
 * @param[in]  addr_7bit Endereço I2C de 7 bits do dispositivo (sem bit R/W).
 * @param[in]  scl_hz    Frequência de clock desejada em Hz (ex.: `I2C1_FREQ_HZ`).
 * @param[out] out_dev   Recebe o descritor `hal_i2c1_dev_t` preenchido.
 * @return `ESP_OK` em sucesso, `ESP_ERR_INVALID_ARG` ou `ESP_ERR_INVALID_STATE`.
 */
esp_err_t hal_i2c1_add_device(hal_i2c1_channel_t ch, uint16_t addr_7bit, uint32_t scl_hz, hal_i2c1_dev_t *out_dev);

/**
 * @brief Sonda um endereço de 7 bits no barramento `I2C_NUM_0` de forma thread-safe.
 *
 * @param[in] addr_7bit  Endereço I2C de 7 bits a testar.
 * @param[in] timeout_ms Tempo limite da transação em milissegundos.
 * @return `ESP_OK` se houver ACK, `ESP_ERR_NOT_FOUND` se houver NACK, ou `ESP_ERR_TIMEOUT`.
 */
esp_err_t hal_i2c0_probe(uint16_t addr_7bit, int timeout_ms);

/**
 * @brief Sonda um endereço de 7 bits em um canal específico do barramento `I2C_NUM_1`.
 *
 * @param[in] ch         Canal SDA alvo (`HAL_I2C1_CH_LEFT` ou `HAL_I2C1_CH_RIGHT`).
 * @param[in] addr_7bit  Endereço I2C de 7 bits a testar.
 * @param[in] timeout_ms Tempo limite da transação em milissegundos.
 * @return `ESP_OK` se houver ACK, `ESP_ERR_NOT_FOUND` se houver NACK, ou `ESP_ERR_TIMEOUT`.
 */
esp_err_t hal_i2c1_probe(hal_i2c1_channel_t ch, uint16_t addr_7bit, int timeout_ms);

/**
 * @brief Escreve 1 byte em um registrador de dispositivo no barramento `I2C_NUM_0`.
 *
 * @param[in] dev        Handle do dispositivo em `I2C_NUM_0`.
 * @param[in] reg        Endereço do registrador interno (8 bits).
 * @param[in] val        Valor de 8 bits a ser gravado.
 * @param[in] timeout_ms Tempo limite da transação em milissegundos.
 * @return `ESP_OK` em sucesso ou código de erro I2C.
 */
esp_err_t hal_i2c0_write_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val, int timeout_ms);

/**
 * @brief Envia um comando de 1 byte (sem payload adicional) no barramento `I2C_NUM_0`.
 *
 * @note Útil para registradores command-on-write como `PICLEAR (0xE5)` do APDS-9960.
 * @param[in] dev        Handle do dispositivo em `I2C_NUM_0`.
 * @param[in] cmd        Byte de comando/registrador a transmitir.
 * @param[in] timeout_ms Tempo limite da transação em milissegundos.
 * @return `ESP_OK` em sucesso ou código de erro I2C.
 */
esp_err_t hal_i2c0_write_cmd(i2c_master_dev_handle_t dev, uint8_t cmd, int timeout_ms);

/**
 * @brief Lê `len` bytes consecutivos a partir de `reg` em um dispositivo no `I2C_NUM_0`.
 *
 * @param[in]  dev        Handle do dispositivo em `I2C_NUM_0`.
 * @param[in]  reg        Endereço inicial do registrador (8 bits).
 * @param[out] buf        Buffer de destino com capacidade mínima de `len` bytes.
 * @param[in]  len        Quantidade de bytes a ler (>= 1).
 * @param[in]  timeout_ms Tempo limite da transação em milissegundos.
 * @return `ESP_OK` em sucesso ou código de erro I2C.
 */
esp_err_t hal_i2c0_read_regs(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *buf, size_t len, int timeout_ms);

/**
 * @brief Lê `len` bytes diretamente do barramento `I2C_NUM_0` sem escrever endereço de registrador.
 *
 * @details
 * Útil em conjunto com `hal_i2c0_write_cmd()` para executar leituras separadas por
 * condição `STOP + START` ("split read") em dispositivos I2C que não toleram
 * `Repeated START` em determinadas frequências ou estados internos.
 *
 * @param[in]  dev        Handle do dispositivo em `I2C_NUM_0`.
 * @param[out] buf        Buffer de destino com capacidade mínima de `len` bytes.
 * @param[in]  len        Quantidade de bytes a ler (>= 1).
 * @param[in]  timeout_ms Tempo limite da transação em milissegundos.
 * @return `ESP_OK` em sucesso ou código de erro I2C.
 */
esp_err_t hal_i2c0_read_raw(i2c_master_dev_handle_t dev, uint8_t *buf, size_t len, int timeout_ms);

/**
 * @brief Alias semântico para leitura em rajada (burst) no barramento `I2C_NUM_0`.
 *
 * @param[in]  dev        Handle do dispositivo em `I2C_NUM_0`.
 * @param[in]  start_reg  Registrador inicial da rajada.
 * @param[out] buf        Buffer de destino.
 * @param[in]  len        Tamanho da leitura em bytes.
 * @param[in]  timeout_ms Tempo limite da transação em milissegundos.
 * @return `ESP_OK` em sucesso ou código de erro I2C.
 */
esp_err_t hal_i2c0_burst_read(i2c_master_dev_handle_t dev, uint8_t start_reg, uint8_t *buf, size_t len, int timeout_ms);

/**
 * @brief Escreve 1 byte em um registrador de dispositivo no barramento multiplexado `I2C_NUM_1`.
 *
 * @param[in] dev        Descritor `hal_i2c1_dev_t` (contém handle e canal SDA).
 * @param[in] reg        Endereço do registrador interno (8 bits).
 * @param[in] val        Valor de 8 bits a ser gravado.
 * @param[in] timeout_ms Tempo limite da transação em milissegundos.
 * @return `ESP_OK` em sucesso ou código de erro I2C.
 */
esp_err_t hal_i2c1_write_reg(const hal_i2c1_dev_t *dev, uint8_t reg, uint8_t val, int timeout_ms);

/**
 * @brief Envia um comando de 1 byte no barramento multiplexado `I2C_NUM_1`.
 *
 * @param[in] dev        Descritor `hal_i2c1_dev_t` (contém handle e canal SDA).
 * @param[in] cmd        Byte de comando/registrador a transmitir.
 * @param[in] timeout_ms Tempo limite da transação em milissegundos.
 * @return `ESP_OK` em sucesso ou código de erro I2C.
 */
esp_err_t hal_i2c1_write_cmd(const hal_i2c1_dev_t *dev, uint8_t cmd, int timeout_ms);

/**
 * @brief Lê `len` bytes consecutivos a partir de `reg` em um dispositivo no `I2C_NUM_1`.
 *
 * @param[in]  dev        Descritor `hal_i2c1_dev_t` (contém handle e canal SDA).
 * @param[in]  reg        Endereço inicial do registrador (8 bits).
 * @param[out] buf        Buffer de destino com capacidade mínima de `len` bytes.
 * @param[in]  len        Quantidade de bytes a ler (>= 1).
 * @param[in]  timeout_ms Tempo limite da transação em milissegundos.
 * @return `ESP_OK` em sucesso ou código de erro I2C.
 */
esp_err_t hal_i2c1_read_regs(const hal_i2c1_dev_t *dev, uint8_t reg, uint8_t *buf, size_t len, int timeout_ms);

/**
 * @brief Executa leitura em rajada (burst) no barramento multiplexado `I2C_NUM_1`.
 *
 * @param[in]  dev        Descritor `hal_i2c1_dev_t`.
 * @param[in]  start_reg  Registrador inicial da rajada.
 * @param[out] buf        Buffer de destino.
 * @param[in]  len        Tamanho da leitura em bytes.
 * @param[in]  timeout_ms Tempo limite da transação em milissegundos.
 * @return `ESP_OK` em sucesso ou código de erro I2C.
 */
esp_err_t hal_i2c1_burst_read(const hal_i2c1_dev_t *dev, uint8_t start_reg, uint8_t *buf, size_t len, int timeout_ms);

/**
 * @brief Executa recuperação do barramento `I2C_NUM_0` após travamento ou timeouts consecutivos.
 *
 * @details Chama `i2c_master_bus_reset()` sob proteção de `s_i2c0_mutex`, reiniciando
 *          a máquina de estados do periférico e emitindo sequência de desbloqueio no SCL.
 * @return `ESP_OK` em sucesso ou código de erro.
 */
esp_err_t hal_i2c0_recover_bus(void);

/**
 * @brief Executa recuperação completa do barramento multiplexado `I2C_NUM_1`.
 *
 * @details
 * Além de chamar `i2c_master_bus_reset()` sob proteção de `s_i2c1_mutex`, garante
 * desbloqueio de `GPIO5` e `GPIO15`, restaura ambos em estado ocioso dreno-aberto
 * (HIGH com `SIG_GPIO_OUT_IDX`) e invalida obrigatoriamente `s_active_sda = GPIO_NUM_NC`,
 * forçando uma reconexão limpa na próxima transação.
 *
 * @return `ESP_OK` em sucesso ou código de erro.
 */
esp_err_t hal_i2c1_recover_bus(void);

#ifdef __cplusplus
}
#endif
