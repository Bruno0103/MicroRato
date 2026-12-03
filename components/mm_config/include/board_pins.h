/**
 * @file board_pins.h
 * @brief Mapeamento definitivo de pinos (pinout) da placa Waveshare
 * ESP32-DEV-KIT-XX com módulo ESP32-WROVER-E (16 MB Flash / 8 MB PSRAM) para o
 * robô MicroRato.
 *
 * @details
 * Este arquivo centraliza todas as atribuições físicas de GPIOs, barramentos
 * I2C, entradas de encoders em quadratura (PCNT), saídas PWM de controle do
 * driver de motores e canais opcionais de telemetria/falha.
 *
 * @warning RESTRIÇÕES CRÍTICAS DE HARDWARE (ESP32-WROVER-E):
 * - **GPIO6 a GPIO11 (PROIBIDOS)**: Conectados internamente ao barramento SPI
 * da memória Flash QIO (SD_CLK, SD_CMD, SD_DATA0..3). Qualquer reconfiguração
 *   causa travamento imediato de execução (cache/XiP crash).
 * - **GPIO16 e GPIO17 (PROIBIDOS)**: Reservados exclusivamente no módulo
 *   ESP32-WROVER-E para o barramento da PSRAM Quad a 80 MHz (PSRAM_CS /
 * PSRAM_CLK). Nunca utilizar como GPIO de uso geral.
 * - **GPIO12 (PROIBIDO - MTDI Strapping)**: Pino de strapping que define a
 * tensão interna `VDD_SDIO` no reset (LOW = 3,3 V, HIGH = 1,8 V). A Flash e a
 * PSRAM do WROVER-E operam em 3,3 V; se GPIO12 for puxado para HIGH durante o
 * boot, a Flash não inicializa e o chip falha no boot.
 * - **GPIO34 a GPIO39 (SOMENTE ENTRADA)**: Pinos input-only sem drivers de
 * saída e SEM resistores internos de pull-up ou pull-down. Exigem pull-up
 * externo se conectados a sinais open-drain (ex.: nFAULT).
 */

#pragma once

#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. Interface Homem-Máquina Onboard (Botão e LED RGB Endereçável)
 * ========================================================================== */

/**
 * @brief Botão onboard Key1 (ativo em nível LOW).
 * @note Possui resistor de pull-up externo (R10) na placa Waveshare.
 *       Também atua como pino de strapping BOOT no reset (LOW entra em
 * download); em operação normal pós-boot pode ser lido livremente como entrada
 * digital.
 */
#define PIN_BTN_BOOT GPIO_NUM_0

/**
 * @brief LED RGB endereçável onboard XL-0807RGBC-WS2812B (conectado via
 * resistor R1).
 * @note Acionado por protocolo single-wire de 800 kHz via periférico RMT TX
 * (ESP-IDF v6.1).
 */
#define PIN_RGB_WS2812 GPIO_NUM_27

/* ============================================================================
 * 2. Barramento I2C0 — Sensor Frontal e Unidade Inercial (IMU) @ 400 kHz
 * ========================================================================== */

/** @brief Linha de dados SDA do barramento I2C0 (APDS9960_FRONT 0x39 + LSM6DS3
 * 0x6A/0x6B). */
#define PIN_I2C0_SDA GPIO_NUM_21

/** @brief Linha de clock SCL do barramento I2C0 @ 400 kHz (Fast-Mode). */
#define PIN_I2C0_SCL GPIO_NUM_22

/** @brief Frequência nominal do barramento I2C0 em Hz (400 kHz Fast-Mode). */
#define I2C0_FREQ_HZ 400000U

/* ============================================================================
 * 3. Barramento I2C1 — Sensores Laterais via SDA-Mux em GPIO Matrix @ 400 kHz
 * ========================================================================== */

/**
 * @brief Linha de clock SCL compartilhada do barramento I2C1 @ 400 kHz.
 * @note Compartilhada entre APDS9960_LEFT e APDS9960_RIGHT, pois ambos possuem
 * o mesmo endereço fixo 0x39 e são selecionados chaveando dinamicamente o sinal
 *       SDA na GPIO Matrix do ESP32 antes de cada transação I2C.
 */
#define PIN_I2C1_SCL GPIO_NUM_23

/**
 * @brief Linha SDA dedicada ao sensor lateral esquerdo (APDS9960_LEFT @ 0x39).
 * @note Possui pull-up externo I2C (tipicamente 2,2 kOhm..4,7 kOhm para 3,3 V),
 *       mantendo nível estável no boot (GPIO5 é strapping de timing SDIO
 * slave).
 */
#define PIN_I2C1_SDA_LEFT GPIO_NUM_5

/**
 * @brief Linha SDA dedicada ao sensor lateral direito (APDS9960_RIGHT @ 0x39).
 * @note GPIO15 (MTDO strapping: nível HIGH no boot mantém log padrão da ROM
 * UART0; o pull-up externo do barramento I2C garante estado HIGH no reset).
 */
#define PIN_I2C1_SDA_RIGHT GPIO_NUM_15

/** @brief Frequência nominal do barramento I2C1 em Hz (400 kHz Fast-Mode). */
#define I2C1_FREQ_HZ 400000U

/** @brief Endereço I2C de 7 bits fixo do sensor de proximidade/ALS APDS-9960.
 */
#define I2C_ADDR_APDS9960 0x39U

/** @brief Endereço I2C de 7 bits da IMU LSM6DS3 quando pino SA0/SDO = GND. */
#define I2C_ADDR_LSM6DS3_LOW 0x6AU

/** @brief Endereço I2C de 7 bits da IMU LSM6DS3 quando pino SA0/SDO = VDDIO. */
#define I2C_ADDR_LSM6DS3_HIGH 0x6BU

/* ============================================================================
 * 4. Encoders Magnéticos em Quadratura (Unidades PCNT do ESP32)
 * ========================================================================== */

/**
 * @brief Canal A do encoder do motor esquerdo (entrada PCNT Unidade 0).
 * @note Fases A/B invertidas na montagem espelhada (`GPIO13`/`GPIO14`), somadas à
 *       inversão lógica configurável em `ENC_LEFT_DIR_SIGN` (`robot_params.h`) para
 *       compensar a redução N20 100:1 e garantir contagem positiva no sentido frontal (+X).
 */
#define PIN_ENC_L_A GPIO_NUM_13

/**
 * @brief Canal B do encoder do motor esquerdo (entrada PCNT Unidade 0).
 * @note GPIO14 é pino TMS (JTAG) com pull-up interno fraco no boot; o estágio
 *       push-pull ou coletor-aberto com pull-up do sensor Hall do N20 não
 *       conflita com o boot normal da Flash.
 */
#define PIN_ENC_L_B GPIO_NUM_14

/**
 * @brief Canal A do encoder do motor direito (entrada PCNT Unidade 1).
 * @note Validado em bancada em `GPIO18`/`GPIO19`, com compensação de sentido da
 *       nova caixa de redução 100:1 aplicada logicamente via `ENC_RIGHT_DIR_SIGN`
 *       (`robot_params.h`), mantendo contagem positiva no sentido frontal (+X).
 */
#define PIN_ENC_R_A GPIO_NUM_18

/** @brief Canal B do encoder do motor direito (entrada PCNT Unidade 1). */
#define PIN_ENC_R_B GPIO_NUM_19

/* ============================================================================
 * 5. Driver de Motores Dual Ponte-H (DRV8833 / Equivalente PWM)
 * ========================================================================== */

/**
 * @brief Entrada AIN1 do driver (controle PWM motor esquerdo, sentido
 *        direto/freio).
 * @note Polaridade base AIN1/AIN2 (`GPIO25`/`GPIO33`) combinada com o multiplicador
 *       lógico `MOTOR_LEFT_DIR_SIGN` (`robot_params.h`) para a caixa N20 100:1,
 *       garantindo avanço frontal (+X) quando o firmware comanda `u_left > 0`.
 */
#define PIN_DRV_AIN1 GPIO_NUM_25

/** @brief Entrada AIN2 do driver (controle PWM motor esquerdo, sentido
 * reverso/freio). */
#define PIN_DRV_AIN2 GPIO_NUM_33

/**
 * @brief Entrada BIN1 do driver (controle PWM motor direito, sentido
 *        direto/freio).
 * @note Polaridade base BIN1/BIN2 (`GPIO26`/`GPIO32`) combinada com o multiplicador
 *       lógico `MOTOR_RIGHT_DIR_SIGN` (`robot_params.h`) para a caixa N20 100:1,
 *       garantindo avanço frontal (+X) quando o firmware comanda `u_right > 0`.
 */
#define PIN_DRV_BIN1 GPIO_NUM_26

/** @brief Entrada BIN2 do driver (controle PWM motor direito, sentido
 * reverso/freio). */
#define PIN_DRV_BIN2 GPIO_NUM_32

/**
 * @brief Pino nSLEEP do driver de motores (ativo HIGH = habilitado, LOW =
 * sleep/Hi-Z).
 * @note Deve ser inicializado explicitamente em nível LOW antes da habilitação
 * do PWM para impedir movimento espúrio na energização; recomenda-se pull-down
 * externo de 10 kOhm.
 */
#define PIN_DRV_NSLEEP GPIO_NUM_4

/* ============================================================================
 * 6. Canais Opcionais de Diagnóstico e Supervisão (Input-Only)
 * ========================================================================== */

/**
 * @brief Entrada analógica opcional para leitura da tensão da bateria
 * (ADC1_CH7).
 * @note GPIO35 é input-only sem pull-up/down interno. Conectar via divisor
 *       resistivo compatível com faixa segura do ADC1 (<= 2,45 V com atenuação
 * 11/12 dB).
 */
#define PIN_BAT_ADC_OPT GPIO_NUM_35

/**
 * @brief Entrada digital opcional para sinal de falha open-drain nFAULT do
 * driver.
 * @note GPIO36 (SENSOR_VP) é input-only e NÃO possui resistor pull-up interno;
 *       exige pull-up externo para 3,3 V caso conectado. Observar errata ESP32
 *       GPIO-3.11 ao utilizar interrupções em GPIO36 simultaneamente ao ADC1.
 */
#define PIN_DRV_NFAULT_OPT GPIO_NUM_36

#ifdef __cplusplus
}
#endif
