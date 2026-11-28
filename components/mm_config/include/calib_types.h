/**
 * @file calib_types.h
 * @brief Estruturas de dados de calibração física, inercial, óptica (IR) e
 *        cinemática persistidas em NVS para o robô MicroRato.
 */

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Palavra mágica ASCII "MMCB" (MicroMouse Calibration Blob) para validação NVS. */
#define CALIB_BLOB_MAGIC    0x4D4D4342UL

/** @brief Versão do layout binário de `calib_blob_t` (v2 inclui `gear_ratio_eff` e escalas L/R por roda). */
#define CALIB_BLOB_VERSION  2U

/** @brief Índices padrão do vetor `calib_blob_t::ir[3]` (alinhados com `ir_channel_t`). */
#define CALIB_IR_IDX_FRONT  0U
#define CALIB_IR_IDX_LEFT   1U
#define CALIB_IR_IDX_RIGHT  2U

/**
 * @brief Parâmetros da curva de calibração não-linear de um sensor IR APDS-9960.
 *
 * @details
 * Modelo físico direto de intensidade refletida em função da distância `d_mm`:
 * \f[
 *   P_{est} = \frac{\alpha}{(d_{mm} + d_0)^{\beta}} + c_{offset} + k_{amb} \cdot C_{raw} + p_{crosstalk}
 * \f]
 * E inversão utilizada em runtime para recuperar a distância `d_mm`:
 * \f[
 *   P_{eff} = \max\left(P_{raw} - c_{offset} - k_{amb} \cdot C_{raw} - p_{crosstalk},\ \epsilon\right),
 *   \qquad
 *   d_{mm} = \left(\frac{\alpha}{P_{eff}}\right)^{1/\beta} - d_0
 * \f]
 */
typedef struct {
    float alpha;       /**< Ganho óptico efetivo (potência do LED IR x refletância da parede) */
    float beta;        /**< Expoente de atenuação espacial (tipicamente próximo a 2.0) */
    float c_offset;    /**< Offset residual do conversor de proximidade em leitura escura */
    float d0_mm;       /**< Deslocamento efetivo do plano óptico do diodo em mm */
    float k_amb;       /**< Coeficiente de compensação pela luz ambiente (canal Clear/ALS) */
    float p_crosstalk; /**< Parcela fixa de crosstalk interno causada pela carenagem/janela */
} calib_ir_curve_t;

/**
 * @brief Bloco completo de calibração do robô armazenado de forma atômica na NVS.
 *
 * @note Antes de preencher manualmente uma instância para gravação, inicializar a
 *       estrutura com `memset(..., 0, sizeof(calib_blob_t))` para garantir que
 *       eventuais bytes de alinhamento (padding) não contenham lixo de pilha.
 * @note O campo `crc32` DEVE permanecer como último membro da estrutura, pois a
 *       verificação de integridade usa `offsetof(calib_blob_t, crc32)`.
 */
typedef struct {
    uint32_t magic;               /**< Deve ser igual a `CALIB_BLOB_MAGIC` */
    uint32_t version;             /**< Deve ser igual a `CALIB_BLOB_VERSION` */
    float R_imu_to_body[3][3];    /**< Matriz de rotação ortonormal 3x3 do chip IMU para o chassi (+X frente, +Y esq, +Z cima) */
    float gyro_bias[3];           /**< Bias estacionário do giroscópio nos eixos [X, Y, Z] em rad/s */
    float r_imu_m[3];             /**< Vetor alavanca do centro de rotação até a IMU em metros [rx, ry, rz] */
    float g_local;                /**< Aceleração gravitacional local medida na calibração estática (m/s²) */
    calib_ir_curve_t ir[3];       /**< Curvas calibradas dos 3 APDS-9960: [0]=Frontal, [1]=Esquerdo, [2]=Direito */
    float wheel_diam_mm;          /**< Diâmetro efetivo calibrado das rodas motrizes em mm */
    float gear_ratio_eff;         /**< Razão de redução efetiva medida para os motores N20 (nominal 20,5 ± 0,3) */
    float mm_per_count_left;      /**< Fator de escala linear individual da roda esquerda em mm/tick */
    float mm_per_count_right;     /**< Fator de escala linear individual da roda direita em mm/tick */
    float track_width_mm;         /**< Bitola efetiva calibrada entre rodas em mm */
    float mu_floor;               /**< Coeficiente de atrito pneu-piso estimado para limitar aceleração centrípeta */
    uint32_t crc32;               /**< CRC-32 IEEE 802.3 little-endian calculado até `offsetof(calib_blob_t, crc32)` */
} calib_blob_t;

#ifdef __cplusplus
}
#endif
