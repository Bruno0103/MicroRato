# ==============================================================================
# Componente mm_storage — Persistência em NVS com verificação CRC32 (ESP-IDF v6.1)
# ==============================================================================
# Utiliza nvs_flash para armazenar blobs binários de calibração e mapa do labirinto,
# validados via esp_rom_crc32_le() de esp_rom_crc.h.

idf_component_register(
    SRCS "src/storage_nvs.c"
    INCLUDE_DIRS "include"
    REQUIRES nvs_flash esp_rom mm_config log
    PRIV_REQUIRES freertos heap
)

# Força padrão C17 (GNU17) estrito neste componente.
target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu17)
