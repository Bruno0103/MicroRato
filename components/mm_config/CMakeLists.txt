# ==============================================================================
# Componente mm_config — Contratos, pinos, parâmetros físicos e tipos globais
# ==============================================================================
# Componente puramente de cabeçalhos (header-only / INTERFACE library).
# Expõe esp_driver_gpio para fornecer gpio_num_t (soc/gpio_num.h) em board_pins.h.

idf_component_register(
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_gpio
)
