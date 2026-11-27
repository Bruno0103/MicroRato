# ==============================================================================
# Componente mm_ml_adaptive — Aprendizado Online RLS, Fuzzy-PID e Atrito
# ==============================================================================
# Fornece:
# - RLS 3x3 online por motor (lambda = 0,995) para feedforward dinâmico (Ks, Kv, Ka)
# - Controlador Fuzzy-PID adaptativo (9 regras triangulares)
# - Estimador online de atrito piso-pneu (mu_floor) e adaptação lenta de escala IR

idf_component_register(
    SRCS "src/ml_adaptive.c"
    INCLUDE_DIRS "include"
    REQUIRES log mm_config mm_topic_bus
    PRIV_REQUIRES freertos
)

# Exige padrão C17 (GNU17) estrito e habilita avisos rigorosos do compilador
target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu17 -Wall -Wextra)
