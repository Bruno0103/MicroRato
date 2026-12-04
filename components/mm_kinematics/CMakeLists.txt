# ==============================================================================
# Componente mm_kinematics — Autocalibração 3D e Estimador EKF/Espacial (MicroRato)
# ==============================================================================
# Contém:
# - imu_auto_calib: calibração automática em 4 fases (repouso, pulso linear +-50mm,
#   giro +-90 deg com OLS de braço de alavanca r_imu_m, ajuste Gauss-Newton das
#   curvas IR dos 3 APDS-9960 e persistência em NVS).
# - state_estimator: fusão sensorial a 1 kHz (EKF 6 estados com forma de Joseph,
#   compensação geométrica IR, derivada Savitzky-Golay e análise no domínio
#   espacial ds = 2,0 mm).

idf_component_register(
    SRCS
        "src/imu_math.c"
        "src/imu_auto_calib.c"
        "src/kinematics_fusion.c"
        "src/state_estimator.c"
    INCLUDE_DIRS "include"
    REQUIRES freertos esp_timer log mm_config mm_topic_bus mm_storage mm_drv_motors mm_ml_adaptive
)

# Exige padrão C17 (GNU17) estrito e habilita avisos rigorosos do compilador
target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu17 -Wall -Wextra)
