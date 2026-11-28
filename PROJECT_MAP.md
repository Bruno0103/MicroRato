# PROJECT_MAP — Firmware Micromouse MicroRato (X TUR — UFU 2026)

> **Propósito:** Mapa técnico definitivo de arquitetura, contratos, pinout, barramento Pub/Sub, tarefas FreeRTOS, uso de memória e índice completo arquivo-a-arquivo (`24` headers `.h` + `19` fontes `.c` + `18` `CMakeLists.txt` + configuração raiz). Use este documento como fonte primária antes de abrir arquivos-fonte.

---

## 1. Visão Geral, Build e Recursos

- **Alvo de Hardware:** `esp32` — módulo `ESP32-WROVER-E` (16 MB Flash QIO @ 80 MHz, 8 MB PSRAM Quad @ 80 MHz, CPU Dual-Core Xtensa LX6 @ 240 MHz) sobre placa `Waveshare ESP32-DEV-KIT-XX`.
- **Framework e Padrão:** `ESP-IDF v6.1.0` com C17 (`-std=gnu17`) e avisos rigorosos (`-Wall -Wextra`).
- **Regulamento e Plataforma Eletromecânica:** Torneio **X TUR (UFU 2026)** — célula nominal `180,0 mm`, parede `15,0 × 60,0 mm`, vão livre nominal `165,0 mm`, tolerância construtiva `±30,0 mm`, robô `<= 160,0 mm` (`136,2 × 103,1 mm` em CAD Fusion 360), budgets `90 s` (6×6) / `240 s` (16×16) / teto total `600 s` (`10 min`), trem de força **2× N20 6 V 750 RPM** (`20,5 ± 0,3 : 1`, encoder `7 PPR` 4× `~574 CPR`, rodas `Ø65–68 mm` nominal `66,5 mm`, bitola `111,2 mm`), bateria **2S 18650** (`7,4–8,4 V`), driver **DRV8833** (`1,5 A RMS / 2,0 A` pico com limitador EMF `1,45 A`), zero comunicação sem fio (`CONFIG_BT_ENABLED=n`, sem Wi-Fi).

### Comandos Oficiais de Build e Análise (PowerShell)

```powershell
. 'A:\Program\esp\tools\Microsoft.v6.1.PowerShell_profile.ps1'; idf.py set-target esp32; idf.py build; idf.py size
```

- Caso `sdkconfig.defaults` seja alterado e já exista um `sdkconfig` antigo na raiz, remova o `sdkconfig` anterior antes de `idf.py set-target esp32`.
- Para inspeção por componente: `idf.py size-components` (`esp_idf_size --archives --format csv`).

### Tabela de Partições (`partitions.csv` — Flash 16 MB)

| Nome | Tipo | SubTipo | Offset | Tamanho | Uso |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `nvs` | `data` | `nvs` | `0x9000` | `0x20000` (128 KB) | Bloco `calib_blob_t` (`calib_v2`) e mapa `maze_map_t` (`maze_v1`) em namespace `"micromouse"` |
| `phy_init` | `data` | `phy` | auto | `0x1000` (4 KB) | Dados padrão de inicialização PHY |
| `factory` | `app` | `factory` | `0x30000` | `4M` (4 MB) | Binário principal do firmware `MicroRato` |
| `coredump` | `data` | `coredump` | auto | `64K` (64 KB) | Dump automático pós-falha em Flash |

### Flags Críticos (`sdkconfig.defaults`)

- **CPU/Flash:** `CONFIG_IDF_TARGET="esp32"`, `CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240=y`, `CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y`, `CONFIG_ESPTOOLPY_FLASHMODE_QIO=y`, `CONFIG_ESPTOOLPY_FLASHFREQ_80M=y`, `CONFIG_COMPILER_OPTIMIZATION_PERF=y` (`-O2`).
- **PSRAM:** `CONFIG_SPIRAM=y`, `CONFIG_SPIRAM_MODE_QUAD=y`, `CONFIG_SPIRAM_SPEED_80M=y`, `CONFIG_SPIRAM_USE_MALLOC=y`, `CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=4096`, `CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY=y`.
- **RTOS / Timers:** `CONFIG_FREERTOS_HZ=1000` (tick 1 ms), `CONFIG_FREERTOS_UNICORE=n` (SMP dual-core), `CONFIG_FREERTOS_CHECK_STACKOVERFLOW_CANARY=y`, `CONFIG_ESP_TIMER_SUPPORTS_ISR_DISPATCH_METHOD=y`.
- **Diagnóstico / Console / RF:** `CONFIG_PARTITION_TABLE_CUSTOM=y` (`partitions.csv`), `CONFIG_ESP_TASK_WDT_TIMEOUT_S=5`, `CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH=y`, `CONFIG_BT_ENABLED=n`, `CONFIG_ESP_CONSOLE_UART_CUSTOM=y`, `CONFIG_ESP_CONSOLE_UART_CUSTOM_NUM_0=y`, `CONFIG_ESP_CONSOLE_UART_BAUDRATE=921600`.

### Métricas Reais de Memória (`idf.py size` / `esp_idf_size` — Build Aprovado)

- **Total image size:** `384.000 bytes` (**0 erros**, **0 warnings** sob `-std=gnu17 -Wall -Wextra`).
- **DRAM Estática:** `81.934 / 180.736 bytes` (**`45,33%`**, `98.802 bytes` livres) — `.bss`: `69.144 B` (`38,26%`), `.data`: `12.790 B` (`7,08%`). Meta `< 55%` atendida.
- **IRAM:** `57.815 / 131.072 bytes` (**`44,11%`**, `73.257 bytes` livres) — `.text`: `56.787 B` (`43,33%`), `.vectors`: `1.028 B` (`0,78%`). Meta `< 50%` atendida.
- **Flash Code (`.text`):** `229.623 bytes` | **Flash Data:** `83.732 bytes` (`.rodata`: `83.460 B`, `.appdesc`: `256 B`, `.tdata`: `16 B`).
- **SPI DRAM (PSRAM `.ext_ram.bss`):** `50.736 bytes` (`libmm_maze_solver.a`: `23.064 B`, `libmm_supervisor.a`: `19.480 B`, `libmm_console_viz.a`: `8.192 B`).
- **RTC SLOW:** `64 / 8.192 bytes` (`0,78%`).

#### Consumo por Componente `mm_*` (`esp_idf_size --archives --format csv`)

| Arquivo | Total (B) | DRAM (B) | IRAM (B) | Flash Code (B) | Flash Data (B) | SPI DRAM (B) |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| `libmm_supervisor.a` | 44.693 | 11.125 | 0 | 14.028 | 60 | 19.480 |
| `libmm_maze_solver.a` | 28.435 | 98 | 0 | 5.265 | 8 | 23.064 |
| `libmm_kinematics.a` | 26.505 | 7.608 | 0 | 18.837 | 60 | 0 |
| `libmm_topic_bus.a` | 23.301 | 20.209 | 0 | 3.092 | 0 | 0 |
| `libmm_console_viz.a` | 21.596 | 4.809 | 0 | 8.595 | 0 | 8.192 |
| `libmm_maze_map.a` | 11.390 | 4.234 | 0 | 7.132 | 24 | 0 |
| `libmm_trajectory.a` | 9.944 | 0 | 0 | 9.896 | 48 | 0 |
| `libmm_drv_motors.a` | 9.532 | 4.067 | 0 | 5.090 | 375 | 0 |
| `libmm_drv_apds9960.a` | 9.256 | 4.521 | 0 | 4.622 | 113 | 0 |
| `libmm_motion_ctrl.a` | 7.480 | 197 | 0 | 7.259 | 24 | 0 |
| `libmm_hmi.a` | 7.272 | 3.817 | 138 | 3.195 | 122 | 0 |
| `libmm_drv_lsm6ds3.a` | 6.742 | 4.225 | 29 | 2.409 | 79 | 0 |
| `libmm_hal_i2c.a` | 3.738 | 200 | 0 | 3.342 | 196 | 0 |
| `libmm_ml_adaptive.a` | 3.624 | 152 | 0 | 3.340 | 132 | 0 |
| `libmm_storage.a` | 1.820 | 261 | 0 | 1.559 | 0 | 0 |
| `libmain.a` | 1.465 | 0 | 0 | 1.465 | 0 | 0 |

---

## 2. Grafo DAG de Dependências CMake

Fluxo estritamente acíclico em 4 camadas (`mm_config` na base, `mm_supervisor`/`main` no topo):

| Componente | Tipo | `REQUIRES` | `PRIV_REQUIRES` |
| :--- | :--- | :--- | :--- |
| `mm_config` | Header-only | `esp_driver_gpio` | — |
| `mm_topic_bus` | Static lib | `freertos`, `esp_timer`, `mm_config` | — |
| `mm_storage` | Static lib | `nvs_flash`, `esp_rom`, `mm_config`, `log` | `freertos`, `heap` |
| `mm_hal_i2c` | Static lib | `esp_driver_i2c`, `esp_driver_gpio`, `esp_rom`, `soc`, `freertos`, `log`, `mm_config` | — |
| `mm_drv_apds9960` | Static lib | `mm_hal_i2c`, `mm_topic_bus`, `mm_config`, `esp_timer`, `freertos`, `log` | — |
| `mm_drv_lsm6ds3` | Static lib | `mm_hal_i2c`, `mm_drv_apds9960`, `mm_topic_bus`, `mm_config`, `esp_timer`, `freertos`, `log` | — |
| `mm_drv_motors` | Static lib | `esp_driver_mcpwm`, `esp_driver_pcnt`, `esp_driver_gpio`, `esp_timer`, `freertos`, `log`, `mm_config`, `mm_topic_bus` | — |
| `mm_hmi` | Static lib | `esp_driver_rmt`, `esp_driver_gpio`, `esp_timer`, `freertos`, `log`, `mm_config`, `mm_topic_bus` | — |
| `mm_kinematics` | Static lib | `freertos`, `esp_timer`, `log`, `mm_config`, `mm_topic_bus`, `mm_storage`, `mm_drv_motors` | — |
| `mm_ml_adaptive` | Static lib | `log`, `mm_config`, `mm_topic_bus` | `freertos` |
| `mm_motion_ctrl` | Static lib | `freertos`, `esp_timer`, `log`, `mm_config`, `mm_topic_bus`, `mm_drv_motors`, `mm_ml_adaptive`, `mm_kinematics` | — |
| `mm_maze_map` | Static lib | `freertos`, `esp_timer`, `log`, `mm_config`, `mm_topic_bus` | — |
| `mm_maze_solver` | Static lib | `log`, `mm_config`, `mm_maze_map` | `freertos` |
| `mm_trajectory` | Static lib | `log`, `mm_config`, `mm_maze_map`, `mm_maze_solver` | — |
| `mm_console_viz` | Static lib | `freertos`, `esp_timer`, `log`, `mm_config`, `mm_topic_bus` | — |
| `mm_supervisor` | Static lib | `freertos`, `esp_timer`, `log`, `mm_config`, `mm_topic_bus`, `mm_storage`, `mm_drv_apds9960`, `mm_drv_motors`, `mm_hmi`, `mm_kinematics`, `mm_ml_adaptive`, `mm_motion_ctrl`, `mm_maze_map`, `mm_maze_solver`, `mm_trajectory`, `mm_console_viz` | — |
| `main` | App entry | `freertos`, `esp_timer`, `esp_psram`, `nvs_flash`, `log` + todos os 16 `mm_*` | — |

---

## 3. Pinout e Barramentos (`board_pins.h`)

| Macro (`board_pins.h`) | GPIO | Periférico / Função | Notas de Hardware / Segurança |
| :--- | :--- | :--- | :--- |
| `PIN_BTN_BOOT` | `GPIO_NUM_0` | Botão Key1 (ativo LOW) | Pull-up externo `R10` onboard + pull-up interno; strapping BOOT |
| `PIN_RGB_WS2812` | `GPIO_NUM_27` | RMT TX (`XL-0807RGBC-WS2812B` via `R1`) | **Exclusivo WS2812B** (`10 MHz`, ordem `GRB`, brilho teto `25%`) |
| `PIN_I2C0_SDA` | `GPIO_NUM_21` | `I2C_NUM_0` SDA @ `400 kHz` | `APDS9960_FRONT (0x39)` + `LSM6DS3 (0x6A/0x6B)`; pull-ups externos |
| `PIN_I2C0_SCL` | `GPIO_NUM_22` | `I2C_NUM_0` SCL @ `400 kHz` | `glitch_ignore_cnt = 7`, `enable_internal_pullup = false` |
| `PIN_I2C1_SCL` | `GPIO_NUM_23` | `I2C_NUM_1` SCL compartilhado @ `400 kHz` | Compartilhado entre `APDS9960_LEFT` e `APDS9960_RIGHT` |
| `PIN_I2C1_SDA_LEFT` | `GPIO_NUM_5` | `I2C_NUM_1` SDA Esquerdo (`0x39`) | SDA-Mux via GPIO Matrix; pull-up externo (mantém HIGH no reset) |
| `PIN_I2C1_SDA_RIGHT` | `GPIO_NUM_15` | `I2C_NUM_1` SDA Direito (`0x39`) | SDA-Mux via GPIO Matrix; pull-up externo (MTDO strapping HIGH) |
| `PIN_ENC_L_A` / `PIN_ENC_L_B` | `GPIO_NUM_13` / `14` | PCNT Unit 0 (Encoder Esq. 4×) | Fases invertidas A/B (espelhamento lado esq., glitch `1000 ns`, `+` p/ frente) |
| `PIN_ENC_R_A` / `PIN_ENC_R_B` | `GPIO_NUM_18` / `19` | PCNT Unit 1 (Encoder Dir. 4×) | Validado em bancada (roda dir., pull-up interno, glitch `1000 ns`, `+` p/ frente) |
| `PIN_DRV_AIN1` / `PIN_DRV_AIN2` | `GPIO_NUM_25` / `33` | MCPWM G0 Oper 0 (Motor Esquerdo) | `25 kHz` (`20 MHz / 800 ticks`), polaridade invertida `25/33` p/ espelhamento |
| `PIN_DRV_BIN1` / `PIN_DRV_BIN2` | `GPIO_NUM_26` / `32` | MCPWM G0 Oper 1 (Motor Direito) | Validado em bancada (`BIN1/2=26/32`, sem conflito com I2C/RGB, Slow Decay) |
| `PIN_DRV_NSLEEP` | `GPIO_NUM_4` | Saída `nSLEEP` DRV8833 (ativo HIGH) | Inicializado em **LOW** antes do MCPWM para evitar pulso espúrio |
| `PIN_BAT_ADC_OPT` | `GPIO_NUM_35` | Opcional: ADC1_CH7 bateria | Input-only (sem pull-up/down interno) |
| `PIN_DRV_NFAULT_OPT` | `GPIO_NUM_36` | Opcional: `nFAULT` open-drain | Input-only (exige pull-up externo se usado; errata GPIO-3.11) |

> **Pinos Proibidos (0 usos funcionais no firmware):** `GPIO6..11` (Flash SPI QIO), `GPIO16..17` (PSRAM Quad do WROVER-E) e `GPIO12` (strapping `MTDI` para `VDD_SDIO` 3,3 V).
> **Resolução `GPIO27` / `GPIO32` / `GPIO4` e Sentido Frontal:** `PIN_RGB_WS2812` em `GPIO_NUM_27`, `PIN_DRV_NSLEEP` em `GPIO_NUM_4`, Encoder Esquerdo em `GPIO13/14`, Encoder Direito em `GPIO18/19`, `PIN_DRV_AIN1/2` em `GPIO25/33` e `PIN_DRV_BIN1/2` em `GPIO26/32` para avanço frontal (`+X`) com `u > 0`.

---

## 4. Barramento Pub/Sub (`mm_topic_bus`)

Todas as filas são criadas estaticamente em DRAM BSS via `xQueueCreateStatic()` e protegidas sem alocação dinâmica.

| Tópico | Struct (`topic_types.h`) | Mecanismo | `TOPIC_BIT_*` | Publicadores | Consumidores |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `ODOM_RAW` | `msg_odom_raw_t` | Mailbox 1 (`Overwrite`/`Peek`) | `TOPIC_BIT_ODOM_RAW` (`1<<0`) | `task_odom_pcnt` (`drv_encoder_pcnt`) | `task_state_est`, `task_motion_ctrl`, `imu_auto_calib_run` |
| `IMU_RAW` | `msg_imu_raw_t` | Mailbox 1 (`Overwrite`/`Peek`) | `TOPIC_BIT_IMU_RAW` (`1<<1`) | `task_i2c0_imu_front` (`drv_lsm6ds3`) | `task_state_est`, `imu_auto_calib_run` |
| `IR_DIST` | `msg_ir_dist_t` (`union front/left/right`) | Mailbox 1 + spinlock/mutex split | `TOPIC_BIT_IR_DIST` (`1<<2`) | `drv_apds9960_read_front` (I2C0) + `task_i2c1_ir_sides` (I2C1) | `task_state_est`, `task_motion_ctrl`, `task_mapper`, `task_supervisor` (aceno), `imu_auto_calib_run` |
| `ROBOT_POSE` | `msg_robot_pose_t` | Mailbox 1 (`Overwrite`/`Peek`) | `TOPIC_BIT_ROBOT_POSE` (`1<<3`) | `task_state_est` (`state_estimator`) | `task_motion_ctrl`, `task_mapper`, `task_nav_planner`, `task_supervisor`, `task_console_viz`, `drv_apds9960` (gate) |
| `MOTOR_TELEM` | `msg_motor_telem_t` | Mailbox 1 (`Overwrite`/`Peek`) | `TOPIC_BIT_MOTOR_TELEM` (`1<<4`) | `task_motion_ctrl` | `task_console_viz` |
| `SYSTEM_STATE` | `msg_system_state_t` | Mailbox 1 (`Overwrite`/`Peek`) | `TOPIC_BIT_SYSTEM_STATE` (`1<<5`) | `task_supervisor`, `supervisor_*` | `task_hmi_led_btn`, `task_motion_ctrl`, `task_state_est`, `task_mapper`, `task_console_viz` |
| `NAV_STATUS` | `msg_nav_status_t` | Mailbox 1 (`Overwrite`/`Peek`) | `TOPIC_BIT_NAV_STATUS` (`1<<6`) | `task_nav_planner` / `supervisor` | `task_console_viz` |
| `MAZE_SUMMARY` | `msg_maze_summary_t` | Mailbox 1 (auto em `release_write(true)`) | `TOPIC_BIT_MAZE_SUMMARY` (`1<<7`) | `topic_bus_maze_release_write(true)` | `task_console_viz` |
| `HMI_EVENT` | `msg_hmi_event_t` | FIFO 16 (`Send`/`Recv`) | `TOPIC_BIT_HMI_EVENT` (`1<<8`) | `task_hmi_led_btn` (botão), `task_supervisor` (aceno) | `task_supervisor` |
| `CELL_EVENT` | `msg_cell_event_t` | FIFO 16 (`Send`/`Recv`) | `TOPIC_BIT_CELL_EVENT` (`1<<9`) | `task_state_est` | `task_mapper` |
| `TRAJECTORY_CMD` | `motion_segment_t` | FIFO 32 (`Send`/`Recv`/`Reset`) | `TOPIC_BIT_TRAJ_CMD` (`1<<10`) | `task_nav_planner`, `task_supervisor` (recovery) | `task_motion_ctrl` |
| **Mapa Central** | `maze_map_t` (~15 KB BSS) | Mutex estático (`acquire_read`/`write`) | `TOPIC_BIT_MAZE_MAP` (`1<<11`) | `task_mapper`, `maze_map_reset/set_goal_mode`, `supervisor`, `main` | `task_nav_planner`, `task_supervisor`, `task_console_viz` |

- **Notificação Leve `console_viz`:** `topic_bus_register_viz_listener(s_viz_task_handle, VIZ_OBSERVED_TOPIC_MASK)` envia `xTaskNotify(..., topic_bit, eSetBits)` ao publicar qualquer tópico da máscara (`ROBOT_POSE | MOTOR_TELEM | SYSTEM_STATE | NAV_STATUS | MAZE_SUMMARY | MAZE_MAP`).

---

## 5. Mapa de Tasks FreeRTOS SMP (`10` Tasks)

> **Convenção ESP-IDF:** `StackType_t` é `uint8_t`, logo os tamanhos passados a `xTaskCreateStaticPinnedToCore()` / `xTaskCreatePinnedToCore()` são em **bytes**.

| Nome da Task | Arquivo / Função Criadora | Core | Prio | Stack (B) | Freq. / Período Real | Primitiva Temporal |
| :--- | :--- | :---: | :---: | :---: | :--- | :--- |
| `task_odom_pcnt` | `drv_encoder_pcnt.c` / `drv_encoder_pcnt_start_task()` | 1 | 10 | 3.584 (estática) | `1000 Hz` (`1 ms`, `TASK_CTRL_PERIOD_MS`) | `xTaskDelayUntil` |
| `task_motion_ctrl` | `motion_ctrl.c` / `motion_ctrl_start_task()` | 1 | 10 | 5.120 (`PinnedToCore`) | `1000 Hz` (`1 ms`; RLS a `100 Hz`) | `xTaskDelayUntil` |
| `task_i2c0_imu_front` | `drv_lsm6ds3.c` / `drv_lsm6ds3_start_task()` | 1 | 9 | 4.096 (estática) | `400 Hz` IMU (`2500 us`) / `200 Hz` IR Front | `esp_timer` (`ESP_TIMER_ISR`) + `ulTaskNotifyTake` |
| `task_state_est` | `state_estimator.c` / `state_estimator_start_task()` | 1 | 9 | 6.144 (`PinnedToCore`) | `1000 Hz` (`1 ms`, `TASK_CTRL_PERIOD_MS`) | `xTaskDelayUntil` |
| `task_i2c1_ir_sides` | `drv_apds9960.c` / `drv_apds9960_start_sides_task()` | 1 | 8 | 4.096 (estática) | `200 Hz` (`5 ms`, `TASK_I2C1_PERIOD_MS`) | `xTaskDelayUntil` |
| `task_supervisor` | `supervisor.c` / `supervisor_start_tasks()` | 0 | 7 | 4.096 (estática) | `50 Hz` (`20 ms`, `SUP_LOOP_PERIOD_MS`) | `xTaskDelayUntil` |
| `task_mapper` | `maze_map.c` / `maze_map_start_task()` | 0 | 6 | 4.096 (estática) | `100 Hz` (`10 ms`, `TASK_NAV_PERIOD_MS`) | `xTaskDelayUntil` |
| `task_nav_planner` | `supervisor.c` / `supervisor_start_tasks()` | 0 | 5 | 6.144 (estática) | `50 Hz` (`20 ms`, `NAV_PLANNER_PERIOD_MS`) | `xTaskDelayUntil` |
| `task_hmi_led_btn` | `hmi_manager.c` / `hmi_manager_start_task()` | 0 | 4 | 3.584 (estática) | `100 Hz` (`10 ms`, `TASK_HMI_PERIOD_MS`) | `xTaskDelayUntil` |
| `task_console_viz` | `console_viz.c` / `console_viz_start_task()` | 0 | 2 | 4.096 (estática) | Evento `<= 10 Hz` (`100 ms`; idle `500 ms`) | `xTaskNotifyWait` + `xTaskDelayUntil` |

---

## 6. Índice Completo Arquivo por Arquivo (`24 .h`, `19 .c`, Raiz)

### 6.1 Arquivos de Raiz e `main/`

- **`CMakeLists.txt`**: CMake mínimo `3.22`, inclui `$ENV{IDF_PATH}/tools/cmake/project.cmake`, define `project(MicroRato)` (descobre automaticamente `components/` e `main/`).
- **`sdkconfig.defaults`**: Configuração base ESP32 240 MHz, Flash 16 MB QIO @ 80 MHz, PSRAM Quad @ 80 MHz (`SPIRAM_USE_MALLOC`, `ALWAYSINTERNAL=4096`, `ALLOW_BSS_SEG_EXTERNAL_MEMORY=y`), FreeRTOS `1000 Hz` dual-core canary, `ESP_TIMER_SUPPORTS_ISR_DISPATCH_METHOD=y`, coredump Flash, BT off, UART0 custom `921600 bps`, `-O2`.
- **`partitions.csv`**: Partições `nvs` (`0x9000`, `128 KB`), `phy_init` (`4 KB`), `factory` (`0x30000`, `4 MB`), `coredump` (`64 KB`).
- **`main/CMakeLists.txt`**: Registra `main.c`, `-std=gnu17 -Wall -Wextra`, `REQUIRES` todos os 16 `mm_*` + `freertos`, `esp_timer`, `esp_psram`, `nvs_flash`, `log`.
- **`main/main.c`**:
  - **Responsabilidade:** Sequência ordenada de boot e partida determinística das tasks no Core 1 (tempo real) e Core 0 (supervisão/IHM/viz).
  - **Símbolos:** `void app_main(void)` (e `prv_restore_maze_or_reset_default()` operando direto sobre o ponteiro BSS do `topic_bus`).
  - **Memória:** Sem buffers grandes na stack; verifica `esp_psram_is_initialized()` / `esp_psram_get_size()`.
  - **Invariante:** Inicializa `drv_drv8833_init()` (`nSLEEP=LOW`) antes dos demais periféricos; se hardware crítico falhar, aciona `supervisor_trigger_fault(SUP_FAULT_BOOT_HW)` sem reboot loop.

---

### 6.2 `components/mm_config/` (Contratos Globais — Header-Only)

- **`components/mm_config/CMakeLists.txt`**: Interface library (`INCLUDE_DIRS "include"`, `REQUIRES esp_driver_gpio`).
- **`components/mm_config/include/board_pins.h`**: Definições físicas de todos os GPIOs (`PIN_BTN_BOOT=0`, `PIN_RGB_WS2812=27`, `PIN_I2C0_SDA=21`, `PIN_I2C0_SCL=22`, `PIN_I2C1_SCL=23`, `PIN_I2C1_SDA_LEFT=5`, `PIN_I2C1_SDA_RIGHT=15`, `PIN_ENC_L_A/B=13/14`, `PIN_ENC_R_A/B=18/19`, `PIN_DRV_AIN1/2=25/33`, `PIN_DRV_BIN1/2=26/32`, `PIN_DRV_NSLEEP=4`, `PIN_BAT_ADC_OPT=35`, `PIN_DRV_NFAULT_OPT=36`), frequências `I2C0/1_FREQ_HZ=400000U`, endereços `I2C_ADDR_APDS9960=0x39U`, `I2C_ADDR_LSM6DS3_LOW/HIGH=0x6AU/0x6BU` e documentação de pinos proibidos (`GPIO6..11`, `16..17`, `12`).
- **`components/mm_config/include/robot_params.h`**: Parâmetros X TUR (`MAZE_MAX_SIZE=16U`, `MAZE_CELL_SIZE_MM=180.0f`, `MAZE_WALL_THICKNESS_MM=15.0f`, `MAZE_WALL_HEIGHT_MM=60.0f`, `MAZE_FREE_GAP_NOMINAL_MM=165.0f`, `MAZE_CONSTRUCT_TOL_MM=30.0f`), geometria Fusion 360 (`ROBOT_WIDTH_MM=136.2f`, `ROBOT_LENGTH_MM=103.1f`, `ROBOT_FRONT_EXTENT_MM=68.5f`, `ROBOT_REAR_EXTENT_MM=34.6f`, `ROBOT_ENVELOPE_OFFSET_X_MM=16.95f`, `ROBOT_PIVOT_RADIUS_MM=77.3f`, `ROBOT_TIRE_HALF_LEN_MM=34.5f`, `ROBOT_LAT_CLEARANCE_NOM_MM=14.4f`, gate `ROBOT_CAN_DIAG_45(gap)`), offsets IR (`L_FRONT_MM=68.0f`, `L_SIDE_MM=50.1f`, `W_SIDE_MM=36.0f`, `SENSOR_IR_Z_GROUND_MM=25.3f`, `SENSOR_IR_MIN_VALID_MM=6.0f`), prior CAD 3D IMU (`IMU_LEVER_X/Y/Z_CAD_M = +0.0325 / -0.0319 / -0.0157 m`), trem de força (`N20_GEAR_RATIO=20.5f ± 0.3f`, `ENCODER_CPR_WHEEL=574.0f`, `WHEEL_DIAMETER_MM_DEFAULT=66.5f`, `TRACK_WIDTH_MM_DEFAULT=111.2f`, `MOTOR_NOMINAL_V=6.0f`, `BATTERY_MAX_V=8.4f`, `MOTOR_RA_OHM=3.75f`, `MOTOR_NO_LOAD_RPM_6V=750.0f`, `MOTOR_KE_V_PER_MM_S`, `DRV8833_MAX_SAFE_CURRENT_A=1.45f`, `MOTOR_PWM_MAX_DUTY=0.85f`), limites `EXPLORE_*` (`400 mm/s`, `220 mm/s` curva) e `FAST_*` (`1350 mm/s`, `450 mm/s` 90°), PID (`KP_VEL_LIN_INIT=0.00045f`, `KP_OMEGA_INIT=0.030f`, `FRONT_STOP_DIST_MM=24.0f`), RLS/stall (`RLS_KV_INIT=0.00032f`, `STALL_PWM_MIN=0.35f`, `STALL_VEL_MAX_MM_S=20.0f`, `STALL_TIMEOUT_MS=220U`) e tempos IHM/budgets (`TUR_ROUND_LIMIT_MS=600000U`).
- **`components/mm_config/include/calib_types.h`**:
  - Macros `CALIB_BLOB_MAGIC` (`0x4D4D4342UL`), `CALIB_BLOB_VERSION` (`2U`), `CALIB_IR_IDX_FRONT/LEFT/RIGHT` (`0/1/2`).
  - Structs `calib_ir_curve_t` (`alpha`, `beta`, `c_offset`, `d0_mm`, `k_amb`, `p_crosstalk`) e `calib_blob_t` (`magic`, `version`, `R_imu_to_body[3][3]`, `gyro_bias[3]`, `r_imu_m[3]`, `g_local`, `ir[3]`, `wheel_diam_mm`, `gear_ratio_eff`, `mm_per_count_left`, `mm_per_count_right`, `track_width_mm`, `mu_floor`, `crc32`).
  - **Invariante:** `crc32` DEVE permanecer como último campo (`offsetof(calib_blob_t, crc32)`); zerar padding com `memset` antes de salvar.
- **`components/mm_config/include/maze_types.h`**:
  - Enum `maze_dir_t` (`DIR_NORTH=0`, `DIR_EAST=1`, `DIR_SOUTH=2`, `DIR_WEST=3`), `maze_handedness_t` (`HANDEDNESS_UNKNOWN/RIGHT/LEFT`), `maze_goal_mode_t` (`GOAL_MODE_CENTER`, `GOAL_MODE_OPPOSITE_CORNER`, `GOAL_MODE_AUTO_2X2`).
  - Macros `WALL_N/E/S/W/ALL`, `CELL_FLAG_GOAL/START/DEAD_END/DIM_ANOMALY`, `MAZE_MAX_PATH_LEN` (`256`).
  - Structs `maze_cell_t` (`wall_logodds[4]`, `walls_mask`, `known_mask`, `flags`, `visited_count`, `center_x/y_mm`, `width_x_mm`, `length_y_mm`, `free_gap_x/y_mm`, `max_safe_v_mm_s`, `ir_ref_left/right_mm`), `maze_map_t` (`grid[16][16]` + metadados + `crc32` final) e `maze_path_t` (`length`, `cells[256][2]`, `dirs[256]`, `t_known_ms`, `t_opt_ms`).
  - **Invariante:** Origem `(0,0)` no canto Sudoeste (`+X` Leste, `+Y` Norte), indexação `grid[x][y]`, `crc32` como último campo.
- **`components/mm_config/include/motion_types.h`**:
  - Enums `motion_profile_mode_t` (`PROFILE_EXPLORE`, `PROFILE_FAST_RUN`, `PROFILE_CALIB`), `motion_seg_type_t` (`SEG_STRAIGHT`, `SEG_ARC_90`, `SEG_ARC_180`, `SEG_DIAG_45`, `SEG_DIAG_135`, `SEG_PIVOT`, `SEG_STOP_GOAL`, `SEG_RECOVERY_BACK`), `robot_sys_state_t` (`STATE_IDLE..STATE_FAULT`, 10 estados) e `hmi_event_type_t` (`HMI_EVT_CLICK_1..4`, `HMI_EVT_LONG_PRESS`, `HMI_EVT_WAVE_START`).
  - Struct `motion_segment_t` (`type`, `seq_id`, `start_x/y_mm`, `end_x/y_mm`, `length_mm`, `radius_mm`, `clothoid_mm`, `v_entry/max/exit_mm_s`, `a_acc/dec_mm_s2`, `target_heading_rad`, `use_walls`, `stop_at_end`).

---

### 6.3 `components/mm_topic_bus/` (Barramento Pub/Sub e Mapa Central)

- **`components/mm_topic_bus/CMakeLists.txt`**: `SRCS "src/topic_bus.c"`, `REQUIRES freertos esp_timer mm_config`, `-std=gnu17`.
- **`components/mm_topic_bus/include/topic_types.h`**: Define as structs POD de todos os tópicos: `msg_odom_raw_t`, `msg_imu_raw_t`, `ir_channel_t` (`IR_CH_FRONT/LEFT/RIGHT/COUNT`), `ir_sample_t`, `msg_ir_dist_t`, `msg_robot_pose_t`, `msg_motor_telem_t`, `msg_system_state_t`, `msg_hmi_event_t`, `msg_cell_event_t`, `msg_nav_status_t`, `msg_maze_summary_t`.
- **`components/mm_topic_bus/include/topic_bus.h`**:
  - Capacidades `TOPIC_BUS_HMI_EVENT_LEN=16U`, `TOPIC_BUS_CELL_EVENT_LEN=16U`, `TOPIC_BUS_TRAJECTORY_CMD_LEN=32U`; bits `TOPIC_BIT_*` (`0..11`, `TOPIC_BIT_ALL=0x0FFFUL`); callback `topic_bus_viz_cb_t`.
  - Funções públicas (34 assinaturas exatas em `topic_bus.h`):
    - Ciclo de vida: `esp_err_t topic_bus_init(void)`
    - Tópicos mailbox (latest-value): `esp_err_t topic_bus_pub_odom_raw(const msg_odom_raw_t *msg)`, `esp_err_t topic_bus_peek_odom_raw(msg_odom_raw_t *out_msg)`, `esp_err_t topic_bus_pub_imu_raw(const msg_imu_raw_t *msg)`, `esp_err_t topic_bus_peek_imu_raw(msg_imu_raw_t *out_msg)`, `esp_err_t topic_bus_pub_ir_front(const ir_sample_t *front)`, `esp_err_t topic_bus_pub_ir_sides(const ir_sample_t *left, const ir_sample_t *right)`, `esp_err_t topic_bus_pub_ir_dist(const msg_ir_dist_t *msg)`, `esp_err_t topic_bus_peek_ir_dist(msg_ir_dist_t *out_msg)`, `esp_err_t topic_bus_pub_robot_pose(const msg_robot_pose_t *msg)`, `esp_err_t topic_bus_peek_robot_pose(msg_robot_pose_t *out_msg)`, `esp_err_t topic_bus_pub_motor_telem(const msg_motor_telem_t *msg)`, `esp_err_t topic_bus_peek_motor_telem(msg_motor_telem_t *out_msg)`, `esp_err_t topic_bus_pub_system_state(const msg_system_state_t *msg)`, `esp_err_t topic_bus_peek_system_state(msg_system_state_t *out_msg)`, `esp_err_t topic_bus_pub_nav_status(const msg_nav_status_t *msg)`, `esp_err_t topic_bus_peek_nav_status(msg_nav_status_t *out_msg)`, `esp_err_t topic_bus_pub_maze_summary(const msg_maze_summary_t *msg)`, `esp_err_t topic_bus_peek_maze_summary(msg_maze_summary_t *out_msg)`
    - Filas FIFO: `esp_err_t topic_bus_send_hmi_event(const msg_hmi_event_t *evt, TickType_t timeout_ticks)`, `esp_err_t topic_bus_recv_hmi_event(msg_hmi_event_t *out_evt, TickType_t timeout_ticks)`, `esp_err_t topic_bus_send_cell_event(const msg_cell_event_t *evt, TickType_t timeout_ticks)`, `esp_err_t topic_bus_recv_cell_event(msg_cell_event_t *out_evt, TickType_t timeout_ticks)`, `esp_err_t topic_bus_send_trajectory_cmd(const motion_segment_t *seg, TickType_t timeout_ticks)`, `esp_err_t topic_bus_recv_trajectory_cmd(motion_segment_t *out_seg, TickType_t timeout_ticks)`, `esp_err_t topic_bus_reset_trajectory_cmd(void)`, `UBaseType_t topic_bus_trajectory_cmd_waiting(void)`
    - Acesso compartilhado ao mapa (RWLock): `esp_err_t topic_bus_maze_acquire_read(const maze_map_t **out_map)`, `void topic_bus_maze_release_read(void)`, `esp_err_t topic_bus_maze_acquire_write(maze_map_t **out_map)`, `void topic_bus_maze_release_write(bool publish_summary)`
    - Notificações de visualização (`mm_console_viz`): `esp_err_t topic_bus_register_viz_listener(TaskHandle_t task_handle, uint32_t topic_mask)`, `esp_err_t topic_bus_register_viz_callback(topic_bus_viz_cb_t cb, void *user_ctx, uint32_t topic_mask)`, `uint32_t topic_bus_consume_viz_flags(void)`
- **`components/mm_topic_bus/src/topic_bus.c`**:
  - **Responsabilidade:** Implementação estática em DRAM BSS de 8 mailboxes, 3 FIFOs, agregador IR dual-core e mapa central `s_central_maze` (~15 KB BSS) protegido por `s_maze_mutex`.
  - **Memória:** 20.209 B DRAM estática (`libmm_topic_bus.a`), zero heap.
  - **Invariante:** `s_ir_pub_mutex` + `s_ir_mux` serializam atualizações divididas `front`/`sides` evitando deadlock ABBA; notificações `prv_notify_viz()` ocorrem fora de spinlocks.

---

### 6.4 `components/mm_storage/` (Persistência NVS com CRC-32)

- **`components/mm_storage/CMakeLists.txt`**: `SRCS "src/storage_nvs.c"`, `REQUIRES nvs_flash esp_rom mm_config log`, `PRIV_REQUIRES freertos heap`, `-std=gnu17`.
- **`components/mm_storage/include/storage_nvs.h`**: Declara `esp_err_t storage_nvs_init(void)`, `esp_err_t storage_nvs_save_calib(const calib_blob_t *calib)`, `esp_err_t storage_nvs_load_calib(calib_blob_t *out_calib)`, `esp_err_t storage_nvs_save_maze(const maze_map_t *maze)`, `esp_err_t storage_nvs_load_maze(maze_map_t *out_maze)`, `esp_err_t storage_nvs_erase_calib(void)`, `esp_err_t storage_nvs_erase_maze(void)`.
- **`components/mm_storage/src/storage_nvs.c`**:
  - **Responsabilidade:** Persistência em Flash NVS (namespace `"micromouse"`, chaves `"calib_v2"` e `"maze_v1"`) validada por `esp_rom_crc32_le(0U, ...)`.
  - **Memória:** `s_calib_io_buf` estático em DRAM (`sizeof(calib_blob_t)`); para `maze_map_t` (~15 KB), usa alocação transitória em DRAM interna via `heap_caps_malloc(..., MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)` sob `s_nvs_mutex` com `heap_caps_free()` imediato (seguro durante escrita SPI Flash). `libmm_storage.a` usa `261 B` DRAM estática.
  - **Invariante:** Se partição NVS estiver sem páginas livres/versão antiga no boot, apaga e reinicializa automaticamente.

---

### 6.5 `components/mm_hal_i2c/` (HAL I2C0 e I2C1 SDA-Mux)

- **`components/mm_hal_i2c/CMakeLists.txt`**: `SRCS "src/hal_i2c_bus.c"`, `REQUIRES esp_driver_i2c esp_driver_gpio esp_rom soc freertos log mm_config`, `-std=gnu17 -Wall -Wextra`.
- **`components/mm_hal_i2c/include/hal_i2c_bus.h`**:
  - Tipos `hal_i2c1_channel_t` (`HAL_I2C1_CH_LEFT=0`, `HAL_I2C1_CH_RIGHT=1`, `HAL_I2C1_CH_COUNT=2`), `hal_i2c1_dev_t`.
  - Funções públicas (16 assinaturas em `hal_i2c_bus.h`):
    - Inicialização e registro: `esp_err_t hal_i2c_bus_init(void)`, `esp_err_t hal_i2c0_add_device(uint16_t addr_7bit, uint32_t scl_hz, i2c_master_dev_handle_t *out_dev)`, `esp_err_t hal_i2c1_add_device(hal_i2c1_channel_t ch, uint16_t addr_7bit, uint32_t scl_hz, hal_i2c1_dev_t *out_dev)`, `esp_err_t hal_i2c0_probe(uint16_t addr_7bit, int timeout_ms)`, `esp_err_t hal_i2c1_probe(hal_i2c1_channel_t ch, uint16_t addr_7bit, int timeout_ms)`
    - I2C0 (IMU LSM6DS3): `esp_err_t hal_i2c0_write_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val, int timeout_ms)`, `esp_err_t hal_i2c0_write_cmd(i2c_master_dev_handle_t dev, uint8_t cmd, int timeout_ms)`, `esp_err_t hal_i2c0_read_regs(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *buf, size_t len, int timeout_ms)`, `esp_err_t hal_i2c0_read_raw(i2c_master_dev_handle_t dev, uint8_t *buf, size_t len, int timeout_ms)`, `esp_err_t hal_i2c0_burst_read(i2c_master_dev_handle_t dev, uint8_t start_reg, uint8_t *buf, size_t len, int timeout_ms)`
    - I2C1 (SDA-Mux GPIO5/GPIO15 — APDS9960_LEFT e APDS9960_RIGHT): `esp_err_t hal_i2c1_write_reg(const hal_i2c1_dev_t *dev, uint8_t reg, uint8_t val, int timeout_ms)`, `esp_err_t hal_i2c1_write_cmd(const hal_i2c1_dev_t *dev, uint8_t cmd, int timeout_ms)`, `esp_err_t hal_i2c1_read_regs(const hal_i2c1_dev_t *dev, uint8_t reg, uint8_t *buf, size_t len, int timeout_ms)`, `esp_err_t hal_i2c1_burst_read(const hal_i2c1_dev_t *dev, uint8_t start_reg, uint8_t *buf, size_t len, int timeout_ms)`
    - Recuperação de barramento: `esp_err_t hal_i2c0_recover_bus(void)`, `esp_err_t hal_i2c1_recover_bus(void)`
- **`components/mm_hal_i2c/src/hal_i2c_bus.c`**:
  - **Responsabilidade:** Controla `I2C_NUM_0` e `I2C_NUM_1` @ `400 kHz` via `driver/i2c_master.h` (com pull-ups internos ativos de bancada), multiplexação temporal do SDA de `I2C_NUM_1` via GPIO Matrix (`I2CEXT1_SDA_OUT_IDX` / `IN_IDX` + `esp_rom_delay_us(5)`), `hal_i2c0_read_raw()` para leituras split (`STOP + START`), e mutexes estáticos `s_i2c0_mutex` / `s_i2c1_mutex`.
  - **Memória:** 200 B DRAM estática.
  - **Invariante:** `hal_i2c1_recover_bus()` aplica até 9 pulsos manuais + STOP caso `GPIO15` trave, chama `i2c_master_bus_reset()`, restaura `GPIO5/15` em OD HIGH (`SIG_GPIO_OUT_IDX`) e **invalida `s_active_sda = GPIO_NUM_NC`**.

---

### 6.6 `components/mm_drv_apds9960/` (Sensores Ópticos IR APDS-9960)

- **`components/mm_drv_apds9960/CMakeLists.txt`**: `SRCS "src/drv_apds9960.c"`, `REQUIRES mm_hal_i2c mm_topic_bus mm_config esp_timer freertos log`, `-std=gnu17 -Wall -Wextra`.
- **`components/mm_drv_apds9960/include/drv_apds9960.h`**: Declara `esp_err_t drv_apds9960_init(void)`, `bool drv_apds9960_is_channel_online(ir_channel_t ch)`, `esp_err_t drv_apds9960_set_calib(const calib_ir_curve_t curves[IR_CH_COUNT])`, `void drv_apds9960_reset_filters(void)`, `esp_err_t drv_apds9960_read_front(void)`, `esp_err_t drv_apds9960_start_sides_task(void)`, `esp_err_t drv_apds9960_get_latest(ir_channel_t ch, ir_sample_t *out_sample)`.
- **`components/mm_drv_apds9960/src/drv_apds9960.c`**:
  - **Responsabilidade:** Configura os 3 APDS-9960 (`0x39`, valida `ID` em `{0xAB, 0xA8, 0x9C, 0x9E}`, `ENABLE=0x05`, `PPULSE=0x47`, `CONTROL=0x44`, `CDATA` periódico 5 Hz); curva padrão alinhada a `imu_auto_calib_init_defaults()` (`alpha=160000`, `beta=1.90`, `d0=12`, `k_amb=0.002`, `p_crosstalk=3.0`); pipeline anti-outliers (timeout 5 ms, bus recovery em 3 falhas, descarte `PGSAT`, rejeição `0x00`/`0xFF` isolado, mediana-3, curva `calib_ir_curve_t`, gate cinemático via `ROBOT_POSE`); cria `task_i2c1_ir_sides` (Core 1, Prio 8, 200 Hz).
  - **Tópicos:** Publica `IR_DIST` (`topic_bus_pub_ir_front` e `topic_bus_pub_ir_sides`); consome `ROBOT_POSE`.
  - **Memória:** 4.521 B DRAM estática (inclui stack de 4.096 B da task).

---

### 6.7 `components/mm_drv_lsm6ds3/` (IMU 6-Eixos LSM6DS3)

- **`components/mm_drv_lsm6ds3/CMakeLists.txt`**: `SRCS "src/drv_lsm6ds3.c"`, `REQUIRES mm_hal_i2c mm_drv_apds9960 mm_topic_bus mm_config esp_timer freertos log`, `-std=gnu17 -Wall -Wextra`.
- **`components/mm_drv_lsm6ds3/include/drv_lsm6ds3.h`**: Declara `esp_err_t drv_lsm6ds3_init(void)`, `esp_err_t drv_lsm6ds3_read_once(msg_imu_raw_t *out_msg)`, `esp_err_t drv_lsm6ds3_start_task(void)`, `uint8_t drv_lsm6ds3_get_i2c_addr(void)`, `uint8_t drv_lsm6ds3_get_who_am_i(void)`.
- **`components/mm_drv_lsm6ds3/src/drv_lsm6ds3.c`**:
  - **Responsabilidade:** Sonda `0x6A`/`0x6B` no I2C0 com **probe adaptativo** (`400 kHz rstart -> 100 kHz rstart -> 100 kHz split STOP+START -> 200 kHz`), valida `WHO_AM_I` (`0x69`/`0x6A`), soft reset + 20 ms, configura 416 Hz (`±4g`, `±1000 dps`, `BDU|IF_INC`), leitura burst 12 bytes (`0x22..0x2D`) + temperatura a 10 Hz (`0x20..0x21`), dispara `task_i2c0_imu_front` via `esp_timer` (`2500 us`, `ESP_TIMER_ISR`) chamando `drv_apds9960_read_front()` em ciclos alternados (`200 Hz`).
  - **Tópicos:** Publica `IMU_RAW` a `400 Hz` (e `IR_DIST.front` a `200 Hz`).
  - **Memória:** 4.225 B DRAM estática (stack 4.096 B).
  - **Invariante:** Publica `IMU_RAW` em unidades SI (`rad/s`, `m/s²`) no **referencial nativo do chip**, sem bias nem `R_imu_to_body`.

---

### 6.8 `components/mm_drv_motors/` (Ponte-H DRV8833 + Encoders PCNT)

- **`components/mm_drv_motors/CMakeLists.txt`**: `SRCS "src/drv_drv8833.c" "src/drv_encoder_pcnt.c"`, `REQUIRES esp_driver_mcpwm esp_driver_pcnt esp_driver_gpio esp_timer freertos log mm_config mm_topic_bus`, `-std=gnu17 -Wall -Wextra`.
- **`components/mm_drv_motors/include/drv_drv8833.h`**: Declara `esp_err_t drv_drv8833_init(void)`, `esp_err_t drv_drv8833_enable(bool enable)`, `esp_err_t drv_drv8833_set_motors(float u_left, float u_right)`, `esp_err_t drv_drv8833_brake_all(void)`, `bool drv_drv8833_is_enabled(void)`, `bool drv_drv8833_is_nfault_low(void)`.
- **`components/mm_drv_motors/src/drv_drv8833.c`**:
  - **Responsabilidade:** MCPWM Grupo 0 (`20 MHz`, `800 ticks` = `25 kHz` exatos, `update_cmp_on_tez=1`), 4 geradores (`AIN1=25, AIN2=33` [espelhado], `BIN1=26, BIN2=32`) em **Slow Decay (Brake)** e saturação em `±MOTOR_PWM_MAX_DUTY` (`0,85`).
  - **Invariante:** Força `PIN_DRV_NSLEEP (GPIO4)` em **LOW** antes de configurar MCPWM; `NaN`/`Inf` saturam em freio seguro `0.0f`.
- **`components/mm_drv_motors/include/drv_encoder_pcnt.h`**: Declara `esp_err_t drv_encoder_pcnt_init(void)`, `esp_err_t drv_encoder_pcnt_set_wheel_params(float wheel_diam_mm)`, `esp_err_t drv_encoder_pcnt_set_scale(float mm_per_count_left, float mm_per_count_right)`, `void drv_encoder_pcnt_get_scale(float *out_left, float *out_right)`, `esp_err_t drv_encoder_pcnt_set_signs(int8_t left_sign, int8_t right_sign)`, `esp_err_t drv_encoder_pcnt_reset_counts(void)`, `esp_err_t drv_encoder_pcnt_sample(msg_odom_raw_t *out)`, `esp_err_t drv_encoder_pcnt_start_task(void)`.
- **`components/mm_drv_motors/src/drv_encoder_pcnt.c`**:
  - **Responsabilidade:** Decodificação em quadratura 4× por hardware via PCNT Units 0/1 (Esquerdo `GPIO13/14` invertido A/B p/ contagem `+` à frente, Direito `GPIO18/19`, `±30000`, `accum_count=1`, watch points registrados antes de `pcnt_unit_enable()`, filtro glitch `1000 ns`, pull-ups internos), escalas lineares independentes L/R e **ring buffer de janela deslizante de 8 amostras (`~8 ms`)** para velocidade anti-quantização (reduzindo degrau de velocidade de `~364 mm/s` para `~45,5 mm/s`), mantendo deltas de distância instantâneos (1 ms); cria `task_odom_pcnt` (Core 1, Prio 10, `1 kHz`).
  - **Tópicos:** Publica `ODOM_RAW` a `1000 Hz`.
  - **Memória:** Componente total usa 4.067 B DRAM (inclui stack de 3.584 B da `task_odom_pcnt`).

---

### 6.9 `components/mm_hmi/` (LED RGB WS2812B + Botão Key1)

- **`components/mm_hmi/CMakeLists.txt`**: `SRCS "src/drv_ws2812_rmt.c" "src/hmi_manager.c"`, `REQUIRES esp_driver_rmt esp_driver_gpio esp_timer freertos log mm_config mm_topic_bus`, `-std=gnu17 -Wall -Wextra`.
- **`components/mm_hmi/include/drv_ws2812_rmt.h`**: Declara `esp_err_t drv_ws2812_init(void)`, `esp_err_t drv_ws2812_set_rgb(uint8_t r, uint8_t g, uint8_t b)`, `esp_err_t drv_ws2812_off(void)`.
- **`components/mm_hmi/src/drv_ws2812_rmt.c`**:
  - **Responsabilidade:** RMT TX em `GPIO27` @ `10 MHz` (`0,1 us/tick`) com encoder composto (`bytes_encoder` + `copy_encoder` para reset `60 us >= 50 us`).
  - **Invariante:** Timings exatos `XL-0807RGBC-WS2812B` (`bit0 = 3/16`, `bit1 = 8/12`), ordem `GRB` MSB-first e teto máximo de brilho `25%` (`64/255`).
- **`components/mm_hmi/include/hmi_manager.h`**: Declara `esp_err_t hmi_manager_init(void)`, `esp_err_t hmi_manager_start_task(void)`, `void hmi_flash_goal_feedback(maze_goal_mode_t mode)`.
- **`components/mm_hmi/src/hmi_manager.c`**:
  - **Responsabilidade:** Tarefa `task_hmi_led_btn` (Core 0, Prio 4, `100 Hz`); lê `PIN_BTN_BOOT (GPIO0)` com trava `boot_release_seen` (exige `GPIO0` solto continuamente `>= 25 ms` no boot contra pulso `DTR` da USB), debounce `25 ms`, multiclique `1..4` (`380 ms`) e clique longo (`>= 1000 ms`); renderiza todos os padrões RGB de `robot_sys_state_t` e overlay flash de meta (`GOAL_MODE_CENTER` ciano `0,255,255`, `GOAL_MODE_OPPOSITE_CORNER` magenta `255,0,255`, `GOAL_MODE_AUTO_2X2` âmbar `255,180,0`).
  - **Tópicos:** Publica `HMI_EVENT`; consome `SYSTEM_STATE`.
  - **Memória:** Componente usa 3.817 B DRAM (stack 3.584 B).

---

### 6.10 `components/mm_kinematics/` (Autocalibração 3D e Estimador EKF/Espacial)

- **`components/mm_kinematics/CMakeLists.txt`**: `SRCS "src/imu_auto_calib.c" "src/state_estimator.c"`, `REQUIRES freertos esp_timer log mm_config mm_topic_bus mm_storage mm_drv_motors`, `-std=gnu17 -Wall -Wextra`.
- **`components/mm_kinematics/include/imu_auto_calib.h`**: Declara `void imu_auto_calib_init_defaults(calib_blob_t *out_calib)`, `esp_err_t imu_auto_calib_set_active(const calib_blob_t *calib)`, `esp_err_t imu_auto_calib_get_active(calib_blob_t *out_calib)`, `esp_err_t imu_auto_calib_load_or_defaults(calib_blob_t *out_calib)`, `esp_err_t imu_auto_calib_run(calib_blob_t *out_calib)`, `void imu_auto_calib_transform_imu(const msg_imu_raw_t *raw, float out_gyro_body[3], float out_accel_body[3])`, `float imu_auto_calib_eval_ir_mm(ir_channel_t ch, uint16_t raw_prox, uint16_t raw_amb)`, `esp_err_t imu_auto_calib_measure_ir_crosstalk(calib_blob_t *out_calib)`, `esp_err_t imu_auto_calib_apply_wheel_scale(float mm_per_count_l, float mm_per_count_r, float gear_ratio_eff, float wheel_diam_mm)`.
- **`components/mm_kinematics/src/imu_auto_calib.c`**:
  - **Responsabilidade:** Autocalibração em 4 fases (1: repouso `1,0 s` Welford `var < 1e-4` -> `gyro_bias`, `g_local`, `+z_b`; 2: pulso linear `±40 mm` com proteção frontal IR `45 mm`, saturação `±0,58` e gate de correlação normalizada `sum_a_enc2 >= 5,0` / `corr_gain >= 0,25` contra vibração no ar -> `+x_b` e `R_imu_to_body` em `SO(3)`; 3: giro in-place `±90°` (`w_lim=4,2 rad/s`, `±0,60`) -> OLS com regularização Tikhonov `lambda=2,0` em torno do prior CAD `r_imu_m` preservando `rz=-15,7 mm` + ajuste `track_width_mm`; 4: Gauss-Newton 5 iterações nas curvas IR preservando `p_crosstalk`/`wheel_diam_mm`/`gear_ratio_eff`/`mm_per_count_*` prévios + `storage_nvs_save_calib()`), além das rotinas `'k'` (`measure_ir_crosstalk`) e `'c'` (`apply_wheel_scale`).
  - **Tópicos:** Lê `IMU_RAW`, `ODOM_RAW`, `IR_DIST`; aciona `drv_drv8833_*` exclusivamente durante `STATE_CALIBRATING`.
  - **Memória:** Componente soma `7.608 B` DRAM estática em `libmm_kinematics.a`.
- **`components/mm_kinematics/include/state_estimator.h`**:
  - Struct `state_est_spatial_metrics_t` (`s_total_mm`, `kinetic_integral_m2_s2`, `kinetic_residual_m2_s2`, `braking_dist_mm`, `measured_cell_len_mm`, `d_perp_front/left/right_mm`, `front/left/right_wall_present`, `slip_detected`, `a_cm_x/y_m_s2`, `alpha_z_rad_s2`).
  - Funções (6 assinaturas exatas em `state_estimator.h`): `esp_err_t state_estimator_init(void)`, `esp_err_t state_estimator_start_task(void)`, `void state_estimator_reset_pose(float x_mm, float y_mm, float theta_rad)`, `void state_estimator_apply_pose_offset(float dx_mm, float dy_mm)`, `esp_err_t state_estimator_get_spatial_metrics(state_est_spatial_metrics_t *out_metrics)`, `bool state_estimator_is_slip_detected(void)`.
- **`components/mm_kinematics/src/state_estimator.c`**:
  - **Responsabilidade:** Tarefa `task_state_est` (Core 1, Prio 9, `1000 Hz`). Rotaciona `IMU_RAW`, calcula derivada vetorial 3D Savitzky-Golay 5 pontos `s_alpha_body[3]`, executa translação completa de corpo rígido 3D `a_CM = a_IMU - (alpha x r) - w x (w x r)` preservando `rz = -15,7 mm`, compensa geometria IR (`L_FRONT=68,0`, `L_SIDE=50,1`, `W_SIDE=36,0 mm`), executa **EKF 6-estados** com **acumulação anti-quantização em `ds/dθ`** (`ticks >= 4 || dt >= 8 ms`, `R_v=32^2`, `R_w=0,16^2`, forma de Joseph + inflação `25x` em slip) e **ZUPT estacionário** (`R_v=4,0`, `R_w=1e-4` quando `static_state && wheels_still`, zerando deriva em `STATE_IDLE`), mantém ring buffer espacial (`ds = 2,0 mm`, 128 bins) e zona central de `28,0 mm` para `CELL_EVENT`.
  - **Tópicos:** Consome `IMU_RAW`, `ODOM_RAW`, `IR_DIST`, `SYSTEM_STATE`; publica `ROBOT_POSE` (`1 kHz`) e `CELL_EVENT`.
  - **Memória:** Inclui buffers estáticos EKF/SG3D/spatial ring no total de `7.608 B` DRAM de `libmm_kinematics.a`; stack `6.144 B`.

---

### 6.11 `components/mm_ml_adaptive/` (RLS 3×3, Fuzzy-PID e Atrito Online)

- **`components/mm_ml_adaptive/CMakeLists.txt`**: `SRCS "src/ml_adaptive.c"`, `REQUIRES log mm_config mm_topic_bus`, `PRIV_REQUIRES freertos`, `-std=gnu17 -Wall -Wextra`.
- **`components/mm_ml_adaptive/include/ml_adaptive.h`**:
  - Tipos `ml_motor_side_t` (`ML_MOTOR_LEFT/RIGHT/COUNT`), `ml_rls_weights_t` (`ks`, `kv`, `ka`), `ml_fuzzy_gains_t` (`gamma_p`, `gamma_i`, `gamma_d`), `ml_adaptive_state_t`.
  - Funções (9 assinaturas exatas em `ml_adaptive.h`): `esp_err_t ml_adaptive_init(float init_mu_floor)`, `void ml_adaptive_reset(float init_mu_floor)`, `float ml_rls_predict_ff(ml_motor_side_t side, float v_ref_mm_s, float a_ref_mm_s2)`, `void ml_fuzzy_pid_compute(float abs_e_lat_mm, float abs_de_lat_mm_s, float abs_v_mm_s, float v_max_mm_s, float abs_kappa_1_mm, ml_fuzzy_gains_t *out_gains)`, `void ml_adaptive_update_100hz(float v_left_mm_s, float v_right_mm_s, float u_left, float u_right, float a_lat_m_s2, float omega_rad_s, float g_local, bool slip_detected, float d_left_perp_mm, bool left_valid, float d_right_perp_mm, bool right_valid, float psi_rad, float dt_s)`, `void ml_adaptive_get_rls_kv(float *out_kv_left, float *out_kv_right)`, `float ml_adaptive_get_mu_floor(void)`, `void ml_adaptive_get_ir_scales(float out_scales[3])`, `esp_err_t ml_adaptive_get_snapshot(ml_adaptive_state_t *out_state)`.
- **`components/mm_ml_adaptive/src/ml_adaptive.c`**:
  - **Responsabilidade:** RLS 3×3 por motor calibrado para N20 6 V 750 RPM / `20,5:1` / `Ø66,5 mm` (`lambda=0.995`, `Kv` em `[0.00010, 0.00180]`, `Ka_init=0.000090`, saturação `MOTOR_PWM_MAX_DUTY - 0.03`), Fuzzy-PID Sugeno normalizado pela folga lateral real (`ROBOT_LAT_CLEARANCE_NOM_MM = 14,4 mm`, taxa `80 mm/s`), estimador `mu_floor` (`[0.35, 1.15]`) e escala lenta IR (`eta=0.002`).
  - **Memória:** 152 B DRAM estática protegida por spinlock `s_ml_mux`.

---

### 6.12 `components/mm_motion_ctrl/` (Controlador Unificado 1 kHz)

- **`components/mm_motion_ctrl/CMakeLists.txt`**: `SRCS "src/motion_ctrl.c"`, `REQUIRES freertos esp_timer log mm_config mm_topic_bus mm_drv_motors mm_ml_adaptive mm_kinematics`, `-std=gnu17 -Wall -Wextra`.
- **`components/mm_motion_ctrl/include/motion_ctrl.h`**: Declara `esp_err_t motion_ctrl_init(void)`, `esp_err_t motion_ctrl_start_task(void)`, `void motion_ctrl_abort(void)`, `void motion_ctrl_clear_stall(void)`, `bool motion_ctrl_is_idle(void)`, `bool motion_ctrl_is_stall_detected(void)`, `uint32_t motion_ctrl_get_last_done_seq(void)`.
- **`components/mm_motion_ctrl/src/motion_ctrl.c`**:
  - **Responsabilidade:** Tarefa `task_motion_ctrl` (Core 1, Prio 10, `1000 Hz`). Unifica `PROFILE_EXPLORE` e `PROFILE_FAST_RUN` consumindo `TRAJECTORY_CMD`; perfis `S-curve`/trapezoidal para todas as primitivas `SEG_*`, PID cascata + feedforward RLS + centralização Fuzzy-PID, trava frontal IR recalibrada (`8,5 mm` hard stop, `58,0 mm` engage, `31,45 mm` target no envelope), **micro-recuo pré-pivô** (`< 18 mm -> 24 mm`, máx. `20 mm`), **limitador preditivo de corrente DRV8833** (`prv_clamp_current_u`, `<= 1,45 A` @ `8,4 V`) antes do anti-windup, detecção de stall (`220 ms`) e parada absoluta em Slow Decay no `SEG_STOP_GOAL`.
  - **Tópicos:** Consome `TRAJECTORY_CMD`, `SYSTEM_STATE`, `ROBOT_POSE`, `ODOM_RAW`, `IR_DIST`; publica `MOTOR_TELEM` (`1 kHz`).
  - **Memória:** 197 B DRAM estática (`s_mc`); stack 5.120 B alocada na criação.
  - **Invariante:** Em `STATE_CALIBRATING`, cede posse de `drv_drv8833` para `imu_auto_calib_run()`; em `STATE_GOAL_STOPPED`, retém freio Slow Decay (`drv_drv8833_brake_all()`).

---

### 6.13 `components/mm_maze_map/` (Mapa Bayesiano, Quiralidade e Geometria Real)

- **`components/mm_maze_map/CMakeLists.txt`**: `SRCS "src/maze_map.c"`, `REQUIRES freertos esp_timer log mm_config mm_topic_bus`, `-std=gnu17 -Wall -Wextra`.
- **`components/mm_maze_map/include/maze_map.h`**:
  - Macros `MAZE_LOGODDS_MAX/BORDER/CONF_THRESH/OBS_EVENT/OBS_CONT`, `MAZE_DIM_ANOMALY_THRESH_MM` (`15.0f`).
  - Tipos `maze_geom_obs_t`, `maze_pose_shift_cb_t`.
  - Funções (10 assinaturas exatas em `maze_map.h`): `esp_err_t maze_map_reset(uint8_t size, maze_goal_mode_t goal_mode)`, `esp_err_t maze_map_set_goal_mode(maze_goal_mode_t mode)`, `esp_err_t maze_map_update_wall_bayes(maze_map_t *map, uint8_t x, uint8_t y, maze_dir_t dir, bool wall_observed, float llr_magnitude)`, `esp_err_t maze_map_resolve_handedness(maze_map_t *map, maze_dir_t opening_dir, float *out_pose_shift_x_mm)`, `esp_err_t maze_map_update_geometry(maze_map_t *map, uint8_t x, uint8_t y, const maze_geom_obs_t *obs)`, `bool maze_map_is_open_2x2(const maze_map_t *map, uint8_t base_x, uint8_t base_y)`, `bool maze_map_find_open_2x2(const maze_map_t *map, uint8_t *out_base_x, uint8_t *out_base_y)`, `esp_err_t maze_map_register_pose_shift_cb(maze_pose_shift_cb_t cb, void *user_ctx)`, `bool maze_map_consume_pending_pose_shift(float *out_dx_mm, float *out_dy_mm)`, `esp_err_t maze_map_start_task(void)`.
- **`components/mm_maze_map/src/maze_map.c`**:
  - **Responsabilidade:** Opera sobre `maze_map_t` central em BSS (`topic_bus`); atualiza log-odds simetricamente entre células vizinhas (`MAPPER_SIDE_TANG_MAX_MM=68,0 mm` para `L_SIDE=50,1 mm`); resolve quiralidade; mede `width_x/length_y/free_gap/center` (±30 mm), marca `CELL_FLAG_DIM_ANOMALY` e reduz `max_safe_v_mm_s` com piso `2,0 mm` na folga real (`min_gap - ROBOT_WIDTH_MM`); detecta e confirma sala aberta 2×2 para `GOAL_MODE_CENTER` e **`GOAL_MODE_AUTO_2X2`** em qualquer coordenada; roda `task_mapper` (Core 0, Prio 6, `100 Hz`).
  - **Tópicos:** Consome `SYSTEM_STATE`, `CELL_EVENT`, `ROBOT_POSE`, `IR_DIST`; escreve no mapa central (`release_write(true)` -> `MAZE_SUMMARY`).
  - **Memória:** 4.234 B DRAM estática (stack 4.096 B).
  - **Invariante:** Só mapeia em `STATE_EXPLORING` e `STATE_RETURNING_HOME`; dispara callback `s_pose_shift_cb` **fora** do mutex do mapa.

---

### 6.14 `components/mm_maze_solver/` (Flood Fill, Dijkstra/A* e Otimalidade)

- **`components/mm_maze_solver/CMakeLists.txt`**: `SRCS "src/maze_solver.c"`, `REQUIRES log mm_config mm_maze_map`, `PRIV_REQUIRES freertos`, `-std=gnu17 -Wall -Wextra`.
- **`components/mm_maze_solver/include/maze_solver.h`**: Declara `esp_err_t solver_flood_fill(...)`, `esp_err_t solver_flood_fill_to_target(...)`, `esp_err_t solver_flood_fill_nearest_unvisited(const maze_map_t *map, uint8_t cur_x, uint8_t cur_y, maze_dir_t cur_dir, uint8_t *out_next_x, uint8_t *out_next_y, maze_dir_t *out_next_dir)`, `esp_err_t solver_dijkstra_weighted(...)`, `esp_err_t solver_check_optimality(...)`, `esp_err_t solver_return_explore_step(...)`.
- **`components/mm_maze_solver/src/maze_solver.c`**:
  - **Responsabilidade:** Flood Fill com fila circular `256` (incluindo `solver_flood_fill_nearest_unvisited()` com `seed_count` `uint16_t` para suportar todas as 256 células no modo `AUTO_2X2`); Dijkstra/A* em grafo `1024` estados `(x,y,dir)` com heurística dinâmica `SOLVER_A_STAR_MIN_STEP_MS` condicionada a `ROBOT_CAN_DIAG_45`, gate de diagonais `L-R-L-R` via `ROBOT_CAN_DIAG_45(min_gap)`, curvas limitadas por `free_gap` e meia-volta `180°`; `solver_check_optimality` e retorno inteligente `d_start + d_goal`.
  - **Memória:** `98 B` em DRAM (mutex + `s_heap_size`) e **`23.064 B` em PSRAM (`EXT_RAM_BSS_ATTR`)** para os 12 buffers de busca (inclui `s_unvis_seeds[256][2]`). Zero structs grandes na stack.

---

### 6.15 `components/mm_trajectory/` (Clotoide, Diagonais e Forward–Backward Pass)

- **`components/mm_trajectory/CMakeLists.txt`**: `SRCS "src/trajectory_planner.c"`, `REQUIRES log mm_config mm_maze_map mm_maze_solver`, `-std=gnu17 -Wall -Wextra`.
- **`components/mm_trajectory/include/trajectory_planner.h`**:
  - Macros `TRAJ_CLOTHOID_NOMINAL_MM` (`15.0f`), `TRAJ_CORNER_MARGIN_MM` (`10.0f`).
  - Funções (2 assinaturas exatas em `trajectory_planner.h`): `esp_err_t trajectory_compile_path(const maze_map_t *map, const maze_path_t *path, motion_profile_mode_t mode, float mu_floor, uint32_t *seq_counter, motion_segment_t *out_segs, uint16_t max_segs, uint16_t *out_count)`, `esp_err_t trajectory_build_explore_step(const maze_map_t *map, uint8_t cur_x, uint8_t cur_y, maze_dir_t cur_dir, uint8_t next_x, uint8_t next_y, maze_dir_t next_dir, float cur_pose_x_mm, float cur_pose_y_mm, float cur_v_mm_s, bool allow_smooth_arc, bool stop_at_end, uint32_t *seq_counter, motion_segment_t *out_segs, uint16_t max_segs, uint16_t *out_count)`.
- **`components/mm_trajectory/src/trajectory_planner.c`**:
  - **Responsabilidade:** Compila `maze_path_t` + geometria real em `motion_segment_t` contínuos; aplica gate `ROBOT_CAN_DIAG_45` em diagonais 45°; em `prv_compute_safe_radius()` resolve as 3 restrições exatas (poste interno 45° `5,0 mm`, varredura externa do pneu `4,0 mm` com `ROBOT_TIRE_HALF_LEN_MM`, e limite intercelular) degradando automaticamente para `SEG_STRAIGHT` + `SEG_PIVOT` caso degenere; centra paradas/pivôs no envelope do chassi (`-ROBOT_ENVELOPE_OFFSET_X_MM = -16,95 mm`) em presença de parede frontal ou `SEG_STOP_GOAL` garantindo parada 100% dentro da zona objetivo (Regra 6.3 X TUR).
  - **Memória:** `0 B` de DRAM estática (`9.896 B` Flash Code).

---

### 6.16 `components/mm_console_viz/` (Visualizador ANSI VT100)

- **`components/mm_console_viz/CMakeLists.txt`**: `SRCS "src/console_viz.c"`, `REQUIRES freertos esp_timer log mm_config mm_topic_bus`, `-std=gnu17 -Wall -Wextra`.
- **`components/mm_console_viz/include/console_viz.h`**: Declara `esp_err_t console_viz_init(void)`, `esp_err_t console_viz_start_task(void)`, `esp_err_t console_viz_set_highlight_path(const maze_path_t *path)`, `void console_viz_clear_highlight_path(void)`, `void console_viz_set_enabled(bool enabled)`, `bool console_viz_is_enabled(void)`, `void console_viz_force_refresh(void)`.
- **`components/mm_console_viz/src/console_viz.c`**:
  - **Responsabilidade:** Tarefa `task_console_viz` (Core 0, Prio 2, `<= 10 Hz` via listener no `topic_bus`). Renderiza cabeçalho (incluindo `"CENTRO (2x2)"`, `"QUINA OPOSTA"` e `"AUTO (2x2)"`), grade `N×N` (`VIZ_STYLE_CELL_GOAL_CTR/CRN/AUTO`) e legenda com escrita única `fwrite()`.
  - **Tópicos:** Lê `SYSTEM_STATE`, `MAZE_SUMMARY`, `ROBOT_POSE`, `NAV_STATUS`, `MOTOR_TELEM` e `topic_bus_maze_acquire_read/release_read`.
  - **Memória:** `4.809 B` DRAM (stack `4.096 B` + lookup `256 B` + mutex) e **`8.192 B` em PSRAM (`EXT_RAM_BSS_ATTR` para `s_viz_buf`)**.
  - **Invariante:** Libera `topic_bus_maze_release_read()` ANTES do `fwrite()`; emite `\033[2J\033[H` na troca de tamanho/modo e `\033[H` incrementalmente.

---

### 6.17 `components/mm_supervisor/` (FSM 50 Hz e Planejador Tático)

- **`components/mm_supervisor/CMakeLists.txt`**: `SRCS "src/supervisor.c"`, `REQUIRES` todos os componentes operacionais + `freertos esp_timer log`, `-std=gnu17 -Wall -Wextra`.
- **`components/mm_supervisor/include/supervisor.h`**:
  - Macros `SUP_FAULT_NONE/BOOT_HW/ROUND_TIMEOUT/STALL_UNRECOVERABLE/CALIB_FAILED/NO_VALID_PATH/TRAJ_COMPILE`.
  - Funções (6 assinaturas exatas em `supervisor.h`): `esp_err_t supervisor_init(void)`, `esp_err_t supervisor_start_tasks(void)`, `void supervisor_set_calib_ok(bool calib_ok)`, `void supervisor_on_nvs_maze_loaded(bool auto_enter_fast_run)`, `robot_sys_state_t supervisor_get_state(void)`, `void supervisor_trigger_fault(uint32_t fault_code)`.
- **`components/mm_supervisor/src/supervisor.c`**:
  - **Responsabilidade:**
    - `task_supervisor` (Core 0, Prio 7, `50 Hz`): consome `HMI_EVENT` (`1` clique cicla `CENTER -> OPPOSITE_CORNER -> AUTO_2X2`; `2` = 6×6; `3` = 16×16; `4` = Fast Run via NVS; `Longo` = calibração em repouso ou abort em movimento), detecta aceno frontal, aplica budget `600 s`, recupera stall e lê comandos UART0 (`esp_rom_output_rx_one_char()`): `'?'` ajuda, `'p'` pausa VT100, `'x'`/`'q'` aborta, `'g'`/`'s'`/`'y'` confirma etapas interativas, e agenda `'e'`/`'m'`/`'c'`/`'k'`/`'z'`.
    - `task_nav_planner` (Core 0, Prio 5, `50 Hz`): executa autocalibração propagando `drv_encoder_pcnt_set_scale()`, exploração `AUTO_2X2` com `solver_flood_fill_nearest_unvisited()`, retorno e Fast Run; executa diagnósticos em `IDLE/FAULT`: `'e'` (sensores + escalas L/R + pinos dinâmicos + crosstalk IR), `'m'` (6 etapas sequenciais `350–700 ms` com pausas de `600 ms` e pré-rampa `50 ms` @ `0,45` até `0,85`), `'c'` (assistente 5 voltas CPR + `360,0 mm` salvo em `calib_v2`), `'k'` (crosstalk IR livre salvo em `calib_v2`) e `'z'` (`prv_planner_run_diag_reset_calib()`, apaga `calib_v2` da NVS e restaura defaults do CAD em RAM).
  - **Tópicos:** Consome `HMI_EVENT`, `IR_DIST`, `ROBOT_POSE`; publica `SYSTEM_STATE`, `NAV_STATUS`, `TRAJECTORY_CMD`; lê/atualiza mapa central.
  - **Memória:** `11.125 B` DRAM (stacks `4.096 + 6.144 B` + TCBs + mutex) e **`19.480 B` em PSRAM (`EXT_RAM_BSS_ATTR` para `s_fast_segs[256]`, `s_planner_path`, `s_fast_best_path`)**.

---

## 7. Invariantes Críticos & Regras X TUR

1. **ESP-IDF v6.1.0 Estrito:** Nunca reintroduzir APIs legadas (`vTaskDelayUntil`, `driver/i2c.h`, `driver/pcnt.h`, `driver/mcpwm.h`, `driver/rmt.h`). Usar `xTaskDelayUntil`, `driver/i2c_master.h`, `driver/pulse_cnt.h`, `driver/mcpwm_prelude.h`, `driver/rmt_tx.h`, `esp_rom_crc32_le`.
2. **Segurança de Potência (`nSLEEP`):** `PIN_DRV_NSLEEP (GPIO4)` deve ir para `LOW` antes de criar/iniciar geradores MCPWM; `drv_drv8833_enable(false)` derruba `nSLEEP=0` e zera todas as saídas; limitador EMF em `motion_ctrl.c` restringe corrente preditiva a `<= 1,45 A` em bateria `8,4 V`.
3. **Pinos Proibidos:** Nunca utilizar `GPIO6..11` (Flash), `GPIO16..17` (PSRAM) ou `GPIO12` (MTDI strapping) como I/O funcional.
4. **Multiplexação I2C1 (`GPIO5` / `GPIO15`):** Todo bus recovery em `I2C1` deve desbloquear `GPIO15` manualmente e invalidar `s_active_sda = GPIO_NUM_NC`.
5. **PCNT 4×:** Sempre chamar `pcnt_unit_add_watch_point(+30000)` e `(-30000)` antes de `pcnt_unit_enable()` com `accum_count = 1`.
6. **WS2812B (`GPIO27`):** Manter timings `XL-0807RGBC-WS2812B` (`3/16` e `8/12` ticks @ `10 MHz`), ordem `GRB` e limite máximo de `25%` (`64/255`).
7. **Referencial `IMU_RAW`:** `mm_drv_lsm6ds3` publica no frame nativo do chip em SI; apenas `mm_kinematics` aplica `gyro_bias`, `R_imu_to_body`, `g_local` e `r_imu_m`.
8. **Blindagem de DRAM e Stack:** Nunca alocar `maze_map_t`, `maze_path_t` ou `motion_segment_t[]` grandes na stack de tasks. Buffers pesados não-ISR/não-DMA ficam em PSRAM (`EXT_RAM_BSS_ATTR`), mantendo stacks, TCBs, mutexes, filas e buffers SPI-Flash em DRAM interna (`< 55%`).
9. **Parada na Meta (Regra 6.3 X TUR):** Em `PROFILE_FAST_RUN`, o planejador e o controlador devem impor `SEG_STOP_GOAL` (`stop_at_end = true`, `v_exit = 0.0f`) com freio Slow Decay absoluto dentro da zona objetivo.
10. **Sem Wireless e Dentro do Tempo:** Bluetooth/Wi-Fi desabilitados; rodada máxima estritamente limitada a `TUR_ROUND_LIMIT_MS` (`600.000 ms` = 10 min).
