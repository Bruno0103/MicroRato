<div align="center">

# 🐭 MicroRato — Micromouse Autônomo (X TUR UFU 2026)

**Plataforma autônoma de competição desenvolvida do zero em C17 sobre `ESP32-WROVER-E` (`ESP-IDF v6.1.0` / FreeRTOS SMP Dual-Core), integrando autocalibração inercial $SO(3)$ livre de CAD, fusão EKF 6-DOF no domínio espacial, detecção física de colisão/patinagem/buracos com ZUPT, relocalização topológica HMM independente dos encoders, controle cascata RLS + Fuzzy-PID a 1 kHz e planejamento ortogonal *Flood Fill* / Dijkstra-A\*.**

[![Framework](https://img.shields.io/badge/ESP--IDF-v6.1.0-E7352C?logo=espressif&logoColor=white)](CMakeLists.txt)
[![Language](https://img.shields.io/badge/C-GNU17%20(-Wall%20-Wextra)-00599C?logo=c&logoColor=white)](main/main.c)
[![MCU](https://img.shields.io/badge/MCU-ESP32--WROVER--E%20%40%20240MHz-1F4E78)](sdkconfig.defaults)
[![Tests](https://img.shields.io/badge/Host%20C17%20Tests-12%20Suites%20%7C%203903%20Checks-2EA44F)](tests/host_sim/test_micromouse_suite.c)
[![Competition](https://img.shields.io/badge/X%20TUR-UFU%202026-8B5CF6)](docs/X_TUR___Guia_de_Projeto__Regras_e_Avaliacao_Atualizado.pdf)
[![Docs](https://img.shields.io/badge/Tratado%20Te%C3%B3rico-170%20P%C3%A1ginas-0EA5E9)](docs/relatorio_teorico/main.pdf)

<br>

<img src="docs/assets/cad_iso_hero.png" alt="Render CAD 3D isométrico do Micromouse MicroRato no Autodesk Fusion 360" width="82%">

<p><em>Conjunto eletromecânico completo modelado no Autodesk Fusion 360: chassi em policarbonato com envelope <strong>136,2 &times; 103,1 mm</strong>, par de moto-redutores N20 100:1, bateria Li-Ion 2S 18650, driver DRV8833, regulador buck MP1584EN, IMU LSM6DS3, 3&times; sensores ópticos APDS-9960, esfera de apoio (ball caster) e placa controladora ESP32-WROVER-E.</em></p>

[Visão Geral e Regras X TUR](#-visão-geral-e-conformidade-com-o-x-tur) •
[Design CAD 3D e Hardware](#-design-mecânico-3d-hardware-e-pinout) •
[Arquitetura SMP](#-arquitetura-de-firmware-em-tempo-real-freertos-smp) •
[Engenharia e Algoritmos](#-pilares-algorítmicos-e-engenharia-embarcada) •
[Operação em Campo](#-operação-em-campo-ihm-e-console-uart0) •
[Build e Testes](#-como-compilar-gravar-e-executar-testes) •
[Métricas](#-métricas-verificadas-de-memória-e-validação)

</div>

---

## 🎯 Visão Geral e Conformidade com o X TUR

O projeto **MicroRato** foi concebido de forma independente na **Universidade Federal de Uberlândia (UFU — FEELT)** para competir na modalidade **Micromouse** do **X Torneio Universitário de Robótica (X TUR 2026)**. Toda a cadeia de percepção, fusão sensorial, controle embarcado em malha fechada e navegação autônoma roda localmente no microcontrolador — sem qualquer rádio (`CONFIG_BT_ENABLED=n`, sem Wi-Fi) — com documentação matemática completa no [Tratado Teórico (170 páginas)](docs/relatorio_teorico/main.pdf) e guia prático no [Manual de Operação](docs/manual_operacao/manual_microrato.pdf).

### Requisitos Oficiais do Regulamento vs. Solução Implementada

| Critério do [Regulamento X TUR 2026](docs/X_TUR___Guia_de_Projeto__Regras_e_Avaliacao_Atualizado.pdf) | Exigência da Competição | Implementação Verificada no MicroRato |
| :--- | :--- | :--- |
| **Envoltória em planta (Seção 6.1)** | Comprimento $\le 160{,}0\text{ mm}$ e largura $\le 160{,}0\text{ mm}$ | **`136,2 mm × 103,1 mm`** (raio máximo de varredura em pivô `77,3 mm`, folga lateral nominal `14,4 mm`) |
| **Geometria do labirinto (Seção 6.2)** | Célula `180 × 180 mm`, parede `15 mm` ($\times$ `60 mm` alt.), vão `165 mm` ($\pm\approx 1\text{ mm}$) | Margem construtiva robusta de **`±5,0 mm`** (`155,0..175,0 mm`), plano IR em $z = 25{,}3\text{ mm}$ (acima do feixe de cronometragem de `10 mm`) |
| **Fases e grades suportadas (Seção 6.4)** | Classificatória **`6 × 6`** e Final **`16 × 16`** | Seleção direta via botão `Key1` (2 ou 3 cliques), origem SW `(0,0)` com saída Norte e suporte a alvo `CENTER`, `OPPOSITE_CORNER` e `AUTO_2X2` |
| **Autossuficiência e segurança (Seção 6.1/6.3)** | Processamento/energia 100% a bordo, proibição de comando externo após largada | Bateria **Li-Ion 2S 18650** (`7,2–8,4 V`) + **BMS HW-391**, RF desabilitado e seleção de prova apenas por botão físico ou aceno óptico |
| **Tempo de acesso e penalidades (Seção 6.3)** | Teto de **`10 min` (`600 s`)** por equipe; remoção manual soma `+15 s` | Budgets exploratórios internos (`90 s` em `6×6` / `240 s` em `16×16`) + corte duro em **`600.000 ms`** (`TUR_ROUND_LIMIT_MS`) e recuperação autônoma pós-colisão sem toque |
| **Validação da Corrida Rápida (Seção 6.3)** | Obrigatório cruzar a linha de partida e **parar totalmente dentro da zona objetivo** | Primitiva dedicada **`SEG_STOP_GOAL`** com frenagem *Slow Decay* e confirmação $v \le 14\text{ mm/s}$ antes de sinalizar chegada (`STATE_GOAL_STOPPED`) |

<div align="center">
<img src="docs/assets/fig_arena_xtur.png" alt="Geometria normativa da arena X TUR, envoltória CAD 136,2 x 103,1 mm e sistema global de coordenadas" width="86%">
<br>
<em>Normatização geométrica da célula X TUR, tolerância de parede (±5,0 mm), corte transversal de sensores e referencial global (Norte = +Y, Leste = +X) — extraído de <a href="docs/relatorio_teorico/main.pdf">docs/relatorio_teorico/main.pdf</a>.</em>
</div>

---

## ⚙️ Design Mecânico 3D, Hardware e Pinout

O layout físico concentra as massas próximas ao eixo motriz traseiro e apoia o conjunto dianteiro sobre uma esfera *ball caster* de `12 mm`, mantendo três sensores ópticos `APDS-9960` em posição ortogonal frontal e laterais para medição simultânea do corredor e detecção do aceno de largada sem contato.

<div align="center">
<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/assets/cad_top_view.png" alt="Vista superior CAD do MicroRato mostrando ESP32, buck converter, DRV8833, IMU LSM6DS3, baterias 18650 e rodas" width="100%">
      <br><sub><b>Vista Superior (CAD Fusion 360):</b> posicionamento de ESP32-WROVER-E, MP1584EN (4R7), DRV8833, LSM6DS3 e pack 2S 18650.</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/assets/cad_front_iso.png" alt="Vista isométrica frontal-esquerda CAD destacando os três módulos APDS-9960, ball caster e caixa de redução N20" width="100%">
      <br><sub><b>Vista Isométrica Frontal (CAD Fusion 360):</b> arranjo ortogonal dos 3× APDS-9960, ball caster de 12 mm e transmissão N20 100:1.</sub>
    </td>
  </tr>
</table>
</div>

### Especificação dos Subsistemas Eletromecânicos

| Subsistema | Componente Real | Parâmetros Chave em Hardware e Firmware |
| :--- | :--- | :--- |
| **Unidade de Controle** | `ESP32-WROVER-E` (`Waveshare DEV-KIT-XX`) | Dual-Core Xtensa LX6 @ `240 MHz`, Flash `16 MB` QIO (`80 MHz`), PSRAM `8 MB` Quad (`80 MHz`), UART0 @ `921600 bps` |
| **Propulsão e Odometria** | `2× Micro Motor N20` (`7,2–8,4 VDC`) | Redução **`100:1`**, **`150 RPM`**, encoder magnético quadratura $4\times$ (`7 PPR × 4 × 100 = 2800 CPR/roda`), rodas `Ø66,5 mm` (`0,07461 mm/tick`), bitola `111,2 mm` |
| **Estágio de Potência** | Módulo Ponte-H dupla `DRV8833` | PWM MCPWM a `25 kHz` (`800 ticks`) em modo **`Slow Decay` (freio regenerativo ativo)**, limite `±0,95` de *duty*, limitador preditivo de corrente $\le 1{,}45\text{ A}$ |
| **Sensor Inercial (IMU)** | `LSM6DS3` 6-DOF (I2C0 @ `400 kHz`) | Acelerômetro `±4 g` e giroscópio `±1000 dps` amostrados a **`400 Hz`** via ISR `esp_timer` (`2500 us`), montagem em **posição/orientação 3D arbitrária** |
| **Sensores Ópticos IR** | `3× APDS-9960` (`0x39`) | Frontal em `I2C0` e Laterais E/D em `I2C1` multiplexado por **SDA-Mux via GPIO Matrix**, taxa **`200 Hz`**, mediana-3 + rejeição `PGSAT` + ajuste não linear LM |
| **Alimentação e Potência** | `2× 18650 Li-Ion` + `BMS HW-391` + `MP1584EN` | Barramento motor direto `7,2–8,4 V` (`VM`), regulador buck `MP1584EN` (`5 V` lógico) para lógica ESP32/sensores |
| **IHM Embarcada** | Botão `Key1` + LED RGB `XL-0807RGBC-WS2812B` | `Key1` (`GPIO0`) com detecção 1–4 cliques e pressão longa; LED endereçável via RMT TX (`10 MHz`, ordem `GRB`, brilho capado em `25%`) |

### Mapeamento Completo de Pinos ([`board_pins.h`](components/mm_config/include/board_pins.h))

| Macro (`board_pins.h`) | GPIO | Periférico / Função | Notas Elétricas e Restrições de Segurança |
| :--- | :---: | :--- | :--- |
| `PIN_BTN_BOOT` | `GPIO0` | Botão `Key1` (ativo `LOW`) | *Pull-up* externo onboard + interno; trava anti-pulso DTR no boot |
| `PIN_RGB_WS2812` | `GPIO27` | RMT TX (`WS2812B` via `R1`) | Exclusivo do LED RGB (`10 MHz`, teto `64/255`) |
| `PIN_I2C0_SDA` / `SCL` | `GPIO21` / `22` | Barramento `I2C_NUM_0` @ `400 kHz` | `APDS9960_FRONT (0x39)` + `LSM6DS3 (0x6A/0x6B)`, filtro *glitch* = 7 |
| `PIN_I2C1_SCL` | `GPIO23` | `I2C_NUM_1` SCL compartilhado | Clock único `400 kHz` para `APDS9960_LEFT` e `APDS9960_RIGHT` |
| `PIN_I2C1_SDA_LEFT` | `GPIO5` | `I2C_NUM_1` SDA Esquerdo (`0x39`) | Alternado dinamicamente via GPIO Matrix (`I2CEXT1_SDA_OUT/IN_IDX`) |
| `PIN_I2C1_SDA_RIGHT` | `GPIO15` | `I2C_NUM_1` SDA Direito (`0x39`) | Canal inativo mantido em OD HIGH (`MTDO` HIGH no boot) |
| `PIN_ENC_L_A` / `L_B` | `GPIO13` / `14` | PCNT Unit 0 (Encoder Esq. $4\times$) | Glitch `1000 ns`, sinal lógico `ENC_LEFT_DIR_SIGN = -1` (caixa 100:1) |
| `PIN_ENC_R_A` / `R_B` | `GPIO18` / `19` | PCNT Unit 1 (Encoder Dir. $4\times$) | Glitch `1000 ns`, sinal lógico `ENC_RIGHT_DIR_SIGN = -1` (caixa 100:1) |
| `PIN_DRV_AIN1` / `AIN2` | `GPIO25` / `33` | MCPWM G0 Op. 0 (Motor Esquerdo) | `25 kHz`, `MOTOR_LEFT_DIR_SIGN = -1.0f` para avanço frontal `+X` |
| `PIN_DRV_BIN1` / `BIN2` | `GPIO26` / `32` | MCPWM G0 Op. 1 (Motor Direito) | `25 kHz`, `MOTOR_RIGHT_DIR_SIGN = -1.0f` para avanço frontal `+X` |
| `PIN_DRV_NSLEEP` | `GPIO4` | Saída `nSLEEP` do `DRV8833` | Forçada **`LOW`** no boot antes do MCPWM; desarma os dois canais em falha/abort |
| `PIN_BAT_ADC_OPT` / `NFAULT` | `GPIO35` / `36` | Opcionais (ADC bateria / `nFAULT`) | GPIOs somente entrada (*input-only*) reservados para telemetria opcional |

> [!IMPORTANT]
> **Pinos Estritamente Proibidos no Firmware:** `GPIO6..GPIO11` (barramento Flash SPI QIO), `GPIO16..GPIO17` (PSRAM Quad interna do `ESP32-WROVER-E`) e `GPIO12` (strapping `MTDI` para tensão `VDD_SDIO`).

---

## 🧠 Arquitetura de Firmware em Tempo Real (FreeRTOS SMP)

O software é estruturado como um **grafo acíclico dirigido (DAG) em 4 camadas** composto por **16 componentes** isolados em [`components/`](components) mais o ponto de entrada [`main/main.c`](main/main.c). Toda a comunicação inter-tarefas ocorre sem alocação dinâmica (*zero-allocation*) através do barramento estático [`mm_topic_bus`](components/mm_topic_bus/include/topic_bus.h) (`9` *mailboxes Overwrite/Peek*, `3` filas FIFO e mapa central protegido por *mutex*).

<div align="center">
<img src="docs/assets/fig_arquitetura_smp.png" alt="Arquitetura FreeRTOS SMP dual-core, barramento estático mm_topic_bus em DRAM BSS, particionamento PSRAM e multiplexação SDA-Mux no I2C1" width="90%">
<br>
<em>Escalonamento SMP Dual-Core (Core 1 em tempo real crítico vs. Core 0 de supervisão/planejamento), barramento lock-free/estático e hardware I2C1 SDA-Mux (<a href="docs/relatorio_teorico/main.pdf">Tratado Teórico, Cap. 9</a>).</em>
</div>

### Mapa Determinístico das 10 Tasks FreeRTOS (`CONFIG_FREERTOS_HZ = 1000`)

| Core | Task FreeRTOS | Módulo Fonte | Prio | Taxa / Período | Stack (B) | Responsabilidade Principal |
| :---: | :--- | :--- | :---: | :---: | :---: | :--- |
| **Core 1** (`APP`) | `task_odom_pcnt` | [`drv_encoder_pcnt.c`](components/mm_drv_motors/src/drv_encoder_pcnt.c) | `10` | `1000 Hz` (`1 ms`) | `3.584` (est.) | Leitura PCNT $4\times$ L/R e janela deslizante anti-quantização (`ODOM_RAW`) |
| **Core 1** (`APP`) | `task_motion_ctrl` | [`motion_ctrl.c`](components/mm_motion_ctrl/src/motion_ctrl.c) | `10` | `1000 Hz` (`1 ms`) | `5.120` | Controle cascata PID/Stanley, RLS (`100 Hz`), *S-curve*, proteção EMF (`MOTOR_TELEM`) |
| **Core 1** (`APP`) | `task_i2c0_imu_front` | [`drv_lsm6ds3.c`](components/mm_drv_lsm6ds3/src/drv_lsm6ds3.c) | `9` | `400 Hz` / `200 Hz` | `4.096` (est.) | `esp_timer` ISR (`2500 us`) acorda task; leitura burst IMU (`400 Hz`) + IR frontal (`200 Hz`) |
| **Core 1** (`APP`) | `task_state_est` | [`state_estimator.c`](components/mm_kinematics/src/state_estimator.c) | `9` | `1000 Hz` (`1 ms`) | `6.144` | EKF 6-DOF + `kinematics_fusion.c` + ZUPT + buffer espacial `2 mm` (`ROBOT_POSE`) |
| **Core 1** (`APP`) | `task_i2c1_ir_sides` | [`drv_apds9960.c`](components/mm_drv_apds9960/src/drv_apds9960.c) | `8` | `200 Hz` (`5 ms`) | `4.096` (est.) | Leitura alternada `APDS9960_LEFT`/`RIGHT` via SDA-Mux sem conflito de endereço `0x39` |
| **Core 0** (`PRO`) | `task_supervisor` | [`supervisor.c`](components/mm_supervisor/src/supervisor.c) | `7` | `50 Hz` (`20 ms`) | `4.096` (est.) | FSM global de 10 estados, detector de aceno, orçamento `600 s`, stall/impact recovery |
| **Core 0** (`PRO`) | `task_mapper` | [`maze_map.c`](components/mm_maze_map/src/maze_map.c) | `6` | `100 Hz` (`10 ms`) | `4.096` (est.) | *Log-odds* Bayesiano, anomalia `±5 mm`, quiralidade, `CELL_TRUTH` e relocalização HMM |
| **Core 0** (`PRO`) | `task_nav_planner` | [`supervisor.c`](components/mm_supervisor/src/supervisor.c) | `5` | `50 Hz` (`20 ms`) | `6.144` | Calibração 3D, *Flood Fill*, Dijkstra/A\*, retorno exato invertido e compilador *Fast Run* |
| **Core 0** (`PRO`) | `task_hmi_led_btn` | [`hmi_manager.c`](components/mm_hmi/src/hmi_manager.c) | `4` | `100 Hz` (`10 ms`) | `3.584` (est.) | Debounce `25 ms` de `Key1` (1–4 cliques / longo) e animações WS2812B RMT |
| **Core 0** (`PRO`) | `task_console_viz` | [`console_viz.c`](components/mm_console_viz/src/console_viz.c) | `2` | `<= 10 Hz` (`100 ms`) | `4.096` (est.) | Painel ASCII/ANSI VT100 + parser de comandos de bancada na UART0 (`921600 bps`) |

> **Análise de Escalonabilidade (Liu–Layland RTA no Core 1):** utilização total de CPU calculada em **$\mathbf{52{,}8\%}$** frente à cota para 5 tarefas periódicas ($\mathbf{74{,}35\%}$), mantendo **$47{,}2\%$** de folga para ISRs de I2C/timers e latência I2C efetiva abaixo de `20%` no `I2C0` e `12,2%` no `I2C1`.

<details>
<summary><b>Mapa DAG Completo dos 16 Componentes Modulares (<code>components/mm_*</code>)</b></summary>

1. **Camada 0 — Contratos, Memória e Barramento:**
   - [`mm_config`](components/mm_config/include): definições header-only ([`board_pins.h`](components/mm_config/include/board_pins.h), [`robot_params.h`](components/mm_config/include/robot_params.h), [`calib_types.h`](components/mm_config/include/calib_types.h), [`maze_types.h`](components/mm_config/include/maze_types.h), [`motion_types.h`](components/mm_config/include/motion_types.h)).
   - [`mm_topic_bus`](components/mm_topic_bus): barramento Pub/Sub em DRAM BSS (`topic_types.h`, `topic_bus.h`, `topic_bus.c`).
   - [`mm_storage`](components/mm_storage): persistência NVS com integridade `esp_rom_crc32_le` (`calib_v3` e `maze_v1`, buffer transitório em DRAM interna compatível com escrita SPI Flash).
2. **Camada 1 — HAL e Drivers de Baixo Nível (ESP-IDF v6.1 Nativo):**
   - [`mm_hal_i2c`](components/mm_hal_i2c): mestre `I2C0`/`I2C1` (`driver/i2c_master.h`), leituras split e SDA-Mux com *bus recovery* seguro (`GPIO5`/`GPIO15`).
   - [`mm_drv_apds9960`](components/mm_drv_apds9960): 3 canais ópticos `0x39`, filtro anti-`PGSAT`, mediana-3 e gate cinemático via `ROBOT_POSE`.
   - [`mm_drv_lsm6ds3`](components/mm_drv_lsm6ds3): sonda adaptativa `0x6A`/`0x6B` e amostragem `400 Hz` no referencial bruto do chip.
   - [`mm_drv_motors`](components/mm_drv_motors): Ponte-H MCPWM `25 kHz` Slow Decay (`drv_drv8833.c`) + encoders PCNT $4\times$ (`drv_encoder_pcnt.c`) com janela deslizante de `8 ms`.
   - [`mm_hmi`](components/mm_hmi): driver RMT `WS2812B` (`drv_ws2812_rmt.c`) e gerenciador de eventos de botão/LED (`hmi_manager.c`).
3. **Camada 2 — Estimação, Aprendizado e Controle Embarcado:**
   - [`mm_ml_adaptive`](components/mm_ml_adaptive): RLS $3\times 3$ (`100 Hz`), predição sem encoder (`ml_rls_predict_vel_mm_s`), Fuzzy-PID Sugeno, atrito $\mu_{\mathrm{piso}}$ e filtro anti-tremor `ml_heading_vib_step`.
   - [`mm_kinematics`](components/mm_kinematics): álgebra $SO(3)$ (`imu_math.c`), autocalibração em 4 fases + metrologia longa (`imu_auto_calib.c`), fusão física/ZUPT (`kinematics_fusion.c`) e EKF 6-DOF espacial (`state_estimator.c`).
   - [`mm_motion_ctrl`](components/mm_motion_ctrl): malha unificada `1000 Hz`, perfil *S-curve* espacial, pivôs suaves de 90°, alinhamento em `0/1/2` paredes (Stanley) e limitador EMF.
4. **Camada 3 — Inteligência Espacial, Trajetória e Supervisão:**
   - [`mm_maze_map`](components/mm_maze_map): grade `16 × 16` Bayesiana (`maze_map.c`), `CELL_TRUTH`, quiralidade e relocalização HMM sem encoders (`maze_reloc.c`).
   - [`mm_maze_solver`](components/mm_maze_solver): Flood Fill otimista, Dijkstra/A\* calibrado (`680 ms`/pivô 90°), verificação exata de otimalidade e inversão de melhor rota de retorno (`maze_solver.c`, `23 KB` em PSRAM).
   - [`mm_trajectory`](components/mm_trajectory): compilador ortogonal puro com redução cossenoidal em curvas 90° e passe *Forward–Backward* (`trajectory_planner.c`).
   - [`mm_console_viz`](components/mm_console_viz): quadro de telemetria ANSI VT100 e diagnósticos interativos (`console_viz.c`, buffer em PSRAM).
   - [`mm_supervisor`](components/mm_supervisor): máquina de estados global, rotinas `'e'`, `'m'`, `'c'`, `'k'`, `'z'`, contagem de `10 min` e recuperação pós-impacto (`supervisor.c`, `29 KB` em PSRAM).

</details>

---

## 🔬 Pilares Algorítmicos e Engenharia Embarcada

### 1. Autocalibração Inercial $SO(3)$ Livre de CAD, Metrologia Longa e Óptica (`calib_v3`)

Diferentemente de arquiteturas amarradas a uma orientação fixa de soldagem do sensor, o MicroRato determina autonomamente toda a cinemática tridimensional na rotina [`imu_auto_calib_run()`](components/mm_kinematics/src/imu_auto_calib.c) e persiste o resultado em NVS (`calib_v3` com CRC-32):

- **Qualquer orientação e posição 3D da IMU:** na Fase 1 (estática, `1,0 s`, filtro de Welford) extrai-se o vetor gravidade $\mathbf{g}_{\text{chip}}$ e o *bias* do giroscópio; na Fase 2 (giros simétricos `+90° -> -90° -> 0°`) aplica-se autodecomposição de Jacobi $3\times 3$ e correlação cruzada assinalada para descobrir a projeção exata do vetor de guinada da pista sobre os três eixos `(x, y, z)` do chip (`yaw_axis_chip[3]`) e seu fator de escala (`gyro_yaw_scale`). Na Fase 3 (pulso linear `±70 mm` + rotações `±90°`), constrói-se $R_{\text{imu}\to\text{body}} \in SO(3)$ por ortonormalização dupla de Gram–Schmidt e resolve-se por OLS acoplado $3\times 3$ o braço de alavanca físico $\mathbf{r}_{\text{imu}} = [r_x, r_y, r_z]^\top$ sem nenhum *prior* de CAD (`IMU_LEVER_*_CAD_M = 0.0f`).
- **Metrologia Longa das Rodas (`18 × 16 cm = 2880 mm`):** assistente `'c'` percorre `16` células reais compensando derrapagens sinalizadas pela IMU, rejeitando vibrações espúrias via mediana e desvio absoluto mediano (**MAD**) por bloco e corrigindo deriva angular ($\cos\psi$ e arco diferencial) para calibrar `ticks/bloco`, voltas do motor N20 100:1 e escalas independentes esquerda/direita.
- **Calibração Óptica LM Huber–Cauchy (`'k'`):** calibra *crosstalk* residual em campo aberto e ajusta por Levenberg–Marquardt robusto (perda Huber–Cauchy) a curva não linear dos `3× APDS-9960` para o vão real `165,0 ± 5,0 mm`.

### 2. Fusão Sensorial EKF 6-DOF + `kinematics_fusion.c` (ZUPT, Colisão, Patinagem e Buracos)

O estimador ([`state_estimator.c`](components/mm_kinematics/src/state_estimator.c) + [`kinematics_fusion.c`](components/mm_kinematics/src/kinematics_fusion.c)) propaga o vetor de estado $\mathbf{x} = [x,\, y,\, \theta,\, v,\, \omega,\, b_{\omega_z}]^\top$ a **1 kHz** sobre núcleo Joseph garantindo $\mathbf{P}^+ \succ 0$:

<div align="center">
<img src="docs/assets/fig_ekf_fusao.png" alt="Diagrama completo da fusão EKF 6-DOF, módulo kinematics_fusion.c, ZUPT e análise espacial em 128 bins" width="88%">
<br>
<em>Integração a 1 kHz entre predição RK2, âncora ZUPT, discriminador físico colisão vs. patinagem vs. buraco, atualização restrita Joseph e buffer espacial (<a href="docs/relatorio_teorico/main.pdf">Cap. 4</a>).</em>
</div>

- **Discriminador Físico em Tempo Real (`r_a = a_imu,x - a_enc,x`):** compara continuamente a aceleração inercial compensada com a derivada da velocidade dos encoders. Quando a roda patina (`slip_detected`: $|v_{\text{enc}}| \gg |v_{\text{imu,short}}|$), quando há impacto frontal rígido (`collision_detected`: desaceleração inercial intensa com travamento abrupto) ou quando o chassi atinge um desnível/buraco no piso (`bump_detected`: $|a_{b,z}| > 2{,}8\text{ m/s}^2$, retenção `80 ms`), o filtro:
  1. Infla a variância de observação da odometria ($\mathbf{R}_{\mathrm{enc}}$ em `25×`);
  2. Bloqueia inferências ópticas e de borda laterais;
  3. **Impõe congelamento restrito $K_5 = 0$ no ganho de Kalman sobre $b_{\omega_z}$**, blindando a referência de guinada contra impactos e ruídos estruturais.
- **ZUPT (*Zero-Velocity Update*) Autêntico:** quando encoders e giroscópio confirmam repouso real contínuo (`35 ms`), zera instantaneamente $\hat{v} \to 0$, $\hat{\omega} \to 0$ e realiza ancoragem posicional limpa sem zerar o estado em curvas contínuas.
- **Degradação Graciosa Sem Sensores (`SENSOR_HEALTH_*`):** opera continuamente em pista real ou **área aberta sem paredes (`[OPEN]`)**, além de sobreviver à perda total ou parcial de IMU (`[NO-IMU]`), sensores ópticos (`[NO-IR]`) ou encoders (`[NO-ENC]`, acionando o modelo inverso `ml_rls_predict_vel_mm_s()` a partir do esforço PWM).

### 3. Malha Cascata a 1 kHz, Pivôs Estritos de 90° e ML Adaptativo

<div align="center">
<img src="docs/assets/fig_controle_cascata.png" alt="Arquitetura completa da malha de controle cascata a 1000 Hz integrada ao RLS 3x3, Fuzzy-PID Sugeno e anti-tremor ML" width="90%">
<br>
<em>Malha interna cascata de velocidade/guinada a 1 kHz, geração S-curve no domínio espacial e aprendizado adaptativo a 100 Hz (<a href="docs/relatorio_teorico/main.pdf">Cap. 5</a>).</em>
</div>

- **Exclusivamente Retas + Pivôs no Próprio Eixo de 90° (`SEG_PIVOT`):** curvas em arco e diagonais foram eliminadas para evitar erros de medição oblíqua e escorregamento diferencial. Nos últimos `90 mm` antes de cada mudança de direção, uma rampa cossenoidal reduz suavemente a velocidade linear; o giro ocorre com perfil *S-curve* angular (`jerk` máximo `85 rad/s³`, pouso linear nos últimos $\sim 8^\circ$, ganhos escalonados `Kp×0,72 / Ki×0,45 / Kd×1,15`) enquanto `turn_gating_active` (+`60 ms` de assentamento) suspende coleta lateral no mapa.
- **Filtro Anti-Tremor com Conservação de Integral:** [`ml_adaptive.c`](components/mm_ml_adaptive/src/ml_adaptive.c) aplica um biquad adaptativo (`70 Hz -> 18 Hz`) na malha de controle mantendo `bias_freeze` e distinguindo *spikes* de 1 amostra vs. giros reais sustentados para nunca desorientar a referência angular.
- **Controle Transversal Adaptativo em 0, 1 ou 2 Paredes (`±5 mm`):** usa simetria diferencial em corredores de duas paredes, referência dinâmica pela metade do vão livre em uma parede e **lei de Stanley espacial (`K_ct = 2,6`, limite `±0,28 rad`)** quando não há nenhuma parede no entorno.

### 4. Mapeamento Bayesiano, Relocalização HMM Sem Encoders e Planejamento Ótimo

- **Mapeamento Robusto e Verdade da Pista (`CELL_TRUTH`):** atualiza probabilidades em *log-odds* apenas com `turn_gating_active == false` e $|\Delta\theta| \le 0{,}16\text{ rad}$, valida paredes sob anomalia `±5,0 mm` e confirma automaticamente passagens atravessadas quando não há sensores IR.
- **Relocalização Topológica Bayesiana HMM ([`maze_reloc.c`](components/mm_maze_map/src/maze_reloc.c)):** caso o robô sofra um choque severo, derrape ou engasgue perdendo a coerência odômica no mapa, um filtro de Markov Oculto sobre a grade $N \times N$ propaga a distribuição de crença $b_t(x,y)$ com assinaturas dos `3× APDS-9960` em janela circular (`8` transições); ao atingir confiança mínima (`0,62` com margem `0,18`, ou `0,45` em recuperação explícita pós-impacto), **reconstrói métrica e topologicamente `(x, y)` direto pelas paredes da célula sem depender dos encoders** (com trava contra falsos saltos em pistas abertas sem paredes).
- **Corte de Exploração Redundante e Retorno Pela Melhor Rota ([`maze_solver.c`](components/mm_maze_solver/src/maze_solver.c)):** ao atingir a meta, se o caminho otimista global já estiver `100%` conhecido (`prv_path_is_fully_known`) ou fora de parede em modo aberto, encerra imediatamente explorações desnecessárias (`fast_run_ready = true`), gera o retorno contínuo pela **inversão exata da melhor rota descoberta** (`solver_plan_return_path`) com restrição monotônica $d_{\mathrm{start}}(v) \le d_{\mathrm{start}}(u)$, e compila a Corrida Rápida com perfil ótimo *Forward–Backward* finalizando em `SEG_STOP_GOAL`.

---

## 🎮 Operação em Campo, IHM e Console UART0

<div align="center">
<img src="docs/assets/fig_fsm_operacao.png" alt="Fluxo de estados operacionais do MicroRato com as cores exatas do LED WS2812B" width="88%">
<br>
<em>Máquina de estados operacional entre autocalibração 3D, exploração, retorno autônomo e corrida rápida (<a href="docs/manual_operacao/manual_microrato.pdf">Manual de Operação</a>).</em>
</div>

### Código de Cores do LED RGB (`GPIO27`) e Botão `Key1` (`GPIO0`)

| Cor / Padrão do LED | Estado (`robot_sys_state_t`) | Significado Operacional e Próxima Ação |
| :--- | :--- | :--- |
| ⚪ **Branco suave fixo** | `STATE_IDLE` | Repouso seguro; pronto para diagnóstico UART0 ou seleção de arena |
| 🟡 **Amarelo pulsante (`2 Hz`)** | `STATE_CALIBRATING` | Autocalibração 3D em 4 fases em andamento (**não tocar no robô**) |
| 🔵 **Azul sólido** / 🟣 **Roxo sólido** | `STATE_ARMED_EXPLORE` | Armado para exploração em **`6 × 6`** (Azul, 2 cliques) ou **`16 × 16`** (Roxo, 3 cliques) |
| 🔷 **Flash Ciano / Magenta / Âmbar** | *Overlay* de objetivo | **1 clique** alterna meta: **Centro (`2×2`)**, **Quina Oposta** ou **Auto (`2×2`)** |
| 🟠 **Laranja piscando (`5 Hz`)** | `STATE_COUNTDOWN` | Contagem regressiva de `2,0 s` pós-aceno (1 clique cancela; aceno/tecla `'r'` dispara) |
| 🩵 **Ciano respirando (`0,83 Hz`)** | `STATE_EXPLORING` | Exploração autônoma do labirinto com retas e pivôs suaves de 90° |
| 💙💚 **Azul $\leftrightarrow$ Verde (`1,4 Hz`)** | `STATE_RETURNING_HOME` | Retorno autônomo para `(0,0)` seguindo exatamente a inversa da melhor rota |
| 🟢 **Verde pulsante lento (`0,45 Hz`)** | `STATE_READY_FAST_RUN` | Mapa validado e salvo na NVS (`maze_v1`); aguardando aceno para *Fast Run* |
| 💚 **Verde sólido** | `STATE_FAST_RUNNING` | Corrida Rápida oficial em execução até a meta |
| ✨ **Strobe Verde/Branco $\rightarrow$ Verde fixo** | `STATE_GOAL_STOPPED` | Parada absoluta na zona objetivo concluída (`v ≤ 14 mm/s`, Regra 6.3 X TUR) |
| 🔴 **Vermelho piscando (`4 Hz`)** | `STATE_FAULT` | Falha crítica (calibração, timeout `600 s`, *stall* irrecuperável ou boot); **1 clique** limpa (exceto `BOOT_HW`) |

> [!TIP]
> **Resumo rápido de `Key1` (`GPIO0`) e Aceno Frontal (`APDS-9960`):**
> - **1 clique:** alterna meta (`Centro` / `Quina` / `Auto`) quando armado; cancela `COUNTDOWN`; limpa falha não crítica.
> - **2 cliques:** arma nova exploração **`6 × 6`** (Azul). **3 cliques:** arma nova exploração **`16 × 16`** (Roxo).
> - **4 cliques:** carrega o último mapa da **NVS (`maze_v1`)** e entra direto em **`STATE_READY_FAST_RUN`** (Verde pulsante).
> - **Segurar $\ge 1{,}0\text{ s}$:** em repouso inicia a **autocalibração 3D**; em movimento dispara **Abort de Emergência imediato** (`nSLEEP=LOW`).
> - **Aceno Frontal sem toque:** manter o ambiente frontal livre ($> 80\text{ mm}$ por `200 ms`), aproximar a mão ($< 60\text{ mm}$ por `≥ 280 ms`) e retirar para iniciar os `2,0 s` (caso o IR frontal esteja offline, o supervisor parte automaticamente em `4,0 s` ou via tecla `'r'`).

<details>
<summary><b>Comandos Interativos de Bancada via Console UART0 (<code>921600 bps</code>) e Códigos de Falha</b></summary>

#### Comandos UART0 (`idf.py monitor` em `STATE_IDLE` ou `STATE_FAULT`)

| Tecla | Estado Aceito | Função Executada no Firmware |
| :---: | :--- | :--- |
| `?` | Qualquer | Imprime a tabela de comandos interativos no console serial |
| `p` | Qualquer | Pausa / retoma a atualização automática da tela ANSI VT100 (`[NO-IMU]`, `[NO-ENC]`, `[NO-IR]`, `[OPEN]`) |
| `r` | `ARMED_*` / `READY_*` | Dispara imediatamente a contagem regressiva de `2,0 s` sem necessidade de aceno frontal |
| `x` / `q` | Durante diagnóstico | Aborta com segurança qualquer assistente ou teste em execução |
| `e` | `IDLE` / `FAULT` | Diagnóstico de `5 s` em tempo real: matriz IMU 3D, escalas L/R, encoders PCNT, GPIOs e *crosstalk* IR |
| `m` | `IDLE` / `FAULT` | Teste sequencial em 6 estágios nos motores DRV8833 (até `95%` PWM) para conferir sentido após redução `100:1` *(manter rodas suspensas)* |
| `c` | `IDLE` / `FAULT` | Assistente de **metrologia longa (`2880 mm` = 18×16 cm)** (`'g'` autônomo / `'m'` manual) para calibrar `mm/tick`, `ticks/bloco` e voltas |
| `k` | `IDLE` / `FAULT` | Assistente óptico dos **3× APDS-9960**: mede *crosstalk* aberto (`'g'`) e ajusta ganhos em corredor `165 ± 5 mm` (`'s'`/`'y'`) |
| `z` | `IDLE` / `FAULT` | Apaga `calib_v3` (e legado `calib_v2`) na NVS e restaura os padrões de fábrica em RAM |

#### Máscara de Códigos de Falha (`fault_code` no console)

| Código Hex | Identificador | Causa e Procedimento |
| :---: | :--- | :--- |
| `0x0001` | `SUP_FAULT_BOOT_HW` | Falha fatal de boot em barramento/armazenamento/motor/tasks; requer correção de hardware e reset *(falha isolada de IMU/IR boot-degrada normalmente para `IDLE`)* |
| `0x0002` | `SUP_FAULT_ROUND_TIMEOUT` | Atingido o teto regulamentar de `600 s` (`10 min`) da equipe no X TUR |
| `0x0004` | `SUP_FAULT_STALL_UNRECOVERABLE` | Travamento persistente após `6` tentativas de recuperação pós-impacto/stall (`recuo 35 mm` + `ZUPT 60 ms`) |
| `0x0008` | `SUP_FAULT_CALIB_FAILED` | Falha numérica na autocalibração 3D (vibração na Fase 1, piso escorregadio ou colisão nas Fases 2–3) |
| `0x0010` | `SUP_FAULT_NO_VALID_PATH` | Grafo sem caminho válido até a meta ou retorno à origem `(0,0)` |
| `0x0020` | `SUP_FAULT_TRAJ_COMPILE` | Falha ao compilar segmentos na fila `TRAJECTORY_CMD` |

</details>

---

## 🛠️ Como Compilar, Gravar e Executar Testes

### 1. Pré-requisitos
- **ESP-IDF `v6.1.0`** configurado para alvo `esp32` (C17 `-std=gnu17`, `-O2`).
- **GCC (C17)** para execução da suíte determinística de simulação no host (ex.: TDM-GCC / MinGW-w64 no Windows ou GCC no Linux).
- **LuaLaTeX + BibTeX** *(opcional, apenas caso deseje recompilar os PDFs em [`docs/`](docs))*.

### 2. Compilar e Gravar o Firmware no ESP32 (`PowerShell`)

```powershell
# Carregue o ambiente do ESP-IDF v6.1.0
. 'A:\Program\esp\tools\Microsoft.v6.1.PowerShell_profile.ps1'

# Configure o alvo (se alterou sdkconfig.defaults, apague o sdkconfig antigo antes)
idf.py set-target esp32

# Compile o firmware e inspecione o uso de memória
idf.py build
idf.py size
idf.py size-components

# Grave na placa e abra o painel ANSI VT100 a 921600 bps (substitua COMx pela porta USB)
idf.py -p COMx flash monitor
```

### 3. Compilar e Executar a Suíte Host C17 (`12 Suítes / 3.903 Verificações`)

Os testes compilam diretamente os códigos reais de produção ([`imu_math.c`](components/mm_kinematics/src/imu_math.c), [`kinematics_fusion.c`](components/mm_kinematics/src/kinematics_fusion.c), [`ml_adaptive.c`](components/mm_ml_adaptive/src/ml_adaptive.c), [`maze_reloc.c`](components/mm_maze_map/src/maze_reloc.c), [`maze_solver.c`](components/mm_maze_solver/src/maze_solver.c) e [`trajectory_planner.c`](components/mm_trajectory/src/trajectory_planner.c)) com avisos tratados como erro (`-Werror`):

```powershell
gcc -std=gnu17 -O2 -Wall -Wextra -Werror `
  -I tests/host_sim/mocks `
  -I components/mm_config/include `
  -I components/mm_kinematics/include `
  -I components/mm_ml_adaptive/include `
  -I components/mm_maze_map/include `
  -I components/mm_maze_solver/include `
  -I components/mm_trajectory/include `
  -I components/mm_topic_bus/include `
  tests/host_sim/test_micromouse_suite.c `
  components/mm_kinematics/src/imu_math.c `
  components/mm_kinematics/src/kinematics_fusion.c `
  components/mm_ml_adaptive/src/ml_adaptive.c `
  components/mm_maze_map/src/maze_reloc.c `
  components/mm_maze_solver/src/maze_solver.c `
  components/mm_trajectory/src/trajectory_planner.c `
  -lm -o tests/host_sim/test_micromouse_suite.exe

.\tests\host_sim\test_micromouse_suite.exe
```

### 4. Recompilar a Documentação LaTeX *(Opcional)*

```powershell
# Tratado Teórico (4 passos: LuaLaTeX -> BibTeX -> LuaLaTeX -> LuaLaTeX)
Push-Location docs/relatorio_teorico
lualatex -interaction=nonstopmode -halt-on-error main.tex
bibtex main
lualatex -interaction=nonstopmode -halt-on-error main.tex
lualatex -interaction=nonstopmode -halt-on-error main.tex
Pop-Location

# Manual de Operação (2 passos)
Push-Location docs/manual_operacao
lualatex -interaction=nonstopmode -halt-on-error manual_microrato.tex
lualatex -interaction=nonstopmode -halt-on-error manual_microrato.tex
Pop-Location
```

---

## 📊 Métricas Verificadas de Memória e Validação

Todas as métricas abaixo foram medidas diretamente no binário compilado pelo **ESP-IDF v6.1.0** (`0` erros, `0` avisos) e na suíte determinística C17 executada no host.

### Ocupação Global de Memória (`idf.py size` — `partitions.csv`: Flash `16 MB`, `factory` `4 MB`)

| Segmento de Memória | Ocupação Medida | Capacidade / Referência | Utilização / Detalhe |
| :--- | ---: | ---: | :--- |
| **Imagem binária total (`idf.py size`)** | **`442.576 B`** | `4.194.304 B` (`factory`) | **`10,55%`** (`MicroRato.bin`: `442.688 B` / `0x6c140`) |
| **DRAM estática total (`.bss` + `.data`)** | **`87.246 B`** | `180.736 B` | **`48,27%`** (`93.490 B` livres — abaixo da meta `< 55%`) |
| &nbsp;&nbsp;&rdsh; Seção `.bss` estática | `74.424 B` | `180.736 B` | `41,18%` |
| &nbsp;&nbsp;&rdsh; Seção `.data` inicializada | `12.822 B` | `180.736 B` | `7,09%` |
| **IRAM interna (`.text` + `.vectors`)** | **`57.815 B`** | `131.072 B` | **`44,11%`** (`73.257 B` livres) |
| **Código em Flash (`.text` XiP)** | **`283.343 B`** | `4.194.304 B` | Executável XiP em QIO @ `80 MHz` |
| **Dados constantes em Flash** | **`88.556 B`** | — | `88.284 B` `.rodata` + `256 B` `.appdesc` + `16 B` `.tdata` |
| **PSRAM estática (`.ext_ram.bss`)** | **`60.476 B`** | `8.388.608 B` | **`0,72%`** (`mm_supervisor`, `mm_maze_solver`, `mm_console_viz`) |
| **Memória `RTC SLOW`** | **`64 B`** | `8.192 B` | `0,78%` |

<details>
<summary><b>Detalhamento por Biblioteca Compilada (<code>esp_idf_size --archives --format csv</code> — 16 Componentes + <code>main</code>)</b></summary>

| Arquivo | Total (B) | DRAM (B) | IRAM (B) | Flash Code (B) | Flash Data (B) | PSRAM (B) |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| `libmm_kinematics.a` | `61.999` | `11.375` | `0` | `50.468` | `156` | `0` |
| `libmm_supervisor.a` | `58.273` | `11.305` | `0` | `17.652` | `96` | `29.220` |
| `libmm_maze_solver.a` | `29.709` | `98` | `0` | `6.539` | `8` | `23.064` |
| `libmm_topic_bus.a` | `23.588` | `20.298` | `0` | `3.290` | `0` | `0` |
| `libmm_console_viz.a` | `21.253` | `4.809` | `0` | `8.252` | `0` | `8.192` |
| `libmm_maze_map.a` | `19.679` | `5.434` | `0` | `14.213` | `32` | `0` |
| `libmm_drv_motors.a` | `9.967` | `4.067` | `0` | `5.525` | `375` | `0` |
| `libmm_motion_ctrl.a` | `9.746` | `221` | `0` | `9.501` | `24` | `0` |
| `libmm_drv_apds9960.a` | `9.256` | `4.521` | `0` | `4.622` | `113` | `0` |
| `libmm_hmi.a` | `7.308` | `3.817` | `138` | `3.231` | `122` | `0` |
| `libmm_drv_lsm6ds3.a` | `6.742` | `4.225` | `29` | `2.409` | `79` | `0` |
| `libmm_ml_adaptive.a` | `5.656` | `152` | `0` | `5.372` | `132` | `0` |
| `libmm_trajectory.a` | `4.454` | `0` | `0` | `4.406` | `48` | `0` |
| `libmm_hal_i2c.a` | `3.738` | `200` | `0` | `3.342` | `196` | `0` |
| `libmm_storage.a` | `2.188` | `305` | `0` | `1.883` | `0` | `0` |
| `libmain.a` | `1.441` | `0` | `0` | `1.441` | `0` | `0` |

</details>

### Cobertura da Suíte de Verificação Host C17 (`12/12` Suítes — `3.903` Verificações Aprovadas, `0` Falhas)

| Suíte | Escopo Validado no Código Real de Produção | Resultados Chave Observados |
| :---: | :--- | :--- |
| **Suíte 1** | Autocalibração IMU $SO(3)$ + OLS 3D sem prior CAD | 12 orientações arbitrárias: erro gravidade `≤ 0,020°`, guinada `≤ 0,066°`, braço `≤ 0,40 mm` |
| **Suíte 2** | Filtro ML anti-tremor + PID + preservação de *bias* | Redução de `86,4%` no ruído PID e deriva de controle de apenas `0,234°` |
| **Suíte 3** | Metrologia longa das rodas (`18 × 16 = 2880 mm`, N20 `100:1`) | Estresse com derrapagem/tremor/desvio: erro `L = 0,347%`, `R = 0,292%`, voltas `= 0,320%` |
| **Suíte 4** | Regressão óptica LM Huber–Cauchy (`APDS-9960`, `±5 mm`) | Erro quadrático médio de **`1,23 mm`** mesmo sob reflexos espúrios extremos |
| **Suíte 5** | Trajetórias ortogonais puras + pivôs *S-curve* `±90°` | Erro final `0,88°` (`EXPLORE`) e `0,85°` (`FAST_RUN`), *overshoot* `= 0,00°`, `0` arcos/diagonais |
| **Suíte 6** | Trava *turn gating* e isolamento em modo sem encoders | Bloqueio de coleta IR/RLS durante rotações; estimativa de velocidade sem PCNT |
| **Suíte 7** | Navegação completa em malha fechada (`6×6` e `16×16`) | Convergência em `GOAL_MODE_CENTER` e `GOAL_MODE_AUTO_2X2` com parada na meta |
| **Suíte 8** | Campo aberto sem paredes e 6 perfis de falha sensorial | Execução contínua em `[NO-IMU]`, `[NO-ENC]`, `[NO-IR]` e `[OPEN]` |
| **Suíte 9** | Compensação de polaridade `100:1` + suavidade de curvas `90°` | Avanço `+X` com sinal corrigido e desaceleração cossenoidal suave pré-curva |
| **Suíte 10** | Fusão física (`kinematics_fusion`), ZUPT, colisão, patinagem e buracos | Colisão detectada em `< 30 ms`; congelamento $K_5 = 0$ ($\Delta b_{\omega_z} < 10^{-4}$); Stanley aberto $\|e_{\mathrm{ct}}\| < 1{,}0\text{ mm}$ |
| **Suíte 11** | Relocalização topológica HMM sem encoders (`maze_reloc.c`) | Erro odômico de 1 bloco recuperado com precisão `< 5,0 mm`; `0` falsos saltos sem paredes |
| **Suíte 12** | Corte de exploração redundante e retorno inverso ótimo | Eliminação de desvios inúteis com rota conhecida; retorno `16×16` aberto em `≤ 4` segmentos |

> **Escopo de Validação:** A compilação cruzada limpa no `ESP-IDF v6.1.0`, o escalonamento dual-core, as cotas de memória e todas as 12 suítes matemáticas/físicas em C17 estão verificados em bancada/host; o perfilamento por contadores de ciclo (`CCOUNT`) e a cronometragem oficial nas pistas físicas `6×6` e `16×16` correspondem aos ensaios em pista da competição.

---

## 📚 Documentação do Projeto e Estrutura

| Documento / Arquivo | Conteúdo e Público-Alvo | Link Direto |
| :--- | :--- | :--- |
| **Tratado Técnico-Científico (170 pág.)** | Modelagem matemática rigorosa ($SO(3)$, EKF 6-DOF, `kinematics_fusion`, RLS, Fuzzy-PID, HMM, Dijkstra/A\*, RTA dual-core e apêndices completos) | [`docs/relatorio_teorico/main.pdf`](docs/relatorio_teorico/main.pdf) ([`.tex`](docs/relatorio_teorico/main.tex)) |
| **Manual de Operação em Campo** | Guia de operação para competição: cores WS2812B, comandos `Key1`, aceno, diagnósticos UART0 e autocalibração `calib_v3` | [`docs/manual_operacao/manual_microrato.pdf`](docs/manual_operacao/manual_microrato.pdf) ([`.tex`](docs/manual_operacao/manual_microrato.tex)) |
| **Regulamento Oficial X TUR 2026** | Guia oficial de regras, dimensões do labirinto, pontuação e cronologia da competição (PET Engenharia Elétrica UFU) | [`docs/X_TUR___Guia_de_Projeto__Regras_e_Avaliacao_Atualizado.pdf`](docs/X_TUR___Guia_de_Projeto__Regras_e_Avaliacao_Atualizado.pdf) |
| **Mapa Arquitetural de Engenharia** | Índice arquivo-a-arquivo de cabeçalhos, assinaturas, pinout, *mailboxes* do `topic_bus`, tasks FreeRTOS e invariantes | [`PROJECT_MAP.md`](PROJECT_MAP.md) |
| **Partições Flash & Config SDK** | Tabela de partições customizada (`16 MB` Flash) e flags críticos (`ESP-IDF v6.1.0`, PSRAM, `1000 Hz`, BT desligado) | [`partitions.csv`](partitions.csv) • [`sdkconfig.defaults`](sdkconfig.defaults) |

```text
MicroRato/
├── CMakeLists.txt                   # Projeto raiz ESP-IDF v6.1.0 (MicroRato)
├── PROJECT_MAP.md                   # Referência rápida completa de arquitetura, contratos e pinout
├── partitions.csv                   # Tabela Flash 16 MB (nvs 128 KB, factory 4 MB, coredump 64 KB)
├── sdkconfig.defaults               # ESP32 240 MHz, QIO 80 MHz, PSRAM 8 MB, FreeRTOS 1000 Hz SMP
├── main/                            # Sequência ordenada de inicialização (main.c)
├── components/                      # 16 componentes modulares em DAG estritamente acíclico (mm_*)
│   ├── mm_config/                   #   Contratos globais header-only (pinos, parâmetros, calibração, mapa)
│   ├── mm_topic_bus/ & mm_storage/  #   Barramento zero-allocation em BSS e persistência NVS com CRC-32
│   ├── mm_hal_i2c/                  #   Mestre I2C0/I2C1 @ 400 kHz e SDA-Mux via GPIO Matrix
│   ├── mm_drv_*/ & mm_hmi/          #   Drivers DRV8833, PCNT 4x, LSM6DS3, 3x APDS-9960, WS2812B e Key1
│   ├── mm_kinematics/ & mm_ml_adaptive/ & mm_motion_ctrl/  # EKF, kinematics_fusion, ML, PID cascata
│   └── mm_maze_map/ & mm_maze_solver/ & mm_trajectory/ & mm_console_viz/ & mm_supervisor/
├── tests/host_sim/                  # Suíte determinística C17 com mocks leves (12 suítes / 3903 checks)
└── docs/
    ├── assets/                      # Renders CAD 3D (Fusion 360) e diagramas técnicos extraídos
    ├── manual_operacao/             # Manual prático de campo (LaTeX + PDF)
    ├── relatorio_teorico/           # Tratado científico completo em abnTeX2 (170 pág., LaTeX + PDF)
    └── X_TUR___Guia_de_Projeto__Regras_e_Avaliacao_Atualizado.pdf
```

---

<div align="center">

**Desenvolvido por Bruno Soares Rodrigues** — *Faculdade de Engenharia Elétrica (FEELT) — Universidade Federal de Uberlândia (UFU)*  
Projeto independente para o **X Torneio Universitário de Robótica (X TUR 2026)**

</div>
