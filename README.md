<div align="center">

<img src="docs/assets/banner_microrato.png" alt="Bancada maker e caderno de engenharia do projeto MicroRato: esboço 16x16, referencial SO(3), curva S-curve/EKF e protótipo CAD no labirinto X TUR" width="100%">

# MicroRato

**Robô Autônomo Micromouse · Estimação Sensorial, Controle Adaptativo e Planejamento em Tempo Real · X TUR / UFU 2026**

<p>
  <a href="CMakeLists.txt"><img src="https://img.shields.io/badge/ESP--IDF-v6.1.0-2E3440?style=for-the-badge&logo=espressif&logoColor=F2DFC6" alt="ESP-IDF v6.1.0"></a>
  <a href="main/main.c"><img src="https://img.shields.io/badge/C-GNU17%20(-Werror)-1F4E78?style=for-the-badge&logo=c&logoColor=white" alt="C17"></a>
  <a href="sdkconfig.defaults"><img src="https://img.shields.io/badge/MCU-ESP32--WROVER--E-3B4252?style=for-the-badge&logo=espressif&logoColor=white" alt="ESP32-WROVER-E"></a>
  <a href="components/mm_topic_bus/include/topic_bus.h"><img src="https://img.shields.io/badge/RTOS-FreeRTOS%20SMP%201kHz-4C566A?style=for-the-badge&logo=freertos&logoColor=white" alt="FreeRTOS SMP"></a>
  <a href="tests/host_sim/test_micromouse_suite.c"><img src="https://img.shields.io/badge/Host%20C17-12%20Suites%20%7C%203903%20Checks-8A9A5B?style=for-the-badge&logo=checkmarx&logoColor=white" alt="12 Suites 3903 Checks"></a>
  <a href="docs/relatorio_teorico/main.pdf"><img src="https://img.shields.io/badge/Tratado-170%20P%C3%A1ginas%20(abnTeX2)-A6633C?style=for-the-badge&logo=latex&logoColor=white" alt="Tratado Teórico 170 Páginas"></a>
  <a href="docs/X_TUR___Guia_de_Projeto__Regras_e_Avaliacao_Atualizado.pdf"><img src="https://img.shields.io/badge/X%20TUR-UFU%202026-5C3EE8?style=for-the-badge" alt="X TUR UFU 2026"></a>
</p>

[Resumo Científico](#-resumo-científico-abstract) ·
[Contribuições e Matemática](#-contribuições-científicas-e-formulação-matemática) ·
[Bancada e CAD 3D](#-caderno-de-bancada--conformidade-x-tur-cad-3d-e-pinout) ·
[Arquitetura SMP](#-arquitetura-embarcada-de-tempo-real-freertos-smp) ·
[Estimação e Controle](#-estimação-controle-adaptativo-e-navegação-autônoma) ·
[Operação IHM](#-operação-em-campo-ihm-e-console-uart0) ·
[Reprodutibilidade](#-reprodutibilidade-experimental-e-métricas-verificadas) ·
[Citação](#-documentação-estrutura-e-como-citar)

📄 **Publicações Técnicas do Projeto:** [Tratado Técnico-Científico (`main.pdf`, 170 pág.)](docs/relatorio_teorico/main.pdf) · [Manual de Operação (`manual_microrato.pdf`)](docs/manual_operacao/manual_microrato.pdf) · [Regulamento X TUR UFU](docs/X_TUR___Guia_de_Projeto__Regras_e_Avaliacao_Atualizado.pdf) · [Mapa Arquitetural (`PROJECT_MAP.md`)](PROJECT_MAP.md)

</div>

---

## 📜 Resumo Científico (*Abstract*)

> **Resumo —** Este repositório reúne o hardware mecânico-eletrônico, o firmware completo em **C17 (`ESP-IDF v6.1.0`)** e a fundamentação analítica de **MicroRato**, um robô móvel autônomo da categoria *Micromouse* projetado do zero para o **X Torneio Universitário de Robótica (X TUR — FEELT/UFU 2026)**. O sistema executa integralmente a bordo — sem comunicação sem fio — sobre arquitetura assimétrica **FreeRTOS SMP Dual-Core (`240 MHz`)** com barramento estático *zero-allocation*. No plano metodológico, o trabalho unifica: (i) autocalibração tridimensional em $SO(3)$ da IMU sem *priors* de CAD e metrologia longa de rodas em `2.880 mm`; (ii) fusão sensorial **EKF 6-DOF + `kinematics_fusion.c`** a `1 kHz` com *Zero-Velocity Update* (**ZUPT**), discriminador físico colisão/patinagem/buracos e atualização restrita de Joseph ($K_5 = 0$); (iii) malha cascata **Fuzzy-PID + RLS $3\times 3$ + Stanley** com pivôs estritos de `90°` em perfil *S-curve* e filtro adaptativo anti-tremor; e (iv) mapeamento Bayesiano (`±5 mm`), **relocalização topológica HMM** independente dos encoders (`maze_reloc.c`) e planejamento ortogonal **Flood Fill + Dijkstra/A\*** com corte imediato de exploração redundante e retorno contínuo pela inversa da melhor rota. Na compilação cruzada final e na suíte determinística de simulação em host, o firmware ocupa `442.576 B` de Flash (`10,55%` da partição `factory`), `48,27%` da DRAM estática (`87.246 B`) e `52,8%` da cota de CPU no Core 1 (abaixo do limite Liu–Layland de `74,35%`), obtendo **3.903 verificações aprovadas e 0 falhas** em 12 suítes de teste em C17; ensaios cronometrados em arena física compõem a etapa de campo subsequente.

```c
// microrato.c — Ficha técnica consolidada do protótipo e do firmware (ESP32-WROVER-E)
typedef struct {
    const char *projeto;      // "MicroRato — X TUR (FEELT/UFU 2026)"
    const char *autor;        // "Bruno Soares Rodrigues (Engenharia de Computação - UFU)"
    const char *mcu_rtos;     // "ESP32-WROVER-E @ 240 MHz | ESP-IDF v6.1.0 | FreeRTOS SMP 1 kHz"
    const char *tracao;       // "2x N20 100:1 (150 RPM, 2800 CPR, Ø66,5 mm) + DRV8833 25 kHz Slow Decay"
    const char *sensores;     // "LSM6DS3 3D (400 Hz) + 3x APDS-9960 (200 Hz, I2C1 SDA-Mux) + PCNT 4x"
    const char *navegacao;    // "EKF 6-DOF + ZUPT + HMM Reloc + RLS/Fuzzy-PID + Dijkstra/A* (S-curve)"
    const char *verificacao;  // "Build 442.576 B (DRAM 48,27%) | Host C17: 12 suites / 3.903 checks"
} micromouse_spec_t;
```

---

## 🎓 Contribuições Científicas e Formulação Matemática

Cada módulo do firmware em [`components/`](components) possui derivação formal, provas de estabilidade e análise de complexidade documentadas no [Tratado Teórico (`docs/relatorio_teorico/main.pdf`)](docs/relatorio_teorico/main.pdf):

1. **Identificação Inercial em $SO(3)$ Livre de CAD e Metrologia com Rejeição Robusta ([Cap. 3](docs/relatorio_teorico/main.pdf)):** decomposição espectral de Jacobi para descobrir o vetor unitário de guinada sobre $(x,y,z)$ nativos do chip, ortonormalização dupla de Gram–Schmidt para construir $\mathbf{R}_{\mathrm{imu}\to\mathrm{body}} \in SO(3)$, regressão OLS $3\times 3$ para o braço de alavanca $\mathbf{r}_{\mathrm{imu}}$ sem constantes geométricas pré-fixadas e calibração longitudinal de rodas em `2.880 mm` (`16 × 180 mm`) com descarte de deslizamento e picos via mediana/MAD.
2. **Fusão EKF Joseph Restrita, ZUPT e Discriminação Dinâmica ([Cap. 4](docs/relatorio_teorico/main.pdf)):** núcleo Joseph preservando $\mathbf{P}^+ \succ 0$ sob ponto flutuante simples, acoplado ao módulo [`kinematics_fusion.c`](components/mm_kinematics/src/kinematics_fusion.c) que zera deriva integral em paradas reais (*ZUPT*) e bloqueia corrupção angular sob impacto, patinagem ou buraco no piso.
3. **Controle Cascata Anti-Tremor com Pivôs Estritos em *S-curve* ([Cap. 5 e 8](docs/relatorio_teorico/main.pdf)):** substituição integral de curvas em arco por retas ortogonais com modulação cossenoidal pré-curva (`90 mm`) e pivôs de `90°` de *jerk* limitado (`85 rad/s³`), filtragem adaptativa *biquad* com conservação de integral durante giros sustentados, *feedforward* RLS $3\times 3$ online e lei de Stanley em campo aberto.
4. **Relocalização Topológica Bayesiana (HMM) e Retorno Ótimo Monotônico ([Cap. 6 e 7](docs/relatorio_teorico/main.pdf)):** filtro oculto de Markov bidimensional independente dos encoders ([`maze_reloc.c`](components/mm_maze_map/src/maze_reloc.c)), trava imediata de exploração redundante quando o caminho otimista está `100%` confirmado livre e retorno contínuo exato à origem `(0,0)` antes do *Fast Run* com parada obrigatória (`SEG_STOP_GOAL`).

<details open>
<summary><b>Núcleo de Equações Fundamentais do Firmware</b></summary>

1. **Identificação de Orientação 3D sem Priors de CAD** ([`imu_math.c`](components/mm_kinematics/src/imu_math.c)):

$$\mathbf{R}_{\mathrm{imu}\to\mathrm{body}} = \left[\hat{\mathbf{e}}_x \;\;\; \hat{\mathbf{e}}_z \times \hat{\mathbf{e}}_x \;\;\; \hat{\mathbf{e}}_z\right] \in SO(3), \qquad \mathbf{r}_{\mathrm{imu}} = \arg\min_{\mathbf{r} \in \mathbb{R}^3} \sum_{k} \left\|\mathbf{a}_{\mathrm{meas},k} - \mathbf{g}_{\mathrm{body}} - \boldsymbol{\alpha}_k \times \mathbf{r} - \boldsymbol{\omega}_k \times (\boldsymbol{\omega}_k \times \mathbf{r})\right\|_2^2$$

2. **Atualização EKF em Forma de Joseph com Congelamento Restrito $K_5 = 0$** ([`state_estimator.c`](components/mm_kinematics/src/state_estimator.c)):

$$\mathbf{P}_{k|k} = (\mathbf{I} - \mathbf{K}_k \mathbf{H}_k)\mathbf{P}_{k|k-1}(\mathbf{I} - \mathbf{K}_k \mathbf{H}_k)^\top + \mathbf{K}_k \mathbf{R}_k \mathbf{K}_k^\top, \qquad (\mathbf{K}_k)_{5,j} \gets 0 \;\; \forall\, j \text{ sob } (\mathtt{turning} \lor \mathtt{slip} \lor \mathtt{collision} \lor \mathtt{bump})$$

3. **Discriminador Físico IMU vs. Encoders em Tempo Real** ([`kinematics_fusion.c`](components/mm_kinematics/src/kinematics_fusion.c)):

$$r_a = a_{\mathrm{imu},x,\mathrm{lpf}} - a_{\mathrm{enc},x,\mathrm{lpf}} \quad [\mathrm{m/s^2}], \qquad |a_{b,z}| > 2{,}8\;\mathrm{m/s^2} \implies \mathtt{bump} \;\; (80\;\mathrm{ms}), \qquad |v_{\mathrm{enc}} - v_{\mathrm{imu,short}}| \land \operatorname{sign}(r_a) \implies \mathtt{collision} \text{ vs. } \mathtt{slip}$$

4. **Propagação e Verossimilhança Bayesiana no Filtro HMM sem Encoders** ([`maze_reloc.c`](components/mm_maze_map/src/maze_reloc.c)):

$$b_t(x,y) = \eta \cdot \mathcal{L}_F(x,y)\,\mathcal{L}_L(x,y)\,\mathcal{L}_R(x,y) \sum_{u \in \mathcal{N}(x,y)} \mathcal{T}(u \to (x,y))\,b_{t-1}(u)$$

5. **Enquadramento de Otimalidade em Exploração Parcial** ([`maze_solver.c`](components/mm_maze_solver/src/maze_solver.c)):

$$T_{\mathrm{opt}} \le T^* \le T_{\mathrm{known}}, \qquad \frac{T_{\mathrm{opt}}}{T_{\mathrm{known}}} \ge 0{,}98 \implies T_{\mathrm{known}} \le \frac{50}{49}\,T^* \;\; (\text{subotimalidade } < 2{,}041\%)$$

</details>

---

## 🔧 Caderno de Bancada — Conformidade X TUR, CAD 3D e Pinout

### Requisitos do [Regulamento X TUR 2026](docs/X_TUR___Guia_de_Projeto__Regras_e_Avaliacao_Atualizado.pdf) vs. Engenharia Implementada

| Critério Regulamentar (X TUR UFU 2026) | Exigência Oficial | Especificação Implementada no MicroRato |
| :--- | :--- | :--- |
| **Envoltória Máxima em Planta (Seção 6.1)** | Comprimento $\le 160{,}0\text{ mm}$ e Largura $\le 160{,}0\text{ mm}$ | **`136,2 mm × 103,1 mm`** (raio máximo de varredura em pivô `77,3 mm`, folga lateral nominal `14,4 mm`) |
| **Geometria do Labirinto (Seção 6.2)** | Célula `180 × 180 mm`, parede `15 × 60 mm`, vão livre `165 mm` ($\pm\approx 1\text{ mm}$) | Tolerância construtiva robusta de **`±5,0 mm`** (`155,0..175,0 mm`), plano IR a `25,3 mm` (acima do laser de cronometragem de `10 mm`) |
| **Grades & Modos de Objetivo (Seção 6.4)** | Classificatória **`6 × 6`** e Final **`16 × 16`** | Seleção direta via `Key1` (2 ou 3 cliques), largada em SW `(0,0)` para Norte (`+Y`), alvos `CENTER`, `OPPOSITE_CORNER` e `AUTO_2X2` |
| **Autossuficiência & Telemetria (Seção 6.1/6.3)** | Energia/processamento embarcado; proibido link externo após largada | Bateria **Li-Ion 2S 18650** (`7,2–8,4 V`) + **BMS HW-391**, RF desligado (`CONFIG_BT_ENABLED=n`, sem Wi-Fi) |
| **Tempo Total e Penalidades (Seção 6.3)** | Janela de **`10 min` (`600 s`)**; retirada manual acrescenta `+15 s` | Orçamentos de exploração (`90 s` / `240 s`), corte duro em **`600.000 ms`** (`TUR_ROUND_LIMIT_MS`) e recuperação autônoma pós-choque |
| **Parada Obrigatória em Meta (Seção 6.3)** | Válida somente após parar integralmente dentro da zona de chegada | Primitiva dedicada **`SEG_STOP_GOAL`** em *Slow Decay* com verificação $v \le 14\text{ mm/s}$ antes de sinalizar `STATE_GOAL_STOPPED` |

<div align="center">
<img src="docs/assets/fig_arena_xtur.png" alt="Geometria normativa da arena X TUR, envoltória CAD 136,2 x 103,1 mm e sistema global de coordenadas" width="84%">
<br>
<em>Planta baixa de célula com margem construtiva ±5,0 mm, corte transversal das paredes e referencial global da arena (<a href="docs/relatorio_teorico/main.pdf">Tratado Teórico, Fig. 1</a>).</em>
</div>

### Projeto Mecânico 3D (Autodesk Fusion 360) e Lista de Materiais (BOM)

O chassi foi modelado no **Autodesk Fusion 360** com polímero translúcido para inspeção visual rápida das conexões internas, concentrando o conjunto de tração e as baterias `18650` junto ao eixo traseiro enquanto o apoio dianteiro em *ball caster* de `12 mm` estabiliza o plano óptico dos três `APDS-9960`.

<div align="center">
<img src="docs/assets/cad_iso_hero.png" alt="Render CAD 3D isométrico principal do Micromouse MicroRato no Fusion 360" width="76%">
<br>
<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/assets/cad_top_view.png" alt="Vista superior CAD do MicroRato mostrando ESP32, buck converter MP1584EN, DRV8833, LSM6DS3, baterias 18650 e rodas" width="100%">
      <br><sub><b>Vista Superior (Fusion 360):</b> distribuição de massa, <code>ESP32-WROVER-E</code>, <code>MP1584EN</code>, <code>DRV8833</code>, <code>LSM6DS3</code> e pack 2S 18650.</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/assets/cad_front_iso.png" alt="Vista isométrica frontal-esquerda CAD destacando os três módulos APDS-9960, ball caster e caixa de redução N20" width="100%">
      <br><sub><b>Vista Frontal 3/4 (Fusion 360):</b> arranjo ortogonal dos 3&times; <code>APDS-9960</code>, esfera de apoio de 12 mm e transmissão N20 100:1.</sub>
    </td>
  </tr>
</table>
</div>

| Subsistema | Hardware Integrado | Especificações de Projeto & Firmware |
| :--- | :--- | :--- |
| **Processamento** | `ESP32-WROVER-E` (`Waveshare DEV-KIT-XX`) | Dual-Core Xtensa LX6 @ `240 MHz`, Flash `16 MB` QIO (`80 MHz`), PSRAM `8 MB` Quad (`80 MHz`), UART0 @ `921600 bps` |
| **Propulsão N20** | `2× Micro Motor N20` (`7,2–8,4 VDC`) | Redução **`100:1`**, **`150 RPM`**, encoder quadratura $4\times$ (`2.800 CPR/roda`), rodas `Ø66,5 mm` (`0,07461 mm/tick`), bitola `111,2 mm` |
| **Ponte-H** | Módulo duplo `DRV8833` | MCPWM a **`25 kHz`** (`800 ticks`), modo **`Slow Decay`** (freio ativo), saturação `±0,95` e limitador preditivo EMF $\le 1{,}45\text{ A}$ |
| **Inercial (IMU)** | `LSM6DS3` 6-DOF (`I2C0 @ 400 kHz`) | Acelerômetro `±4 g` e giroscópio `±1000 dps` amostrados a **`400 Hz`** via ISR `esp_timer` (`2.500 us`), montagem 3D arbitrária |
| **Óptico (IR)** | `3× APDS-9960` (`0x39`) | Canal frontal em `I2C0` + canais laterais em `I2C1` multiplexado por **SDA-Mux**, **`200 Hz`**, filtro mediana-3 + rejeição `PGSAT` |
| **Potência** | `2× 18650 Li-Ion` + `BMS HW-391` + `MP1584EN` | Barramento direto `7,2–8,4 V` nos motores e regulação buck `5 V` estável para ESP32 e sensores |
| **IHM Local** | Botão `Key1` + LED `XL-0807RGBC-WS2812B` | `Key1` (`GPIO0`) com debounce `25 ms`; WS2812B em RMT TX (`10 MHz`, ordem `GRB`, brilho limitado a `25%`) |

### Mapeamento Completo de GPIOs ([`board_pins.h`](components/mm_config/include/board_pins.h))

| Macro (`board_pins.h`) | GPIO | Periférico / Função | Notas Elétricas e de Segurança |
| :--- | :---: | :--- | :--- |
| `PIN_BTN_BOOT` | `GPIO0` | Botão `Key1` (ativo `LOW`) | *Pull-up* externo onboard + interno; trava anti-pulso DTR no boot |
| `PIN_RGB_WS2812` | `GPIO27` | RMT TX (`WS2812B` via `R1`) | Exclusivo do LED RGB (`10 MHz`, teto `64/255`) |
| `PIN_I2C0_SDA` / `SCL` | `GPIO21` / `22` | Barramento `I2C_NUM_0` @ `400 kHz` | `APDS9960_FRONT (0x39)` + `LSM6DS3 (0x6A/0x6B)`, filtro *glitch* = 7 |
| `PIN_I2C1_SCL` | `GPIO23` | `I2C_NUM_1` SCL compartilhado | Clock único `400 kHz` para `APDS9960_LEFT` e `APDS9960_RIGHT` |
| `PIN_I2C1_SDA_LEFT` | `GPIO5` | `I2C_NUM_1` SDA Esquerdo (`0x39`) | Alternado dinamicamente via GPIO Matrix (`I2CEXT1_SDA_OUT/IN_IDX`) |
| `PIN_I2C1_SDA_RIGHT` | `GPIO15` | `I2C_NUM_1` SDA Direito (`0x39`) | Canal inativo mantido em dreno aberto HIGH (`MTDO` HIGH no boot) |
| `PIN_ENC_L_A` / `L_B` | `GPIO13` / `14` | PCNT Unit 0 (Encoder Esq. $4\times$) | Filtro glitch `1.000 ns`, polaridade `ENC_LEFT_DIR_SIGN = -1` (`100:1`) |
| `PIN_ENC_R_A` / `R_B` | `GPIO18` / `19` | PCNT Unit 1 (Encoder Dir. $4\times$) | Filtro glitch `1.000 ns`, polaridade `ENC_RIGHT_DIR_SIGN = -1` (`100:1`) |
| `PIN_DRV_AIN1` / `AIN2` | `GPIO25` / `33` | MCPWM G0 Op. 0 (Motor Esquerdo) | `25 kHz`, `MOTOR_LEFT_DIR_SIGN = -1.0f` para avanço frontal `+X` |
| `PIN_DRV_BIN1` / `BIN2` | `GPIO26` / `32` | MCPWM G0 Op. 1 (Motor Direito) | `25 kHz`, `MOTOR_RIGHT_DIR_SIGN = -1.0f` para avanço frontal `+X` |
| `PIN_DRV_NSLEEP` | `GPIO4` | Saída `nSLEEP` do `DRV8833` | Inicializada em **`LOW`** antes do MCPWM; desabilita motores em falha/abort |
| `PIN_BAT_ADC_OPT` / `NFAULT` | `GPIO35` / `36` | Opcionais (ADC bateria / `nFAULT`) | GPIOs *input-only* reservados para telemetria opcional |

> [!IMPORTANT]
> **Pinos Estritamente Reservados / Proibidos:** `GPIO6..GPIO11` (SPI Flash QIO), `GPIO16..GPIO17` (PSRAM Quad do `ESP32-WROVER-E`) e `GPIO12` (strapping `MTDI` para `VDD_SDIO` `3,3 V`).

---

## 🧠 Arquitetura Embarcada de Tempo Real (FreeRTOS SMP)

O firmware organiza-se em um **grafo acíclico dirigido (DAG) de 4 camadas** distribuído por **16 componentes modulares** em [`components/`](components) + [`main/main.c`](main/main.c). Toda comunicação inter-tarefas ocorre sem alocação dinâmica (*zero-allocation*) pelo barramento estático [`mm_topic_bus`](components/mm_topic_bus/include/topic_bus.h) (`9` *mailboxes*, `3` filas FIFO e mapa central protegido por *mutex*).

<div align="center">
<img src="docs/assets/fig_arquitetura_smp.png" alt="Arquitetura FreeRTOS SMP dual-core, barramento estático mm_topic_bus em DRAM BSS, particionamento PSRAM e multiplexação SDA-Mux no I2C1" width="90%">
<br>
<em>Particionamento SMP Dual-Core (Core 1 determinístico vs. Core 0 de planejamento/supervisão), barramento zero-allocation e hardware I2C1 SDA-Mux (<a href="docs/relatorio_teorico/main.pdf">Cap. 9</a>).</em>
</div>

### Escalonamento das 10 Tasks FreeRTOS (`CONFIG_FREERTOS_HZ = 1000`)

| Núcleo | Task | Módulo Fonte | Prio | Frequência | Stack (B) | Função Dedicada |
| :---: | :--- | :--- | :---: | :---: | :---: | :--- |
| **Core 1** | `task_odom_pcnt` | [`drv_encoder_pcnt.c`](components/mm_drv_motors/src/drv_encoder_pcnt.c) | `10` | `1000 Hz` | `3.584` (est.) | Contagem PCNT $4\times$ L/R e janela deslizante de `8 ms` (`ODOM_RAW`) |
| **Core 1** | `task_motion_ctrl` | [`motion_ctrl.c`](components/mm_motion_ctrl/src/motion_ctrl.c) | `10` | `1000 Hz` | `5.120` | Cascata PID/Stanley, RLS (`100 Hz`), *S-curve* e proteção EMF (`MOTOR_TELEM`) |
| **Core 1** | `task_i2c0_imu_front` | [`drv_lsm6ds3.c`](components/mm_drv_lsm6ds3/src/drv_lsm6ds3.c) | `9` | `400 / 200 Hz` | `4.096` (est.) | Acordada por `esp_timer` ISR (`2.500 us`); lê IMU (`400 Hz`) + IR frontal (`200 Hz`) |
| **Core 1** | `task_state_est` | [`state_estimator.c`](components/mm_kinematics/src/state_estimator.c) | `9` | `1000 Hz` | `6.144` | EKF 6-DOF + `kinematics_fusion.c` + ZUPT + *ring buffer* espacial `2 mm` (`ROBOT_POSE`) |
| **Core 1** | `task_i2c1_ir_sides` | [`drv_apds9960.c`](components/mm_drv_apds9960/src/drv_apds9960.c) | `8` | `200 Hz` | `4.096` (est.) | Leitura alternada `APDS9960_LEFT`/`RIGHT` via SDA-Mux sem conflito em `0x39` |
| **Core 0** | `task_supervisor` | [`supervisor.c`](components/mm_supervisor/src/supervisor.c) | `7` | `50 Hz` | `4.096` (est.) | FSM global de 10 estados, detector de aceno, teto `600 s`, stall/impact recovery |
| **Core 0** | `task_mapper` | [`maze_map.c`](components/mm_maze_map/src/maze_map.c) | `6` | `100 Hz` | `4.096` (est.) | *Log-odds* Bayesiano, margem `±5 mm`, quiralidade, `CELL_TRUTH` e HMM reloc |
| **Core 0** | `task_nav_planner` | [`supervisor.c`](components/mm_supervisor/src/supervisor.c) | `5` | `50 Hz` | `6.144` | Autocalibração 3D, *Flood Fill*, Dijkstra/A\*, retorno inverso e compilador *Fast Run* |
| **Core 0** | `task_hmi_led_btn` | [`hmi_manager.c`](components/mm_hmi/src/hmi_manager.c) | `4` | `100 Hz` | `3.584` (est.) | Botão `Key1` (1–4 cliques / pressão longa) e sinalização WS2812B via RMT |
| **Core 0** | `task_console_viz` | [`console_viz.c`](components/mm_console_viz/src/console_viz.c) | `2` | `<= 10 Hz` | `4.096` (est.) | Quadro ASCII/ANSI VT100 e interpretador serial interativo na UART0 (`921600 bps`) |

> **Análise de Tempo de Resposta (Liu–Layland RTA no Core 1):** carga de CPU estimada em **$\mathbf{52{,}8\%} < \mathbf{74{,}35\%}$** (cota para 5 tarefas periódicas), assegurando `47,2%` de reserva computacional e ocupação efetiva abaixo de `20%` no `I2C0` e `12,2%` no `I2C1`.

<details>
<summary><b>Índice Arquitetural em 4 Camadas DAG (16 Componentes <code>components/mm_*</code>)</b></summary>

1. **Camada 0 — Contratos, Persistência e Barramento:**
   - [`mm_config`](components/mm_config/include): contratos header-only ([`board_pins.h`](components/mm_config/include/board_pins.h), [`robot_params.h`](components/mm_config/include/robot_params.h), [`calib_types.h`](components/mm_config/include/calib_types.h), [`maze_types.h`](components/mm_config/include/maze_types.h), [`motion_types.h`](components/mm_config/include/motion_types.h)).
   - [`mm_topic_bus`](components/mm_topic_bus): barramento Pub/Sub estático em DRAM BSS (`topic_types.h`, `topic_bus.h`, `topic_bus.c`).
   - [`mm_storage`](components/mm_storage): gravação NVS com verificação `esp_rom_crc32_le` (`calib_v3` e `maze_v1`).
2. **Camada 1 — HAL & Drivers (`ESP-IDF v6.1` Nativo):**
   - [`mm_hal_i2c`](components/mm_hal_i2c): `driver/i2c_master.h` @ `400 kHz`, leituras split e SDA-Mux com *bus recovery* seguro (`GPIO5`/`GPIO15`).
   - [`mm_drv_apds9960`](components/mm_drv_apds9960): `3× APDS-9960` (`0x39`), anti-`PGSAT`, mediana-3 e gate cinemático via `ROBOT_POSE`.
   - [`mm_drv_lsm6ds3`](components/mm_drv_lsm6ds3): probe adaptativo `0x6A`/`0x6B` e amostragem `400 Hz` no referencial bruto do chip.
   - [`mm_drv_motors`](components/mm_drv_motors): Ponte-H MCPWM `25 kHz` Slow Decay (`drv_drv8833.c`) + PCNT $4\times$ (`drv_encoder_pcnt.c`) com janela deslizante de `8 ms`.
   - [`mm_hmi`](components/mm_hmi): RMT `WS2812B` (`drv_ws2812_rmt.c`) e controlador `Key1`/LED (`hmi_manager.c`).
3. **Camada 2 — Estimação, Aprendizado e Controle:**
   - [`mm_ml_adaptive`](components/mm_ml_adaptive): RLS $3\times 3$ (`100 Hz`), predição sem encoder (`ml_rls_predict_vel_mm_s`), Fuzzy-PID Sugeno, atrito $\mu_{\mathrm{piso}}$ e filtro anti-tremor `ml_heading_vib_step`.
   - [`mm_kinematics`](components/mm_kinematics): álgebra $SO(3)$ (`imu_math.c`), autocalibração 4 fases + metrologia longa (`imu_auto_calib.c`), fusão física/ZUPT (`kinematics_fusion.c`) e EKF espacial (`state_estimator.c`).
   - [`mm_motion_ctrl`](components/mm_motion_ctrl): malha cascata `1000 Hz`, perfil *S-curve*, pivôs suaves `90°`, Stanley aberto e proteção EMF.
4. **Camada 3 — Mapeamento, Planejamento e Supervisão:**
   - [`mm_maze_map`](components/mm_maze_map): grade `16 × 16` Bayesiana (`maze_map.c`), `CELL_TRUTH`, quiralidade e relocalização HMM (`maze_reloc.c`).
   - [`mm_maze_solver`](components/mm_maze_solver): Flood Fill otimista, Dijkstra/A\* calibrado (`680 ms`/pivô `90°`), critério `fast_run_ready` e retorno inverso (`23 KB` em PSRAM).
   - [`mm_trajectory`](components/mm_trajectory): compilador ortogonal puro + passe *Forward–Backward* (`trajectory_planner.c`).
   - [`mm_console_viz`](components/mm_console_viz): painel ANSI VT100 + diagnósticos interativos (`8 KB` em PSRAM).
   - [`mm_supervisor`](components/mm_supervisor): FSM global, assistentes `'e'`, `'m'`, `'c'`, `'k'`, `'z'`, teto `10 min` e recuperação pós-impacto (`29 KB` em PSRAM).

</details>

---

## 🎯 Estimação, Controle Adaptativo e Navegação Autônoma

<div align="center">
<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/assets/fig_ekf_fusao.png" alt="Diagrama completo da fusão EKF 6-DOF, módulo kinematics_fusion.c, ZUPT e análise espacial em 128 bins" width="100%">
      <br><sub><b>Estimação &amp; Fusão Física (Cap. 4):</b> EKF 6-DOF em Joseph, ZUPT, detecção colisão/patinagem/buracos e <i>ring buffer</i> espacial de 128 bins (256 mm).</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/assets/fig_controle_cascata.png" alt="Arquitetura completa da malha de controle cascata a 1000 Hz integrada ao RLS 3x3, Fuzzy-PID Sugeno e anti-tremor ML" width="100%">
      <br><sub><b>Controle Cascata &amp; ML Online (Cap. 5):</b> malha a 1 kHz com geração <i>S-curve</i> espacial, Fuzzy-PID (9 regras), RLS 3&times;3 e lei de Stanley.</sub>
    </td>
  </tr>
</table>
</div>

- **Calibração Sem Assumir Montagem Fixa (`calib_v3` em NVS):** a IMU `LSM6DS3` pode ser montada em **qualquer posição e ângulo 3D**; em ~`15 s`, o robô identifica eixo de guinada, matriz $\mathbf{R}_{\mathrm{imu}\to\mathrm{body}} \in SO(3)$ e braço $\mathbf{r}_{\mathrm{imu}}$. Na bancada, os assistentes `'c'` (`2.880 mm`) e `'k'` (LM Huber–Cauchy) calibram respectivamente `ticks/bloco` das caixas `100:1` e ganhos ópticos para vão de `165 ± 5 mm`.
- **Proteção Física Contra Colisão, Patinagem e Buracos ([`kinematics_fusion.c`](components/mm_kinematics/src/kinematics_fusion.c)):** ao detectar $|a_{b,z}| > 2{,}8\;\mathrm{m/s^2}$ ou divergência entre aceleração inercial compensada e encoders (`a_imu - a_enc`), o filtro infla $\mathbf{R}_{\mathrm{enc}}$ (`25×`), trava leituras laterais e impõe $K_5 = 0$ sobre $b_{\omega_z}$ — mantendo a orientação intacta e acionando *ZUPT* (`35 ms`) em repouso.
- **Pivôs Estritos de `90°` com Variação Progressiva de Velocidade:** elimina curvas em arco; desacelera suavemente por curva cossenoidal nos últimos `90 mm` pré-curva, executa giro *S-curve* no próprio eixo com ganhos escalonados (`Kp×0,72 / Ki×0,45 / Kd×1,15`) e suspende atualizações ópticas durante `turn_gating_active` (`+60 ms` pós-giro).
- **Sobrevivência em Campo Aberto e Sem Sensores (`SENSOR_HEALTH_*`):** navega mesmo na ausência total de paredes (`[OPEN]`, guiado por projeção transversal Stanley com `K_ct = 2,6`), sem IMU (`[NO-IMU]`), sem IR (`[NO-IR]`) ou sem encoders (`[NO-ENC]`, usando predição inversa `ml_rls_predict_vel_mm_s()`).
- **Relocalização HMM Independente dos Encoders ([`maze_reloc.c`](components/mm_maze_map/src/maze_reloc.c)):** após choque ou derrapagem severa, o filtro HMM sobre a grade $N \times N$ cruza as assinaturas dos `3× APDS-9960` e reconstrói a posição métrica `(x, y)` diretamente pelas paredes da célula vencedora, enquanto o planejador ([`maze_solver.c`](components/mm_maze_solver/src/maze_solver.c)) encerra desvios redundantes assim que a melhor rota é confirmada e retorna exatamente pelo caminho inverso antes do *Fast Run*.

---

## 🎮 Operação em Campo, IHM e Console UART0

<div align="center">
<img src="docs/assets/fig_fsm_operacao.png" alt="Fluxo de estados operacionais do MicroRato com as cores exatas do LED WS2812B" width="88%">
<br>
<em>Máquina de estados operacional com padrões visuais do LED RGB WS2812B e transições por botão Key1, aceno frontal e UART0 (<a href="docs/manual_operacao/manual_microrato.pdf">Manual de Operação</a>).</em>
</div>

### Código de Cores do LED RGB (`GPIO27`) e Botão `Key1` (`GPIO0`)

| Cor / Ritmo do LED | Estado (`robot_sys_state_t`) | Significado Operacional e Próxima Ação |
| :--- | :--- | :--- |
| ⚪ **Branco suave fixo** | `STATE_IDLE` | Repouso seguro; pronto para diagnóstico UART0 ou seleção de arena |
| 🟡 **Amarelo pulsante (`2 Hz`)** | `STATE_CALIBRATING` | Autocalibração 3D em 4 fases em execução (**não mover o robô**) |
| 🔵 **Azul sólido** / 🟣 **Roxo sólido** | `STATE_ARMED_EXPLORE` | Armado para **`6 × 6`** (Azul, 2 cliques) ou **`16 × 16`** (Roxo, 3 cliques) |
| 🔷 **Flash Ciano / Magenta / Âmbar** | *Overlay* de objetivo | **1 clique** alterna meta: **Centro (`2×2`)**, **Quina Oposta** ou **Auto (`2×2`)** |
| 🟠 **Laranja piscando (`5 Hz`)** | `STATE_COUNTDOWN` | Contagem regressiva de `2,0 s` pós-aceno (1 clique cancela; aceno/tecla `'r'` dispara) |
| 🩵 **Ciano respirando (`0,83 Hz`)** | `STATE_EXPLORING` | Exploração autônoma do labirinto com retas e pivôs suaves de `90°` |
| 💙💚 **Azul $\leftrightarrow$ Verde (`1,4 Hz`)** | `STATE_RETURNING_HOME` | Retorno contínuo para `(0,0)` pela inversa exata da melhor rota descoberta |
| 🟢 **Verde pulsante lento (`0,45 Hz`)** | `STATE_READY_FAST_RUN` | Mapa validado e salvo na NVS (`maze_v1`); aguardando aceno para *Fast Run* |
| 💚 **Verde sólido** | `STATE_FAST_RUNNING` | Corrida Rápida oficial em execução até a meta |
| ✨ **Strobe Verde/Branco $\rightarrow$ Verde fixo** | `STATE_GOAL_STOPPED` | Parada absoluta dentro da zona objetivo (`v ≤ 14 mm/s`, Regra 6.3 X TUR) |
| 🔴 **Vermelho piscando (`4 Hz`)** | `STATE_FAULT` | Falha crítica (calibração, timeout `600 s`, *stall* irrecuperável ou boot); **1 clique** limpa (exceto `BOOT_HW`) |

> [!TIP]
> **Guia Rápido de Campo (`Key1` + Aceno Frontal):**
> - **1 clique:** alterna meta (`Centro` / `Quina` / `Auto`) quando armado; cancela `COUNTDOWN`; limpa falha não crítica.
> - **2 / 3 / 4 cliques:** arma **`6×6`** (Azul) · arma **`16×16`** (Roxo) · carrega último mapa salvo na **NVS** direto em **`READY_FAST_RUN`** (Verde pulsante).
> - **Segurar $\ge 1{,}0\text{ s}$:** em repouso inicia a **autocalibração 3D**; em movimento aciona **Abort de Emergência** imediato (`nSLEEP=LOW`).
> - **Aceno Frontal sem toque:** manter frente livre ($> 80\text{ mm}$ por `200 ms`), aproximar a mão ($< 60\text{ mm}$ por `≥ 280 ms`) e retirar para iniciar `2,0 s` (sem IR frontal, inicia em `4,0 s` ou via `'r'`).

<details>
<summary><b>Comandos Interativos via UART0 (<code>921600 bps</code>) e Códigos de Falha</b></summary>

#### Comandos de Bancada (`idf.py monitor`)

| Tecla | Estados Aceitos | Função Executada |
| :---: | :--- | :--- |
| `?` | Qualquer | Exibe a lista resumida de comandos no console serial |
| `p` | Qualquer | Pausa / retoma a atualização automática do quadro ANSI VT100 (`[NO-IMU]`, `[NO-ENC]`, `[NO-IR]`, `[OPEN]`) |
| `r` | `ARMED_*` / `READY_*` | Dispara imediatamente a contagem regressiva de `2,0 s` sem aguardar aceno |
| `x` / `q` | Em diagnóstico | Aborta com segurança qualquer assistente ou teste ativo |
| `e` | `IDLE` / `FAULT` | Diagnóstico de `5 s`: matriz IMU 3D, escalas L/R, sinais PCNT, GPIOs e *crosstalk* IR |
| `m` | `IDLE` / `FAULT` | Teste sequencial de 6 etapas nos motores DRV8833 (até `95%` PWM) *(manter rodas suspensas)* |
| `c` | `IDLE` / `FAULT` | Assistente de **metrologia longa (`2.880 mm` = 18×16 cm)** (`'g'` autônomo / `'m'` manual) |
| `k` | `IDLE` / `FAULT` | Assistente óptico dos **3× APDS-9960**: mede *crosstalk* aberto (`'g'`) e referência em corredor `165 ± 5 mm` (`'s'`/`'y'`) |
| `z` | `IDLE` / `FAULT` | Apaga `calib_v3` (e legado `calib_v2`) da NVS e restaura padrões nominais em RAM |

#### Códigos de Falha (`fault_code`)

| Código | Enum | Descrição |
| :---: | :--- | :--- |
| `0x0001` | `SUP_FAULT_BOOT_HW` | Falha crítica em barramento, NVS, motor ou tasks no boot *(falhas isoladas de IMU/IR iniciam em modo degradado)* |
| `0x0002` | `SUP_FAULT_ROUND_TIMEOUT` | Estouro do orçamento regulamentar total de `600 s` (`10 min`) no X TUR |
| `0x0004` | `SUP_FAULT_STALL_UNRECOVERABLE` | Travamento mecânico persistente após `6` ciclos de recuo (`35 mm`) e espera ZUPT (`60 ms`) |
| `0x0008` | `SUP_FAULT_CALIB_FAILED` | Falha numérica na autocalibração 3D |
| `0x0010` | `SUP_FAULT_NO_VALID_PATH` | Grafo sem trajetória válida até a meta ou retorno à célula `(0,0)` |
| `0x0020` | `SUP_FAULT_TRAJ_COMPILE` | Falha ao compilar segmentos na fila `TRAJECTORY_CMD` |

</details>

---

## 📊 Reprodutibilidade Experimental e Métricas Verificadas

### 1. Compilação e Gravação no ESP32 (`ESP-IDF v6.1.0` / PowerShell)

```powershell
# Carregue o ambiente ESP-IDF v6.1.0
. 'A:\Program\esp\tools\Microsoft.v6.1.PowerShell_profile.ps1'

# Configure o alvo (se alterou sdkconfig.defaults, remova o sdkconfig antigo antes)
idf.py set-target esp32

# Compile o binário final e inspecione a ocupação de memória
idf.py build
idf.py size
idf.py size-components

# Grave via USB e abra o monitor ANSI VT100 a 921600 bps (ajuste COMx)
idf.py -p COMx flash monitor
```

### 2. Suíte Determinística de Validação Host em C17 (`12 Suítes / 3.903 Verificações`)

Compila diretamente os códigos reais de produção ([`imu_math.c`](components/mm_kinematics/src/imu_math.c), [`kinematics_fusion.c`](components/mm_kinematics/src/kinematics_fusion.c), [`ml_adaptive.c`](components/mm_ml_adaptive/src/ml_adaptive.c), [`maze_reloc.c`](components/mm_maze_map/src/maze_reloc.c), [`maze_solver.c`](components/mm_maze_solver/src/maze_solver.c) e [`trajectory_planner.c`](components/mm_trajectory/src/trajectory_planner.c)) com todos os avisos tratados como erro (`-Werror`):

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

### 3. Recompilação da Documentação Científica (`LuaLaTeX + BibTeX`)

```powershell
# Tratado Teórico (170 páginas, abnTeX2)
Push-Location docs/relatorio_teorico
lualatex -interaction=nonstopmode -halt-on-error main.tex
bibtex main
lualatex -interaction=nonstopmode -halt-on-error main.tex
lualatex -interaction=nonstopmode -halt-on-error main.tex
Pop-Location

# Manual de Operação em Campo
Push-Location docs/manual_operacao
lualatex -interaction=nonstopmode -halt-on-error manual_microrato.tex
lualatex -interaction=nonstopmode -halt-on-error manual_microrato.tex
Pop-Location
```

### Resultados Quantitativos de Compilação e Validação

| Segmento de Memória (`idf.py size`) | Ocupação Medida | Capacidade / Partição | Utilização / Observação |
| :--- | ---: | ---: | :--- |
| **Imagem binária total (`idf.py size`)** | **`442.576 B`** | `4.194.304 B` (`factory`) | **`10,55%`** (`MicroRato.bin`: `442.688 B` / `0x6c140`) |
| **DRAM estática total (`.bss` + `.data`)** | **`87.246 B`** | `180.736 B` | **`48,27%`** (`93.490 B` livres — meta `< 55%` atendida) |
| &nbsp;&nbsp;&rdsh; `.bss` / `.data` | `74.424 B` / `12.822 B` | `180.736 B` | `41,18%` / `7,09%` |
| **IRAM interna (`.text` + `.vectors`)** | **`57.815 B`** | `131.072 B` | **`44,11%`** (`73.257 B` livres) |
| **Código e Dados em Flash (`XiP QIO 80 MHz`)** | `283.343 B` / `88.556 B` | `4.194.304 B` | `.text` (`283.343 B`) + `.rodata`/`appdesc`/`tdata` (`88.556 B`) |
| **PSRAM estática (`.ext_ram.bss`)** | **`60.476 B`** | `8.388.608 B` | **`0,72%`** (`mm_supervisor`, `mm_maze_solver`, `mm_console_viz`) |
| **Memória `RTC SLOW`** | **`64 B`** | `8.192 B` | `0,78%` |

<details>
<summary><b>Consumo Detalhado por Biblioteca Compilada (<code>esp_idf_size --archives --format csv</code>)</b></summary>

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

| Suíte Host C17 | Domínio Verificado em Produção | Métricas Quantitativas Observadas (`3.903/3.903` OK) |
| :---: | :--- | :--- |
| **1** | Autocalibração $SO(3)$ + OLS 3D sem prior CAD | `12` orientações arbitrárias: gravidade `≤ 0,020°`, guinada `≤ 0,066°`, braço `≤ 0,40 mm` |
| **2** | Filtro ML anti-tremor + PID + conservação de *bias* | Redução de `86,4%` no ruído PID e deriva angular controlada em `0,234°` |
| **3** | Metrologia longa das rodas (`2.880 mm`, N20 `100:1`) | Estresse com derrapagem/tremor: erro `L = 0,347%`, `R = 0,292%`, voltas `= 0,320%` |
| **4** | Regressão óptica LM Huber–Cauchy (`±5 mm`) | Erro quadrático médio de **`1,23 mm`** com rejeição de *outliers* |
| **5–6** | Pivôs *S-curve* `90°`, *turn gating* e isolamento sem encoder | Erro `0,88°`/`0,85°`, *overshoot* `= 0,00°`, `0` arcos/diagonais; coleta travada em giro |
| **7–9** | Navegação `6×6` / `16×16`, campo aberto, sensores offline e polaridade `100:1` | Operação íntegra em `[OPEN]`, `[NO-IMU]`, `[NO-ENC]`, `[NO-IR]` e avanço corrigido `+X` |
| **10** | Fusão física (`kinematics_fusion.c`), ZUPT, colisão, patinagem e buracos | Colisão `< 30 ms`; congelamento $K_5 = 0$ ($\Delta b_{\omega_z} < 10^{-4}$); Stanley aberto $\|e_{\mathrm{ct}}\| < 1{,}0\text{ mm}$ |
| **11** | Relocalização topológica HMM sem encoders (`maze_reloc.c`) | Erro odômico de 1 bloco corrigido em `< 5,0 mm`; `0` falsos saltos em pista aberta |
| **12** | Corte de exploração redundante e retorno inverso ótimo | Inversão exata sem desvios inúteis; retorno `16×16` aberto em `≤ 4` segmentos |

> **Fronteira Metodológica de Validação:** A compilação limpa no `ESP-IDF v6.1.0`, o escalonamento dual-core, as cotas de memória estática e todas as **12 suítes determinísticas C17 (`3.903` asserções, `0` falhas)** estão integralmente comprovados; o perfilamento por contadores de ciclo (`CCOUNT`) em silício e os tempos oficiais cronometrados nas arenas físicas `6×6` e `16×16` correspondem aos ensaios em pista da competição.

---

## 📚 Documentação, Estrutura e Como Citar

| Documento / Artefato | Descrição Técnica | Acesso Direto |
| :--- | :--- | :--- |
| **Tratado Técnico-Científico (`170 pág.`)** | Deduções formais ($SO(3)$, EKF Joseph, `kinematics_fusion`, RLS, Fuzzy-PID, HMM, Dijkstra/A\*, RTA dual-core e 58 referências) | [`docs/relatorio_teorico/main.pdf`](docs/relatorio_teorico/main.pdf) · [`main.tex`](docs/relatorio_teorico/main.tex) |
| **Manual de Operação em Campo** | Referência rápida para competição: LED RGB WS2812B, `Key1`, aceno frontal, calibração `calib_v3` e console UART0 | [`docs/manual_operacao/manual_microrato.pdf`](docs/manual_operacao/manual_microrato.pdf) · [`manual_microrato.tex`](docs/manual_operacao/manual_microrato.tex) |
| **Regulamento Oficial X TUR 2026** | Diretrizes oficiais da competição de Micromouse da PET Engenharia Elétrica — UFU | [`docs/X_TUR___Guia_de_Projeto__Regras_e_Avaliacao_Atualizado.pdf`](docs/X_TUR___Guia_de_Projeto__Regras_e_Avaliacao_Atualizado.pdf) |
| **Mapa Arquitetural (`PROJECT_MAP.md`)** | Índice completo arquivo-a-arquivo de cabeçalhos, assinaturas, *mailboxes* e invariantes de segurança | [`PROJECT_MAP.md`](PROJECT_MAP.md) |
| **Configuração de Build & Flash** | Tabela de partições customizada (`16 MB` Flash) e flags de SDK (`240 MHz`, PSRAM `8 MB`, BT off) | [`partitions.csv`](partitions.csv) · [`sdkconfig.defaults`](sdkconfig.defaults) |

<details>
<summary><b>Árvore Estrutural do Repositório</b></summary>

```text
MicroRato/
├── CMakeLists.txt                   # Projeto raiz ESP-IDF v6.1.0 (MicroRato)
├── PROJECT_MAP.md                   # Mapa completo de arquitetura, assinaturas e pinout
├── partitions.csv                   # Tabela Flash 16 MB (nvs 128 KB, factory 4 MB, coredump 64 KB)
├── sdkconfig.defaults               # ESP32 240 MHz, QIO 80 MHz, PSRAM 8 MB, FreeRTOS 1000 Hz SMP
├── main/                            # Sequência ordenada de inicialização (main.c)
├── components/                      # 16 componentes modulares em DAG estritamente acíclico (mm_*)
│   ├── mm_config/                   #   Contratos header-only (pinos, parâmetros, calibração, mapa)
│   ├── mm_topic_bus/ & mm_storage/  #   Barramento zero-allocation em BSS e NVS com CRC-32
│   ├── mm_hal_i2c/                  #   Mestre I2C0/I2C1 @ 400 kHz e SDA-Mux via GPIO Matrix
│   ├── mm_drv_*/ & mm_hmi/          #   Drivers DRV8833, PCNT 4x, LSM6DS3, 3x APDS-9960, WS2812B e Key1
│   ├── mm_kinematics/ & mm_ml_adaptive/ & mm_motion_ctrl/  # EKF, kinematics_fusion, ML, cascata 1 kHz
│   └── mm_maze_map/ & mm_maze_solver/ & mm_trajectory/ & mm_console_viz/ & mm_supervisor/
├── tests/host_sim/                  # Suíte determinística C17 com mocks (12 suítes / 3.903 checks)
└── docs/
    ├── assets/                      # Banner autoral, renders CAD 3D (Fusion 360) e diagramas técnicos
    ├── manual_operacao/             # Manual de operação em campo (LaTeX + PDF)
    ├── relatorio_teorico/           # Tratado científico completo em abnTeX2 (170 pág., LaTeX + PDF)
    └── X_TUR___Guia_de_Projeto__Regras_e_Avaliacao_Atualizado.pdf
```

</details>

### Como Citar Este Trabalho (`BibTeX`)

```bibtex
@techreport{rodrigues2026microrato,
  author      = {Bruno Soares Rodrigues},
  title       = {Projeto MicroRato: Arquitetura Te{\'o}rico-Matem{\'a}tica, Estima{\c{c}}{\~a}o Sensorial, Controle Adaptativo e Planejamento de Trajet{\'o}rias para Rob{\^o} Micromouse},
  institution = {Faculdade de Engenharia El{\'e}trica (FEELT), Universidade Federal de Uberl{\^a}ndia (UFU)},
  address     = {Uberl{\^a}ndia, MG, Brasil},
  year        = {2026},
  note        = {Firmware ESP-IDF v6.1.0 / FreeRTOS SMP (ESP32-WROVER-E) para o X Torneio Universit{\'a}rio de Rob{\'o}tica (X TUR 2026). Dispon{\'i}vel em: https://github.com/Bruno0103/MicroRato}
}
```

---

<div align="center">

**Desenvolvido por [Bruno Soares Rodrigues](https://github.com/Bruno0103)** · Engenharia de Computação — **FEELT / Universidade Federal de Uberlândia (UFU)**  
*"Teoria sólida verificada em código e bancada física real."*

</div>
