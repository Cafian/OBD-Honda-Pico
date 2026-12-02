# OBD_Honda — Telemetria Automotiva com FreeRTOS e Lógica Fuzzy

Sistema embarcado desenvolvido em **C (C11)** para a **Raspberry Pi Pico (RP2040)** utilizando o **Pico SDK** e o sistema operacional de tempo real **FreeRTOS**. O projeto comunica-se diretamente com ECUs **Honda OBD1** (protocolo DLC / K-Line), exibe telemetria em unidades do Sistema Internacional (SI) em um display LCD 16x2, aciona alertas sonoros via PWM ($8\text{ kHz}$) e executa um motor de **Inteligência Artificial (Lógica Fuzzy)** em tempo real para proteção dinâmica do motor.

---

## Visão Geral do Funcionamento

O sistema opera de forma autônoma (independente de computador), lendo continuamente 8 parâmetros da ECU do veículo. Os dados coletados passam por um motor de inferência Fuzzy embarcado que calcula o **Índice de Risco do Motor ($0\%$ a $100\%$)** com base na rotação (RPM), temperatura do líquido de arrefecimento (ECT) e posição do acelerador (TPS).

* **Operação Normal:** O display LCD 16x2 exibe a grandeza selecionada pelo usuário. Um botão tátil permite alternar instantaneamente entre as 9 telas disponíveis.
* **Condição de Risco ($\ge 60\%$):** O sistema aciona simultaneamente o alerta sonoro digital (áudio PCM de 8 bits via PWM), acende o LED indicador da placa e exibe a mensagem `ALERTA IA: RISCO` na segunda linha do display.
* **Log Serial:** Todos os pacotes processados também são transmitidos via USB CDC (`printf`) para monitoramento opcional em computador.

---

## Hardware e Pinagem (RP2040)

| Periférico | Interface / Função | Pinos (GPIO) | Detalhes Técnicos |
| :--- | :--- | :--- | :--- |
| **ECU Honda OBD1** | `UART0` (K-Line *half-duplex*) | `GP0` (TX) / `GP1` (RX) | $9600\text{ bps}$, protocolo DLC, *pull-up* interno em RX |
| **Display LCD 16x2** | `I2C0` | `GP4` (SDA) / `GP5` (SCL) | $100\text{ kHz}$, endereço `0x27`, *pull-ups* internos |
| **Alto-falante** | `PWM` | `GP15` | Áudio PCM 8 bits (`audio_data.h`), `wrap = 255`, `clkdiv = 8.0` |
| **Botão Tátil** | `GPIO` (IRQ) | `GP18` (Pino 24) + `GND` (Pino 23) | *Pull-up* interno, borda de descida, *debounce* de $200\text{ ms}$ |
| **LED de Alerta** | `GPIO` (Saída) | `GP25` (`PICO_DEFAULT_LED_PIN`) | Acionado em conjunto com o alerta sonoro |
| **Debug / Log** | `USB CDC` | Porta USB | `stdio_usb` habilitado, `stdio_uart` desabilitado |

---

## Arquitetura de Software (FreeRTOS)

O firmware utiliza o gerenciamento de memória `Heap4` e está organizado em um *pipeline* de **3 tarefas**, **2 filas** e **2 interrupções de hardware**:

```text
[ECU Honda] --(UART0)--> [vTaskECU (Prio 2)] --(xQueueECU)--> [vTaskIA (Prio 2)] --(xQueueDisplay)--> [vTaskDisplay (Prio 1)] --> [LCD / USB]
                                                                      |
                                                                      +---> [LED (GP25) + tocar_audio] --> [IRQ Timer 8 kHz (PWM GP15)]
```

### Tarefas e Interrupções

| Componente | Tipo | Prioridade | Temporização / Gatilho | Responsabilidade |
| :--- | :--- | :---: | :--- | :--- |
| **`vTaskECU`** | Task | 2 | Boot: $2\text{ s}$ / Ciclo: $500\text{ ms}$ | Executa `dlcInit()` e consulta 8 sensores da ECU via `dlcCommand()` (*timeout* de $250\text{ ms}$ por comando), publicando em `xQueueECU`. |
| **`vTaskIA`** | Task | 2 | `portMAX_DELAY` (Evento) | Consome `xQueueECU`, calcula o risco via Lógica Fuzzy, controla LED e `tocar_audio`, e publica em `xQueueDisplay`. |
| **`vTaskDisplay`** | Task | 1 | Timeout de $50\text{ ms}$ | Consome `xQueueDisplay`, atualiza o LCD 16x2 (9 telas) e envia telemetria via USB. |
| **`repeating_timer_callback`** | IRQ Timer | Hardware | Período de $125\,\mu\text{s}$ ($8\text{ kHz}$) | Atualiza o *duty cycle* do PWM em `GP15` com as amostras de `audio_data.h` sem sofrer atrasos do escalonador. |
| **`gpio_callback`** | IRQ GPIO | Hardware | Borda de descida (`GP18`) | Alterna `tela_atual` ciclicamente ($0$ a $8$) com filtro de *debounce* de $200\text{ ms}$. |

* **Filas (`Queue`):** `xQueueECU` e `xQueueDisplay` possuem tamanho unitário (`1`) e operam com `xQueueOverwrite()`, garantindo que cada etapa processe sempre o dado mais recente.
* **Proteção do Barramento K-Line:** Durante a comutação *half-duplex* (TX $\rightarrow$ RX) em `dlcCommand()`, o escalonador é suspenso brevemente (`vTaskSuspendAll()` / `xTaskResumeAll()`). Isso impede preempção de tarefas sem desabilitar as interrupções de hardware (mantendo o áudio de $8\text{ kHz}$ sem cortes). Cada pacote passa por descarte de eco, validação de cabeçalho e verificação de **checksum** (soma modular em `uint8_t` igual a `0x00`), retendo o último valor válido em caso de falha pontual.

---

## Inteligência Artificial Embarcada (Lógica Fuzzy — Sugeno)

Implementada em C puro na função `calcular_risco_fuzzy()`, a IA substitui alertas de rotação fixa por uma análise combinada de estresse térmico e mecânico:

1. **Fuzzificação das Entradas:**
   * **RPM:** Baixo, Médio e Alto (transições entre $1200$ e $3000\text{ RPM}$).
   * **Temperatura (ECT):** Frio ($< 343{,}15\text{ K}$), Ideal ($\approx 358{,}15\text{ K}$) e Quente ($> 373{,}15\text{ K}$).
   * **Acelerador (TPS):** Baixo e Alto (transições entre $25\%$ e $75\%$).
2. **Regras e Defuzzificação (Média Ponderada):**
   * **Risco Baixo (peso $15$):** Motor em temperatura ideal ou frio operando em baixa rotação.
   * **Risco Médio (peso $55$):** Motor ideal em rotação média, ou rotação alta com baixa carga (TPS baixo).
   * **Risco Alto (peso $95$):** Superaquecimento imediato (ECT quente), motor frio sob rotação média/alta, ou rotação alta combinada com TPS alto.
3. **Atuação:** Se o índice final for $\ge 60\%$, o sistema dispara o alerta sonoro e visual.

---

## Telas de Telemetria (LCD 16x2)

O botão no `GP18` alterna entre as 9 telas formatadas no Sistema Internacional (SI):

| Tela | Parâmetro | Unidade | Conversão / Origem |
| :---: | :--- | :---: | :--- |
| **0** | Rotação do Motor (`RPM`) | $\text{RPM}$ | $1875000 / \text{rpmBruto}$ |
| **1** | Velocidade (`Vel`) | $\text{m/s}$ | $\text{velBruta} / 3{,}6$ |
| **2** | Temperatura do Motor (`ECT`) | $\text{K}$ | Polinômio de 5º grau $+ 273{,}15\text{ K}$ |
| **3** | Pressão no Coletor (`MAP`) | $\text{Pa}$ | $\text{byte} \cdot 0{,}7 \cdot 1000$ |
| **4** | Avanço de Ignição (`Avn`) | $\text{rad}$ | Conversão de graus para radianos |
| **5** | Tensão da Bateria (`Bat`) | $\text{V}$ | $\text{byte} / 10{,}45$ |
| **6** | Posição da Borboleta (`TPS`) | $\%$ | Escala linear de $0$ a $100\%$ |
| **7** | Sonda Lambda (`O2`) | $\text{V}$ | Escala de $0$ a $4\text{ V}$ |
| **8** | Índice de Risco (`IA Risco`) | $\%$ | Saída do motor Fuzzy ($0$ a $100\%$) |

---

## Compilação e Gravação

### Pré-requisitos
* **Raspberry Pi Pico SDK** (v2.3.1 ou superior)
* **FreeRTOS-Kernel** clonado na raiz do projeto em `./FreeRTOS-Kernel`
* **CMake** ($\ge 3.13$), **Ninja** e toolchain `arm-none-eabi-gcc` (ou extensão *Raspberry Pi Pico* no VS Code)

### Estrutura do Projeto
```text
OBD_Honda/
├── CMakeLists.txt
├── FreeRTOSConfig.h
├── OBD_Honda.c
├── audio_data.h
├── .gitignore
└── FreeRTOS-Kernel/   # Ignorado no Git via .gitignore
```

### Passos para Compilar e Gravar
1. Abra a pasta raiz do projeto no **VS Code**.
2. Execute `Ctrl + Shift + P` e selecione **`Raspberry Pi Pico: Configure CMake`**.
3. Clique em **Compile** para gerar o arquivo `build/OBD_Honda.uf2`.
4. Conecte a Raspberry Pi Pico ao computador segurando o botão **BOOTSEL** e arraste o arquivo `OBD_Honda.uf2` para o drive `RPI-RP2`.

---

## Próximos Passos

* Implementar aviso visual no LCD em caso de perda de comunicação com a ECU.
* Migrar a recepção serial da ECU para interrupção de hardware (UART IRQ), eliminando a suspensão do escalonador.
* Refinar os limiares das funções de pertinência Fuzzy com novos testes em campo.
* Retomar o condicionamento do microfone para integrar o reconhecimento de voz.