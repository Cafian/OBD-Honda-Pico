#include <stdio.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"
#include "hardware/timer.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "audio_data.h"

#define UART_ID uart0
#define BAUD_RATE 9600
#define UART_TX_PIN 0
#define UART_RX_PIN 1

#define I2C_ID i2c0
#define I2C_SDA_PIN 4
#define I2C_SCL_PIN 5
#define LCD_ADDR 0x27

#define AUDIO_PIN 15
#define LED_PIN PICO_DEFAULT_LED_PIN
#define BTN_PIN 18

#define BTDATA_SIZE 20
#define PI_VAL 3.1415926535f
#define RISCO_LIMITE 60.0f
#define TOTAL_TELAS 9

// Struct de telemetria para envio via Queue
typedef struct {
    uint32_t rpm;
    uint32_t vel;
    float ect;
    float map;
    float avanco;
    float bat;
    float tps;
    float o2;
    float risco_fuzzy;
    bool alerta;
} DadosECU_t;

// Handles do FreeRTOS e variáveis globais
QueueHandle_t xQueueECU;
QueueHandle_t xQueueDisplay;
volatile uint8_t tela_atual = 0;
volatile uint32_t ultimo_clique = 0;
volatile uint32_t audio_idx = 0;
volatile bool tocar_audio = false;
uint slice_num;
uint channel;

// --- Interrupção de Hardware (Botão GP18) ---
void gpio_callback(uint gpio, uint32_t events) {
    if (gpio == BTN_PIN) {
        uint32_t agora = to_ms_since_boot(get_absolute_time());
        if (agora - ultimo_clique > 200) { // Debounce de 200 ms
            tela_atual = (tela_atual + 1) % TOTAL_TELAS;
            ultimo_clique = agora;
        }
    }
}

// --- Interrupção de Hardware (Áudio 8 kHz) ---
bool repeating_timer_callback(struct repeating_timer *t) {
    if (tocar_audio) {
        if (audio_idx < audio_raw_len) {
            pwm_set_chan_level(slice_num, channel, audio_raw[audio_idx]);
            audio_idx++;
        } else {
            audio_idx = 0;
        }
    } else {
        pwm_set_chan_level(slice_num, channel, 0);
        audio_idx = 0;
    }
    return true;
}

// --- Funções do LCD ---
void lcd_send_byte(uint8_t val, int mode) {
    uint8_t high = mode | (val & 0xF0) | 0x08;
    uint8_t low = mode | ((val << 4) & 0xF0) | 0x08;
    uint8_t buf[] = {
        (uint8_t)(high | 0x04), (uint8_t)(high),
        (uint8_t)(low | 0x04), (uint8_t)(low)
    };
    i2c_write_blocking(I2C_ID, LCD_ADDR, buf, 4, false);
}

void lcd_char(char val) { lcd_send_byte(val, 1); }
void lcd_cmd(uint8_t val) { lcd_send_byte(val, 0); }

void lcd_print(const char *s) {
    while (*s) lcd_char(*s++);
}

void lcd_set_cursor(int line, int col) {
    int row_offsets[] = { 0x00, 0x40 };
    lcd_cmd(0x80 | (col + row_offsets[line]));
}

void lcd_init() {
    sleep_ms(50);
    lcd_cmd(0x03); sleep_ms(5);
    lcd_cmd(0x03); sleep_ms(1);
    lcd_cmd(0x03);
    lcd_cmd(0x02);
    lcd_cmd(0x28);
    lcd_cmd(0x0C);
    lcd_cmd(0x01);
    sleep_ms(2);
}

// --- Funções da ECU ---
void dlcInit() {
    uint8_t init_seq[] = {0x68, 0x6A, 0xF5, 0xAF, 0xBF, 0xB3, 0xB2, 0xC1, 0xDB, 0xB3, 0xE9};
    uart_write_blocking(UART_ID, init_seq, sizeof(init_seq));
    vTaskDelay(pdMS_TO_TICKS(300));
}

int dlcCommand(uint8_t cmd, uint8_t num, uint8_t loc, uint8_t len, uint8_t *data) {
    uint8_t crc = (0xFF - (cmd + num + loc + len - 0x01));
    uint32_t timeOut = to_ms_since_boot(get_absolute_time()) + 250;

    memset(data, 0x00, BTDATA_SIZE);

    // Impede preempção de outras tasks durante a troca TX -> RX
    vTaskSuspendAll();

    gpio_set_function(UART_TX_PIN, GPIO_FUNC_UART);

    while (uart_is_readable(UART_ID)) uart_getc(UART_ID);

    uart_putc(UART_ID, cmd);
    uart_putc(UART_ID, num);
    uart_putc(UART_ID, loc);
    uart_putc(UART_ID, len);
    uart_putc(UART_ID, crc);
    uart_tx_wait_blocking(UART_ID);

    gpio_set_function(UART_TX_PIN, GPIO_FUNC_SIO);
    gpio_set_dir(UART_TX_PIN, GPIO_IN);

    int echoCount = 0;
    while (echoCount < 5 && to_ms_since_boot(get_absolute_time()) < timeOut) {
        if (uart_is_readable(UART_ID)) {
            uart_getc(UART_ID);
            echoCount++;
        }
    }

    int i = 0;
    while (i < (len + 3) && to_ms_since_boot(get_absolute_time()) < timeOut) {
        if (uart_is_readable(UART_ID)) {
            data[i] = uart_getc(UART_ID);
            i++;
        }
    }

    // Retoma o escalonador
    xTaskResumeAll();

    // 1. Valida quantidade de bytes e cabeçalho
    if (i < (len + 3)) return 0;
    if (data[0] != 0x00 || data[1] != (len + 3)) return 0;

    // 2. Valida checksum (soma de todos os bytes do pacote em uint8_t deve ser 0)
    uint8_t soma = 0;
    for (int j = 0; j < (len + 3); j++) {
        soma += data[j];
    }
    if (soma != 0x00) return 0;

    return 1;
}

// --- Motor de Lógica Fuzzy (Sugeno) ---
static float fuzzy_min(float a, float b) { return (a < b) ? a : b; }
static float fuzzy_max(float a, float b) { return (a > b) ? a : b; }

static float trap_esq(float x, float a, float b) {
    if (x <= a) return 1.0f;
    if (x >= b) return 0.0f;
    return (b - x) / (b - a);
}

static float trap_dir(float x, float a, float b) {
    if (x <= a) return 0.0f;
    if (x >= b) return 1.0f;
    return (x - a) / (b - a);
}

static float tri(float x, float a, float b, float c) {
    if (x <= a || x >= c) return 0.0f;
    if (x <= b) return (x - a) / (b - a);
    return (c - x) / (c - b);
}

// Inferência Fuzzy: (RPM, ECT em K, TPS em %) -> Índice de Risco (0 a 100%)
float calcular_risco_fuzzy(uint32_t rpm_u, float ect_k, float tps) {
    float rpm = (float)rpm_u;

    // 1. Fuzzificação das entradas
    float rpm_baixo = trap_esq(rpm, 1200.0f, 2000.0f);
    float rpm_medio = tri(rpm, 1200.0f, 2000.0f, 3000.0f);
    float rpm_alto  = trap_dir(rpm, 2000.0f, 3000.0f);

    float ect_frio   = trap_esq(ect_k, 323.15f, 343.15f);      // < 343,15 K
    float ect_ideal  = tri(ect_k, 333.15f, 358.15f, 378.15f);  // ~358 K
    float ect_quente = trap_dir(ect_k, 373.15f, 383.15f);      // > 373,15 K

    float tps_baixo = trap_esq(tps, 25.0f, 55.0f);
    float tps_alto  = trap_dir(tps, 40.0f, 75.0f);

    // 2. Avaliação das Regras
    float r_baixo = fuzzy_max(
        fuzzy_min(ect_ideal, rpm_baixo),
        fuzzy_min(ect_frio, rpm_baixo)
    );

    float r_medio = fuzzy_max(
        fuzzy_min(ect_ideal, rpm_medio),
        fuzzy_min(rpm_alto, tps_baixo)
    );

    float r_alto = ect_quente; // Superaquecimento = risco alto imediato
    r_alto = fuzzy_max(r_alto, fuzzy_min(ect_frio, rpm_medio));
    r_alto = fuzzy_max(r_alto, fuzzy_min(ect_frio, rpm_alto));
    r_alto = fuzzy_max(r_alto, fuzzy_min(rpm_alto, tps_alto));

    // 3. Defuzzificação (Média Ponderada / Sugeno)
    float soma_pesos = r_baixo + r_medio + r_alto;
    if (soma_pesos == 0.0f) return 0.0f;

    return (r_baixo * 15.0f + r_medio * 55.0f + r_alto * 95.0f) / soma_pesos;
}

// --- Task 1: Leitura da ECU ---
void vTaskECU(void *pvParameters) {
    vTaskDelay(pdMS_TO_TICKS(2000));
    dlcInit();

    uint8_t dlcdata[BTDATA_SIZE];
    DadosECU_t dados = {0};

    while (1) {
        if (dlcCommand(0x20, 0x05, 0x00, 0x02, dlcdata)) {
            if ((dlcdata[2] == 255) && (dlcdata[3] == 255)) {
                dados.rpm = 0;
            } else {
                uint32_t rpmBruto = ((uint32_t)dlcdata[2] << 8) | dlcdata[3];
                if (rpmBruto != 0 && rpmBruto != 65535) dados.rpm = 1875000UL / rpmBruto;
            }
        }

        if (dlcCommand(0x20, 0x05, 0x02, 0x01, dlcdata)) dados.vel = dlcdata[2];

        if (dlcCommand(0x20, 0x05, 0x10, 0x01, dlcdata)) {
            float f = (float)dlcdata[2];
            f = 155.04149f - f * 3.0414878f + powf(f, 2) * 0.03952185f - powf(f, 3) * 0.00029383913f + powf(f, 4) * 0.0000010792568f - powf(f, 5) * 0.0000000015618437f;
            dados.ect = f + 273.15f;
        }

        if (dlcCommand(0x20, 0x05, 0x12, 0x01, dlcdata)) dados.map = (dlcdata[2] * 0.7f) * 1000.0f;
        if (dlcCommand(0x20, 0x05, 0x26, 0x01, dlcdata)) dados.avanco = (((float)dlcdata[2] / 2.0f) - 64.0f) * (PI_VAL / 180.0f);
        if (dlcCommand(0x20, 0x05, 0x17, 0x01, dlcdata)) dados.bat = (float)dlcdata[2] / 10.45f;
        if (dlcCommand(0x20, 0x05, 0x14, 0x01, dlcdata)) dados.tps = (float)dlcdata[2] * 100.0f / 255.0f;
        if (dlcCommand(0x20, 0x05, 0x15, 0x01, dlcdata)) dados.o2 = ((float)dlcdata[2] * 4.0f) / 255.0f;

        xQueueOverwrite(xQueueECU, &dados);

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

// --- Task 2: Processamento de IA (Lógica Fuzzy) e Controle de Alerta ---
void vTaskIA(void *pvParameters) {
    DadosECU_t dados;

    while (1) {
        if (xQueueReceive(xQueueECU, &dados, portMAX_DELAY) == pdTRUE) {
            dados.risco_fuzzy = calcular_risco_fuzzy(dados.rpm, dados.ect, dados.tps);
            dados.alerta = (dados.risco_fuzzy >= RISCO_LIMITE);

            tocar_audio = dados.alerta;
            gpio_put(LED_PIN, dados.alerta ? 1 : 0);

            xQueueOverwrite(xQueueDisplay, &dados);
        }
    }
}

// --- Task 3: Atualização do LCD e Saída Serial ---
void vTaskDisplay(void *pvParameters) {
    DadosECU_t dados = {0};
    char buffer_lcd[17];
    uint8_t ultima_tela = tela_atual;

    lcd_init();
    lcd_set_cursor(0, 0);
    lcd_print("Iniciando ECU...");

    while (1) {
        bool novos_dados = (xQueueReceive(xQueueDisplay, &dados, pdMS_TO_TICKS(50)) == pdTRUE);
        uint8_t tela = tela_atual;

        if (novos_dados || tela != ultima_tela) {
            ultima_tela = tela;

            switch (tela) {
                case 0: snprintf(buffer_lcd, sizeof(buffer_lcd), "RPM: %-11lu", dados.rpm); break;
                case 1: snprintf(buffer_lcd, sizeof(buffer_lcd), "Vel: %.1f m/s   ", dados.vel / 3.6f); break;
                case 2: snprintf(buffer_lcd, sizeof(buffer_lcd), "ECT: %.1f K     ", dados.ect); break;
                case 3: snprintf(buffer_lcd, sizeof(buffer_lcd), "MAP: %.0f Pa    ", dados.map); break;
                case 4: snprintf(buffer_lcd, sizeof(buffer_lcd), "Avn: %.2f rad   ", dados.avanco); break;
                case 5: snprintf(buffer_lcd, sizeof(buffer_lcd), "Bat: %.2f V     ", dados.bat); break;
                case 6: snprintf(buffer_lcd, sizeof(buffer_lcd), "TPS: %.1f %%     ", dados.tps); break;
                case 7: snprintf(buffer_lcd, sizeof(buffer_lcd), "O2:  %.2f V     ", dados.o2); break;
                case 8: snprintf(buffer_lcd, sizeof(buffer_lcd), "IA Risco: %3.0f%%  ", dados.risco_fuzzy); break;
            }

            lcd_set_cursor(0, 0);
            lcd_print(buffer_lcd);
            lcd_set_cursor(1, 0);
            lcd_print(dados.alerta ? "ALERTA IA: RISCO" : "                ");

            if (novos_dados) {
                printf("RPM:%lu | Vel:%.2f m/s | ECT:%.2f K | MAP:%.2f Pa | Avanco:%.2f rad | Bat:%.2f V | TPS:%.2f %% | O2:%.2f V | Risco:%.1f %%\n",
                        dados.rpm, dados.vel / 3.6f, dados.ect, dados.map, dados.avanco, dados.bat, dados.tps, dados.o2, dados.risco_fuzzy);
            }
        }
    }
}

int main() {
    stdio_init_all();

    // Hardware I2C (LCD)
    i2c_init(I2C_ID, 100 * 1000);
    gpio_set_function(I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA_PIN);
    gpio_pull_up(I2C_SCL_PIN);

    // Hardware UART (ECU)
    uart_init(UART_ID, BAUD_RATE);
    gpio_set_function(UART_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(UART_RX_PIN, GPIO_FUNC_UART);
    gpio_pull_up(UART_RX_PIN);

    // Hardware PWM (Áudio)
    gpio_set_function(AUDIO_PIN, GPIO_FUNC_PWM);
    slice_num = pwm_gpio_to_slice_num(AUDIO_PIN);
    channel = pwm_gpio_to_channel(AUDIO_PIN);
    pwm_set_wrap(slice_num, 255);
    pwm_set_clkdiv(slice_num, 8.0f);
    pwm_set_enabled(slice_num, true);

    // Hardware LED (Alerta)
    gpio_init(LED_PIN);
    gpio_set_dir(LED_PIN, GPIO_OUT);
    gpio_put(LED_PIN, 0);

    // Hardware Botão (GP18 -> GND com Interrupção)
    gpio_init(BTN_PIN);
    gpio_set_dir(BTN_PIN, GPIO_IN);
    gpio_pull_up(BTN_PIN);
    gpio_set_irq_enabled_with_callback(BTN_PIN, GPIO_IRQ_EDGE_FALL, true, &gpio_callback);

    // Timer de hardware para o áudio (8 kHz)
    static struct repeating_timer timer;
    add_repeating_timer_us(-125, repeating_timer_callback, NULL, &timer);

    // Criação das Queues (tamanho 1 para xQueueOverwrite)
    xQueueECU = xQueueCreate(1, sizeof(DadosECU_t));
    xQueueDisplay = xQueueCreate(1, sizeof(DadosECU_t));

    // Criação das Tasks
    xTaskCreate(vTaskECU, "ECU_Task", 1024, NULL, 2, NULL);
    xTaskCreate(vTaskIA, "IA_Fuzzy_Task", 1024, NULL, 2, NULL);
    xTaskCreate(vTaskDisplay, "Display_Task", 1024, NULL, 1, NULL);

    // Inicia o escalonador do FreeRTOS
    vTaskStartScheduler();

    while (1);
    return 0;
}