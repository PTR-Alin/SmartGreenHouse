#include "stm32c0xx_hal.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define DHT_PORT GPIOA
#define DHT_PIN  GPIO_PIN_4
#define LED_PORT GPIOA
#define LED_PIN  GPIO_PIN_5

/* LED-uri de alarma, active HIGH, fiecare cu rezistenta de 220 ohmi */
#define ALARM_PORT     GPIOB
#define ALARM_TEMP_HI  GPIO_PIN_0   /* rosu */
#define ALARM_TEMP_LO  GPIO_PIN_1   /* albastru */
#define ALARM_HUM_HI   GPIO_PIN_2   /* galben */
#define ALARM_HUM_LO   GPIO_PIN_7   /* portocaliu */
#define ALL_ALARMS (ALARM_TEMP_HI | ALARM_TEMP_LO | ALARM_HUM_HI | ALARM_HUM_LO)

#define KEYPAD_ROWS (GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_6 | GPIO_PIN_7)
#define KEYPAD_COLS (GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6)

UART_HandleTypeDef huart2;
TIM_HandleTypeDef htim3;

void SystemClock_Config(void);
void Error_Handler(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM3_Init(void);

/* Parametrii modificabili in timpul simularii */
static uint16_t temp_on_c = 30;
static uint16_t temp_off_c = 28;
static uint16_t temp_min_c = 15;  /* alerta temperatura prea mica */
static uint16_t humidity_min_pct = 40;
static uint16_t humidity_max_pct = 80;

static uint8_t fan_on = 0;
static uint8_t sensor_valid = 0;
static int16_t last_temp10 = 0;
static uint16_t last_humidity10 = 0;

static char editing = 0;
static char typed[4] = {0};
static uint8_t typed_len = 0;

static const uint16_t row_pins[4] = {
    GPIO_PIN_0, GPIO_PIN_1, GPIO_PIN_6, GPIO_PIN_7
};
static const uint16_t col_pins[4] = {
    GPIO_PIN_3, GPIO_PIN_4, GPIO_PIN_5, GPIO_PIN_6
};
static const char keymap[4][4] = {
    {'1', '2', '3', 'A'},
    {'4', '5', '6', 'B'},
    {'7', '8', '9', 'C'},
    {'*', '0', '#', 'D'}
};

static void UART_Print(const char *text)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)text, (uint16_t)strlen(text), 1000);
}

static uint16_t Micros16(void)
{
    return (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
}

static void Delay_us(uint16_t us)
{
    uint16_t start = Micros16();
    while ((uint16_t)(Micros16() - start) < us) { }
}

static uint8_t Wait_DHT_Level(GPIO_PinState level, uint16_t timeout_us)
{
    uint16_t start = Micros16();
    while (HAL_GPIO_ReadPin(DHT_PORT, DHT_PIN) != level) {
        if ((uint16_t)(Micros16() - start) >= timeout_us) return 0;
    }
    return 1;
}

static void DHT_SetMode(uint32_t mode)
{
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = DHT_PIN;
    gpio.Mode = mode;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(DHT_PORT, &gpio);
}

/* Rezultatele sunt in zecimi de grad Celsius si procente. */
static uint8_t DHT22_Read(int16_t *temperature10, uint16_t *humidity10)
{
    uint8_t data[5] = {0};

    DHT_SetMode(GPIO_MODE_OUTPUT_OD);
    HAL_GPIO_WritePin(DHT_PORT, DHT_PIN, GPIO_PIN_RESET);
    HAL_Delay(3);
    HAL_GPIO_WritePin(DHT_PORT, DHT_PIN, GPIO_PIN_SET);
    Delay_us(30);
    DHT_SetMode(GPIO_MODE_INPUT);

    if (!Wait_DHT_Level(GPIO_PIN_RESET, 200)) return 0;
    if (!Wait_DHT_Level(GPIO_PIN_SET, 200)) return 0;
    if (!Wait_DHT_Level(GPIO_PIN_RESET, 200)) return 0;

    for (uint8_t i = 0; i < 40; i++) {
        if (!Wait_DHT_Level(GPIO_PIN_SET, 120)) return 0;
        Delay_us(40);
        data[i / 8] <<= 1;
        if (HAL_GPIO_ReadPin(DHT_PORT, DHT_PIN) == GPIO_PIN_SET)
            data[i / 8] |= 1;
        if (!Wait_DHT_Level(GPIO_PIN_RESET, 120)) return 0;
    }

    uint8_t sum = (uint8_t)(data[0] + data[1] + data[2] + data[3]);
    if (sum != data[4]) return 0;

    *humidity10 = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
    uint16_t raw_temp = (uint16_t)(((uint16_t)data[2] << 8) | data[3]);
    int16_t magnitude = (int16_t)(raw_temp & 0x7FFF);
    *temperature10 = (raw_temp & 0x8000) ? (int16_t)(-magnitude) : magnitude;
    return 1;
}

/* Citire keypad: liniile PA0/PA1/PA6/PA7; coloanele PB3/PB4/PB5/PB6.
   Liniile sunt open-drain, coloanele au rezistente pull-up interne. */
static char Keypad_ScanRaw(void)
{
    for (uint8_t row = 0; row < 4; row++) {
        HAL_GPIO_WritePin(GPIOA, KEYPAD_ROWS, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, row_pins[row], GPIO_PIN_RESET);
        Delay_us(12);

        for (uint8_t col = 0; col < 4; col++) {
            if (HAL_GPIO_ReadPin(GPIOB, col_pins[col]) == GPIO_PIN_RESET) {
                HAL_GPIO_WritePin(GPIOA, KEYPAD_ROWS, GPIO_PIN_SET);
                return keymap[row][col];
            }
        }
    }
    HAL_GPIO_WritePin(GPIOA, KEYPAD_ROWS, GPIO_PIN_SET);
    return 0;
}

/* Eveniment la o apasare stabila (debounce de 30ms); fara repetare la tinere. */
static char Keypad_GetPressed(void)
{
    static char last_raw = 0;
    static char stable = 0;
    static uint32_t last_change_ms = 0;
    char raw = Keypad_ScanRaw();
    uint32_t now = HAL_GetTick();

    if (raw != last_raw) {
        last_raw = raw;
        last_change_ms = now;
    }

    if ((uint32_t)(now - last_change_ms) >= 30 && stable != raw) {
        stable = raw;
        if (stable != 0) return stable;
    }
    return 0;
}

static void ApplyFanControl(void)
{
    /* In absenta datelor valide oprim iesirea de simulare a ventilatorului. */
    if (!sensor_valid) {
        fan_on = 0;
    } else if (last_temp10 >= (int16_t)(temp_on_c * 10U)) {
        fan_on = 1;
    } else if (last_temp10 <= (int16_t)(temp_off_c * 10U)) {
        fan_on = 0;
    }

    HAL_GPIO_WritePin(LED_PORT, LED_PIN,
                      fan_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* Fiecare iesire este comandata independent de celelalte. */
static void UpdateAlarmLEDs(void)
{
    uint16_t active = 0;

    if (sensor_valid) {
        if (last_temp10 >= (int16_t)(temp_on_c * 10U))
            active |= ALARM_TEMP_HI;
        if (last_temp10 <= (int16_t)(temp_min_c * 10U))
            active |= ALARM_TEMP_LO;
        if (last_humidity10 >= (uint16_t)(humidity_max_pct * 10U))
            active |= ALARM_HUM_HI;
        if (last_humidity10 <= (uint16_t)(humidity_min_pct * 10U))
            active |= ALARM_HUM_LO;
    }

    /* Date invalide => alarme stinse, nu mentinem ultima citire. */
    HAL_GPIO_WritePin(ALARM_PORT, ALL_ALARMS, GPIO_PIN_RESET);
    if (active != 0U)
        HAL_GPIO_WritePin(ALARM_PORT, active, GPIO_PIN_SET);
}

static void PrintSettings(void)
{
    char msg[200];
    snprintf(msg, sizeof(msg),
             "\r\nSETARI: T mare=%u C, T mica=%u C | "
             "Ventilator ON=%u C, OFF=%u C | "
             "U mica=%u%%, U mare=%u%%\r\n",
             (unsigned)temp_on_c, (unsigned)temp_min_c,
             (unsigned)temp_on_c, (unsigned)temp_off_c,
             (unsigned)humidity_min_pct, (unsigned)humidity_max_pct);
    UART_Print(msg);
}

static void PrintMenu(void)
{
    UART_Print("\r\n--- MENIU KEYPAD ---\r\n"
               "A = temperatura MARE / pornire ventilator (C)\r\n"
               "B = temperatura OPRIRE ventilator (C)\r\n"
               "0 = temperatura MICA / alerta LED albastru (C)\r\n"
               "C = umiditate aer MINIMA / LED portocaliu (%)\r\n"
               "D = umiditate aer MAXIMA / LED galben (%)\r\n"
               "Selecteaza parametrul, apoi cifre si # pentru salvare.\r\n"
               "* = anuleaza/meniu. Tasteaza 0 doar cand NU editezi.\r\n"
               "Conditii: B < A, T mica < A, C < D. RAM = reset la restart.\r\n");
    PrintSettings();
}

static void PrintReadings(void)
{
    if (!sensor_valid) {
        UART_Print("Eroare citire DHT22 (timeout/checksum).\r\n");
        return;
    }

    char msg[170];
    int magnitude = (last_temp10 < 0) ? -last_temp10 : last_temp10;
    const char *temp_status = "NORMALA";
    const char *humidity_status = "NORMALA";
    if (last_temp10 <= (int16_t)(temp_min_c * 10U))
        temp_status = "PREA MICA";
    else if (last_temp10 >= (int16_t)(temp_on_c * 10U))
        temp_status = "PREA MARE";
    if (last_humidity10 <= humidity_min_pct * 10U)
        humidity_status = "PREA MICA";
    else if (last_humidity10 >= humidity_max_pct * 10U)
        humidity_status = "PREA MARE";

    snprintf(msg, sizeof(msg),
             "Temp: %s%d.%d C (%s) | Umiditate: %u.%u %% (%s) | Ventilator: %s\r\n",
             (last_temp10 < 0) ? "-" : "",
             magnitude / 10, magnitude % 10, temp_status,
             (unsigned)(last_humidity10 / 10),
             (unsigned)(last_humidity10 % 10),
             humidity_status, fan_on ? "PORNIT (LED)" : "OPRIT");
    UART_Print(msg);
}

static void StartEditing(char parameter)
{
    const char *name = "";
    editing = parameter;
    typed_len = 0;
    typed[0] = '\0';

    switch (parameter) {
        case 'A': name = "temperatura PORNIRE ventilator (C)"; break;
        case 'B': name = "temperatura OPRIRE ventilator (C)"; break;
        case 'T': name = "temperatura PREA MICA / LED albastru (C)"; break;
        case 'C': name = "umiditate aer MINIMA (%)"; break;
        case 'D': name = "umiditate aer MAXIMA (%)"; break;
        default: return;
    }

    char msg[120];
    snprintf(msg, sizeof(msg), "\r\nEditare %c - %s. Introdu cifre si apasa #:\r\n",
             parameter, name);
    UART_Print(msg);
}

static uint8_t SaveParameter(uint16_t value)
{
    switch (editing) {
        case 'A':
            if (value > 60 || value <= temp_off_c || value <= temp_min_c) return 0;
            temp_on_c = value;
            break;
        case 'B':
            if (value > 60 || value >= temp_on_c) return 0;
            temp_off_c = value;
            break;
        case 'T':
            if (value > 60 || value >= temp_on_c) return 0;
            temp_min_c = value;
            break;
        case 'C':
            if (value > 100 || value >= humidity_max_pct) return 0;
            humidity_min_pct = value;
            break;
        case 'D':
            if (value > 100 || value <= humidity_min_pct) return 0;
            humidity_max_pct = value;
            break;
        default:
            return 0;
    }
    return 1;
}

static void HandleKey(char key)
{
    if (key == 'A' || key == 'B' || key == 'C' || key == 'D') {
        StartEditing(key);
        return;
    }

    /* 0 selecteaza pragul pentru temperatura mica DOAR din meniu. */
    if (key == '0' && editing == 0) {
        StartEditing('T');
        return;
    }

    if (key == '*') {
        editing = 0;
        typed_len = 0;
        UART_Print("Editare anulata / meniu.\r\n");
        PrintMenu();
        return;
    }

    if (editing == 0) {
        UART_Print("Alege parametrul folosind A, B, C, D sau 0.\r\n");
        return;
    }

    if (key >= '0' && key <= '9') {
        if (typed_len >= 3) {
            UART_Print("Maximum 3 cifre. Apasa # sau * pentru anulare.\r\n");
            return;
        }
        typed[typed_len++] = key;
        typed[typed_len] = '\0';
        UART_Print("Valoare introdusa: ");
        UART_Print(typed);
        UART_Print("\r\n");
        return;
    }

    if (key == '#') {
        if (typed_len == 0) {
            UART_Print("Introdu mai intai o valoare.\r\n");
            return;
        }

        uint16_t value = 0;
        for (uint8_t i = 0; i < typed_len; i++)
            value = (uint16_t)(value * 10U + (uint16_t)(typed[i] - '0'));

        if (!SaveParameter(value)) {
            UART_Print("Valoare invalida. Verifica limitele si ordinea pragurilor.\r\n"
                       "Reintrodu valoarea sau apasa * pentru anulare.\r\n");
            typed_len = 0;
            typed[0] = '\0';
            return;
        }

        editing = 0;
        typed_len = 0;
        UART_Print("PARAMETRU SALVAT IN RAM.\r\n");
        ApplyFanControl();
        UpdateAlarmLEDs();
        PrintSettings();
        PrintReadings();
    }
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_USART2_UART_Init();
    MX_TIM3_Init();

    UART_Print("Sera inteligenta - STM32C031C6 + DHT22 + Keypad 4x4 + 4 alarme LED\r\n");
    PrintMenu();
    HAL_Delay(2000); /* Stabilizare DHT22 */

    uint32_t last_sample_ms = HAL_GetTick() - 2500U;

    while (1) {
        char key = Keypad_GetPressed();
        if (key != 0) HandleKey(key);

        uint32_t now = HAL_GetTick();
        if ((uint32_t)(now - last_sample_ms) >= 2500U) {
            last_sample_ms = now;
            sensor_valid = DHT22_Read(&last_temp10, &last_humidity10);
            ApplyFanControl();
            UpdateAlarmLEDs();
            PrintReadings();
        }
        HAL_Delay(10);
    }
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState = RCC_HSI_ON;
    osc.HSIDiv = RCC_HSI_DIV1;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
    clk.SYSCLKDivider = RCC_SYSCLK_DIV1;
    clk.AHBCLKDivider = RCC_HCLK_DIV1;
    clk.APB1CLKDivider = RCC_APB1_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_1) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* Led integrat pe PA5 */
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
    gpio.Pin = LED_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_PORT, &gpio);

    /* R1-R4: PA0, PA1, PA6, PA7; active LOW, open-drain. */
    HAL_GPIO_WritePin(GPIOA, KEYPAD_ROWS, GPIO_PIN_SET);
    gpio.Pin = KEYPAD_ROWS;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* C1-C4: PB3, PB4, PB5, PB6; intrari cu pull-up. */
    gpio.Pin = KEYPAD_COLS;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* Patru LED-uri externe: PB0, PB1, PB2, PB7 (active HIGH). */
    HAL_GPIO_WritePin(ALARM_PORT, ALL_ALARMS, GPIO_PIN_RESET);
    gpio.Pin = ALL_ALARMS;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(ALARM_PORT, &gpio);

    DHT_SetMode(GPIO_MODE_INPUT);
}

static void MX_USART2_UART_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();

    gpio.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF1_USART2;
    HAL_GPIO_Init(GPIOA, &gpio);

    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    if (HAL_UART_Init(&huart2) != HAL_OK) Error_Handler();
}

static void MX_TIM3_Init(void)
{
    __HAL_RCC_TIM3_CLK_ENABLE();

    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 47; /* HSI 48 MHz => 1 MHz */
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 65535;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim3) != HAL_OK) Error_Handler();
    if (HAL_TIM_Base_Start(&htim3) != HAL_OK) Error_Handler();
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) { }
}
