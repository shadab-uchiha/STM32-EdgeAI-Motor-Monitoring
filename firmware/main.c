#include "main.h"
#include "NanoEdgeAI.h"
#include "platform.h"
#include "motor_math.h"
#include "app_config.h"
#include "vibration_dsp.h"
#include "rpm_capture.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#if NEAI_INPUT_SIGNAL_LENGTH != SAMPLE_COUNT
#error "NanoEdge signal size mismatch"
#endif

#if NEAI_INPUT_AXIS_NUMBER != 3
#error "NanoEdge axis mismatch"
#endif

static int16_t buffer_x[SAMPLE_COUNT];
static int16_t buffer_y[SAMPLE_COUNT];
static int16_t buffer_z[SAMPLE_COUNT];

static float input_signal[SAMPLE_COUNT * 3U];
static uint8_t oled_buffer[1024];

static uint16_t captured_samples;
static uint32_t uart_tx_errors;

static bool ai_ready = false;
static bool oled_ready = false;
static bool oled_bus_ok = false;

static volatile rpm_capture_t tachometer = {.first_capture = true};

static bool session_active;
static bool stop_requested;
static uint32_t session_start;
static uint32_t session_max_ms;

typedef struct {
    uint32_t rpm;
    uint32_t rms100;
    uint32_t rms_g100;
    uint32_t freq100;
    uint32_t pulses;
    uint32_t raw_pulses;
    uint8_t similarity;
    bool rpm_valid;
    bool fft_valid;
    bool ai_valid;
} MotorMetrics;

static MotorMetrics metrics;

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

static void MX_I2C1_Init(void);

static void Motor_Stop(void);
static bool Safety_Check(void);
static bool Wait_Checked(uint32_t ms);

static bool UART_WriteBytes(const uint8_t *buf, uint16_t len, uint32_t timeout_ms)
{
    if (HAL_UART_Transmit(&huart2, (uint8_t *)buf, len, timeout_ms) != HAL_OK) {
        uart_tx_errors++;
        return false;
    }
    return true;
}

static bool UART_Print(const char *text)
{
    size_t len = strlen(text);
    if (len > 0xFFFFU) {
        uart_tx_errors++;
        return false;
    }
    return UART_WriteBytes((const uint8_t *)text, (uint16_t)len, 100U);
}

static void UART_ClearErrors(void)
{
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE)) {
        __HAL_UART_CLEAR_OREFLAG(&huart2);
    }
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_NE)) {
        __HAL_UART_CLEAR_NEFLAG(&huart2);
    }
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_FE)) {
        __HAL_UART_CLEAR_FEFLAG(&huart2);
    }
}

static const uint8_t digits[10][5] = {
    {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}
};

static const uint8_t letters[26][5] = {
    {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36},
    {0x3E,0x41,0x41,0x41,0x22}, {0x7F,0x41,0x41,0x22,0x1C},
    {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x49,0x49,0x7A}, {0x7F,0x08,0x08,0x08,0x7F},
    {0x00,0x41,0x7F,0x41,0x00}, {0x20,0x40,0x41,0x3F,0x01},
    {0x7F,0x08,0x14,0x22,0x41}, {0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F},
    {0x3E,0x41,0x41,0x41,0x3E}, {0x7F,0x09,0x09,0x09,0x06},
    {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7F,0x01,0x01},
    {0x3F,0x40,0x40,0x40,0x3F}, {0x1F,0x20,0x40,0x20,0x1F},
    {0x3F,0x40,0x38,0x40,0x3F}, {0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}
};

static const uint8_t font_space[5]   = {0, 0, 0, 0, 0};
static const uint8_t font_colon[5]   = {0, 0x36, 0x36, 0, 0};
static const uint8_t font_dot[5]     = {0, 0x60, 0x60, 0, 0};
static const uint8_t font_minus[5]   = {0x08, 0x08, 0x08, 0x08, 0x08};
static const uint8_t font_percent[5] = {0x23, 0x13, 0x08, 0x64, 0x62};
static const uint8_t font_slash[5]   = {0x20, 0x10, 0x08, 0x04, 0x02};

static const uint8_t *OLED_Font(char ch)
{
    if (ch >= '0' && ch <= '9') return digits[ch - '0'];
    if (ch >= 'A' && ch <= 'Z') return letters[ch - 'A'];
    if (ch >= 'a' && ch <= 'z') return letters[ch - 'a'];
    if (ch == ':') return font_colon;
    if (ch == '.') return font_dot;
    if (ch == '-') return font_minus;
    if (ch == '%') return font_percent;
    if (ch == '/') return font_slash;
    return font_space;
}

static void OLED_Clear(void)
{
    memset(oled_buffer, 0, sizeof(oled_buffer));
}

static void OLED_Print(uint8_t page, const char *str)
{
    uint8_t column = 0U;
    if (page >= 8U) return;

    while (*str != '\0' && column <= 122U) {
        const uint8_t *font = OLED_Font(*str++);
        size_t base = (size_t)page * 128U;
        for (uint8_t i = 0U; i < 5U; i++) {
            oled_buffer[base + column++] = font[i];
        }
        oled_buffer[base + column++] = 0U;
    }
}

/* Flush full framebuffer page-by-page without mid-frame abort so text never tears. */
static bool OLED_Update(void)
{
    uint8_t data[129];
    if (!oled_ready) return false;

    data[0] = 0x40U;
    for (uint8_t page = 0U; page < 8U; page++) {
        uint8_t position[] = {
            0x00U,
            (uint8_t)(0xB0U | page),
            (uint8_t)(OLED_COL_OFFSET & 0x0FU),
            (uint8_t)(0x10U | (OLED_COL_OFFSET >> 4))
        };

        memcpy(&data[1], &oled_buffer[(size_t)page * 128U], 128U);
        if (HAL_I2C_Master_Transmit(&hi2c1, OLED_ADDR, position, sizeof(position), 30U) != HAL_OK ||
            HAL_I2C_Master_Transmit(&hi2c1, OLED_ADDR, data, sizeof(data), 30U) != HAL_OK) {
            oled_ready = false;
            UART_Print("OLED: COMMUNICATION ERROR\r\n");
            return false;
        }
    }
    return true;
}

static void OLED_Init(void)
{
    uint8_t commands[] = {
        0x00, 0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x02, 0xA1, 0xC8, 0xDA, 0x12, 0x81,
        0x7F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF
    };
    char msg[96];

    oled_ready = false;
    if (!oled_bus_ok) {
        UART_Print("I2C INITIALIZATION FAILED\r\n");
        return;
    }

    HAL_Delay(100U);
    if (HAL_I2C_Master_Transmit(&hi2c1, OLED_ADDR, commands, sizeof(commands), 50U) != HAL_OK) {
        snprintf(msg, sizeof(msg), "OLED INIT FAILED ERROR=0x%08lX\r\n",
                 (unsigned long)HAL_I2C_GetError(&hi2c1));
        UART_Print(msg);
        return;
    }

    oled_ready = true;
    OLED_Clear();
    OLED_Print(0U, "MOTOR EDGE AI");
    OLED_Print(2U, "SYSTEM READY");
    OLED_Print(4U, "SEND L TO LEARN");
    if (OLED_Update()) {
        UART_Print("OLED: READY\r\n");
    }
}

static void OLED_Show(const char *title, const char *status, uint16_t valid, uint16_t target)
{
    char line[32];
    if (!oled_ready) return;

    OLED_Clear();
    OLED_Print(0U, title);

    if (metrics.rpm_valid) {
        snprintf(line, sizeof(line), "RPM: %lu", (unsigned long)metrics.rpm);
    } else {
        snprintf(line, sizeof(line), "RPM: NA");
    }
    OLED_Print(1U, line);

    snprintf(line, sizeof(line), "RMS: %lu.%02lu",
             (unsigned long)(metrics.rms100 / 100U),
             (unsigned long)(metrics.rms100 % 100U));
    OLED_Print(2U, line);

    if (metrics.fft_valid) {
        snprintf(line, sizeof(line), "FFT: %lu.%02lu HZ",
                 (unsigned long)(metrics.freq100 / 100U),
                 (unsigned long)(metrics.freq100 % 100U));
    } else {
        snprintf(line, sizeof(line), "FFT: NA");
    }
    OLED_Print(3U, line);

    if (metrics.ai_valid) {
        snprintf(line, sizeof(line), "AI: %u%%", (unsigned int)metrics.similarity);
    } else {
        snprintf(line, sizeof(line), "AI: NA");
    }
    OLED_Print(4U, line);

    OLED_Print(5U, status);
    snprintf(line, sizeof(line), "WINDOW: %u/%u", (unsigned int)valid, (unsigned int)target);
    OLED_Print(7U, line);

    OLED_Update();
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM2 || htim->Channel != HAL_TIM_ACTIVE_CHANNEL_1) {
        return;
    }

    uint32_t capture = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
    uint32_t now = HAL_GetTick();
    rpm_edge(&tachometer, capture, now);
}

static void RPM_Reset(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    tachometer = (rpm_capture_t){.first_capture = true};
    __set_PRIMASK(primask);
}

static void RPM_Read(void)
{
    uint32_t periods[RPM_HISTORY];
    uint32_t last;
    uint8_t count;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    count = tachometer.rpm_count;
    for (uint8_t i = 0U; i < count; i++) {
        periods[i] = tachometer.rpm_periods[i];
    }
    last = tachometer.last_pulse;
    metrics.pulses = tachometer.pulse_count;
    metrics.raw_pulses = tachometer.raw_pulse_count;
    __set_PRIMASK(primask);

    metrics.rpm = 0U;
    metrics.rpm_valid = false;
    if (count >= 3U && (HAL_GetTick() - last) < RPM_TIMEOUT_MS) {
        metrics.rpm = rpm_from_periods(periods, count, PULSES_PER_REV);
        metrics.rpm_valid = (metrics.rpm != 0U);
    }
}

static void ADXL345_RecoverBus(void)
{
    __HAL_SPI_CLEAR_OVRFLAG(&hspi1);
    if (hspi1.State != HAL_SPI_STATE_READY) {
        (void)HAL_SPI_Abort(&hspi1);
        (void)HAL_SPI_DeInit(&hspi1);
        MX_SPI1_Init();
    }
}

static bool ADXL345_Write(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {(uint8_t)(reg & 0x3FU), value};
    uint8_t rx[2] = {0U, 0U};

    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_RESET);
    HAL_StatusTypeDef result = HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2U, 100U);
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);
    return result == HAL_OK;
}

static bool ADXL345_ReadRegs(uint8_t reg, uint8_t *data, uint8_t length)
{
    uint8_t tx[7] = {0};
    uint8_t rx[7] = {0};

    if (data == NULL || length == 0U || length > 6U) {
        return false;
    }

    tx[0] = (uint8_t)((reg & 0x3FU) | 0x80U);
    if (length > 1U) {
        tx[0] |= 0x40U; /* Multi-byte read bit */
    }

    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_RESET);
    HAL_StatusTypeDef result = HAL_SPI_TransmitReceive(&hspi1, tx, rx, (uint16_t)(length + 1U), 100U);
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);
    if (result != HAL_OK) {
        return false;
    }

    memcpy(data, &rx[1], length);
    return true;
}

static bool ADXL345_ReadReg(uint8_t reg, uint8_t *value)
{
    return ADXL345_ReadRegs(reg, value, 1U);
}

static bool ADXL345_Check(uint8_t reg, uint8_t expected)
{
    uint8_t value = 0U;
    char msg[80];

    if (!ADXL345_ReadReg(reg, &value)) {
        UART_Print("STATUS: SPI READ ERROR\r\n");
        return false;
    }
    if (value != expected) {
        snprintf(msg, sizeof(msg), "REG=0x%02X EXPECT=0x%02X GOT=0x%02X\r\n",
                 (unsigned int)reg, (unsigned int)expected, (unsigned int)value);
        UART_Print(msg);
        return false;
    }
    return true;
}

static bool ADXL345_Init(void)
{
    if (!ADXL345_Check(ADXL_DEVID, ADXL_DEVID_EXPECTED)) return false;
    UART_Print("STATUS: ADXL345 ID=0xE5\r\n");

    if (!ADXL345_Write(ADXL_POWER_CTL, 0x00U)) return false;
    if (!ADXL345_Write(ADXL_FIFO_CTL, 0x00U)) return false;
    if (!ADXL345_Write(ADXL_DATA_FORMAT, ADXL_DATA_FORMAT_CFG)) return false;
    if (!ADXL345_Write(ADXL_BW_RATE, ADXL_BW_RATE_CFG)) return false;

    if (!ADXL345_Check(ADXL_DATA_FORMAT, ADXL_DATA_FORMAT_CFG)) return false;
    if (!ADXL345_Check(ADXL_BW_RATE, ADXL_BW_RATE_CFG)) return false;
    if (!ADXL345_Check(ADXL_POWER_CTL, 0x00U)) return false;

    UART_Print("STATUS: ADXL345 SPI READY\r\n");
    return true;
}

static bool ADXL345_ReadXYZ(int16_t *x, int16_t *y, int16_t *z)
{
    uint8_t d[6];
    if (!ADXL345_ReadRegs(ADXL_DATAX0, d, 6U)) {
        return false;
    }

    /* ADXL345 requires 5 us for a FIFO pop. TIM2 is already running at 1 MHz. */
    uint32_t end_read = TIM2->CNT;
    while ((uint32_t)(TIM2->CNT - end_read) < 5U) {}
    *x = (int16_t)(((uint16_t)d[1] << 8) | d[0]);
    *y = (int16_t)(((uint16_t)d[3] << 8) | d[2]);
    *z = (int16_t)(((uint16_t)d[5] << 8) | d[4]);

    /* Values outside the configured FULL_RES bit range indicate SPI bit corruption. */
    if (*x < ADXL_MIN_COUNT || *x > ADXL_MAX_COUNT ||
        *y < ADXL_MIN_COUNT || *y > ADXL_MAX_COUNT ||
        *z < ADXL_MIN_COUNT || *z > ADXL_MAX_COUNT) {
        UART_Print("STATUS: INVALID XYZ SAMPLE\r\n");
        return false;
    }
    return true;
}

static bool ADXL345_Capture(uint32_t *elapsed_ms)
{
    uint8_t status = 0U;
    char msg[96];

    captured_samples = 0U;
    *elapsed_ms = NOMINAL_CAPTURE_MS;

    if (!ADXL345_Check(ADXL_DEVID, ADXL_DEVID_EXPECTED)) return false;
    if (!ADXL345_Check(ADXL_DATA_FORMAT, ADXL_DATA_FORMAT_CFG)) return false;
    if (!ADXL345_Check(ADXL_BW_RATE, ADXL_BW_RATE_CFG)) return false;
    if (!ADXL345_Write(ADXL_POWER_CTL, 0x00U)) return false;
    if (!ADXL345_Write(ADXL_FIFO_CTL, 0x00U)) return false;
    if (!ADXL345_Write(ADXL_FIFO_CTL, ADXL_FIFO_CTL_CFG)) return false;
    if (!ADXL345_Check(ADXL_FIFO_CTL, ADXL_FIFO_CTL_CFG)) return false;
    if (!ADXL345_Write(ADXL_POWER_CTL, 0x08U)) return false;
    if (!ADXL345_Check(ADXL_POWER_CTL, 0x08U)) return false;

    uint32_t start = HAL_GetTick();
    while (captured_samples < SAMPLE_COUNT) {
        if (Safety_Check()) return false;
        if ((HAL_GetTick() - start) >= CAPTURE_TIMEOUT_MS) {
            UART_Print("STATUS: CAPTURE TIMEOUT\r\n");
            return false;
        }

        if (!ADXL345_ReadReg(ADXL_FIFO_STATUS, &status)) {
            UART_Print("STATUS: FIFO READ FAILED\r\n");
            return false;
        }

        uint8_t entries = (uint8_t)(status & 0x3FU);
        /* 32 entries saturates the hardware FIFO and cannot guarantee no sample drop. */
        if (entries >= ADXL_FIFO_MAX_ENTRIES) {
            UART_Print("STATUS: FIFO FULL OR OVERRUN\r\n");
            return false;
        }
        if (entries == 0U) {
            HAL_Delay(1U);
            continue;
        }

        while (entries > 0U && captured_samples < SAMPLE_COUNT) {
            if (Safety_Check()) return false;
            if (!ADXL345_ReadXYZ(&buffer_x[captured_samples],
                                 &buffer_y[captured_samples],
                                 &buffer_z[captured_samples])) {
                snprintf(msg, sizeof(msg), "STATUS: SPI XYZ FAILED N=%u\r\n",
                         (unsigned int)captured_samples);
                UART_Print(msg);
                return false;
            }
            if (buffer_x[captured_samples] <= ADXL_MIN_COUNT ||
                buffer_x[captured_samples] >= ADXL_MAX_COUNT ||
                buffer_y[captured_samples] <= ADXL_MIN_COUNT ||
                buffer_y[captured_samples] >= ADXL_MAX_COUNT ||
                buffer_z[captured_samples] <= ADXL_MIN_COUNT ||
                buffer_z[captured_samples] >= ADXL_MAX_COUNT) {
                UART_Print("STATUS: POSSIBLE SENSOR CLIPPING\r\n");
                return false;
            }
            captured_samples++;
            entries--;
        }
    }

    uint32_t elapsed = HAL_GetTick() - start;

    if (!ADXL345_Check(ADXL_DEVID, ADXL_DEVID_EXPECTED)) return false;
    if (!ADXL345_Check(ADXL_DATA_FORMAT, ADXL_DATA_FORMAT_CFG)) return false;
    if (!ADXL345_Check(ADXL_BW_RATE, ADXL_BW_RATE_CFG)) return false;
    if (!ADXL345_Check(ADXL_POWER_CTL, 0x08U)) return false;
    if (!ADXL345_Check(ADXL_FIFO_CTL, ADXL_FIFO_CTL_CFG)) return false;

    if (elapsed < MIN_CAPTURE_MS || elapsed > MAX_CAPTURE_MS) {
        snprintf(msg, sizeof(msg), "STATUS: INVALID SAMPLE TIME=%lu MS\r\n",
                 (unsigned long)elapsed);
        UART_Print(msg);
        return false;
    }

    *elapsed_ms = elapsed;
    float odr = motor_effective_sample_rate(SAMPLE_COUNT, elapsed, (float)SAMPLE_RATE_NOMINAL_HZ);
    uint32_t odr10 = (uint32_t)(odr * 10.0f + 0.5f);
    snprintf(msg, sizeof(msg), "STATUS: CAPTURE OK SAMPLES=%u TIME=%lu MS ODR=%lu.%lu HZ\r\n",
             (unsigned int)SAMPLE_COUNT, (unsigned long)elapsed,
             (unsigned long)(odr10 / 10U), (unsigned long)(odr10 % 10U));
    UART_Print(msg);
    return true;
}

static bool Capture_Window(uint32_t *elapsed_ms)
{
    bool result = ADXL345_Capture(elapsed_ms);
    bool cleanup = ADXL345_Write(ADXL_POWER_CTL, 0x00U);
    if (cleanup) {
        cleanup = ADXL345_Write(ADXL_FIFO_CTL, 0x00U);
    }
    return result && cleanup && (captured_samples == SAMPLE_COUNT);
}

static void Motor_SetSpeed(uint32_t duty)
{
    if (duty > 100U) duty = 100U;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (PWM_COUNTS * duty) / 100U);
}

static void Motor_Stop(void)
{
    Motor_SetSpeed(0U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_RESET);
}

static bool Motor_Run(void)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);

    for (uint32_t duty = 30U; duty < PWM_DUTY; duty += 2U) {
        Motor_SetSpeed(duty);
        if (!Wait_Checked(15U)) return false;
    }

    Motor_SetSpeed(PWM_DUTY);
    return !Safety_Check();
}

static float Calculate_RMS(void)
{
    return motor_ac_rms_3axis(buffer_x, buffer_y, buffer_z, SAMPLE_COUNT);
}

static void Fill_AI_Buffer(void)
{
#if AI_DETREND_DC
    float mx = 0.0f, my = 0.0f, mz = 0.0f;
    for (uint16_t i = 0U; i < SAMPLE_COUNT; i++) {
        mx += (float)buffer_x[i];
        my += (float)buffer_y[i];
        mz += (float)buffer_z[i];
    }
    float inv_n = 1.0f / (float)SAMPLE_COUNT;
    mx *= inv_n;
    my *= inv_n;
    mz *= inv_n;
    for (uint16_t i = 0U; i < SAMPLE_COUNT; i++) {
        input_signal[3U * i]      = (float)buffer_x[i] - mx;
        input_signal[3U * i + 1U] = (float)buffer_y[i] - my;
        input_signal[3U * i + 2U] = (float)buffer_z[i] - mz;
    }
#else
    for (uint16_t i = 0U; i < SAMPLE_COUNT; i++) {
        input_signal[3U * i]      = (float)buffer_x[i];
        input_signal[3U * i + 1U] = (float)buffer_y[i];
        input_signal[3U * i + 2U] = (float)buffer_z[i];
    }
#endif
}

/* Stream CSV directly sample-by-sample instead of reserving a 5.4 KB static buffer. */
static bool NanoEdge_SendBuffer(void)
{
    char chunk[32];
    if (captured_samples != SAMPLE_COUNT) {
        return false;
    }

    for (uint16_t i = 0U; i < SAMPLE_COUNT; i++) {
        if (Safety_Check()) return false;
        int n = snprintf(chunk, sizeof(chunk), "%s%d,%d,%d",
                         (i > 0U) ? "," : "",
                         (int)buffer_x[i], (int)buffer_y[i], (int)buffer_z[i]);
        if (n < 0 || (size_t)n >= sizeof(chunk)) {
            return false;
        }
        if (!UART_WriteBytes((const uint8_t *)chunk, (uint16_t)n, 100U)) {
            return false;
        }
    }
    return UART_WriteBytes((const uint8_t *)"\r\n", 2U, 100U);
}

/* NOTE on Flash persistence: NanoEdgeAI.h exposes
 * neai_anomalydetection_get_knowledge() / set_knowledge(). To persist the
 * learned model across resets, store {magic, version, neai_id_hash, size,
 * crc32, knowledge_bytes} in a reserved STM32L4 Flash page (2 KB erase size)
 * after learning completes, and restore after init() on boot. */

static void Print_Metrics(const char *status)
{
    char msg[192];
    char rpm_text[16];
    char freq_text[24];
    char ai_text[16];

    if (metrics.rpm_valid) {
        snprintf(rpm_text, sizeof(rpm_text), "%lu", (unsigned long)metrics.rpm);
    } else {
        strcpy(rpm_text, "NA");
    }

    if (metrics.fft_valid) {
        snprintf(freq_text, sizeof(freq_text), "%lu.%02lu",
                 (unsigned long)(metrics.freq100 / 100U),
                 (unsigned long)(metrics.freq100 % 100U));
    } else {
        strcpy(freq_text, "NA");
    }

    if (metrics.ai_valid) {
        snprintf(ai_text, sizeof(ai_text), "%u%%", (unsigned int)metrics.similarity);
    } else {
        strcpy(ai_text, "NA");
    }

    snprintf(msg, sizeof(msg),
             "RPM:%s | RMS:%lu.%02lu (%lu.%02luG) | FFT:%s HZ | AI:%s | %s | PULSES:%lu | RAWP:%lu\r\n",
             rpm_text,
             (unsigned long)(metrics.rms100 / 100U), (unsigned long)(metrics.rms100 % 100U),
             (unsigned long)(metrics.rms_g100 / 100U), (unsigned long)(metrics.rms_g100 % 100U),
             freq_text, ai_text, status,
             (unsigned long)metrics.pulses, (unsigned long)metrics.raw_pulses);
    UART_Print(msg);
}

static bool Safety_Check(void)
{
    if (!session_active) return false;

    uint32_t now = HAL_GetTick();
    if ((now - session_start) >= session_max_ms) {
        stop_requested = true;
    }

    if (!stop_requested) {
        UART_ClearErrors();
        if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
            uint8_t command = 0U;
            if (HAL_UART_Receive(&huart2, &command, 1U, 0U) == HAL_OK) {
                if (command == 'Q' || command == 'q') {
                    stop_requested = true;
                }
            }
        }
    }

    if (stop_requested) {
        Motor_Stop();
    }
    return stop_requested;
}

static bool Wait_Checked(uint32_t ms)
{
    uint32_t start = HAL_GetTick();
    while ((HAL_GetTick() - start) < ms) {
        if (Safety_Check()) return false;
        HAL_Delay(1U);
    }
    return !Safety_Check();
}

static void OLED_Test(void)
{
    Motor_Stop();
    OLED_Init();
    if (!oled_ready) {
        UART_Print("OLED TEST: FAILED\r\n");
        return;
    }

    memset(oled_buffer, 0xFF, sizeof(oled_buffer));
    if (!OLED_Update()) return;

    UART_Print("OLED TEST: SCREEN SHOULD BE FULLY LIT\r\n");
    HAL_Delay(2000U);

    OLED_Clear();
    OLED_Print(0U, "MOTOR EDGE AI");
    OLED_Print(3U, "OLED TEST OK");
    if (OLED_Update()) {
        UART_Print("OLED TEST: DONE\r\n");
    }
}

static void Sensor_Test(void)
{
    int16_t x, y, z;
    char msg[80];

    Motor_Stop();
    if (!ADXL345_Init()) {
        UART_Print("ERROR\r\n");
        return;
    }
    if (!ADXL345_Write(ADXL_POWER_CTL, 0x08U)) return;
    HAL_Delay(30U);

    for (uint8_t i = 0U; i < 10U; i++) {
        if (!ADXL345_ReadXYZ(&x, &y, &z)) break;
        snprintf(msg, sizeof(msg), "X:%d Y:%d Z:%d\r\n", (int)x, (int)y, (int)z);
        UART_Print(msg);
        HAL_Delay(200U);
    }
    (void)ADXL345_Write(ADXL_POWER_CTL, 0x00U);
}

static void RPM_Sensor_Test(void)
{
    char msg[96];

    Motor_Stop();
    RPM_Reset();
    session_start = HAL_GetTick();
    session_max_ms = 12000U;
    stop_requested = false;
    session_active = true;

    UART_Print("RPM SENSOR TEST: 10 SECONDS (SEND Q TO STOP)\r\n");
    for (uint8_t i = 0U; i < 10U; i++) {
        if (!Wait_Checked(1000U)) break;
        RPM_Read();
        if (metrics.rpm_valid) {
            snprintf(msg, sizeof(msg), "RPM:%lu | PULSES:%lu | RAWP:%lu\r\n",
                     (unsigned long)metrics.rpm,
                     (unsigned long)metrics.pulses,
                     (unsigned long)metrics.raw_pulses);
        } else {
            snprintf(msg, sizeof(msg), "RPM:NA | PULSES:%lu | RAWP:%lu\r\n",
                     (unsigned long)metrics.pulses,
                     (unsigned long)metrics.raw_pulses);
        }
        UART_Print(msg);
    }
    session_active = false;
    if (stop_requested) {
        UART_Print("RPM SENSOR TEST: STOPPED\r\n");
    }
}

static void Run_Session(char mode)
{
    uint16_t valid = 0U;
    uint16_t attempts = 0U;
    uint16_t errors = 0U;
    uint16_t target;
    uint8_t quiet_windows = 0U;
    bool learning_done = false;
    enum neai_state state;
    char msg[120];
    const char *result = "NO VALID DATA";

    Motor_Stop();
    session_active = false;
    stop_requested = false;
    memset(&metrics, 0, sizeof(metrics));

    bool csv_mode = (mode == 'B' || mode == 'C' || mode == 'A');
    bool motor_on = (mode != 'S' && mode != 'A');

    switch (mode) {
    case 'L':
        ai_ready = false;
        state = neai_anomalydetection_init(false);
        if (state != NEAI_OK) {
            UART_Print("AI: INIT FAILED\r\n");
            return;
        }
        target = LEARNING_ITERATIONS;
        UART_Print("AI: LEARNING START\r\n");
        break;
    case 'B':
    case 'M':
        if (mode == 'M' && !ai_ready) {
            UART_Print("AI: SEND L FIRST\r\n");
            return;
        }
        target = 20U;
        UART_Print(mode == 'B' ? "STATUS: BATCH START\r\n" : "AI: MONITORING START\r\n");
        break;
    case 'C':
    case 'A':
        target = 1U;
        break;
    case 'R':
    case 'S':
        if (!ai_ready) {
            UART_Print("AI: SEND L FIRST\r\n");
            return;
        }
        target = 5U;
        UART_Print("AI: DETECTION START\r\n");
        break;
    default:
        UART_Print("CMD: UNKNOWN MODE\r\n");
        return;
    }

    if (!ADXL345_Init()) {
        UART_Print("STATUS: SENSOR INIT FAILED\r\n");
        if (mode == 'B') UART_Print("BATCH END\r\n");
        return;
    }

    if (!oled_ready) OLED_Init();
    OLED_Clear();
    OLED_Print(0U, "MOTOR EDGE AI");
    OLED_Print(3U, "STABILIZING");
    OLED_Update();

    RPM_Reset();
    session_start = HAL_GetTick();
    session_max_ms = SETTLE_TIME_MS + 8000U + (uint32_t)target * 3500U;
    session_active = true;

    if (motor_on) {
        UART_Print("STATUS: MOTOR ON\r\n");
        if (!Motor_Run()) stop_requested = true;
    } else {
        UART_Print("STATUS: MOTOR OFF\r\n");
    }

    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
    if (!stop_requested && !Wait_Checked(SETTLE_TIME_MS)) {
        stop_requested = true;
    }

    UART_Print("STATUS: CAPTURE START\r\n");
    while (valid < target && attempts < MAX_ATTEMPTS && errors < MAX_ERRORS) {
        uint32_t capture_ms = NOMINAL_CAPTURE_MS;
        if (Safety_Check()) break;

        attempts++;
        snprintf(msg, sizeof(msg), "STATUS: CAPTURE %u/%u ATTEMPT=%u\r\n",
                 (unsigned int)(valid + 1U), (unsigned int)target, (unsigned int)attempts);
        UART_Print(msg);

        if (!Capture_Window(&capture_ms)) {
            if (Safety_Check()) break;
            errors++;
            UART_Print("STATUS: INVALID WINDOW DISCARDED\r\n");
            if (errors >= MAX_ERRORS) break;
            if (!Wait_Checked(200U)) break;

            ADXL345_RecoverBus();
            if (!ADXL345_Init()) {
                UART_Print("STATUS: SENSOR RECOVERY FAILED\r\n");
                break;
            }
            continue;
        }

        errors = 0U;
        if (Safety_Check()) break;

        if (csv_mode) {
            if (mode == 'C' || mode == 'A') Motor_Stop();
            if (!NanoEdge_SendBuffer()) break;
            valid++;
            snprintf(msg, sizeof(msg), "STATUS: SAVED %u/%u\r\n",
                     (unsigned int)valid, (unsigned int)target);
            UART_Print(msg);
            if (!Wait_Checked(100U)) break;
            continue;
        }

        RPM_Read();

        float rms = Calculate_RMS();
        metrics.rms100 = (uint32_t)(rms * 100.0f + 0.5f);
        metrics.rms_g100 = (uint32_t)(motor_counts_to_g(rms) * 100.0f + 0.5f);
        metrics.fft_valid = (rms >= MIN_FFT_RMS);

        if (metrics.fft_valid) {
#if USE_MEASURED_SAMPLE_RATE
            float sample_rate_hz = motor_effective_sample_rate(
                SAMPLE_COUNT, capture_ms, (float)SAMPLE_RATE_NOMINAL_HZ);
#else
            float sample_rate_hz = (float)SAMPLE_RATE_NOMINAL_HZ;
#endif
            float frequency = vibration_peak(buffer_x, buffer_y, buffer_z, sample_rate_hz);
            metrics.freq100 = (uint32_t)(frequency * 100.0f + 0.5f);
        } else {
            metrics.freq100 = 0U;
        }

        Fill_AI_Buffer();

        if (mode == 'L') {
            if (!metrics.rpm_valid || rms < MIN_LEARNING_RMS) {
                quiet_windows++;
                UART_Print("AI: CHECK MOTOR RPM AND VIBRATION\r\n");
                OLED_Show("AI LEARNING", "CHECK MOTOR", valid, target);
                if (quiet_windows >= 3U) break;
                if (!Wait_Checked(100U)) break;
                continue;
            }

            quiet_windows = 0U;
            state = neai_anomalydetection_learn(input_signal);
            if (state != NEAI_LEARNING_IN_PROGRESS && state != NEAI_LEARNING_DONE) {
                snprintf(msg, sizeof(msg), "AI: LEARN ERROR=%d\r\n", (int)state);
                UART_Print(msg);
                break;
            }
            if (state == NEAI_LEARNING_DONE) learning_done = true;

            valid++;
            metrics.ai_valid = false;
            result = "LEARNING";
            snprintf(msg, sizeof(msg), "AI: LEARNING %u/%u\r\n",
                     (unsigned int)valid, (unsigned int)target);
            UART_Print(msg);
            Print_Metrics(result);
            OLED_Show("AI LEARNING", result, valid, target);
        } else {
            uint8_t similarity = 0U;
            state = neai_anomalydetection_detect(input_signal, &similarity);
            if (state != NEAI_OK || similarity > 100U) {
                snprintf(msg, sizeof(msg), "AI: DETECT ERROR=%d\r\n", (int)state);
                UART_Print(msg);
                metrics.ai_valid = false;
                break;
            }

            valid++;
            metrics.similarity = similarity;
            metrics.ai_valid = true;
            result = (similarity >= SIMILARITY_LIMIT) ? "NORMAL" : "ANOMALY";
            Print_Metrics(result);
            OLED_Show("MOTOR CONDITION", result, valid, target);
        }

        if (!Wait_Checked(100U)) break;
    }

    Motor_Stop();
    session_active = false;
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);

    if (stop_requested) {
        UART_Print("STATUS: SESSION STOPPED OR TIME LIMIT\r\n");
    }
    UART_Print("STATUS: MOTOR STOPPED\r\n");

    if (mode == 'L') {
        ai_ready = (valid == target) && learning_done;
        if (ai_ready) {
            UART_Print("AI: LEARNING COMPLETE\r\n");
            OLED_Show("LEARNING COMPLETE", "SEND R OR S", valid, target);
        } else {
            UART_Print("AI: LEARNING INCOMPLETE\r\n");
            OLED_Show("LEARNING FAILED", "CHECK SENSOR", valid, target);
        }
    } else {
        snprintf(msg, sizeof(msg), "STATUS: TOTAL VALID=%u ATTEMPTS=%u\r\n",
                 (unsigned int)valid, (unsigned int)attempts);
        UART_Print(msg);
        if (mode == 'B') {
            UART_Print("BATCH END\r\n");
        } else if (!csv_mode) {
            snprintf(msg, sizeof(msg), "AI: DETECTION FINISHED %u/%u\r\n",
                     (unsigned int)valid, (unsigned int)target);
            UART_Print(msg);
            OLED_Show("LAST WINDOW", (valid > 0U) ? result : "NO VALID DATA", valid, target);
        }
    }
}

int main(void)
{
    uint8_t command = 0U;

    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_USART2_UART_Init();
    MX_SPI1_Init();
    MX_TIM1_Init();
    MX_TIM2_Init();
    MX_I2C1_Init();

    Motor_Stop();
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
    if (HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_1) != HAL_OK) Error_Handler();

    if (!vibration_init()) Error_Handler();
    OLED_Init();

    UART_Print("\r\nMOTOR CONDITION MONITORING\r\n");
    UART_Print("CMSIS DSP + NANOEDGE AI\r\n");
    UART_Print("SYSTEM READY\r\n");
    UART_Print("L=LEARN R=RUN S=STOPPED M=MONITOR Q=STOP\r\n");
    UART_Print("T=SENSOR O=OLED P=RPM B=BATCH C=RUN_CSV A=STAT_CSV\r\n");

    while (1) {
        if (HAL_UART_Receive(&huart2, &command, 1U, 100U) != HAL_OK) {
            UART_ClearErrors();
            continue;
        }

        switch (command) {
        case 'L':
        case 'R':
        case 'S':
        case 'M':
        case 'A':
        case 'B':
        case 'C':
            Run_Session((char)command);
            break;
        case 'T':
            Sensor_Test();
            break;
        case 'O':
            OLED_Test();
            break;
        case 'P':
            RPM_Sensor_Test();
            break;
        default:
            break;
        }
    }
}

static void MX_I2C1_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    RCC_PeriphCLKInitTypeDef clock = {0};

    oled_bus_ok = false;
    clock.PeriphClockSelection = RCC_PERIPHCLK_I2C1;
    clock.I2c1ClockSelection = RCC_I2C1CLKSOURCE_PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&clock) != HAL_OK) {
        UART_Print("I2C CLOCK FAILED\r\n");
        return;
    }

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();
    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();

    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_AF_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &gpio);

    hi2c1.Instance = I2C1;
    hi2c1.Init.Timing = 0x00F12981U; /* CubeMX-generated timing at 80 MHz PCLK1 (100 kHz Standard Mode) */
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
        UART_Print("I2C INIT FAILED\r\n");
        return;
    }
    if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK) return;
    if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK) return;

    oled_bus_ok = true;
    UART_Print("I2C1 INITIALIZED\r\n");
}
