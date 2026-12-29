#include "main.h"
#include "NanoEdgeAI.h"
#include "arm_math.h"
#include "motor_math.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* ================= CONFIGURATION ================= */

#define SAMPLE_COUNT             256U
#define SAMPLE_RATE_NOMINAL_HZ   200U

/* Set to 1 to scale FFT bins using measured capture duration (~204 Hz on the
 * bench ADXL345 vs 200 Hz nominal), correcting the ~2% frequency offset. */
#define USE_MEASURED_SAMPLE_RATE 1

/* Keep 0 for the existing Library 67 model (trained with Detrend = No).
 * Switch to 1 ONLY after re-collecting data and retraining in NanoEdge AI
 * Studio so gravity/mounting tilt no longer shifts the AI input vector. */
#define AI_DETREND_DC            0

/* ADXL345 FULL_RES (3.9 mg/LSB) range select:
 *   0 = +/-2g  (-512..511),   1 = +/-4g  (-1024..1023) [matches Library 67]
 *   2 = +/-8g  (-2048..2047), 3 = +/-16g (-4096..4095)
 * Raising range prevents clipping on higher vibration / fault shocks, but
 * re-collect and retrain if previous captures clipped. */
#define ADXL_RANGE_SEL           1U
#if ADXL_RANGE_SEL > 3U
#error "ADXL_RANGE_SEL must be 0..3"
#endif

/* ADXL345 BW_RATE:
 *   0x0B = 200 Hz ODR (100 Hz BW) [matches Library 67]
 *   0x0C = 400 Hz, 0x0D = 800 Hz, 0x0E = 1600 Hz, 0x0F = 3200 Hz
 * If raising ODR >= 800 Hz, raise SPI1 clock (prescaler /32 or /16) and
 * retrain the NanoEdge AI library. */
#define ADXL_BW_RATE_CFG         0x0BU

#define ADXL_FULL_RES_BIT        0x08U
#define ADXL_DATA_FORMAT_CFG     ((uint8_t)(ADXL_FULL_RES_BIT | ADXL_RANGE_SEL))
#define ADXL_HALF_SCALE          ((int32_t)(512U << ADXL_RANGE_SEL))
#define ADXL_MIN_COUNT           ((int16_t)(-ADXL_HALF_SCALE))
#define ADXL_MAX_COUNT           ((int16_t)(ADXL_HALF_SCALE - 1))

/* Stream mode (0x80) with watermark=16 (INT pin not wired; polled via FIFO_STATUS). */
#define ADXL_FIFO_MODE_STREAM    0x80U
#define ADXL_FIFO_WATERMARK      16U
#define ADXL_FIFO_CTL_CFG        ((uint8_t)(ADXL_FIFO_MODE_STREAM | ADXL_FIFO_WATERMARK))
#define ADXL_FIFO_MAX_ENTRIES    32U

/* Capture timing bounds derived from nominal ODR with margin for ADXL345's
 * +/-10% internal RC oscillator tolerance plus tick quantization. */
#define NOMINAL_CAPTURE_MS       ((SAMPLE_COUNT * 1000U) / SAMPLE_RATE_NOMINAL_HZ)
#define MIN_CAPTURE_MS           ((NOMINAL_CAPTURE_MS * 88U) / 100U)
#define MAX_CAPTURE_MS           ((NOMINAL_CAPTURE_MS * 115U) / 100U)
#define CAPTURE_TIMEOUT_MS       (MAX_CAPTURE_MS + 800U)

#define PWM_DUTY                 100U
#define PWM_COUNTS               4000U   /* 80 MHz / 20 / 4000 = 1 kHz PWM */

#define LEARNING_ITERATIONS      20U
#define SIMILARITY_LIMIT         70U
#define MIN_LEARNING_RMS         100.0f  /* Raw counts (~0.39 g) */
#define MIN_FFT_RMS              5.0f    /* Raw counts (~0.02 g) */

#define SETTLE_TIME_MS           5000U
#define MAX_ATTEMPTS             35U
#define MAX_ERRORS               5U

#define PULSES_PER_REV           1U
#define RPM_TIMEOUT_MS           2000U
/* Reject edges faster than 3500 us (~17,143 RPM) to suppress optical bounce/glitches
 * such as the 2389 us (25,115 RPM) spike seen on the ~6,000 RPM bench motor. */
#define MIN_PULSE_PERIOD_US      3500U

#define OLED_ADDR                (0x3C << 1)
#define OLED_COL_OFFSET          0U      /* 0 = SSD1306 (0.96"), 2 = SH1106 (1.3") */

#define CS_PORT                  GPIOA
#define CS_PIN                   GPIO_PIN_11
#define LED_PORT                 GPIOB
#define LED_PIN                  GPIO_PIN_3

#define ADXL_DEVID               0x00U
#define ADXL_BW_RATE             0x2CU
#define ADXL_POWER_CTL           0x2DU
#define ADXL_DATA_FORMAT         0x31U
#define ADXL_DATAX0              0x32U
#define ADXL_FIFO_CTL            0x38U
#define ADXL_FIFO_STATUS         0x39U
#define ADXL_DEVID_EXPECTED      0xE5U

#if NEAI_INPUT_SIGNAL_LENGTH != SAMPLE_COUNT
#error "NanoEdge signal size mismatch"
#endif

#if NEAI_INPUT_AXIS_NUMBER != 3
#error "NanoEdge axis mismatch"
#endif

/* ================= HAL HANDLES & STATE ================= */

SPI_HandleTypeDef hspi1;
UART_HandleTypeDef huart2;
I2C_HandleTypeDef hi2c1;
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

static int16_t buffer_x[SAMPLE_COUNT];
static int16_t buffer_y[SAMPLE_COUNT];
static int16_t buffer_z[SAMPLE_COUNT];

static float input_signal[SAMPLE_COUNT * 3U];
static float fft_input[SAMPLE_COUNT];
static float fft_output[SAMPLE_COUNT];
static float fft_power[SAMPLE_COUNT / 2U + 1U];

/* Periodic 256-point Hann window stored in Flash (.rodata) to save 1 KB SRAM.
 * Generated as 0.5 * (1 - cos(2 * pi * i / 256)). */
static const float hann_window[SAMPLE_COUNT] = {
    0.0000000f, 0.0001506f, 0.0006023f, 0.0013548f, 0.0024076f, 0.0037602f, 0.0054117f, 0.0073612f,
    0.0096074f, 0.0121489f, 0.0149844f, 0.0181120f, 0.0215298f, 0.0252359f, 0.0292280f, 0.0335036f,
    0.0380602f, 0.0428951f, 0.0480054f, 0.0533878f, 0.0590394f, 0.0649565f, 0.0711357f, 0.0775732f,
    0.0842652f, 0.0912076f, 0.0983962f, 0.1058268f, 0.1134948f, 0.1213956f, 0.1295244f, 0.1378765f,
    0.1464466f, 0.1552297f, 0.1642205f, 0.1734136f, 0.1828034f, 0.1923842f, 0.2021503f, 0.2120959f,
    0.2222149f, 0.2325012f, 0.2429486f, 0.2535509f, 0.2643016f, 0.2751943f, 0.2862225f, 0.2973793f,
    0.3086583f, 0.3200525f, 0.3315551f, 0.3431591f, 0.3548577f, 0.3666436f, 0.3785099f, 0.3904494f,
    0.4024548f, 0.4145191f, 0.4266348f, 0.4387947f, 0.4509914f, 0.4632177f, 0.4754662f, 0.4877294f,
    0.5000000f, 0.5122706f, 0.5245338f, 0.5367823f, 0.5490086f, 0.5612053f, 0.5733652f, 0.5854809f,
    0.5975452f, 0.6095506f, 0.6214901f, 0.6333564f, 0.6451423f, 0.6568409f, 0.6684449f, 0.6799475f,
    0.6913417f, 0.7026207f, 0.7137775f, 0.7248057f, 0.7356984f, 0.7464491f, 0.7570514f, 0.7674988f,
    0.7777851f, 0.7879041f, 0.7978497f, 0.8076158f, 0.8171966f, 0.8265864f, 0.8357795f, 0.8447703f,
    0.8535534f, 0.8621235f, 0.8704756f, 0.8786044f, 0.8865052f, 0.8941732f, 0.9016038f, 0.9087924f,
    0.9157348f, 0.9224268f, 0.9288643f, 0.9350435f, 0.9409606f, 0.9466122f, 0.9519946f, 0.9571049f,
    0.9619398f, 0.9664964f, 0.9707720f, 0.9747641f, 0.9784702f, 0.9818880f, 0.9850156f, 0.9878511f,
    0.9903926f, 0.9926388f, 0.9945883f, 0.9962398f, 0.9975924f, 0.9986452f, 0.9993977f, 0.9998494f,
    1.0000000f, 0.9998494f, 0.9993977f, 0.9986452f, 0.9975924f, 0.9962398f, 0.9945883f, 0.9926388f,
    0.9903926f, 0.9878511f, 0.9850156f, 0.9818880f, 0.9784702f, 0.9747641f, 0.9707720f, 0.9664964f,
    0.9619398f, 0.9571049f, 0.9519946f, 0.9466122f, 0.9409606f, 0.9350435f, 0.9288643f, 0.9224268f,
    0.9157348f, 0.9087924f, 0.9016038f, 0.8941732f, 0.8865052f, 0.8786044f, 0.8704756f, 0.8621235f,
    0.8535534f, 0.8447703f, 0.8357795f, 0.8265864f, 0.8171966f, 0.8076158f, 0.7978497f, 0.7879041f,
    0.7777851f, 0.7674988f, 0.7570514f, 0.7464491f, 0.7356984f, 0.7248057f, 0.7137775f, 0.7026207f,
    0.6913417f, 0.6799475f, 0.6684449f, 0.6568409f, 0.6451423f, 0.6333564f, 0.6214901f, 0.6095506f,
    0.5975452f, 0.5854809f, 0.5733652f, 0.5612053f, 0.5490086f, 0.5367823f, 0.5245338f, 0.5122706f,
    0.5000000f, 0.4877294f, 0.4754662f, 0.4632177f, 0.4509914f, 0.4387947f, 0.4266348f, 0.4145191f,
    0.4024548f, 0.3904494f, 0.3785099f, 0.3666436f, 0.3548577f, 0.3431591f, 0.3315551f, 0.3200525f,
    0.3086583f, 0.2973793f, 0.2862225f, 0.2751943f, 0.2643016f, 0.2535509f, 0.2429486f, 0.2325012f,
    0.2222149f, 0.2120959f, 0.2021503f, 0.1923842f, 0.1828034f, 0.1734136f, 0.1642205f, 0.1552297f,
    0.1464466f, 0.1378765f, 0.1295244f, 0.1213956f, 0.1134948f, 0.1058268f, 0.0983962f, 0.0912076f,
    0.0842652f, 0.0775732f, 0.0711357f, 0.0649565f, 0.0590394f, 0.0533878f, 0.0480054f, 0.0428951f,
    0.0380602f, 0.0335036f, 0.0292280f, 0.0252359f, 0.0215298f, 0.0181120f, 0.0149844f, 0.0121489f,
    0.0096074f, 0.0073612f, 0.0054117f, 0.0037602f, 0.0024076f, 0.0013548f, 0.0006023f, 0.0001506f
};

static arm_rfft_fast_instance_f32 fft_instance;
static uint8_t oled_buffer[1024];

static uint16_t captured_samples;
static uint32_t uart_tx_errors;

static bool ai_ready = false;
static bool oled_ready = false;
static bool oled_bus_ok = false;

static volatile uint32_t previous_capture;
static volatile uint32_t rpm_periods[RPM_HISTORY];
static volatile uint8_t rpm_index;
static volatile uint8_t rpm_count;
static volatile uint32_t last_pulse;
static volatile uint32_t pulse_count;
static volatile uint32_t raw_pulse_count;
static volatile bool first_capture = true;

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

void SystemClock_Config(void);
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);

static void Motor_Stop(void);
static bool Safety_Check(void);
static bool Wait_Checked(uint32_t ms);

/* ================= UART ================= */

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

/* ================= OLED FONT & DRIVER ================= */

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

/* ================= RPM INPUT CAPTURE ================= */

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM2 || htim->Channel != HAL_TIM_ACTIVE_CHANNEL_1) {
        return;
    }

    uint32_t capture = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
    uint32_t now = HAL_GetTick();
    raw_pulse_count++;

    if (first_capture || (now - last_pulse) >= RPM_TIMEOUT_MS) {
        first_capture = false;
        rpm_count = 0U;
        rpm_index = 0U;
    } else {
        uint32_t delta = capture - previous_capture; /* 32-bit unsigned wrap safe */
        if (delta < MIN_PULSE_PERIOD_US) {
            return;
        }
        rpm_periods[rpm_index] = delta;
        rpm_index = (uint8_t)((rpm_index + 1U) % RPM_HISTORY);
        if (rpm_count < RPM_HISTORY) {
            rpm_count++;
        }
    }

    previous_capture = capture;
    last_pulse = now;
    pulse_count++;
}

static void RPM_Reset(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    rpm_count = 0U;
    rpm_index = 0U;
    pulse_count = 0U;
    raw_pulse_count = 0U;
    previous_capture = 0U;
    last_pulse = 0U;
    first_capture = true;
    __set_PRIMASK(primask);
}

static void RPM_Read(void)
{
    uint32_t periods[RPM_HISTORY];
    uint32_t last;
    uint8_t count;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    count = rpm_count;
    for (uint8_t i = 0U; i < count; i++) {
        periods[i] = rpm_periods[i];
    }
    last = last_pulse;
    metrics.pulses = pulse_count;
    metrics.raw_pulses = raw_pulse_count;
    __set_PRIMASK(primask);

    metrics.rpm = 0U;
    metrics.rpm_valid = false;
    if (count >= 3U && (HAL_GetTick() - last) < RPM_TIMEOUT_MS) {
        metrics.rpm = rpm_from_periods(periods, count, PULSES_PER_REV);
        metrics.rpm_valid = (metrics.rpm != 0U);
    }
}

/* ================= SPI ADXL345 DRIVER ================= */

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

/* ================= MOTOR CONTROL ================= */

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

/* ================= CMSIS-DSP ================= */

static void DSP_Init(void)
{
    if (arm_rfft_fast_init_f32(&fft_instance, SAMPLE_COUNT) != ARM_MATH_SUCCESS) {
        Error_Handler();
    }
}

static float Calculate_RMS(void)
{
    return motor_ac_rms_3axis(buffer_x, buffer_y, buffer_z, SAMPLE_COUNT);
}

static void FFT_ProcessAxis(const int16_t *axis)
{
    float mean = 0.0f;
    for (uint16_t i = 0U; i < SAMPLE_COUNT; i++) {
        mean += (float)axis[i];
    }
    mean /= (float)SAMPLE_COUNT;

    for (uint16_t i = 0U; i < SAMPLE_COUNT; i++) {
        fft_input[i] = ((float)axis[i] - mean) * hann_window[i];
    }

    arm_rfft_fast_f32(&fft_instance, fft_input, fft_output, 0);

    /* One-sided PSD weighting: interior bins represent +/-f (2x), Nyquist once (1x). */
    for (uint16_t k = 1U; k < SAMPLE_COUNT / 2U; k++) {
        float real = fft_output[2U * k];
        float imag = fft_output[2U * k + 1U];
        fft_power[k] += 2.0f * (real * real + imag * imag);
    }
    /* CMSIS fast RFFT packs the real Nyquist component in fft_output[1]. */
    fft_power[SAMPLE_COUNT / 2U] += fft_output[1] * fft_output[1];
}

static float Calculate_FFT(float sample_rate_hz)
{
    memset(fft_power, 0, sizeof(fft_power));
    FFT_ProcessAxis(buffer_x);
    FFT_ProcessAxis(buffer_y);
    FFT_ProcessAxis(buffer_z);

    uint16_t peak_bin = 1U;
    float max_power = fft_power[1];
    for (uint16_t k = 2U; k <= SAMPLE_COUNT / 2U; k++) {
        if (fft_power[k] > max_power) {
            max_power = fft_power[k];
            peak_bin = k;
        }
    }
    return motor_fft_peak_hz(peak_bin, SAMPLE_COUNT, sample_rate_hz);
}

/* ================= AI INPUT & CSV STREAMING ================= */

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

/* ================= UART REPORTING ================= */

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

/* ================= COOPERATIVE STOP ================= */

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

/* ================= DIAGNOSTIC TESTS ================= */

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

/* ================= INTEGRATED SESSION ================= */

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
            float frequency = Calculate_FFT(sample_rate_hz);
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

/* ================= MAIN ================= */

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

    DSP_Init();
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

/* ================= PERIPHERAL INITIALIZATION ================= */

/* SYSCLK = 80 MHz: LSE-disciplined MSI (4 MHz) * PLLN(40) / PLLM(1) / PLLR(2). */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK) Error_Handler();
    HAL_PWR_EnableBkUpAccess();
    __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

    osc.OscillatorType = RCC_OSCILLATORTYPE_LSE | RCC_OSCILLATORTYPE_MSI;
    osc.LSEState = RCC_LSE_ON;
    osc.MSIState = RCC_MSI_ON;
    osc.MSICalibrationValue = 0;
    osc.MSIClockRange = RCC_MSIRANGE_6;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_MSI;
    osc.PLL.PLLM = 1;
    osc.PLL.PLLN = 40;
    osc.PLL.PLLP = RCC_PLLP_DIV7;
    osc.PLL.PLLQ = RCC_PLLQ_DIV2;
    osc.PLL.PLLR = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4) != HAL_OK) Error_Handler();

    HAL_RCCEx_EnableMSIPLLMode();
}

/* SPI1 Mode 3 (CPOL=1, CPHA=2nd edge), 80 MHz / 256 = 312.5 kHz for jumper-wire noise margin.
 * Raise prescaler to /32 (2.5 MHz) or /16 (5 MHz max for ADXL345) when increasing ODR >= 800 Hz. */
static void MX_SPI1_Init(void)
{
    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
    hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 7;
    hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
    hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    if (HAL_SPI_Init(&hspi1) != HAL_OK) Error_Handler();
}

/* TIM1 CH1 PWM: 80 MHz / (19 + 1) = 4 MHz tick; period 4000 -> 1 kHz PWM. */
static void MX_TIM1_Init(void)
{
    TIM_ClockConfigTypeDef clock = {0};
    TIM_MasterConfigTypeDef master = {0};
    TIM_OC_InitTypeDef pwm = {0};
    TIM_BreakDeadTimeConfigTypeDef deadtime = {0};

    htim1.Instance = TIM1;
    htim1.Init.Prescaler = 19;
    htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim1.Init.Period = PWM_COUNTS - 1U;
    htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim1) != HAL_OK) Error_Handler();

    clock.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim1, &clock) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) Error_Handler();

    master.MasterOutputTrigger = TIM_TRGO_RESET;
    master.MasterOutputTrigger2 = TIM_TRGO2_RESET;
    master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &master) != HAL_OK) Error_Handler();

    pwm.OCMode = TIM_OCMODE_PWM1;
    pwm.Pulse = 0;
    pwm.OCPolarity = TIM_OCPOLARITY_HIGH;
    pwm.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    pwm.OCFastMode = TIM_OCFAST_DISABLE;
    pwm.OCIdleState = TIM_OCIDLESTATE_RESET;
    pwm.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &pwm, TIM_CHANNEL_1) != HAL_OK) Error_Handler();

    deadtime.OffStateRunMode = TIM_OSSR_DISABLE;
    deadtime.OffStateIDLEMode = TIM_OSSI_DISABLE;
    deadtime.LockLevel = TIM_LOCKLEVEL_OFF;
    deadtime.DeadTime = 0;
    deadtime.BreakState = TIM_BREAK_DISABLE;
    deadtime.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
    deadtime.BreakFilter = 0;
    deadtime.Break2State = TIM_BREAK2_DISABLE;
    deadtime.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
    deadtime.Break2Filter = 0;
    deadtime.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
    if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &deadtime) != HAL_OK) Error_Handler();

    HAL_TIM_MspPostInit(&htim1);
}

/* TIM2 CH1 Input Capture: 80 MHz / (79 + 1) = 1 MHz (1 us/tick), 32-bit (~71.6 min rollover).
 * ICFilter = 15 (f_DTS/32, N=8 -> ~3.2 us digital spike filter). */
static void MX_TIM2_Init(void)
{
    TIM_ClockConfigTypeDef clock = {0};
    TIM_MasterConfigTypeDef master = {0};
    TIM_IC_InitTypeDef input = {0};

    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 79;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 0xFFFFFFFFU;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim2) != HAL_OK) Error_Handler();

    clock.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim2, &clock) != HAL_OK) Error_Handler();
    if (HAL_TIM_IC_Init(&htim2) != HAL_OK) Error_Handler();

    master.MasterOutputTrigger = TIM_TRGO_RESET;
    master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &master) != HAL_OK) Error_Handler();

    input.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
    input.ICSelection = TIM_ICSELECTION_DIRECTTI;
    input.ICPrescaler = TIM_ICPSC_DIV1;
    input.ICFilter = 15;
    if (HAL_TIM_IC_ConfigChannel(&htim2, &input, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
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

static void MX_USART2_UART_Init(void)
{
    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    if (HAL_UART_Init(&huart2) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0 | GPIO_PIN_1 | LED_PIN, GPIO_PIN_RESET);

    gpio.Pin = CS_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(CS_PORT, &gpio);

    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | LED_PIN;
    HAL_GPIO_Init(GPIOB, &gpio);
}

/* Force motor outputs low directly via registers before halting on fatal error.
 * Production builds should also enable IWDG to recover from hangs/faults. */
void Error_Handler(void)
{
    if (htim1.Instance == TIM1 && (RCC->APB2ENR & RCC_APB2ENR_TIM1EN)) {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
        TIM1->BDTR &= ~TIM_BDTR_MOE;
    }
    if (RCC->AHB2ENR & RCC_AHB2ENR_GPIOBEN) {
        GPIOB->BSRR = (uint32_t)(GPIO_PIN_0 | GPIO_PIN_1) << 16;
    }
    __disable_irq();
    while (1) {
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
    Error_Handler();
}
#endif
