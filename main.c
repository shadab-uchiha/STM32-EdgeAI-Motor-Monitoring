#include "main.h"
#include "NanoEdgeAI.h"
#include "arm_math.h"
#include "motor_math.h"

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>

#define SAMPLE_COUNT          256U
#define SAMPLE_RATE           200U

#define PWM_DUTY              100U
#define PWM_COUNTS            4000U

#define LEARNING_ITERATIONS   20U
#define SIMILARITY_LIMIT      70U
#define MIN_LEARNING_RMS      100.0f

#define SETTLE_TIME           5000U
#define CAPTURE_TIMEOUT       2200U
#define MAX_RETRIES           15U
#define WINDOW_BUDGET_MS      (CAPTURE_TIMEOUT + 2500U)
#define SESSION_SETUP_MS      (SETTLE_TIME + 2000U)
#define RPM_TEST_MS           10000U
#define MAX_ERRORS            5U

#define PULSES_PER_REV        1U
#define RPM_TIMEOUT           2000U

#define OLED_ADDR             (0x3C << 1)
#define OLED_COL_OFFSET       0U   /* 0 = SSD1306 (0.96"), 2 = SH1106 (1.3") */

#define CS_PORT               GPIOA
#define CS_PIN                GPIO_PIN_11

#define LED_PORT              GPIOB
#define LED_PIN               GPIO_PIN_3

#define ADXL_DEVID            0x00U
#define ADXL_BW_RATE          0x2CU
#define ADXL_POWER_CTL        0x2DU
#define ADXL_DATA_FORMAT      0x31U
#define ADXL_DATAX0           0x32U
#define ADXL_FIFO_CTL         0x38U
#define ADXL_FIFO_STATUS      0x39U

/* FULL_RES: +/-4 g = 0x09, +/-8 g = 0x0A, +/-16 g = 0x0B.
 * Keep +/-4 g and 200 Hz for Library 67. Range/ODR changes require retraining. */
#define ADXL_DATA_FORMAT_CFG  0x09U
#define ADXL_BW_RATE_CFG      0x0BU
#define ADXL_MIN_COUNT        (-(512L << (ADXL_DATA_FORMAT_CFG & 3U)))
#define ADXL_MAX_COUNT        (-ADXL_MIN_COUNT - 1L)
#define ADXL_FIFO_MODE_STREAM 0x80U
#define ADXL_FIFO_CFG         (ADXL_FIFO_MODE_STREAM | 16U)
#define ADXL_FIFO_CAPACITY    32U
#define ADXL_G_PER_LSB        0.0039f
#define STANDARD_GRAVITY     9.80665f

/* Library 67 expects interleaved raw XYZ, including DC. If set to 1,
 * apply the same detrending to the training dataset and retrain first. */
#define AI_DETREND_DC         0
#if !(ADXL_DATA_FORMAT_CFG & 0x08U) || (ADXL_DATA_FORMAT_CFG & 0x04U)
#error "ADXL345 configuration must use FULL_RES, right-justified data"
#endif
#if SAMPLE_COUNT != 256U
#error "Regenerate the periodic Hann table for the new sample count"
#endif

#if NEAI_INPUT_SIGNAL_LENGTH != SAMPLE_COUNT
#error "NanoEdge signal size mismatch"
#endif

#if NEAI_INPUT_AXIS_NUMBER != 3
#error "NanoEdge axis mismatch"
#endif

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
/* Periodic Hann, w[n] = 0.5 - 0.5*cos(2*pi*n/256), stored in Flash. */
static const float hann_window[SAMPLE_COUNT] = {
    0.000000000f, 0.000150591f, 0.000602272f, 0.001354772f, 0.002407637f, 0.003760233f, 0.005411745f, 0.007361179f,
    0.009607360f, 0.012148935f, 0.014984373f, 0.018111967f, 0.021529832f, 0.025235910f, 0.029227967f, 0.033503601f,
    0.038060234f, 0.042895122f, 0.048005353f, 0.053387849f, 0.059039368f, 0.064956504f, 0.071135695f, 0.077573217f,
    0.084265194f, 0.091207593f, 0.098396234f, 0.105826786f, 0.113494773f, 0.121395577f, 0.129524437f, 0.137876459f,
    0.146446609f, 0.155229728f, 0.164220523f, 0.173413579f, 0.182803358f, 0.192384205f, 0.202150348f, 0.212095904f,
    0.222214883f, 0.232501190f, 0.242948628f, 0.253550904f, 0.264301632f, 0.275194335f, 0.286222453f, 0.297379343f,
    0.308658284f, 0.320052482f, 0.331555073f, 0.343159130f, 0.354857661f, 0.366643621f, 0.378509910f, 0.390449380f,
    0.402454839f, 0.414519056f, 0.426634763f, 0.438794662f, 0.450991430f, 0.463217718f, 0.475466163f, 0.487729386f,
    0.500000000f, 0.512270614f, 0.524533837f, 0.536782282f, 0.549008570f, 0.561205338f, 0.573365237f, 0.585480944f,
    0.597545161f, 0.609550620f, 0.621490090f, 0.633356379f, 0.645142339f, 0.656840870f, 0.668444927f, 0.679947518f,
    0.691341716f, 0.702620657f, 0.713777547f, 0.724805665f, 0.735698368f, 0.746449096f, 0.757051372f, 0.767498810f,
    0.777785117f, 0.787904096f, 0.797849652f, 0.807615795f, 0.817196642f, 0.826586421f, 0.835779477f, 0.844770272f,
    0.853553391f, 0.862123541f, 0.870475563f, 0.878604423f, 0.886505227f, 0.894173214f, 0.901603766f, 0.908792407f,
    0.915734806f, 0.922426783f, 0.928864305f, 0.935043496f, 0.940960632f, 0.946612151f, 0.951994647f, 0.957104878f,
    0.961939766f, 0.966496399f, 0.970772033f, 0.974764090f, 0.978470168f, 0.981888033f, 0.985015627f, 0.987851065f,
    0.990392640f, 0.992638821f, 0.994588255f, 0.996239767f, 0.997592363f, 0.998645228f, 0.999397728f, 0.999849409f,
    1.000000000f, 0.999849409f, 0.999397728f, 0.998645228f, 0.997592363f, 0.996239767f, 0.994588255f, 0.992638821f,
    0.990392640f, 0.987851065f, 0.985015627f, 0.981888033f, 0.978470168f, 0.974764090f, 0.970772033f, 0.966496399f,
    0.961939766f, 0.957104878f, 0.951994647f, 0.946612151f, 0.940960632f, 0.935043496f, 0.928864305f, 0.922426783f,
    0.915734806f, 0.908792407f, 0.901603766f, 0.894173214f, 0.886505227f, 0.878604423f, 0.870475563f, 0.862123541f,
    0.853553391f, 0.844770272f, 0.835779477f, 0.826586421f, 0.817196642f, 0.807615795f, 0.797849652f, 0.787904096f,
    0.777785117f, 0.767498810f, 0.757051372f, 0.746449096f, 0.735698368f, 0.724805665f, 0.713777547f, 0.702620657f,
    0.691341716f, 0.679947518f, 0.668444927f, 0.656840870f, 0.645142339f, 0.633356379f, 0.621490090f, 0.609550620f,
    0.597545161f, 0.585480944f, 0.573365237f, 0.561205338f, 0.549008570f, 0.536782282f, 0.524533837f, 0.512270614f,
    0.500000000f, 0.487729386f, 0.475466163f, 0.463217718f, 0.450991430f, 0.438794662f, 0.426634763f, 0.414519056f,
    0.402454839f, 0.390449380f, 0.378509910f, 0.366643621f, 0.354857661f, 0.343159130f, 0.331555073f, 0.320052482f,
    0.308658284f, 0.297379343f, 0.286222453f, 0.275194335f, 0.264301632f, 0.253550904f, 0.242948628f, 0.232501190f,
    0.222214883f, 0.212095904f, 0.202150348f, 0.192384205f, 0.182803358f, 0.173413579f, 0.164220523f, 0.155229728f,
    0.146446609f, 0.137876459f, 0.129524437f, 0.121395577f, 0.113494773f, 0.105826786f, 0.098396234f, 0.091207593f,
    0.084265194f, 0.077573217f, 0.071135695f, 0.064956504f, 0.059039368f, 0.053387849f, 0.048005353f, 0.042895122f,
    0.038060234f, 0.033503601f, 0.029227967f, 0.025235910f, 0.021529832f, 0.018111967f, 0.014984373f, 0.012148935f,
    0.009607360f, 0.007361179f, 0.005411745f, 0.003760233f, 0.002407637f, 0.001354772f, 0.000602272f, 0.000150591f,
};

static arm_rfft_fast_instance_f32 fft_instance;

static uint8_t oled_buffer[1024];

static uint16_t captured_samples;
static uint32_t capture_elapsed_ms;
static bool spi_transfer_failed;

static bool ai_ready = false;
static bool oled_ready = false;
static bool oled_bus_ok = false;

static volatile uint32_t previous_capture;
static volatile uint32_t rpm_periods[RPM_HISTORY];
static volatile uint8_t rpm_index;
static volatile uint8_t rpm_count;
static volatile uint32_t last_pulse;
static volatile uint32_t pulse_count;

static volatile bool first_capture = true;

static bool session_active;
static bool stop_requested;
static uint32_t session_start;
static uint32_t session_timeout_ms;
static uint32_t uart_tx_errors;
static uint32_t uart_rx_errors;
static uint32_t busy_commands;
static void Motor_Stop(void);
static bool Safety_Check(void);
static bool Wait_Checked(uint32_t ms);

typedef struct
{
    uint32_t rpm;
    uint32_t rms100;
    uint32_t freq100;
    uint32_t pulses;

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

static bool UART_Write(const char *text, uint16_t length)
{
    if (HAL_UART_Transmit(&huart2, (uint8_t *)text, length, 100U) != HAL_OK) {
        uart_tx_errors++;
        return false;
    }
    return true;
}

static bool UART_Print(const char *text)
{
    return UART_Write(text, (uint16_t)strlen(text));
}

/* Single polling RX consumer: no HAL_UART_Receive or RX interrupt in this
 * application. Errors are counted and cleared even when RXNE is not set. */
static bool UART_TryRead(uint8_t *command)
{
    bool overrun = __HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE) != RESET;
    bool noise = __HAL_UART_GET_FLAG(&huart2, UART_FLAG_NE) != RESET;
    bool framing = __HAL_UART_GET_FLAG(&huart2, UART_FLAG_FE) != RESET;
    bool received = __HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE) != RESET;

    if (received)
        *command = (uint8_t)huart2.Instance->RDR;

    if (overrun || noise || framing)
        uart_rx_errors++;

    if (overrun) __HAL_UART_CLEAR_OREFLAG(&huart2);
    if (noise) __HAL_UART_CLEAR_NEFLAG(&huart2);
    if (framing) __HAL_UART_CLEAR_FEFLAG(&huart2);

    /* Never interpret a corrupted byte as a command. */
    return received && !noise && !framing;
}

static void UART_ReportErrors(void)
{
    char msg[112];
    if (busy_commands || uart_rx_errors || uart_tx_errors) {
        snprintf(msg, sizeof(msg),
                 "UART: BUSY REJECTED=%lu RX ERRORS=%lu TX FAILURES=%lu\r\n",
                 (unsigned long)busy_commands,
                 (unsigned long)uart_rx_errors,
                 (unsigned long)uart_tx_errors);
        if (UART_Print(msg) && busy_commands)
            UART_Print("UART: RESEND REJECTED COMMANDS WHEN IDLE\r\n");
    }
    busy_commands = 0;
}

/* ================= OLED FONT ================= */

static const uint8_t digits[10][5] =
{
    {0x3E,0x51,0x49,0x45,0x3E},
    {0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46},
    {0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10},
    {0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30},
    {0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36},
    {0x06,0x49,0x49,0x29,0x1E}
};

static const uint8_t letters[26][5] =
{
    {0x7E,0x11,0x11,0x11,0x7E},
    {0x7F,0x49,0x49,0x49,0x36},
    {0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C},
    {0x7F,0x49,0x49,0x49,0x41},
    {0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x49,0x49,0x7A},
    {0x7F,0x08,0x08,0x08,0x7F},
    {0x00,0x41,0x7F,0x41,0x00},
    {0x20,0x40,0x41,0x3F,0x01},
    {0x7F,0x08,0x14,0x22,0x41},
    {0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F},
    {0x7F,0x04,0x08,0x10,0x7F},
    {0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},
    {0x3E,0x41,0x51,0x21,0x5E},
    {0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31},
    {0x01,0x01,0x7F,0x01,0x01},
    {0x3F,0x40,0x40,0x40,0x3F},
    {0x1F,0x20,0x40,0x20,0x1F},
    {0x3F,0x40,0x38,0x40,0x3F},
    {0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07},
    {0x61,0x51,0x49,0x45,0x43}
};

static const uint8_t font_space[5] =
    {0,0,0,0,0};

static const uint8_t font_colon[5] =
    {0,0x36,0x36,0,0};

static const uint8_t font_dot[5] =
    {0,0x60,0x60,0,0};

static const uint8_t font_minus[5] =
    {0x08,0x08,0x08,0x08,0x08};

static const uint8_t font_percent[5] =
    {0x23,0x13,0x08,0x64,0x62};

static const uint8_t font_slash[5] =
    {0x20,0x10,0x08,0x04,0x02};

static const uint8_t *OLED_Font(char ch)
{
    if (ch >= '0' && ch <= '9')
        return digits[ch - '0'];

    if (ch >= 'A' && ch <= 'Z')
        return letters[ch - 'A'];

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
    uint8_t column = 0;

    if (page >= 8U)
        return;

    while (*str && column <= 122U)
    {
        const uint8_t *font = OLED_Font(*str++);

        for (uint8_t i = 0; i < 5U; i++)
        {
            oled_buffer[page * 128U + column++] =
                font[i];
        }

        oled_buffer[page * 128U + column++] = 0;
    }
}

/* Page-by-page update: works on both SSD1306 and SH1106 */
static uint8_t OLED_Update(void)
{
    uint8_t data[129];

    if (!oled_ready)
        return 0;

    data[0] = 0x40;

    for (uint8_t page = 0; page < 8U; page++)
    {
        uint8_t position[] =
        {
            0x00,
            (uint8_t)(0xB0U | page),
            (uint8_t)(OLED_COL_OFFSET & 0x0FU),
            (uint8_t)(0x10U | (OLED_COL_OFFSET >> 4))
        };

        memcpy(
            &data[1],
            &oled_buffer[page * 128U],
            128
        );

        if (HAL_I2C_Master_Transmit(
                &hi2c1,
                OLED_ADDR,
                position,
                sizeof(position),
                30) != HAL_OK ||
            HAL_I2C_Master_Transmit(
                &hi2c1,
                OLED_ADDR,
                data,
                sizeof(data),
                30) != HAL_OK)
        {
            oled_ready = false;

            UART_Print("OLED: COMMUNICATION ERROR\r\n");

            return 0;
        }
    }

    return 1;
}

static void OLED_Init(void)
{
    uint8_t commands[] =
    {
        0x00,
        0xAE,
        0xD5,0x80,
        0xA8,0x3F,
        0xD3,0x00,
        0x40,
        0x8D,0x14,
        0x20,0x02,
        0xA1,
        0xC8,
        0xDA,0x12,
        0x81,0x7F,
        0xD9,0xF1,
        0xDB,0x40,
        0xA4,
        0xA6,
        0xAF
    };

    char msg[100];

    oled_ready = false;

    if (!oled_bus_ok)
    {
        UART_Print("I2C INITIALIZATION FAILED\r\n");
        return;
    }

    HAL_Delay(100);

    if (HAL_I2C_Master_Transmit(
            &hi2c1,
            OLED_ADDR,
            commands,
            sizeof(commands),
            50) != HAL_OK)
    {
        snprintf(
            msg, sizeof(msg),
            "OLED INIT FAILED ERROR=0x%08lX\r\n",
            (unsigned long)HAL_I2C_GetError(&hi2c1)
        );

        UART_Print(msg);
        return;
    }

    oled_ready = true;

    OLED_Clear();
    OLED_Print(0, "MOTOR EDGE AI");
    OLED_Print(2, "SYSTEM READY");
    OLED_Print(4, "SEND L TO LEARN");

    if (OLED_Update())
        UART_Print("OLED: READY\r\n");
}

static void OLED_Show(
    const char *title,
    const char *status,
    uint16_t valid,
    uint16_t target)
{
    char line[32];

    if (!oled_ready)
        return;

    OLED_Clear();

    OLED_Print(0, title);

    if (metrics.rpm_valid)
    {
        snprintf(
            line, sizeof(line),
            "RPM: %lu",
            (unsigned long)metrics.rpm
        );
    }
    else
    {
        snprintf(line, sizeof(line), "RPM: NA");
    }

    OLED_Print(1, line);

    snprintf(
        line, sizeof(line),
        "RMS: %lu.%02lu",
        (unsigned long)(metrics.rms100 / 100U),
        (unsigned long)(metrics.rms100 % 100U)
    );

    OLED_Print(2, line);

    if (metrics.fft_valid)
    {
        snprintf(
            line, sizeof(line),
            "FFT: %lu.%02lu HZ",
            (unsigned long)(metrics.freq100 / 100U),
            (unsigned long)(metrics.freq100 % 100U)
        );
    }
    else
    {
        snprintf(line, sizeof(line), "FFT: NA");
    }

    OLED_Print(3, line);

    if (metrics.ai_valid)
    {
        snprintf(
            line, sizeof(line),
            "AI: %u%%",
            (unsigned int)metrics.similarity
        );
    }
    else
    {
        snprintf(line, sizeof(line), "AI: NA");
    }

    OLED_Print(4, line);

    OLED_Print(5, status);

    snprintf(
        line, sizeof(line),
        "WINDOW: %u/%u",
        (unsigned int)valid,
        (unsigned int)target
    );

    OLED_Print(7, line);

    if (!Safety_Check()) {
        OLED_Update();
        Safety_Check();
    }
}

/* ================= RPM ================= */

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM2 || htim->Channel != HAL_TIM_ACTIVE_CHANNEL_1)
        return;

    uint32_t capture = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
    uint32_t now = HAL_GetTick();
    if (first_capture || now - last_pulse >= RPM_TIMEOUT) {
        first_capture = false;
        rpm_count = 0;
        rpm_index = 0;
    } else {
        uint32_t delta = capture - previous_capture;
        if (delta < 1000U) return;
        rpm_periods[rpm_index] = delta;
        rpm_index = (rpm_index + 1U) % RPM_HISTORY;
        if (rpm_count < RPM_HISTORY) rpm_count++;
    }
    previous_capture = capture;
    last_pulse = now;
    pulse_count++;
}

static void RPM_Reset(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    rpm_count = 0;
    rpm_index = 0;
    pulse_count = 0;
    previous_capture = 0;
    last_pulse = 0;
    first_capture = true;
    __set_PRIMASK(primask);
}

static void RPM_Read(void)
{
    uint32_t periods[RPM_HISTORY], last;
    uint8_t count;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    count = rpm_count;
    for (uint8_t i = 0; i < count; i++) periods[i] = rpm_periods[i];
    last = last_pulse;
    metrics.pulses = pulse_count;
    __set_PRIMASK(primask);

    metrics.rpm = 0;
    metrics.rpm_valid = false;
    if (count >= 3U && HAL_GetTick() - last < RPM_TIMEOUT) {
        metrics.rpm = rpm_from_periods(periods, count, PULSES_PER_REV);
        metrics.rpm_valid = metrics.rpm != 0U;
    }
}

/* ================= SPI ADXL345 ================= */

static uint8_t ADXL345_Write(
    uint8_t reg,
    uint8_t value)
{
    uint8_t tx[2] =
    {
        reg & 0x3FU,
        value
    };

    uint8_t rx[2];

    HAL_GPIO_WritePin(
        CS_PORT, CS_PIN, GPIO_PIN_RESET
    );

    HAL_StatusTypeDef result =
        HAL_SPI_TransmitReceive(
            &hspi1, tx, rx, 2, 100
        );

    HAL_GPIO_WritePin(
        CS_PORT, CS_PIN, GPIO_PIN_SET
    );

    if (result != HAL_OK) spi_transfer_failed = true;
    return result == HAL_OK;
}

static uint8_t ADXL345_ReadRegs(
    uint8_t reg,
    uint8_t *data,
    uint8_t length)
{
    uint8_t tx[7] = {0};
    uint8_t rx[7] = {0};

    if (length == 0U || length > 6U)
        return 0;

    tx[0] = (reg & 0x3FU) | 0x80U;

    if (length > 1U)
        tx[0] |= 0x40U;

    HAL_GPIO_WritePin(
        CS_PORT, CS_PIN, GPIO_PIN_RESET
    );

    HAL_StatusTypeDef result =
        HAL_SPI_TransmitReceive(
            &hspi1, tx, rx,
            length + 1U, 100
        );

    HAL_GPIO_WritePin(
        CS_PORT, CS_PIN, GPIO_PIN_SET
    );

    if (result != HAL_OK) {
        spi_transfer_failed = true;
        return 0;
    }

    memcpy(data, &rx[1], length);

    return 1;
}

static uint8_t ADXL345_ReadReg(
    uint8_t reg,
    uint8_t *value)
{
    return ADXL345_ReadRegs(reg, value, 1);
}

static uint8_t ADXL345_Check(
    uint8_t reg,
    uint8_t expected)
{
    uint8_t value = 0;
    char msg[100];

    if (!ADXL345_ReadReg(reg, &value))
    {
        UART_Print("STATUS: SPI READ ERROR\r\n");
        return 0;
    }

    if (value != expected)
    {
        snprintf(
            msg, sizeof(msg),
            "REG=0x%02X EXPECT=0x%02X GOT=0x%02X\r\n",
            (unsigned int)reg,
            (unsigned int)expected,
            (unsigned int)value
        );

        UART_Print(msg);
        return 0;
    }

    return 1;
}

static bool SPI1_Recover(void)
{
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);

    bool overrun = __HAL_SPI_GET_FLAG(&hspi1, SPI_FLAG_OVR) != RESET;
    HAL_SPI_StateTypeDef state = HAL_SPI_GetState(&hspi1);
    uint32_t error = HAL_SPI_GetError(&hspi1);

    if (overrun)
        __HAL_SPI_CLEAR_OVRFLAG(&hspi1);

    if (!spi_transfer_failed && !overrun &&
        state == HAL_SPI_STATE_READY && error == HAL_SPI_ERROR_NONE)
        return true;

    UART_Print("STATUS: SPI1 RECOVERY\r\n");
    if (HAL_SPI_DeInit(&hspi1) != HAL_OK)
        return false;

    __HAL_RCC_SPI1_FORCE_RESET();
    __HAL_RCC_SPI1_RELEASE_RESET();

    /* HAL_SPI_Init calls the existing MSP initialization for clock/pins. */
    if (HAL_SPI_Init(&hspi1) != HAL_OK)
        return false;

    spi_transfer_failed = false;
    return true;
}

static uint8_t ADXL345_Init(void)
{
    if (!SPI1_Recover())
        return 0;
    if (!ADXL345_Check(ADXL_DEVID, 0xE5))
        return 0;

    UART_Print("STATUS: ADXL345 ID=0xE5\r\n");

    if (!ADXL345_Write(ADXL_POWER_CTL, 0x00))
        return 0;

    if (!ADXL345_Write(ADXL_FIFO_CTL, 0x00))
        return 0;

    if (!ADXL345_Write(ADXL_DATA_FORMAT, ADXL_DATA_FORMAT_CFG))
        return 0;

    if (!ADXL345_Write(ADXL_BW_RATE, ADXL_BW_RATE_CFG))
        return 0;

    if (!ADXL345_Check(ADXL_DATA_FORMAT, ADXL_DATA_FORMAT_CFG))
        return 0;

    if (!ADXL345_Check(ADXL_BW_RATE, ADXL_BW_RATE_CFG))
        return 0;

    if (!ADXL345_Check(ADXL_POWER_CTL, 0x00))
        return 0;

    UART_Print("STATUS: ADXL345 SPI READY\r\n");

    return 1;
}

static uint8_t ADXL345_ReadXYZ(
    int16_t *x,
    int16_t *y,
    int16_t *z)
{
    uint8_t d[6];

    if (!ADXL345_ReadRegs(ADXL_DATAX0, d, 6))
        return 0;

    *x = (int16_t)(
        ((uint16_t)d[1] << 8) | d[0]
    );

    *y = (int16_t)(
        ((uint16_t)d[3] << 8) | d[2]
    );

    *z = (int16_t)(
        ((uint16_t)d[5] << 8) | d[4]
    );

    if (*x < ADXL_MIN_COUNT || *x > ADXL_MAX_COUNT ||
        *y < ADXL_MIN_COUNT || *y > ADXL_MAX_COUNT ||
        *z < ADXL_MIN_COUNT || *z > ADXL_MAX_COUNT)
    {
        UART_Print("STATUS: INVALID XYZ SAMPLE\r\n");
        return 0;
    }

    return 1;
}

static uint8_t ADXL345_Capture(void)
{
    uint8_t status;
    uint8_t entries;
    uint32_t start;
    uint32_t elapsed;
    uint32_t first_sample_tick = 0;
    uint32_t last_sample_tick = 0;

    char msg[80];

    captured_samples = 0;
    capture_elapsed_ms = 0;

    if (!ADXL345_Check(ADXL_DEVID, 0xE5))
        return 0;

    if (!ADXL345_Check(ADXL_DATA_FORMAT, ADXL_DATA_FORMAT_CFG))
        return 0;

    if (!ADXL345_Check(ADXL_BW_RATE, ADXL_BW_RATE_CFG))
        return 0;

    if (!ADXL345_Write(ADXL_POWER_CTL, 0x00))
        return 0;

    if (!ADXL345_Write(ADXL_FIFO_CTL, 0x00))
        return 0;

    if (!ADXL345_Write(ADXL_FIFO_CTL, ADXL_FIFO_CFG))
        return 0;

    if (!ADXL345_Check(ADXL_FIFO_CTL, ADXL_FIFO_CFG))
        return 0;

    if (!ADXL345_Write(ADXL_POWER_CTL, 0x08))
        return 0;

    if (!ADXL345_Check(ADXL_POWER_CTL, 0x08))
        return 0;

    start = HAL_GetTick();

    while (captured_samples < SAMPLE_COUNT)
    {
        if (Safety_Check()) return 0;
        if (HAL_GetTick() - start >= CAPTURE_TIMEOUT)
        {
            UART_Print("STATUS: CAPTURE TIMEOUT\r\n");
            return 0;
        }

        if (!ADXL345_ReadReg(ADXL_FIFO_STATUS, &status))
        {
            UART_Print("STATUS: FIFO READ FAILED\r\n");
            return 0;
        }

        entries = status & 0x3FU;

        /* Stream mode overwrites old data when the 32-entry FIFO is full.
         * Full does not prove overrun, but reject the window conservatively. */
        if (entries >= ADXL_FIFO_CAPACITY)
        {
            UART_Print("STATUS: FIFO FULL OR INVALID\r\n");
            return 0;
        }

        if (entries == 0U)
        {
            HAL_Delay(1);
            continue;
        }

        while (entries > 0U &&
               captured_samples < SAMPLE_COUNT)
        {
            if (Safety_Check()) return 0;
            if (!ADXL345_ReadXYZ(
                &buffer_x[captured_samples],
                &buffer_y[captured_samples],
                &buffer_z[captured_samples]))
            {
                snprintf(
                    msg, sizeof(msg),
                    "STATUS: SPI XYZ FAILED N=%u\r\n",
                    (unsigned int)captured_samples
                );

                UART_Print(msg);
                return 0;
            }

            if (buffer_x[captured_samples] <= ADXL_MIN_COUNT || buffer_x[captured_samples] >= ADXL_MAX_COUNT ||
                buffer_y[captured_samples] <= ADXL_MIN_COUNT || buffer_y[captured_samples] >= ADXL_MAX_COUNT ||
                buffer_z[captured_samples] <= ADXL_MIN_COUNT || buffer_z[captured_samples] >= ADXL_MAX_COUNT) {
                UART_Print("STATUS: POSSIBLE SENSOR CLIPPING\r\n");
                return 0;
            }
            /* Timestamp actual first/last sample reads. FIFO batching and
             * millisecond tick resolution make this an ODR estimate. */
            last_sample_tick = HAL_GetTick();
            if (captured_samples == 0U)
                first_sample_tick = last_sample_tick;
            captured_samples++;
            entries--;
        }
    }

    elapsed = HAL_GetTick() - start;
    capture_elapsed_ms = last_sample_tick - first_sample_tick;

    if (!ADXL345_Check(ADXL_DEVID, 0xE5))
        return 0;

    if (!ADXL345_Check(ADXL_DATA_FORMAT, ADXL_DATA_FORMAT_CFG))
        return 0;

    if (!ADXL345_Check(ADXL_BW_RATE, ADXL_BW_RATE_CFG))
        return 0;

    if (!ADXL345_Check(ADXL_POWER_CTL, 0x08))
        return 0;

    if (!ADXL345_Check(ADXL_FIFO_CTL, ADXL_FIFO_CFG))
        return 0;

    if (elapsed < 1200U || elapsed > 1350U || capture_elapsed_ms == 0U)
    {
        UART_Print("STATUS: INVALID SAMPLE TIME\r\n");
        return 0;
    }

    snprintf(
        msg, sizeof(msg),
        "STATUS: CAPTURE OK SAMPLES=256 TIME=%lu MS\r\n",
        (unsigned long)elapsed
    );

    UART_Print(msg);
    snprintf(msg, sizeof(msg), "STATUS: SAMPLE SPAN=%lu MS\r\n",
             (unsigned long)capture_elapsed_ms);
    UART_Print(msg);

    return 1;
}

static uint8_t Capture_Window(void)
{
    uint8_t result = ADXL345_Capture();

    /* If a transaction failed, restore SPI before attempting standby. */
    Safety_Check();
    if (spi_transfer_failed && !SPI1_Recover())
        return 0;

    uint8_t cleanup =
        ADXL345_Write(ADXL_POWER_CTL, 0x00);

    if (cleanup)
        cleanup = ADXL345_Write(ADXL_FIFO_CTL, 0x00);

    return result &&
           cleanup &&
           captured_samples == SAMPLE_COUNT;
}

/* ================= MOTOR ================= */

static void Motor_SetSpeed(uint32_t duty)
{
    if (duty > 100U)
        duty = 100U;

    __HAL_TIM_SET_COMPARE(
        &htim1,
        TIM_CHANNEL_1,
        (PWM_COUNTS * duty) / 100U
    );
}

static void Motor_Stop(void)
{
    Motor_SetSpeed(0);

    HAL_GPIO_WritePin(
        GPIOB,
        GPIO_PIN_0 | GPIO_PIN_1,
        GPIO_PIN_RESET
    );
}

static bool Motor_Run(void)
{
    HAL_GPIO_WritePin(
        GPIOB, GPIO_PIN_0, GPIO_PIN_SET
    );

    HAL_GPIO_WritePin(
        GPIOB, GPIO_PIN_1, GPIO_PIN_RESET
    );

    for (uint32_t duty = 30U;
         duty < PWM_DUTY;
         duty += 2U)
    {
        Motor_SetSpeed(duty);
        if (!Wait_Checked(15)) return false;
    }

    Motor_SetSpeed(PWM_DUTY);
    return !Safety_Check();
}

/* ================= CMSIS DSP ================= */

static void DSP_Init(void)
{
    if (arm_rfft_fast_init_f32(
            &fft_instance,
            SAMPLE_COUNT) != ARM_MATH_SUCCESS)
    {
        Error_Handler();
    }
}

static float Calculate_RMS(void)
{
    float mx = 0.0f;
    float my = 0.0f;
    float mz = 0.0f;
    float sum = 0.0f;

    for (uint16_t i = 0; i < SAMPLE_COUNT; i++)
    {
        mx += buffer_x[i];
        my += buffer_y[i];
        mz += buffer_z[i];
    }

    mx /= SAMPLE_COUNT;
    my /= SAMPLE_COUNT;
    mz /= SAMPLE_COUNT;

    for (uint16_t i = 0; i < SAMPLE_COUNT; i++)
    {
        float x = buffer_x[i] - mx;
        float y = buffer_y[i] - my;
        float z = buffer_z[i] - mz;

        sum += x*x + y*y + z*z;
    }

    return sqrtf(sum / SAMPLE_COUNT);
}

static void FFT_ProcessAxis(const int16_t *axis)
{
    float mean = 0.0f;

    for (uint16_t i = 0; i < SAMPLE_COUNT; i++)
        mean += axis[i];

    mean /= SAMPLE_COUNT;

    for (uint16_t i = 0; i < SAMPLE_COUNT; i++)
    {
        fft_input[i] =
            ((float)axis[i] - mean) *
            hann_window[i];
    }

    arm_rfft_fast_f32(
        &fft_instance,
        fft_input,
        fft_output,
        0
    );

    /* One-sided spectrum: interior bins represent +/- frequencies;
     * DC (ignored) and Nyquist have no negative-frequency partner.
     * Divide by N^2; this is windowed power, not calibrated PSD. */
    const float scale = 1.0f / ((float)SAMPLE_COUNT * SAMPLE_COUNT);
    for (uint16_t k = 1;
         k < SAMPLE_COUNT / 2U;
         k++)
    {
        float real = fft_output[2U * k];

        float imag =
            fft_output[2U * k + 1U];

        fft_power[k] +=
            2.0f * scale * (real * real + imag * imag);
    }
    /* CMSIS fast RFFT packs the Nyquist value in output[1]. */
    fft_power[SAMPLE_COUNT / 2U] += scale * fft_output[1] * fft_output[1];
}

static float Calculate_FFT(void)
{
    memset(fft_power, 0, sizeof(fft_power));

    FFT_ProcessAxis(buffer_x);
    FFT_ProcessAxis(buffer_y);
    FFT_ProcessAxis(buffer_z);

    uint16_t peak_bin = 1;

    float max_power = fft_power[1];

    for (uint16_t k = 2;
         k <= SAMPLE_COUNT / 2U;
         k++)
    {
        if (fft_power[k] > max_power)
        {
            max_power = fft_power[k];
            peak_bin = k;
        }
    }

    if (capture_elapsed_ms == 0U)
        return 0.0f;

    /* Estimate effective ODR from 255 sample intervals. A DRDY/timer
     * timestamp would be more accurate than polling FIFO reads. */
    float effective_rate = ((float)(SAMPLE_COUNT - 1U) * 1000.0f) /
                           (float)capture_elapsed_ms;
    return (float)peak_bin * effective_rate / SAMPLE_COUNT;
}

/* ================= AI INPUT ================= */

static void Fill_AI_Buffer(void)
{
    float mx = 0.0f, my = 0.0f, mz = 0.0f;
#if AI_DETREND_DC
    for (uint16_t i = 0; i < SAMPLE_COUNT; i++) {
        mx += buffer_x[i];
        my += buffer_y[i];
        mz += buffer_z[i];
    }
    mx /= SAMPLE_COUNT;
    my /= SAMPLE_COUNT;
    mz /= SAMPLE_COUNT;
#endif
    for (uint16_t i = 0; i < SAMPLE_COUNT; i++) {
        input_signal[3U * i] = (float)buffer_x[i] - mx;
        input_signal[3U * i + 1U] = (float)buffer_y[i] - my;
        input_signal[3U * i + 2U] = (float)buffer_z[i] - mz;
    }
}

static uint8_t NanoEdge_SendBuffer(void)
{
    /* NanoEdge expects ONE line of 768 comma-separated raw XYZ values
     * per window. Stream one triplet at a time, not 256 separate lines. */
    char row[32];

    if (captured_samples != SAMPLE_COUNT || Safety_Check())
        return 0;

    for (uint16_t i = 0; i < SAMPLE_COUNT; i++) {
        int n = snprintf(row, sizeof(row), "%s%d,%d,%d",
                         i ? "," : "", (int)buffer_x[i],
                         (int)buffer_y[i], (int)buffer_z[i]);

        if (n < 0 || (size_t)n >= sizeof(row) ||
            !UART_Write(row, (uint16_t)n)) {
            /* Try to terminate the partial line. Never mark it SAVED. */
            UART_Print("\r\n");
            UART_Print("STATUS: CSV TRANSMISSION FAILED\r\n");
            return 0;
        }

        /* Q stops the motor at the next poll after this chunk, but finish
         * the already captured CSV line to avoid corrupting the dataset.
         * Safety_Check never transmits diagnostic text mid-line. */
        Safety_Check();
    }
    if (!UART_Write("\r\n", 2U)) {
        UART_Print("\r\n");
        UART_Print("STATUS: CSV TRANSMISSION FAILED\r\n");
        return 0;
    }
    return 1;
}

/* ================= UART RESULTS ================= */

static void Print_RMS_Units(float rms_lsb)
{
    char msg[100];
    uint32_t raw100 = (uint32_t)(rms_lsb * 100.0f + 0.5f);
    uint32_t g1000 = (uint32_t)(rms_lsb * ADXL_G_PER_LSB * 1000.0f + 0.5f);
    uint32_t ms21000 = (uint32_t)(rms_lsb * ADXL_G_PER_LSB *
                                  STANDARD_GRAVITY * 1000.0f + 0.5f);
    snprintf(msg, sizeof(msg),
             "RMS UNITS: %lu.%02lu LSB | %lu.%03lu g | %lu.%03lu m/s^2\r\n",
             (unsigned long)(raw100 / 100U), (unsigned long)(raw100 % 100U),
             (unsigned long)(g1000 / 1000U), (unsigned long)(g1000 % 1000U),
             (unsigned long)(ms21000 / 1000U), (unsigned long)(ms21000 % 1000U));
    UART_Print(msg);
}

static void Print_Metrics(const char *status)
{
    char msg[160];
    char rpm_text[16];
    char freq_text[24];
    char ai_text[16];

    if (metrics.rpm_valid)
    {
        snprintf(
            rpm_text, sizeof(rpm_text),
            "%lu",
            (unsigned long)metrics.rpm
        );
    }
    else
    {
        strcpy(rpm_text, "NA");
    }

    if (metrics.fft_valid)
    {
        snprintf(
            freq_text, sizeof(freq_text),
            "%lu.%02lu",
            (unsigned long)(metrics.freq100 / 100U),
            (unsigned long)(metrics.freq100 % 100U)
        );
    }
    else
    {
        strcpy(freq_text, "NA");
    }

    if (metrics.ai_valid)
    {
        snprintf(
            ai_text, sizeof(ai_text),
            "%u%%",
            (unsigned int)metrics.similarity
        );
    }
    else
    {
        strcpy(ai_text, "NA");
    }

    snprintf(
        msg, sizeof(msg),
        "RPM:%s | RMS:%lu.%02lu | FFT:%s HZ | AI:%s | %s | PULSES:%lu\r\n",
        rpm_text,
        (unsigned long)(metrics.rms100 / 100U),
        (unsigned long)(metrics.rms100 % 100U),
        freq_text,
        ai_text,
        status,
        (unsigned long)metrics.pulses
    );

    UART_Print(msg);
    Print_RMS_Units((float)metrics.rms100 / 100.0f);
}

/* ================= OLED TEST ================= */

static void OLED_Test(void)
{
    Motor_Stop();

    OLED_Init();

    if (!oled_ready)
    {
        UART_Print("OLED TEST: FAILED\r\n");
        return;
    }

    /* Light every pixel */
    memset(oled_buffer, 0xFF, sizeof(oled_buffer));

    if (!OLED_Update())
        return;

    UART_Print("OLED TEST: SCREEN SHOULD BE FULLY LIT\r\n");

    HAL_Delay(2000);

    OLED_Clear();
    OLED_Print(0, "MOTOR EDGE AI");
    OLED_Print(3, "OLED TEST OK");

    if (OLED_Update())
        UART_Print("OLED TEST: DONE\r\n");
}

/* ================= SENSOR TEST ================= */

static void Sensor_Test(void)
{
    int16_t x, y, z;
    char msg[80];

    Motor_Stop();

    if (!ADXL345_Init())
    {
        UART_Print("ERROR\r\n");
        return;
    }

    if (!ADXL345_Write(ADXL_POWER_CTL, 0x08))
        return;

    HAL_Delay(30);

    for (uint8_t i = 0; i < 10U; i++)
    {
        if (!ADXL345_ReadXYZ(&x, &y, &z))
            break;

        snprintf(
            msg, sizeof(msg),
            "X:%d Y:%d Z:%d\r\n",
            (int)x,(int)y,(int)z
        );

        UART_Print(msg);

        HAL_Delay(200);
    }

    ADXL345_Write(ADXL_POWER_CTL, 0x00);
}

static bool Safety_Check(void)
{
    if (!session_active)
        return false;

    if (HAL_GetTick() - session_start >= session_timeout_ms)
        stop_requested = true;

    uint32_t previous_rx_errors = uart_rx_errors;
    uint8_t command;
    /* Bound the drain so a flooded serial input cannot starve the motor. */
    for (uint8_t i = 0; i < 8U; i++) {
        if (!UART_TryRead(&command))
            break;
        if (command == 'Q' || command == 'q')
            stop_requested = true;
        else if (command != '\r' && command != '\n')
            busy_commands++;
    }

    /* A serial error may have lost a stop byte: fail safe. */
    if (uart_rx_errors != previous_rx_errors)
        stop_requested = true;

    if (stop_requested)
        Motor_Stop();
    return stop_requested;
}

static void Session_Begin(uint32_t timeout_ms)
{
    session_start = HAL_GetTick();
    session_timeout_ms = timeout_ms;
    stop_requested = false;
    busy_commands = 0;
    session_active = true;
}

static void Session_End(void)
{
    Motor_Stop();
    /* Drain a final pending byte as BUSY, not as a new motor command. */
    Safety_Check();
    session_active = false;
    UART_ReportErrors();
}

static bool Wait_Checked(uint32_t ms)
{
    uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < ms) {
        if (Safety_Check()) return false;
        HAL_Delay(1);
    }
    return !Safety_Check();
}

/* ================= INTEGRATED SESSION ================= */

static void Run_Session(char mode)
{
    uint16_t valid = 0;
    uint16_t attempts = 0;
    uint16_t errors = 0;
    uint16_t target;
    uint8_t quiet_windows = 0;

    bool learning_done = false;
    bool csv_mode;
    bool motor_on;

    enum neai_state state;

    char msg[120];

    const char *result = "NO VALID DATA";

    Motor_Stop();
    session_active = false;
    stop_requested = false;

    memset(&metrics, 0, sizeof(metrics));

    if (mode != 'L' && mode != 'R' && mode != 'S' && mode != 'M' &&
        mode != 'A' && mode != 'B' && mode != 'C') {
        UART_Print("STATUS: UNKNOWN SESSION MODE\r\n");
        return;
    }

    csv_mode =
        mode == 'B' ||
        mode == 'C' ||
        mode == 'A';

    motor_on =
        mode != 'S' &&
        mode != 'A';

    if ((mode == 'R' ||
         mode == 'S' ||
         mode == 'M') &&
        !ai_ready)
    {
        UART_Print("AI: SEND L FIRST\r\n");
        return;
    }

    if (mode == 'L')
    {
        ai_ready = false;

        state = neai_anomalydetection_init(false);

        if (state != NEAI_OK)
        {
            UART_Print("AI: INIT FAILED\r\n");
            return;
        }

        target = LEARNING_ITERATIONS;

        UART_Print("AI: LEARNING START\r\n");
    }
    else if (mode == 'B' || mode == 'M')
    {
        target = 20U;

        if (mode == 'B')
            UART_Print("STATUS: BATCH START\r\n");
        else
            UART_Print("AI: MONITORING START\r\n");
    }
    else if (mode == 'C' || mode == 'A')
    {
        target = 1U;
    }
    else
    {
        target = 5U;
        UART_Print("AI: DETECTION START\r\n");
    }

    /* 15 retry attempts shared by the session; the time budget scales with
     * the target and includes capture, recovery and reporting overhead. */
    const uint16_t attempt_limit = target + MAX_RETRIES;
    Session_Begin(SESSION_SETUP_MS + (uint32_t)attempt_limit * WINDOW_BUDGET_MS);

    if (!ADXL345_Init())
    {
        Session_End();
        UART_Print("STATUS: SENSOR INIT FAILED\r\n");

        if (mode == 'B')
            UART_Print("BATCH END\r\n");

        return;
    }

    if (!Safety_Check() && !oled_ready)
        OLED_Init();

    OLED_Clear();
    OLED_Print(0, "MOTOR EDGE AI");
    OLED_Print(3, "STABILIZING");

    if (!Safety_Check()) {
        OLED_Update();
        Safety_Check();
    }

    RPM_Reset();

    if (motor_on && !stop_requested)
    {
        UART_Print("STATUS: MOTOR ON\r\n");
        if (!Motor_Run()) stop_requested = true;
    }
    else
    {
        UART_Print("STATUS: MOTOR OFF\r\n");
    }

    HAL_GPIO_WritePin(
        LED_PORT, LED_PIN, GPIO_PIN_SET
    );

    if (!stop_requested && !Wait_Checked(SETTLE_TIME)) stop_requested = true;

    if (!Safety_Check()) UART_Print("STATUS: CAPTURE START\r\n");

    while (valid < target && attempts < attempt_limit && errors < MAX_ERRORS)
    {
        if (Safety_Check()) break;

        attempts++;

        snprintf(
            msg, sizeof(msg),
            "STATUS: CAPTURE %u/%u ATTEMPT=%u\r\n",
            (unsigned int)(valid + 1U),
            (unsigned int)target,
            (unsigned int)attempts
        );

        UART_Print(msg);

        if (!Capture_Window())
        {
            if (Safety_Check()) break;
            errors++;

            UART_Print(
                "STATUS: INVALID WINDOW DISCARDED\r\n"
            );

            if (errors >= MAX_ERRORS)
                break;

            if (!Wait_Checked(200)) break;

            if (!ADXL345_Init())
            {
                UART_Print(
                    "STATUS: SENSOR RECOVERY FAILED\r\n"
                );

                break;
            }

            continue;
        }

        errors = 0;

        if (Safety_Check())
            break;

        if (csv_mode)
        {
            if (mode == 'C' || mode == 'A')
                Motor_Stop();

            if (!NanoEdge_SendBuffer())
                break;

            valid++;

            snprintf(
                msg, sizeof(msg),
                "STATUS: SAVED %u/%u\r\n",
                (unsigned int)valid,
                (unsigned int)target
            );

            UART_Print(msg);

            if (!Wait_Checked(100)) break;

            continue;
        }

        RPM_Read();

        float rms = Calculate_RMS();

        metrics.rms100 =
            (uint32_t)(rms * 100.0f + 0.5f);

        metrics.fft_valid = rms >= 5.0f && capture_elapsed_ms != 0U;

        if (metrics.fft_valid)
        {
            float frequency = Calculate_FFT();

            metrics.freq100 =
                (uint32_t)(
                    frequency * 100.0f + 0.5f
                );
        }
        else
        {
            metrics.freq100 = 0;
        }

        if (Safety_Check()) break;
        Fill_AI_Buffer();

        if (mode == 'L')
        {
            if (!metrics.rpm_valid || rms < MIN_LEARNING_RMS)
            {
                quiet_windows++;

                UART_Print(
                    "AI: CHECK MOTOR RPM AND VIBRATION\r\n"
                );

                metrics.ai_valid = false;
                OLED_Show("AI LEARNING", "CHECK RPM/VIBRATION", valid, target);
                if (!Wait_Checked(100) || quiet_windows >= 3U)
                    break;

                continue;
            }

            quiet_windows = 0;

            state =
                neai_anomalydetection_learn(
                    input_signal
                );

            if (state != NEAI_LEARNING_IN_PROGRESS &&
                state != NEAI_LEARNING_DONE)
            {
                snprintf(
                    msg, sizeof(msg),
                    "AI: LEARN ERROR=%d\r\n",
                    (int)state
                );

                UART_Print(msg);

                break;
            }

            if (state == NEAI_LEARNING_DONE)
                learning_done = true;

            valid++;

            metrics.ai_valid = false;

            result = "LEARNING";

            snprintf(
                msg, sizeof(msg),
                "AI: LEARNING %u/%u\r\n",
                (unsigned int)valid,
                (unsigned int)target
            );

            UART_Print(msg);

            Print_Metrics(result);

            OLED_Show(
                "AI LEARNING",
                result,
                valid,
                target
            );
        }
        else
        {
            uint8_t similarity = 0;

            state =
                neai_anomalydetection_detect(
                    input_signal,
                    &similarity
                );

            if (state != NEAI_OK ||
                similarity > 100U)
            {
                snprintf(
                    msg, sizeof(msg),
                    "AI: DETECT ERROR=%d\r\n",
                    (int)state
                );

                UART_Print(msg);

                metrics.ai_valid = false;

                break;
            }

            valid++;

            metrics.similarity = similarity;
            metrics.ai_valid = true;

            if (similarity >= SIMILARITY_LIMIT)
                result = "NORMAL";
            else
                result = "ANOMALY";

            Print_Metrics(result);

            OLED_Show(
                "MOTOR CONDITION",
                result,
                valid,
                target
            );
        }

        if (!Wait_Checked(100)) break;
    }

    Session_End();
    if (stop_requested) UART_Print("STATUS: SESSION STOPPED OR TIME LIMIT\r\n");

    HAL_GPIO_WritePin(
        LED_PORT, LED_PIN, GPIO_PIN_RESET
    );

    UART_Print("STATUS: MOTOR STOPPED\r\n");

    if (mode == 'L')
    {
        ai_ready =
            valid == target && learning_done;

        if (ai_ready)
        {
            UART_Print("AI: LEARNING COMPLETE\r\n");

            OLED_Show(
                "LEARNING COMPLETE",
                "SEND R OR S",
                valid,
                target
            );
        }
        else
        {
            UART_Print("AI: LEARNING INCOMPLETE\r\n");

            OLED_Show(
                "LEARNING FAILED",
                "CHECK SENSOR",
                valid,
                target
            );
        }
    }
    else
    {
        snprintf(
            msg, sizeof(msg),
            "STATUS: TOTAL VALID=%u ATTEMPTS=%u\r\n",
            (unsigned int)valid,
            (unsigned int)attempts
        );

        UART_Print(msg);

        if (mode == 'B')
        {
            UART_Print("BATCH END\r\n");
        }
        else if (!csv_mode)
        {
            snprintf(
                msg, sizeof(msg),
                "AI: DETECTION FINISHED %u/%u\r\n",
                (unsigned int)valid,
                (unsigned int)target
            );

            UART_Print(msg);

            OLED_Show(
                "LAST WINDOW",
                valid ? result : "NO VALID DATA",
                valid,
                target
            );
        }
    }
}

/* ================= MAIN ================= */

int main(void)
{
    uint8_t command;

    HAL_Init();

    SystemClock_Config();

    MX_GPIO_Init();
    MX_USART2_UART_Init();

    MX_SPI1_Init();
    MX_TIM1_Init();
    MX_TIM2_Init();
    MX_I2C1_Init();

    Motor_Stop();

    if (HAL_TIM_PWM_Start(
            &htim1,
            TIM_CHANNEL_1) != HAL_OK)
        Error_Handler();

    if (HAL_TIM_IC_Start_IT(
            &htim2,
            TIM_CHANNEL_1) != HAL_OK)
        Error_Handler();

    DSP_Init();

    OLED_Init();

    UART_Print("\r\n");
    UART_Print("MOTOR CONDITION MONITORING\r\n");
    UART_Print("CMSIS DSP + NANOEDGE AI\r\n");
    UART_Print("SYSTEM READY\r\n");

    UART_Print("L = LEARN\r\n");
    UART_Print("R = RUNNING TEST\r\n");
    UART_Print("S = STOPPED TEST\r\n");
    UART_Print("M = MONITORING\r\n");
    UART_Print("Q/q = STOP SESSION\r\n");
    UART_Print("T = SENSOR TEST\r\n");
    UART_Print("O = OLED TEST\r\n");
    UART_Print("P = RPM SENSOR TEST\r\n");
    UART_Print("B = CSV BATCH\r\n");
    UART_Print("C = SINGLE RUNNING CSV\r\n");
    UART_Print("A = SINGLE STATIONARY CSV\r\n");

    while (1)
    {
        uint32_t previous_errors = uart_rx_errors;
        if (!UART_TryRead(&command)) {
            if (uart_rx_errors != previous_errors)
                UART_ReportErrors();
            HAL_Delay(1);
            continue;
        }

        if (command == 'L' ||
            command == 'R' ||
            command == 'S' ||
            command == 'M' ||
            command == 'A' ||
            command == 'B' ||
            command == 'C')
        {
            Run_Session((char)command);
        }
        else if (command == 'T')
        {
            Sensor_Test();
        }
        else if (command == 'O')
        {
            OLED_Test();
        }
        else if (command == 'P')
        {
            Motor_Stop();
            RPM_Reset();
            UART_Print("RPM SENSOR TEST: 10 SECONDS; Q TO STOP\r\n");

            /* Allow all ten one-second observations plus reporting time. */
            Session_Begin(RPM_TEST_MS + 2000U);
            for (uint8_t i = 0; i < 10U; i++) {
                char msg[80];
                if (!Wait_Checked(1000U))
                    break;

                RPM_Read();
                if (metrics.rpm_valid)
                    snprintf(msg, sizeof(msg), "SENSOR PULSES:%lu RPM:%lu\r\n",
                             (unsigned long)metrics.pulses,
                             (unsigned long)metrics.rpm);
                else
                    snprintf(msg, sizeof(msg), "SENSOR PULSES:%lu RPM:NA\r\n",
                             (unsigned long)metrics.pulses);
                UART_Print(msg);
                if (Safety_Check()) break;
            }
            Session_End();
            UART_Print("RPM SENSOR TEST: DONE\r\n");
        }
        else if (command == 'Q' || command == 'q')
        {
            Motor_Stop();
            UART_Print("STATUS: MOTOR ALREADY STOPPED\r\n");
        }
        else if (command != '\r' && command != '\n')
        {
            UART_Print("STATUS: UNKNOWN COMMAND\r\n");
        }
    }
}

/* ================= CLOCK ================= */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    if (HAL_PWREx_ControlVoltageScaling(
            PWR_REGULATOR_VOLTAGE_SCALE1)
            != HAL_OK)
        Error_Handler();

    HAL_PWR_EnableBkUpAccess();

    __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

    osc.OscillatorType =
        RCC_OSCILLATORTYPE_LSE |
        RCC_OSCILLATORTYPE_MSI;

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

    if (HAL_RCC_OscConfig(&osc) != HAL_OK)
        Error_Handler();

    clk.ClockType =
        RCC_CLOCKTYPE_HCLK |
        RCC_CLOCKTYPE_SYSCLK |
        RCC_CLOCKTYPE_PCLK1 |
        RCC_CLOCKTYPE_PCLK2;

    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;

    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(
            &clk,
            FLASH_LATENCY_4) != HAL_OK)
        Error_Handler();

    HAL_RCCEx_EnableMSIPLLMode();
}

/* ================= SPI INIT ================= */

static void MX_SPI1_Init(void)
{
    hspi1.Instance = SPI1;

    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;

    hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
    hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;

    hspi1.Init.NSS = SPI_NSS_SOFT;

    /* Clock code: MSI 4 MHz * 40 / 2 = 80 MHz SYSCLK, APB2 /1.
     * SPI1 SCK = PCLK2 / 256 = 312.5 kHz, nominal.
     * TODO: confirm PCLK2 and SCK against the .ioc and hardware. */
    hspi1.Init.BaudRatePrescaler =
        SPI_BAUDRATEPRESCALER_256;

    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;

    hspi1.Init.CRCCalculation =
        SPI_CRCCALCULATION_DISABLE;

    hspi1.Init.CRCPolynomial = 7;

    hspi1.Init.CRCLength =
        SPI_CRC_LENGTH_DATASIZE;

    hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;

    if (HAL_SPI_Init(&hspi1) != HAL_OK)
        Error_Handler();
}

/* ================= PWM TIMER ================= */

static void MX_TIM1_Init(void)
{
    TIM_ClockConfigTypeDef clock = {0};
    TIM_MasterConfigTypeDef master = {0};
    TIM_OC_InitTypeDef pwm = {0};
    TIM_BreakDeadTimeConfigTypeDef deadtime = {0};

    htim1.Instance = TIM1;

    /* APB2 /1: TIM1 clock = 80 MHz (nominal). PSC+1 = 20,
     * ARR+1 = 4000; PWM = 80 MHz / (20 * 4000) = 1 kHz. */
    htim1.Init.Prescaler = 19;
    htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim1.Init.Period = PWM_COUNTS - 1U;

    htim1.Init.ClockDivision =
        TIM_CLOCKDIVISION_DIV1;

    htim1.Init.RepetitionCounter = 0;

    htim1.Init.AutoReloadPreload =
        TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
        Error_Handler();

    clock.ClockSource = TIM_CLOCKSOURCE_INTERNAL;

    if (HAL_TIM_ConfigClockSource(
            &htim1, &clock) != HAL_OK)
        Error_Handler();

    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
        Error_Handler();

    master.MasterOutputTrigger = TIM_TRGO_RESET;
    master.MasterOutputTrigger2 = TIM_TRGO2_RESET;

    master.MasterSlaveMode =
        TIM_MASTERSLAVEMODE_DISABLE;

    if (HAL_TIMEx_MasterConfigSynchronization(
            &htim1, &master) != HAL_OK)
        Error_Handler();

    pwm.OCMode = TIM_OCMODE_PWM1;
    pwm.Pulse = 0;
    pwm.OCPolarity = TIM_OCPOLARITY_HIGH;
    pwm.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    pwm.OCFastMode = TIM_OCFAST_DISABLE;
    pwm.OCIdleState = TIM_OCIDLESTATE_RESET;
    pwm.OCNIdleState = TIM_OCNIDLESTATE_RESET;

    if (HAL_TIM_PWM_ConfigChannel(
            &htim1, &pwm,
            TIM_CHANNEL_1) != HAL_OK)
        Error_Handler();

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

    deadtime.AutomaticOutput =
        TIM_AUTOMATICOUTPUT_DISABLE;

    if (HAL_TIMEx_ConfigBreakDeadTime(
            &htim1, &deadtime) != HAL_OK)
        Error_Handler();

    HAL_TIM_MspPostInit(&htim1);
}

/* ================= RPM TIMER ================= */

static void MX_TIM2_Init(void)
{
    TIM_ClockConfigTypeDef clock = {0};
    TIM_MasterConfigTypeDef master = {0};
    TIM_IC_InitTypeDef input = {0};

    htim2.Instance = TIM2;

    /* APB1 /1: TIM2 clock = 80 MHz (nominal).
     * 80 MHz / (79+1) = 1 MHz, one counter tick = 1 us. */
    htim2.Init.Prescaler = 79;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 0xFFFFFFFFU;

    htim2.Init.ClockDivision =
        TIM_CLOCKDIVISION_DIV1;

    htim2.Init.AutoReloadPreload =
        TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
        Error_Handler();

    clock.ClockSource = TIM_CLOCKSOURCE_INTERNAL;

    if (HAL_TIM_ConfigClockSource(
            &htim2, &clock) != HAL_OK)
        Error_Handler();

    if (HAL_TIM_IC_Init(&htim2) != HAL_OK)
        Error_Handler();

    master.MasterOutputTrigger = TIM_TRGO_RESET;

    master.MasterSlaveMode =
        TIM_MASTERSLAVEMODE_DISABLE;

    if (HAL_TIMEx_MasterConfigSynchronization(
            &htim2, &master) != HAL_OK)
        Error_Handler();

    input.ICPolarity =
        TIM_INPUTCHANNELPOLARITY_RISING;

    input.ICSelection =
        TIM_ICSELECTION_DIRECTTI;

    input.ICPrescaler = TIM_ICPSC_DIV1;
    /* Existing ICFilter=8; CKD=DIV1, fDTS=80 MHz:
     * fSAMPLING=fDTS/8=10 MHz, N=6 consecutive samples (~0.6 us).
     * ICFilter=15 would be fDTS/32, N=8 (~3.2 us).
     * Preserve 8 for Phase 1; TODO verify in .ioc and review in Phase 3. */
    input.ICFilter = 8;

    if (HAL_TIM_IC_ConfigChannel(
            &htim2,
            &input,
            TIM_CHANNEL_1) != HAL_OK)
        Error_Handler();
}

/* ================= OLED I2C ================= */
static void MX_I2C1_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    RCC_PeriphCLKInitTypeDef clock = {0};

    oled_bus_ok = false;

    clock.PeriphClockSelection = RCC_PERIPHCLK_I2C1;
    clock.I2c1ClockSelection = RCC_I2C1CLKSOURCE_PCLK1;

    if (HAL_RCCEx_PeriphCLKConfig(&clock) != HAL_OK)
    {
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

    /* PCLK1 = 80 MHz nominal (TODO verify .ioc and measure SCL).
     * TIMINGR 0x00F12981: PRESC=0, SCLDEL=15, SDADEL=1,
     * SCLH=0x29 (41), SCLL=0x81 (129); tPRESC=12.5 ns.
     * Counter-only period = (42+130)*12.5 ns = 2.15 us (~465 kHz).
     * Actual period additionally includes synchronization, analog filter
     * and rise/fall delays. Do not claim measured 400 kHz from this value. */
    hi2c1.Init.Timing = 0x00F12981;

    hi2c1.Init.OwnAddress1 = 0;

    hi2c1.Init.AddressingMode =
        I2C_ADDRESSINGMODE_7BIT;

    hi2c1.Init.DualAddressMode =
        I2C_DUALADDRESS_DISABLE;

    hi2c1.Init.OwnAddress2 = 0;

    hi2c1.Init.OwnAddress2Masks =
        I2C_OA2_NOMASK;

    hi2c1.Init.GeneralCallMode =
        I2C_GENERALCALL_DISABLE;

    hi2c1.Init.NoStretchMode =
        I2C_NOSTRETCH_DISABLE;

    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    {
        UART_Print("I2C INIT FAILED\r\n");
        return;
    }

    if (HAL_I2CEx_ConfigAnalogFilter(
            &hi2c1,
            I2C_ANALOGFILTER_ENABLE) != HAL_OK)
        return;

    if (HAL_I2CEx_ConfigDigitalFilter(
            &hi2c1, 0) != HAL_OK)
        return;

    oled_bus_ok = true;

    UART_Print("I2C1 INITIALIZED\r\n");
}

/* ================= UART INIT ================= */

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

    huart2.Init.OneBitSampling =
        UART_ONE_BIT_SAMPLE_DISABLE;

    huart2.AdvancedInit.AdvFeatureInit =
        UART_ADVFEATURE_NO_INIT;

    if (HAL_UART_Init(&huart2) != HAL_OK)
        Error_Handler();
}

/* ================= GPIO INIT ================= */

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    HAL_GPIO_WritePin(
        CS_PORT, CS_PIN, GPIO_PIN_SET
    );

    HAL_GPIO_WritePin(
        GPIOB,
        GPIO_PIN_0 | GPIO_PIN_1 | LED_PIN,
        GPIO_PIN_RESET
    );

    gpio.Pin = CS_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(CS_PORT, &gpio);

    gpio.Pin =
        GPIO_PIN_0 | GPIO_PIN_1 | LED_PIN;

    HAL_GPIO_Init(GPIOB, &gpio);
}

/* ================= ERROR HANDLER ================= */

void Error_Handler(void)
{
    if (htim1.Instance == TIM1 && (RCC->APB2ENR & RCC_APB2ENR_TIM1EN))
    {
        __HAL_TIM_SET_COMPARE(
            &htim1,
            TIM_CHANNEL_1,
            0
        );

        TIM1->BDTR &= ~TIM_BDTR_MOE;
    }
    if (RCC->AHB2ENR & RCC_AHB2ENR_GPIOBEN)
        GPIOB->BSRR = (uint32_t)(GPIO_PIN_0 | GPIO_PIN_1) << 16;

    __disable_irq();

    while (1)
    {
    }
}

#ifdef USE_FULL_ASSERT

void assert_failed(
    uint8_t *file,
    uint32_t line)
{
    (void)file;
    (void)line;

    Error_Handler();
}

#endif

