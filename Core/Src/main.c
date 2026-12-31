#include "main.h"
#include "NanoEdgeAI.h"
#include "arm_math.h"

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
#define MAX_RUN_TIME          55000U
#define MAX_ATTEMPTS          35U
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
static float fft_power[SAMPLE_COUNT / 2U];
static float hann_window[SAMPLE_COUNT];

static arm_rfft_fast_instance_f32 fft_instance;

static uint8_t oled_buffer[1024];

static char csv[SAMPLE_COUNT * 21U + 3U];

static uint16_t captured_samples;

static bool ai_ready = false;
static bool oled_ready = false;
static bool oled_bus_ok = false;

static volatile uint32_t previous_capture;
static volatile uint32_t rpm_period;
static volatile uint32_t last_pulse;
static volatile uint32_t pulse_count;

static volatile bool first_capture = true;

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

static void UART_Print(const char *text)
{
    HAL_UART_Transmit(
        &huart2,
        (uint8_t *)text,
        (uint16_t)strlen(text),
        1000
    );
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

    OLED_Update();
}

/* ================= RPM ================= */

void HAL_TIM_IC_CaptureCallback(
    TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM2 ||
        htim->Channel != HAL_TIM_ACTIVE_CHANNEL_1)
        return;

    uint32_t capture =
        HAL_TIM_ReadCapturedValue(
            htim, TIM_CHANNEL_1
        );

    uint32_t now = HAL_GetTick();

    if (first_capture ||
        (now - last_pulse >= RPM_TIMEOUT))
    {
        first_capture = false;
        rpm_period = 0;
    }
    else
    {
        uint32_t delta =
            capture - previous_capture;

        if (delta < 1000U)
            return;

        rpm_period = delta;
    }

    previous_capture = capture;
    last_pulse = now;
    pulse_count++;
}

static void RPM_Reset(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    rpm_period = 0;
    pulse_count = 0;
    previous_capture = 0;
    last_pulse = 0;
    first_capture = true;

    __set_PRIMASK(primask);
}

static void RPM_Read(void)
{
    uint32_t period;
    uint32_t last;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    period = rpm_period;
    last = last_pulse;
    metrics.pulses = pulse_count;

    __set_PRIMASK(primask);

    metrics.rpm_valid = false;
    metrics.rpm = 0;

    if (period != 0U &&
        HAL_GetTick() - last < RPM_TIMEOUT)
    {
        metrics.rpm =
            60000000U / period / PULSES_PER_REV;

        metrics.rpm_valid = true;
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

    if (result != HAL_OK)
        return 0;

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

static uint8_t ADXL345_Init(void)
{
    if (!ADXL345_Check(ADXL_DEVID, 0xE5))
        return 0;

    UART_Print("STATUS: ADXL345 ID=0xE5\r\n");

    if (!ADXL345_Write(ADXL_POWER_CTL, 0x00))
        return 0;

    if (!ADXL345_Write(ADXL_FIFO_CTL, 0x00))
        return 0;

    if (!ADXL345_Write(ADXL_DATA_FORMAT, 0x09))
        return 0;

    if (!ADXL345_Write(ADXL_BW_RATE, 0x0B))
        return 0;

    if (!ADXL345_Check(ADXL_DATA_FORMAT, 0x09))
        return 0;

    if (!ADXL345_Check(ADXL_BW_RATE, 0x0B))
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

    if (*x < -1024 || *x > 1023 ||
        *y < -1024 || *y > 1023 ||
        *z < -1024 || *z > 1023)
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

    char msg[80];

    captured_samples = 0;

    if (!ADXL345_Check(ADXL_DEVID, 0xE5))
        return 0;

    if (!ADXL345_Check(ADXL_DATA_FORMAT, 0x09))
        return 0;

    if (!ADXL345_Check(ADXL_BW_RATE, 0x0B))
        return 0;

    if (!ADXL345_Write(ADXL_POWER_CTL, 0x00))
        return 0;

    if (!ADXL345_Write(ADXL_FIFO_CTL, 0x00))
        return 0;

    if (!ADXL345_Write(ADXL_FIFO_CTL, 0x90))
        return 0;

    if (!ADXL345_Check(ADXL_FIFO_CTL, 0x90))
        return 0;

    if (!ADXL345_Write(ADXL_POWER_CTL, 0x08))
        return 0;

    if (!ADXL345_Check(ADXL_POWER_CTL, 0x08))
        return 0;

    start = HAL_GetTick();

    while (captured_samples < SAMPLE_COUNT)
    {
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

        if (entries >= 32U)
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

            captured_samples++;
            entries--;
        }
    }

    elapsed = HAL_GetTick() - start;

    if (!ADXL345_Check(ADXL_DEVID, 0xE5))
        return 0;

    if (!ADXL345_Check(ADXL_DATA_FORMAT, 0x09))
        return 0;

    if (!ADXL345_Check(ADXL_BW_RATE, 0x0B))
        return 0;

    if (!ADXL345_Check(ADXL_POWER_CTL, 0x08))
        return 0;

    if (!ADXL345_Check(ADXL_FIFO_CTL, 0x90))
        return 0;

    if (elapsed < 1100U || elapsed > 1500U)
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

    return 1;
}

static uint8_t Capture_Window(void)
{
    uint8_t result = ADXL345_Capture();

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

static void Motor_Run(void)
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
        HAL_Delay(15);
    }

    Motor_SetSpeed(PWM_DUTY);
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

    for (uint16_t i = 0; i < SAMPLE_COUNT; i++)
    {
        hann_window[i] =
            0.5f *
            (1.0f - cosf(
                6.28318530718f * i /
                (SAMPLE_COUNT - 1U)
            ));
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

    for (uint16_t k = 1;
         k < SAMPLE_COUNT / 2U;
         k++)
    {
        float real = fft_output[2U * k];

        float imag =
            fft_output[2U * k + 1U];

        fft_power[k] +=
            real * real + imag * imag;
    }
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
         k < SAMPLE_COUNT / 2U;
         k++)
    {
        if (fft_power[k] > max_power)
        {
            max_power = fft_power[k];
            peak_bin = k;
        }
    }

    return ((float)peak_bin * SAMPLE_RATE) /
        SAMPLE_COUNT;
}

/* ================= AI INPUT ================= */

static void Fill_AI_Buffer(void)
{
    for (uint16_t i = 0; i < SAMPLE_COUNT; i++)
    {
        input_signal[3U * i] =
            (float)buffer_x[i];

        input_signal[3U * i + 1U] =
            (float)buffer_y[i];

        input_signal[3U * i + 2U] =
            (float)buffer_z[i];
    }
}

static uint8_t NanoEdge_SendBuffer(void)
{
    size_t pos = 0;

    if (captured_samples != SAMPLE_COUNT)
        return 0;

    for (uint16_t i = 0; i < SAMPLE_COUNT; i++)
    {
        int n = snprintf(
            csv + pos,
            sizeof(csv) - pos,
            "%s%d,%d,%d",
            i ? "," : "",
            (int)buffer_x[i],
            (int)buffer_y[i],
            (int)buffer_z[i]
        );

        if (n < 0 ||
            (size_t)n >= sizeof(csv) - pos)
            return 0;

        pos += n;
    }

    if (pos + 2U >= sizeof(csv))
        return 0;

    csv[pos++] = '\r';
    csv[pos++] = '\n';

    return HAL_UART_Transmit(
        &huart2,
        (uint8_t *)csv,
        (uint16_t)pos,
        2000
    ) == HAL_OK;
}

/* ================= UART RESULTS ================= */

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

static bool Stop_Requested(void)
{
    uint8_t command;

    if (HAL_UART_Receive(
            &huart2, &command, 1, 1) == HAL_OK)
    {
        return command == 'Q';
    }

    __HAL_UART_CLEAR_OREFLAG(&huart2);
    __HAL_UART_CLEAR_NEFLAG(&huart2);
    __HAL_UART_CLEAR_FEFLAG(&huart2);

    return false;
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

    uint32_t start_time;

    enum neai_state state;

    char msg[120];

    const char *result = "NO VALID DATA";

    Motor_Stop();

    memset(&metrics, 0, sizeof(metrics));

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

    if (!ADXL345_Init())
    {
        UART_Print("STATUS: SENSOR INIT FAILED\r\n");

        if (mode == 'B')
            UART_Print("BATCH END\r\n");

        return;
    }

    if (!oled_ready)
        OLED_Init();

    OLED_Clear();
    OLED_Print(0, "MOTOR EDGE AI");
    OLED_Print(3, "STABILIZING");

    OLED_Update();

    RPM_Reset();

    start_time = HAL_GetTick();

    if (motor_on)
    {
        UART_Print("STATUS: MOTOR ON\r\n");
        Motor_Run();
    }
    else
    {
        UART_Print("STATUS: MOTOR OFF\r\n");
    }

    HAL_GPIO_WritePin(
        LED_PORT, LED_PIN, GPIO_PIN_SET
    );

    HAL_Delay(SETTLE_TIME);

    UART_Print("STATUS: CAPTURE START\r\n");

    while (valid < target &&
           attempts < MAX_ATTEMPTS &&
           errors < MAX_ERRORS)
    {
        if (HAL_GetTick() - start_time >= MAX_RUN_TIME)
        {
            UART_Print("STATUS: TIME LIMIT\r\n");
            break;
        }

        if (Stop_Requested())
        {
            UART_Print("STATUS: USER STOP\r\n");
            break;
        }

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
            errors++;

            UART_Print(
                "STATUS: INVALID WINDOW DISCARDED\r\n"
            );

            if (errors >= MAX_ERRORS)
                break;

            HAL_Delay(200);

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

        if (Stop_Requested())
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

            HAL_Delay(100);

            continue;
        }

        RPM_Read();

        float rms = Calculate_RMS();

        metrics.rms100 =
            (uint32_t)(rms * 100.0f + 0.5f);

        metrics.fft_valid = rms >= 5.0f;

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

        Fill_AI_Buffer();

        if (mode == 'L')
        {
            if (rms < MIN_LEARNING_RMS)
            {
                quiet_windows++;

                UART_Print(
                    "AI: LOW VIBRATION - CHECK MOTOR\r\n"
                );

                if (quiet_windows >= 3U)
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

        HAL_Delay(100);
    }

    Motor_Stop();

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
    UART_Print("Q = STOP SESSION\r\n");
    UART_Print("T = SENSOR TEST\r\n");
    UART_Print("O = OLED TEST\r\n");
    UART_Print("P = RPM SENSOR TEST\r\n");
    UART_Print("B = CSV BATCH\r\n");
    UART_Print("C = SINGLE RUNNING CSV\r\n");
    UART_Print("A = SINGLE STATIONARY CSV\r\n");

    while (1)
    {
        if (HAL_UART_Receive(
                &huart2,
                &command,
                1,
                100) != HAL_OK)
        {
            __HAL_UART_CLEAR_OREFLAG(&huart2);
            __HAL_UART_CLEAR_NEFLAG(&huart2);
            __HAL_UART_CLEAR_FEFLAG(&huart2);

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

            UART_Print(
                "RPM SENSOR TEST: 10 SECONDS\r\n"
            );

            for (uint8_t i = 0; i < 10U; i++)
            {
                char msg[60];

                HAL_Delay(1000);

                RPM_Read();

                snprintf(
                    msg, sizeof(msg),
                    "SENSOR PULSES:%lu\r\n",
                    (unsigned long)metrics.pulses
                );

                UART_Print(msg);
            }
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

    HAL_GPIO_Init(GPIOB, &gpio);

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
    if (htim1.Instance == TIM1)
    {
        __HAL_TIM_SET_COMPARE(
            &htim1,
            TIM_CHANNEL_1,
            0
        );

        TIM1->BDTR &= ~TIM_BDTR_MOE;
    }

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
