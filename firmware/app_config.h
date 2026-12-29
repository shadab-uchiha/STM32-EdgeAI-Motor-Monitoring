#ifndef APP_CONFIG_H
#define APP_CONFIG_H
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

#endif
