# STM32 Edge AI Motor Monitoring

Real-time DC motor condition monitoring on an **STM32L432KC (Nucleo-L432KC)** combining SPI vibration acquisition (**ADXL345**), hardware timer optical RPM sensing (**TCRT5000**), **CMSIS-DSP** RMS/FFT analysis, and on-device **ST NanoEdge AI Studio** anomaly detection (Library 67, IPCA).

> **Verification status:** Original bench evidence ([Hercules log](Hercules_Test_Log.txt), [bench results](results.md), [OLED photo](oled-monitoring.webp)) was captured on the pre-refactor firmware snapshot. This branch fixes firmware bugs, reduces SRAM usage, adds host unit tests and CI, and keeps defaults compatible with Library 67 (`±4g`, `200 Hz`, `AI_DETREND_DC = 0`). The refactored `main.c` still needs to be rebuilt in STM32CubeIDE and re-verified on the physical board.

![Motor, optical pickup, L298N driver and STM32 prototype](prototype.webp) ![OLED displaying motor condition metrics](oled-monitoring.webp)

---

## Bench Results (Pre-Refactor Snapshot)

After 20 online learning windows on the STM32, two 5-window tests were recorded on the same board:

| Motor state | AC RMS (raw counts / ~g) | AI similarity | Classification |
|---|---:|---:|---|
| Running (~5,694–6,230 RPM) | `527.81–601.04` (~`2.06–2.34 g`) | `100%` | 5/5 `NORMAL` |
| Stopped | `2.30–9.78` (~`0.01–0.04 g`) | `0%` | 5/5 `ANOMALY` |

Full session log and limitations: [results.md](results.md) · [Hercules_Test_Log.txt](Hercules_Test_Log.txt).

> **Scope note:** These bench tests demonstrate **running vs. stopped** detection, not bearing wear or rotor imbalance classification. Because running RMS is ~240× larger than stopped RMS, a simple RMS threshold also separates these two states. Real rotating-fault data (e.g., controlled rotor unbalance) is required to demonstrate where Edge AI outperforms a threshold baseline.

---

## Edge AI Model

- **Tool:** ST NanoEdge AI Studio 5.3.0 (`NUCLEO-L432KC`, 64 KB RAM / 256 KB Flash)
- **Dataset:** 20 running windows (`regular_spi_20261227_193922.csv`) + 20 stationary windows (`stationary_spi_20261227_194310.csv`), 256 samples × 3 axes = 768 floats/window
- **Selected library:** **Library 67 (IPCA)** — Dimension Reduction: `Yes`, Detrend: `No`, STFT: `No`, Feature Extraction: `Yes`, Pooling: `Max Pool`, Min Learning Iterations: `10`
- **Studio estimates:** `100%` benchmark balanced accuracy across 6,944 candidates, `1.7 KB` library RAM (+ `3.1 KB` input buffer), `0.1 KB` Flash (see [benchmark.webp](benchmark.webp), [pipeline.webp](pipeline.webp), and [NanoEdgeAI_Library_67_Report.pdf](NanoEdgeAI_Library_67_Report.pdf))
- **Model persistence:** Learned knowledge currently lives in RAM (re-run `L` after reset). `NanoEdgeAI.h` already exposes `neai_anomalydetection_get_knowledge()` / `set_knowledge()` for storing the blob in a reserved STM32L4 Flash page with header + CRC32.

![NanoEdge AI Studio benchmark and confusion matrix](benchmark.webp)

---

## Architecture & Hardware

```mermaid
flowchart LR
    V[ADXL345 accelerometer] -->|SPI1 Mode 3| MCU[STM32L432KC @ 80 MHz]
    T[TCRT5000 optical pickup] -->|TIM2_CH1 IC 1 us/tick| MCU
    MCU -->|TIM1_CH1 1 kHz PWM + PB0/PB1| D[L298N] --> M[DC motor]
    MCU -->|I2C1| O[SSD1306 OLED]
    MCU <-->|USART2 115200 8N1| PC[Hercules terminal]
```

### Pinout

| Peripheral | Signal | STM32L432KC Pin | Notes |
|---|---|---|---|
| ADXL345 | CS | `PA11` | Software NSS (`main.c`) |
| ADXL345 | SCK / MISO / MOSI | *TBD — verify in `.ioc`* | SPI1 Mode 3, `312.5 kHz` (`APB2 / 256`) |
| L298N | IN1 / IN2 | `PB0` / `PB1` | Direction GPIO (`main.c`) |
| L298N | ENA (PWM) | *TBD — verify in `.ioc`* | `TIM1_CH1`, `1 kHz` PWM |
| TCRT5000 | DO | *TBD — verify in `.ioc`* | `TIM2_CH1` IC, `1 MHz` (`1 µs/tick`), `ICFilter=15` |
| SSD1306 | SCL / SDA | `PB6` / `PB7` | `I2C1`, `AF4`, `0x3C` (7-bit) |
| Status | LED | `PB3` | Onboard LD3 (`main.c`) |
| Terminal | TX / RX | *TBD — verify in `.ioc`* | `USART2`, `115200 8N1` |

---

## Key Engineering Findings & Tradeoffs

1. **Measured ADXL345 ODR vs. nominal 200 Hz:** Every logged window captured 256 samples in `1254–1256 ms` instead of `1280 ms` — an actual internal RC rate of **`~204.1 Hz` (+2.1%)**, within ADXL345's ±10% spec. The refactored firmware scales FFT bins using the measured window duration (`USE_MEASURED_SAMPLE_RATE = 1`), removing the ~2% downward frequency shift (e.g., `5,694 RPM` = `94.90 Hz` previously printed `92.97 Hz`).
2. **Nyquist limit (100 Hz) vs. shaft speed (~104 Hz):** At 200 Hz ODR, a `6,230 RPM` (`103.8 Hz`) shaft crosses Nyquist, and 2×/3× harmonics or bearing defects are unobservable. Upgrading `ADXL_BW_RATE_CFG` to `0x0D` (`800 Hz`) or `0x0E` (`1600 Hz`) with SPI prescaler `/32` (`2.5 MHz`) or `/16` (`5 MHz`) plus retraining resolves 1×–3× harmonics.
3. **`±4g` range headroom:** Library 67 uses `DATA_FORMAT = 0x09` (`±4g`, `-1024..1023`). Healthy running RMS is `2.06–2.34 g` (~`3.3 g` sine peak) plus `~0.96 g` static gravity, leaving little margin before clipping. Fault/shock testing should use `ADXL_RANGE_SEL = 2U` (`±8g`) or `3U` (`±16g`) and retrain.
4. **Gravity/tilt sensitivity (`Detrend: No`):** Library 67 receives raw interleaved XYZ values including DC gravity (`AI_DETREND_DC = 0`). Remounting or tilting the sensor can shift the baseline vector and cause false anomalies (a likely contributor to the earlier failed session in `results.md`). Enable `AI_DETREND_DC = 1` when retraining.
5. **SPI migration & bus recovery:** Moving ADXL345 from I2C to SPI eliminated motor-induced bus lockups. Bad windows are discarded with bounded retries and `SPI1` `OVR`/state recovery (`ADXL345_RecoverBus()`).
6. **RPM filtering:** Switched from raw edge timing to a 5-sample median (`rpm_from_periods` in [motor_math.h](motor_math.h)) plus a tighter `MIN_PULSE_PERIOD_US = 3500U` (~`17,143 RPM` max) to reject glitches like the logged `2,389 µs` (`25,115 RPM`) spike. Separate `PULSES` (valid) and `RAWP` (raw) counters expose sensor noise.
7. **SRAM optimization:** Removing the `5,379 B` static CSV buffer (streaming row-by-row with a 32-byte chunk buffer) and moving the `1,024 B` periodic Hann window to Flash cuts explicit static buffers from **`14.26 KB` → `8.00 KB`** (**6.25 KB saved**, ~9.8% of the STM32L432KC's 64 KB SRAM).

| Explicit Static Buffer | Before | After |
|---|---:|---:|
| `csv[]` | `5,379 B` | `0 B` (streamed) |
| `hann_window[]` | `1,024 B` | `0 B` (`const` Flash) |
| `input_signal[]` | `3,072 B` | `3,072 B` |
| `buffer_x/y/z[]` | `1,536 B` | `1,536 B` |
| `fft_input[]` + `fft_output[]` | `2,048 B` | `2,048 B` |
| `fft_power[]` | `516 B` | `516 B` |
| `oled_buffer[]` | `1,024 B` | `1,024 B` |
| **Total explicit static RAM** | **`14,599 B` (`14.26 KB`)** | **`8,196 B` (`8.00 KB`)** |

*(Excludes NanoEdge AI library RAM ~`1.7 KB`, CMSIS-DSP instance, HAL handles, and stack — record final `.map` totals after CubeIDE build.)*

---

## Serial Commands (`115200 8N1`, no flow control)

| Command | Action |
|---|---|
| `T` / `O` / `P` | ADXL345 test / OLED test / 10 s optical RPM test (stoppable with `Q`) |
| `L` | Learn 20 running windows (wait for `AI: LEARNING COMPLETE`) |
| `R` / `S` / `M` | 5 running windows / 5 stopped windows / 20 running monitor windows |
| `Q` or `q` | Cooperative software stop (not a hardware emergency stop) |
| `B` / `C` / `A` | Stream CSV: 20 running / 1 running / 1 stationary |

---

## Build, Test & Reproducibility

### Host unit tests (CI-verified)
```bash
gcc -std=c11 -Wall -Wextra -Werror -Wshadow -Wconversion test_motor_math.c -lm -o test_motor_math && ./test_motor_math
```
Covers `rpm_from_periods()` (NULL, window sizes `0–6`, even averaging, rounding, `2389 µs` single glitch, burst-glitch limitation, extremes), `motor_effective_sample_rate()`, `motor_counts_to_g()` / `ms2()`, `motor_ac_rms_3axis()`, and `motor_fft_peak_hz()`.

### STM32CubeIDE build requirements
This repo stores application sources ([main.c](main.c), [motor_math.h](motor_math.h), [NanoEdgeAI.h](NanoEdgeAI.h)) rather than the full generated CubeIDE project. To build on target:
1. Create/open the matching **NUCLEO-L432KC** CubeIDE project with HAL (`SPI1`, `I2C1`, `TIM1`, `TIM2`, `USART2`), CMSIS-DSP, startup, linker script, and interrupt files.
2. Export **Library 67** from NanoEdge AI Studio (`GNU Arm GCC`, hard-float ABI, standard enum/wchar size) and link `libneai.a`.
3. Copy `main.c` and `motor_math.h` into the project, build, flash, and verify `T`, `O`, `P`, `L`, `R`, `S`, `M`, and `Q`.

---

## Next Steps Before Claiming v2

- [ ] Commit CubeIDE `.ioc`, `main.h`, `stm32l4xx_it.c`, `stm32l4xx_hal_msp.c`, and `.map` Flash/RAM summary; fill the 4 pinout rows above.
- [ ] Replace tape/foam mounts with rigid sensor/TCRT5000 brackets and a crisp 1-PPR reflective target; verify RPM against an independent tachometer.
- [ ] Flash refactored `main.c`, save clean raw Hercules `.txt` logs across 3+ power cycles, and re-run `Q` stop tests during ramp/capture/report.
- [ ] Re-test with `±8g`/`±16g`, `800–1600 Hz` ODR, `AI_DETREND_DC = 1`, a real rotating fault (e.g., small off-center mass), and NanoEdge Step 4 **Validation** compared against an RMS-threshold baseline.
- [ ] Enable `IWDG` hardware watchdog and optional Flash knowledge persistence.
- [ ] Crop desktop clutter out of screenshots and re-export the full NanoEdge Library 67 PDF.

## License

MIT License ([LICENSE](LICENSE)) — `NanoEdgeAI.h` retains STMicroelectronics' original BSD-3-Clause notice.

Author: **Mohamed Shadab Raza S**
