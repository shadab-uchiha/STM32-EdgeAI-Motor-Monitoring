# STM32 Edge AI Motor Monitoring

Real-time DC motor condition monitoring on an **STM32L432KC (Nucleo-L432KC)** combining SPI vibration acquisition (**ADXL345**), hardware timer optical RPM sensing (**TCRT5000**), **CMSIS-DSP** RMS/FFT analysis, and on-device **ST NanoEdge AI Studio** anomaly detection (Library 67, IPCA).

> **Verification status:** Bench photos, the demo video, and [Hercules log](docs/Hercules_Test_Log.txt) were captured on the pre-refactor firmware snapshot. This branch fixes firmware bugs, reduces SRAM usage, adds host unit tests/CI, adds a clean circuit diagram, and organizes the repository into structured folders. Defaults stay compatible with Library 67 (`±4g`, `200 Hz`, `AI_DETREND_DC = 0`); re-flash and verify the refactored [firmware/main.c](firmware/main.c) on hardware before claiming updated bench numbers.

<p align="center">
  <img src="media/photos/prototype.webp" width="380" alt="STM32 motor monitoring prototype">&nbsp;&nbsp;
  <img src="media/photos/oled-monitoring.webp" width="340" alt="OLED displaying live motor metrics">
</p>

---

## Live Demo Video

Click the preview below to open or download the 90-second bench demo ([`media/demo/motor-demo.mp4`](media/demo/motor-demo.mp4) — live learning `L`, running test `R`, and stopped anomaly test `S` across a separate hardware run):

[![Click to view motor monitoring demo video](media/demo/demo-poster.jpg)](media/demo/motor-demo.mp4)

---

## Hardware & Circuit Diagram

![STM32L432KC Hardware Wiring Diagram](hardware/circuit-diagram.svg)

### Pinout Summary

| Peripheral | Signal | NUCLEO-L432KC Pin | Status |
|---|---|---|---|
| ADXL345 | `CS` | `D10` (`PA11`) | Confirmed in `firmware/main.c` |
| ADXL345 | `SCL / SCLK` | `A1` (`PA1`) | From wiring sketch* |
| ADXL345 | `SDA / SDI` (MOSI) | `D11` (`PB5`) | From wiring sketch* |
| ADXL345 | `SDO` (MISO) | `D12` (`PB4`) | From wiring sketch* |
| L298N | `IN1` / `IN2` | `D3` (`PB0`) / `D6` (`PB1`) | Confirmed in `firmware/main.c` |
| L298N | `ENA` (`TIM1_CH1` PWM) | `D9` (`PA8`) | From wiring sketch* (remove jumper) |
| TCRT5000 | `DO / OUT` (`TIM2_CH1` IC) | `A0` (`PA0`) | From wiring sketch* (`1 µs/tick`, `ICFilter=15`) |
| SSD1306 OLED | `SCL` / `SDA` (`I2C1`) | `D5` (`PB6`) / `D4` (`PB7`) | Confirmed in `firmware/main.c` (`0x3C`) |
| Status LED | `LD3` | `D13` (`PB3`) | Confirmed in `firmware/main.c` |
| PC Terminal | `USART2` (`115200 8N1`) | ST-LINK VCP (USB) | Confirmed in `firmware/main.c` |

*\*All starred pins are electrically valid STM32L432KC alternate-function assignments — double-check them and supply voltages (`3.3 V` TCRT5000 / motor supply) against your CubeMX `.ioc` before powering hardware.*

---

## Repository Structure

```text
├── firmware/                  # STM32L432KC C source & host-testable math
│   ├── main.c                 # Application, SPI/I2C/TIM/UART drivers & session loop
│   └── motor_math.h           # Median RPM, measured ODR, AC RMS, FFT, g/m/s² helpers
├── tests/
│   └── test_motor_math.c      # Strict C11 host unit tests (CI-verified)
├── nanoedge/                  # ST NanoEdge AI Studio artifacts
│   ├── NanoEdgeAI.h           # Generated API header (ST BSD-3 notice preserved)
│   ├── NanoEdgeAI_Library_67_Report.pdf
│   ├── benchmark.webp         # 6,944-library benchmark & confusion matrix
│   └── pipeline.webp          # Selected IPCA pipeline & learning curve
├── hardware/
│   └── circuit-diagram.svg    # Vector wiring diagram
├── media/
│   ├── demo/
│   │   ├── motor-demo.mp4     # 90s polished bench demonstration video
│   │   └── demo-poster.jpg    # Video preview thumbnail
│   └── photos/                # Bench setup, wiring, OLED & Hercules captures
├── docs/
│   ├── results.md             # Logged metrics, ODR analysis & known limitations
│   └── Hercules_Test_Log.txt  # Raw pre-refactor UART session output
├── .github/workflows/ci.yml   # Automated GCC + ASan/UBSan test workflow
├── .gitignore
└── LICENSE                    # MIT License (firmware/docs)
```

---

## Bench Results (Pre-Refactor Snapshot)

After 20 online learning windows on the STM32, two 5-window tests were recorded on the same board:

| Motor state | AC RMS (raw counts / ~g) | AI similarity | Result |
|---|---:|---:|---|
| Running (`5,694–6,230 RPM`) | `527.81–601.04` (~`2.06–2.34 g`) | `100%` | 5/5 `NORMAL` |
| Stopped | `2.30–9.78` (~`0.01–0.04 g`) | `0%` | 5/5 `ANOMALY` |

Full breakdown, raw UART output, and known failures: [docs/results.md](docs/results.md) · [docs/Hercules_Test_Log.txt](docs/Hercules_Test_Log.txt).

> **Scope note:** These tests prove **running vs. stopped** detection, not bearing wear or rotor unbalance classification. Because running RMS is ~240× larger than stopped RMS, a simple RMS threshold also separates those two states. Real rotating-fault captures are needed to show where Edge AI outperforms a threshold baseline.

---

## Edge AI Model (`nanoedge/`)

- **Tool:** ST NanoEdge AI Studio 5.3.0 (`NUCLEO-L432KC`, 64 KB RAM / 256 KB Flash)
- **Dataset:** 20 running + 20 stationary windows (256 samples × 3 axes = 768 floats/window)
- **Selected library:** **Library 67 (IPCA)** — Dimension Reduction: `Yes`, Detrend: `No`, STFT: `No`, Feature Extraction: `Yes`, Pooling: `Max Pool`, Min Learning Iterations: `10`
- **Studio estimates:** `100%` benchmark balanced accuracy across 6,944 libraries, `1.7 KB` library RAM (+ `3.1 KB` input buffer), `0.1 KB` Flash (see [benchmark.webp](nanoedge/benchmark.webp), [pipeline.webp](nanoedge/pipeline.webp), [PDF report](nanoedge/NanoEdgeAI_Library_67_Report.pdf))
- **Model persistence:** Learned state lives in RAM (re-run `L` after reset). `NanoEdgeAI.h` already exposes `neai_anomalydetection_get_knowledge()` / `set_knowledge()` for Flash storage with CRC32.

![NanoEdge AI Studio benchmark and confusion matrix](nanoedge/benchmark.webp)

---

## Key Engineering Findings & Firmware Improvements

1. **Measured ADXL345 ODR (~204.1 Hz vs. 200 Hz nominal):** Every logged window took `1254–1256 ms` for 256 samples instead of `1280 ms` (+2.1% RC rate, within ADXL345's ±10% spec). `firmware/main.c` scales FFT bins using measured window duration (`USE_MEASURED_SAMPLE_RATE = 1`), fixing the ~2% downward shift (`5,694 RPM` = `94.90 Hz` previously printed `92.97 Hz`).
2. **Nyquist & range limits:** At 200 Hz ODR (`100 Hz` Nyquist), `6,230 RPM` (`103.8 Hz`) crosses Nyquist, and `±4g` (`2.06–2.34 g` RMS + `~0.96 g` gravity) leaves tight headroom before clipping. Use `ADXL_RANGE_SEL = 2U/3U` (`±8g`/`±16g`) and `ADXL_BW_RATE_CFG = 0x0D/0x0E` (`800/1600 Hz`, SPI `/32` or `/16`) plus retraining for fault diagnosis.
3. **Gravity/tilt sensitivity (`Detrend: No`):** Raw XYZ values include DC gravity (`AI_DETREND_DC = 0` matches Library 67). Enable `AI_DETREND_DC = 1` when retraining to eliminate mount-angle sensitivity.
4. **RPM glitch filtering:** Switched to a 5-sample median (`rpm_from_periods`) plus `MIN_PULSE_PERIOD_US = 3500U` (~`17,143 RPM` max, blocking the `2,389 µs` / `25,115 RPM` spike), tracking `PULSES` (valid) vs. `RAWP` (raw).
5. **Non-blocking stop & bus recovery:** `Safety_Check()` uses `UART_FLAG_RXNE` + 0-timeout read (accepts `Q`/`q`), avoids mid-frame OLED tearing, scales `session_max_ms` by window count, and runs `ADXL345_RecoverBus()` (`OVR`/state reset) on SPI errors.
6. **SRAM optimization (`14.26 KB` → `8.00 KB` explicit static buffers — `6.25 KB` saved):** Removed the permanent `5,379 B` `csv[]` array (streaming row-by-row with a 32-byte buffer) and moved the `1,024 B` periodic Hann window to `const` Flash. *(Excludes NanoEdge library RAM ~`1.7 KB`, CMSIS-DSP instance, HAL handles, and stack.)*

---

## Serial Commands (`115200 8N1`, no flow control)

| Command | Action |
|---|---|
| `T` / `O` / `P` | ADXL345 test / OLED test / 10 s optical RPM test (stoppable with `Q`) |
| `L` | Learn 20 running windows (`AI: LEARNING COMPLETE`) |
| `R` / `S` / `M` | 5 running / 5 stopped / 20 running monitor windows |
| `Q` or `q` | Cooperative software stop (not a hardware E-stop) |
| `B` / `C` / `A` | Stream CSV: 20 running / 1 running / 1 stationary |

---

## Build & Test

### Host unit tests (GitHub Actions CI)
```bash
gcc -std=c11 -Wall -Wextra -Werror -Wshadow -Wconversion -Ifirmware tests/test_motor_math.c -lm -o test_motor_math && ./test_motor_math
```

### STM32CubeIDE build
1. Open your **NUCLEO-L432KC** CubeIDE project (`SPI1`, `I2C1`, `TIM1`, `TIM2`, `USART2`, CMSIS-DSP).
2. Export **Library 67** from NanoEdge AI Studio (`GNU Arm GCC`, hard-float ABI, standard enum/wchar size) and link `libneai.a`.
3. Copy `firmware/main.c` and `firmware/motor_math.h` (and `nanoedge/NanoEdgeAI.h` if needed), build, flash, and verify `T`, `O`, `P`, `L`, `R`, `S`, `M`, and `Q`.

---

## Next Steps (v2 Roadmap)

- [ ] Verify the 5 starred wiring pins and motor supply voltage against your `.ioc`, then commit `.ioc`, `main.h`, `stm32l4xx_it.c`, `stm32l4xx_hal_msp.c`, and `.map` Flash/RAM totals.
- [ ] Replace tape/foam mounts with rigid brackets and a clean 1-PPR target; cross-check RPM with a tachometer.
- [ ] Flash refactored `firmware/main.c`, capture clean raw `.txt` logs across 3+ power cycles, and re-test `Q` stop during ramp/capture/report.
- [ ] Collect a real rotating fault (e.g., small off-center mass) at `±8g`/`±16g` and `800–1600 Hz` with `AI_DETREND_DC = 1`, and evaluate on NanoEdge Step 4 **Validation** vs. an RMS threshold baseline.
- [ ] Enable `IWDG` watchdog and optional Flash persistence (`neai_anomalydetection_get_knowledge()` / `set_knowledge()`).
- [ ] Re-export the full NanoEdge Library 67 PDF (uncropped) and crop desktop clutter out of `nanoedge/benchmark.webp` and `media/photos/hercules-*.webp`.

## License

MIT License ([LICENSE](LICENSE)) — `nanoedge/NanoEdgeAI.h` retains STMicroelectronics' original BSD-3-Clause notice.

Author: **Mohamed Shadab Raza S**
