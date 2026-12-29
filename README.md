# STM32 motor monitoring with Edge AI

**Revised source status:** Phase 1 improves UART stop handling, OLED frame updates, SPI recovery, memory use and DSP reporting. The board test and complete STM32CubeIDE build remain pending. The original bench evidence below is historical, not a result from Phase 1.

Can a small microcontroller tell when a motor has stopped from vibration alone? This prototype learns the vibration of a running DC motor and flags a stationary motor as an anomaly. The STM32L432KC runs the model locally and displays speed, vibration and the result on an OLED.

[Embedded C](main.c) · [UART test results](results.md) · [Hercules log](Hercules_Test_Log.txt) · [NanoEdge benchmark](benchmark.webp) · [Learning curve](pipeline.webp)

<img src="prototype.webp" width="340" alt="Motor, optical pickup, L298N driver and STM32 prototype with OLED"> <img src="oled-monitoring.webp" width="340" alt="OLED displaying motor condition metrics">

## What happened on the bench

After 20 learning windows, I ran two five-window tests on the same board.

| Motor state | Vibration RMS, raw counts | AI similarity | Result |
|---|---:|---:|---|
| Running | 527.81–601.04 | 100% | 5/5 normal |
| Stopped | 2.30–9.78 | 0% | 5/5 anomaly |

These scores describe one successful session. The tests cover running and stopped states. Detecting bearing wear or imbalance would need additional data from rotating motors with known faults.

## Edge AI evidence

Library 67 (IPCA) was selected after benchmarking 6,944 libraries on 20 normal and 20 stationary vibration windows. NanoEdge AI Studio reported 100% benchmark balanced accuracy with 1.7 KB estimated library RAM and a 3.1 KB input buffer. The live test above was performed on the STM32.

![NanoEdge AI Studio benchmark and confusion matrix](benchmark.webp)

[Learning curve](pipeline.webp) · [Original library report (PDF)](NanoEdgeAI_Library_67_Report.pdf) · [Recorded bench photos and results](results.md)

## Hardware

```mermaid
flowchart LR
    V[ADXL345 accelerometer] -->|SPI| MCU[STM32L432KC]
    T[TCRT5000 speed sensor] -->|TIM2| MCU
    MCU -->|PWM and GPIO| D[L298N] --> M[DC motor]
    MCU -->|I2C| O[SSD1306 OLED]
    MCU <-->|UART| PC[Hercules terminal]
```

## How the firmware works

```mermaid
flowchart TD
    A[Capture 256 XYZ samples at 200 Hz] --> B{Valid window?}
    B -->|No| C[Discard and retry within limits] --> A
    B -->|Yes| D[Compute RMS and FFT]
    B -->|Yes| E[Interleave 768 raw values]
    E --> F[NanoEdge AI learns or scores vibration]
    F --> G[OLED and UART]
    D --> G
    H[Measure RPM from pulse timing] --> G
```

The 256-point FFT has a nominal 0.78125 Hz bin spacing and a 100 Hz Nyquist limit. Peak frequency now uses the effective rate estimated from the first and last FIFO sample-read timestamps; the estimate is not a calibrated ODR measurement. It shows the strongest in-band vibration frequency. The optical sensor measures shaft speed separately using a median of recent pulse periods. RPM is unavailable until at least three periods are captured. Frequencies beyond the 100 Hz Nyquist limit may alias; a higher sensor rate and newly trained model would be needed for higher-frequency fault detection. NanoEdge AI uses interleaved raw XYZ samples and labels similarity scores of 70% or higher as normal. Similarity is not classification probability. Learning requires detectable speed and sufficient vibration.

## Try it on the configured board

Open Hercules at 115200 baud, 8N1 with handshake off. Send one uppercase letter at a time and wait for each test to finish. Press Q or q to request an early stop. Other non-newline commands received during a session are rejected and counted, with a UART summary at the end; resend them when idle. This is a cooperative software stop, not a hardware emergency stop. The running tests start the motor automatically.

| Command | Action |
|---|---|
| `T` / `O` | Check accelerometer / OLED |
| `L` | Learn 20 running windows. Wait for AI LEARNING COMPLETE |
| `R` | Test five running windows |
| `S` | Test five stationary windows |
| `M` | Monitor 20 running windows |
| `Q` / `q` | Request stop during a session |
| `P` | Optical pulse/RPM test (motor off), Q/q to stop |
| `B` / `C` / `A` | Collect running batch / single running / single stationary CSV |

## Engineering notes

Sensor reads failed intermittently when the motor ran. I moved the accelerometer from I2C to SPI and added configuration checks, rejected bad windows and limited retries. In one running batch, the firmware accepted 20 of 27 attempts. The stationary batch passed 20 of 20.

**Source scope** — [main.c](main.c) is the application source recovered from a formatted code export. Building requires the matching CubeIDE project, HAL peripheral support, startup and interrupt files, CMSIS-DSP and generated NanoEdge AI library. The [generated NanoEdge AI header](NanoEdgeAI.h) is included with the original ST copyright notice. Export Library 67 for NUCLEO-L432KC using GNU Arm GCC, hard-float ABI, standard enum size and standard wchar size. The binary library and complete CubeIDE project are required separately. Copy both main.c and motor_math.h into the project. This application uses HAL and a sequential command loop, not FreeRTOS. The revised snapshot has not been independently rebuilt.

## Explain it in an interview

The accelerometer records 256 XYZ samples. The firmware removes the mean and calculates RMS vibration and a windowed FFT. A timer input-capture interrupt measures time between optical pulses; median filtering reduces isolated RPM errors. The trained NanoEdge model calculates similarity to running-motor vibration. A stopped motor is the demonstrated anomaly, not a diagnosed bearing fault.

## Phase 1 regression notes

- Library 67 format is unchanged: 200 Hz nominal ODR (BW_RATE 0x0B), FULL_RES ±4 g (DATA_FORMAT 0x09), 256 XYZ samples, raw interleaved input with AI_DETREND_DC=0. CSV stays one line per window with 768 integers; a Q/q stops the motor at the next poll and finishes an already captured CSV line. Discard incomplete rows or rows without a SAVED status. No retraining or ODR changes in this phase.
- OLED transfers finish the full eight-page frame before checking stop again. UART remains a cooperative software stop, not an emergency stop; SPI, OLED, AI and TX can delay polling. UART receive errors cause a conservative stop. Use a physical disconnect and a current-limited supply, and do not run the motor unattended.
- Session time budget is 7,000 ms + 4,700 ms × (target + 15 retry attempts). For a 20-window job that is 171,500 ms maximum software budget; actual execution can be shorter and blocking operations can delay the check. Check motor temperature and stop immediately if necessary.
- Source-level static buffer reduction: 5,379-byte CSV array removed in favor of a 32-byte local formatting buffer; 1,024-byte Hann table made const (expected Flash placement). Exact RAM and Flash totals and stack high-water mark: TODO verify using target linker map and build.
- Nominal clock math from the source: PCLK1/PCLK2 = 80 MHz, SPI1 /256 = 312.5 kHz, TIM1 PWM = 1 kHz and TIM2 counter = 1 MHz. I2C1 timing 0x00F12981 gives a 2.15 µs counter-only SCL period before analog/filter/synchronization delays; actual SCL speed is unmeasured. TIM2 ICFilter remains 8 (the current source), rather than changing to 15. TODO verify the actual .ioc, MSP pin mappings, measured clocks and input filter.
- Datasheet references: [ADXL345](https://www.analog.com/media/en/technical-documentation/data-sheets/adxl345.pdf), [STM32L4 RM0394](https://www.st.com/resource/en/reference_manual/rm0394-stm32l41xxx42xxx43xxx44xxx45xxx46xxx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf).
- **Phase 1 board gate (all TODO):** Q and q during ramp, settling, capture, reporting and P; verify no half-updated OLED on stop; compare CSV field count/ordering; test sensor failure/recovery with motor stopped; L/R/S with Library 67; 20-window B/M/L and retries; record build, .map, and actual sample timing. Do not proceed to 800 Hz until these pass.

## Validation before using the revised firmware

- Host: `gcc -std=c11 -Wall -Wextra -Werror test_motor_math.c -o test_motor_math && ./test_motor_math`.
- Board: compare RPM against a tachometer, verify one reflective mark per revolution, and test Q during ramp, capture and reporting.
- Test repeated motor starts, different speeds and mounting positions; report failed windows as well as successful runs.
- Capture genuine known rotating faults separately before claiming condition/fault detection.
- Record linker map, RAM/flash use and full CubeIDE build output. Do not treat the historical test counts as measurements of this revised source.

RMS remains in raw counts (LSB) for the AI learning threshold. Additional UART units estimate g and m/s² using the nominal 3.9 mg/LSB sensitivity; these are not calibrated acceleration measurements. The model is learned in RAM; after reset, run L again. Use a current-limited motor supply and a physical disconnect for bench testing.

Mohamed Shadab Raza S

