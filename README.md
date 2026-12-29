# STM32 motor monitoring with Edge AI

**Revised source status:** The firmware below includes additional capture validation, median RPM filtering and cooperative session stopping. These source changes have not yet been flashed and verified on the physical prototype. The original bench evidence remains unchanged.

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

The 256-point FFT has a nominal 0.78125 Hz bin spacing and a 100 Hz Nyquist limit. It shows the strongest in-band vibration frequency. The optical sensor measures shaft speed separately using a median of recent pulse periods. RPM is unavailable until at least three periods are captured. Frequencies beyond the 100 Hz Nyquist limit may alias; a higher sensor rate and newly trained model would be needed for higher-frequency fault detection. NanoEdge AI uses interleaved raw XYZ samples and labels similarity scores of 70% or higher as normal. Similarity is not classification probability. Learning requires detectable speed and sufficient vibration.

## Try it on the configured board

Open Hercules at 115200 baud, 8N1 with handshake off. Send one uppercase letter at a time and wait for each test to finish. Press Q to request an early stop. This is a cooperative software stop, not a hardware emergency stop. The running tests start the motor automatically.

| Command | Action |
|---|---|
| `T` / `O` | Check accelerometer / OLED |
| `L` | Learn 20 running windows. Wait for AI LEARNING COMPLETE |
| `R` | Test five running windows |
| `S` | Test five stationary windows |
| `M` | Monitor 20 running windows |
| `Q` | Request stop during a session |
| `P` | Optical pulse test (motor off) |
| `B` / `C` / `A` | Collect running batch / single running / single stationary CSV |

## Engineering notes

Sensor reads failed intermittently when the motor ran. I moved the accelerometer from I2C to SPI and added configuration checks, rejected bad windows and limited retries. In one running batch, the firmware accepted 20 of 27 attempts. The stationary batch passed 20 of 20.

**Source scope** — [main.c](main.c) is the application source recovered from a formatted code export. Building requires the matching CubeIDE project, HAL peripheral support, startup and interrupt files, CMSIS-DSP and generated NanoEdge AI library. The [generated NanoEdge AI header](NanoEdgeAI.h) is included with the original ST copyright notice. Export Library 67 for NUCLEO-L432KC using GNU Arm GCC, hard-float ABI, standard enum size and standard wchar size. The binary library and complete CubeIDE project are required separately. Copy both main.c and motor_math.h into the project. This application uses HAL and a sequential command loop, not FreeRTOS. The revised snapshot has not been independently rebuilt.

## Explain it in an interview

The accelerometer records 256 XYZ samples. The firmware removes the mean and calculates RMS vibration and a windowed FFT. A timer input-capture interrupt measures time between optical pulses; median filtering reduces isolated RPM errors. The trained NanoEdge model calculates similarity to running-motor vibration. A stopped motor is the demonstrated anomaly, not a diagnosed bearing fault.

## Validation before using the revised firmware

- Host: `gcc -std=c11 -Wall -Wextra -Werror test_motor_math.c -o test_motor_math && ./test_motor_math`.
- Board: compare RPM against a tachometer, verify one reflective mark per revolution, and test Q during ramp, capture and reporting.
- Test repeated motor starts, different speeds and mounting positions; report failed windows as well as successful runs.
- Capture genuine known rotating faults separately before claiming condition/fault detection.
- Record linker map, RAM/flash use and full CubeIDE build output. Do not treat the historical test counts as measurements of this revised source.

All vibration RMS values are uncalibrated accelerometer counts, not acceleration in m/s². The model is learned in RAM; after reset, run L again. Use a current-limited motor supply and a physical disconnect for bench testing.

Mohamed Shadab Raza S

