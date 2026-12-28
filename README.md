# STM32 motor monitoring with Edge AI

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

The 256-point FFT has a nominal 0.78125 Hz bin spacing and a 100 Hz Nyquist limit. It shows the strongest in-band vibration frequency. The optical sensor measures shaft speed separately. NanoEdge AI uses raw XYZ samples and labels similarity scores of 70% or higher as normal.

## Try it on the configured board

Open Hercules at 115200 baud, 8N1 with handshake off. Send one uppercase letter at a time and wait for each test to finish. The running tests start the motor automatically.

| Command | Action |
|---|---|
| `T` / `O` | Check accelerometer / OLED |
| `L` | Learn 20 running windows. Wait for AI LEARNING COMPLETE |
| `R` | Test five running windows |
| `S` | Test five stationary windows |
| `M` | Monitor 20 running windows |

## Engineering notes

Sensor reads failed intermittently when the motor ran. I moved the accelerometer from I2C to SPI and added configuration checks, rejected bad windows and limited retries. In one running batch, the firmware accepted 20 of 27 attempts. The stationary batch passed 20 of 20.

**Source scope** — [main.c](main.c) is the application source recovered from a formatted code export. Building requires the matching CubeIDE project, HAL peripheral support, startup and interrupt files, CMSIS-DSP and generated NanoEdge AI library. The [generated NanoEdge AI header](NanoEdgeAI.h) is included with the original ST copyright notice. Export Library 67 for NUCLEO-L432KC using GNU Arm GCC, hard-float ABI, standard enum size and standard wchar size. The binary library and complete CubeIDE project are required separately. This snapshot has not been independently rebuilt.

Mohamed Shadab Raza S
