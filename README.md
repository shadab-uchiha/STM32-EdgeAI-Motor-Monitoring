# STM32 Edge AI motor monitoring

A NUCLEO-L432KC measures DC motor vibration and optical RPM. The firmware learns running vibration with NanoEdge Library 67 and compares subsequent 256-sample windows with that baseline.

[![Motor bench demonstration](media/demo/demo-poster.jpg)](media/demo/motor-demo.mp4)

The [bench tag](https://github.com/shadab-uchiha/STM32-EdgeAI-Motor-Monitoring/tree/v1.0-bench) identifies the recorded prototype. The host tests use synthetic signals. No public build log for linking the revised firmware with the proprietary Library 67 archive is included in this repository, and the revised binary has not run on the bench.

```mermaid
flowchart LR
    ADXL345 --> FIFO --> XYZ[256 XYZ samples]
    XYZ --> RMS[Remove axis means and calculate RMS]
    XYZ --> FFT[Hann window and three real FFTs]
    XYZ --> AI[Interleaved raw XYZ to Library 67]
    Optical --> TIM2 --> RPM[Reject short intervals and take median]
    AI --> Report[UART and OLED]
    RPM --> Report
    FFT --> Report
    RMS --> Report
```

At 200 Hz nominal, FFT bins are 0.78125 Hz apart and Nyquist is 100 Hz. The firmware estimates the effective sample rate from capture duration. At 6,230 RPM the shaft turns at 103.8 Hz, so a spectrum from this setup cannot establish the true shaft frequency by itself. Capture duration does not measure individual sample jitter.

## Verification

[Bench results and unsuccessful runs](docs/results.md) · [Raw UART log](docs/Hercules_Test_Log.txt) · [Library 67 report](nanoedge/NanoEdgeAI_Library_67_Report.pdf) · [Circuit diagram](hardware/circuit-diagram.svg)

The five logged running windows measured 527.81–601.04 RMS counts. The five stationary windows measured 2.30–9.78. A simple threshold of 100 counts agrees with all ten recorded classifications. The firmware already uses 100 counts as a learning gate. This retrospective comparison uses one session and two different operating states. A separate run with running windows classified as anomalous is documented in the results. Similarity is a model score, and testing bearing faults would require independently labelled faults across speeds, loads and mountings.

## Build and test

Use Python 3.11, host GCC and gcov for the tests. NumPy supplies the reference spectrum.

```sh
python -m pip install numpy==1.26.4
python host_tests.py
make CUBE=/path/to/STM32Cube_FW_L4_V1.18.2 NEAI=/path/to/libneai.a
```

The target build requires Arm GCC with newlib, GNU Make, STM32CubeL4 V1.18.2 (including CMSIS-DSP), and the matching GNU Arm hard-float NanoEdge Library 67 export. Use a Cube package path without spaces. The Library ID is in [NanoEdgeAI.h](nanoedge/NanoEdgeAI.h). Obtain the archive from the matching Studio export. Retraining can generate a different model. The build produces `build/motor.elf`, `.bin` and `.map`. Public CI runs host tests without the proprietary archive.

The [board directory](board) contains the board support files (MSP, interrupts, HAL config, linker script, and timebase) for this motor project. TIM6 supplies the HAL tick and TIM2 handles optical capture. The [DSP implementation](firmware/vibration_dsp.c) uses CMSIS-DSP on target. Its host test substitutes a direct DFT for the transform and checks the production windowing, power accumulation, peak selection and RMS against NumPy. The simulation covers aliasing, clipping-shaped input and non-integer bins. Sensor saturation rejection requires separate acquisition checks.

## Connections

| Peripheral | Signal | NUCLEO-L432KC Pin | Status |
|---|---|---|---|
| ADXL345 | `CS` | `D10` (`PA11`) | Firmware configuration |
| ADXL345 | `SCL / SCLK` | `A1` (`PA1`) | Board MSP configuration |
| ADXL345 | `SDA / SDI` (MOSI) | `D11` (`PB5`) | Board MSP configuration |
| ADXL345 | `SDO` (MISO) | `D12` (`PB4`) | Board MSP configuration |
| L298N | `IN1` / `IN2` | `D3` (`PB0`) / `D6` (`PB1`) | Firmware configuration |
| L298N | `ENA` (`TIM1_CH1` PWM) | `D9` (`PA8`) | Board MSP configuration (remove jumper) |
| TCRT5000 | `DO / OUT` (`TIM2_CH1` IC) | `A0` (`PA0`) | Board MSP configuration (`1 µs/tick`, `ICFilter=15`) |
| SSD1306 OLED | `SCL` / `SDA` (`I2C1`) | `D5` (`PB6`) / `D4` (`PB7`) | Firmware configuration (`0x3C`) |
| Status LED | `LD3` | `D13` (`PB3`) | Firmware configuration |
| PC Terminal | `USART2` (`115200 8N1`) | ST-LINK VCP (USB) | Firmware configuration |


## Serial commands at 115200 baud

| Command | Action |
|---|---|
| `T` / `O` / `P` | ADXL345 test / OLED test / 10 s optical RPM test (stoppable with `Q`) |
| `L` | Learn 20 running windows (`AI: LEARNING COMPLETE`) |
| `R` / `S` / `M` | 5 running / 5 stopped / 20 running monitor windows |
| `Q` or `q` | Cooperative software stop (not a hardware E-stop) |
| `B` / `C` / `A` | Stream CSV: 20 running / 1 running / 1 stationary |


[Licence](LICENSE)
