# STM32 motor condition monitoring

A NUCLEO-L432KC reads vibration from an ADXL345 and measures motor speed with an optical sensor. NanoEdge AI learns the vibration pattern of the running motor. The OLED and serial terminal show RPM, vibration RMS, peak frequency and similarity to the learned pattern.

[![Motor bench demonstration](media/demo/demo-poster.jpg)](media/demo/motor-demo.mp4)

## Build and run

1. In STM32CubeIDE 1.19.0, choose **File → Import → General → Existing Projects into Workspace**.
2. Select the repository root and import **Motor_Condition_Monitoring**. The project includes the drivers, FreeRTOS, CMSIS-DSP and NanoEdge AI libraries.
3. Build the **Debug** configuration. Connect the Nucleo board over ST-LINK and flash the project.
4. Open the ST-LINK serial port at **115200 8N1**. Send **T** to check the accelerometer. Secure the motor before sending **L** to start the learning run. After learning completes, send **R** for a running test or **S** for a stopped test.

The application is in [Core/Src/main.c](Core/Src/main.c). The [circuit diagram](hardware/circuit-diagram.svg) shows the bench wiring.

## Bench tests

The [bench results](docs/results.md) and [UART log](docs/Hercules_Test_Log.txt) cover running and stopped tests. They do not establish how reliably the system detects bearing damage or other motor faults. See the [NanoEdge AI report](nanoedge/NanoEdgeAI_Library_67_Report.pdf) for the model configuration.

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
