# Bench Results ([`v1.0-bench`](https://github.com/shadab-uchiha/STM32-EdgeAI-Motor-Monitoring/tree/v1.0-bench))

[Project overview](../README.md) · [Firmware source](https://github.com/shadab-uchiha/STM32-EdgeAI-Motor-Monitoring/blob/v1.0-bench/main.c) · [Full Hercules log](Hercules_Test_Log.txt) · [Demo video](../media/demo/motor-demo.mp4) ([`v1.0-bench`](https://github.com/shadab-uchiha/STM32-EdgeAI-Motor-Monitoring/tree/v1.0-bench))

> These measurements were captured on tag [`v1.0-bench`](https://github.com/shadab-uchiha/STM32-EdgeAI-Motor-Monitoring/tree/v1.0-bench) (nominal `200 Hz` FFT scaling, `delta < 1000 µs` pulse rejection without median filtering). Later commits have not been re-tested on hardware, which has since been dismantled.

## On-Device Test (Logged Session)

<img src="../media/photos/hercules-running-test.webp" width="360" alt="Hercules terminal output during running test"> <img src="../media/photos/oled-monitoring.webp" width="320" alt="OLED displaying motor condition metrics">

[Hercules sensor test](../media/photos/hercules-sensor-test.webp) · Note: `oled-monitoring.webp` (`RPM: 6016 | RMS: 543.36 | FFT: 98.44 HZ | AI: 100% | NORMAL | WINDOW: 11/20`) matches line 109 of [Hercules_Test_Log.txt](Hercules_Test_Log.txt).

A **second separate bench run** is captured in [`media/demo/motor-demo.mp4`](../media/demo/motor-demo.mp4) (showing learning RMS `495.8–501.5`, running RMS `377–481` with `5/5 NORMAL`, and stopped RMS `2.16–26.37` with `5/5 ANOMALY`).

Each row below pairs the same window index from the logged 5-window running and stopped tests after 20 learning windows:

| Window | Running RPM | Shaft 1× (Hz) | Logged FFT (Hz)* | Running RMS (LSB / ~g) | Running AI | Stopped RMS (LSB) | Stopped AI |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 6230 | 103.83 | 98.44 | 601.04 / 2.34 g | 100% | 9.78 | 0% |
| 2 | 6148 | 102.47 | 99.22 | 577.27 / 2.25 g | 100% | 2.37 | 0% |
| 3 | 5896 | 98.27 | 96.88 | 586.73 / 2.29 g | 100% | 2.30 | 0% |
| 4 | 5694 | 94.90 | 92.97 | 527.81 / 2.06 g | 100% | 2.37 | 0% |
| 5 | 5767 | 96.12 | 92.97 | 529.98 / 2.07 g | 100% | 2.32 | 0% |

*\*Every logged window captured 256 samples in `1254 ms` (two monitor windows took `1256 ms`), giving a capture-duration estimate of `~204.1 Hz` rather than `200.0 Hz`. Scaling window 4's `92.97 Hz` by `204.15 / 200` gives `94.90 Hz`, numerically close to the optical shaft frequency for that window. The logged maxima alone cannot resolve aliasing. The refactored firmware computes effective ODR per window (`USE_MEASURED_SAMPLE_RATE = 1`).*

Stopped windows recorded zero optical pulses. Window 1 reported a `3.91 Hz` peak (`RMS: 9.78`); windows 2–5 were below the `5.0` RMS FFT gate (`FFT: NA`).

### UART Excerpts

```text
AI: LEARNING 20/20
RPM:6140 | RMS:597.42 | FFT:99.22 HZ | AI:NA | LEARNING | PULSES:3425
STATUS: MOTOR STOPPED
AI: LEARNING COMPLETE
```

```text
RPM:6230 | RMS:601.04 | FFT:98.44 HZ | AI:100% | NORMAL | PULSES:599
```

```text
RPM:NA | RMS:2.37 | FFT:NA HZ | AI:0% | ANOMALY | PULSES:0
```

## Model Selection

NanoEdge AI Studio 5.3.0 evaluated 6,944 candidate libraries on 20 running and 20 stationary windows (256 samples × 3 axes each, captured in two single-session files). Library 67 (IPCA) reported `100%` benchmark balanced accuracy (`1.7 KB` estimated library RAM + `3.1 KB` input buffer, `0.1 KB` Flash). Note: Library 68 in the same benchmark also scored `100%` at `1.3 KB` RAM; the original reason for selecting Library 67 was not archived. Step 4 (**Validation**) on an independent out-of-session dataset has not yet been run.

![Benchmark and confusion matrix](../nanoedge/benchmark.webp)

![Selected processing pipeline and learning curve](../nanoedge/pipeline.webp)

[Original NanoEdge AI Library 67 report (PDF)](../nanoedge/NanoEdgeAI_Library_67_Report.pdf)

## Hardware Views

<img src="../media/photos/motor-rpm-sensor.webp" width="270" alt="Optical sensor beside the motor"> <img src="../media/photos/motor-bench.webp" width="270" alt="Motor test bench"> <img src="../media/photos/motor-wiring.webp" width="270" alt="Overhead wiring view">

## Known Limits Observed on the Bench

- **Cross-session repeatability:** In an earlier session, all five running windows were flagged as anomalies. Likely contributors: loose taped sensor shifting the DC gravity vector (Library 67 uses `Detrend: No`) and motor supply voltage sag causing speed drift (`5,529–6,230 RPM` across runs).
- **Optical glitch spike:** The 20-window monitor logged `25,115 RPM` (equivalent to about `2,389 µs` at one pulse per revolution) between `5,744` and `5,641 RPM` ([Hercules_Test_Log.txt:85](Hercules_Test_Log.txt)). Refactored firmware applies both `MIN_PULSE_PERIOD_US = 3500U` and a 5-sample median filter, and tracks `PULSES` vs. `RAWP`.
- **Aliasing & range:** At `200 Hz` ODR (`100 Hz` Nyquist), a `6,230 RPM` (`103.8 Hz`) shaft exceeds Nyquist. At `±4g`, `2.34 g` RMS plus static gravity leaves limited headroom before clipping.
- **Transient capture errors:** One earlier running batch accepted `20/27` attempts; stationary passed `20/20`.
