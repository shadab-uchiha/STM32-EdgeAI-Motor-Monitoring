# Bench results

[Project overview](README.md) · [Application source](main.c)

## On-device test

The following values were transcribed from a successful Hercules session after 20 learning windows. Each row pairs the same window number from two separate tests.

| Window | Running RPM | Running RMS | FFT peak (Hz) | Running similarity | Stopped RMS | Stopped similarity |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 6230 | 601.04 | 98.44 | 100% | 9.78 | 0% |
| 2 | 6148 | 577.27 | 99.22 | 100% | 2.37 | 0% |
| 3 | 5896 | 586.73 | 96.88 | 100% | 2.30 | 0% |
| 4 | 5694 | 527.81 | 92.97 | 100% | 2.37 | 0% |
| 5 | 5767 | 529.98 | 92.97 | 100% | 2.32 | 0% |

The stopped test recorded zero pulses in every window. Its first FFT peak was 3.91 Hz. The following four windows had no reported peak.

### UART excerpts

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

## Model selection

NanoEdge AI Studio tested 6,944 candidate libraries on 20 running and 20 stationary windows. Each window contains 256 samples per axis. Library 67 (IPCA) reported 100% benchmark balanced accuracy. Studio estimated 1.7 KB of library RAM plus a 3.1 KB input buffer. The benchmark used a small dataset and independent generalization remains unmeasured.

![Benchmark and confusion matrix](benchmark.webp)

![Selected processing pipeline and learning curve](pipeline.webp)

## Limits observed during testing

- In an earlier session, all five running windows were flagged as anomalies. Repeatability across starts and mounting changes needs further testing.
- A longer run reported one 25,115 RPM outlier between readings of 5,744 and 5,641 RPM. Pulse filtering and an independent speed reference would help verify speed.
- At 200 Hz sampling, the FFT covers up to 100 Hz. A shaft at 6,230 RPM turns at about 104 Hz, so its fundamental can alias. The displayed FFT peak cannot establish shaft speed.
