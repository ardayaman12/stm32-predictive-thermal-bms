# Luenberger Observer-Based Predictive Thermal BMS with SoP Estimation

An embedded battery-management concept for **heavy commercial electric vehicles**, running on an **STM32F407VGT6** in bare-metal C. It estimates the *hidden* core temperature of a battery cell from a single surface NTC sensor and **gradually derates power** before a thermal limit is reached, instead of cutting it off abruptly.

![Bench setup](docs/bench_setup.jpg)
*Bench setup: STM32F4 Discovery, low-side MOSFET driver, ceramic power resistor as thermal emulator, NTC surface sensor.*

---

## The problem

In electric buses and trucks, high-current operation heats the **core** of a cell much faster than its **surface**. Commercial cells cannot hold an internal temperature sensor, so classic BMS designs only read a surface NTC. That causes two problems:

- The surface can read ~50 °C while the core is already near ~65 °C, so the overheating is noticed too late.
- When the limit is finally hit, a classic BMS applies a **hard cut-off** and drops power to zero instantly, which is dangerous for a vehicle in traffic.

## The approach

- A **two-node thermal model** (core and surface) describes how heat flows inside the cell.
- A **Luenberger observer** estimates the core temperature `T̂c` from the measured surface temperature `Ts` and the applied power.
- A **State of Power (SoP)** calculation predicts, over a 120 s horizon, the maximum current that keeps the core below the 60 °C limit.
- **Soft derating** reduces the PWM duty smoothly as the limit gets closer, so power is never cut abruptly.

## Hardware

| Part | Role |
|---|---|
| STM32F407VGT6 (STM32F4 Discovery) | Main controller, Cortex-M4 with FPU, bare-metal C (no RTOS) |
| 67.5 Ω / 10 W ceramic resistor, 12 V supply | Thermal emulator that stands in for a battery cell (~2.1 W max, ~170 mA) |
| 10 kΩ NTC + voltage divider | Surface temperature sensor, read by the 12-bit ADC |
| N-channel MOSFET (low-side) | PWM power control of the load (0–1000 scale) |
| USB-TTL adapter (USART2, 115200 bps) | Telemetry to the PC |
| USART3 (PD8 / PD9) loopback | Emulates the vehicle control unit (VCU) link for fail-safe testing |

The thick ceramic body of the resistor gives a delayed inside-to-outside heat flow, which makes it a practical, safe stand-in for a cell on a lab bench. It is an emulator, not a real battery.

## Fail-safe behavior

If the VCU link is unplugged or no data arrives for **500 ms**, the firmware enters its fault state (`flag = 4`) and sets the PWM to **0 %**.

## Results

### Experiment 1: Thermal calibration and model validation (`MODE_CAL`)
The resistor was driven at 100 % PWM for 10 min, then at 0 % for 10 min. The fitted two-node RC parameters:

| Parameter | Value |
|---|---|
| Core heat capacity `Cc` | 10.99 J/K |
| Surface heat capacity `Cs` | 5.78 J/K |
| Core-to-surface resistance `Rcs` | 8.65 K/W |
| Surface-to-ambient resistance `Rsa` | 16.79 K/W |

Model fit: **RMSE = 0.307 °C**, **R² = 0.998**. According to the model, a surface reading of 50 °C corresponds to a core temperature of about 65 °C.

### Experiment 2: Closed-loop robustness (simulation)
To mimic cell aging and sensor noise, ±10–15 % parameter error and NTC noise were injected into the model.

| Strategy | Outcome |
|---|---|
| Classic hard BMS | Surface looked like 55.5 °C, so no action was taken and the core rose to ~75 °C |
| This project (soft derating) | PWM reduced to 63 %, core kept **below 60 °C** |

### Experiment 3: 14-minute live hardware test (`MODE_SOFT`)
840 s of continuous run on the real STM32 setup, 8,400 telemetry rows logged.

| Metric | Result |
|---|---|
| Max surface temperature `Ts` | 51.11 °C |
| Max estimated core temperature `T̂c` | 56.10 °C (3.90 °C below the 60 °C limit) |
| Time above limit | 0 s |
| Power interruptions | 0 (PWM eased from 96.0 % to 69.5 %) |
| Energy delivered | 1350.2 J |
| SoP current limit `I_sop` | 173 mA → 147 mA |
| Measured current `I_meas` | 170 mA → 122 mA (always inside the safe region) |
| SoP computation time | 1.70 ms average, 1.84 ms max (STM32F407, FPU) |

> **Note:** the core temperature is an **estimate** from the observer. The test bench has no second sensor measuring the true core temperature, so the core values come from the validated model, not from direct measurement.

## Repository structure

```
Core/            STM32 firmware (application code, observer, SoP, derating)
Drivers/         STM32 HAL / CMSIS drivers
python_tools/    PC-side calibration and analysis tools
termal_BMS.ioc   STM32CubeMX configuration
docs/            Photos and documentation
```

### Python tools

| Script | Purpose |
|---|---|
| `log_serial.py` | Logs live temperature, PWM and status data from the STM32 (USART2, 115200 bps) to a `.csv` file |
| `fit_model.py` | Fits the two-node RC parameters (`Cc`, `Cs`, `Rcs`, `Rsa`) from calibration data |
| `design_observer.py` | Computes the Luenberger gains (`L1`, `L2`), runs simulations under model error and noise, and exports `model_params.h` for the firmware |
| `analyze_runs.py` | Plots and compares hard BMS vs. soft derating and computes performance metrics |
| `live_dashboard.py` | Live visualization of experiment data |

## Build and run

1. Open the project in **STM32CubeIDE** (`.project` / `.ioc`).
2. Build and flash to the STM32F4 Discovery over its on-board ST-LINK.
3. Connect a USB-TTL adapter to USART2 and run `python_tools/log_serial.py` to record data.
4. Use the other scripts in `python_tools/` to analyze the logs.

## Author

**Hasan Arda Yaman**, Electrical-Electronics Engineering student, Manisa Celal Bayar University
[GitHub](https://github.com/ardayaman12) · [LinkedIn](https://linkedin.com/in/hasan-arda-yaman-739910333)
