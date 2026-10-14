# BMS CONTROLLER PROJECT

Battery Management System (BMS) firmware for a single Li-ion cell group, running
on an **STM32 Nucleo-F446RE**. The project models the monitoring layer of an
automotive/EV BMS: it measures cell voltage and temperature, estimates state of
charge (SOC), and defines the safety limits a real pack controller enforces.

Firmware project: `Firmware/BMS_FIRMWARE` (STM32CubeMX `.ioc` + CMake, built with
STM32Cube for VS Code). Application code is in `Core/Src/main.c`.

---

## Current features

| Feature | Details |
|---|---|
| MCU bring-up | 84 MHz from HSI + PLL, HAL, LD2 heartbeat LED (toggles every 1 s) |
| Debug logging | USART2 via ST-Link virtual COM port, **115200 8N1** (Tera Term) |
| **Cell 1 Voltage** | ADC1_IN0 on **PA0** (Arduino A0), 12-bit, `mV = raw * 3300 / 4095` |
| **Cell 1 Temperature** | 10k NTC (Beta 3950) divider on **PA1** (Arduino A1), Beta equation, 0.1 °C resolution, open/short sensor-fault detection |
| **Cell 1 SOC** | 10-point Li-ion OCV→SOC lookup table with linear interpolation |
| MCU die temperature | STM32 internal temperature sensor (controller health) |
| Safety thresholds | Named Li-ion limit constants (see below), ready for the fault state machine |

### Example UART output

```
BMS Controller Started
Cell 1 Voltage: 3250 mV (raw 4033) | Cell 1 Temperature: 24.8 C (raw 2040) | Cell 1 SOC: 9 % | MCU Temp: 31 C
```

---

## Hardware

```
Cell 1 voltage (simulated with a potentiometer for now)
  3.3V ---[ pot ]--- GND        wiper -> PA0 (A0)

Cell 1 temperature
  3.3V ---[ NTC 10k @25C, B=3950 ]---+---[ 10k fixed ]--- GND
                                     |
                                    PA1 (A1)
```

**PA0 must never see more than 3.3 V.** A real Li-ion cell reaches 4.2 V, so
measuring a real cell needs a resistor divider (e.g. 2 × equal resistors). Then
set `CELL_VSENSE_DIV_NUM = 2` in `main.c` so the firmware scales the reading back
up to the true cell voltage.

### ADC1 scan sequence (`BMS_FIRMWARE.ioc`)

| Rank | Channel | Pin | Signal | Sample time |
|---|---|---|---|---|
| 1 | IN0 | PA0 | Cell 1 voltage | 84 cycles |
| 2 | TEMPSENSOR | internal | MCU die temperature | 480 cycles |
| 3 | IN1 | PA1 | Cell 1 NTC | 84 cycles |

---

## How the measurements work

### Cell 1 Temperature: NTC + Beta equation
1. The divider voltage gives the NTC resistance: `R_ntc = R_fixed * (3300 - Vpin) / Vpin`
2. The Beta equation turns resistance into temperature:
   `T(K) = 1 / ( 1/T0 + (1/Beta) * ln(R/R0) )`, with T0 = 298.15 K and R0 = 10 kΩ.

An NTC's resistance falls roughly exponentially as it heats up. Beta describes
how steep that curve is. Beta is only a two-point fit (typically 25 °C/50 °C),
so accuracy drops far outside that range. **Production BMS firmware uses the
thermistor manufacturer's R-vs-T lookup table** (or Steinhart-Hart) instead.

A reading near 0 V (open NTC) or 3.3 V (shorted NTC) is reported as
`SENSOR FAULT`. In a real BMS, losing a temperature sensor is a fault in
itself, because the pack can no longer prove the cell is safe.

### Cell 1 SOC: OCV lookup (simplified)
SOC is interpolated from a generic Li-ion open-circuit-voltage curve
(2.5 V = 0 %, ~3.7 V ≈ 40 %, 4.2 V = 100 %). **This is a simplified stand-in.**
OCV is only valid for a cell that has rested with no current flowing. Real
automotive BMSs use **Coulomb counting** (integrating measured current over
time) as the primary SOC method. They use OCV only to re-calibrate after a
long rest, often combined with a Kalman filter.

---

## Automotive safety thresholds

Defined as named constants in `main.c` (`USER CODE BEGIN PD`):

| Constant | Value | Why this value (real Li-ion behaviour) |
|---|---|---|
| `CELL_UNDER_VOLTAGE_MV` | 2500 mV | Below ~2.5 V the copper current collector dissolves. It can re-plate as dendrites on the next charge, which creates an internal short risk. |
| `CELL_OVER_VOLTAGE_MV` | 4200 mV | Full-charge limit. Above it, cathode oxygen release, electrolyte oxidation and lithium plating all generate heat and lead toward thermal runaway. |
| `CELL_CHARGE_MIN_TEMP_C` | 0 °C | Charging below freezing plates lithium metal on the anode (permanent damage). |
| `CELL_TEMP_WARNING_C` | 45 °C | Typical datasheet upper limit for charging. Ageing (SEI growth) accelerates sharply above it, so the BMS derates current. |
| `THERMAL_RUNAWAY_RISK_C` | 60 °C | Typical maximum operating temperature. It approaches SEI breakdown (~80–90 °C), the first self-heating step of thermal runaway, so the BMS must disconnect the pack. |

The constants are defined but not yet acted on. The fault state machine is the
next step.

### Out of scope here: cell balancing
In a multi-cell series pack, cells drift apart in SOC, and the weakest cell
limits the whole pack. The BMS monitors the **inter-cell voltage delta** (max
cell − min cell). When it exceeds a threshold (~10–30 mV near top of charge), the
BMS balances the cells:
- **Passive balancing:** bleeds the highest cells through resistors. It is simple and cheap, and the most common approach in EVs.
- **Active balancing:** moves charge from high cells to low cells with inductors, capacitors or transformers. It is more efficient but more complex.

This is the natural next addition for a multi-cell version of this project.

---

## Roadmap

| Step | Feature | Status |
|---|---|---|
| 1 | MCU bring-up, GPIO heartbeat LED | ✅ Done |
| 2 | UART debug logging (USART2, 115200) | ✅ Done |
| 3 | Cell 1 Voltage sensing (ADC1, PA0) | ✅ Done |
| 4 | Cell 1 Temperature (NTC, PA1) + OCV-based SOC + Li-ion threshold constants | ✅ Done |
| 5 | Fault state machine (NORMAL / WARNING / FAULT using the thresholds above) | ⏳ Next |
| 6 | Timer-interrupt-driven sampling (fixed sample rate instead of `HAL_Delay`) | 🔜 Planned |
| 7 | CAN bus reporting of cell voltage, temperature, SOC and fault status | 🔜 Planned |
| 8 | Fault injection testing (force over/under-voltage and over-temperature cases) | 🔜 Planned |
