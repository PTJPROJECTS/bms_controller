# STM32 BMS Controller

Single-cell Li-ion battery management controller on an STM32 NUCLEO-F446RE.
Measures cell voltage and temperature, estimates SOC, runs a protection state
machine that drives a contactor relay, and reports over CAN. A serial console
allows fault injection, and a pytest suite exercises the protection logic.

```
 Pot (cell V) ──► PA0 ┐                       ┌──► LEDs  (NORMAL / WARNING / FAULT)
 NTC divider  ──► PA1 ┼─► ADC1 ─► BMS core ───┼──► Relay (main contactor)
 Die temp     ──► int ┘   (TIM6, 100 ms)      ├──► CAN1  0x100 / 0x105  (500 kbit/s)
                                              └──► USART2 log + fault-injection console
```

## Features

- 3-channel ADC scan: cell voltage (PA0), NTC temperature (PA1), MCU die temperature
- NTC conversion with the Beta equation, open/short sensor detection
- SOC estimate from an OCV lookup table with linear interpolation
- Protection: over/under-voltage, over-temperature, sensor fault, high/low-temperature warnings
- 500 ms debounce, per-limit hysteresis, latched faults with guarded reset
- State machine INIT → NORMAL / WARNING / FAULT; contactor opens in FAULT and at power-up
- Fixed 100 ms cycle driven by the TIM6 interrupt
- CAN 2.0A at 500 kbit/s with DBC file, alive counter, loopback self-test mode
- Interrupt-driven serial console for fault injection
- Python (pytest + pyserial) regression suite

## Hardware

| Item | Notes |
|---|---|
| NUCLEO-F446RE | STM32F446RE, Cortex-M4F, on-board ST-LINK/V2-1 |
| 10 kΩ potentiometer | Simulates cell voltage |
| 10 kΩ NTC (B = 3950) + 10 kΩ resistor | Cell temperature divider (two fixed resistors work as a stand-in) |
| 3 × LED + 330 Ω | State indication |
| Relay module | Main contactor stand-in |
| CAN transceiver, 3.3 V (e.g. SN65HVD230) | Only needed for a real bus; not required in loopback mode |

### Pin map

| Signal | Pin | Header |
|---|---|---|
| Cell voltage | PA0 / ADC1_IN0 | A0 |
| Cell NTC | PA1 / ADC1_IN1 | A1 |
| LED green (NORMAL) | PB5 | D4 |
| LED yellow (WARNING) | PB4 | D5 |
| LED red (FAULT) | PB10 | D6 |
| Contactor relay | PA8 | D7 |
| CAN1 TX / RX | PB9 / PB8 | D14 / D15 |
| Console TX / RX | PA2 / PA3 | ST-LINK VCP |
| Fault reset | PC13 | B1 (blue button) |

### Wiring

```
3V3 ──[ pot ]── GND          wiper ──► A0
3V3 ──[ NTC ]──┬──[ 10k ]── GND
               └──────────────────► A1
D4/D5/D6 ──[ 330R ]──►|── GND
Relay module:  VCC ─ 5V   GND ─ GND   IN ─ D7
```

The ADC inputs are limited to 0–3.3 V. A real cell (up to 4.2 V) needs a
divider on PA0 and a matching `CELL_VSENSE_DIV_NUM / CELL_VSENSE_DIV_DEN`.
The default 13/10 maps the potentiometer's 0–3.3 V to 0–4.29 V so both voltage
limits can be reached.

## Firmware

Generated with STM32CubeMX 6.18 (STM32Cube FW_F4 1.28.3, HAL), CMake toolchain.
Application code is in `Firmware/BMS_FIRMWARE/Core/Src/main.c`, inside the
CubeMX `USER CODE` sections, so the project can be regenerated from the `.ioc`.

### Execution model

TIM6 (84 MHz / 8400 / 1000) raises a 10 Hz update interrupt that only sets a
flag. The main loop runs one cycle per tick:

```
sample ADC → evaluate limits → handle reset request → update state → drive LEDs/relay → CAN RX/TX
```

The status line is printed every 10th cycle (1 s). Serial input is buffered by
the USART2 RX interrupt into a ring buffer and parsed in the main loop.
`tick_overruns` counts cycles that missed their tick.

### Measurement

- **Voltage:** `mV = raw × 3300 / 4095`, then divider scaling.
- **Temperature:** `R_ntc = R_fixed × (3300 − V) / V`, then
  `1/T = 1/T0 + ln(R/R0)/B` with T0 = 298.15 K, R0 = 10 kΩ, B = 3950.
  Readings within 10 mV of either rail are treated as an open/shorted sensor.
  The Beta model loses accuracy far from 25 °C; a manufacturer R-T table would
  be the production choice.
- **SOC:** linear interpolation over a 10-point NMC-type OCV curve
  (2.5 V = 0 %, 3.7 V = 40 %, 4.2 V = 100 %). Only valid for a rested cell;
  Coulomb counting is not implemented (no current sensor).

### Protection

| Limit | Trip | Clear | Type | Rationale |
|---|---|---|---|---|
| Over-voltage | > 4200 mV | < 4100 mV | Fault | Cathode instability and Li plating above full charge |
| Under-voltage | < 2500 mV | > 2700 mV | Fault | Copper collector dissolution below cut-off |
| Over-temperature | ≥ 60 °C | < 55 °C | Fault | Upper operating limit, margin to SEI breakdown |
| Temperature sensor | open / short | valid reading | Fault | Cell temperature unknown |
| High temperature | ≥ 45 °C | < 42 °C | Warning | Charge temperature limit, accelerated ageing |
| Low temperature | < 0 °C | ≥ 2 °C | Warning | Charging below 0 °C causes Li plating |

A limit must be exceeded for 5 consecutive samples (500 ms) before it is
flagged. Faults latch; a reset (B1 or the `reset` command) is accepted only when
no fault condition is present.

| State | Green | Yellow | Red | Contactor |
|---|---|---|---|---|
| INIT | – | – | – | open |
| NORMAL | on | – | – | closed |
| WARNING | – | on | – | closed |
| FAULT | – | – | on | open |

Flag word (log `Flags:` and CAN `0x105` bytes 2–3):

| Bit | Mask | Flag |
|---|---|---|
| 0 | `0x0001` | Cell over-voltage |
| 1 | `0x0002` | Cell under-voltage |
| 2 | `0x0004` | Cell over-temperature |
| 3 | `0x0008` | Temperature sensor fault |
| 8 | `0x0100` | High-temperature warning |
| 9 | `0x0200` | Low-temperature warning |

### CAN

500 kbit/s (prescaler 6, 1 + 11 + 2 TQ, sample point 85.7 %), 11-bit IDs, Intel
byte order. Signal definitions: [`can/bms_controller.dbc`](can/bms_controller.dbc).

| ID | Name | DLC | Period | Content |
|---|---|---|---|---|
| `0x100` | BMS_CellData | 6 | 100 ms | voltage [mV] u16, temperature [0.1 °C] s16 (`0x8000` = invalid), SOC [%] u8, MCU temp [°C] s8 |
| `0x105` | BMS_Status | 5 | 100 ms | state u8, contactor u8, flags u16, alive counter u8 |

`BMS_CAN_LOOPBACK` (default `1`) runs the controller in loopback mode so it can
be exercised without a transceiver; set it to `0` for a real bus (120 Ω
termination at both ends).

### Serial console

USART2 via the ST-LINK virtual COM port, 115200 8N1.

```
BMS Controller v0.3.0 started
CAN started: 500 kbit/s, LOOPBACK self-test
*** STATE CHANGE: INIT -> NORMAL (flags 0x0000) ***
Cell 1 Voltage: 3771 mV (raw 3600) | Cell 1 Temperature: 25.0 C (raw 2048) | Cell 1 SOC: 50 % | MCU Temp: 31 C | State: NORMAL | Flags: 0x0000 | Contactor: CLOSED | CAN OK tx 20 rx 20
```

| Command | Description |
|---|---|
| `status` | Print the status line |
| `inj v <mV>` | Override cell voltage (0–6000) |
| `inj t <C>` | Override cell temperature (−40…150) |
| `inj t open` | Simulate an open temperature sensor |
| `inj v off` / `inj t off` / `inj off` | Return to measured values |
| `reset` | Request a fault reset |
| `help` | List commands |

Overrides are applied directly after the ADC read, so the protection path is
identical to real measurements. Overridden values are tagged `[INJ]` in the log.

### Configuration

| Define | Default | Purpose |
|---|---|---|
| `CELL_VSENSE_DIV_NUM / _DEN` | 13 / 10 | Cell voltage scaling |
| `FAULT_DEBOUNCE_SAMPLES` | 5 | Samples before a limit is flagged |
| `BMS_CAN_LOOPBACK` | 1 | CAN loopback vs. normal mode |
| `RELAY_ACTIVE_HIGH` | 1 | Set to 0 for active-low relay modules |
| `LOG_EVERY_N_SAMPLES` | 10 | Status line period (× 100 ms) |

## Build and flash

Requirements: Arm GNU toolchain (`arm-none-eabi-gcc`), CMake ≥ 3.22, Ninja.
The STM32Cube extension for VS Code provides all of them.

```
cd Firmware/BMS_FIRMWARE
cmake --preset Debug
cmake --build --preset Debug
STM32_Programmer_CLI -c port=SWD -w build/Debug/BMS_FIRMWARE.elf -v -rst
```

## Tests

```
pip install -r tests/requirements.txt
pytest tests/ -v --port COM3
```

The suite drives the console over the ST-LINK VCP and checks normal operation,
each fault and warning, debounce filtering, latching, reset rules and command
validation. It uses injected values, so it runs with no sensors connected.

## Limitations and future work

- Single cell, no current measurement (no Coulomb counting, no over-current protection)
- Beta-model NTC; an R-T table or Steinhart–Hart would be more accurate
- Multi-cell monitoring via a battery monitor AFE (e.g. BQ76952) and cell balancing
- CAN receive handling (commands from a vehicle controller), timeout supervision

## Repository layout

```
Firmware/BMS_FIRMWARE/   STM32CubeMX + CMake project
can/                     CAN database (DBC)
tests/                   pytest regression suite
```
