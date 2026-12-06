# SFOC

Open-loop voltage control of a 3-phase BLDC / gimbal motor through a
**SimpleFOC Mini v1.0** (TI DRV8313) driven by an **ESP32-C6**, written in
plain C with ESP-IDF 6.1.

There is no position sensor and no current sensing. The firmware drives a rotating
voltage vector of a set amplitude and speed. The code is built so that the
applied voltage, and therefore the motor current, can be set finely and
safely. That matters for low-resistance motors.

## Why voltage control matters here

In open loop nothing measures current. At standstill or low speed the phase
current is just

```text
I ≈ V_phase / R_phase
```

This motor measures 3.05 Ω line-to-line, so R_phase = 1.525 Ω. 1 V of phase
voltage gives about 0.66 A, and 3 V already gives about 2 A. The SimpleFOC
docs recommend motors **above 10 Ω** for the Mini, so this motor depends on
the voltage limit for its safety.
The firmware handles this in five ways:

* **Fine voltage resolution.** The PWM is center-aligned at 25 kHz from an
  80 MHz timer, so 1 tick = Vbus/1600 (7.5 mV at 12 V, about 4.9 mA in a
  1.525 Ω winding). First-order sigma-delta dithering in the PWM interrupt adds
  8 fractional bits on average, which gives about 0.03 mV effective
  resolution.
* **Current-based limits.** The runtime voltage limit can never exceed
  `HARD_MAX_CURRENT_A × MOTOR_PHASE_RESISTANCE` (a compile-time ceiling) or
  the SVPWM linear limit Vbus/√3. The boot default is
  `DEFAULT_CURRENT_LIMIT_A × R`.
* **Ramping.** Voltage and speed always ramp toward their targets. On enable
  both start from 0, so there is no current step when the driver turns on.
* **Safe start.** The driver is disabled at boot (EN low, outputs Hi-Z) until
  you send `e`.
* **Fault handling.** If the DRV8313 pulls nFT low (overcurrent,
  overtemperature or undervoltage), the firmware disables the driver at once
  and reports it.

The board cannot measure its own supply voltage, so the code computes voltage
from the configured bus voltage (`SUPPLY_VOLTAGE_V`, or the `u` command at
runtime). Keep that value accurate, or every applied voltage scales with the
error.

## How it works

| Part | What it does |
| --- | --- |
| MCPWM group 0 | One up/down timer, 25 kHz, shared by three operators. Each operator drives one of IN1/IN2/IN3. All three phases are synchronous and center-aligned. Compare values load at the timer valley. |
| PWM ISR (every PWM period) | Advances a 32-bit electrical angle accumulator, looks up sin(θ), sin(θ−120°) and sin(θ+120°) in a 1024-entry Q15 table, scales them by the amplitude, adds space-vector (min/max) common-mode centering, dithers and writes the comparators. It uses integer math only, because the C6 has no FPU. |
| Control task (100 Hz) | Applies voltage and speed ramps and limits, converts them to ISR values (amplitude in ticks, angle step per period) and polls nFT. |
| Console task | Line-based command interface on the IDF console (UART0 by default; USB-Serial-JTAG if the console is set to that in menuconfig). |

Duty for each phase is `0.5 + (v_phase + v_common) / Vbus`. The command
voltage `v` is the **peak phase-voltage amplitude**, the same convention as
SimpleFOC's `Uq` in open loop. Line-to-line peak voltage is √3·v.

## Pin connections

The SimpleFOC Mini v1.0 has a 10-pin header. Wire it **by the silkscreen
labels**. v1.1 changed the order of IN1/IN2/IN3/EN, so pin-position diagrams
for other versions do not apply.

| SimpleFOC Mini v1.0 | ESP32-C6 | Direction | Notes |
| --- | --- | --- | --- |
| IN1 | GPIO1  | out | Phase A PWM |
| IN2 | GPIO2  | out | Phase B PWM |
| IN3 | GPIO3  | out | Phase C PWM |
| EN  | GPIO18 | out | Driver enable, high = on. Low = all outputs Hi-Z (motor coasts). **Required.** |
| GND | GND    | –   | **Required.** Common ground between the ESP32 and the board. |
| nFT | GPIO19 | in  | Fault, active low, open-drain. The ESP32 internal pull-up is enabled. Optional but recommended. |
| nSP | GPIO20 | out | Sleep, active low. Held high (awake). Optional. |
| nRT | GPIO21 | out | Reset, active low. Held high and pulsed low on `e` to clear a latched fault. Optional. |
| 3.3V | do not connect | – | Output from the DRV8313's internal regulator, 10 mA max. Not an input. Do not power the ESP32 from it. |

Other connections:

* **Power:** 8–35 V DC to the board's `+` / `-` screw terminals. Set
  `SUPPLY_VOLTAGE_V` to match.
* **Motor:** the three motor wires go to the board's motor terminals (A/B/C,
  in any order). Swapping two wires reverses the direction.
* **ESP32-C6:** powered from its own USB port. Its GND must be tied to the
  board's GND.

The defaults avoid the C6 strapping pins (GPIO4, 5, 8, 9, 15), the USB pins
(12, 13), the UART0 console pins (16, 17) and the flash pins. To change pins,
edit [main/foc_config.h](main/foc_config.h). Set an optional pin to `-1` if
it is not wired. If nSP or nRT is left unconnected, check the board
schematic: the docs do not say whether those pins are pulled up on board.

## Configuration

All parameters are in [main/foc_config.h](main/foc_config.h):

| Setting | Default | Meaning |
| --- | --- | --- |
| `SUPPLY_VOLTAGE_V` | 12.0 | Bus voltage, used to convert volts to duty |
| `MOTOR_PHASE_RESISTANCE` | 1.525 | Ω per phase (see note below) |
| `MOTOR_POLE_PAIRS` | 7 | Converts mechanical speed to electrical speed |
| `HARD_MAX_CURRENT_A` | 1.5 | Absolute ceiling; the voltage limit can never exceed this × R (2.29 V) |
| `DEFAULT_CURRENT_LIMIT_A` | 0.5 | Voltage limit at boot = this × R (0.76 V) |
| `DEFAULT_VOLTAGE_RAMP_V_S` | 1.0 | Voltage slew rate |
| `DEFAULT_ACCEL_RAD_S2` | 20 | Speed slew rate |
| `MAX_SPEED_RAD_S` | 300 | Absolute speed ceiling |
| `PWM_FREQ_HZ` | 25000 | PWM frequency |

**Resistance note:** the current math uses *phase* resistance. For a star
(wye) wound motor that is half the resistance measured between two motor
leads. This motor measures 3.05 Ω line-to-line, so the setting is 1.525 Ω.
Entering the line-to-line value would make every current figure 2× too
optimistic.

## Usage

Build and flash (ESP-IDF 6.1, target `esp32c6`):

```sh
idf.py set-target esp32c6   # only once
idf.py build flash monitor
```

Then type commands in the monitor, one per line:

| Command | Effect |
| --- | --- |
| `e` | Enable the driver. Voltage and speed ramp up from 0. Clears a fault if nFT has recovered. |
| `d` | Disable immediately (EN low, motor coasts) |
| `v 0.8` | Target phase-voltage amplitude in volts |
| `i 0.25` | Target current in amps; sets `v = i × R` |
| `s 10` | Target mechanical speed in rad/s. Negative values reverse. `s 0` holds position (with current flowing). |
| `l 2.0` | Voltage limit in volts, capped by `HARD_MAX_CURRENT_A × R` |
| `r 0.5` | Voltage ramp in V/s |
| `a 50` | Acceleration in rad/s² |
| `u 12.1` | Tell the firmware the real bus voltage |
| `p` | Status: targets, applied values, estimated current, limits, resolution |
| `h` | Help |

A typical first run:

```text
u 12        # actual supply voltage
v 0.3       # ~0.2 A at 1.525 ohm/phase
e           # enable, ramps to 0.3 V
s 5         # slowly spin up to 5 rad/s
v 0.5       # ~0.33 A, more torque if it stalls or skips
p           # check status
d           # stop
```

## Open-loop tips

* Start with low voltage and raise it until the motor turns smoothly without
  skipping. Open loop draws full current all the time, even when the motor is
  holding still, so the motor and the DRV8313 heat up. Use the smallest
  voltage that works.
* At higher speed the back-EMF reduces the real current below V/R, so the
  speed can stall if the voltage is too low. Raise the voltage or lower
  the acceleration.
* If the motor vibrates but does not turn, lower the acceleration, or check
  `MOTOR_POLE_PAIRS` and the wiring of all three phases.
