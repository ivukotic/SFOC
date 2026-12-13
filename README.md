# SFOC

Open-loop voltage control of a 3-phase BLDC / gimbal motor through a
**SimpleFOC Mini v1.0** (TI DRV8313) driven by an **ESP32-C6-DevKitC-1**
(ESP32-C6-WROOM-1 module), written in plain C with ESP-IDF 6.1.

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
| Console tasks | Line-based command interface. Commands are accepted on both UART0 (TXD0/RXD0) and the C6's native USB (USB-Serial-JTAG). Output goes to both. |

Duty for each phase is `0.5 + (v_phase + v_common) / Vbus`. The command
voltage `v` is the **peak phase-voltage amplitude**, the same convention as
SimpleFOC's `Uq` in open loop. Line-to-line peak voltage is √3·v.

## Pin connections

The SimpleFOC Mini v1.0 has a 10-pin header. Wire it **by the silkscreen
labels**. v1.1 changed the order of IN1/IN2/IN3/EN, so pin-position diagrams
for other versions do not apply.

| SimpleFOC Mini v1.0 | ESP32-C6-DevKitC-1 | Direction | Notes |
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
* **ESP32-C6-DevKitC-1:** powered from either USB-C port. Its GND must be
  tied to the SimpleFOC Mini's GND.

### Hobby ESC (ReadyToSky 45A, BLHeli_S / Bluejay)

A separate output drives a hobby ESC with **bidirectional DShot300**. Every
1 ms the RMT peripheral sends a 16-bit frame (11-bit throttle, telemetry bit,
4-bit CRC). The ESC answers each one on the same wire with its eRPM, and,
once you enable extended telemetry, with temperature, voltage and status. It
does not depend on the SimpleFOC Mini; either one, or both, can be connected.

| ESC wire | ESP32-C6-DevKitC-1 | Notes |
| --- | --- | --- |
| Signal (white/yellow) | GPIO22 | 3.3 V logic is fine for DShot. The firmware enables the internal pull-up |
| Ground (black/brown) | G | **Required.** Common ground: DShot is useless without it |

This ESC has no BEC, so its servo lead carries only signal and ground, and
the dev board is powered from USB as usual.

The battery goes to the ESC's thick red/black leads, the motor to its three
output wires. The firmware sends DShot value 0 (stop) from boot, so the ESC
detects DShot and arms a second or two after it gets battery power.
**Take the propeller off while testing.**

#### ESC firmware: telemetry needs Bluejay

Bidirectional DShot (telemetry) needs the
[Bluejay](https://github.com/bird-sanctuary/bluejay) firmware, which you can
flash over stock BLHeli_S with
[esc-configurator](https://esc-configurator.com/), using this board as the
passthrough (see
[Flashing the ESC with esc-configurator](#flashing-the-esc-with-esc-configurator-passthrough)).
The ESC chooses the DShot mode when it powers up, from the signal's idle
level. **Stock BLHeli_S does not recognise the inverted
bidirectional signal, so it never arms.** To use stock BLHeli_S (16.5 or
newer), set `ESC_DSHOT_BIDIR` to `0` in
[main/foc_config.h](main/foc_config.h). Throttle and spin direction still
work, but there is no telemetry.

#### Commands

| Command | Effect |
| --- | --- |
| `t 0`…`t 100` | Throttle in percent. `t 0` sends DShot 0 (stop, the ESC stays armed). Anything above 0 % maps linearly to DShot 48…2047, so even `t 0.1` spins the motor at the ESC's idle speed. `d` also sets 0 %. |
| `dir 0` / `dir 1` | Spin direction normal / reversed (DShot commands 7 / 8). Only with throttle at 0. It lasts until the ESC loses power. `dir` alone shows the last one set. |
| `save` | Stores the ESC's settings (DShot command 12), so the direction survives a power cycle |
| `edt` | Enables extended telemetry (DShot command 13, Bluejay). Needed once per ESC power-up for temperature, voltage and status. |
| `tlm` | Prints telemetry once. `tlm 10` prints it five times a second for 10 s; `tlm 0` stops. `p` also shows it. |

Each command is sent 10 times in a row with the telemetry bit set, as the
ESC requires, and then throttle frames resume.

The telemetry line looks like this:

```text
tlm      : 8400 eRPM = 1200 rpm, 31 C, 15.25 V, status 0x00  (replies ok 51234, bad 3, none 0)
```

* rpm = eRPM / `ESC_MOTOR_POLE_PAIRS`. Set it to half the motor's magnet
  count (7 for the common 14-magnet drone motor).
* Temperature, voltage and status appear only after `edt`. Bluejay sends them
  about once a second between the eRPM replies. This ESC has no current
  sensor, so there is no current reading.
* `bad` counts replies with a bad checksum or garbled timing; a few are
  normal. If `none` keeps rising, the ESC isn't replying: it runs stock
  BLHeli_S, or it wasn't power-cycled after the firmware was flashed.

#### Settings and how it works

Pin, bit rate, frame period, mode and pole pairs are `PIN_ESC`,
`ESC_DSHOT_KBPS` (150, 300 or 600), `ESC_DSHOT_FRAME_US`, `ESC_DSHOT_BIDIR`
and `ESC_MOTOR_POLE_PAIRS` in [main/foc_config.h](main/foc_config.h). Set
`PIN_ESC` to `-1` to remove the feature. DShot is digital, so there is no
throttle-range calibration.

In bidirectional mode the line idles high and the frame CRC is inverted. The
pin drives push-pull while the frame goes out. The RMT's transmit-done
interrupt then turns the output off, so the ESC can drive the wire. About
30 µs later the ESC replies with 21 bits at 375 kbit/s, GCR-coded. An RMT
receive channel on the same pin records our frame and the reply. The next
timer tick decodes the reply: run lengths, then GCR, checksum, then eRPM
(period = mantissa << exponent µs) or extended telemetry.

#### Flashing the ESC with esc-configurator (passthrough)

The board can stand in for a flight controller, so
[esc-configurator.com](https://esc-configurator.com/) can read, configure
and flash the ESC (for example, to install Bluejay) over the same signal
wire. No extra wiring is needed.

1. Close `idf.py monitor` (or any serial terminal) so the port is free.
2. Power the ESC from its battery, with signal and ground wired as above.
   **Take the propeller off.**
3. In Chrome or Edge (Web Serial), open esc-configurator.com, pick the
   board's serial port (native USB or the USB-UART bridge, either works) and
   press **Connect**, then **Read Setup**.
4. Configure or flash. When you're done, press **Disconnect**.

How it works: when a console port receives an MSP frame (a line starting
with `$`), the firmware switches that port to binary mode and answers as a
Betaflight flight controller. Text output and logs are muted, and the
SimpleFOC Mini driver is disabled. **Read Setup** sends `MSP_SET_PASSTHROUGH`.
The firmware then stops DShot, hands GPIO22 to UART1 in single-wire
open-drain mode at 19200 baud, and relays the BLHeli 4-way interface to the
ESC's bootloader ([main/esc_passthrough.c](main/esc_passthrough.c)). With
DShot stopped the line idles high, and the ESC drops into its bootloader.
On **Disconnect**, or 5 s after the app stops sending keep-alives, the
firmware holds the line low for 100 ms so the ESC leaves its bootloader. It
then restarts DShot at 0 % and the console returns to text.

Notes:

* Only SiLabs (EFM8) ESCs are supported: BLHeli_S and Bluejay, which covers
  this one. BLHeli_32/AM32 (ARM) and old Atmel ESCs are not.
* If **Read Setup** can't find the ESC, unplug the ESC battery, plug it back
  in and press **Read Setup** again. Seeing the line held high at power-up
  sends the ESC straight to its bootloader.
* To test the link without esc-configurator, type `blcheck` in the console.
  It pauses DShot, connects to the bootloader, reads 16 bytes of the
  settings area at 0x1A00 and sends a keep-alive. It prints what worked or
  failed, then resumes DShot. Replug the ESC battery while it runs if it
  reports no answer.
* `p` shows the uptime and the reason for the last reset. If the uptime is
  shorter than expected after esc-configurator connected, opening the serial
  port reset the board. In that case use the other USB port (native USB or
  the USB-UART bridge).
* After flashing, unplug and replug the ESC battery once, so the new firmware
  starts cleanly and detects (bidirectional) DShot.
* The app's motor test (sliders) does nothing; use `t` from the console.
* An MSP session that never enables passthrough ends after 3 s of silence;
  the next MSP frame starts a new one.

The defaults avoid the C6 strapping pins (GPIO4, 5, 8, 9, 15), the USB pins
(12, 13) and the UART0 console pins (16, 17). To change pins,
edit [main/foc_config.h](main/foc_config.h). Set an optional pin to `-1` if
it is not wired. If nSP or nRT is left unconnected, check the board
schematic: the docs do not say whether those pins are pulled up on board.

## ESP32-C6-DevKitC-1 board

The code targets the ESP32-C6-DevKitC-1 (ESP32-C6-WROOM-1 module, 32 header
pins, two USB-C ports). Every pin used above is on the headers, labelled by
GPIO number.

| USB-C port | Connects to | Use |
| --- | --- | --- |
| **UART** | UART0 (GPIO16/17) through the on-board USB-UART bridge | Flashing, monitor, commands |
| **USB** | C6 native USB-Serial-JTAG (GPIO12/13) | Flashing, monitor, commands, JTAG debugging |

Either port works. The firmware takes commands on both and prints to both,
so plug in whichever you like (`idf.py -p COMx flash monitor`). Either port
also powers the board. If flashing does not start, hold **BOOT**, press
**RST**, then release **BOOT**.

Pins left alone on purpose: GPIO8 drives the on-board RGB LED and is a
strapping pin. GPIO9 is the BOOT button. GPIO12/13 are the USB port.
GPIO16/17 are the UART port.

Power the board from USB only. Do not connect the SimpleFOC Mini's 3.3 V pin
(10 mA max) to it. The motor supply (8–35 V) goes only to the SimpleFOC
Mini's screw terminals. Connect one of the dev board's **G** pins to the
SimpleFOC Mini's GND.

## Configuration

All parameters are in [main/foc_config.h](main/foc_config.h):

| Setting | Default | Meaning |
| --- | --- | --- |
| `SUPPLY_VOLTAGE_V` | 12.0 | Bus voltage, used to convert volts to duty |
| `MOTOR_PHASE_RESISTANCE` | 1.525 | Ω per phase (see note below) |
| `MOTOR_POLE_PAIRS` | 7 | Converts mechanical speed to electrical speed |
| `HARD_MAX_CURRENT_A` | 2.0 | Absolute ceiling; the voltage limit can never exceed this × R (3.05 V). Also the stall current. |
| `DEFAULT_CURRENT_LIMIT_A` | 2.0 | Voltage limit at boot = this × R (3.05 V) |
| `DEFAULT_VOLTAGE_V` | 0.4 | Base voltage `v` at boot (~0.26 A) |
| `DEFAULT_VOLTAGE_RAMP_V_S` | 1.0 | Voltage slew rate |
| `DEFAULT_ACCEL_RAD_S2` | 20 | Speed slew rate |
| `DEFAULT_BEMF_K_V_PER_RAD_S` | 0.04 | Speed boost `k`: output voltage = v + k·\|speed\| (tuned for this motor) |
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
| `d` | Disable immediately (EN low, motor coasts) and set ESC throttle to 0 % |
| `t 30` | Hobby ESC throttle in percent, 0–100 |
| `dir 1`, `save`, `edt`, `tlm` | ESC spin direction, save, extended telemetry, telemetry (see [Hobby ESC](#hobby-esc-readytosky-45a-blheli_s--bluejay)) |
| `v 0.8` | Target phase-voltage amplitude in volts |
| `i 0.25` | Target current in amps; sets `v = i × R` |
| `s 10` | Target mechanical speed in rad/s. Negative values reverse. `s 0` holds position (with current flowing). |
| `l 2.0` | Voltage limit in volts, capped by `HARD_MAX_CURRENT_A × R` |
| `r 0.5` | Voltage ramp in V/s |
| `a 50` | Acceleration in rad/s² |
| `k 0.03` | Speed boost in V per rad/s: output voltage = `v` + k·\|speed\|, capped by the limit |
| `u 12.1` | Tell the firmware the real bus voltage |
| `p` | Status: targets, applied values, estimated current, limits, resolution |
| `h` | Help |

A typical first run:

```text
u 12        # actual supply voltage
e           # enable: ramps to the default v 0.4 V (~0.26 A), k 0.04
s 20        # spin up (works to ~60 rad/s with these defaults)
p           # check status
d           # stop
```

## Open-loop tips

* Start with low voltage and raise it until the motor turns smoothly without
  skipping. Open loop draws full current all the time, even when the motor is
  holding still, so the motor and the DRV8313 heat up. Use the smallest
  voltage that works.
* **Vibrating instead of turning above some speed** means the motor lost
  sync. The motor's back-EMF grows with speed and cancels part of the
  applied voltage, so the current (torque) drops until the rotor can't follow
  the field. Fix it with the speed boost `k`, not by raising `v`. The boost
  adds voltage only as speed rises, so the current stays about the same at
  every speed.
  1. Set `v` to the lowest value that runs reliably at low speed (e.g. 5 rad/s).
  2. Go to a speed where it vibrates (e.g. `s 15`) and raise `k` in small
     steps (`k 0.01`, `k 0.02`, …) until it runs smoothly. Then go higher.
  3. If you know the motor's KV (rpm/V), a good starting value is
     k ≈ 60 / (2π · KV · √3) ≈ 5.5 / KV. For example, KV = 200 gives k ≈ 0.028.
  4. `p` shows the output voltage. If it says **CLIPPED BY VOLTAGE LIMIT**,
     you've hit the top speed that `l` / `HARD_MAX_CURRENT_A` allows.
* Too much acceleration also loses sync. Lower `a` if the motor vibrates
  only while speeding up.
* If the motor vibrates but does not turn, lower the acceleration, or check
  `MOTOR_POLE_PAIRS` and the wiring of all three phases.
