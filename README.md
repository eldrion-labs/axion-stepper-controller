# Axion Stepper Controller

Axion is an open-source stepper motor controller board built around the RP2040, TMC2209, and AS5601, designed for NEMA 8/11/14 motors. It's the first board in [Eldrion Labs](https://eldrionlabs.com)'s line of motion-control hardware.

This repo contains the hardware design files, the CircuitPython firmware, and example projects for Axion. The driver library (TMC2209 control, trapezoidal motion profiles, StallGuard homing, encoder and display support) currently lives in this repo under [`firmware/lib/`](firmware/lib).

## Features

- XIAO-footprint microcontroller: RP2040 (bench-tested), RP2350 (run on hardware: basic motion from a CSV sequence), ESP32-C6 (experimental, not yet run on hardware)
- One `config.json` for motor profiles, terminal pin modes and attached I2C modules
- TMC2209 stepper driver with StallGuard sensorless homing
- AS5601 magnetic encoder for closed-loop position feedback
- Reverse polarity protection (crowbar TVS + PTC fuse)
- Compact "hat" board form factor
- Full CircuitPython support: trapezoidal motion profiles, synchronized multi-axis moves

## Repository structure

```
axion-stepper-controller/
├── hardware/          # KiCad schematic, PCB layout, gerbers, BOM
├── firmware/          # CircuitPython firmware: copy its contents to the board
│   ├── code.py        #   starts the sequence runner (lib/axion_runner.py)
│   ├── config.json    #   board, motor profiles, IO, I2C modules
│   ├── lib/           #   axion_* driver library + Adafruit dependencies
│   ├── CSV Sequence Scripts/   # example sequences
│   └── Tests/         #   hardware bring-up tests (copy one to the board as code.py)
├── examples/          # Example projects built on Axion
├── docs/              # Additional documentation
├── LICENSE-HARDWARE   # License covering hardware/ design files
├── LICENSE-SOFTWARE   # License covering firmware/ and examples/
└── README.md
```

## Getting started

1. Install [CircuitPython](https://circuitpython.org/) on the XIAO board fitted to your Axion.
2. Copy `code.py`, `config.json` and the `lib/` folder from [`firmware/`](firmware) to the board.
3. Edit `config.json`: set `"motor"` to the profile that matches your motor (or add your own under `"motors"`), and enable or disable the I2C modules you have attached.
4. Copy one of the files from `firmware/CSV Sequence Scripts/` to the board as `sequence.csv`. The command list is documented at the top of `lib/axion_runner.py`.
5. Wire your stepper motor and power supply per the diagrams in `docs/`.

## Configuration

`config.json` describes the hardware; the sequence CSV describes the motion.

| Section | What it sets |
|---|---|
| `board` | MCU board type (`"auto"` detects it), Axion PCB `revision` (`"1.0"` or `"1.1"`), optional pin and step-generator overrides |
| `motor` / `motors` | Active motor profile name, and the named profiles (currents, speed limits, ramps, microstepping) |
| `io` | Mode and trigger polarity of the terminal pins (D1-D3 on v1.0, D0-D2 on v1.1) |
| `thermistor` | v1.1 board temperature sensor: divider wiring, NTC constants, derate (`warn_c`) and shutdown (`limit_c`) limits |
| `led` | Status LED brightness |
| `i2c.modules` | Attached I2C modules and their settings: `as5601` (encoder), `display` (SSD1306 OLED), `sc16is752` (dual UART + GPIO bridge) |

A module that is enabled but does not answer on the bus prints a warning and the driver runs without it. To add a new I2C module, see the notes at the top of `firmware/lib/axion_modules.py`.

### SC16IS752 serial and solenoid bridge

An SC16IS752 breakout (such as the CJMCU-752) on the I2C bus adds two serial ports and eight GPIO. The `sc16is752` module uses them for:

- **Channel A**: a Hamilton PSD/4 syringe pump in DT protocol (`pump_init`, `pump_valve`, `pump_aspirate`, `pump_dispense`, `pump_move`, raw `pump` commands)
- **Channel B**: an external system that uses the same `/1…R<CR>` framing (`ext`, `ext_wait`)
- **GPIO0–3**: four solenoid drivers (`solenoid, n, on|off` or `solenoid, n, pulse, seconds`)
- **GPIO4–7**: spare inputs or outputs, with their power-up modes set in `config.json` (`gpio_mode`, `gpio`, `gpio_read`, `gpio_wait`)

Set `crystal_hz` to the crystal fitted on your breakout, or every baud rate will be wrong. The chip's UART pins are logic level, so an RS232 device needs a MAX3232-type level shifter. Fit pull-downs on the solenoid driver inputs, because the GPIO pins float until the firmware configures them. The settings are documented in `firmware/lib/axion_serial_io.py`, and `sequence-pump_solenoids.csv` is a worked example.

## Board support

| Board | Step generation | Status LED | Status |
|---|---|---|---|
| XIAO RP2040 | PIO | NeoPixel | Bench-tested |
| XIAO RP2350 | PIO | NeoPixel | Run on hardware (v1.0 board): basic motion from a CSV sequence. No thermistor reading on v1.1 (D3 is not analog) |
| XIAO ESP32-C6 | `pulseio` (RMT), blocking chunks | Single LED blink patterns | Experimental, not yet run on hardware; expect a lower top speed |

## Examples

- **Ouija Board Gantry** — CoreXY planchette movement
- **Zoetrope** — synchronized strobe LED and rotation
- **Flameless Candle** — ambient flicker motion node

See `examples/` for full code and wiring notes.

## Hardware revisions

| Revision | Notes |
|---|---|
| v1.0 (Build 1) | Initial release. D0 drives the TMC2209 enable; D1-D3 are IO terminals. |
| v1.1 | D0-D2 are IO terminals; D3 reads a 10k NTC thermistor under the TMC2209. The TMC2209 enable is hard-wired (RC to GND), so firmware switches the outputs on and off over UART. |

Set `"revision"` in the `board` section of `config.json` to match your PCB. The shipped `config.json` is set for v1.1; on a v1.0 board change it to `"1.0"` and rename the `io` entries to `d1`-`d3`. A v1.0 setting on a v1.1 board drives D0, which is a user terminal there.

The v1.1 thermistor needs D3 to be an analog pin. Only the XIAO RP2040 has one there; on the XIAO RP2350 and ESP32-C6 the firmware prints a warning and runs without temperature monitoring.

## Thermal and current

- On v1.1 and later, motor current is set in amps RMS per motor profile (`run_amps`, `hold_amps`, `rsense_ohms`, with `rated_current_a` for reference). The shipped defaults are about 75% of rated current for continuous running, with hold at 20-25%.
- Raising the current toward the rated value makes the motor run hot, and the board with it. At `warn_c` (75 C by default) the firmware prints a warning, flashes the status LED yellow and cuts the run current to 75% until the board cools 5 C. At `limit_c` (85 C) it shuts the driver down.
- Mount the board on standoffs with an air gap, not flat against the motor. A motor running continuously can reach 85 C on its body, and that heat soaks straight into the board.
- The XIAO module is rated to 70 C, below the driver's limits, so keep the board well under the thermal warning in normal use.

## License

Hardware design files are licensed under [LICENSE-HARDWARE](LICENSE-HARDWARE). Firmware and example code are licensed under [LICENSE-SOFTWARE](LICENSE-SOFTWARE) (MIT).

## About Eldrion Labs

Eldrion Labs designs open-source motion control hardware. Axion is the first board in a planned line named after subatomic particles.

- Website: [eldrionlabs.com](https://eldrionlabs.com)
- Contact: skalahar@eldrionlabs.com
