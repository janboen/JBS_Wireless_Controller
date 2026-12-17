# JBS Wireless Controller (“Luger”)

DIY wireless handheld throttle for **Carrera** slot car racing.

The **JBS “Luger”** is the NRF24 handheld controller used with the **JBS Base Station**
(analogue + digital) and **JBS Digi Station** (digital only). It samples the hall-effect
trigger and the curve / brake pots, shapes the throttle and sends throttle + lane-change
data over 2.4 GHz to the station.

**License:** [GNU GPL v3.0 or later](LICENSE)

---

## Features

- Hall-effect trigger (A6) with mechanical travel calibration and deadzone handling
- **Curve** pot (A1) and **brake / coast** pot (A0), 11 discrete positions each
- Brake / coast pump, power kick on launch and adjustable minimum speed (vMin)
- NRF24L01+ pairing with the station (pair channel **100**; race channel **108–124**, preference **116**)
- Controller ID and trigger / pot calibration stored in **EEPROM**
- Two status LEDs: NRF link (off / blink / on) and function indication
- USB Serial debug at **38400** baud
- Board auto-detection: **Arduino Nano** (ATmega328P, 16 MHz) or **LGT8F328P** (32 MHz)
- Optional lab-only servo trigger rig (`CALIB_SERVO_TRIGER` in `handheld_config.h`)

### Button functions

| Action | Mode |
|--------|------|
| **Top** short press | Enter NRF connect / pairing mode |
| **Top** long press (rear release or both held) | Trigger calibration (`CAL`) |
| **Rear** long press while top released and trigger at rest | Minimum speed adjustment (`VMIN`) |
| Hold **rear** at power-up | Pot calibration (`POTCAL`) |

---

## Hardware (typical)

| Part | Role |
|------|------|
| Arduino **Nano** (ATmega328P) or **LGT8F328P** | MCU |
| **NRF24L01+** | 2.4 GHz link to station |
| Hall sensor + trigger magnet(s) | Throttle input |
| Curve / brake pots | Throttle shape and brake / coast |
| Top and rear buttons | Pairing, calibration, lane change |
| Status LEDs | Link / function indication |

### Pins

| Function | Pin |
|----------|-----|
| Brake / coast pot | **A0** |
| Curve pot | **A1** |
| NRF CE / CSN | **A2** / **A3** |
| Rear button | **A4** |
| Top button | **A5** |
| Hall trigger | **A6** |
| Noise seed | **A7** |
| NRF status LED | **D2** |
| Function LED | **D3** |
| Servo calibration (lab only) | **D9** |
| NRF SPI | **D11–D13** (hardware SPI) |

Pin definitions and EEPROM layout are in `handheld_config.h`.

---

## Firmware

| Item | Detail |
|------|--------|
| Sketch | `Handheld_Controller_nrf24.ino` |
| Config | `handheld_config.h` |
| Boards | Arduino Nano (ATmega328P) or LGT8F328P |
| Library | [RF24](https://github.com/nRF24/RF24) (`Servo` only when `CALIB_SERVO_TRIGER` is enabled) |
| Serial monitor | **38400** baud |

### Build / flash

1. Open the folder in Arduino IDE or CLI.
2. Install **RF24**.
3. Select **Arduino Nano** (ATmega328P, 16 MHz) or **LGT8F328P** (32 MHz).
4. Upload `Handheld_Controller_nrf24.ino`.

---

## Protocol

The handheld speaks the JBS NRF24 pairing and runtime protocol described in the station
repositories ([JBS Base Station](https://github.com/janboen/JBS_BaseStation) /
[JBS Digi Station](https://github.com/janboen/JBS_DigiStation), `NRF_PROTOCOL.md`).
Pairing uses channel **100**; after ACK the link moves to the station's race channel.

---

## Repository layout

| Path | Purpose |
|------|---------|
| `Handheld_Controller_nrf24.ino` | Setup / loop, input sampling, throttle shaping, NRF link, EEPROM |
| `handheld_config.h` | Pins, EEPROM addresses, trigger and pot constants |
| `ARCHITECTURE_BASELINE.md` | Baseline responsibilities and refactor notes |

---

## Related JBS projects

- **JBS Base Station** — analogue + digital base station (Mega 2560)
- **JBS Digi Station** — digital-only station (Nano class)

All are hobby / DIY projects for personal Carrera use.

---

## Disclaimer

Not affiliated with Carrera Toys GmbH. Use at your own risk.
