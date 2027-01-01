# LED Status and Error Codes

This reference documents all blink patterns of the powermeter's onboard RGB LED (Arduino Nano 33 BLE & Seeed Studio XIAO nRF52840 Sense).

## State and Error Code Table

| State / Code | Enum Value (`LedStatusCode`) | Color | Blink Pattern | Meaning | Power Output | Recommended Action |
| :--- | :---: | :--- | :--- | :--- | :--- | :--- |
| **Advertising** | – | **Blue** | 1× short (`40 ms` every `2.0 s`) | BLE advertising active, ready to connect. | none (not measuring) | Connect with a bike computer or the web app (`30 s` timeout → Sleep). |
| **Sleep (entry)** | – | **Red** | 1× long (`200 ms`), then off | Device is entering `SYSTEMOFF` (deep sleep). | none | Move the crank (IMU wake-on-motion) to wake up. |
| **Measuring – OK** | `0` (`Ok`) | **Green** | `1.5 s` solid on entry, then 1× short (`30 ms` every `4.0 s`) | Normal operation: sensor(s), flash config, and zero offset are valid. | normal (dual- or single-sided) | No action required. |
| **Measuring – No Sensor** | `1` (`NoSensor`) | **Red** | **2×** (`60 ms` on, `80 ms` off, `60 ms` on; period `1.5 s`) | No HX711 sensor detected or timeout (`> 500 ms` without data). | `0 W` | Check HX711 wiring (`DT`/`SCK`, power supply). |
| **Measuring – Missing Config** | `2` (`MissingConfig`) | **Red** | **3×** (`60 ms` on, `80 ms` off, `60 ms` on, `80 ms` off, `60 ms` on; period `1.5 s`) | Flash configuration is missing or invalid (`crankLengthMm` or no connected side has a valid `scale`). | `0 W` | Open the web app ([docs/index.html](./index.html)) under *Configuration & Calibration* to save crank length and run the 2-point scale calibration. |
| **Measuring – Zero Offset Needed** | `3` (`NeedsZeroOffset`) | **Yellow** | **1×** (`100 ms` every `1.5 s`) | Flash configuration is valid, but at least one active channel has no valid zero offset in retained RAM yet (e.g. after a cold start). BLE flag `OffsetCompensationIndicator` (Bit 12 in `0x2A63`) is also set. | `0 W` | Keep the crank still and unloaded, then run zero-offset calibration (bike computer or *Zero* button in the web app). |
| **Measuring – Partial Calibration (Fallback)** | `4` (`PartialCalibration`) | **Yellow** | **2×** (`80 ms` on, `100 ms` off, `80 ms` on; period `2.0 s`) | Both HX711 sensors are connected and `crankLengthMm` is valid, but only **one** side has a valid `scale` in flash. Running in single-sided fallback (`pedalBalanceAvailable = false`). | calibrated side × 2 | Calibrate the missing side in the web app to enable dual-sided power and pedal balance. |

## Priority Order in `Measuring` State

When multiple conditions apply simultaneously, the highest-priority code is displayed:

1. `NoSensor` (`2× Red`)
2. `MissingConfig` (`3× Red`)
3. `NeedsZeroOffset` (`1× Yellow`)
4. `PartialCalibration` (`2× Yellow`)
5. `Ok` (`1× Green`)
