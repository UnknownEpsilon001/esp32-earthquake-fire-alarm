# Earthquake + smoke detector — wiring & tuning

## Parts
- ESP32 DevKit
- GY-87 (MPU6050 + HMC5883L + BMP180) — only the MPU6050 accelerometer is used, over I2C
- SW-420 vibration switch module
- MQ-2 analog smoke/gas sensor module
- DFPlayer Mini MP3 module + microSD card + speaker
- Buzzer module (configured active-high after bench test)
- Momentary push button (stop / reset)

## Wiring

| Module | Pin | ESP32 |
|---|---|---|
| GY-87 | VCC_IN | 5V (module has its own 3.3V regulator) |
| GY-87 | GND | GND |
| GY-87 | SDA | GPIO 21 |
| GY-87 | SCL | GPIO 22 |
| GY-87 | FSYNC | GND (tie-off — unused input, don't leave floating) |
| GY-87 | INTA / DRDY / 3.3V | leave unconnected |
| SW-420 | VCC | 3V3 |
| SW-420 | GND | GND |
| SW-420 | DO | GPIO 4 |
| MQ-2 | VCC | 5V (VIN) |
| MQ-2 | GND | GND |
| MQ-2 | DO | 10 kΩ resistor → GPIO 34 |
| MQ-2 divider | GPIO 34 | 15 kΩ resistor → GND |
| MQ-2 | AO | leave unconnected (used only when `SMOKE_USE_DO = false`) |
| DFPlayer | VCC | 5V (VIN) |
| DFPlayer | GND | GND |
| DFPlayer | RX | 1 kΩ resistor → GPIO 17 |
| DFPlayer | TX | GPIO 16 |
| Buzzer module | IN / SIG | GPIO 18 |
| Buzzer module | VCC | 3V3 |
| Buzzer module | GND | GND |
| Button | one leg | GPIO 15 |
| Button | other leg | GND |
| Speaker | + / − | DFPlayer SPK_1 / SPK_2 |

Notes:
- All grounds must be common.
- **Do not connect MQ-2 DO directly to the ESP32.** A 5 V MQ-2 module can put close to 5 V on DO. Use 10 kΩ from DO to the GPIO 34 junction and 15 kΩ from that junction to GND. This scales 5 V to 3.0 V. GPIO 34 is input-only ADC1, so it needs no output capability.
- Power the MQ-2 from 5 V so its heater works correctly. Its heater draws much more current than the logic sensors; if the ESP32 resets, use a stronger regulated 5 V supply and keep the grounds common. The sketch reads DO by default (`SMOKE_USE_DO = true`): DO goes LOW on gas, and the trip point is set with the module's pot. GPIO 34 reads DO as a voltage, and anything under 1000 mV (`SMOKE_DO_LOW_MV`) counts as smoke, because the module's own pull-up plus the divider can leave clean air near 2.1 V, too low for a digital HIGH. If the DO wire comes loose and the resistor to GND stays connected, the junction reads near 0 V and the firmware can report a smoke alarm. To use AO instead, move the divider input from DO to AO and set `SMOKE_USE_DO = false`.
- The 1 kΩ resistor on the DFPlayer RX line cuts the hiss the module makes when it receives 3.3 V logic while running on 5 V. DFPlayer TX connects to GPIO 16 directly.
- SD card: format FAT32 and make a folder named `mp3` in the root. Put `0001.mp3` (earthquake) and `0002.mp3` (smoke) inside it. The names must be exactly four digits. This DFPlayer clone plays files by the order they were copied onto the card, so copy `0001.mp3` first, then `0002.mp3`; if the alarms come out swapped, swap `DF_TRACK_EARTHQUAKE` and `DF_TRACK_SMOKE` in the sketch. If the DFPlayer replies, Serial Monitor reports the file count or a card error. Supply your own recordings and adjust the replay timers for their lengths.
- Use a three-pin buzzer **module**, not a bare two-wire buzzer. This unit behaved active-high despite its label, so `BUZZER_ACTIVE_LOW = false`: LOW is silent and HIGH sounds. Connect a 10 kOhm resistor from GPIO 18 to GND so it remains silent during boot.
- GPIO 15 matches the original build wiring. It is an ESP32 strapping pin, so do not hold the stop button while powering or resetting the ESP32; press it only after boot.
- Power the DFPlayer speaker from a supply that can take the current spike; a weak USB port can brown-out the ESP32 mid-alarm.

## Behaviour
1. In default DO mode, the MQ-2 warms for 20 s. The firmware starts the smoke alarm when the divided DO reading stays below 1000 mV for 3 s. Smoke detection runs independently of the earthquake sensors. In optional AO mode, the firmware waits for 20 s of valid readings and learns a clean-air baseline. It uses the lower of 1600 mV and baseline + 300 mV, with a floor of baseline + 200 mV. An AO reading below 50 mV after the warm-up period reports `SMOKE SENSOR FAULT`.
2. The MPU6050 identity and configuration registers must match, then it must pass 20 consecutive reads followed by 3 s of continuous quiet calibration. Five consecutive read failures force `SENSOR FAULT`. Recovery clears the I2C bus and retries every 2 s. The sketch uses conservative 100 kHz I2C for breadboard stability.
3. After each boot, tap the SW-420 once and verify `tot` increases. Until an edge is observed, telemetry says `SW UNVERIFIED` instead of claiming the complete earthquake detector is armed.
4. Earthquake detection needs **both** motion sensors to agree (`REQUIRE_BOTH_SENSORS = true`):
   - accelerometer: STA/LTA ratio > 4 **and** short-term deviation > 0.045 g, **and**
   - SW-420: ≥ 12 pulses in the last 1 s,

   The combined `AS` result must occupy at least 25% of every 500 ms evidence window. Windowed evidence must then continue for 1 s, with brief gaps up to 300 ms tolerated.

   A direct danger vote is also possible, but only when at least 25% of valid accelerometer samples in a 500 ms window exceed `DANGER_PGA_G`. A raw sensor rail/saturation flag is diagnostic only and cannot create danger by itself. A single peak can display `DANGER`, but it cannot sound the alarm by itself.

   Set `REQUIRE_BOTH_SENSORS = false` for OR logic — either sensor alone fires. More sensitive, more false alarms.
5. The onboard GPIO 2 LED blinks while either detector is warming, validating, calibrating, or waiting for the first SW-420 edge. It turns off when both smoke and earthquake paths are ready and stays solid on during an alarm.
6. Alarm: either confirmed smoke or confirmed earthquake motion latches the same alarm outputs. The DFPlayer plays `/mp3/0001.mp3` for an earthquake or `/mp3/0002.mp3` for smoke, and restarts the track each time it finishes until the stop button is pressed. A confirmed MQ-2 alarm during an earthquake alarm switches the sound to `0002.mp3`. At the same time, the buzzer on GPIO 18 repeats 300 ms ON / 200 ms OFF using its configured polarity.
7. Stop/reset clears pending confirmation and any active alarm. The earthquake path requires 3 s of continuous quiet before re-arming. If smoke is still above threshold, the smoke alarm sounds again after its 3 s confirmation delay.

## Tuning (top of the .ino)
| Constant | Effect |
|---|---|
| `STA_MIN_G` | raise if footsteps/doors trigger it; lower to catch weaker quakes |
| `STA_LTA_MIN` | ratio threshold — raise for fewer false alarms |
| `DANGER_PGA_G` | approximate local acceleration threshold for danger samples |
| `DANGER_MIN_HIGH_DUTY` | fraction of each 500 ms window that must remain dangerous |
| `SENSOR_MIN_HIGH_DUTY` | fraction of each 500 ms window where the configured A/S vote must agree |
| `SW_PULSES_TRIGGER` | SW-420 sensitivity; also turn the pot on the module |
| `TRIGGER_HOLD_MS` | how long shaking must persist before the alarm |
| `REQUIRE_BOTH_SENSORS` | `true` = accel AND SW-420 must agree; `false` = either one fires |
| `DF_VOLUME` | DFPlayer volume, 0 to 30 |
| `DF_LOOP_EARTHQUAKE_MS` / `DF_LOOP_SMOKE_MS` | fallback replay time after a play command, in milliseconds. Choose values that let your recordings finish the message |
| `DF_TRACK_EARTHQUAKE` / `DF_TRACK_SMOKE` | which `/mp3` track number each alarm plays |
| `BUZZER_ACTIVE_LOW` | `false` for this module: LOW silent, HIGH sounds |
| `BUZZER_ON_MS` / `BUZZER_OFF_MS` | buzzer beep and silence durations |
| `SMOKE_WARMUP_MS` | MQ-2 stabilization time after power-up |
| `SMOKE_ABSOLUTE_MV` | AO mode only. Fixed GPIO 34 threshold after the voltage divider |
| `SMOKE_RISE_MV` | AO mode only. Rise above the learned clean-air baseline |
| `SMOKE_DO_LOW_MV` | DO mode only. Readings below this limit count toward smoke confirmation |
| `SMOKE_CONFIRM_MS` | time that the DO or AO alarm condition must persist |

## Calibration
Open Serial Monitor at 115200 baud. Wait for the MQ-2 to warm up in clean air and record its reading and threshold. In DO mode, adjust the module trimmer so clean air reads above 1000 mV and check that the test condition stays below 1000 mV for 3 s. In AO mode, check that the reading reaches its calculated threshold and meets the 3 s confirmation period. Follow the sensor or test product instructions for a controlled bench test and keep open flames away from the assembly.

Mount the earthquake detector on the floor/wall where it will live. It first shows `MPU VALIDATING`, then `SW UNVERIFIED`; tap the SW-420 and verify `tot` increases. After quiet calibration it should reach `armed`, not `SENSOR FAULT`. A short hard tap may display `DANGER` but must not alarm. Sustained shaking for more than 1 s should raise the duty values, show `D` or `V`, reach `quake 1.0/1.0s`, and alarm. `mpu q` should remain near 100%. `pga~` is approximate local acceleration, not Richter magnitude; `SAT` means the accelerometer clipped and the number is only a lower bound.

This MQ-2 addition is a prototype indicator, not a certified life-safety smoke alarm. Keep a certified smoke detector installed and test it according to its manufacturer instructions.
