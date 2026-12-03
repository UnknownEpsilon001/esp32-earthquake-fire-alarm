# ESP32 Earthquake and Fire Alarm

An Arduino prototype with two alarm functions. The earthquake alarm uses an MPU6050 and SW-420 to detect local shaking. The fire alarm uses an MQ-2 smoke and gas sensor. Both alarms use a buzzer and a DFPlayer Mini, and the stop button silences either one. The fire alarm takes priority if an earthquake alarm is already playing.

Use this project for bench experiments. Keep a certified smoke alarm installed and follow official earthquake alerts.

## Hardware

Use a classic ESP32 DevKit, a GY-87 with an MPU6050, an SW-420 module, an MQ-2 module, a DFPlayer Mini with a microSD card and speaker, a three-pin buzzer module, and a momentary push button. The [parts list](Component.txt) includes the resistors and power supply.

| Signal | ESP32 connection |
| --- | --- |
| GY-87 SDA / SCL | GPIO 21 / GPIO 22 |
| SW-420 DO | GPIO 4 |
| MQ-2 DO | GPIO 34 via a 10 kΩ / 15 kΩ voltage divider |
| DFPlayer RX / TX | GPIO 17 via a 1 kΩ series resistor / GPIO 16 |
| Buzzer signal | GPIO 18 with a 10 kΩ pull-down |
| Stop button | GPIO 15 to GND |
| Onboard status LED | GPIO 2 |

Follow the [wiring and tuning guide](earthquake_detector/WIRING.md) for power rails and the complete pinout. Open [wiring.html](earthquake_detector/wiring.html) in a browser after cloning or downloading the repository to see the diagram. Tie all grounds together. Route MQ-2 DO through 10 kΩ to GPIO 34 and place 15 kΩ from GPIO 34 to GND before you connect the powered module.

## Prepare the alarm audio

Provide two short MP3 recordings. Use a blank FAT32 microSD card up to 32 GB and create an `mp3` folder at its root. Copy the files in this order.

| Copy order | Card path | Alarm |
| --- | --- | --- |
| 1 | `/mp3/0001.mp3` | Earthquake |
| 2 | `/mp3/0002.mp3` | Smoke |

The main sketch selects files by their position on the card. Copy each file separately and use the card for these two files. Set `DF_LOOP_EARTHQUAKE_MS` and `DF_LOOP_SMOKE_MS` to suit your recordings. The defaults are 17.8 s and 21.2 s.

## Build and upload

1. Install Espressif's ESP32 board package using the [Arduino setup guide](https://docs.espressif.com/projects/arduino-esp32/en/latest/installing.html).
2. Open [earthquake_detector.ino](earthquake_detector/earthquake_detector.ino) in Arduino IDE. Select **ESP32 Dev Module** and the port for your board, then upload.
3. Open Serial Monitor at **115200 baud**. Let the MQ-2 warm up for 20 seconds in clean air. Tap the SW-420 once and check that the `tot` counter increases, then let the assembly settle until the monitor shows `armed`.

For Arduino CLI, run these commands from the repository root with the Espressif ESP32 core installed.

```sh
arduino-cli compile --fqbn esp32:esp32:esp32 earthquake_detector
arduino-cli compile --fqbn esp32:esp32:esp32 df_test
```

Both sketches use libraries supplied with the ESP32 core. The main sketch uses `Wire` and sends DFPlayer commands over UART.

## Bench checks

- **Motion.** Watch the Serial Monitor while you shake the mounted assembly. The default detector checks for sustained agreement between the MPU6050 and SW-420 or sustained high acceleration from the MPU6050. The reported `pga~` is approximate local acceleration in g.
- **MQ-2.** The default DO mode treats a GPIO 34 reading below 1,000 mV for three seconds as an alarm after warm-up. A low reading in clean air calls for a check of the divider, connection, and module trimmer. The wiring guide covers the optional AO mode and its tuning.
- **Audio and stop button.** Use the separate [DFPlayer bench sketch](df_test/df_test.ino) to check UART replies before testing the whole build. In the bench sketch, send `r` from Serial Monitor to play the first file by position. Test both alarms and press stop to silence them. If the MQ-2 still indicates smoke, the alarm can sound again after three seconds.

Both sketches compile for `esp32:esp32:esp32` with Espressif's Arduino core 3.3.11. Check sensor calibration, playback, and stop behavior on your assembled hardware.

## License

Copyright 2026 UnknownEpsilon001.

The firmware and project documentation use the [Apache License 2.0](LICENSE).
