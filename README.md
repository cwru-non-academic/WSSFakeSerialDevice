# WSSFakeSerialDevice

These firmware projects emulate a WSS device so you can check serial or Bluetooth Low Energy (BLE) communication without a WSS. Each folder is a separate PlatformIO project with its own `platformio.ini`.

| Folder | What it contains | Test status |
| --- | --- | --- |
| [UnoFakeWSSSerialDevice](UnoFakeWSSSerialDevice/) | Arduino Uno firmware that receives WSS commands over USB serial, sends simulated replies, and drives the built-in LED. Includes a [Python serial test script](UnoFakeWSSSerialDevice/test/test_wss_serial.py). | Tested on Arduino Uno. |
| [ESP8266FakeWSSSerialDevice](ESP8266FakeWSSSerialDevice/) | Serial simulator firmware for the Adafruit HUZZAH ESP8266. | Hardware untested. |
| [Huzzah32FakeWSSBleDevice](Huzzah32FakeWSSBleDevice/README.md) | BLE simulator firmware for the Adafruit HUZZAH32 ESP32 Feather. Advertises as `WSS` with the Nordic UART Service, mirrors the Uno's replies, and uses the red LED for simulated stimulation. | **Hardware untested.** Firmware builds and host-side checks passed. Flashing, live BLE discovery and communication, and the on-board LED still need verification. |

## Arduino Uno serial notes

The Uno simulator sends canned replies without checking command order or parameter ranges. The Python test script checks a two-way reply and alternates streaming commands every half second. The LED lights up when at least one channel has both nonzero amplitude and nonzero pulse width.

The Uno resets when the serial port opens and can miss the first command. Allow at least two setup attempts so the API can retry after the reset.
