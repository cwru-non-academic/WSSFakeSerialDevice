# WSSFakeSerialDevice

These projects emulate a WSS device so you can check serial or Bluetooth Low Energy (BLE) communication without a WSS. The microcontroller folders are separate PlatformIO projects. The Python simulator runs directly on a computer with a compatible Bluetooth adapter.

| Folder | What it contains | Test status |
| --- | --- | --- |
| [UnoFakeWSSSerialDevice](UnoFakeWSSSerialDevice/) | Arduino Uno firmware that receives WSS commands over USB serial, sends simulated replies, and drives the built-in LED. Includes a [Python serial test script](UnoFakeWSSSerialDevice/test/test_wss_serial.py). | Tested on Arduino Uno. |
| [ESP8266FakeWSSSerialDevice](ESP8266FakeWSSSerialDevice/) | Serial simulator firmware for the Adafruit HUZZAH ESP8266. | Hardware untested. |
| [Huzzah32FakeWSSBleDevice](Huzzah32FakeWSSBleDevice/README.md) | BLE simulator firmware for the Adafruit HUZZAH32 ESP32 Feather. Advertises as `WSS` with the Nordic UART Service, mirrors the Uno's replies, and uses the red LED for simulated stimulation. | **Hardware untested.** Firmware builds and host-side checks passed. Flashing, live BLE discovery and communication, and the on-board LED still need verification. |
| [PythonFakeWSSBleDevice](PythonFakeWSSBleDevice/README.md) | Python BLE simulator that hosts the same Nordic UART Service and prints simulated stimulation changes in the terminal. | Protocol tests and a live BLE exchange from Linux to a Raspberry Pi 5 passed. macOS and Windows hardware checks are pending. |

## Build, upload, and verify the Arduino Uno

Install PlatformIO Core and connect the Arduino Uno by USB. Use `pio device list` to identify its serial port. Build and upload from the repository root.

```bash
cd UnoFakeWSSSerialDevice
pio run -e uno
pio run -e uno -t upload
```

If several ports are present, add `--upload-port` followed by the Uno's port to the upload command. Close any serial monitor before uploading or testing.

The Uno host tester requires Python 3.10+ and PySerial. In a Python environment with PySerial installed (`python -m pip install pyserial`), run this from the Uno project directory. Replace `/dev/ttyACM0` with the Uno's port, such as `COM5` on Windows.

```bash
python test/test_wss_serial.py --port /dev/ttyACM0 --clear-only
```

Look for `CLEAR result: PASS`. Omit `--clear-only` to exercise the built-in LED with the same port. This board verifies serial exchange and LED behavior. It produces no stimulation output.

The Uno simulator sends canned replies without checking command order or parameter ranges. The Python test script checks a two-way reply and alternates streaming commands every half second. The LED lights up when at least one channel has both nonzero amplitude and nonzero pulse width.

The Uno resets when the serial port opens and can miss the first command. Allow at least two setup attempts so the API can retry after the reset.

## Build the ESP8266 and HUZZAH32 firmware

For the ESP8266, run `pio run -e huzzah` from `ESP8266FakeWSSSerialDevice/`.

The [HUZZAH32 guide](Huzzah32FakeWSSBleDevice/README.md) covers building, flashing, and checking the BLE simulator.
