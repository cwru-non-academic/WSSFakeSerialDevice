# HUZZAH32 WSS BLE simulator

An Adafruit HUZZAH32 ESP32 Feather that responds to WSS commands over Bluetooth Low Energy. It uses the Arduino Uno simulator's reply rules and indicates simulated stimulation with its built-in red LED on GPIO 13. [Arduino Uno serial simulator](../UnoFakeWSSSerialDevice/)

**Hardware untested.** The firmware builds and host-side checks passed. Flashing a HUZZAH32, connecting with the WSS CLI over BLE, and observing the physical LED still need verification.

## Build and flash

With PlatformIO installed, connect the HUZZAH32 over USB. Build and upload the firmware from this folder.

```sh
pio run -e featheresp32
pio run -e featheresp32 -t upload
```

The firmware advertises as `WSS`. It exposes Nordic UART Service `6E400001-B5A3-F393-E0A9-E50E24DCCA9E`, with client writes on `6E400002-B5A3-F393-E0A9-E50E24DCCA9E` and reply notifications on `6E400003-B5A3-F393-E0A9-E50E24DCCA9E`. The client can subscribe and send its first WSS command without pairing or a WSS handshake.

## Check with the WSS CLI

Keep the simulator as the only WSS-compatible peripheral nearby. Open the CLI from the `CLI_CSharp_WSS_Application` checkout and select it by name.

```sh
dotnet run --project src/CLI_CSharp_WSS_Application.csproj -- --transport=ble --ble-device-name=WSS
```

1. Use `status` to check that the controller reaches `Ready=True`. This exercises the normal setup replies.
2. Enter `start` and then `analog ch1 50 3 10`. The red LED stays on while a channel has both nonzero amplitude and pulse width.
3. Enter `analog ch1 0 3 10`. The red LED turns off when no channel meets that condition.
4. Enter `quit` and repeat the connection using `--ble-auto` in place of `--ble-device-name=WSS`. The board resumes advertising and clears its LED on disconnect.

The WSS command behavior is adapted from the serial simulator under its [MIT license](LICENSE).
