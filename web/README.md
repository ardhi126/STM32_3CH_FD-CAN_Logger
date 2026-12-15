# CAN Logger Web Serial Console

A dependency-free browser interface for the STM32 3-channel CAN logger.

## Run locally

1. Connect the logger over USB.
2. From the repository root, start a local static server:

   ```sh
   python3 -m http.server 8000
   ```

3. Open `http://localhost:8000/web/` in current Chrome or Edge.
4. Choose **Connect device** and select the `0xCAFE / 0x4010` CAN Logger.

Web Serial is available only in supported browsers and secure contexts.
`localhost` is treated as secure; when hosted on another computer, serve the
page over HTTPS. The serial port's baud-rate setting is ignored by the logger.

## Features

- Decodes the 42-byte status frame and displays logger state, session counters,
  per-bus rate, frame totals, and protocol state.
- Separates binary telemetry from newline-terminated command responses,
  including when USB reads split or combine packets.
- Sends `START` and `STOP` commands, while the device's physical button remains
  functional.
- Reads, updates, saves, loads, and restores CAN configuration using the
  documented `GET`, `SET`, `SAVE`, `LOAD`, and `DEFAULTS` commands.
- Loads `0:/CANCFG.TXT` automatically on live serial connection, then reads the
  applied channel settings. If the SD restore fails, the current device RAM
  settings are still read and the failure is shown in the status and console.

See [the serial protocol](../docs/serial_protocol.md) for the packet layout and
supported settings.
