# USB CDC CAN settings protocol

The device presents a USB CDC ACM virtual serial port using TinyUSB. The
virtual COM port's baud-rate setting is ignored; the configured rate applies
to the CAN bus. This protocol is ASCII text, with one command per line ending
in LF (`\n`) or CRLF. Responses are CRLF-terminated. Commands and field names
are case-sensitive. The maximum command length is 127 bytes.
The current development USB IDs are VID `0xCAFE`, PID `0x4010`; replace these
with IDs assigned to the product before production distribution.

A browser-based Web Serial console is available in [`web/`](../web/). See
[`web/README.md`](../web/README.md) for local launch instructions.

## Live status packet

When CDC is configured, the firmware sends one 42-byte binary status frame
every 500 ms. Status frames and ASCII command responses share the CDC byte
stream; the PC application must recognize the binary frame header rather than
assuming every received byte is text. Status is skipped if USB is not
configured or the TX queue cannot accept the complete frame. Sequence-number
gaps indicate skipped or lost samples.

All multibyte fields are unsigned little-endian integers. Offsets are from the
start of the frame:

| Offset | Size | Field |
| ---: | ---: | --- |
| 0 | 2 | Magic bytes `0x43 0x53` (`CS`) |
| 2 | 1 | Protocol version, currently `1` |
| 3 | 1 | Total frame length, `42` |
| 4 | 2 | Sequence number; wraps at 65535 |
| 6 | 1 | Logger mode: `0` standby, `1` idle, `2` running, `3` error |
| 7 | 4 | Total frames appended to the current log session |
| 11 | 4 | Total log bytes written in the current session |
| 15 | 2 | RAM-buffer loss counter, saturates at 65535 |
| 17 | 2 | Hardware RX FIFO loss counter, saturates at 65535 |
| 19 | 2 | SD write-error counter, saturates at 65535 |
| 21 | 4 | CAN1 total frames received since boot |
| 25 | 2 | CAN1 receive rate, frames/second |
| 27 | 1 | CAN1 state |
| 28 | 4 | CAN2 total frames received since boot |
| 32 | 2 | CAN2 receive rate, frames/second |
| 34 | 1 | CAN2 state |
| 35 | 4 | CAN3 total frames received since boot |
| 39 | 2 | CAN3 receive rate, frames/second |
| 41 | 1 | CAN3 state |

Channel state values are `0` disabled, `1` error-active, `2` warning,
`3` error-passive, `4` bus-off, and `5` protocol-status read error. Receive
rates are measured over the preceding 500 ms and saturate at 65535.

## Commands

| Command | Result |
| --- | --- |
| `HELP` | Lists the available commands. |
| `GET` | Returns the current settings for all three CAN channels. |
| `SET CAN1 <field> <value>` | Changes one channel's setting in RAM and applies it immediately while in standby. Use `CAN2` or `CAN3` for the other channels. |
| `SAVE` | Writes the current settings to `0:/CANCFG.TXT` on the SD card. |
| `LOAD` | Reads `0:/CANCFG.TXT` and applies it. |
| `DEFAULTS` | Applies defaults in RAM; follow with `SAVE` to persist them. |
| `START` | Starts a new logging session; the SD configuration is read and applied first. |
| `STOP` | Flushes and closes the current logging session. |

`START` and `STOP` use the same start/stop lifecycle as the physical button;
the button remains enabled. `START` is accepted only in standby and responds
with `OK STARTED` or `ERR START_FAILED`. `STOP` is accepted only while logging
and responds with `OK STOPPED` or `ERR STOP_FAILED`. Invalid-state requests
return `ERR BUSY` or `ERR NOT_LOGGING`, respectively.

`SET` is accepted only in standby. `SAVE`, `LOAD`, and `DEFAULTS` are also
restricted to standby so that SD access or CAN reinitialization cannot
interrupt a capture. A button press that starts logging always reads the SD
configuration first and applies it before opening the log file. If no settings
file exists, the firmware creates one with defaults: all channels enabled in
classic CAN mode at 125,000 bit/s, listen-only, with all frame types accepted.
Setting `listen_only=0` places that channel in normal mode, where it may
acknowledge received traffic; listen-only is the safe default.

Supported `SET` fields and values:

| Field | Values |
| --- | --- |
| `enabled` | `0` or `1` |
| `mode` | `classic` or `fd` |
| `nominal_bitrate` | Decimal bit/s, from 10,000 through 1,000,000 |
| `data_bitrate` | Decimal bit/s, from 10,000 through 5,000,000 |
| `brs` | `0` or `1`; requires `mode fd` |
| `listen_only` | `0` or `1`; defaults to `1` |
| `auto_retransmission` | `0` or `1` |
| `accept_standard` | `0` or `1` |
| `accept_extended` | `0` or `1` |
| `accept_remote` | `0` or `1` |

Rates must also have an exact bit-timing solution for the 80 MHz FDCAN kernel
clock and STM32G474 timing limits. Unsupported rates return
`ERR INVALID_VALUE`. Data bitrate is used for CAN FD; classic mode still
requires a valid data-bitrate value in the settings.

## Responses

Successful setting changes return `OK SET`. `GET` returns:

```text
OK BEGIN
CAN1 enabled=1 mode=classic nominal_bitrate=125000 data_bitrate=125000 brs=0 listen_only=1 auto_retransmission=1 accept_standard=1 accept_extended=1 accept_remote=1
CAN2 enabled=1 mode=classic nominal_bitrate=125000 data_bitrate=125000 brs=0 listen_only=1 auto_retransmission=1 accept_standard=1 accept_extended=1 accept_remote=1
CAN3 enabled=1 mode=classic nominal_bitrate=125000 data_bitrate=125000 brs=0 listen_only=1 auto_retransmission=1 accept_standard=1 accept_extended=1 accept_remote=1
OK END
```

Other successes return `OK SAVED`, `OK LOADED`, or `OK DEFAULTS (use SAVE to
persist)`. Errors begin with `ERR`, for example `ERR BUSY`, `ERR INVALID_BUS`,
`ERR INVALID_VALUE`, `ERR CAN_APPLY_FAILED`, `ERR NO_CONFIG`, or `ERR SD`.

## Configuration file

`CANCFG.TXT` is plain UTF-8/ASCII key-value text, version 1. It contains
`version=1` followed by ten keys per channel, for example:

```text
version=1
can1.enabled=1
can1.mode=classic
can1.nominal_bitrate=125000
can1.data_bitrate=125000
can1.brs=0
can1.listen_only=1
can1.auto_retransmission=1
can1.accept_standard=1
can1.accept_extended=1
can1.accept_remote=1
```

The same ten keys are required for `can2` and `can3`. Unknown, duplicate,
missing, malformed, or unsupported values invalidate the file; the firmware
does not silently replace an invalid file with defaults.

## Example

Set CAN1 to FD with 500 kbit/s nominal, 2 Mbit/s data, and bitrate switching,
then persist it:

```text
SET CAN1 mode fd
SET CAN1 nominal_bitrate 500000
SET CAN1 data_bitrate 2000000
SET CAN1 brs 1
SAVE
```
