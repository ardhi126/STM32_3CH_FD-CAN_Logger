# canlog2csv — CAN Logger .BIN → CSV / ASC converter

Fast command-line converter for .BIN captures written by the CAN Logger
device. No GUI, no dependencies: one small native executable.

```
canlog2csv LOG00000.BIN               # CSV to stdout
canlog2csv LOG00000.BIN -o LOG00000.csv   # CSV file
canlog2csv LOG00000.BIN -o LOG00000.asc   # Vector ASC (format picked from extension)
canlog2csv LOG00000.BIN -f asc -o out.asc --fd --brs
```

The logger writes one numbered file per logging session (`LOG00000.BIN`,
`LOG00001.BIN`, ... selected by button press), so convert whichever file(s)
you want.

## Input format

Packed little-endian record, 80 bytes (from the logger's `CanLogRecord`):

| offset | size | field         | notes                                  |
|-------:|-----:|---------------|----------------------------------------|
| 0      | 8    | timestamp_us  | receive time in us (FDCAN hardware capture, session-relative) |
| 8      | 4    | id            | arbitration ID (standard/extended)     |
| 12     | 1    | dlc           | payload byte count 0..64               |
| 13     | 1    | bus_id        | 1, 2 or 3 (FDCAN instance)             |
| 14     | 1    | brs           | FD bit-rate-switch flag (0/1)          |
| 15     | 64   | data          | CAN FD payload (`dlc` bytes are used)  |
| 79     | 1    | is_rtr        | remote frame flag                      |

A trailing partial record (file size not a multiple of 80) is reported on
stderr and skipped.

## Options

| option        | meaning                                                        |
|---------------|----------------------------------------------------------------|
| `-o FILE`     | output file (default: stdout)                                 |
| `-f csv\|asc` | output format; default: taken from the `-o` extension (`.asc` → ASC, everything else CSV) |
| `-b BUS`      | keep only records with this `bus_id` (1..3)                   |
| `-H`          | CSV only: don't print the header line                         |
| `-q`          | quiet: no summary on stderr                                   |
| `--fd`        | ASC: write every frame as a CAN FD line (default: FD frames are those with > 8 bytes or BRS set) |
| `--brs`       | ASC: force BRS = 1 on FD frames (default: use the BRS flag recorded in each frame) |
| `--raw-time`  | ASC: keep device timestamps instead of starting at 0.000000   |
| `-h`          | help                                                           |

`-` may be used as the input or output path for stdin/stdout
(`type CANLOG.BIN | canlog2csv.exe - -o - > out.asc`).

## CSV output

```
timestamp_us,time_s,bus,id,dlc,brs,rtr,data
17,0.000000,1,0x1a5,64,1,0,7921b449c1c73217...
142,0.000125,2,0x1a5,64,0,0,7921b449c1c73217...
```

* `timestamp_us` – device timestamp in microseconds, relative to the start of
  the logging session (button press), so the first frame is near 0
* `time_s` – seconds relative to the first record (6 decimals)
* `bus` – `bus_id`, `id` – lowercase hex with `0x` (extended IDs unmasked)
* `brs` – FD bit-rate-switch flag (`1` when the frame was received with BRS)
* `data` – lowercase hex, exactly `dlc` bytes

## ASC output (CANoe / CANalyzer / SavvyCAN)

``` 
date Thu Oct 08 11:03:00.344 2026
base hex  timestamps absolute
no internal events logged
// version 11.0.0
  0.000000 CANFD 1 Rx 1A5 0 0 F 64 79 21 B4 ... 0 0 00001000 0 0 0 0 0
  0.000515 1 1A5x Rx d 8 11 22 33 44 55 66 77 88
```

* classic line: `<time> <ch> <id> Rx d <dlc> <bytes…>`
* CAN FD line: `<time> CANFD <ch> Rx <id> <brs> <esi> <dlc> <len> <bytes…> <8 trailer fields>`
* RTR line: `<time> <ch> <id> Rx r 0`
* `bus_id` → channel, extended IDs get `x` suffix (8 hex digits), standard IDs 3 hex digits
* timestamps are seconds from the start of the capture (6 decimals, right
  aligned to 10 columns like Vector), unless `--raw-time` is given

Design choices that matter for reader compatibility:

* **0-byte frames are always written as classic lines.** python-can would
  otherwise read an empty FD frame as a remote frame.
* **RTR frames are written with DLC 0.** SavvyCAN expects no data tokens
  after `r` and rejects the whole file if it has to invent them.
* **BRS is recorded per frame** (`brs` byte in the record) and written to
  both the CSV column and the ASC FD line / trailer flags field
  (`00001000`, or `00003000` when BRS is set). A frame whose recorded BRS
  is set is written as a CAN FD line even when it carries ≤ 8 bytes, so the
  flag is never lost. `--brs` overrides the recorded value and forces
  BRS = 1 on every FD frame.
* **ESI is not recorded by the logger** and defaults to 0.

Verified against:

* **SavvyCAN** `loadCanalyzerASC` token rules (classic branch, FD branch,
  header detection)
* **python-can 4.6.1** `ASCReader` – full round trip: the .BIN is decoded
  independently in Python and every frame (timestamp, channel, ID, extended
  flag, DLC, data, FD/RTR flags, BRS) is compared to what python-can reads
  back from the .asc
* an independent Perl re-implementation of both parsers

## Performance

Single thread, `-O3 -march=native`, Windows build on this machine:

| input                              | CSV        | ASC        |
|------------------------------------|-----------:|-----------:|
| CANLOG.BIN – 52.8 MB / 660,480 rec | 0.089 s    | 0.093 s    |
| test capture – 160 MB / 2 M rec    | 0.243 s    | 0.228 s    |

≈ 7–9 million records/s (the larger run is I/O bound on the output file).
The hot loop does no 64-bit division: timestamps are split through a
`double` path that is exact for every value ≤ 2^53 (hundreds of years in
microseconds) and falls back to an integer path beyond that.

## Building

Windows (MinGW):

```bat
build.bat
REM or, for a local MinGW:  set MINGW_BIN=D:\dev\mingw\bin\gcc.exe
```

Linux / macOS:

```sh
make          # produces ./canlog2csv
```

`build.bat` produces `canlog2csv.exe` next to the sources (the binary itself
is not tracked in git).

## Test helpers (need Perl / Python)

```sh
perl gen_test.pl 200000 test.bin      # synthetic capture (IDs, DLCs, buses, RTR)
perl validate.pl test.bin out.csv     # byte-for-byte CSV check against the .BIN
perl validate_asc.pl test.bin out.asc # ASC check (SavvyCAN + python-can rules)
python test_pycan.py test.bin out.asc # python-can round trip (needs python-can)
```

## Notes / limitations

* On Windows, `stdin`/`stdout` are switched to binary mode, so piped data
  is not corrupted (Ctrl-Z / CRLF translation).
* If you run the Windows build from WSL, avoid piping *into and out of* it
  in the same command (`cat x | tool - > y` can deadlock in WSL interop);
  use `-o file` / file input, or run it from `cmd.exe`/`powershell`.
* Everything is single-threaded and streams in 4 MB chunks, so captures of
  any size run in constant memory.
