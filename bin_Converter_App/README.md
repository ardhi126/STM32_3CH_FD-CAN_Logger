# canlog2csv — CAN Logger .BIN → CSV / ASC converter

Fast command-line converter for .BIN captures written by the CAN Logger
device. No GUI, no dependencies: one small native executable.

```
canlog2csv LOG00000.BIN               # Vector ASC file (LOG00000.asc)
canlog2csv LOG00000.BIN -o LOG00000.csv   # CSV file
canlog2csv LOG00000.BIN -o LOG00000.asc   # Vector ASC file
canlog2csv LOG00000.BIN -f asc -o out.asc
```

The logger writes one numbered file per logging session (`LOG00000.BIN`,
`LOG00001.BIN`, ... selected by button press), so convert whichever file(s)
you want. The converter detects compact v3/v2 files and older headerless
captures. Rebuild the converter from this source when updating the logger
firmware: older converter executables do not recognize v3 captures and may
misread them as legacy records.

## Input format

New captures use compact v3: a 16-byte header followed by variable-length,
little-endian records. Header bytes 0–7 are `CANLOGV3`; bytes 8–9 contain
version `3`, bytes 10–11 contain header size `16`, and bytes 12–15 are
reserved and zero. Compact v2 files and older headerless files are still
supported.

Each record has a 16-byte header followed by payload data when applicable:

| record offset | size | field         | notes                                  |
|--------------:|-----:|---------------|----------------------------------------|
| 0             | 8    | timestamp_us  | FDCAN receive timestamp, session-relative |
| 8             | 4    | id            | arbitration ID (standard/extended)     |
| 12            | 1    | dlc           | payload byte count, 0..64              |
| 13            | 1    | bus_id        | 1, 2 or 3 (FDCAN instance)             |
| 14            | 1    | brs           | FD bit-rate-switch flag (0/1)          |
| 15            | 1    | flags         | bit 0: remote frame; bit 1: CAN FD     |
| 16            | dlc  | data          | data frames only; remote frames omit it |

The explicit CAN FD flag preserves FD frames even when they have 8 or fewer
bytes and BRS is off. An 8-byte classic CAN data frame uses 24 bytes instead
of the legacy 80-byte record. Older headerless captures are parsed as fixed
80-byte records. For v3 records marked classic, the converter caps an invalid
DLC above 8 to 8 bytes. A truncated final compact record is reported and
skipped.

## Options

| option        | meaning                                                        |
|---------------|----------------------------------------------------------------|
| `-o FILE`     | output file (default: replace input `.BIN` with `.asc`; stdin/stdout uses stdout) |
| `-f csv\|asc` | output format; default: ASC (`.csv` output extension selects CSV) |
| `-b BUS`      | keep only records with this `bus_id` (1..3)                   |
| `-H`          | CSV only: don't print the header line                         |
| `-q`          | quiet: no summary on stderr                                   |
| `--fd`        | ASC: force every non-empty data frame to a CAN FD line (default: use the recorded frame format; v2/legacy infer FD from > 8 bytes or BRS) |
| `--brs`       | ASC: force BRS = 1 on FD frames (default: use the BRS flag recorded in each frame) |
| `--raw-time`  | ASC: keep device timestamps instead of starting at 0.000000   |
| `-h`          | help                                                           |

`-` may be used as the input or output path for stdin/stdout
(`type CANLOG.BIN | canlog2csv.exe - -o - > out.asc`).

## CSV output

```
Time Stamp,ID,Extended,Dir,Bus,LEN,D1,D2,D3,D4,D5,D6,D7,D8
1700000000000100,000001A5,false,Rx,1,8,79,21,B4,49,C1,C7,32,17,
1700000000000225,000001A5,false,Rx,2,12,79,21,B4,49,C1,C7,32,17,92,03,04,05,FD+BRS,
```

CSV uses SavvyCAN's native version-2 format, which SavvyCAN can auto-detect and
which preserves receive timestamps in microseconds, bus, standard/extended ID,
payload length, and CAN FD/BRS flags. Data is uppercase hex in individual byte
columns, padded to at least eight columns as required by the format. RTR frames
are emitted as empty data frames because SavvyCAN's native CSV format has no
RTR field; use ASC output when RTR frame type must be preserved. `-H` omits the
required format header, so SavvyCAN will not auto-detect a headerless CSV.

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
* **Frame format and BRS are recorded per frame** (`flags` and `brs` bytes in
  v3 records) and written to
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

perl gen_test.pl 200000 compact.bin --compact # generate the compact format
canlog2csv compact.bin -o compact.csv
perl validate.pl compact.bin compact.csv
```

## Notes / limitations

* On Windows, `stdin`/`stdout` are switched to binary mode, so piped data
  is not corrupted (Ctrl-Z / CRLF translation).
* If you run the Windows build from WSL, avoid piping *into and out of* it
  in the same command (`cat x | tool - > y` can deadlock in WSL interop);
  use `-o file` / file input, or run it from `cmd.exe`/`powershell`.
* Everything is single-threaded and streams in 4 MB chunks, so captures of
  any size run in constant memory.
