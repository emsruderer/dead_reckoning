# CLAUDE.md

Guidance for Claude Code when working in this repository.

## What this is

MicroPython firmware (v1.29.0) for a boat navigation sensor on a **Waveshare ESP32-S3-Zero-M**:
a BNO085 IMU (heading, pitch, roll) and a Quectel LC29H(DA) dual-band GNSS (position, RTK).
The board joins the WiFi and serves NMEA 0183, Signal K and plain text over TCP to OpenCPN,
Signal K or the PC viewer.

It was split off from the sibling project `../ESP8266`, so many comments, docstrings and code
paths still refer to the ESP8266 (D1 mini pins, `*_ESP8266/` folders).

## Layout

| Path | Role |
|---|---|
| `boot.py`, `main.py` | Start-up: WiFi (strongest AP first), WebREPL if configured, then imports the module named in `APP` (`"nav_app"`) |
| `NAV_ESP32-S3/nav_app.py` | **The application**: settings at the top, one polling loop |
| `BNO085_ESP32-S3/bno085.py` | BNO085 driver (SHTP over I2C; the chip does the sensor fusion) |
| `LC29H_ESP32-S3/lc29h.py` | GNSS driver: NMEA parsing, PAIR/PQTM commands, jamming status, RTCM input |
| `LC29H_ESP32-S3/ntrip.py` | NTRIP client and correction source selection (`choose()`) |
| `nmea.py` | Builds NMEA sentences; output via UDP / UART / TCP |
| `tcpserve.py` | Non-blocking TCP broadcast server |
| `wmm.py`, `wmm2025.bin` | Magnetic variation from WMM2025 (valid 2025-2030) |
| `secrets.py` | WiFi and NTRIP logins. Never print, copy or commit the values |
| `NAV_ESP32-S3/pc/nav_table.py` | PC: tkinter live view of the text output |
| `NAV_ESP32-S3/pc/deadreckoning_A.py` | PC: dead reckoning when GNSS is lost or jammed (LC29H on a serial port, heading from Signal K) |
| `NAV_ESP32-S3/pc/text_listen.py` | PC: prints the text output in the terminal |
| `BNO085_ESP32-S3/pc/nmea_listen.py` | PC: UDP NMEA listener with checksum check |
| `LC29H_ESP32-S3/osnma_setup.py` | One-time OSNMA setup of the LC29H, run on the board with `mpremote run`; not uploaded |
| `LC29H_ESP32-S3/pc/osnma_merkle.py` | PC: checks a GSC `OSNMA_MerkleTree_*.xml` (public key hashed up to the root), prints the values for `osnma_setup.py` |
| `bno085_app.py`, `lc29h_app.py` | Standalone single-sensor apps, not uploaded by `upload_nav.sh` |
| `.build/` | Old `.mpy` output (9 Dec) from the ESP8266 workflow; no script here uses it |

Modules live in subfolders on the PC but are uploaded **flat** to the board's root, so file names
must be unique and imports never use a package path.

## Commands

The tools are in the venv `/home/nanno/micropython/esptool` (mpremote, esptool); the scripts
activate it or add it to `PATH` themselves.

```bash
./ESP32.sh [port]        # flash MicroPython: ERASES the whole board (default /dev/ttyACM0)
./upload_nav.sh [port]   # upload the nav app, reset, show 25 s of boot output (default /dev/ttyACM0)
/home/nanno/micropython/esptool/bin/mpremote connect /dev/ttyACM0 repl

python3 NAV_ESP32-S3/pc/nav_table.py [host] [port]     # default 192.168.20.135 20221
python3 NAV_ESP32-S3/pc/text_listen.py [host] [port]   # default 192.168.20.89 20221
```

- `upload_nav.sh` **deletes every file in the board's root** that is not in its `FILES` list, except
  `webrepl_cfg.py` and `wmm_var.txt`. That includes `nav_error.txt`, so copy the crash log off
  the board before uploading: `mpremote connect <port> cp :nav_error.txt .`
- A new module needed by `nav_app` must be added to `FILES`.
- `upload_weather_station.sh` uploads the weather station and does not work here: the files it needs
  (`httppost.py`, `ema.py`, `BME280_ESP8266/`, `WEATHER_ESP8266/`) exist only in `../ESP8266`.
- `bno085_app` and `lc29h_app` with their default settings also need `signalk.py` (and
  `httppost.py` for `bno085_app`), which are only in `../ESP8266`.

## Testing

There is no test suite. `wmm.py`, `nmea.py`, `ntrip.py` (`choose()`, `distance_km()`) and
`nav_table.parse()` run under normal Python on the PC. The drivers and `nav_app` need the board
(`machine`, `time.ticks_ms`). `wmm.py` opens `wmm2025.bin` relative to the working directory,
so run from the project root:

```bash
PYTHONPATH=.:LC29H_ESP32-S3 python3 -B -c "import wmm; print(wmm.declination(53.2, 7.0, 2026.9))"   # 3.42
```

With the project root on the path, `secrets.py` shadows Python's standard `secrets` module.

## Hardware

| Signal | GPIO |
|---|---|
| BNO085 SDA / SCL | 8 / 9 (SoftI2C 400 kHz, long timeout because the chip stretches the clock) |
| LC29H TXD -> ESP RX / LC29H RXD <- ESP TX | 5 / 6 (UART 2, baud rate is probed: 115200, 460800, 9600) |
| Onboard RGB LED | 21 (unused) |

The S3 has no GPIO22. Mount the BNO085 with X towards the bow and Z up. USB is native
(`/dev/ttyACM0`), separate from the GNSS UART. Wiring diagrams: `Pins-EPS32-S3-M.*`.

## How nav_app works

Module-level code initialises the hardware, then `loop()` polls everything without blocking:

| TCP port / USB | Content | Rate |
|---|---|---|
| 20220 | NMEA 0183: HDG, HDT, XDR (pitch/roll/yaw) | 10 Hz |
| 20220 | Forwarded GNSS sentences (`GNSS_FORWARD`) | 1 Hz |
| 20221 | Text: one summary line per second, plus event messages | 1 Hz |
| USB | Start-up messages as text, then the same NMEA as port 20220 (`USB_NMEA`) | 10 Hz |
| 20222 | Signal K delta, `navigation.attitude` (radians), one client only | 5 Hz |

- **Variation**: computed by `wmm.py` at the GNSS position, again after moving 0.2 degrees, cached
  in `wmm_var.txt`. It fills HDG and the empty RMC fields, and enables HDT.
- **RTK**: with `NTRIP_PROFILE = "auto"`, `ntrip.choose()` runs every minute: a Kadaster
  station within 10 km, else SAPOS VRS in Lower Saxony, else the nearest Kadaster station, with
  hysteresis. Only VRS profiles (SAPOS) receive our position and only they use the login. They
  refuse requests without a position, so there are none without a fix. After `NTRIP_MAX_FAILURES`
  (10) failed requests in a row NTRIP stays off until the next start.
- **Time / OSNMA**: at start (and every 60 s until the LC29H answers) NTP sets the ESP32 clock to UTC
  and the same time goes to the LC29H as OSNMA reference time (`$PQTMNMATIMESYNC`), which the
  module needs after every start. Blocks up to ~2 s. OSNMA itself is enabled once by `osnma_setup.py`.
- **Spoofing (OSNMA)**: `osnma_check()` compares the normal fix with the position from authenticated
  Galileo satellites (`$PQTMNMASTATUS`) once a second: more than `OSNMA_MAX_DIFF_M` (50 m) for 5 s ->
  `GNSS SPOOFING?` warning; authentication lost for 60 s -> warning. Text + `$GNTXT`, like jamming.
  Summary part `osnma ok|--|?|LOST|SPOOFING [n gal] [diff n m]` (`RE_OSNMA` in `nav_table.py`).
- **Jamming**: a band changes state after 3 equal reports in a row; warnings go out as text and `$GNTXT`.
- **Errors**: an exception inside `loop()` is written to `nav_error.txt` and the board resets after
  5 s. Errors during initialisation (sensor missing, bad settings) are not caught: no log
  file and no reset, so look at the USB console. `MemoryError` in the loop is counted (`memerr`)
  and skipped.

## Conventions and pitfalls

- **The summary line is an interface.** `nav_table.py` parses `nav_app.summary()` with regular
  expressions. When changing the format (including `gnss.fix_text()`, `jam_text()` or the NTRIP
  status), update the `RE_*` patterns and `parse()` too.
- **Signs are verified on the hardware**: pitch + = bow up, roll + = starboard down, yaw/heading
  clockwise, variation east +. `YAW_OFFSET_DEG = -90` converts the chip's ENU frame. Do not change
  these without testing on the board. The same quaternion math is in `nav_app.attitude()` and
  `bno085_app.orientation()`.
- **Keep the loop non-blocking**: use `time.ticks_diff()` timers, no long sleeps. Known exception:
  an NTRIP connect can block for up to 5 s, plus DNS.
- **No `print()` in `nav_app` once the loop runs**: USB carries NMEA. Use `say()` (text port) or
  `console()`. `usb_drain()` must keep reading stdin: a full input buffer blocks Ctrl-C, and then
  mpremote cannot stop the app.
- **Save RAM**: reuse buffers. `ntrip.poll()` returns a memoryview that is only valid until the
  next call. Slow TCP clients lose data; nothing is queued.
- LC29H quirks: GST is not supported by the firmware; `$PQTMEPE` must be enabled with message version 2.
- `boot.py`, `nmea.py` and `wmm.py` are currently identical to the copies in
  `../ESP8266`. A fix in one usually belongs in the other; ask before editing the sibling project.
- Style: settings as commented constants at the top of a file, `%` formatting, English comments
  that explain the reason, a header comment with purpose, wiring and usage.
