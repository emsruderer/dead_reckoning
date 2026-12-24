# dead_reckoning

A WiFi navigation sensor for boats, written in MicroPython for the Waveshare ESP32-S3-Zero-M.
It combines a BNO085 motion sensor (heading, pitch, roll) with a Quectel LC29H(DA) GNSS receiver
(position, speed, course) and sends the data to OpenCPN, Signal K or any other program that reads
NMEA 0183 over TCP.

## Features

- Magnetic and true heading, pitch and roll, 10 times per second
- Magnetic variation calculated on the board from the World Magnetic Model (WMM2025)
- RTK corrections over NTRIP, with automatic choice between the Dutch Kadaster stations and
  SAPOS Niedersachsen
- GNSS jamming warnings for the L1 and L5 bands
- GNSS spoofing warnings with Galileo OSNMA: the receiver authenticates the satellite signals and
  the board compares the normal position with the authenticated one
- Board clock set from the internet (NTP); the same time goes to the GNSS receiver for OSNMA
- Reconnects to WiFi by itself and restarts after a crash
- Live display for the PC with compass rose, pitch and roll gauges

> This is a hobby project. Do not use it as your only means of navigation.

## Hardware

- Waveshare ESP32-S3-Zero-M
- BNO085 breakout board, set to I2C (address 0x4A or 0x4B)
- Quectel LC29H(DA) board with an L1 + L5 antenna

| Sensor pin | ESP32-S3-Zero-M |
|---|---|
| BNO085 VIN | 3V3 |
| BNO085 SDA | GPIO8 |
| BNO085 SCL | GPIO9 |
| LC29H TXD | GPIO5 |
| LC29H RXD | GPIO6 |
| LC29H VCC | 3V3 or 5V, depending on your board |
| GND (both) | GND |

Mount the BNO085 with its X axis towards the bow and Z up.

![Pinout of the board](Pins-ESP32-S3-M.jpg)

## Installation

You need Linux, Python 3, and the tools `esptool`, `mpremote` and `pyserial`:

```bash
python3 -m venv ~/esp-tools
~/esp-tools/bin/pip install esptool mpremote pyserial
```

`ESP32.sh` and `upload_nav.sh` contain a fixed path to the author's environment
(`/home/nanno/micropython/esptool`). Change it to yours in both scripts.

**1. Add the files that are not in this repository** to the project folder:

- The MicroPython firmware:
  [ESP32_GENERIC_S3-20260824-v1.29.0.bin](https://micropython.org/resources/firmware/ESP32_GENERIC_S3-20260824-v1.29.0.bin)
- `secrets.py`, with your own login details:

  ```python
  WIFI_SSID = "your-network"
  WIFI_PASSWORD = "your-password"
  NTRIP_USER = ""        # only needed for SAPOS
  NTRIP_PASSWORD = ""
  ```

  Never commit this file.

**2. Flash MicroPython.** This erases everything on the board.

```bash
./ESP32.sh /dev/ttyACM0
```

**3. Upload the application.** This also removes other files from the board.

```bash
./upload_nav.sh /dev/ttyACM0
```

The board restarts and the script shows its start-up messages for 25 seconds, including the IP
address you need below.

## Usage

The board is a TCP server; programs connect to its IP address.

| Port | Data | For |
|---|---|---|
| 20220 | NMEA 0183 | OpenCPN, Signal K (as TCP client) |
| 20221 | Readable text, one line per second | Terminal, live display |
| 20222 | Signal K delta with `navigation.attitude` | Signal K (one client at a time) |

The USB port sends the same NMEA 0183 data as port 20220: choose `/dev/ttyACM0` as a serial
connection, at any baud rate. Right after a start it first shows some messages as plain text. Use
either USB or TCP in one program, otherwise it receives everything twice. Set `USB_NMEA = False` to
get the readable text on USB instead.

A quick test from the PC:

```bash
nc <board-ip> 20220
```

Live display (needs tkinter), or the same data as text:

```bash
python3 NAV_ESP32-S3/pc/nav_table.py <board-ip>
python3 NAV_ESP32-S3/pc/text_listen.py <board-ip>
```

For a reliable compass, move the sensor in a figure of eight until the accuracy shows `high`. The
calibration is then saved in the BNO085.

## OSNMA (spoofing detection)

OSNMA is Galileo's free signal authentication. The LC29H checks the Galileo navigation messages
itself and calculates a second position from authenticated satellites only. Every second the
board compares that position with the normal (RTK) position. All checks run on the board and in
the receiver; the PC programs only show the result.

**One-time setup** (OSNMA is off in the LC29H by default). After `./upload_nav.sh`:

```bash
mpremote connect /dev/ttyACM0 run LC29H_ESP32-S3/osnma_setup.py
```

The script switches OSNMA on, sets the Galileo Merkle tree root and public key, and saves the
settings. When it asks, switch the LC29H off and on again. If the LC29H takes its power from the
board, the board restarts too; that is fine, the application then takes over. The setup is kept
in the LC29H; you only need to run it again for new keys from the
[European GNSS Service Centre](https://www.gsc-europa.eu/gsc-products/pki). To check downloaded
key files and get the values for the script:

```bash
python3 LC29H_ESP32-S3/pc/osnma_merkle.py OSNMA_MerkleTree_<date>.xml OSNMA_PublicKey_<date>.xml
```

**At every start** the board gets the time from the internet and passes it to the LC29H, which
needs it for OSNMA. Without WiFi it tries again every minute. The first authenticated position
follows about 1 to 5 minutes after the time was accepted.

The text output shows `osnma` followed by:

| Status | Meaning |
|---|---|
| `ok 8 gal diff 1 m` | Authenticated with 8 Galileo satellites; the normal position is 1 m from the authenticated one |
| `--` | Not authenticated (yet) |
| `?` | No OSNMA status from the receiver: setup not done |
| `LOST` | Authentication was lost for 60 seconds (warning) |
| `SPOOFING` | The normal position is more than 50 m from the authenticated one for 5 seconds (warning) |

Warnings also go out as `$GNTXT` sentences on the NMEA port, so OpenCPN and Signal K show them.

## Settings

The settings are at the top of [nav_app.py](NAV_ESP32-S3/nav_app.py). The most useful ones:

| Setting | Meaning |
|---|---|
| `MAG_VARIATION_DEG` | `"wmm"` (calculated), a fixed value in degrees (east positive), or `None` |
| `NTRIP_PROFILE` | `"auto"`, `"nl_kadaster"`, `"sapos_ni"`, or `None` for no corrections |
| `YAW_OFFSET_DEG`, `PITCH_SIGN`, `ROLL_SIGN` | Correction for how the sensor is mounted |
| `JAM_DETECT` | Jamming warnings on or off |
| `OSNMA_CHECK` | Spoofing warnings on or off |
| `OSNMA_MAX_DIFF_M` | Distance in metres from the authenticated position that counts as spoofing |
| `OSNMA_TIME` | Set the clock from the internet and pass it to the LC29H |
| `OSNMA_FORWARD` | Also send the authenticated sentences `$GNAMC` and `$GNASA` on port 20220 |

**Privacy:** SAPOS needs your position to calculate corrections, so the board sends it to their
server every 10 seconds while that source is in use. The Kadaster stations do not receive it.
For the time the board contacts `pool.ntp.org` at every start.

Upload again with `./upload_nav.sh` after changing a setting.

## Troubleshooting

| Problem | What to check |
|---|---|
| `BNO085 not found` | SDA/SCL wiring and 3V3 |
| `LC29H not found` | TXD goes to GPIO5 and RXD to GPIO6; power supply |
| No RTK fix | Clear view of the sky, L1 + L5 antenna, and the `ntrip` status in the text output |
| WiFi does not connect | `secrets.py`; the ESP32-S3 only supports 2.4 GHz |
| `osnma ?` | Run `osnma_setup.py` once (see above) |
| `osnma --` for more than 5 minutes | The start message `OSNMA reference time accepted` (needs WiFi); a view of Galileo satellites |
| The board restarts by itself | The first text line says why, e.g. `start after hard reset (machine.reset / crash)`. Read the error with `mpremote cat :nav_error.txt` before uploading again, because uploading deletes it |

## Project structure

| Path | Contents |
|---|---|
| `main.py` | WiFi and start of the application |
| `NAV_ESP32-S3/` | Navigation application and PC programs |
| `BNO085_ESP32-S3/` | BNO085 driver and a standalone app |
| `LC29H_ESP32-S3/` | LC29H driver, NTRIP client, OSNMA setup with the Galileo key files, and a standalone app |
| `nmea.py`, `tcpserve.py`, `wmm.py` | NMEA sentences, TCP server, magnetic variation |

`upload_weather_station.sh` and the standalone apps come from a related ESP8266 project and need
files that are not in this repository. Technical details for developers are in [CLAUDE.md](CLAUDE.md).
