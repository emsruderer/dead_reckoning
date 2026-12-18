#!/usr/bin/env bash
# Upload ONLY the navigation app (BNO085 + LC29H) to the ESP32-S3 (Waveshare ESP32-S3-Zero-M)
# and remove every other file from the board (other apps, old logs, calibration files of
# other sensors).
# Kept on the board: boot.py, main.py, secrets.py, webrepl_cfg.py, wmm_var.txt (variation cache).
# The ESP32-S3 has enough RAM to compile the modules itself: they are copied as .py source.
# Usage: ./upload_nav.sh [port]     (default: /dev/ttyACM0 = native USB of the S3)
#        then resets the board; main.py starts nav_app, the boot output is shown for 25 s.
#
# Wiring (ESP32-S3-Zero-M, all on the soldered headers):
#   BNO085  SDA -> GPIO8, SCL -> GPIO9, VIN -> 3V3, GND -> GND
#   LC29H   TXD -> GPIO5, RXD -> GPIO6, VCC (3V3/5V as the module needs), GND, L1+L5 antenna
set -euo pipefail
cd "$(dirname "$0")"
export PATH="/home/nanno/micropython/esptool/bin:$PATH"
PORT="${1:-/dev/ttyACM0}"

FILES=(
    boot.py main.py secrets.py wmm2025.bin
    NAV_ESP32-S3/nav_app.py wmm.py nmea.py tcpserve.py
    BNO085_ESP32-S3/bno085.py
    LC29H_ESP32-S3/lc29h.py LC29H_ESP32-S3/ntrip.py
)

# refuse to upload to the ESP8266 by mistake
platform=$(mpremote connect "$PORT" exec "import sys; print(sys.platform)" | tr -d '\r\n')
if [[ "$platform" != "esp32" ]]; then
    echo "$PORT is a '$platform' board, not an ESP32-S3 - give the right port: ./upload_nav.sh /dev/ttyACM1" >&2
    exit 1
fi
grep -q '^APP = "nav_app"' main.py || echo "NOTE: main.py does not have APP = \"nav_app\" (auto-detect is used)"

keep="'webrepl_cfg.py','wmm_var.txt',"
for f in "${FILES[@]}"; do keep+="'$(basename "$f")',"; done
echo "Board files: $(for f in "${FILES[@]}"; do printf '%s ' "$(basename "$f")"; done)"

mpremote connect "$PORT" exec "import os
keep = [${keep}]
for f in os.listdir():
    if f not in keep and not os.stat(f)[0] & 0x4000:
        os.remove(f); print('removed', f)" \
    + cp "${FILES[@]}" : \
    + exec "import os; print(os.listdir())" \
    + reset

# watch the boot messages for 25 s (native USB: the port re-appears after the reset)
python3 - "$PORT" <<'PY'
import os, sys, time, serial
port, t = sys.argv[1], time.time()
while time.time() - t < 25:
    if not os.path.exists(port):
        time.sleep(0.1); continue
    try:
        with serial.Serial(port, 115200, timeout=0.2) as s:
            while time.time() - t < 25:
                sys.stdout.write(s.read(256).decode(errors="replace")); sys.stdout.flush()
    except (serial.SerialException, OSError):
        time.sleep(0.2)
PY
