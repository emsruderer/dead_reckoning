#!/usr/bin/env bash
# Upload the weather station to the ESP32 and reset it.
# Only the files the ESP32 needs are copied (as .py source: the ESP32 has enough RAM to
# compile them itself, so no mpy-cross step). Shared modules come from the root and
# BME280_ESP8266/, so nothing is duplicated.
# Usage: ./upload_esp32.sh [port]   (default: /dev/ttyUSB0)
set -euo pipefail
cd "$(dirname "$0")"
export PATH="/home/nanno/micropython/esptool/bin:$PATH"
PORT="${1:-/dev/ttyUSB0}"

FILES=(
    main.py secrets.py httppost.py ema.py       # generic (root)
    BME280_ESP8266/bme280.py                    # shared driver
    WEATHER_ESP8266/sds011.py WEATHER_ESP8266/weather_app.py
)
# refuse to upload to the ESP8266 by mistake
platform=$(mpremote connect "$PORT" exec "import sys; print(sys.platform)" | tr -d '\r\n')
if [[ "$platform" != "esp32" ]]; then
    echo "$PORT is a '$platform' board, not an ESP32 - give the ESP32 port: ./upload_esp32.sh /dev/ttyUSB1" >&2
    exit 1
fi
mpremote connect "$PORT" cp "${FILES[@]}" : + reset
echo "Uploaded: ${FILES[*]##*/}"
