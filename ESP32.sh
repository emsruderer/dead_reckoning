#!/usr/bin/env bash
# Flash MicroPython firmware onto the ESP32-S3 (Waveshare ESP32-S3-Zero-M).
# Usage: ./ESP32.sh [port]   (default: /dev/ttyUSB0; with the ESP8266 also plugged in often /dev/ttyUSB1)
# --chip esp32 makes esptool refuse to flash if the port is the ESP8266 by mistake.
# Other chips need other firmware: ESP32-S3 -> ESP32_GENERIC_S3, ESP32-C3 -> ESP32_GENERIC_C3 (offset 0).
set -euo pipefail

PORT="${1:-/dev/ttyACM0}"
DIR="$(cd "$(dirname "$0")" && pwd)"
FIRMWARE="$DIR/ESP32_GENERIC_S3-20260824-v1.29.0.bin"
# download: https://micropython.org/resources/firmware/ESP32_GENERIC_S3-20260824-v1.29.0.bin

source /home/nanno/micropython/esptool/bin/activate

# Check the chip first (chip-id resets the board afterwards, so a wrong board keeps running).
# If the board does not enter the bootloader by itself: hold BOOT, press EN, release BOOT.
chip=$(esptool -p "$PORT" chip-id 2>&1 | grep -m1 -oE "ESP32[-A-Z0-9]*|ESP8266" || true)
if [[ "$chip" != "ESP32-S3" ]]; then
    echo "$PORT is ${chip:-no ESP board} - not an ESP32-S3. Nothing was flashed." >&2
    echo "Connected ports: $(ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | tr '\n' ' ')" >&2
    [[ "$chip" == ESP32-* ]] && echo "For $chip download the matching firmware (e.g. ESP32_GENERIC_S3) and adapt FIRMWARE." >&2
    exit 1
fi
esptool --chip esp32-S3 -p "$PORT" erase-flash
esptool --chip esp32-S3 -p "$PORT" -b 460800 write-flash -z 0 "$FIRMWARE"     # ESP32-S3: offset 0 (0x1000 is for the classic ESP32)

echo "Done. Upload the nav app with:  ./upload_nav.sh $PORT"
echo "REPL:  mpremote connect $PORT repl   (no mpr wrapper needed for the ESP32)"
