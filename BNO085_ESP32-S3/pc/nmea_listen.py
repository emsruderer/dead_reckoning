#!/usr/bin/env python3
"""Show the NMEA 0183 sentences from the ESP8266 (UDP). Runs on the PC.

    python3 BNO085_ESP8266/pc/nmea_listen.py [port]      (default 10110)

Checks every checksum and prints heading / pitch / roll / yaw.
(OpenCPN: Options > Connections > Add: Network, UDP, address 0.0.0.0, port 10110.
 Port 10110 cannot be used by this script and OpenCPN at the same time.)
"""
import socket
import sys


def check(line):
    if not line.startswith("$") or "*" not in line:
        return False
    body, cs = line[1:].rsplit("*", 1)
    x = 0
    for b in body.encode():
        x ^= b
    return cs[:2].upper() == "%02X" % x


port = int(sys.argv[1]) if len(sys.argv) > 1 else 10110
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.bind(("0.0.0.0", port))
print("Listening for NMEA on UDP port", port, flush=True)
bad = 0
while True:
    data, (ip, _) = s.recvfrom(1024)
    for line in data.decode(errors="replace").split("\r\n"):
        if not line:
            continue
        ok = check(line)
        bad += not ok
        print("%-60s %s" % (line, "ok" if ok else "CHECKSUM ERROR (%d)" % bad), flush=True)
