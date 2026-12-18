#!/usr/bin/env python3
"""Show the text lines of nav_app: connects as TCP client to the board's text server.
Runs on the PC; no firewall rule needed (the PC opens the connection).

    python3 NAV_ESP8266/pc/text_listen.py [host] [port]      (default 192.168.20.89 20221)

Reconnects by itself when the board restarts or the connection drops.
"""
import socket
import sys
import time

host = sys.argv[1] if len(sys.argv) > 1 else "192.168.20.135"
port = int(sys.argv[2]) if len(sys.argv) > 2 else 20221


def stamp():
    return time.strftime("%H:%M:%S")


while True:
    try:
        with socket.create_connection((host, port), timeout=5) as s:
            print(stamp(), "connected to %s:%d" % (host, port), flush=True)
            s.settimeout(15)                  # the board sends a line every second
            buf = b""
            while True:
                data = s.recv(4096)
                if not data:
                    raise ConnectionError("closed by the board")
                buf += data
                *lines, buf = buf.split(b"\n")
                for line in lines:
                    line = line.decode(errors="replace").rstrip("\r")
                    if line:
                        print(stamp(), line, flush=True)
    except KeyboardInterrupt:
        break
    except (OSError, ConnectionError) as e:
        print(stamp(), "no connection to %s:%d (%s) - retrying in 5 s" % (host, port, e), flush=True)
        try:
            time.sleep(5)
        except KeyboardInterrupt:
            break
