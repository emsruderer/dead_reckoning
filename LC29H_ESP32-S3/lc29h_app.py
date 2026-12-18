# lc29h_app.py - GNSS / RTK app for the Quectel LC29H(DA). Started by main.py after WiFi is
# up (ESP8266: when no I2C sensor is found but something streams on D7).
#
#   - reads the NMEA position (1 Hz) and prints a summary
#   - optional NTRIP client: fetches RTCM corrections over WiFi and feeds them to the module
#     -> "RTK float" / "RTK fixed" (cm level). Caster login goes in secrets.py.
#   - forwards the NMEA sentences via UDP (OpenCPN / plotter / Signal K NMEA 0183 input)
#   - sends Signal K deltas: navigation.position, speed/course, navigation.gnss.*
#
# Wiring: LC29H TXD -> D7, RXD -> D4 (ESP8266) or GPIO16 / GPIO17 (ESP32), plus an L1+L5
# antenna with a clear view of the sky. ESP8266: USB output stops once the app runs ->
# WebREPL (see uart8266.py).
import sys
import time
import lc29h

BAUDS = (115200, 460800, 9600)    # tried in this order until NMEA arrives
PRINT_EVERY_S = 5
CONFIGURE = True                  # at start: GSV off (less traffic)
JAM_DETECT = True                 # jamming detection: status in the summary, warning on change,
JAM_REPEAT_S = 10                 #   $GNTXT + Signal K notification, repeated while jammed

# NTRIP caster for RTK (None = off). Login in secrets.py: NTRIP_USER, NTRIP_PASSWORD.
# Examples: rtk2go.com:2101 (free community, user = your e-mail), or a commercial service.
NTRIP_HOST = None                 # e.g. "rtk2go.com"
NTRIP_PORT = 2101
NTRIP_MOUNT = ""                  # a base station within ~20 km (rtk2go.com has a map)
NTRIP_GGA_EVERY_S = 10            # position to the caster (needed by VRS / nearest-base mounts)

NMEA_UDP = ("192.168.20.58", 10110)    # forward the NMEA sentences (None = off)
SIGNALK_UDP = ("192.168.0.100", 4123)  # Signal K deltas (None = off)
SIGNALK_SOURCE = "esp8266.lc29h"

ESP32 = sys.platform == "esp32"
KN = 0.514444                     # knots -> m/s
D2R = 3.14159265 / 180
# Signal K navigation.gnss.methodQuality for the GGA fix quality 0..8
SK_QUALITY = ("no GPS", "GNSS Fix", "DGNSS fix", "Precise GNSS", "RTK fixed integer",
              "RTK float", "Estimated (DR) mode", "Manual input", "Simulator mode")


def open_uart(baud):
    if ESP32:
        from machine import UART
        u = UART(2, baud, rx=5, tx=6, rxbuf=2048)   # ESP32-S3-Zero-M: LC29H TXD -> GPIO5, RXD <- GPIO6
        return u, u
    import uart8266
    return uart8266.uarts(baud, rxbuf=1024)


def restore():
    if not ESP32:
        import uart8266
        uart8266.restore()


def find_module():
    """Try the baud rates until valid NMEA arrives -> LC29H object or None."""
    for baud in BAUDS:
        rx, tx = open_uart(baud)
        g = lc29h.LC29H(rx, tx)
        t = time.ticks_ms()
        n = 0
        while time.ticks_diff(time.ticks_ms(), t) < 2500 and n < 3:
            n += len(g.poll())
            time.sleep_ms(50)
        if n >= 3:
            g.baud = baud
            return g
        restore()                     # USB back for a moment (prints become visible)
        print("LC29H: no NMEA at %d baud" % baud)
    return None


print("LC29H on D7/D4: USB serial output stops now - follow along in WebREPL" if not ESP32
      else "LC29H on GPIO16/17")
time.sleep_ms(3000 if not ESP32 else 0)   # time for Ctrl-C if you want to keep the USB REPL
gnss = find_module()
if gnss is None:
    print("LC29H not found - check wiring (TXD -> D7, RXD -> D4), power and baud rate")
    raise SystemExit
print("Found LC29H at %d baud" % gnss.baud)
ver = gnss.ask("PQTMVERNO", "$PQTMVERNO")
print("Firmware:", ver.split(",")[1] if ver else "(no answer)")
if CONFIGURE:
    gnss.ask("PAIR062,3,0", "$PAIR001,062")   # GSV (satellites in view) off
    # (GST is not supported by the LC29H firmware: PAIR062,8,1 -> result 2 = failed)
if JAM_DETECT:
    print("Jamming detection:", "on" if gnss.enable_jamming_detection() else "NOT accepted by the module")

ntrip_client = None
if NTRIP_HOST:
    import ntrip
    try:
        from secrets import NTRIP_USER, NTRIP_PASSWORD
    except ImportError:
        NTRIP_USER, NTRIP_PASSWORD = "", ""
    ntrip_client = ntrip.NTRIPClient(NTRIP_HOST, NTRIP_PORT, NTRIP_MOUNT, NTRIP_USER, NTRIP_PASSWORD)
    print("NTRIP: %s:%d/%s" % (NTRIP_HOST, NTRIP_PORT, NTRIP_MOUNT))

nmea_out = sk = None
if NMEA_UDP:
    import nmea
    nmea_out = nmea.NMEAOut(udp=NMEA_UDP)
    print("NMEA out: UDP %s:%d" % NMEA_UDP)
if SIGNALK_UDP:
    import signalk
    sk = signalk.SignalKUDP(SIGNALK_UDP[0], SIGNALK_UDP[1], SIGNALK_SOURCE)
    print("Signal K out: UDP %s:%d" % SIGNALK_UDP)


def signalk_send(g):
    vals = [("navigation.gnss.methodQuality", SK_QUALITY[g.fix] if g.fix < len(SK_QUALITY) else "Error"),
            ("navigation.gnss.satellites", g.sats)]
    if g.hdop is not None:
        vals.append(("navigation.gnss.horizontalDilution", g.hdop))
    if g.fix and g.lat is not None:
        pos = {"latitude": round(g.lat, 8), "longitude": round(g.lon, 8)}
        if g.alt is not None:
            pos["altitude"] = g.alt
        vals.append(("navigation.position", pos))
    if g.age is not None:
        vals.append(("navigation.gnss.differentialAge", g.age))
    if g.speed_kn is not None:
        vals.append(("navigation.speedOverGround", round(g.speed_kn * KN, 3)))
    if g.course is not None:
        vals.append(("navigation.courseOverGroundTrue", round(g.course * D2R, 4)))
    if g.date and g.utc and len(g.date) == 6 and len(g.utc) >= 6:
        d, u = g.date, g.utc
        vals.append(("navigation.datetime", "20%s-%s-%sT%s:%s:%sZ" % (d[4:6], d[2:4], d[0:2], u[0:2], u[2:4], u[4:])))
    sk.send(vals)


def summary(g):
    s = "%-10s %2d sats" % (g.fix_text(), g.sats)
    if JAM_DETECT:
        s += "  jam %s" % g.jam_text()
    if g.fix and g.lat is not None:
        s += "  %.8f %.8f  %.2f m" % (g.lat, g.lon, g.alt or 0)
    if g.err_lat is not None:
        s += "  +-%.3f/%.3f m" % (g.err_lat, g.err_lon)
    if g.hdop is not None:
        s += "  hdop %.1f" % g.hdop
    if g.speed_kn is not None:
        s += "  %.1f kn %.0f deg" % (g.speed_kn, g.course or 0)
    if ntrip_client:
        s += "  | ntrip %s %d B" % (ntrip_client.status, ntrip_client.bytes)
        if g.age is not None:
            s += " age %.0f s" % g.age
    if g.bad:
        s += "  | bad %d" % g.bad
    return s


def jam_check(ms, state):
    """Warn when the jamming status changes, and repeat while it is not ok."""
    j = gnss.jamming()
    if j == state[0] and not (j >= 2 and time.ticks_diff(ms, state[1]) >= JAM_REPEAT_S * 1000):
        return
    if j >= 2:
        msg = "GNSS JAMMING %s" % gnss.jam_text()
        print("!!!", msg, "- position may be wrong")
    elif state[0] >= 2:
        msg = "GNSS jamming over"
        print(msg)
    else:
        msg = None
    if msg and nmea_out:
        nmea_out.send(nmea.sentence("GN", "TXT", ("01", "01", "02", msg)))
    if sk and (msg or j == 1):
        state_sk = "alarm" if j >= 3 else "warn" if j == 2 else "normal"
        sk.send([("notifications.navigation.gnss.jamming",
                  {"state": state_sk, "method": ["visual", "sound"] if j >= 2 else [],
                   "message": msg or "GNSS: no jamming"})])
    state[0], state[1] = j, ms


def loop():
    last_gga = None
    jam_state = [0, 0]
    t_print = t_gga = time.ticks_ms()
    while True:
        lines = gnss.poll()
        if lines:
            if nmea_out:
                nmea_out.send(*[l + "\r\n" for l in lines])
            for l in lines:
                if l[3:6] == "GGA":
                    last_gga = l
                    if sk:
                        signalk_send(gnss)
        if JAM_DETECT:
            jam_check(time.ticks_ms(), jam_state)
        if ntrip_client:
            data = ntrip_client.poll()
            if data:
                gnss.rtcm(data)
            if last_gga and time.ticks_diff(time.ticks_ms(), t_gga) > NTRIP_GGA_EVERY_S * 1000:
                t_gga = time.ticks_ms()
                ntrip_client.send_gga(last_gga)
        if time.ticks_diff(time.ticks_ms(), t_print) > PRINT_EVERY_S * 1000:
            t_print = time.ticks_ms()
            print(summary(gnss))
        time.sleep_ms(10)


try:
    loop()
except Exception as e:                # USB is detached on the ESP8266: keep the error in a file
    with open("lc29h_error.txt", "w") as f:
        f.write("%d ms\n" % time.ticks_ms())
        sys.print_exception(e, f)
    raise
finally:
    restore()
