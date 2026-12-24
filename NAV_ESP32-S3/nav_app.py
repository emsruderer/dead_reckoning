# nav_app.py - navigation app: BNO085 (heading, pitch, roll) + LC29H(DA) GNSS (position,
# speed, course, RTK) on one ESP32-S3 (Waveshare ESP32-S3-Zero-M) or ESP8266.
# Started by main.py (APP = "nav_app").
#
# Output (the board is a TCP server: on the PC  nc <board-ip> 20220  - no firewall rule needed)
#   text      one summary line per second: TCP port 20221, optional UDP
#             (and the console, if USB_NMEA is off)
#   jamming   LC29H jamming detection ($PAIRSPF L1, $PAIRSPF5 L5): both bands in every text line,
#             a band counts as jammed after JAM_CONFIRM_S seconds of warnings in a row (blips ignored),
#             a warning line + $GNTXT sentence when it changes, repeated while not ok
#   Signal K  TCP port 20222: navigation.attitude as Signal K delta JSON, 5 Hz
#   NMEA 0183 TCP port 20220 (OpenCPN / Signal K: "TCP client" to <board-ip>:20220),
#             USB serial port (ESP32, /dev/ttyACM0), optional UDP, one stream:
#               GNSS sentences as they come (GGA, RMC, VTG, GSA, GST)  1 Hz
#               $HCHDG magnetic heading + variation, $HCHDT true heading 10 Hz
#             variation: WMM2025 at the GNSS position (wmm.py), also filled into the
#             empty variation fields of RMC (an N2K variation can win in Signal K by source priority)
#               $HCXDR PITCH / ROLL / YAW                               10 Hz
#   spoofing  OSNMA (Galileo navigation message authentication, LC29H): the position from the
#             authenticated satellites ($PQTMNMASTATUS) is compared with the normal (RTK) fix every
#             second; a warning line + $GNTXT when they differ by more than OSNMA_MAX_DIFF_M for
#             OSNMA_CONFIRM_S s, or when authentication is lost for OSNMA_LOST_S s
#   time      ESP32 clock from NTP; the same UTC goes to the LC29H as OSNMA reference time
#             ($PQTMNMATIMESYNC, needed after every LC29H start; OSNMA itself is switched on
#             once with LC29H_ESP32-S3/osnma_setup.py)
#
# Wiring                       Mounting: sensor X towards the bow, Z up.
#   Waveshare ESP32-S3-Zero-M (all on the soldered headers; GPIO21 = onboard RGB LED, not used)
#     BNO085  SDA -> GPIO8, SCL -> GPIO9, VIN -> 3V3, GND
#     LC29H   TXD -> GPIO5 (ESP RX), RXD -> GPIO6 (ESP TX), VCC, GND, L1+L5 antenna
#     USB (native, the GNSS has its own UART): start-up messages as text, then NMEA 0183.
#   ESP8266 (D1 mini)
#     BNO085  SDA D2, SCL D1, VIN 3V3, GND
#     LC29H   TXD -> D7, RXD -> D4, VCC, GND, L1+L5 antenna
#     The GNSS takes over the USB UART: USB output stops after start-up ->
#     WebREPL or the UDP text (python3 NAV_ESP32-S3/pc/text_listen.py).
import gc
import sys
import time
import math
import machine
from machine import Pin, SoftI2C
import bno085
import lc29h
import nmea

# --- settings ---
PRINT_EVERY_MS = 1000
NMEA_TCP_PORT = 20220                  # NMEA 0183 TCP server on the board (None = off)
TEXT_TCP_PORT = 20221                  # summary lines TCP server on the board (None = off)
USB_NMEA = True                        # ESP32: NMEA 0183 on the USB port once the app runs, instead
                                       # of the text lines (any baud rate). False = text on USB
SK_TCP_PORT = 20222                    # Signal K delta JSON TCP server: navigation.attitude
                                       # (Signal K has no XDR parser; connection type "Signal K",
                                       #  TCP, host <board-ip>, port 20222) (None = off)
SK_EVERY_MS = 200                      # attitude rate (5 Hz)
TEXT_UDP = None                        # also as UDP, e.g. ("192.168.20.58", 10111) (PC firewall!)
NMEA_UDP = None                        # also as UDP, e.g. ("192.168.20.58", 10110) (PC firewall!)
NMEA_EVERY_MS = 100                    # HDG + XDR rate (10 Hz)
GNSS_FORWARD = ("GGA", "RMC", "VTG", "GSA", "GST")   # GNSS sentences passed on
MAG_VARIATION_DEG = "wmm"              # "wmm": from the World Magnetic Model at the GNSS position
                                       # (until the first fix: none); a number, e.g. 2.5 (east +):
                                       # fixed; None: no variation. Fills HDG + RMC, sends HDT
WMM_UPDATE_S = 600                     # check every 10 min whether the WMM variation needs updating
WMM_MOVE_DEG = 0.2                     # ... recompute after moving more than this (lat/lon degrees)
WMM_CACHE = "wmm_var.txt"              # last variation + its position, survives a restart

USE_COMPASS = True                     # BNO085 9 axes (absolute heading)
YAW_OFFSET_DEG = -90                   # chip ENU -> North-West-Up (verified: X north = 0)
PITCH_SIGN = 1                         # verified: + = bow up
ROLL_SIGN = 1                          # verified: + = starboard down
SAVE_CAL = True                        # store the BNO085 calibration once accuracy is high

GNSS_BAUDS = (115200, 460800, 9600)
GNSS_CONFIGURE = True                  # GSV + GLL off (less traffic)
JAM_DETECT = True                      # GNSS jamming detection + warnings
SHOW_EPE = True                        # module's estimated position error ($PQTMEPE) in the text line
JAM_REPEAT_S = 10                      # repeat the warning while jammed
JAM_CONFIRM_S = 3                      # warn only after a band reports jamming this many seconds
                                       # in a row (and "over" after as many ok reports)
OSNMA_TIME = True                      # NTP time -> ESP32 clock + LC29H OSNMA reference time
OSNMA_TIME_ACCURACY_S = 3              # error of the NTP time we report (below 15 s = fast MAC)
OSNMA_RETRY_S = 60                     # no WiFi / NTP failed: try again after this long
OSNMA_CHECK = True                     # spoofing check with the OSNMA-authenticated position
OSNMA_MAX_DIFF_M = 50                  # normal fix this far from the authenticated one -> spoofing?
                                       # (the authenticated fix uses only a few Galileo satellites,
                                       #  no RTK: a few metres of difference are normal)
OSNMA_CONFIRM_S = 5                    # ... for this many seconds in a row
OSNMA_LOST_S = 60                      # warn when authentication (once reached) is lost this long
OSNMA_FORWARD = False                  # also pass $GNAMC / $GNASA on (authenticated RMC / GSA)

NTRIP_PROFILE = "auto"                 # RTK corrections: "auto" = by position (ntrip.choose():
                                       #   near Kadaster station <10 km, else SAPOS NI VRS in
                                       #   Lower Saxony, else nearest Kadaster station),
                                       #   or a fixed profile "sapos_ni" / "nl_kadaster", None = off.
                                       #   SAPOS login: NTRIP_USER/NTRIP_PASSWORD in secrets.py
NTRIP_SELECT_S = 60                    # "auto": check the best source every minute
NTRIP_GGA_EVERY_S = 10                 # position to the caster, only for VRS profiles
NTRIP_MAX_FAILURES = 10                # this many refused / unanswered requests in a row: NTRIP off
                                       # until the next start (no WiFi does not count)

if OSNMA_FORWARD:
    GNSS_FORWARD += ("AMC", "ASA")
ESP32 = sys.platform == "esp32"
# pins (ESP32: Waveshare ESP32-S3-Zero-M; the S3 has no GPIO22, GPIO21 is the RGB LED)
I2C_SCL, I2C_SDA = (9, 8) if ESP32 else (5, 4)          # ESP8266: D1, D2
GNSS_RX, GNSS_TX = 5, 6                                 # ESP32 only: LC29H TXD -> 5, RXD <- 6
R2D = 180 / math.pi

# --- BNO085 (I2C, before the UART swap so errors are still visible on USB) ---
if not ESP32:
    machine.freq(160000000)
i2c = SoftI2C(scl=Pin(I2C_SCL), sda=Pin(I2C_SDA), freq=400000, timeout=100000)
imu = bno085.BNO085(i2c)
print("BNO085 at 0x%02x, firmware %d.%d.%d" % ((imu.addr,) + imu.product[:3]))
imu.enable(bno085.ROTATION_VECTOR if USE_COMPASS else bno085.GAME_ROTATION_VECTOR, 10)

nmea_out = None
if TEXT_UDP:
    import socket
    text_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    text_addr = socket.getaddrinfo(TEXT_UDP[0], TEXT_UDP[1])[0][-1]
text_tcp = None
if TEXT_TCP_PORT:
    import tcpserve
    text_tcp = tcpserve.TCPBroadcast(TEXT_TCP_PORT, max_clients=4 if ESP32 else 2)
sk_tcp = None
if SK_TCP_PORT:
    import tcpserve
    sk_tcp = tcpserve.TCPBroadcast(SK_TCP_PORT, max_clients=1)
USB_NMEA = USB_NMEA and ESP32
usb_nmea_on = False                    # set when loop() starts: until then USB shows the messages
USB_PAUSE_MS = 5000                    # no USB output for this long if the PC does not read it
usb_retry = None                       # ticks_ms when a paused USB output may go on


def console(line):
    """Text on USB / WebREPL, unless the USB port carries NMEA."""
    if not usb_nmea_on:
        print(line)


class NavOut(nmea.NMEAOut):
    """NMEA output that also writes to the USB port."""
    def send(self, *lines):
        global usb_retry
        super().send(*lines)
        if not usb_nmea_on:
            return
        t = time.ticks_ms()
        if usb_retry is not None and time.ticks_diff(t, usb_retry) < 0:
            return
        usb_retry = None
        sys.stdout.buffer.write("".join(lines).encode())
        # port open on the PC but nobody reads: each write blocks up to 0.5 s -> pause
        if time.ticks_diff(time.ticks_ms(), t) > 100:
            usb_retry = time.ticks_add(time.ticks_ms(), USB_PAUSE_MS)


if ESP32:
    import select
    usb_in = select.poll()
    usb_in.register(sys.stdin, select.POLLIN)


def usb_drain():
    """Throw away what the PC sends (e.g. the echo of a tty). A full input buffer would also
    block Ctrl-C, and then mpremote / upload_nav.sh cannot stop the app."""
    for _ in range(64):
        if not usb_in.poll(0):
            break
        sys.stdin.buffer.read(1)


if TEXT_TCP_PORT or NMEA_TCP_PORT or SK_TCP_PORT:
    import tcpserve
    tcpserve.log = console
if NMEA_UDP or NMEA_TCP_PORT or USB_NMEA:
    nmea_out = NavOut(udp=NMEA_UDP, tcp_port=NMEA_TCP_PORT)
import network
WLAN = network.WLAN(network.WLAN.IF_STA)
MY_IP = WLAN.ipconfig("addr4")[0]
WIFI_CHECK_S = 15                      # reconnect the WiFi if it dropped (or failed at boot)


def say(line):
    console(line)
    if text_tcp:
        text_tcp.send(line + "\r\n")
    if TEXT_UDP:
        try:
            text_sock.sendto((line + "\n").encode(), text_addr)
        except OSError:
            pass


# --- LC29H (UART: ESP32 RX GPIO5 / TX GPIO6, ESP8266 RX on D7 / TX on D4) ---
def open_uart(baud):
    if ESP32:
        from machine import UART
        u = UART(2, baud, rx=GNSS_RX, tx=GNSS_TX, rxbuf=2048)
        return u, u
    import uart8266
    return uart8266.uarts(baud, rxbuf=512)


def restore():
    if not ESP32:
        import uart8266
        uart8266.restore()


# machine.reset_cause() codes differ per port (MicroPython v1.29 ports/*/modmachine.c)
if ESP32:      # HARD covers machine.reset() (upload_nav.sh, nav_app after an error) and a panic
    RESET_CAUSES = {0: "unknown", 1: "power on", 2: "hard reset (machine.reset / crash)",
                    3: "watchdog", 4: "deep sleep", 5: "soft reset"}
else:          # ESP8266 (rst_info reason)
    RESET_CAUSES = {0: "power on", 1: "hardware watchdog", 2: "exception (crash)",
                    3: "software watchdog", 4: "soft reset", 5: "deep sleep", 6: "reset button / USB"}
say("nav_app: start after %s" % RESET_CAUSES.get(machine.reset_cause(), machine.reset_cause()))
if not ESP32:
    say("nav_app: GNSS takes over the USB UART in 3 s - follow along via WebREPL or UDP text")
    time.sleep_ms(3000)
gnss = None
for baud in GNSS_BAUDS:
    rx, tx = open_uart(baud)
    g = lc29h.LC29H(rx, tx)
    t = time.ticks_ms()
    n = 0
    while time.ticks_diff(time.ticks_ms(), t) < 2500 and n < 3:
        n += len(g.poll())
        time.sleep_ms(50)
    if n >= 3:
        gnss = g
        break
    restore()
    say("LC29H: no NMEA at %d baud" % baud)
if gnss is None:
    say("LC29H not found - check TXD -> %s, RXD -> %s" % (("GPIO%d" % GNSS_RX, "GPIO%d" % GNSS_TX) if ESP32 else ("D7", "D4")))
    raise SystemExit
ver = gnss.ask("PQTMVERNO", "$PQTMVERNO")
say("LC29H at %d baud, firmware %s" % (baud, ver.split(",")[1] if ver else "?"))
if GNSS_CONFIGURE:
    gnss.ask("PAIR062,3,0", "$PAIR001,062")    # GSV off
    gnss.ask("PAIR062,1,0", "$PAIR001,062")    # GLL off (same as GGA/RMC)
    # (GST is not supported by the LC29H firmware: PAIR062,8,1 -> result 2 = failed)
if SHOW_EPE:
    say("Position error estimate ($PQTMEPE): %s" % ("on" if gnss.enable_epe() else "NOT accepted by the module"))
if JAM_DETECT:
    gnss.jam_confirm = JAM_CONFIRM_S
    say("Jamming detection: %s" % ("on" if gnss.enable_jamming_detection() else "NOT accepted by the module"))



osnma_time_done = not OSNMA_TIME       # True once the LC29H answered (OK or ERROR)


def osnma_time():
    """NTP -> ESP32 clock (UTC) -> LC29H OSNMA reference time. Blocks up to ~2 s (DNS + NTP)."""
    global osnma_time_done
    if not WLAN.isconnected():
        return
    import ntptime
    try:
        ntptime.settime()
    except OSError:
        say("NTP failed - OSNMA reference time retry in %d s" % OSNMA_RETRY_S)
        return
    utc = time.gmtime()
    ok, reply = gnss.osnma_time_sync(utc, accuracy_s=OSNMA_TIME_ACCURACY_S)
    if reply is None:
        say("OSNMA reference time: no answer from the LC29H, retry in %d s" % OSNMA_RETRY_S)
        return
    osnma_time_done = True
    say("UTC %04d-%02d-%02d %02d:%02d:%02d from NTP; OSNMA reference time %s"
        % (utc[:6] + ("accepted" if ok else "refused (%s) - OSNMA off?" % reply,)))


if OSNMA_TIME:
    osnma_time()

ntrip_client = None
ntrip_name = None                      # profile / mountpoint in use
ntrip_off = False                      # switched off after NTRIP_MAX_FAILURES


def ntrip_use(name):
    """Connect to a correction source (closes the previous one)."""
    global ntrip_client, ntrip_name
    if ntrip_client:
        ntrip_client.close()
    ntrip_client, ntrip_name = None, name
    gc.collect()
    ntrip_client = ntrip.client_for(name)
    say("NTRIP %s:%d/%s%s" % (ntrip_client.host, ntrip_client.port, ntrip_client.mount,
                              " (sends our position)" if ntrip_client.needs_gga else ""))


def ntrip_poll():
    """RTCM data or None. VRS casters (SAPOS) refuse requests without a position: no new
    request to them without a fix (an open connection is still read)."""
    global ntrip_off
    c = ntrip_client
    if c.needs_gga and c.sock is None and not gnss.fix:
        c.status = "waiting for GNSS fix"
        return None
    data = c.poll()
    if c.failures >= NTRIP_MAX_FAILURES:
        ntrip_off = True
        say("NTRIP off until the next start: %d failed requests in a row (%s)" % (c.failures, c.status))
        c.status = "off (%d failures)" % c.failures
        c.close()
    return data


if NTRIP_PROFILE:
    import ntrip
    if NTRIP_PROFILE != "auto":
        ntrip_use(NTRIP_PROFILE)
    else:
        say("NTRIP auto: source is chosen at the first fix")
if NMEA_TCP_PORT:
    say("NMEA 0183 TCP server: %s:%d" % (MY_IP, NMEA_TCP_PORT))
if SK_TCP_PORT:
    say("Signal K TCP server:  %s:%d (attitude)" % (MY_IP, SK_TCP_PORT))
if TEXT_TCP_PORT:
    say("Text TCP server:      %s:%d" % (MY_IP, TEXT_TCP_PORT))
if USB_NMEA:
    say("NMEA 0183 on this USB port from now on, text only on the text TCP port")
if NMEA_UDP:
    say("NMEA 0183 out: UDP %s:%d" % NMEA_UDP)

# chip frame -> North-West-Up: q_out = q_offset * q_chip (same math as bno085_app, verified)
_c = math.cos(math.radians(YAW_OFFSET_DEG) / 2)
_s = math.sin(math.radians(YAW_OFFSET_DEG) / 2)


def attitude():
    """(heading 0..360, pitch, roll, yaw -180..180 clockwise) in degrees, NMEA signs."""
    w, x, y, z = imu.quat
    w, x, y, z = _c * w - _s * z, _c * x - _s * y, _c * y + _s * x, _c * z + _s * w
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)) * R2D
    pitch = -math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))) * R2D
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) * R2D
    return (-yaw) % 360, PITCH_SIGN * pitch, ROLL_SIGN * roll, -yaw


variation = MAG_VARIATION_DEG if MAG_VARIATION_DEG != "wmm" else None
wmm_pos = None                         # (lat, lon) the WMM variation was computed for
if MAG_VARIATION_DEG == "wmm":
    try:                               # last value: variation hardly changes (0.1 deg/year)
        with open(WMM_CACHE) as f:
            v, la, lo = (float(x) for x in f.read().split())
        variation, wmm_pos = v, (la, lo)
    except (OSError, ValueError):
        pass


def update_variation():
    """WMM variation at the current position, when there is none yet or the boat moved more
    than WMM_MOVE_DEG. wmm is loaded only for this and unloaded again (RAM is tight).
    Returns None (nothing to do), True (updated) or False (failed, previous value kept)."""
    global variation, wmm_pos
    if not (gnss.fix and gnss.lat is not None):
        return None
    if wmm_pos and abs(gnss.lat - wmm_pos[0]) < WMM_MOVE_DEG and abs(gnss.lon - wmm_pos[1]) < WMM_MOVE_DEG:
        return None
    gc.collect()
    try:
        import wmm
        year = wmm.year(gnss.date) if gnss.date else 2026.5
        variation = wmm.declination(gnss.lat, gnss.lon, year, (gnss.alt or 0) / 1000)
        wmm_pos = (gnss.lat, gnss.lon)
        ok = True
    except (MemoryError, ValueError, OSError) as e:
        ok = e
    sys.modules.pop("wmm", None)
    gc.collect()
    if ok is not True:
        say("WMM variation failed (%r) - retry in 60 s" % ok)
        return False
    try:
        with open(WMM_CACHE, "w") as f:
            f.write("%.3f %.3f %.3f" % (variation, wmm_pos[0], wmm_pos[1]))
    except OSError:
        pass
    return True


def fill_rmc(line):
    """Put the variation into the (empty) RMC fields 10 + 11; keep a value the GNSS gives."""
    f = line[1:line.rfind("*")].split(",")
    if variation is None or len(f) < 12 or f[10]:
        return line + "\r\n"
    f[10] = "%.1f" % abs(variation)
    f[11] = "E" if variation >= 0 else "W"
    return nmea.sentence(f[0][:2], f[0][2:], f[1:])


def summary():
    hdg, pitch, roll, _ = attitude()
    s = "hdg %5.1f (%s" % (hdg, bno085.accuracy_text(imu.accuracy))
    if variation is not None:
        s += " var %.1f%s" % (abs(variation), "E" if variation >= 0 else "W")
    if imu.heading_error is not None and USE_COMPASS:
        s += " +-%.0f" % imu.heading_error
    s += ")  pitch %5.1f  roll %5.1f | %s %d sats" % (pitch, roll, gnss.fix_text(), gnss.sats)
    if JAM_DETECT:
        s += " jam %s" % gnss.jam_text()
    if gnss.fix and gnss.lat is not None:
        s += "  %.7f %.7f %.1f m" % (gnss.lat, gnss.lon, gnss.alt or 0)
    epe = gnss.epe() if gnss.fix else None
    if epe:
        s += " epe +-%.2f m (h +-%.2f)" % epe
    elif gnss.err_lat is not None:
        s += " +-%.2f m" % max(gnss.err_lat, gnss.err_lon)
    if gnss.speed_kn is not None:
        s += " | SOG %.1f kn COG %03.0f" % (gnss.speed_kn, gnss.course or 0)
    if OSNMA_CHECK:
        s += " | osnma %s" % OSNMA_TEXT[osnma_state[0]]
        if osnma_state[0] in (2, 4):
            s += " %d gal" % gnss.nma_sats
        if osnma_diff is not None:
            s += " diff %.0f m" % osnma_diff
    if ntrip_client:
        s += " | ntrip %s %d B" % (ntrip_client.status, ntrip_client.bytes)
        if gnss.age is not None:
            s += " age %.0f s" % gnss.age
    if nmea_out:
        s += " | nmea %d err %d" % (nmea_out.sent, nmea_out.errors)
        if nmea_out.tcp:
            s += " tcp clients %d" % len(nmea_out.tcp.clients)
    s += " | mem %d memerr %d" % (gc.mem_free(), mem_errors)
    return s


def jam_check(ms, state):
    """Warn when the jamming status changes, and repeat while it is not ok."""
    j = gnss.jamming()
    if j != state[0] or (j >= 2 and time.ticks_diff(ms, state[1]) >= JAM_REPEAT_S * 1000):
        if j >= 2:
            msg = "GNSS JAMMING %s" % gnss.jam_text()
            say("!!! " + msg + " - position may be wrong")
        elif state[0] >= 2:
            msg = "GNSS jamming over"
            say(msg)
        else:
            msg = None
        if msg and nmea_out:
            nmea_out.send(nmea.sentence("GN", "TXT", ("01", "01", "02", msg)))
        state[0], state[1] = j, ms


# OSNMA state: 0 no status from the LC29H (OSNMA off), 1 not authenticated (yet),
# 2 authenticated, 3 authentication lost (warning), 4 position differs (spoofing warning)
OSNMA_TEXT = ("?", "--", "ok", "LOST", "SPOOFING")
osnma_state = [0, 0, 0, None, False]   # state, last warning ms, diff count, lost since, ever ok
osnma_diff = None                      # metres between the normal and the authenticated fix


def distance_m(lat1, lon1, lat2, lon2):
    """Short distances: flat earth is accurate enough."""
    dy = (lat2 - lat1) * 111195.0
    dx = (lon2 - lon1) * 111195.0 * math.cos((lat1 + lat2) / 2 / R2D)
    return math.sqrt(dx * dx + dy * dy)


def osnma_check(ms):
    """Once a second: compare the normal fix with the OSNMA-authenticated one, warn on changes."""
    global osnma_diff
    st = osnma_state
    a = gnss.osnma()
    osnma_diff = None
    if a == 1 and gnss.fix and gnss.lat is not None and gnss.nma_lat is not None:
        osnma_diff = distance_m(gnss.lat, gnss.lon, gnss.nma_lat, gnss.nma_lon)
    st[2] = st[2] + 1 if osnma_diff is not None and osnma_diff > OSNMA_MAX_DIFF_M else 0
    if a == 1:
        st[3], st[4] = None, True
    elif st[4] and gnss.fix:           # was authenticated, now not (or no status any more)
        if st[3] is None:
            st[3] = ms
    else:
        st[3] = None
    if st[2] >= OSNMA_CONFIRM_S:
        new = 4
    elif st[3] is not None and time.ticks_diff(ms, st[3]) >= OSNMA_LOST_S * 1000:
        new = 3
    elif a == 1:
        new = 2
    else:
        new = 0 if a is None and not st[4] else 1
    msg = None
    if new >= 3 and (new != st[0] or time.ticks_diff(ms, st[1]) >= JAM_REPEAT_S * 1000):
        if new == 4:
            msg = "GNSS SPOOFING? position %.0f m from the OSNMA-authenticated position" % osnma_diff
        else:
            msg = "GNSS OSNMA authentication lost for %d s" % (time.ticks_diff(ms, st[3]) // 1000)
        say("!!! " + msg)
        st[1] = ms
    elif st[0] >= 3 and new < 3:
        msg = "GNSS OSNMA check ok again" if new == 2 else "GNSS OSNMA warning over"
        say(msg)
    elif new == 2 and st[0] < 2:
        say("GNSS position authenticated by OSNMA (%d Galileo satellites)" % gnss.nma_sats)
    if msg and nmea_out:
        nmea_out.send(nmea.sentence("GN", "TXT", ("01", "01", "02", msg)))
    st[0] = new


SK_ATTITUDE = ('{"updates":[{"values":[{"path":"navigation.attitude",'
               '"value":{"roll":%.4f,"pitch":%.4f,"yaw":%.4f}}]}]}\n')


mem_errors = 0


def wifi_check(wifi_up):
    """Non-blocking: start a reconnect when the WiFi is down; report changes."""
    global MY_IP
    up = WLAN.isconnected()
    if up and not wifi_up:
        MY_IP = WLAN.ipconfig("addr4")[0]
        say("WiFi connected: %s (TCP ports %s)" % (MY_IP, ", ".join(
            str(p) for p in (NMEA_TCP_PORT, TEXT_TCP_PORT, SK_TCP_PORT) if p)))
    elif not up:
        if wifi_up:
            say("WiFi lost - reconnecting")
        if WLAN.status() != network.STAT_CONNECTING:
            try:
                from secrets import WIFI_SSID, WIFI_PASSWORD
                WLAN.active(True)
                WLAN.connect(WIFI_SSID, WIFI_PASSWORD)
            except (OSError, ImportError):
                pass
    return up


def loop():
    cal_saved = not (SAVE_CAL and USE_COMPASS)
    jam_state = [0, 0]
    last_gga = None
    t_nmea = t_print = t_gga = t_sk = time.ticks_ms()
    t_wmm = None
    t_sel = time.ticks_add(time.ticks_ms(), -NTRIP_SELECT_S * 1000)   # choose at once
    t_wifi = t_osnma = t_osnma_chk = time.ticks_ms()
    wifi_up = WLAN.isconnected()
    global mem_errors, usb_nmea_on
    usb_nmea_on = USB_NMEA
    while True:
        try:
            if ESP32:
                usb_drain()
            imu.update()
            lines = gnss.poll()
            if lines:
                fwd = [fill_rmc(l) if l[3:6] == "RMC" else l + "\r\n"
                       for l in lines if l[3:6] in GNSS_FORWARD]
                if nmea_out and fwd:
                    nmea_out.send(*fwd)
                for l in lines:
                    if l[3:6] == "GGA":
                        last_gga = l if gnss.fix else None     # never send an empty position
            ms = time.ticks_ms()
            if not cal_saved and imu.accuracy == 3:
                imu.save_calibration()
                cal_saved = True
                say("BNO085 calibration high -> saved")
            if JAM_DETECT:
                jam_check(ms, jam_state)
            if OSNMA_CHECK and time.ticks_diff(ms, t_osnma_chk) >= 1000:
                t_osnma_chk = ms
                osnma_check(ms)
            if (NTRIP_PROFILE == "auto" and not ntrip_off and gnss.fix and gnss.lat is not None
                    and time.ticks_diff(ms, t_sel) >= NTRIP_SELECT_S * 1000):
                t_sel = ms
                name = ntrip.choose(gnss.lat, gnss.lon, ntrip_name)
                if name != ntrip_name:
                    ntrip_use(name)
            if ntrip_client and not ntrip_off:
                data = ntrip_poll()
                if data:
                    gnss.rtcm(data)
                if (ntrip_client.needs_gga and last_gga
                        and time.ticks_diff(ms, t_gga) > NTRIP_GGA_EVERY_S * 1000):
                    t_gga = ms
                    ntrip_client.send_gga(last_gga)
            if nmea_out and time.ticks_diff(ms, t_nmea) >= NMEA_EVERY_MS:
                t_nmea = ms
                hdg, pitch, roll, yaw = attitude()
                out = [nmea.xdr(("A", pitch, "D", "PITCH"), ("A", roll, "D", "ROLL"), ("A", yaw, "D", "YAW"))]
                if USE_COMPASS:
                    out.insert(0, nmea.hdg(hdg, variation=variation))
                    if variation is not None:
                        out.insert(1, nmea.hdt((hdg + variation) % 360))
                nmea_out.send(*out)
            if MAG_VARIATION_DEG == "wmm" and gnss.fix and (
                    t_wmm is None or time.ticks_diff(ms, t_wmm) >= WMM_UPDATE_S * 1000):
                t_wmm = ms
                r = update_variation()
                if r:
                    say("WMM variation %.2f deg at the current position" % variation)
                elif r is False:
                    t_wmm = time.ticks_add(ms, (60 - WMM_UPDATE_S) * 1000)   # retry in 60 s
            if sk_tcp and time.ticks_diff(ms, t_sk) >= SK_EVERY_MS:
                t_sk = ms
                _, pitch, roll, yaw = attitude()
                # Signal K signs = our NMEA signs: roll + starboard down, pitch + bow up, yaw + clockwise
                sk_tcp.send(SK_ATTITUDE % (roll / R2D, pitch / R2D, yaw / R2D))
            if time.ticks_diff(ms, t_wifi) >= WIFI_CHECK_S * 1000:
                t_wifi = ms
                wifi_up = wifi_check(wifi_up)
            if not osnma_time_done and wifi_up and time.ticks_diff(ms, t_osnma) >= OSNMA_RETRY_S * 1000:
                t_osnma = ms
                osnma_time()
            if time.ticks_diff(ms, t_print) >= PRINT_EVERY_MS:
                t_print = ms
                gc.collect()                  # keep the heap tidy (avoids fragmentation)
                say(summary())
            time.sleep_ms(2)
        except MemoryError:            # heap fragmented: skip this pass, tidy up, carry on
            gc.collect()
            mem_errors += 1


try:
    loop()
except Exception as e:                 # USB is detached: keep the error in a file
    with open("nav_error.txt", "w") as f:
        f.write("%d ms\n" % time.ticks_ms())
        sys.print_exception(e, f)
    if not isinstance(e, KeyboardInterrupt):
        restore()
        time.sleep(5)
        machine.reset()                # start again instead of leaving dead TCP ports
    raise
finally:
    restore()
