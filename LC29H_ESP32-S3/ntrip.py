# ntrip.py - minimal NTRIP client (v1, plain TCP) for RTK corrections on MicroPython.
# Connects to a caster, requests a mountpoint and returns the RTCM3 stream in pieces,
# without blocking. VRS / network-RTK mountpoints (e.g. SAPOS) need the rover position:
# send a GGA sentence every few seconds with send_gga(). Single-station mountpoints
# (e.g. ntrip.kadaster.nl) do not - then no position leaves the boat.
#
#   import ntrip
#   c = ntrip.NTRIPClient.from_profile("nl_kadaster")      # or "sapos_ni"
#   # c = ntrip.NTRIPClient("host", 2101, "MOUNT", "user", "password")
#   # automatic: name = ntrip.choose(lat, lon, current_name) -> profile name or mountpoint
#   while True:
#       data = c.poll()          # bytes or None
#       if data: gnss.rtcm(data)
#       # every ~10 s: c.send_gga(gga_line_from_receiver)   (sent only if c.needs_gga)
import math
import socket
import time

try:
    from binascii import b2a_base64
except ImportError:
    from ubinascii import b2a_base64

# name: (host, port, mountpoint, needs GGA, needs login)
# login: NTRIP_USER / NTRIP_PASSWORD in secrets.py - only sent to profiles that need it
PROFILES = {
    # NSGI/Kadaster free real-time data, no account or login. Port 2101 = plain TCP.
    # Single base stations, RTCM 3.3 MSM7 GPS+GLO+GAL+BDS + base position (1006), no GGA.
    # Live list: https://ntrip.kadaster.nl/sourcetable.htm
    "nl_kadaster": ("ntrip.kadaster.nl", 2101, "DELZ00NLD0", False, False),
    # SAPOS Niedersachsen open service (free, login from the LGLN registration in secrets.py).
    # VRS: a virtual base station at our position (sent as GGA) -> baseline ~0 km.
    # VRS_3_4G_NI: RTCM 3.2 MSM4 GPS+GLO+GAL+BDS + base position (1006).
    # Other host name: www.sapos-ni-ntrip.de
    "sapos_ni": ("openservice-sapos.niedersachsen.de", 2101, "VRS_3_4G_NI", True, True),
}

# Kadaster stations (mountpoint, lat, lon) from the sourcetable, Dec 2026.
# Only free stations: Apeldoorn (APEL00NLD0) is left out on purpose (not a free station).
NL_STATIONS = (
    ("AMEL00NLD0", 53.45, 5.76),  # Ameland
    ("BORS00NLD0", 51.70, 3.06),  # Borssele Alpha (offshore platform)
    ("CBW100NLD0", 51.97, 4.93),  # Cabauw
    ("DELF00NLD0", 51.99, 4.39),  # Delft
    ("DELZ00NLD0", 53.33, 6.93),  # Delfzijl Tide Gauge
    ("DHEL00NLD0", 52.96, 4.74),  # Den Helder
    ("EIJS00NLD0", 50.76, 5.68),  # Eijsden
    ("EPL100NLD0", 52.00, 3.28),  # Europlatform (offshore)
    ("HARL00NLD0", 53.18, 5.41),  # Harlingen
    ("HHO200NLD0", 51.98, 4.12),  # Hoek van Holland
    ("HKNO00NLD0", 52.70, 4.29),  # Hollandse Kust Noord (offshore platform)
    ("HKWA00NLD0", 52.68, 3.80),  # Hollandse Kust West Alpha (offshore platform)
    ("HKZU00NLD0", 52.32, 4.04),  # Hollandse Kust Zuid (offshore platform)
    ("IJMU00NLD0", 52.46, 4.56),  # IJmuiden
    ("KOS100NLD0", 52.17, 5.82),  # Radio-Kootwijk
    ("SCHI00NLD0", 53.48, 6.16),  # Schiermonnikoog
    ("TERS00NLD0", 53.36, 5.22),  # Terschelling
    ("TXE200NLD0", 53.04, 4.85),  # Texel
    ("VLIE00NLD0", 53.30, 5.09),  # Vlieland
    ("VLIS00NLD0", 51.44, 3.60),  # Vlissingen
    ("WSRA00NLD0", 52.91, 6.60),  # Westerbork
)
NL_MAX_KM = 10         # a Kadaster station this close: use it, else SAPOS VRS in its area
                       # (VRS = virtual base at ~0 km); outside it: nearest NL station
SWITCH_KM = 3          # hysteresis: switch only when clearly better (no flip-flopping)


def distance_km(lat1, lon1, lat2, lon2):
    """Distance on the sphere (good enough for choosing a base station)."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    a = (math.sin((p2 - p1) / 2) ** 2
         + math.cos(p1) * math.cos(p2) * math.sin(math.radians(lon2 - lon1) / 2) ** 2)
    return 12742 * math.asin(math.sqrt(a))


def in_sapos_ni(lat, lon):
    """Roughly Lower Saxony + its coast and Wadden (the SAPOS NI VRS area), not the NL."""
    if not (51.3 <= lat <= 54.1 and 6.6 <= lon <= 11.7):
        return False
    return not (lon < 7.21 and lat < 53.33)          # Groningen/Drenthe west of the border


def choose(lat, lon, current=None):
    """Best correction source here: "sapos_ni" or a Kadaster mountpoint (e.g. "DELZ00NLD0").
    current: what is in use now - kept unless the other choice is clearly better."""
    best, best_km, cur_km = None, 1e9, None
    for name, la, lo in NL_STATIONS:
        d = distance_km(lat, lon, la, lo)
        if d < best_km:
            best, best_km = name, d
        if name == current:
            cur_km = d
    sapos = in_sapos_ni(lat, lon)
    # 1. keep SAPOS while in its area and no NL station has come clearly within range
    if current == "sapos_ni" and sapos and best_km > NL_MAX_KM - SWITCH_KM:
        return "sapos_ni"
    # 2. keep the current NL station while it is near enough and not clearly worse
    if cur_km is not None and cur_km <= best_km + SWITCH_KM and (
            cur_km <= NL_MAX_KM + SWITCH_KM or not sapos):
        return current
    # 3. new choice: a near NL station, else SAPOS in its area, else the nearest NL station
    if best_km <= NL_MAX_KM or not sapos:
        return best
    return "sapos_ni"


def client_for(name, **kw):
    """NTRIPClient for choose()'s answer: a profile name or a Kadaster mountpoint."""
    if name in PROFILES:
        return NTRIPClient.from_profile(name, **kw)
    host, port, _, gga_, _ = PROFILES["nl_kadaster"]
    return NTRIPClient(host, port, name, needs_gga=gga_, **kw)


def login():
    """(user, password) from secrets.py, ("", "") if not there."""
    try:
        from secrets import NTRIP_USER, NTRIP_PASSWORD
        return NTRIP_USER or "", NTRIP_PASSWORD or ""
    except ImportError:
        return "", ""


def gga(lat, lon, alt=0.0):
    """Build a GGA sentence (without CRLF) for send_gga(). Prefer the receiver's own GGA."""
    t = time.gmtime()
    la, lo = abs(lat), abs(lon)
    body = "GPGGA,%02d%02d%02d,%02d%07.4f,%s,%03d%07.4f,%s,1,12,1.0,%.1f,M,0.0,M,," % (
        t[3], t[4], t[5],
        int(la), (la - int(la)) * 60, "N" if lat >= 0 else "S",
        int(lo), (lo - int(lo)) * 60, "E" if lon >= 0 else "W",
        alt)
    c = 0
    for ch in body:
        c ^= ord(ch)
    return "$%s*%02X" % (body, c)


class NTRIPClient:
    def __init__(self, host, port, mount, user="", password="", retry_s=10, stall_s=15,
                 needs_gga=False):
        self.host, self.port, self.mount = host, port, mount
        self.needs_gga = needs_gga   # VRS: the caster needs our position (send_gga)
        self.auth = b2a_base64(("%s:%s" % (user, password)).encode()).strip().decode()
        self.retry_ms = retry_s * 1000
        self.stall_ms = stall_s * 1000
        self.sock = None
        self.connected = False
        self.bytes = 0               # RTCM bytes received
        self.failures = 0            # requests in a row that brought no RTCM data (refused, no
                                     # answer); not counted: caster unreachable (WiFi / DNS down)
        self._asked = False          # request sent, no RTCM data received for it yet
        self.status = "not connected"
        self._t_try = None
        self._t_data = time.ticks_ms()
        self._hdr = b""
        self._rx = bytearray(512)    # receive buffer, reused for every read

    @classmethod
    def from_profile(cls, name, **kw):
        host, port, mount, needs_gga, needs_login = PROFILES[name]
        user, password = login() if needs_login else ("", "")
        return cls(host, port, mount, user, password, needs_gga=needs_gga, **kw)

    def _connect(self):
        self.close()
        self._t_try = time.ticks_ms()
        try:
            addr = socket.getaddrinfo(self.host, self.port)[0][-1]
            s = socket.socket()
            s.settimeout(5)
            s.connect(addr)
            s.write(("GET /%s HTTP/1.0\r\nUser-Agent: NTRIP MicroPython/1.0\r\n"
                     "Authorization: Basic %s\r\nNtrip-Version: Ntrip/1.0\r\n\r\n"
                     % (self.mount, self.auth)).encode())
            s.settimeout(0)          # non-blocking from here on
            self.sock, self._hdr = s, b""
            self._asked = True
            self._t_data = time.ticks_ms()
            self.status = "waiting for caster"
        except OSError as e:
            self.status = "connect failed: %s" % e

    def poll(self):
        """RTCM bytes received since the last call (a memoryview, valid until the next call),
        or None. Reconnects by itself."""
        if self.sock is None:
            if self._t_try is None or time.ticks_diff(time.ticks_ms(), self._t_try) > self.retry_ms:
                self._connect()
            return None
        # watchdog: silent connection (network dropped without FIN)
        if time.ticks_diff(time.ticks_ms(), self._t_data) > self.stall_ms:
            self.status = "stalled, reconnecting"
            self._fail()
            return None
        try:
            n = self.sock.readinto(self._rx)
        except OSError:
            return None              # nothing waiting (EAGAIN)
        if n is None:
            return None
        if n == 0:                   # caster closed the connection
            self.status = "closed by caster" if self.connected else "rejected by caster"
            self._fail()
            return None
        data = memoryview(self._rx)[:n]   # fixed buffer: no new 512-byte block per read
        self._t_data = time.ticks_ms()
        if not self.connected:       # first answer: "ICY 200 OK" (v1) or "HTTP/1.x 200 OK"
            self._hdr += bytes(data)
            if len(self._hdr) > 4096:
                self.status = "bad answer from caster"
                self._fail()
                return None
            if b"\r\n" not in self._hdr:
                return None
            first = self._hdr.split(b"\r\n", 1)[0]
            if first.startswith(b"SOURCETABLE"):   # unknown mountpoint -> caster sends the table
                self.status = "mountpoint unknown: %s" % self.mount
                self._fail()
                return None
            if b" 200" not in first:
                self.status = "caster says: %s" % first.decode()
                self._fail()
                return None
            if first.startswith(b"ICY"):           # v1: no headers, data follows directly
                data = self._hdr[len(first) + 2:]
            else:                                  # HTTP/1.x: wait for complete headers
                i = self._hdr.find(b"\r\n\r\n")
                if i < 0:
                    return None
                data = self._hdr[i + 4:]
            self.connected = True
            self.status = "connected"
            self._hdr = b""
            if not data:
                return None
        self.bytes += len(data)
        self._asked = False
        self.failures = 0
        return data

    def send_gga(self, line):
        """Send the rover position to the caster (needed for VRS mountpoints)."""
        if self.sock and self.connected and self.needs_gga:
            try:
                self.sock.write((line + "\r\n").encode())
            except OSError:
                pass

    def _fail(self):
        """Close after a failure; count it if this request never brought any RTCM data."""
        if self._asked:
            self.failures += 1
        self.close()

    def close(self):
        self._asked = False
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None
        self.connected = False
