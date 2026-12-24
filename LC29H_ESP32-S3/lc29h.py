# lc29h.py - MicroPython driver for the Quectel LC29H GNSS module (DA = dual-band L1/L5
# RTK rover, 1 Hz). Reads NMEA, verifies checksums, keeps the latest fix, sends
# PAIR/PQTM commands and accepts RTCM3 corrections (from an NTRIP caster) for RTK.
#
# Wiring (3.3 V logic; most LC29H boards take 3.3 V or 5 V on VCC - check yours):
#   ESP8266 (D1 mini / NodeMCU)              Waveshare ESP32-S3-Zero-M (UART2)
#   LC29H TXD -> D7 (GPIO13)                 TXD -> GPIO5
#         RXD -> D4 (GPIO2)                  RXD -> GPIO6
#         VCC/GND as the board needs, plus a dual-band (L1 + L5) active antenna.
#   On the ESP8266 the UART is shared with USB: see uart8266.py.
#
# Usage:
#   g = lc29h.LC29H(rx_uart, tx_uart)
#   while True:
#       for line in g.poll():        # every valid NMEA sentence, e.g. to forward it
#           ...
#       print(g.fix, g.lat, g.lon)   # fix: 0 none, 1 GPS, 2 DGPS, 4 RTK fixed, 5 RTK float
import time

# jamming status from $PAIRSPF (L1) / $PAIRSPF5 (L5) after "PAIR391,1"
JAM_TEXT = ("?", "ok", "WARNING", "CRITICAL")

FIX_TEXT = ("no fix", "GNSS", "DGNSS", "PPS", "RTK fixed", "RTK float", "dead reckoning",
            "manual", "simulation")

LEAP_SECONDS = 18            # GPS time - UTC (unchanged since 2017; check IERS Bulletin C)


def checksum(body):
    c = 0
    for b in body.encode():
        c ^= b
    return c


def _deg(v, hemi):
    """NMEA ddmm.mmmm + N/S/E/W -> signed decimal degrees."""
    if not v:
        return None
    d = int(float(v) / 100)
    x = d + (float(v) - d * 100) / 60
    return -x if hemi in ("S", "W") else x


def _f(v):
    return float(v) if v else None


class LC29H:
    def __init__(self, rx, tx=None):
        self.rx = rx
        self.tx = tx or rx
        self._chunk = bytearray(256)  # fixed buffers: no new allocations per read
        self._line = bytearray(200)   # (a growing bytes buffer fragments the ESP8266 heap)
        self._n = 0
        self.bad = 0                 # sentences with a wrong checksum
        self.fix = 0                 # GGA quality (see FIX_TEXT)
        self.sats = 0
        self.lat = self.lon = self.alt = self.hdop = None
        self.age = None              # age of the RTK corrections in seconds
        self.speed_kn = self.course = None
        self.utc = self.date = None  # "hhmmss.ss", "ddmmyy"
        self.err_lat = self.err_lon = self.err_alt = None   # 1-sigma errors in m (GST)
        self.epe_2d = self.epe_up = None   # estimated position error in m ($PQTMEPE): horizontal, vertical
        self.epe_time = 0            # ticks_ms of the last $PQTMEPE
        self.updated = 0             # ticks_ms of the last GGA
        self.jam = self.jam_l5 = 0   # latest raw report: 0 unknown (detection off), 1 ok, 2 warning, 3 critical
        self.jam_confirm = 3         # a band changes state only after this many equal reports in a row
                                     # (1 report per second -> ~3 s; filters short blips)
        self._jam_st = [[0, 0, 0], [0, 0, 0]]   # per band (L1, L5): [confirmed, candidate, count]
        self.nma = None              # OSNMA ($PQTMNMASTATUS): 1 authenticated, 0 not (yet), None never seen
        self.nma_lat = self.nma_lon = None   # position computed from authenticated Galileo satellites only
        self.nma_time = 0            # ticks_ms of the last $PQTMNMASTATUS
        self.nma_sats = 0            # authenticated satellites in use ($GNASA)
        self.answers = []            # recent $PAIR/$PQTM replies

    # ---- reading ----
    def poll(self, max_reads=4):
        """Read what is waiting; return the list of valid NMEA sentences (without CR LF)."""
        out = []
        line, chunk = self._line, self._chunk
        size = len(line)
        for _ in range(max_reads):
            k = self.rx.readinto(chunk)
            if not k:
                break
            n = self._n
            for i in range(k):
                b = chunk[i]
                if b == 10:                  # LF: end of a sentence
                    if n:
                        self._take(line, n, out)
                    n = 0
                elif b == 36:                # "$" starts a sentence
                    line[0] = 36
                    n = 1
                elif n and n < size and b != 13:
                    line[n] = b
                    n += 1
                elif n >= size:              # too long: garbage (wrong baud rate)
                    n = 0
            self._n = n
        return out

    def _take(self, line, n, out):
        try:
            s = bytes(line[:n]).decode()
        except UnicodeError:
            self.bad += 1
            return
        if self._parse(s):
            out.append(s)

    def _parse(self, line):
        star = line.rfind("*")
        if star < 0:
            self.bad += 1
            return False
        body = line[1:star]
        try:
            if int(line[star + 1:star + 3], 16) != checksum(body):
                self.bad += 1
                return False
        except ValueError:
            self.bad += 1
            return False
        f = body.split(",")
        kind = f[0][2:] if f[0][0] == "G" else f[0]
        try:
            if kind == "GGA" and len(f) >= 14:
                self.utc = f[1] or self.utc
                self.fix = int(f[6] or 0)
                self.sats = int(f[7] or 0)
                self.hdop = _f(f[8])
                if self.fix:
                    self.lat, self.lon = _deg(f[2], f[3]), _deg(f[4], f[5])
                    self.alt = _f(f[9])
                self.age = _f(f[13])
                self.updated = time.ticks_ms()
            elif kind == "RMC" and len(f) >= 10:
                self.utc = f[1] or self.utc
                self.date = f[9] or self.date
                if f[2] == "A":
                    self.speed_kn = _f(f[7])
                    self.course = _f(f[8])
            elif kind == "GST" and len(f) >= 9:
                self.err_lat, self.err_lon, self.err_alt = _f(f[6]), _f(f[7]), _f(f[8])
            elif kind == "PQTMEPE" and len(f) >= 7:
                # $PQTMEPE,<ver>,<north>,<east>,<down>,<2D>,<3D>  (metres)
                self.epe_up, self.epe_2d = _f(f[4]), _f(f[5])
                self.epe_time = time.ticks_ms()
            elif kind == "PAIRSPF":
                self.jam = int(f[1])
                self._jam_update(0, self.jam)
            elif kind == "PAIRSPF5":
                self.jam_l5 = int(f[1])
                self._jam_update(1, self.jam_l5)
            elif kind == "PQTMNMASTATUS" and len(f) >= 9:
                # $PQTMNMASTATUS,<ver>,<date>,<time>,<lat>,<lon>,<alt>,<?>,<OSNMA status>,...
                self.nma = int(f[8] or 0)
                self.nma_lat = _f(f[4].strip())
                self.nma_lon = _f(f[5].strip())
                self.nma_time = time.ticks_ms()
            elif kind == "ASA" and len(f) >= 15:
                # like GSA: mode, fix type, 12 PRN fields (authenticated Galileo satellites in use)
                self.nma_sats = sum(1 for x in f[3:15] if x)
            elif kind.startswith("PAIR") or kind.startswith("PQTM"):
                self.answers = (self.answers + [line])[-5:]
        except (ValueError, IndexError):
            self.bad += 1
            return False
        return True

    # ---- writing ----
    def command(self, body):
        """Send a command, e.g. "PAIR062,3,0" or "PQTMVERNO"; '$' and checksum are added."""
        self.tx.write(("$%s*%02X\r\n" % (body, checksum(body))).encode())

    def ask(self, body, reply, timeout_ms=1500):
        """Send a command and wait for a sentence starting with `reply` (e.g. "$PQTMVERNO").
        Returns that sentence or None. Other sentences go on being parsed meanwhile."""
        self.answers = []
        self.command(body)
        t = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t) < timeout_ms:
            self.poll()
            for a in self.answers:
                if a.startswith(reply):
                    return a
            time.sleep_ms(20)
        return None

    def ask_ok(self, body, timeout_ms=1500):
        """Send a PQTM command and wait for its reply ("$<name>,OK..." or "$<name>,ERROR,<code>").
        Returns (True/False, reply or None); None = no reply within the timeout."""
        a = self.ask(body, "$%s," % body.split(",")[0], timeout_ms)
        return (a is not None and a.split("*")[0].split(",")[1] == "OK"), a

    def osnma_time_sync(self, utc, leap=LEAP_SECONDS, accuracy_s=3):
        """Give the module the OSNMA reference time ($PQTMNMATIMESYNC): `utc` is a UTC time tuple
        (year, month, day, hour, minute, second, ...) from a source independent of GNSS (NTP).
        Needed after every restart of the module; accuracy below 15 s -> fast MAC (~30 s),
        below 165 s -> slow MAC (~5 min). Returns (True/False, reply or None)."""
        return self.ask_ok("PQTMNMATIMESYNC,W,%04d,%02d,%02d,%02d,%02d,%02d,%d,%d"
                           % (tuple(utc[:6]) + (leap, accuracy_s)))

    def rtcm(self, data):
        """Pass RTCM3 correction data (from NTRIP) to the module -> RTK float / fixed."""
        self.tx.write(data)

    # ---- helpers ----
    def fix_text(self):
        return FIX_TEXT[self.fix] if 0 <= self.fix < len(FIX_TEXT) else str(self.fix)

    def enable_jamming_detection(self):
        """Turn on jamming detection -> $PAIRSPF / $PAIRSPF5 status reports. True if accepted."""
        a = self.ask("PAIR391,1", "$PAIR001,391")
        return bool(a) and a.split(",")[2].startswith("0")

    def _jam_update(self, band, level):
        st = self._jam_st[band]
        if level == st[1]:
            st[2] += 1
        else:
            st[1], st[2] = level, 1
        # first "ok" counts at once; any other change needs jam_confirm equal reports in a row
        if st[2] >= self.jam_confirm or (st[0] == 0 and level <= 1):
            st[0] = level

    def jam_bands(self):
        """Confirmed status per band: (L1, L5), each 0 unknown, 1 ok, 2 warning, 3 critical."""
        return self._jam_st[0][0], self._jam_st[1][0]

    def enable_epe(self):
        """Turn on $PQTMEPE (estimated position error, 1 per fix). True if accepted.
        (Message version 2; the LC29H answers ERROR without it.)"""
        a = self.ask("PQTMCFGMSGRATE,W,PQTMEPE,1,2", "$PQTMCFGMSGRATE")
        return bool(a) and ",OK" in a

    def epe(self, max_age_ms=3000):
        """(horizontal, vertical) estimated error in m, or None if no recent $PQTMEPE."""
        if self.epe_2d is None or time.ticks_diff(time.ticks_ms(), self.epe_time) > max_age_ms:
            return None
        return self.epe_2d, self.epe_up

    def jamming(self):
        """Worst confirmed status of both bands: 0 unknown, 1 ok, 2 warning, 3 critical."""
        return max(self.jam_bands())

    def jam_text(self):
        """Both bands, e.g. "L1 ok L5 ok", "L1 ok L5 WARNING", or "?" if detection is off."""
        l1, l5 = self.jam_bands()
        if not (l1 or l5):
            return "?"
        return "L1 %s L5 %s" % (JAM_TEXT[l1], JAM_TEXT[l5])

    def osnma(self, max_age_ms=3000):
        """OSNMA status: 1 authenticated, 0 not authenticated, None = no recent $PQTMNMASTATUS
        (OSNMA off or its output not enabled)."""
        if self.nma is None or time.ticks_diff(time.ticks_ms(), self.nma_time) > max_age_ms:
            return None
        return self.nma

    def gga_age_ms(self):
        return time.ticks_diff(time.ticks_ms(), self.updated) if self.updated else None
