"""Gegist bestek (dead reckoning) voor Signal K: positie uit GNSS + koers + log + geleerde stroom.

Leest het schip via de REST-API van Signal K en stuurt de geschatte positie als delta via UDP terug.
Valt GNSS weg, wordt hij gestoord (jamming) of springt de positie onrealistisch, dan rekent het filter
door op koers, log en stroom. Zonder log: op koers en de laatste betrouwbare GNSS-snelheid.

    python3 deadreckoning_A.py [poort]     LC29H aan deze seriele poort (standaard /dev/ttyUSB0)
    python3 deadreckoning_A.py signalk     GNSS uit Signal K (dan zonder jammingstatus)
"""
import http.client
import json
import math
import socket
import statistics
import sys
import threading
import time
import urllib.request
from collections import deque

SIGNALK_BASE_URL = "http://localhost:3000/signalk/v1/api/vessels/self"
SIGNALK_UDP_HOST = "127.0.0.1"
SIGNALK_UDP_PORT = 4123  # Zet in Signal K een UDP input open op deze poort (type: Signal K delta)
OWN_SOURCE = "rpi5-ekf-nav"  # $source van onze eigen positie; die lezen we nooit terug als GNSS
GNSS_SOURCE = None  # vaste $source van de GNSS, of None = de nieuwste bron die niet van onszelf is

GNSS_PORT: str | None = "/dev/ttyUSB0"  # LC29H; None = GNSS uit Signal K
GNSS_BAUD = 115200

# Jamming ($PAIRSPF = L1, $PAIRSPF5 = L5): 0 onbekend, 1 ok, 2 waarschuwing, 3 kritiek
JAM_CONFIRM = 3  # zoveel gelijke meldingen (1 per seconde) voordat de status omslaat
JAM_STATUS_TIMEOUT_S = 5.0
JAM_NOISE_FACTOR = 25.0  # bij lichte storing telt GNSS zoveel minder mee (variantie)
JAM_TEXT = ("onbekend", "ok", "WAARSCHUWING", "KRITIEK")

POLL_HZ = 10.0
MAX_GNSS_JUMP_M = 35.0  # Drempel voor plotselinge positie-/spoofingsprong in meters
GNSS_TIMEOUT_S = 2.5  # zo lang geen nieuwe geaccepteerde fix -> gegist bestek
SENSOR_TIMEOUT_S = 3.0  # koers, log en wind ouder dan dit worden niet gebruikt
FROZEN_GNSS_S = 5.0  # exact dezelfde positie zo lang terwijl het log loopt = vastgelopen GNSS
LOG_MOVING_MPS = 0.25

# Na een afgewezen sprong: GNSS pas weer vertrouwen als het spoor zo lang met koers/log/stroom klopt
# en de afstand past bij de drift die sinds de laatste goede fix mogelijk is.
REACQUIRE_S = 30.0
DRIFT_MPS = 0.5  # aangenomen maximale fout van het gegist bestek
DRIFT_SOG_MPS = 1.5  # idem zonder log, met de laatste GNSS-snelheid
DRIFT_NO_WATER_MPS = 10.0  # idem zonder enige snelheid of koers
MIN_SOG_MPS = 0.2  # langzamer = stilliggen (ruis van de GNSS)


def fetch_json(url: str, timeout: float = 0.4) -> dict | None:
    try:
        with urllib.request.urlopen(url, timeout=timeout) as resp:
            data = json.loads(resp.read().decode("utf-8"))
    except (OSError, http.client.HTTPException, ValueError):  # o.a. herstart van Signal K
        return None
    return data if isinstance(data, dict) else None


def get_nested(d: dict, path: list[str], default=None):
    cur = d
    for key in path:
        if not isinstance(cur, dict) or key not in cur:
            return default
        cur = cur[key]
    return cur


def is_number(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


class Freshness:
    """Bewaakt of een waarde nog ververst wordt: Signal K bewaart de laatste waarde voor altijd.

    Kijkt of de timestamp verandert in plaats van naar de kloktijd, zodat een verkeerd staande klok
    geen kwaad kan. De eerst geziene waarde telt nog niet als vers: die kan al uren oud zijn.
    """

    def __init__(self) -> None:
        self.stamp = None
        self.changed_at: float | None = None

    def update(self, stamp, now: float) -> bool:
        """True als dit een nieuwe meting is."""
        if stamp is None or stamp == self.stamp:
            return False
        first = self.stamp is None
        self.stamp = stamp
        if first:
            return False
        self.changed_at = now
        return True

    def is_fresh(self, now: float, max_age: float) -> bool:
        return self.changed_at is not None and now - self.changed_at <= max_age


class SensorReader:
    """Leest getallen uit het Signal K-model; None als de waarde ontbreekt of verouderd is."""

    def __init__(self) -> None:
        self._fresh: dict[str, Freshness] = {}

    def read(self, vessel: dict | None, path: str, now: float) -> float | None:
        node = get_nested(vessel or {}, path.split("."))
        f = self._fresh.setdefault(path, Freshness())
        if not isinstance(node, dict):
            return None
        f.update(node.get("timestamp"), now)
        value = node.get("value")
        return float(value) if is_number(value) and f.is_fresh(now, SENSOR_TIMEOUT_S) else None


def pick_gnss(node, own_sent) -> tuple[float, float, str] | None:
    """(lat, lon, timestamp) van de GNSS uit navigation.position, zonder onze eigen schatting."""
    if not isinstance(node, dict):
        return None
    candidates = [(node.get("$source"), node)]
    values = node.get("values")  # aanwezig zodra meerdere bronnen dit pad vullen
    if isinstance(values, dict):
        candidates += list(values.items())
    usable = []
    for source, n in candidates:
        value = n.get("value") if isinstance(n, dict) else None
        if not isinstance(value, dict):
            continue
        lat, lon, stamp = value.get("latitude"), value.get("longitude"), n.get("timestamp")
        if not (is_number(lat) and is_number(lon) and stamp):
            continue
        # De server kan de bronnaam vervangen: herken onze positie ook aan de waarde zelf
        if OWN_SOURCE in str(source) or (lat, lon) in own_sent:
            continue
        if GNSS_SOURCE is not None and source != GNSS_SOURCE:
            continue
        usable.append((float(lat), float(lon), str(stamp)))
    return max(usable, key=lambda u: u[2]) if usable else None


def latlon_to_xy_m(lat: float, lon: float, lat0: float, lon0: float) -> tuple[float, float]:
    r_earth = 6378137.0
    x_east = math.radians(lon - lon0) * r_earth * math.cos(math.radians(lat0))
    y_north = math.radians(lat - lat0) * r_earth
    return x_east, y_north


def xy_to_latlon(x_east: float, y_north: float, lat0: float, lon0: float) -> tuple[float, float]:
    r_earth = 6378137.0
    lat = lat0 + math.degrees(y_north / r_earth)
    lon = lon0 + math.degrees(x_east / (r_earth * math.cos(math.radians(lat0))))
    return lat, lon


class LC29HReader:
    """Leest positie, snelheid en jammingstatus van de LC29H in een eigen thread; herverbindt zelf."""

    def __init__(self, port: str, baud: int) -> None:
        self.port, self.baud = port, baud
        self.lock = threading.Lock()
        self.fix: tuple[float, float, str, int] | None = None  # lat, lon, utc, kwaliteit
        self.sog: float | None = None  # m/s, None zonder geldige RMC
        self.error: str | None = "nog geen data"
        self._jam = [[0, 0, 0, 0.0], [0, 0, 0, 0.0]]  # L1, L5: bevestigd, laatste, aantal, tijd

    def start(self) -> None:
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self) -> None:
        import serial  # pyserial; alleen nodig met een LC29H aan een seriele poort

        while True:
            try:
                with serial.Serial(self.port, self.baud, timeout=1.0, exclusive=True) as ser:
                    opened, asked = time.monotonic(), False
                    while True:
                        line = ser.readline()
                        self.handle(line.decode("ascii", errors="replace").strip(), time.monotonic())
                        if not line:
                            self.error = "geen data van de LC29H"
                        # Jammingdetectie alleen aanzetten als de module er niet zelf al mee komt
                        if not asked and time.monotonic() - opened > 3.0:
                            asked = True
                            if not self._jam[0][3]:
                                ser.write(b"$PAIR391,1*%02X\r\n" % self.checksum("PAIR391,1"))
            except (OSError, serial.SerialException) as e:
                self.error = f"LC29H: {e}"
            time.sleep(2.0)

    @staticmethod
    def checksum(body: str) -> int:
        cs = 0
        for ch in body:
            cs ^= ord(ch)
        return cs

    def handle(self, line: str, now: float) -> None:
        """Verwerkt een NMEA-zin; alles zonder kloppende checksum wordt genegeerd."""
        body, star, cs = line[1:].partition("*")
        if not line.startswith("$") or not star or cs.upper() != "%02X" % self.checksum(body):
            return
        f = body.split(",")
        try:
            with self.lock:
                self.error = None
                if f[0].endswith("GGA"):
                    quality = int(f[6] or 0)
                    # 6..8 = gegist bestek van de module zelf, handinvoer of simulator: geen GNSS
                    if 1 <= quality <= 5 and f[2] and f[4]:
                        lat, lon = self._deg(f[2], f[3]), self._deg(f[4], f[5])
                        self.fix = (lat, lon, f[1], quality)
                elif f[0].endswith("RMC"):
                    self.sog = float(f[7]) * 0.514444 if f[2] == "A" and f[7] else None
                elif f[0] in ("PAIRSPF", "PAIRSPF5"):
                    self._jam_report(self._jam[f[0] == "PAIRSPF5"], int(f[1]), now)
        except (ValueError, IndexError):
            pass

    @staticmethod
    def _deg(value: str, hemi: str) -> float:
        v = float(value)
        deg = int(v / 100)
        out = deg + (v - deg * 100) / 60.0
        return -out if hemi in ("S", "W") else out

    @staticmethod
    def _jam_report(band: list, level: int, now: float) -> None:
        if not 0 <= level <= 3:
            return
        band[2] = band[2] + 1 if level == band[1] else 1
        band[1], band[3] = level, now
        if band[2] >= JAM_CONFIRM or (band[0] == 0 and level <= 1):
            band[0] = level

    def jamming(self, now: float) -> tuple[int, int, bool]:
        """(L1, L5) bevestigd, en of de laatste L1-melding kritiek is (nog niet bevestigd)."""
        with self.lock:
            l1, l5 = (b[0] if b[3] and now - b[3] <= JAM_STATUS_TIMEOUT_S else 0 for b in self._jam)
            return l1, l5, self._jam[0][1] == 3


class BoatNavEKF:
    """
    Kalman-filter voor een schip met:
    - koers (heading) en scheepslog (speedThroughWater) als voorspelling
    - Wind (leeway-correctie bij zijwind)
    - Stromingsschatting (stroom_east, stroom_north) geleerd tijdens geldige GNSS

    Oost en noord hebben dezelfde ruis en zijn onafhankelijk: een gedeelde 2x2-covariantie
    (positie, stroom) is genoeg. De kruisterm p_pc leert de stroom uit het positieverschil.
    """

    def __init__(self) -> None:
        self.initialized = False
        # Toestand: [x_east, y_north, current_east, current_north]
        self.x = [0.0, 0.0, 0.0, 0.0]
        self.p_pp, self.p_pc, self.p_cc = 25.0, 0.0, 1.5
        # Verlijering in rad per m/s zijwind; af te stemmen op je romp
        self.leeway_gain = 0.015
        self.water = (0.0, 0.0)  # laatst bekende snelheid door het water (oost, noord)
        self.water_known = False  # koers + log: alleen dan is de stroom te leren
        self.speed_known = False  # koers + log of laatste GNSS-snelheid
        # Bewaking van afgewezen GNSS
        self.rejecting = False
        self.drift_m = 0.0  # mogelijke drift sinds de laatste geaccepteerde fix
        self._track: tuple[float, float] | None = None  # verschil GNSS - bestek bij start van de proef
        self._track_s = 0.0
        self._track_tol = 0.0

    def init_state(self, x_east: float, y_north: float, cur_e: float = 0.0, cur_n: float = 0.0) -> None:
        self.x = [x_east, y_north, cur_e, cur_n]
        self.p_pp, self.p_pc, self.p_cc = 4.0, 0.0, 0.8
        self.initialized = True

    def water_velocity_en(
        self,
        heading_rad: float,
        stw_mps: float,
        wind_speed_mps: float | None,
        wind_angle_rad: float | None,
    ) -> tuple[float, float]:
        # Windhoek + = wind over stuurboord: het schip verlijert naar bakboord (koers kleiner)
        eff_heading = heading_rad
        if wind_speed_mps is not None and wind_angle_rad is not None:
            eff_heading -= self.leeway_gain * wind_speed_mps * math.sin(wind_angle_rad)
        return stw_mps * math.sin(eff_heading), stw_mps * math.cos(eff_heading)

    def predict(
        self,
        dt: float,
        heading_rad: float | None,
        stw_mps: float | None,
        wind_speed_mps: float | None,
        wind_angle_rad: float | None,
        dead_reckoning_only: bool,
        sog_mps: float | None = None,
    ) -> None:
        """sog_mps: laatste betrouwbare GNSS-snelheid, gebruikt als er geen log is."""
        self.water_known = heading_rad is not None and stw_mps is not None
        self.speed_known = self.water_known or (heading_rad is not None and sog_mps is not None)
        if self.water_known:
            self.water = self.water_velocity_en(heading_rad, stw_mps, wind_speed_mps, wind_angle_rad)
        elif self.speed_known:
            # SOG bevat de stroom al: geleerde stroom hier niet nog eens optellen
            self.water = (
                sog_mps * math.sin(heading_rad) - self.x[2],
                sog_mps * math.cos(heading_rad) - self.x[3],
            )
        # anders: doorgaan met de laatst bekende snelheid, met veel meer onzekerheid
        if not self.initialized or dt <= 0.0:
            return

        # Totale snelheid over de grond = snelheid door het water + geschatte stroming
        self.x[0] += (self.water[0] + self.x[2]) * dt
        self.x[1] += (self.water[1] + self.x[3]) * dt

        if self.water_known:
            q_pos = 0.60 if dead_reckoning_only else 0.12
        else:
            q_pos = 1.0 if self.speed_known else 4.0
        self.p_pp += (2.0 * self.p_pc + self.p_cc * dt) * dt + q_pos * dt
        self.p_pc += self.p_cc * dt
        self.p_cc += 2e-4 * dt  # de stroom verandert langzaam

        rate = DRIFT_MPS if self.water_known else DRIFT_SOG_MPS if self.speed_known else DRIFT_NO_WATER_MPS
        self.drift_m += rate * dt
        self._track_s += dt
        self._track_tol += rate * dt

    def distrust_gnss(self) -> None:
        """Na jamming: GNSS pas weer aannemen binnen de vaste drempel of na een geslaagde proef."""
        if self.initialized:
            self.rejecting = True
            self._track = None

    def _trusted_again(self, dx: float, dy: float, dist: float) -> bool:
        """Na een afwijzing: volgt GNSS lang genoeg dezelfde beweging als het gegist bestek?"""
        if self._track is None or math.hypot(dx - self._track[0], dy - self._track[1]) > 5.0 + self._track_tol:
            self._track, self._track_s, self._track_tol = (dx, dy), 0.0, 0.0  # proef (opnieuw) starten
            return False
        return self._track_s >= REACQUIRE_S and dist <= MAX_GNSS_JUMP_M + self.drift_m

    def update_gnss(self, meas_x: float, meas_y: float, r_pos: float = 4.0) -> bool:
        """
        Verwerkt een nieuwe GNSS-fix (na predict). Retourneert False bij een onrealistische
        sprong/spoofing.
        """
        if not self.initialized:
            self.init_state(meas_x, meas_y)
            self.drift_m = 0.0
            return True

        dx = meas_x - self.x[0]
        dy = meas_y - self.x[1]
        dist = math.hypot(dx, dy)

        # Na een afwijzing groeit de gewone drempel niet mee: anders wint spoofing door te wachten
        gate = MAX_GNSS_JUMP_M
        if not self.rejecting:
            gate = max(gate, 4.0 * math.sqrt(self.p_pp + r_pos))
        if dist > gate:
            self.rejecting = True
            if not self._trusted_again(dx, dy, dist):
                return False
            # GNSS hervat: positie overnemen, stroom opnieuw laten inregelen
            self.x[0], self.x[1] = meas_x, meas_y
            self.p_pp, self.p_pc, self.p_cc = r_pos, 0.0, max(self.p_cc, 0.25)
        else:
            s = self.p_pp + r_pos
            k_pos = self.p_pp / s
            # Zonder koers/log zegt het positieverschil niets over de stroom
            k_cur = self.p_pc / s if self.water_known else 0.0
            self.x[0] += k_pos * dx
            self.x[1] += k_pos * dy
            self.x[2] += k_cur * dx
            self.x[3] += k_cur * dy
            if self.water_known:
                self.p_cc -= k_cur * self.p_pc
                self.p_pc *= 1.0 - k_pos
            else:
                self.p_pc = 0.0
            self.p_pp *= 1.0 - k_pos

        self.rejecting = False
        self.drift_m = 0.0
        self._track = None
        return True


def send_signalk_position(sock: socket.socket, lat: float, lon: float, mode_label: str) -> None:
    delta = {
        "updates": [
            {
                "$source": OWN_SOURCE,
                "values": [
                    {
                        "path": "navigation.position",
                        "value": {"latitude": lat, "longitude": lon},
                    },
                    {
                        "path": "navigation.gnss.drMode",
                        "value": mode_label,
                    },
                ],
            }
        ]
    }
    payload = (json.dumps(delta) + "\n").encode("utf-8")
    sock.sendto(payload, (SIGNALK_UDP_HOST, SIGNALK_UDP_PORT))


def send_jam_notification(sock: socket.socket, level: int, l1: int, l5: int) -> None:
    """Signal K-melding; level 0/1 = normaal, 2 = waarschuwing, 3 = alarm."""
    value = {
        "state": "alarm" if level >= 3 else "warn" if level == 2 else "normal",
        "method": ["visual", "sound"] if level >= 2 else [],
        "message": f"GNSS-storing: L1 {JAM_TEXT[l1]}, L5 {JAM_TEXT[l5]}" if level >= 2 else "GNSS: geen storing",
    }
    delta = {"updates": [{"$source": OWN_SOURCE, "values": [
        {"path": "notifications.navigation.gnss.jamming", "value": value}]}]}
    sock.sendto((json.dumps(delta) + "\n").encode("utf-8"), (SIGNALK_UDP_HOST, SIGNALK_UDP_PORT))


def main() -> None:
    ekf = BoatNavEKF()
    sensors = SensorReader()
    gnss_fresh = Freshness()
    origin: tuple[float, float] | None = None
    last_fix_time: float | None = None  # laatste geaccepteerde fix
    still_pos: tuple[float, float] | None = None  # voor het herkennen van een vastgelopen GNSS
    still_since = 0.0
    own_sent: deque[tuple[float, float]] = deque(maxlen=100)  # ~10 s eigen posities
    reader = LC29HReader(GNSS_PORT, GNSS_BAUD) if GNSS_PORT else None
    if reader:
        reader.start()
    good_sog: deque[float] = deque(maxlen=10)  # mediaan: een paar gestoorde waarden tellen niet
    jam_sent, jam_sent_at = None, 0.0

    udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    period = 1.0 / POLL_HZ
    last_tick = time.monotonic()
    last_log = 0.0

    while True:
        vessel = fetch_json(SIGNALK_BASE_URL)
        now = time.monotonic()
        dt = now - last_tick
        last_tick = now
        warnings = []
        if vessel is None:
            warnings.append("geen verbinding met Signal K")

        heading_rad = sensors.read(vessel, "navigation.headingTrue", now)
        heading_mag = sensors.read(vessel, "navigation.headingMagnetic", now)
        if heading_rad is None and heading_mag is not None:
            # variatie verandert nauwelijks: hier telt de leeftijd niet
            variation = get_nested(vessel or {}, ["navigation", "magneticVariation", "value"])
            if not is_number(variation):
                variation = 0.0
                warnings.append("magnetische koers zonder variatie")
            heading_rad = heading_mag + variation
        stw_mps = sensors.read(vessel, "navigation.speedThroughWater", now)
        wind_speed = sensors.read(vessel, "environment.wind.speedApparent", now)
        wind_angle = sensors.read(vessel, "environment.wind.angleApparent", now)
        if heading_rad is None:
            warnings.append("geen koers")
        last_sog = None
        if stw_mps is None:
            if good_sog:
                last_sog = statistics.median(good_sog)
                last_sog = last_sog if last_sog >= MIN_SOG_MPS else 0.0
            warnings.append("geen log" if last_sog is None else f"geen log, SOG {last_sog / 0.514444:.1f} kn")

        # Jamming: L1 kritiek = GNSS niet gebruiken; lichte storing of alleen L5 = minder zwaar wegen
        l1 = l5 = jam_level = 0
        l1_suspect = False
        if reader:
            if reader.error:
                warnings.append(reader.error)
            l1, l5, l1_suspect = reader.jamming(now)
            jam_level = 3 if l1 == 3 else 2 if max(l1, l5) >= 2 else l1
            if jam_level >= 2:
                warnings.append(f"STORING L1 {JAM_TEXT[l1]} L5 {JAM_TEXT[l5]}")
            elif l1 == 0:
                warnings.append("jammingstatus onbekend")
            if jam_level == 3:
                ekf.distrust_gnss()
            if jam_level != jam_sent or (jam_level >= 2 and now - jam_sent_at >= 10.0):
                jam_sent, jam_sent_at = jam_level, now
                send_jam_notification(udp_sock, jam_level, l1, l5)

        def gnss_ok() -> bool:
            return (not ekf.rejecting and last_fix_time is not None
                    and now - last_fix_time <= GNSS_TIMEOUT_S)

        ekf.predict(
            dt=dt,
            heading_rad=heading_rad,
            stw_mps=stw_mps,
            wind_speed_mps=wind_speed,
            wind_angle_rad=wind_angle,
            dead_reckoning_only=not gnss_ok(),
            sog_mps=last_sog,
        )

        # Elke fix precies een keer verwerken (wij pollen sneller dan de GNSS meet)
        quality, sog = 1, None
        if reader:
            with reader.lock:
                fix, sog = reader.fix, reader.sog
            quality = fix[3] if fix else 0
        else:
            fix = pick_gnss(get_nested(vessel or {}, ["navigation", "position"]), own_sent)
            sog = sensors.read(vessel, "navigation.speedOverGround", now)
        # Eerst de versheid bijwerken: ook een genegeerde fix is gezien
        new_fix = fix is not None and gnss_fresh.update(fix[2], now)
        if new_fix and jam_level < 3 and not l1_suspect:
            lat, lon = fix[0], fix[1]
            if (lat, lon) != still_pos:
                still_pos, still_since = (lat, lon), now
            frozen = now - still_since > FROZEN_GNSS_S and (stw_mps or 0.0) > LOG_MOVING_MPS
            if frozen:
                warnings.append("GNSS-positie staat stil terwijl het log loopt")
            else:
                if origin is None:
                    origin = (lat, lon)
                mx, my = latlon_to_xy_m(lat, lon, origin[0], origin[1])
                r_pos = {4: 0.05, 5: 0.5}.get(quality, 3.0)  # RTK fixed / float / gewoon
                if jam_level == 2:
                    r_pos = max(r_pos, 3.0) * JAM_NOISE_FACTOR
                if ekf.update_gnss(mx, my, r_pos=r_pos):
                    last_fix_time = now
                    if sog is not None and jam_level < 2:
                        good_sog.append(sog)
        if ekf.rejecting and jam_level < 3:
            warnings.append("GNSS afgewezen: sprong of spoofing")

        if ekf.initialized and origin is not None:
            est_lat, est_lon = xy_to_latlon(ekf.x[0], ekf.x[1], origin[0], origin[1])
            if gnss_ok():
                mode_str = "GNSS_EKF"
            elif ekf.water_known:
                mode_str = "DEAD_RECKONING"
            elif ekf.speed_known:
                mode_str = "DEAD_RECKONING_NO_LOG"  # koers + laatste GNSS-snelheid
            else:
                mode_str = "DEAD_RECKONING_UNRELIABLE"  # geen koers of snelheid: alleen doorgetrokken
            own_sent.append((est_lat, est_lon))
            send_signalk_position(udp_sock, est_lat, est_lon, mode_str)

        if now - last_log >= 1.0:
            last_log = now
            note = (" | LET OP: " + "; ".join(warnings)) if warnings else ""
            if ekf.initialized and origin is not None:
                cur_kn = math.hypot(ekf.x[2], ekf.x[3]) / 0.514444
                cur_dir_deg = math.degrees(math.atan2(ekf.x[2], ekf.x[3])) % 360.0
                hdg = "  -  " if heading_rad is None else f"{math.degrees(heading_rad) % 360.0:5.1f}°"
                print(
                    f"[{mode_str}] Lat={est_lat:.6f}, Lon={est_lon:.6f} +-{math.sqrt(ekf.p_pp):.0f} m | "
                    f"Hdg={hdg} | Stroom={cur_kn:.2f} kn @{cur_dir_deg:05.1f}°{note}"
                )
            else:
                print(f"Wachten op de eerste GNSS-fix{note}")

        time.sleep(max(0.0, period - (time.monotonic() - now)))


if __name__ == "__main__":
    if len(sys.argv) > 1:
        GNSS_PORT = None if sys.argv[1] == "signalk" else sys.argv[1]
    try:
        main()
    except KeyboardInterrupt:
        pass
