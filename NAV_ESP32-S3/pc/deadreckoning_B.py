import math
import time
import serial

SERIAL_PORT = "/dev/ttyAMA0"
BAUDRATE = 115200


def nmea_checksum(body: str) -> str:
    """Berekent de 2-cijferige hexadecimale XOR-checksum tussen '$' en '*'."""
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return f"{cs:02X}"


def send_pcode(ser: serial.Serial, body: str) -> None:
    """Stuurt een $PAIR- of $PQTM-commando met geldige checksum naar de LC29H."""
    cmd = f"${body}*{nmea_checksum(body)}\r\n"
    ser.write(cmd.encode("ascii"))


def verify_nmea(sentence: str) -> bool:
    """Controleert of een NMEA-zin begint met '$' en een kloppende checksum heeft."""
    if not sentence.startswith("$") or "*" not in sentence:
        return False
    try:
        body, cs = sentence[1:].strip().split("*", 1)
        return nmea_checksum(body) == cs.upper()[:2]
    except ValueError:
        return False


def dm_to_deg(raw_val: str, direction: str) -> float | None:
    """Zet NMEA ddmm.mmmm of dddmm.mmmm om naar decimale graden."""
    if not raw_val or direction not in ("N", "S", "E", "W"):
        return None
    val = float(raw_val)
    deg = int(val // 100)
    minutes = val - (deg * 100)
    out = deg + minutes / 60.0
    if direction in ("S", "W"):
        out = -out
    return out


def latlon_to_xy_m(lat: float, lon: float, lat0: float, lon0: float) -> tuple[float, float]:
    """Lokale vlakke projectie in meters (x = Oost, y = Noord) rond referentiepunt (lat0, lon0)."""
    r_earth = 6378137.0
    d_lat = math.radians(lat - lat0)
    d_lon = math.radians(lon - lon0)
    lat0_rad = math.radians(lat0)
    x_east = d_lon * r_earth * math.cos(lat0_rad)
    y_north = d_lat * r_earth
    return x_east, y_north


def xy_to_latlon(x_east: float, y_north: float, lat0: float, lon0: float) -> tuple[float, float]:
    """Zet lokale (x_east, y_north) in meters terug om naar (lat, lon)."""
    r_earth = 6378137.0
    lat0_rad = math.radians(lat0)
    lat = lat0 + math.degrees(y_north / r_earth)
    lon = lon0 + math.degrees(x_east / (r_earth * math.cos(lat0_rad)))
    return lat, lon


class NavEKF2D:
    """
    2D Extended Kalman Filter voor positie (x, y) en snelheid (vx, vy) in meters [Oost, Noord].
    Gebruikt kompas-koers + log-snelheid als bewegingsmodel (en bij jamming als gegist bestek).
    """

    def __init__(self) -> None:
        self.initialized = False
        # Toestandsvector: [x_east, y_north, vx_east, vy_north]
        self.x = [0.0, 0.0, 0.0, 0.0]
        # 4x4 covariantiematrix P (als geneste lijsten zonder externe afhankelijkheden)
        self.P = [
            [25.0, 0.0, 0.0, 0.0],
            [0.0, 25.0, 0.0, 0.0],
            [0.0, 0.0, 4.0, 0.0],
            [0.0, 0.0, 0.0, 4.0],
        ]
        # Schattingsfactor voor snelheids-/stroomoffset (schaalfactor rond 1.0)
        self.speed_scale = 1.0
        self.last_heading_deg: float | None = None
        self.last_speed_mps: float = 0.0

    def init_position(self, x_east: float, y_north: float, vx: float = 0.0, vy: float = 0.0) -> None:
        self.x = [x_east, y_north, vx, vy]
        self.P = [
            [4.0, 0.0, 0.0, 0.0],
            [0.0, 4.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]
        self.initialized = True

    def predict(self, dt: float, heading_deg: float | None, speed_mps: float | None, jamming_active: bool) -> None:
        """Tijdstap-voorspelling (draait continu, ook tijdens GPS-jamming / gegist bestek)."""
        if not self.initialized or dt <= 0.0:
            return

        if heading_deg is not None:
            self.last_heading_deg = heading_deg
        if speed_mps is not None:
            self.last_speed_mps = max(0.0, speed_mps)

        if self.last_heading_deg is not None:
            psi = math.radians(self.last_heading_deg)
            eff_speed = self.last_speed_mps * self.speed_scale
            vx = eff_speed * math.sin(psi)  # Oost-component
            vy = eff_speed * math.cos(psi)  # Noord-component
            self.x[2] = vx
            self.x[3] = vy

        # Positie vooruit rekenen: x_k = x_{k-1} + v * dt
        self.x[0] += self.x[2] * dt
        self.x[1] += self.x[3] * dt

        # Procesruis Q: iets hoger bij jamming om onzekerheid in gegist bestek te weerspiegelen
        q_pos = (0.45 if jamming_active else 0.10) * dt
        q_vel = (0.25 if jamming_active else 0.05) * dt
        self.P[0][0] += q_pos
        self.P[1][1] += q_pos
        self.P[2][2] += q_vel
        self.P[3][3] += q_vel

    def update_gnss(self, meas_x: float, meas_y: float, meas_vx: float | None, meas_vy: float | None, r_pos: float) -> None:
        """Meetupdate met een gevalideerde GNSS-positie (en optioneel snelheid)."""
        if not self.initialized:
            self.init_position(meas_x, meas_y, meas_vx or 0.0, meas_vy or 0.0)
            return

        # Kalibratie van snelheids-/stroomfactor wanneer vaartuig beweegt
        if meas_vx is not None and meas_vy is not None:
            gnss_speed = math.hypot(meas_vx, meas_vy)
            if gnss_speed > 0.5 and self.last_speed_mps > 0.3:
                measured_scale = gnss_speed / self.last_speed_mps
                measured_scale = max(0.5, min(1.5, measured_scale))
                self.speed_scale = 0.90 * self.speed_scale + 0.10 * measured_scale
            self.x[2] = meas_vx
            self.x[3] = meas_vy

        # 1D-stapsgewijze Kalman-update voor x en y (met innovatie-gate op 3.5 sigma)
        for idx, z in ((0, meas_x), (1, meas_y)):
            innov = z - self.x[idx]
            s = self.P[idx][idx] + r_pos
            if s <= 0.0:
                continue
            # Outlier / spoofing gate: sprong groter dan 3.5*sqrt(S) negeren
            if abs(innov) > 3.5 * math.sqrt(s):
                continue
            k = self.P[idx][idx] / s
            self.x[idx] += k * innov
            self.P[idx][idx] *= (1.0 - k)


def get_precision9_and_log_data(fallback_heading: float | None, fallback_speed: float | None) -> tuple[float | None, float | None]:
    """
    Haal hier live koers (graden, 0-360) op uit je B&G Precision-9 (bijv. PGN 127250 via Signal K/SocketCAN)
    en snelheid (m/s) uit je scheepslog (bijv. PGN 128259).
    Zolang nog niet gekoppeld, wordt teruggevallen op de laatst bekende GNSS-koers/snelheid.
    """
    return fallback_heading, fallback_speed


def main() -> None:
    ekf = NavEKF2D()
    origin: tuple[float, float] | None = None

    jamming_state = 0  # 0 = onbekend, 1 = schoon, 2 = waarschuwing, 3 = jamming
    last_epe_m = 5.0
    gnss_cog_deg: float | None = None
    gnss_sog_mps: float | None = None

    last_loop = time.monotonic()
    last_print = 0.0

    with serial.Serial(SERIAL_PORT, BAUDRATE, timeout=0.2) as ser:
        # Activeer jamming-detectie ($PAIRSPF) en geschatte positiefout ($PQTMEPE)
        send_pcode(ser, "PAIR391,1")
        time.sleep(0.05)
        send_pcode(ser, "PQTMCFGMSGRATE,W,PQTMEPE,1,2")

        while True:
            now = time.monotonic()
            dt = now - last_loop
            last_loop = now

            raw_line = ser.readline().decode("ascii", errors="ignore").strip()
            if verify_nmea(raw_line):
                clean = raw_line[1:].split("*", 1)[0]
                parts = clean.split(",")
                msg_type = parts[0]

                # 1. Jamming-status van de LC29H ($PAIRSPF,<status>)
                if msg_type == "PAIRSPF" and len(parts) >= 2 and parts[1].isdigit():
                    jamming_state = int(parts[1])

                # 2. Geschatte positiefout ($PQTMEPE,...)
                elif msg_type == "PQTMEPE" and len(parts) >= 4:
                    try:
                        # Veelvoorkomend veld voor 2D/3D EPE in meters
                        epe_val = float(parts[3] or parts[2])
                        if epe_val > 0:
                            last_epe_m = epe_val
                    except (ValueError, IndexError):
                        pass

                # 3. Koers en snelheid over de grond ($GNRMC / $GPRMC)
                elif msg_type.endswith("RMC") and len(parts) >= 9:
                    status = parts[2]
                    if status == "A":
                        try:
                            if parts[7]:
                                gnss_sog_mps = float(parts[7]) * 0.514444  # knopen -> m/s
                            if parts[8]:
                                gnss_cog_deg = float(parts[8]) % 360.0
                        except ValueError:
                            pass

                # 4. Positie en fix-kwaliteit ($GNGGA / $GPGGA)
                elif msg_type.endswith("GGA") and len(parts) >= 7:
                    fix_q = int(parts[6]) if parts[6].isdigit() else 0
                    lat = dm_to_deg(parts[2], parts[3])
                    lon = dm_to_deg(parts[4], parts[5])

                    jamming_active = (jamming_state == 3) or (fix_q == 0)

                    if lat is not None and lon is not None and not jamming_active and fix_q > 0:
                        if origin is None:
                            origin = (lat, lon)
                        mx, my = latlon_to_xy_m(lat, lon, origin[0], origin[1])

                        mvx = mvy = None
                        if gnss_cog_deg is not None and gnss_sog_mps is not None:
                            psi = math.radians(gnss_cog_deg)
                            mvx = gnss_sog_mps * math.sin(psi)
                            mvy = gnss_sog_mps * math.cos(psi)

                        # Lagere meetruis (R) bij RTK (fix_q 4 of 5) dan bij standalone (fix_q 1)
                        r_pos = 0.05 if fix_q in (4, 5) else max(1.0, last_epe_m ** 2)
                        ekf.update_gnss(mx, my, mvx, mvy, r_pos=r_pos)

            jamming_active = jamming_state == 3
            hdg, spd = get_precision9_and_log_data(gnss_cog_deg, gnss_sog_mps)
            ekf.predict(dt=dt, heading_deg=hdg, speed_mps=spd, jamming_active=jamming_active)

            if ekf.initialized and origin is not None and (now - last_print) >= 1.0:
                last_print = now
                est_lat, est_lon = xy_to_latlon(ekf.x[0], ekf.x[1], origin[0], origin[1])
                mode = "GEGIST BESTEK (JAMMING!)" if jamming_active else "GNSS + EKF"
                print(
                    f"[{mode}] Lat: {est_lat:.7f}, Lon: {est_lon:.7f} | "
                    f"Hdg: {ekf.last_heading_deg} | Spd: {ekf.last_speed_mps:.2f} m/s | "
                    f"Scale: {ekf.speed_scale:.3f} | SPF: {jamming_state}"
                )


if __name__ == "__main__":
    main()
