# wmm.py - magnetic variation (declination) from the World Magnetic Model WMM2025
# (NOAA/NGA, valid 2025.0-2030.0), small enough for the ESP8266.
#
#   import wmm
#   var = wmm.declination(lat, lon, year=2026.9)   # degrees, east +
#
# Accuracy: the model itself is about 0.3-0.5 deg (local anomalies, e.g. near steel or
# volcanic rock, are not in it). Coefficients in wmm2025.bin (made from NOAA's WMM_2025.COF):
# g, h, dg/dt, dh/dt per (n, m), n = 1..12, m = 0..n, in 0.1 nT (/yr), little-endian int32.
import math
import struct
from array import array

EPOCH = 2025.0
N = 12
COEF_FILE = "wmm2025.bin"   # read from flash term by term: keeps 1.4 KB out of the RAM


def declination(lat, lon, year=2026.5, alt_km=0.0):
    """Magnetic variation in degrees (east positive) at a geodetic position."""
    dt = year - EPOCH
    # geodetic (WGS84) -> geocentric spherical
    a, f = 6378.137, 1 / 298.257223563
    e2 = f * (2 - f)
    lat_r = math.radians(lat)
    sl, cl = math.sin(lat_r), math.cos(lat_r)
    rc = a / math.sqrt(1 - e2 * sl * sl)
    p = (rc + alt_km) * cl
    z = (rc * (1 - e2) + alt_km) * sl
    r = math.sqrt(p * p + z * z)
    latc = math.asin(z / r)
    ct, st = math.sin(latc), math.cos(latc)      # cos / sin of the geocentric colatitude
    if st < 1e-9:
        st = 1e-9                                # at the pole the variation is undefined
    lon_r = math.radians(lon)
    ratio = 6371.2 / r
    # Schmidt semi-normalised Legendre functions P(n,m) and dP/dtheta, row by row
    term = bytearray(16)
    cf = open(COEF_FILE, "rb")
    # Legendre rows n-2, n-1, n (values and d/dtheta): six small fixed arrays, rotated
    p2, p1, pc = array("f", [0.0] * (N + 1)), array("f", [0.0] * (N + 1)), array("f", [0.0] * (N + 1))
    d2, d1, dc = array("f", [0.0] * (N + 1)), array("f", [0.0] * (N + 1)), array("f", [0.0] * (N + 1))
    p1[0] = 1.0
    x = y = zc = 0.0
    schmidt0 = 1.0
    rn = ratio * ratio
    for n in range(1, N + 1):
        rn *= ratio                              # (a/r)^(n+2)
        for m in range(n + 1):
            if m == n:
                pc[m] = st * p1[m - 1]
                dc[m] = st * d1[m - 1] + ct * p1[m - 1]
            else:
                kk = ((n - 1) ** 2 - m * m) / ((2 * n - 1) * (2 * n - 3)) if n > 1 else 0.0
                q2 = p2[m] if m <= n - 2 else 0.0
                e2 = d2[m] if m <= n - 2 else 0.0
                pc[m] = ct * p1[m] - kk * q2
                dc[m] = ct * d1[m] - st * p1[m] - kk * e2
        # Gauss -> Schmidt normalisation factors, applied to this degree
        schmidt0 *= (2 * n - 1) / n
        s = schmidt0
        for m in range(n + 1):
            if m:
                s *= math.sqrt((n - m + 1) * (2 if m == 1 else 1) / (n + m))
            cf.readinto(term)
            g, h, gd, hd = struct.unpack("<4i", term)
            g = (g + gd * dt) * 0.1
            h = (h + hd * dt) * 0.1
            cm, sm = math.cos(m * lon_r), math.sin(m * lon_r)
            gc = g * cm + h * sm
            pn, dpn = s * pc[m], s * dc[m]
            x += rn * gc * dpn
            y += rn * m * (g * sm - h * cm) * pn
            zc -= rn * (n + 1) * gc * pn
        p2, p1, pc = p1, pc, p2
        d2, d1, dc = d1, dc, d2
    cf.close()
    y /= st
    # geocentric north -> geodetic north
    psi = latc - lat_r
    xg = x * math.cos(psi) - zc * math.sin(psi)
    return math.degrees(math.atan2(y, xg))


def year(ddmmyy):
    """Decimal year from an NMEA date "ddmmyy" (RMC field 9)."""
    d, mo, y = int(ddmmyy[0:2]), int(ddmmyy[2:4]), 2000 + int(ddmmyy[4:6])
    return y + ((mo - 1) * 30.4 + d) / 365.25
