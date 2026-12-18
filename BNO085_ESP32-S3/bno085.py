# bno085.py - minimal MicroPython driver for the CEVA/Hillcrest BNO085 (BNO080/BNO086)
# 9-axis IMU over I2C (SHTP / SH-2 protocol). The chip runs the sensor fusion itself
# and delivers ready-made quaternions - no filter is needed on the ESP8266.
#
# Wiring (ESP8266 / Wemos D1 mini, same bus as the other subprojects):
#   BNO085 VIN/3V3 -> 3V3      GND -> GND
#          SCL     -> D1 (GPIO5)   SDA -> D2 (GPIO4)
#   Waveshare ESP32-S3-Zero-M: SCL -> GPIO9, SDA -> GPIO8
#          (PS0/PS1 low = I2C, default on Adafruit/SparkFun boards)
#          INT, RST: optional, not needed (the driver polls)
# I2C address 0x4A (Adafruit default) or 0x4B (SparkFun default / ADR jumper) - auto-detected.
#
# Usage:
#   from machine import Pin, SoftI2C
#   import bno085
#   imu = bno085.BNO085(SoftI2C(scl=Pin(5), sda=Pin(4), freq=400000))
#   imu.enable(bno085.ROTATION_VECTOR, 10)        # every 10 ms
#   while True:
#       if imu.update():
#           print(imu.quat, imu.accuracy)          # (w, x, y, z), 0..3
#
# Reference frame of the rotation vectors: East-North-Up (Android convention).
import struct
import time

# report ids
ACCELEROMETER = 0x01         # m/s^2, incl. gravity
GYROSCOPE = 0x02             # rad/s, calibrated
MAGNETOMETER = 0x03          # uT, calibrated
LINEAR_ACCELERATION = 0x04   # m/s^2, without gravity
ROTATION_VECTOR = 0x05       # 9 axes: absolute heading (uses the compass)
GRAVITY = 0x06               # m/s^2
GAME_ROTATION_VECTOR = 0x08  # 6 axes: no compass, heading drifts slowly
GEOMAGNETIC_ROTATION_VECTOR = 0x09  # accel + compass only, low power

# length of each input report (needed to walk through a packet)
_LEN = {0x01: 10, 0x02: 10, 0x03: 10, 0x04: 10, 0x05: 14, 0x06: 10, 0x07: 16,
        0x08: 12, 0x09: 14, 0x0F: 16, 0x14: 16, 0x15: 16, 0x28: 14, 0x29: 12,
        0xFA: 5, 0xFB: 5}

# SHTP channels
_CH_EXE = 1
_CH_CONTROL = 2
_CH_REPORTS = 3
_CH_WAKE_REPORTS = 4

_BUF = 128  # largest packet we keep; larger ones (start-up adverts) are skipped
_Q14 = 1 / 16384
_ACCURACY_TEXT = ("unreliable", "low", "medium", "high")


class BNO085:
    def __init__(self, i2c, addr=None, reset_pin=None):
        self.i2c = i2c
        if addr is None:
            found = i2c.scan()
            addr = 0x4A if 0x4A in found else 0x4B if 0x4B in found else None
            if addr is None:
                raise OSError("BNO085 not found at 0x4A/0x4B (I2C devices: %s)"
                              % [hex(a) for a in found])
        self.addr = addr
        self._hdr = bytearray(4)
        self._buf = bytearray(_BUF + 4)
        self._mv = memoryview(self._buf)
        self._seq = bytearray(6)
        self._cmd_seq = 0
        self.quat = (1.0, 0.0, 0.0, 0.0)  # (w, x, y, z), sensor -> world (ENU)
        self.accuracy = 0                  # 0 unreliable .. 3 high (calibration status)
        self.heading_error = None          # estimated heading accuracy in degrees
        self.accel = self.gyro = self.mag = self.lin_accel = self.gravity = None
        self.product = None
        if reset_pin is not None:          # optional hardware reset (RST pin, active low)
            reset_pin.init(reset_pin.OUT, value=0)
            time.sleep_ms(10)
            reset_pin(1)
            time.sleep_ms(300)
        self.soft_reset()

    # ---- low level SHTP ----
    def _write(self, ch, data):
        n = len(data) + 4
        pkt = bytearray(n)
        pkt[0] = n & 0xFF
        pkt[1] = n >> 8
        pkt[2] = ch
        pkt[3] = self._seq[ch]
        pkt[4:] = data
        self._seq[ch] = (self._seq[ch] + 1) & 0xFF
        self.i2c.writeto(self.addr, pkt)

    def _read(self):
        """Read one packet -> (channel, payload memoryview) or None if nothing waiting."""
        try:
            self.i2c.readfrom_into(self.addr, self._hdr)
        except OSError:
            return None
        h = self._hdr
        n = (h[0] | h[1] << 8) & 0x7FFF
        if n <= 4 or n == 0x7FFF:
            return None
        ch = h[2]
        n -= 4
        if n <= _BUF:
            # every read starts with a 4-byte header, followed by the (rest of the) data
            self.i2c.readfrom_into(self.addr, self._mv[:n + 4])
            return ch, self._mv[4:n + 4]
        while n > 0:                       # too large for us: read and drop in chunks
            k = min(n, _BUF)
            self.i2c.readfrom_into(self.addr, self._mv[:k + 4])
            n -= k
        return ch, None

    def _drain(self, ms=200):
        t = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t) < ms:
            if self._read() is None:
                time.sleep_ms(10)

    # ---- device control ----
    def soft_reset(self):
        self._drain(100)                   # whatever is still pending from power-up
        self._write(_CH_EXE, b"\x01")
        time.sleep_ms(300)
        self._drain(300)                   # advertisement, reset-complete, init response
        self._seq = bytearray(6)
        self.product = self.product_id()

    def product_id(self, timeout_ms=1000):
        """Ask for the product id -> (sw_major, sw_minor, sw_patch, part_number)."""
        self._write(_CH_CONTROL, b"\xF9\x00")
        t = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t) < timeout_ms:
            p = self._read()
            if p and p[0] == _CH_CONTROL and p[1] is not None and len(p[1]) >= 16 and p[1][0] == 0xF8:
                d = p[1]
                part, = struct.unpack_from("<I", d, 4)
                patch, = struct.unpack_from("<H", d, 12)
                return d[2], d[3], patch, part
            if p is None:
                time.sleep_ms(5)
        raise OSError("BNO085 at 0x%02x does not answer" % self.addr)

    def enable(self, report, interval_ms):
        """Start a report (e.g. ROTATION_VECTOR) every interval_ms milliseconds."""
        us = int(interval_ms * 1000)
        self._write(_CH_CONTROL, struct.pack("<BBBHIII", 0xFD, report, 0, 0, us, 0, 0))
        time.sleep_ms(20)

    def _command(self, cmd, params=b""):
        data = bytearray(12)
        data[0] = 0xF2
        data[1] = self._cmd_seq
        data[2] = cmd
        data[3:3 + len(params)] = params
        self._cmd_seq = (self._cmd_seq + 1) & 0xFF
        self._write(_CH_CONTROL, data)

    def calibration(self, accel=True, gyro=True, mag=True):
        """Switch the chip's continuous self-calibration per sensor on/off."""
        self._command(0x07, bytes((int(accel), int(gyro), int(mag), 0)))

    def save_calibration(self):
        """Store the current calibration in the chip's flash (used after every start)."""
        self._command(0x06)

    def tare(self, heading_only=True, game=False):
        """Make the current orientation the zero (heading_only: only the yaw axis)."""
        self._command(0x03, bytes((0, 0x04 if heading_only else 0x07, 1 if game else 0)))

    # ---- data ----
    def update(self, max_packets=8):
        """Read all waiting reports; returns the number of reports processed."""
        count = 0
        for _ in range(max_packets):
            p = self._read()
            if p is None:
                break
            ch, d = p
            if d is None or ch not in (_CH_REPORTS, _CH_WAKE_REPORTS):
                continue
            i, n = 0, len(d)
            while i < n:
                rid = d[i]
                ln = _LEN.get(rid)
                if ln is None or i + ln > n:
                    break                  # unknown report: skip rest of the packet
                if rid < 0xF0:
                    self._parse(rid, d, i)
                    count += 1
                i += ln
        return count

    def _parse(self, rid, d, i):
        status = d[i + 2] & 3
        if rid in (0x05, 0x08, 0x09, 0x28, 0x29):
            x, y, z, w = struct.unpack_from("<hhhh", d, i + 4)
            self.quat = (w * _Q14, x * _Q14, y * _Q14, z * _Q14)
            self.accuracy = status
            if rid in (0x05, 0x09, 0x28):
                err, = struct.unpack_from("<h", d, i + 12)
                self.heading_error = err / 4096 * 57.29578  # Q12 radians -> degrees
            return
        v = struct.unpack_from("<hhh", d, i + 4)
        if rid == 0x01:
            self.accel = tuple(a / 256 for a in v)
        elif rid == 0x02:
            self.gyro = tuple(a / 512 for a in v)
        elif rid == 0x03:
            self.mag = tuple(a / 16 for a in v)
            self.mag_accuracy = status
        elif rid == 0x04:
            self.lin_accel = tuple(a / 256 for a in v)
        elif rid == 0x06:
            self.gravity = tuple(a / 256 for a in v)


def accuracy_text(a):
    return _ACCURACY_TEXT[a & 3]
