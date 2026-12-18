# bno085_app.py - IMU orientation app for the BNO085: the chip does the sensor fusion,
# the ESP8266 only reads the quaternion, prints it and POSTs it via HTTP.
# Started by main.py after WiFi is up (auto-detected at I2C 0x4A/0x4B).
# Sends the same JSON as imu_app.py -> use the IMU receiver + 3D view:
#   python3 IMU_ESP8266/pc/imu_receiver.py     then open http://localhost:8000/
import time
import math
import machine
from machine import Pin, SoftI2C
import bno085

USE_COMPASS = True      # True = 9 axes (absolute heading), False = 6 axes (no compass, yaw drifts)
REPORT_EVERY_MS = 10    # how often the chip delivers an orientation (10 ms = 100 Hz)
YAW_OFFSET_DEG = -90    # chip frame East-North-Up -> viewer frame North-West-Up (X north = heading 0)
SAVE_CAL = True         # store the calibration in the chip once it reaches "high" accuracy
PRINT_EVERY_MS = 250
SEND_URL = "http://192.168.20.58:8000/imu"  # where to POST the orientation (None = off)
SEND_EVERY_MS = 100                          # 10 messages per second

# --- NMEA 0183 output: $HCHDG (magnetic heading) + $HCXDR (PITCH, ROLL, YAW) ---
# Mount the sensor with X towards the bow and Z up.
NMEA_UDP = ("192.168.20.58", 10110)  # (host, port) for OpenCPN/plotter via WiFi, None = off
                                     # ("192.168.20.255", 10110) = broadcast to the whole network
NMEA_UART_BAUD = None    # e.g. 38400 or 4800: also send on D4 (GPIO2, TX only, 3.3 V), None = off
NMEA_EVERY_MS = 100      # 10 Hz (at 4800 baud use >= 250 ms: the line is too slow for 10 Hz)
MAG_VARIATION_DEG = None # local magnetic variation, east positive (e.g. 2.5) -> put in HDG
PITCH_SIGN = 1           # NMEA: pitch positive = bow up (-1 to reverse)
ROLL_SIGN = 1            # NMEA: roll positive = heel to starboard (starboard side down, -1 to reverse)

# --- Signal K output (UDP delta JSON): navigation.headingMagnetic + navigation.attitude ---
# Signal K server: Data Connections -> Data Type "Signal K", type "UDP", port 4123.
# Uses the same signs as NMEA (Signal K: roll + = starboard down, pitch + = bow up,
# yaw + = turning to starboard); true heading comes from Signal K (variation from N2K).
SIGNALK_UDP = ("192.168.0.100", 4123)  # (host, port), None = off
SIGNALK_EVERY_MS = 100
SIGNALK_SOURCE = "esp8266.bno085"

import sys
if sys.platform == "esp32":                  # Waveshare ESP32-S3-Zero-M: SCL GPIO9, SDA GPIO8
    i2c = SoftI2C(scl=Pin(9), sda=Pin(8), freq=400000, timeout=100000)
else:
    machine.freq(160000000)
    i2c = SoftI2C(scl=Pin(5), sda=Pin(4), freq=400000, timeout=100000)  # D1 = SCL, D2 = SDA
try:                                         # (long timeout: the BNO085 stretches the clock)
    imu = bno085.BNO085(i2c)
except OSError as e:
    print("BNO085:", e, "- check wiring (SDA = D2, SCL = D1, VIN = 3V3)")
    raise
print("Found BNO085 at 0x%02x, firmware %d.%d.%d" % ((imu.addr,) + imu.product[:3]))

report = bno085.ROTATION_VECTOR if USE_COMPASS else bno085.GAME_ROTATION_VECTOR
imu.enable(report, REPORT_EVERY_MS)
print("Report:", "rotation vector (9 axes)" if USE_COMPASS else "game rotation vector (6 axes)",
      "every", REPORT_EVERY_MS, "ms")
if USE_COMPASS:
    print("Calibrate: move the sensor in a figure 8 until accuracy is 'high'.")

sender = None
if SEND_URL:
    import httppost
    sender = httppost.HttpSender(SEND_URL)
    print("Sending to", SEND_URL)

nmea_out = None
if NMEA_UDP or NMEA_UART_BAUD:
    import nmea
    nmea_out = nmea.NMEAOut(udp=NMEA_UDP, uart_baud=NMEA_UART_BAUD)
    print("NMEA out:", "UDP %s:%d" % NMEA_UDP if NMEA_UDP else "",
          "UART D4 %d baud" % NMEA_UART_BAUD if NMEA_UART_BAUD else "")

sk = None
if SIGNALK_UDP:
    import signalk
    sk = signalk.SignalKUDP(SIGNALK_UDP[0], SIGNALK_UDP[1], SIGNALK_SOURCE)
    print("Signal K out: UDP %s:%d" % SIGNALK_UDP)

# world rotation about Z: q_out = q_off * q_chip
_c = math.cos(math.radians(YAW_OFFSET_DEG) / 2)
_s = math.sin(math.radians(YAW_OFFSET_DEG) / 2)
R2D = 180 / math.pi


def orientation():
    w, x, y, z = imu.quat
    w, x, y, z = _c * w - _s * z, _c * x - _s * y, _c * y + _s * x, _c * z + _s * w
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)) * R2D
    pitch = -math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))) * R2D  # positive = bow (X) up
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) * R2D
    return (w, x, y, z), roll, pitch, yaw


cal_saved = not (SAVE_CAL and USE_COMPASS)
count = 0
t_send = t_print = t_nmea = t_sk = time.ticks_ms()

while True:
    n = imu.update()
    count += n
    if not n:
        time.sleep_ms(2)
        continue
    ms = time.ticks_ms()
    if not cal_saved and imu.accuracy == 3:
        imu.save_calibration()
        cal_saved = True
        print("Calibration accuracy high -> saved in the BNO085")
    send = sender and time.ticks_diff(ms, t_send) >= SEND_EVERY_MS
    show = time.ticks_diff(ms, t_print) >= PRINT_EVERY_MS
    nm = nmea_out and time.ticks_diff(ms, t_nmea) >= NMEA_EVERY_MS
    skn = sk and time.ticks_diff(ms, t_sk) >= SIGNALK_EVERY_MS
    if not (send or show or nm or skn):
        continue
    (w, x, y, z), roll, pitch, yaw = orientation()
    heading = (-yaw) % 360
    if skn:
        t_sk = ms
        D2R = math.pi / 180
        att = {"roll": round(ROLL_SIGN * roll * D2R, 4), "pitch": round(PITCH_SIGN * pitch * D2R, 4),
               "yaw": round(-yaw * D2R, 4)}
        vals = [("navigation.attitude", att)]
        if USE_COMPASS:
            vals.append(("navigation.headingMagnetic", round(heading * D2R, 4)))
        sk.send(vals)
    if nm:
        t_nmea = ms
        # YAW = heading as -180..+180, clockwise positive (as a nautical heading)
        xdr = nmea.xdr(("A", PITCH_SIGN * pitch, "D", "PITCH"),
                       ("A", ROLL_SIGN * roll, "D", "ROLL"),
                       ("A", -yaw, "D", "YAW"))
        if USE_COMPASS:
            nmea_out.send(nmea.hdg(heading, variation=MAG_VARIATION_DEG), xdr)
        else:
            nmea_out.send(xdr)       # 6 axes: no absolute heading -> no HDG
    if send:
        t_send = ms
        msg = {"q": [round(w, 4), round(x, 4), round(y, 4), round(z, 4)],
               "roll": round(roll, 2), "pitch": round(pitch, 2), "yaw": round(yaw, 2),
               "accuracy": imu.accuracy, "t": ms}
        if USE_COMPASS:
            msg["heading"] = round(heading, 2)
        sender.post(msg)
    if show:
        rate = count * 1000 // max(1, time.ticks_diff(ms, t_print))
        info = "heading %5.1f" % heading if USE_COMPASS else "yaw %6.1f" % yaw
        acc = bno085.accuracy_text(imu.accuracy)
        if imu.heading_error is not None and USE_COMPASS:
            acc += " (+-%.0f deg)" % imu.heading_error
        net = " | sent %d err %d" % (sender.sent, sender.errors) if sender else ""
        if nmea_out:
            net += " | nmea %d err %d" % (nmea_out.sent, nmea_out.errors)
        if sk:
            net += " | signalk %d err %d" % (sk.sent, sk.errors)
        print("roll %6.1f  pitch %6.1f  %s | q %6.3f %6.3f %6.3f %6.3f | %s | %d Hz%s"
              % (roll, pitch, info, w, x, y, z, acc, rate, net))
        count = 0
        t_print = ms
