# main.py - runs after boot.py on every start (ESP8266 and ESP32).
# Connects to WiFi (with timeout) and starts WebREPL if it has been set up.
import sys
import time
import network

ESP32 = sys.platform == "esp32"

try:
    from secrets import WIFI_SSID, WIFI_PASSWORD
except ImportError:
    WIFI_SSID = WIFI_PASSWORD = None
    print("secrets.py missing - upload it with WIFI_SSID / WIFI_PASSWORD")


def best_bssid(wlan, ssid):
    """BSSID of the strongest access point with our SSID (mesh / repeaters: several APs share
    one name and the board does not always pick the best one by itself), or None."""
    try:
        aps = [n for n in wlan.scan() if n[0] == ssid.encode()]
    except OSError:
        return None
    if not aps:
        return None
    best = max(aps, key=lambda n: n[3])
    print("%d AP(s) for %s, using the strongest: %s dBm, channel %d"
          % (len(aps), ssid, best[3], best[2]))
    return best[1]


def connect_wifi(ssid, password, timeout_s=15, attempts=3):
    wlan = network.WLAN(network.WLAN.IF_STA)
    wlan.active(True)
    if wlan.isconnected():
        print("WiFi already connected:", wlan.ipconfig("addr4")[0])
        return wlan
    for attempt in range(1, attempts + 1):
        # 1st/2nd try: the strongest AP; last try: let the WiFi stack choose (any AP)
        bssid = best_bssid(wlan, ssid) if attempt < attempts else None
        print("Connecting to", ssid, "(attempt %d/%d) ..." % (attempt, attempts))
        try:
            wlan.disconnect()
        except OSError:
            pass
        if bssid:
            wlan.connect(ssid, password, bssid=bssid)
        else:
            wlan.connect(ssid, password)
        start = time.ticks_ms()
        while not wlan.isconnected():
            if time.ticks_diff(time.ticks_ms(), start) > timeout_s * 1000:
                print("WiFi attempt %d failed, status:" % attempt, wlan.status())
                break
            time.sleep_ms(200)
        if wlan.isconnected():
            print("WiFi connected:", wlan.ipconfig("addr4")[0])
            return wlan
    # stay active: the app (nav_app) keeps reconnecting in the background
    print("WiFi not connected - continuing offline, the app retries in the background")
    try:
        wlan.connect(ssid, password)
    except OSError:
        pass
    return None


def start_webrepl():
    try:
        import webrepl_cfg  # created by "import webrepl_setup"
    except ImportError:
        print("WebREPL not configured (run: import webrepl_setup)")
        return
    import webrepl
    webrepl.start()


# The ESP8266 remembers the last network and may start its own access point;
# turn the AP off so the board is only reachable via your router.
network.WLAN(network.WLAN.IF_AP).active(False)

if WIFI_SSID:
    if connect_wifi(WIFI_SSID, WIFI_PASSWORD):
        start_webrepl()

# --- application ---
# Module to run after WiFi is up:
#   "auto"        start the app for the sensor found on the I2C bus (pins below)
#   "imu_app"     IMU orientation, ICM-20600 + AK09918  (IMU_ESP8266/)
#   "bno085_app"  IMU orientation, BNO085 (on-chip fusion)  (BNO085_ESP8266/)
#   "weather_app" outdoor weather BME280 + SDS011  (WEATHER_ESP8266/)
#   "lc29h_app"   GNSS / RTK, Quectel LC29H on D7/D4 (no I2C)  (LC29H_ESP8266/)
#   "nav_app"     BNO085 + LC29H together: text + NMEA 0183  (NAV_ESP8266/)
#   "bme280_app"  weather sensor   (BME280_ESP8266/)
#   None          just stay in the REPL
# Subproject files live in their own folders on the PC and are uploaded flat to the board.
APP = "nav_app"

# I2C address -> app, checked in this order (first match wins if several are attached)
if ESP32:
    I2C_SCL, I2C_SDA = 9, 8            # ESP32-S3-Zero-M (S3: no GPIO22, GPIO21 = RGB LED)
    SENSOR_APPS = (
        ((0x4A, 0x4B), "nav_app"),     # BNO085 (+ LC29H on GPIO5/6)
        ((0x76, 0x77), "weather_app"),  # BME280 (+ SDS011 on UART2)
    )
else:
    I2C_SCL, I2C_SDA = 5, 4            # ESP8266: D1 = SCL, D2 = SDA
    SENSOR_APPS = (
        ((0x4A, 0x4B), "bno085_app"),  # BNO085 (-> nav_app if a GNSS streams on D7)
        ((0x68, 0x69), "imu_app"),     # ICM-20600
        ((0x76, 0x77), "bme280_app"),  # BME280 / BMP280 (-> weather_app if an SDS011 answers)
    )


def detect_app():
    from machine import Pin, SoftI2C
    i2c = SoftI2C(scl=Pin(I2C_SCL), sda=Pin(I2C_SDA), timeout=100000)
    for _ in range(5):          # a sensor can be busy right after a reset (e.g. BNO085)
        found = i2c.scan()
        if found:
            break
        time.sleep_ms(200)
    print("I2C devices:", [hex(a) for a in found])
    for addrs, app in SENSOR_APPS:
        if any(a in found for a in addrs):
            if app == "bno085_app":
                try:
                    import uart8266     # BNO085 + GNSS on D7 -> navigation app
                    if uart8266.activity() >= 20:
                        print("GNSS data on D7")
                        return "nav_app"
                except ImportError:
                    pass
            if app == "bme280_app":
                try:
                    import sds011       # SDS011 on D7/D4? then it is the weather station
                    if sds011.esp8266_probe():
                        print("SDS011 answers on D7/D4")
                        return "weather_app"
                except ImportError:
                    pass
            return app
    if not ESP32:
        try:
            import uart8266             # nothing on I2C: a GNSS streaming NMEA on D7?
            if uart8266.activity() >= 20:
                print("Serial data on D7 -> GNSS")
                return "lc29h_app"
        except ImportError:
            pass
    print("No known sensor found - staying in the REPL.")
    return None


if APP == "auto":
    APP = detect_app()
if APP:
    print("Starting", APP)
    try:
        __import__(APP)
    except ImportError as e:
        print("App", APP, "not found on the board:", e)
