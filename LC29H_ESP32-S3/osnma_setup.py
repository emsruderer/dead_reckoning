# osnma_setup.py - one-time OSNMA (Galileo navigation message authentication) setup of the
# LC29H(DA), run on the ESP32-S3 itself through the same UART 2 that nav_app uses.
# Port of NAV_ESP32-S3/pc/OSNMA.py (which is for the LC29H(AA)). Not uploaded by upload_nav.sh.
#
# Steps (Quectel LC29H OSNMA application note v1.1, chapter 2.2):
#   1. OSNMA on, Merkle tree root and public key (PQTMCFGNMAPAR2 = BA/CA/DA variant),
#      $PQTMNMASTATUS + AMC + ASA output on, PQTMSAVEPAR
#   2. restart the module: the DA has no restart command (PQTMSRR is AA only), so
#      power-cycle the LC29H; the script notices the restart by itself
#   3. UTC reference time from NTP (PQTMNMATIMESYNC), then watch the OSNMA status
# nav_app sends the reference time at every start, so step 3 is only a test here.
#
# Wiring: LC29H TXD -> GPIO5, RXD <- GPIO6 (as for nav_app). WiFi for NTP: the script connects
# with WIFI_SSID / WIFI_PASSWORD from secrets.py if the board is not connected yet.
#
# Usage, from the project root, after ./upload_nav.sh (lc29h.py and secrets.py are on the board):
#   /home/nanno/micropython/esptool/bin/mpremote connect /dev/ttyACM0 run LC29H_ESP32-S3/osnma_setup.py
# mpremote copies nothing to the board; nav_app starts again at the next reset.
# If the LC29H gets its power from the ESP32 board, power-cycling it resets the board too:
# then run the script again with CONFIGURE = False (or just let nav_app start).
#
# Check MERKLE / PUBKEY with the GSC files (https://www.gsc-europa.eu/gsc-products/pki):
#   python3 LC29H_ESP32-S3/pc/osnma_merkle.py OSNMA_MerkleTree_<date>.xml OSNMA_PublicKey_<date>.xml
import time
import machine
import lc29h

GNSS_RX, GNSS_TX = 5, 6
BAUDS = (115200, 460800, 9600)

# Merkle tree root (valid from 2025-12-10, GSC tree MT-D7A51E17...) and public key PKID 2
# (ECDSA P-256, valid from 2025-12-10). Checked with pc/osnma_merkle.py: the key hashes up to
# this root. Hex strings in parts of at most 32 characters, as PQTMCFGNMAPAR2 wants them.
MERKLE = ("832E15EDE55655EAC6E399A539477B7C", "034CCE24C3C93FFC904ACD9BF842F04E")
PUBKEY_ID, PUBKEY_TYPE, PUBKEY_LEN = 2, 1, 33           # type 1 = ECDSA P-256, 33 bytes
PUBKEY = ("02219204B5CA6C46B623EEED6CDD2CDD", "B1F7D6A7532767E5B8DA0DE1EBD695FC", "99")
SET_KEYS = True            # False: keep the root and key preloaded in the firmware

TIME_ACCURACY_SEC = 3      # error of our NTP time in s (below 15 s -> fast MAC)
CONFIGURE = True           # False: only send the time (after the LC29H was restarted)
RESTART_WAIT_S = 180       # how long to wait for the LC29H power cycle
WATCH_S = 600              # show the OSNMA status this long (Ctrl-C stops earlier)


def open_gnss():
    for baud in BAUDS:
        u = machine.UART(2, baud, rx=GNSS_RX, tx=GNSS_TX, rxbuf=2048)
        g = lc29h.LC29H(u, u)
        t = time.ticks_ms()
        n = 0
        while time.ticks_diff(time.ticks_ms(), t) < 2500 and n < 3:
            n += len(g.poll())
            time.sleep_ms(50)
        if n >= 3:
            print("LC29H at %d baud" % baud)
            return g
        u.deinit()
    return None


def send(g, body):
    ok, reply = g.ask_ok(body)
    print("%s\n  -> %s" % (body, reply or "no reply"))
    return ok


def configure(g):
    cmds = ["PQTMCFGNMA,W,1,0,0,0,0,0"]
    if SET_KEYS:
        cmds.append("PQTMCFGNMAPAR2,W,0,2,0,4,0,256,%s,%s" % MERKLE)
        cmds.append("PQTMCFGNMAPAR2,W,0,1,%d,%d,%d,%s" % (PUBKEY_ID, PUBKEY_TYPE, PUBKEY_LEN, ",".join(PUBKEY)))
    cmds += ["PQTMCFGMSGRATE,W,PQTMNMASTATUS,1,1",
             "PQTMCFGMSGRATE,W,AMC,1",
             "PQTMCFGMSGRATE,W,ASA,1"]
    for c in cmds:
        if not send(g, c):
            print("FAILED - nothing saved. Check the command and the LC29H firmware (OSNMA support).")
            return False
    if not send(g, "PQTMSAVEPAR"):
        print("FAILED to save the configuration")
        return False
    return True


def wait_restart(g):
    """Wait until the NMEA stream stops for > 2 s and then comes back (LC29H power cycle)."""
    print("\nConfiguration saved. Power-cycle the LC29H now (within %d s) ..." % RESTART_WAIT_S)
    t0 = last = time.ticks_ms()
    gone = False
    while time.ticks_diff(time.ticks_ms(), t0) < RESTART_WAIT_S * 1000:
        if g.poll():
            if gone:
                print("LC29H is back")
                time.sleep_ms(1000)           # let it finish its start-up output
                g.poll()
                return True
            last = time.ticks_ms()
        elif not gone and time.ticks_diff(time.ticks_ms(), last) > 2000:
            gone = True
            print("LC29H off - waiting for it to come back")
        time.sleep_ms(50)
    return False


def wifi():
    import network
    w = network.WLAN(network.WLAN.IF_STA)
    w.active(True)
    if not w.isconnected():
        try:
            from secrets import WIFI_SSID, WIFI_PASSWORD
        except ImportError:
            return False
        print("connecting to WiFi %s ..." % WIFI_SSID)
        w.connect(WIFI_SSID, WIFI_PASSWORD)
        t = time.ticks_ms()
        while not w.isconnected() and time.ticks_diff(time.ticks_ms(), t) < 20000:
            time.sleep_ms(200)
    return w.isconnected()


def ntp_utc():
    """Set the ESP32 clock (RTC) from NTP and return the UTC time tuple, or None."""
    import ntptime
    for _ in range(3):
        try:
            ntptime.settime()
            return time.gmtime()
        except OSError:
            time.sleep_ms(1000)
    return None


def watch(g):
    print("\nOSNMA status for %d s (status 1 = authenticated; fast MAC ~30-90 s, slow MAC > 5 min):"
          % WATCH_S)
    t = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t) < WATCH_S * 1000:
        for line in g.poll():
            if line.startswith("$PQTMNMASTATUS") or line[3:6] in ("AMC", "ASA"):
                print(line)
        time.sleep_ms(100)


def main():
    g = open_gnss()
    if g is None:
        print("LC29H not found - check TXD -> GPIO%d, RXD -> GPIO%d" % (GNSS_RX, GNSS_TX))
        return
    if CONFIGURE:
        if not configure(g):
            return
        if not wait_restart(g):
            print("No restart seen. Power-cycle the LC29H, set CONFIGURE = False and run again"
                  " (or let nav_app start: it sends the time itself).")
            return
    if not wifi():
        print("no WiFi - cannot get the UTC reference time (NTP)")
        return
    utc = ntp_utc()
    if utc is None:
        print("NTP failed - no UTC reference time")
        return
    print("UTC from NTP: %04d-%02d-%02d %02d:%02d:%02d (ESP32 clock set)" % utc[:6])
    ok, reply = g.osnma_time_sync(utc, accuracy_s=TIME_ACCURACY_SEC)
    print("PQTMNMATIMESYNC -> %s" % (reply or "no reply"))
    if not ok:
        print("time not accepted - is OSNMA enabled and was the LC29H restarted after PQTMSAVEPAR?")
        return
    watch(g)


main()
