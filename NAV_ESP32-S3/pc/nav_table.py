#!/usr/bin/env python3
"""nav_app text output (TCP port 20221) as a table in a fixed window, updated in place.
Runs on the PC; no firewall rule needed (the PC opens the connection).

    python3 NAV_ESP32-S3/pc/nav_table.py [host] [port]      (default 192.168.20.135 20221)

Reconnects by itself when the board restarts or the connection drops. Status lines are split
into the table; every other line (warnings, WiFi, NTRIP, calibration ...) goes to the message
list at the bottom. Colours: green = good, orange = degraded, red = bad.
Compass rose (north up): the boat points to the true heading (magnetic until the variation is
known), the triangle on the rim is the course over ground (only when moving).
Below it: roll (boat seen from astern, + = starboard down) and pitch (seen from starboard, bow to
the right, + = bow up), both as inclinometers.
"""
import math
import queue
import re
import socket
import sys
import threading
import time
import tkinter as tk
from tkinter import font as tkfont

HOST = sys.argv[1] if len(sys.argv) > 1 else "192.168.20.135"
PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 20221
STALE_S = 5                     # no status line for this long -> values greyed out
MESSAGES = 8                    # message lines kept at the bottom
ROSE = 340                      # compass rose size in pixels
COG_MIN_KN = 0.3                # show the COG marker only above this speed
ATT_H = 200                     # height of the pitch / roll gauges
ATT_SCALE = 45                  # gauge scale +- degrees

GOOD, WARN, BAD, DIM, NORMAL = "#1a7f37", "#c76a00", "#cf222e", "#8c959f", "#1f2328"

# --- parsing the status line of nav_app.summary() ---
RE_ATT = re.compile(r"hdg\s+([-\d.]+) \((\w+)(?: var ([\d.]+)([EW]))?(?: \+-(\d+))?\)\s+"
                    r"pitch\s+([-\d.]+)\s+roll\s+([-\d.]+)")
RE_GNSS = re.compile(r"^(.*?) (\d+) sats(?: jam (\?|L1 \S+ L5 \S+))?"
                     r"(?:\s+([-\d.]+) ([-\d.]+) ([-\d.]+) m)?"
                     r"(?: epe \+-([\d.]+) m \(h \+-([\d.]+)\))?")
RE_SOG = re.compile(r"SOG ([\d.]+) kn COG (\d+)")
RE_OSNMA = re.compile(r"osnma (\?|--|ok|LOST|SPOOFING)(?: (\d+) gal)?(?: diff (\d+) m)?")
RE_NTRIP = re.compile(r"ntrip (.*) (\d+) B(?: age (\d+) s)?")
RE_NMEA = re.compile(r"nmea (\d+) err (\d+)(?: tcp clients (\d+))?")
RE_MEM = re.compile(r"mem (\d+) memerr (\d+)")


def parse(line):
    """Status line -> {row key: (text, colour)}; None if it is not a status line."""
    if not line.startswith("hdg"):
        return None
    v = {}
    for part in line.split(" | "):
        part = part.strip()
        m = RE_ATT.match(part)
        if m:
            hdg, acc, var, ew, err, pitch, roll = m.groups()
            hdg = float(hdg)
            v["hdg"] = ("%.1f°" % hdg, NORMAL)
            v["_hdg"], v["_acc"] = hdg, acc
            v["acc"] = (acc, {"high": GOOD, "medium": WARN}.get(acc, BAD))
            v["herr"] = ("±%s°" % err, GOOD if int(err) <= 10 else WARN if int(err) <= 30 else BAD) \
                if err else ("-", DIM)
            if var:
                var = float(var) * (1 if ew == "E" else -1)
                v["var"] = ("%.1f° %s" % (abs(var), ew), NORMAL)
                v["true"] = ("%.1f°" % ((hdg + var) % 360), NORMAL)
                v["_true"] = (hdg + var) % 360
            else:
                v["var"] = v["true"] = ("-", DIM)
            v["pitch"] = ("%+.1f°  (+ = bow up)" % float(pitch), NORMAL)
            v["_pitch"], v["_roll"] = float(pitch), float(roll)
            v["roll"] = ("%+.1f°  (+ = starboard down)" % float(roll), NORMAL)
            continue
        m = RE_GNSS.match(part)
        if m and " sats" in part:
            fix, sats, jam, lat, lon, alt, epe_h, epe_v = m.groups()
            v["fix"] = (fix, GOOD if fix == "RTK fixed" else WARN if fix in ("RTK float", "DGNSS", "GNSS")
                        else BAD)
            v["sats"] = (sats, GOOD if int(sats) >= 12 else WARN if int(sats) >= 5 else BAD)
            if jam and jam != "?":
                _, l1, _, l5 = jam.split()
                for k, s in (("jam1", l1), ("jam5", l5)):
                    v[k] = (s, GOOD if s == "ok" else WARN if s == "WARNING" else BAD)
            else:
                v["jam1"] = v["jam5"] = ("-", DIM)
            if lat:
                la, lo = float(lat), float(lon)
                v["lat"] = ("%.7f°  %s" % (la, dm(la, "NS")), NORMAL)
                v["lon"] = ("%.7f°  %s" % (lo, dm(lo, "EW")), NORMAL)
                v["alt"] = ("%.1f m" % float(alt), NORMAL)
            else:
                v["lat"] = v["lon"] = v["alt"] = ("-", DIM)
            if epe_h:
                h = float(epe_h)
                v["epe"] = ("±%.2f m  (height ±%.2f m)" % (h, float(epe_v)),
                            GOOD if h < 0.5 else WARN if h < 5 else BAD)
            else:
                v["epe"] = ("-", DIM)
            continue
        m = RE_SOG.match(part)
        if m:
            v["sog"] = ("%.1f kn" % float(m.group(1)), NORMAL)
            v["cog"] = ("%s°" % m.group(2), NORMAL)
            v["_sog"], v["_cog"] = float(m.group(1)), float(m.group(2))
            continue
        m = RE_OSNMA.match(part)
        if m:
            st, sats, diff = m.groups()
            v["osnma"] = ({"?": "off / no status", "--": "not authenticated"}.get(st, st),
                          {"ok": GOOD, "--": WARN, "?": DIM}.get(st, BAD))
            v["osnma_sats"] = (sats, NORMAL) if sats else ("-", DIM)
            v["osnma_diff"] = ("%s m" % diff, BAD if st == "SPOOFING" else GOOD) if diff else ("-", DIM)
            continue
        m = RE_NTRIP.match(part)
        if m:
            st, nbytes, age = m.groups()
            v["ntrip"] = (st, GOOD if st.startswith("connected") else BAD)
            v["nbytes"] = (kb(int(nbytes)), NORMAL)
            v["age"] = ("%s s" % age, GOOD if int(age) <= 5 else WARN if int(age) <= 30 else BAD) \
                if age else ("-", DIM)
            continue
        m = RE_NMEA.match(part)
        if m:
            sent, err, clients = m.groups()
            v["nmea"] = ("%s sent, %s errors" % (sent, err), GOOD if err == "0" else WARN)
            v["clients"] = (clients or "-", NORMAL)
            continue
        m = RE_MEM.match(part)
        if m:
            v["mem"] = ("%s free, %s errors" % (kb(int(m.group(1))), m.group(2)),
                        GOOD if m.group(2) == "0" else WARN)
    return v


def dm(x, hemi):
    """Degrees + decimal minutes, e.g. 53°15.8512' N."""
    d = int(abs(x))
    return "%d°%07.4f' %s" % (d, (abs(x) - d) * 60, hemi[0] if x >= 0 else hemi[1])


def kb(n):
    return "%.1f kB" % (n / 1024) if n >= 1024 else "%d B" % n


# --- table layout: (section, [(key, label), ...]) ---
LAYOUT = (
    ("Attitude (BNO085)", (("hdg", "Heading (magnetic)"), ("true", "Heading (true)"),
                           ("var", "Variation (WMM)"), ("acc", "Compass accuracy"),
                           ("herr", "Heading error"), ("pitch", "Pitch"), ("roll", "Roll"))),
    ("Position (LC29H)", (("fix", "Fix"), ("sats", "Satellites"), ("lat", "Latitude"),
                          ("lon", "Longitude"), ("alt", "Height (MSL)"), ("epe", "Estimated error"),
                          ("sog", "Speed over ground"), ("cog", "Course over ground"))),
    ("Jamming", (("jam1", "L1"), ("jam5", "L5"))),
    ("Spoofing (OSNMA)", (("osnma", "Authentication"), ("osnma_sats", "Authenticated sats"),
                          ("osnma_diff", "Fix vs authenticated"))),
    ("RTK corrections (NTRIP)", (("ntrip", "Status"), ("nbytes", "Received"),
                                 ("age", "Correction age"))),
    ("Board", (("nmea", "NMEA output"), ("clients", "NMEA TCP clients"), ("mem", "Memory"),
               ("upd", "Last update"))),
)


# --- network thread ---
def reader(q):
    while True:
        try:
            with socket.create_connection((HOST, PORT), timeout=5) as s:
                q.put(("conn", "connected to %s:%d" % (HOST, PORT)))
                s.settimeout(15)              # the board sends a line every second
                buf = b""
                while True:
                    data = s.recv(4096)
                    if not data:
                        raise ConnectionError("closed by the board")
                    buf += data
                    *lines, buf = buf.split(b"\n")
                    for line in lines:
                        line = line.decode(errors="replace").strip()
                        if line:
                            q.put(("line", line))
        except (OSError, ConnectionError) as e:
            q.put(("disc", "no connection to %s:%d (%s) - retrying" % (HOST, PORT, e)))
            time.sleep(3)


# --- window ---
class App:
    def __init__(self, root):
        self.root = root
        root.title("nav_app  %s:%d" % (HOST, PORT))
        root.resizable(False, False)
        base = tkfont.nametofont("TkDefaultFont").actual("size")
        self.f_sec = tkfont.Font(weight="bold", size=base + 1)
        self.f_val = tkfont.Font(family="DejaVu Sans Mono", size=base + 1)
        self.f_msg = tkfont.Font(family="DejaVu Sans Mono", size=base - 1)

        self.status = tk.Label(root, anchor="w", padx=8, pady=4, fg="white", bg=DIM,
                               text="connecting to %s:%d ..." % (HOST, PORT))
        self.status.grid(row=0, column=0, columnspan=3, sticky="ew")
        self.cells = {}
        r = 1
        for title, rows in LAYOUT:
            tk.Label(root, text=title, font=self.f_sec, anchor="w", padx=8, pady=2,
                     bg="#eaeef2").grid(row=r, column=0, columnspan=2, sticky="ew", pady=(6, 0))
            r += 1
            for key, label in rows:
                tk.Label(root, text=label, anchor="w", padx=16).grid(row=r, column=0, sticky="w")
                cell = tk.Label(root, text="-", anchor="w", font=self.f_val, fg=DIM, width=38)
                cell.grid(row=r, column=1, sticky="w", padx=(0, 8))
                self.cells[key] = cell
                r += 1
        side = tk.Frame(root)
        side.grid(row=1, column=2, rowspan=r - 1, sticky="n", padx=(4, 12), pady=8)
        self.rose = tk.Canvas(side, width=ROSE, height=ROSE + 60, highlightthickness=0)
        self.rose.pack()
        self.draw_rose_static()
        self.att = tk.Canvas(side, width=ROSE, height=ATT_H, highlightthickness=0)
        self.att.pack(pady=(4, 0))
        self.draw_att_static()
        self.rose_vals = {}
        tk.Label(root, text="Messages", font=self.f_sec, anchor="w", padx=8, pady=2,
                 bg="#eaeef2").grid(row=r, column=0, columnspan=3, sticky="ew", pady=(6, 0))
        self.msgs = tk.Text(root, height=MESSAGES, width=90, font=self.f_msg, relief="flat",
                            state="disabled", wrap="none", padx=8, pady=4)
        self.msgs.tag_configure("warn", foreground=BAD)
        self.msgs.grid(row=r + 1, column=0, columnspan=3, sticky="ew", pady=(0, 6))

        self.q = queue.Queue()
        self.last = None              # time of the last status line
        threading.Thread(target=reader, args=(self.q,), daemon=True).start()
        self.tick()

    # --- compass rose ---
    def pt(self, deg, r):
        """Canvas point at bearing deg (0 = up, clockwise) and radius r from the centre."""
        c = ROSE / 2
        a = math.radians(deg)
        return c + r * math.sin(a), c - r * math.cos(a)

    def draw_rose_static(self):
        cv, c = self.rose, ROSE / 2
        R = c - 22                                  # rim radius (room for the labels)
        cv.create_oval(c - R, c - R, c + R, c + R, fill="#f6f8fa", outline="#57606a", width=2)
        cv.create_oval(c - R * .62, c - R * .62, c + R * .62, c + R * .62, outline="#d0d7de")
        for d in range(0, 360, 5):
            inner = R - (16 if d % 30 == 0 else 10 if d % 10 == 0 else 6)
            cv.create_line(*self.pt(d, inner), *self.pt(d, R), fill="#57606a",
                           width=2 if d % 30 == 0 else 1)
        small = tkfont.Font(size=8)
        for d in range(30, 360, 30):
            if d % 90:
                cv.create_text(*self.pt(d, R - 28), text=str(d), font=small, fill="#57606a")
        big = tkfont.Font(weight="bold", size=13)
        for d, t in ((0, "N"), (90, "E"), (180, "S"), (270, "W")):
            cv.create_text(*self.pt(d, R + 12), text=t, font=big,
                           fill=BAD if t == "N" else "#24292f")
        self.rose_R = R

    def draw_rose(self, vals, stale):
        cv, R = self.rose, self.rose_R
        cv.delete("dyn")
        hdg = vals.get("_true", vals.get("_hdg"))
        ref = "T" if "_true" in vals else "M"
        sog, cog = vals.get("_sog"), vals.get("_cog")
        if cog is not None and sog is not None and sog >= COG_MIN_KN:
            tip, l, r = self.pt(cog, R - 18), self.pt(cog - 5, R + 2), self.pt(cog + 5, R + 2)
            cv.create_polygon(*tip, *l, *r, fill=DIM if stale else "#0969da", outline="", tags="dyn")
        if hdg is None:
            return
        colour = DIM if stale else {"high": GOOD, "medium": WARN}.get(vals.get("_acc"), BAD)
        # boat outline, bow at the heading
        L = R * .52
        shape = ((0, L), (.17, L * .45), (.20, 0), (.17, -L * .65), (.12, -L * .8),
                 (-.12, -L * .8), (-.17, -L * .65), (-.20, 0), (-.17, L * .45))
        pts = []
        for x, y in shape:                        # x as a fraction of L (beam), y along the keel
            a = math.radians(hdg)
            bx = x * L
            pts += [ROSE / 2 + bx * math.cos(a) + y * math.sin(a),
                    ROSE / 2 + bx * math.sin(a) - y * math.cos(a)]
        cv.create_polygon(*pts, fill="", outline=colour, width=3, tags="dyn")
        cv.create_line(*self.pt(hdg, L), *self.pt(hdg, R - 2), fill=colour, width=3,
                       arrow="last", arrowshape=(10, 12, 5), tags="dyn")
        cv.create_oval(ROSE / 2 - 3, ROSE / 2 - 3, ROSE / 2 + 3, ROSE / 2 + 3, fill=colour,
                       outline="", tags="dyn")
        moving = cog is not None and sog is not None and sog >= COG_MIN_KN
        x = ROSE / 2 - (60 if moving else 0)
        cv.create_text(x, ROSE + 14, text="HDG %03.0f°%s" % (hdg % 360, ref),
                       font=("DejaVu Sans Mono", 18, "bold"), fill=colour, tags="dyn")
        if moving:
            cv.create_text(ROSE / 2 + 80, ROSE + 14, text="COG %03.0f°" % cog,
                           font=("DejaVu Sans Mono", 14, "bold"), fill=DIM if stale else "#0969da",
                           tags="dyn")
        cv.create_text(ROSE / 2, ROSE + 44, text="boat = heading (%s)   ▲ = course over ground" %
                       ("true" if ref == "T" else "magnetic"), font=("TkDefaultFont", 8),
                       fill="#57606a", tags="dyn")

    # --- pitch / roll gauges ---
    GAUGE_R = 72

    def gauge_centres(self):
        return (ROSE * .25, ATT_H * .5), (ROSE * .75, ATT_H * .5)

    @staticmethod
    def rot(cx, cy, pts, deg):
        """Rotate (x, y) offsets by deg clockwise on the screen, around (cx, cy)."""
        a = math.radians(deg)
        c, s = math.cos(a), math.sin(a)
        out = []
        for x, y in pts:
            out += [cx + x * c - y * s, cy + x * s + y * c]
        return out

    def draw_att_static(self):
        cv, R = self.att, self.GAUGE_R
        small = tkfont.Font(size=8)
        title = tkfont.Font(weight="bold", size=10)
        (rx, ry), (px, py) = self.gauge_centres()
        for cx, cy, name, sub in ((rx, ry, "ROLL", "from astern"), (px, py, "PITCH", "from starboard")):
            cv.create_oval(cx - R, cy - R, cx + R, cy + R, fill="#f6f8fa", outline="#d0d7de")
            cv.create_line(cx - R, cy, cx + R, cy, fill="#8c959f", dash=(4, 3))    # horizon
            cv.create_text(cx, 10, text="%s  (%s)" % (name, sub), font=title, fill="#24292f")
        for a in range(-ATT_SCALE, ATT_SCALE + 1, 5):
            long_ = a % 15 == 0
            # roll: scale on the top arc (mast tip); pitch: scale on the bow side (right arc)
            for cx, cy, ang in ((rx, ry, math.radians(a)), (px, py, math.radians(a))):
                if cx == rx:
                    ux, uy = math.sin(ang), -math.cos(ang)
                else:
                    ux, uy = math.cos(ang), -math.sin(ang)
                r0 = R - (10 if long_ else 5)
                cv.create_line(cx + ux * r0, cy + uy * r0, cx + ux * R, cy + uy * R,
                               fill="#57606a", width=2 if long_ else 1)
                if long_ and a:
                    cv.create_text(cx + ux * (R - 20), cy + uy * (R - 20), text=str(abs(a)),
                                   font=small, fill="#57606a")

    def draw_att(self, vals, stale):
        cv, R = self.att, self.GAUGE_R
        cv.delete("dyn")
        pitch, roll = vals.get("_pitch"), vals.get("_roll")
        if pitch is None:
            return
        (rx, ry), (px, py) = self.gauge_centres()
        big = ("DejaVu Sans Mono", 14, "bold")

        def colour(v):
            if stale:
                return DIM
            return GOOD if abs(v) <= 10 else WARN if abs(v) <= 25 else BAD
        # roll: boat from astern, starboard = right; + = starboard down = clockwise
        c = colour(roll)
        hull = ((-40, 0), (40, 0), (34, 14), (14, 24), (-14, 24), (-34, 14))
        cv.create_polygon(*self.rot(rx, ry, hull, roll), fill="", outline=c, width=3, tags="dyn")
        cv.create_polygon(*self.rot(rx, ry, ((-3, 24), (3, 24), (1, 40), (-1, 40)), roll),
                          fill=c, outline=c, tags="dyn")                         # keel
        cv.create_line(*self.rot(rx, ry, ((0, 0), (0, -(R - 4))), roll), fill=c, width=3,
                       arrow="last", arrowshape=(9, 11, 4), tags="dyn")         # mast
        cv.create_text(rx, ATT_H - 14, font=big, fill=c, tags="dyn", text="%.1f° %s" % (
            abs(roll), "stbd" if roll > 0.05 else "port" if roll < -0.05 else ""))
        # pitch: boat from starboard, bow right; + = bow up = counter-clockwise
        c = colour(pitch)
        hull = ((-50, -4), (58, -4), (40, 12), (-46, 12))
        cv.create_polygon(*self.rot(px, py, hull, -pitch), fill="", outline=c, width=3, tags="dyn")
        cv.create_line(*self.rot(px, py, ((0, -4), (0, -40)), -pitch), fill=c, width=2, tags="dyn")
        cv.create_line(*self.rot(px, py, ((60, -4), (R - 4, -4)), -pitch), fill=c, width=3,
                       arrow="last", arrowshape=(9, 11, 4), tags="dyn")               # bow pointer
        cv.create_text(px, ATT_H - 14, font=big, fill=c, tags="dyn", text="%.1f° %s" % (
            abs(pitch), "bow up" if pitch > 0.05 else "bow down" if pitch < -0.05 else ""))

    def message(self, text):
        self.msgs.configure(state="normal")
        self.msgs.insert("end", "%s  %s\n" % (time.strftime("%H:%M:%S"), text),
                         "warn" if text.startswith("!!!") or "WARNING" in text else ())
        lines = int(self.msgs.index("end-1c").split(".")[0])
        if lines > MESSAGES + 1:
            self.msgs.delete("1.0", "%d.0" % (lines - MESSAGES))
        self.msgs.see("end")
        self.msgs.configure(state="disabled")

    def tick(self):
        try:
            while True:
                kind, data = self.q.get_nowait()
                if kind == "line":
                    vals = parse(data)
                    if vals is None:
                        self.message(data)
                    else:
                        self.last = time.time()
                        for key, val in vals.items():
                            if key in self.cells:
                                self.cells[key].configure(text=val[0], fg=val[1])
                        self.rose_vals = vals
                        self.draw_rose(vals, False)
                        self.draw_att(vals, False)
                else:
                    self.status.configure(text=data, bg=GOOD if kind == "conn" else BAD)
                    self.message(data)
        except queue.Empty:
            pass
        if self.last:
            age = time.time() - self.last
            stale = age > STALE_S
            self.cells["upd"].configure(text="%s  (%.0f s ago)" % (
                time.strftime("%H:%M:%S", time.localtime(self.last)), age), fg=BAD if stale else GOOD)
            if stale:
                for key, cell in self.cells.items():
                    if key != "upd":
                        cell.configure(fg=DIM)
                self.draw_rose(self.rose_vals, True)
                self.draw_att(self.rose_vals, True)
        self.root.after(200, self.tick)


if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
