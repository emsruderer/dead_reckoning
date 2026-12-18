# nmea.py - build NMEA 0183 sentences and send them via UDP (WiFi) and/or a UART pin.
#
#   import nmea
#   out = nmea.NMEAOut(udp=("192.168.20.58", 10110), uart_baud=38400)
#   out.send(nmea.hdg(123.4), nmea.xdr(("A", 2.5, "D", "PITCH"), ("A", -1.0, "D", "ROLL")))
#
# UDP port 10110 is the usual NMEA-over-network port (OpenCPN, plotters, SignalK, apps).
# tcp_port: the board also acts as a TCP server; clients (OpenCPN, Signal K, nc) connect to
# <board-ip>:<tcp_port> - needs no firewall rule on the PC (see tcpserve.py).
# UART: the ESP8266's UART1 is TX-only on D4 (GPIO2), 3.3 V TTL level. A real NMEA 0183
# input (RS-422) needs a driver chip, e.g. a MAX3485 / SN75176 module, in between.


def sentence(talker, kind, fields):
    """'$' + talker + kind + ',' + fields + '*' + checksum + CR LF"""
    body = "%s%s,%s" % (talker, kind, ",".join(fields))
    cs = 0
    for b in body.encode():
        cs ^= b
    return "$%s*%02X\r\n" % (body, cs)


def _num(v, fmt="%.1f"):
    return "" if v is None else fmt % v


def hdg(heading, deviation=None, variation=None, talker="HC"):
    """HDG - magnetic heading, deviation, variation (east positive)."""
    def ew(v):
        return ("", "") if v is None else ("%.1f" % abs(v), "E" if v >= 0 else "W")
    d, v = ew(deviation), ew(variation)
    if heading is not None:
        heading = round(heading, 1) % 360        # 359.96 -> 0.0, not 360.0
    return sentence(talker, "HDG", (_num(heading), d[0], d[1], v[0], v[1]))


def hdt(heading_true, talker="HC"):
    """HDT - true heading."""
    return sentence(talker, "HDT", (_num(heading_true), "T"))


def rot(deg_per_min, talker="HC"):
    """ROT - rate of turn in degrees per minute (negative = turning to port)."""
    return sentence(talker, "ROT", (_num(deg_per_min), "A"))


def xdr(*measurements, talker="HC"):
    """XDR - transducer values; each measurement = (type, value, unit, name),
    e.g. ("A", 3.2, "D", "ROLL") = angle in degrees."""
    fields = []
    for typ, value, unit, name in measurements:
        fields += (typ, _num(value), unit, name)
    return sentence(talker, "XDR", fields)


class NMEAOut:
    def __init__(self, udp=None, uart_baud=None, uart_id=1, tcp_port=None):
        self.sent = self.errors = 0
        self._sock = self._addr = self._uart = self.tcp = None
        if tcp_port:
            import tcpserve
            self.tcp = tcpserve.TCPBroadcast(tcp_port)
        if udp:
            import socket
            self._addr = socket.getaddrinfo(udp[0], udp[1])[0][-1]
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if uart_baud:
            from machine import UART
            self._uart = UART(uart_id, uart_baud)   # UART1 TX = D4 (GPIO2)

    def send(self, *lines):
        data = "".join(lines).encode()
        try:
            if self._sock:
                self._sock.sendto(data, self._addr)
            if self._uart:
                self._uart.write(data)
            if self.tcp:
                self.tcp.send(data)
            self.sent += 1
        except OSError:
            self.errors += 1
