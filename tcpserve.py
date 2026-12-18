# tcpserve.py - tiny non-blocking TCP server that sends the same data to every connected
# client (an NMEA/text "broadcast" like a marine NMEA multiplexer). The PC connects to the
# board, so no firewall rule is needed on the PC.
#
#   srv = tcpserve.TCPBroadcast(20220)
#   srv.send(b"$HCHDG,123.4,,,,*hh\r\n")     # also accepts new clients
#   test on the PC:  nc <board-ip> 20220
import socket

log = print                             # where messages go; an app can replace it

class TCPBroadcast:
    _buf = bytearray(512)                   # receive scratch, shared by all servers

    def __init__(self, port, max_clients=2):
        self.port = port
        self.max_clients = max_clients      # each client costs RAM on the ESP8266
        self.clients = []
        self.dropped = 0                    # chunks a slow client could not take
        self.discarded = 0                  # bytes received from clients (ignored)
        s = socket.socket()
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(socket.getaddrinfo("0.0.0.0", port)[0][-1])
        s.listen(1)
        s.setblocking(False)
        self.sock = s

    def poll(self):
        """Accept new clients and drop ones that hung up."""
        try:
            c, addr = self.sock.accept()
        except OSError:
            c = None                        # nobody waiting (EAGAIN)
        if c:
            if len(self.clients) >= self.max_clients:
                self._drop(self.clients[0])     # full: the oldest is often a dead connection
            c.setblocking(False)
            self.clients.append(c)
            log("TCP %d: client %s connected" % (self.port, addr[0] if isinstance(addr, tuple) else addr))
        for c in self.clients[:]:
            # Read and discard everything a client sends (e.g. Signal K writing NMEA back):
            # unread data fills the ESP8266's few network buffers and then sending stalls too.
            for _ in range(8):
                try:
                    d = c.readinto(self._buf)
                except OSError:
                    break                       # nothing waiting (EAGAIN) or error
                if d == 0:                      # 0 = closed by the client
                    self._drop(c)
                    break
                if not d:                       # None = nothing waiting
                    break
                self.discarded += d

    def send(self, data):
        self.poll()
        if isinstance(data, str):
            data = data.encode()
        for c in self.clients[:]:
            try:
                n = c.write(data)
                if n is None or n < len(data):
                    self.dropped += 1       # send buffer full: skip (live data, no queue)
            except OSError:
                self._drop(c)

    def _drop(self, c):
        try:
            c.close()
        except OSError:
            pass
        self.clients.remove(c)
