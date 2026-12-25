"""Tiny WebSocket link to the AZOS simulator (Python standard library only)."""
import base64
import json
import os
import socket
import struct


class Link:
    def __init__(self, host="127.0.0.1", port=8100):
        self.s = socket.create_connection((host, port), timeout=10)
        self.s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        key = base64.b64encode(os.urandom(16)).decode()
        self.s.sendall(("GET /ws HTTP/1.1\r\nHost: localhost:%d\r\nUpgrade: websocket\r\n"
                        "Connection: Upgrade\r\nSec-WebSocket-Key: %s\r\n"
                        "Sec-WebSocket-Version: 13\r\n\r\n" % (port, key)).encode())
        self.f = self.s.makefile("rb")
        if b" 101 " not in self.f.readline():
            raise ConnectionError("AZOS refused the connection")
        while self.f.readline().strip():
            pass

    def _take(self, n):
        data = self.f.read(n)
        if data is None or len(data) < n:
            raise ConnectionError("AZOS closed the connection")
        return data

    def _send(self, op, data):
        mask = os.urandom(4)
        n = len(data)
        head = bytes([0x80 | op]) + (bytes([0x80 | n]) if n < 126
                                     else b"\xfe" + struct.pack(">H", n))
        self.s.sendall(head + mask + bytes(b ^ mask[i & 3] for i, b in enumerate(data)))

    def send(self, text):
        self._send(1, text.encode())

    def recv(self, want=None):
        """Next JSON message. With `want`, other message types are skipped unparsed."""
        text = b""
        while True:
            a, b = self._take(2)
            n = b & 127
            if n == 126:
                n = struct.unpack(">H", self._take(2))[0]
            elif n == 127:
                n = struct.unpack(">Q", self._take(8))[0]
            data = self._take(n)
            op = a & 15
            if op == 8:
                raise ConnectionError("AZOS closed the connection")
            if op == 9:
                self._send(10, data)
            if op == 2 or op > 7:
                continue
            text += data
            if a & 0x80:
                if want is None or any(b'"type":"%s"' % w.encode() in text[:40] for w in want):
                    return json.loads(text)
                text = b""
