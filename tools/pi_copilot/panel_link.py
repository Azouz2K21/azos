"""The Arduino panel plugged into this PC instead of the Pi: passes its bytes on, both ways.

Only this PC and the Pi (through the SSH tunnel) can reach it.
"""
import select
import socket
import threading
import time

PORT = 8101


def find():
    """Name of the Nano's port (CH340 or Arduino chip), or None."""
    from serial.tools import list_ports
    for p in list_ports.comports():
        if p.vid in (0x1A86, 0x2341):
            return p.device
    return None


def open_nano():
    import serial
    name = find()
    return serial.Serial(name, 115200, timeout=0, write_timeout=1) if name else None


def pump(conn, nano):
    while True:
        if select.select([conn], [], [], 0.01)[0]:
            got = conn.recv(512)
            if not got:
                return
            nano.write(got)
        got = nano.read(512)
        if got:
            conn.sendall(got)


def serve(port=PORT, opener=open_nano):
    s = socket.socket()
    s.bind(("127.0.0.1", port))
    s.listen(1)

    def run():
        said = None
        while True:
            conn, _ = s.accept()
            nano = None
            try:
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                conn.settimeout(5)
                nano = opener()
                if nano:
                    print("Panel: Nano found on this PC.", flush=True)
                    said = None
                    pump(conn, nano)
            except (OSError, ImportError) as e:            # serial errors are OSErrors too
                if str(e) != said:
                    said = str(e)
                    print("Panel: %s" % e, flush=True)
            finally:
                conn.close()
                if nano:
                    try:
                        nano.close()
                    except OSError:
                        pass

    threading.Thread(target=run, daemon=True).start()
    return s


if __name__ == "__main__":
    print("Nano on:", find())
    serve()
    while True:
        time.sleep(60)
