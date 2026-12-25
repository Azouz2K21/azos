"""Load a program into an Arduino Nano from the Pi. Needs nothing installed.

    python3 flash_nano.py panel.hex [/dev/ttyUSB0]

Talks to the Nano's own bootloader (STK500), writes the program, reads it all back and compares.
"""
import fcntl
import glob
import os
import select
import struct
import sys
import termios
import time

PAGE = 128


def read_hex(path):
    out = bytearray()
    for n, line in enumerate(open(path), 1):
        raw = bytes.fromhex(line.strip()[1:])
        if not line.startswith(":") or sum(raw) & 255 or len(raw) != raw[0] + 5:
            raise SystemExit("Damaged program file, line %d" % n)
        addr, kind = raw[1] << 8 | raw[2], raw[3]
        if kind == 1:
            break
        if kind == 0:
            out.extend(b"\xff" * (addr + raw[0] - len(out)))
            out[addr:addr + raw[0]] = raw[4:-1]
        elif kind not in (3, 5):
            raise SystemExit("Unexpected line %d in the program file" % n)
    if not 0 < len(out) <= 30720:
        raise SystemExit("The program does not fit a Nano")
    return bytes(out) + b"\xff" * (-len(out) % PAGE)


class Nano:
    def __init__(self, port, baud):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        fcntl.ioctl(self.fd, termios.TIOCEXCL)          # nobody else may use the port meanwhile
        a = termios.tcgetattr(self.fd)
        a[0] = a[1] = a[3] = 0
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        a[4] = a[5] = baud
        termios.tcsetattr(self.fd, termios.TCSANOW, a)

    def restart(self):
        both = struct.pack("I", termios.TIOCM_DTR | termios.TIOCM_RTS)
        try:
            fcntl.ioctl(self.fd, termios.TIOCMBIC, both)
            time.sleep(0.25)
            fcntl.ioctl(self.fd, termios.TIOCMBIS, both)
        except OSError:
            pass
        time.sleep(0.05)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def ask(self, data, want=0, wait=1.0):
        """Send one command; the answer is 0x14, `want` bytes, 0x10."""
        data += b"\x20"
        while data:
            select.select([], [self.fd], [], 1)
            data = data[os.write(self.fd, data):]
        got, end = b"", time.monotonic() + wait
        while len(got) < want + 2:
            left = end - time.monotonic()
            if left <= 0 or not select.select([self.fd], [], [], left)[0]:
                raise TimeoutError("no answer")
            got += os.read(self.fd, want + 2 - len(got))
        if got[0] != 0x14 or got[-1] != 0x10:
            raise ValueError("unexpected answer " + got.hex())
        return got[1:-1]

    def sync(self):
        for _ in range(3):
            self.restart()
            for _ in range(5):
                try:
                    self.ask(b"\x30", wait=0.2)
                    time.sleep(0.05)
                    termios.tcflush(self.fd, termios.TCIFLUSH)
                    self.ask(b"\x30", wait=0.5)
                    return True
                except (TimeoutError, ValueError):
                    termios.tcflush(self.fd, termios.TCIFLUSH)
        return False


def main():
    program = read_hex(sys.argv[1])
    ports = sys.argv[2:] or sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    if len(ports) != 1:
        raise SystemExit("Expected one Arduino, found: %s" % (ports or "none"))
    for name, baud in (("new", termios.B115200), ("old", termios.B57600)):
        nano = Nano(ports[0], baud)
        if nano.sync():
            break
        os.close(nano.fd)
    else:
        raise SystemExit("The Nano does not answer. Nothing was changed.")
    print("Nano answered (%s bootloader)" % name)
    chip = nano.ask(b"\x75", 3)
    if chip not in (b"\x1e\x95\x0f", b"\x1e\x95\x16", b"\x1e\x95\x14"):
        raise SystemExit("Not a Nano chip (%s). Nothing was changed." % chip.hex())
    nano.ask(b"\x50")
    size = struct.pack(">H", PAGE)
    pages = range(0, len(program), PAGE)
    for at in pages:
        nano.ask(b"\x55" + struct.pack("<H", at // 2))
        nano.ask(b"\x64" + size + b"F" + program[at:at + PAGE], wait=2)
    for at in pages:
        nano.ask(b"\x55" + struct.pack("<H", at // 2))
        if nano.ask(b"\x74" + size + b"F", PAGE, wait=2) != program[at:at + PAGE]:
            raise SystemExit("Check FAILED at byte %d. Run this again." % at)
    nano.ask(b"\x51")
    print("Loaded and checked: %d bytes" % len(program))
    nano.restart()


if __name__ == "__main__":
    main()
