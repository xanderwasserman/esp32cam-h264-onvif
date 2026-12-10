#!/usr/bin/env python3
"""Talk to the camera firmware over the USB-serial cable, without IO0/RST.

  serial_ota.py PORT update FIRMWARE.bin   install new firmware (needs firmware 0.1.0+ already running)
  serial_ota.py PORT cmd COMMAND [SECONDS] send STATUS / LOG / SCAN / UPDATE / REBOOT and print the reply
  serial_ota.py PORT listen SECONDS        print whatever the board logs

Uses only the standard library (no pyserial).
"""
import fcntl
import hashlib
import os
import select
import struct
import sys
import termios
import time


def open_port(port):
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
    # On an ESP32-CAM-MB, DTR and RTS drive IO0 and RST: opening the port pulses them and restarts
    # the camera. Releasing both lets it start normally; plain adapters don't connect them.
    fcntl.ioctl(fd, termios.TIOCMBIC, struct.pack("I", termios.TIOCM_DTR | termios.TIOCM_RTS))
    a = termios.tcgetattr(fd)
    a[0] = 0
    a[1] = 0
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    a[3] = 0
    a[4] = a[5] = termios.B115200
    a[6][termios.VMIN] = 0
    a[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, a)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


class Lines:
    def __init__(self, fd):
        self.fd = fd
        self.buf = b""

    def next(self, timeout):
        """Return the next line, or None after `timeout` seconds."""
        end = time.time() + timeout
        while b"\n" not in self.buf:
            left = end - time.time()
            if left <= 0:
                return None
            r, _, _ = select.select([self.fd], [], [], left)
            if r:
                self.buf += os.read(self.fd, 4096)
        line, self.buf = self.buf.split(b"\n", 1)
        return line.decode("latin1").rstrip("\r")

    def wait_for(self, prefixes, timeout):
        end = time.time() + timeout
        while time.time() < end:
            line = self.next(end - time.time())
            if line is None:
                return None
            if line.startswith(prefixes):
                return line
        return None


def write_all(fd, data):
    view = memoryview(data)
    while view:
        n = os.write(fd, view)
        view = view[n:]
    termios.tcdrain(fd)


def wait_ready(fd, lines, timeout=30):
    """Ask for STATUS until the firmware answers: opening the port may have restarted the board."""
    end = time.time() + timeout
    while time.time() < end:
        write_all(fd, b"\nSTATUS\n")
        if lines.wait_for(("STATUS ",), 1):
            time.sleep(0.2)
            termios.tcflush(fd, termios.TCIFLUSH)
            lines.buf = b""
            return
    sys.exit("no answer from the board (is this firmware running on it?)")


def update(port, path):
    data = open(path, "rb").read()
    md5 = hashlib.md5(data).hexdigest()
    fd = open_port(port)
    lines = Lines(fd)
    wait_ready(fd, lines)
    write_all(fd, f"\nSERIALOTA {len(data)} {md5}\n".encode())
    reply = lines.wait_for(("SOTA READY", "SOTA ERR"), 20)
    if reply != "SOTA READY":
        sys.exit(f"board did not accept the update: {reply or 'no answer (is the firmware running?)'}")
    block = 4096
    start = time.time()
    for off in range(0, len(data), block):
        write_all(fd, data[off:off + block])
        reply = lines.wait_for(("SOTA ACK", "SOTA ERR"), 20)
        if not reply or not reply.startswith("SOTA ACK"):
            sys.exit(f"update failed at byte {off}: {reply or 'no answer'}")
        done = min(off + block, len(data))
        if (off // block) % 32 == 0 or done == len(data):
            print(f"  {done * 100 // len(data):3d}%  {done} / {len(data)} bytes", flush=True)
    reply = lines.wait_for(("SOTA OK", "SOTA ERR"), 30)
    if reply != "SOTA OK":
        sys.exit(f"update failed at the end: {reply or 'no answer'}")
    print(f"Update installed in {time.time() - start:.0f}s; the board is restarting.")


def command(port, cmd, seconds):
    fd = open_port(port)
    lines = Lines(fd)
    if cmd:
        wait_ready(fd, lines)
    write_all(fd, f"\n{cmd}\n".encode())
    end = time.time() + seconds
    while True:
        line = lines.next(end - time.time())
        if line is None:
            break
        print(line, flush=True)
        if cmd == "LOG" and line == "--- end ---":
            break


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    port, action = sys.argv[1], sys.argv[2]
    if action == "update":
        update(port, sys.argv[3])
    elif action == "cmd":
        command(port, sys.argv[3], float(sys.argv[4]) if len(sys.argv) > 4 else 5)
    elif action == "listen":
        command(port, "", float(sys.argv[3]))
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
