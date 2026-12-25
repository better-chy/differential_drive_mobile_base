"""Send one CAN2 test request through a Waveshare USB-CAN-A on Linux."""

import argparse
import os
import select
import time


# As in the Waveshare Linux demo: variable-length protocol, 500 kbit/s,
# standard frames, no filters, normal mode, and automatic retry disabled.
SETTINGS = bytes((0x12, 0x03, 0x01)) + bytes(8) + bytes((0x00, 0x01)) + bytes(4)
CONFIG = b"\xaa\x55" + SETTINGS + bytes((sum(SETTINGS) & 0xff,))
REQUEST = bytes.fromhex("AA C2 21 03 11 22 55")  # 321#1122
REPLY = bytes.fromhex("AA C2 22 03 11 22 55")  # 322#1122


def packets(buffer):
    """Consume complete packets, leaving a partial packet for the next read."""
    while buffer:
        start = buffer.find(b"\xaa")
        if start == -1:
            buffer.clear()
            return
        del buffer[:start]
        if len(buffer) < 2:
            return
        flags = buffer[1]
        if flags == 0x55:
            size = 20  # Configuration/status packets.
        elif flags & 0xc0 == 0xc0 and flags & 0x0f <= 8:
            id_size = 4 if flags & 0x20 else 2
            data_size = 0 if flags & 0x10 else flags & 0x0f
            size = 3 + id_size + data_size
        else:
            del buffer[0]
            continue
        if len(buffer) < size:
            return
        if flags != 0x55 and buffer[size - 1] != 0x55:
            del buffer[0]
            continue
        packet = bytes(buffer[:size])
        del buffer[:size]
        yield packet


def test_echo(port):
    import termios

    with os.fdopen(os.open(port, os.O_RDWR | os.O_NOCTTY), "r+b", buffering=0) as serial:
        fd = serial.fileno()
        previous = termios.tcgetattr(fd)
        settings = termios.tcgetattr(fd)
        settings[:6] = [0, 0, termios.CS8 | termios.CLOCAL | termios.CREAD, 0,
                        termios.B2000000, termios.B2000000]
        settings[6][termios.VMIN] = 0
        settings[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSAFLUSH, settings)
        try:
            if serial.write(CONFIG) != len(CONFIG):
                raise OSError("incomplete adapter configuration write")
            termios.tcdrain(fd)
            time.sleep(0.1)
            if serial.write(REQUEST) != len(REQUEST):
                raise OSError("incomplete CAN request write")
            print("TX  321  [2]  11 22", flush=True)
            deadline = time.monotonic() + 3.0
            buffer = bytearray()
            while time.monotonic() < deadline:
                readable, _, _ = select.select([fd], [], [], max(0, deadline - time.monotonic()))
                if not readable:
                    break
                data = serial.read(256)
                if not data:
                    raise OSError("serial port disconnected")
                buffer.extend(data)
                if any(packet == REPLY for packet in packets(buffer)):
                    print("RX  322  [2]  11 22  PASS")
                    return 0
        finally:
            termios.tcsetattr(fd, termios.TCSANOW, previous)
    print("TIMEOUT: No 322#1122 reply within 3 seconds")
    return 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", default="/dev/ttyCH341USB0")
    args = parser.parse_args()
    try:
        raise SystemExit(test_echo(args.port))
    except OSError as error:
        parser.exit(2, f"{args.port}: {error}\n")
