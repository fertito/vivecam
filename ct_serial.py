#!/usr/bin/env python3
"""Send head angles to the ESP32 PPM bridge (ref/taranis_telem_udp.ino) over serial.

The packet is camtrack's (ref/ctppm.h), 12 bytes, little-endian:
    'C' 'T'  flags (bit 0 = valid)  seq  int16 yaw, pitch, roll (1/100 °)  crc16
crc16-CCITT (polynomial 0x1021, start 0xFFFF) over the first 10 bytes.
Signs: yaw + = right, pitch + = up, roll + = tilted right.

Like camtrack, nothing is sent until the device has said "CTPPM1": a port
that is something else (or nothing) never receives packets.

    ./ct_serial.py              send 0, 0, 0 to /dev/rfcomm0 and show what comes back
"""

import os
import select
import struct
import sys
import threading
import time
import tty

DEFAULT_PORT = "/dev/rfcomm0"
RATE_HZ = 50  # the PPM frame is 22.5 ms: ~44 frames/s
HELLO = b"CTPPM1"
HELLO_TIMEOUT = 2.0  # stop sending if the device has not greeted for this long


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else crc << 1
            crc &= 0xFFFF
    return crc


def centidegrees(angle):
    return max(-32768, min(32767, round(angle * 100)))


def packet(seq, valid, yaw=0.0, pitch=0.0, roll=0.0):
    body = struct.pack("<2sBBhhh", b"CT", 1 if valid else 0, seq & 0xFF,
                       centidegrees(yaw), centidegrees(pitch), centidegrees(roll))
    return body + struct.pack("<H", crc16(body))


class CtSerial:
    """Background sender to a serial port that may come and go.

    get_angles() must return (roll, pitch, yaw) in degrees, camtrack signs,
    or None while there is no valid measurement (sent as "not valid": the
    ESP32 then stops its PPM, and the radio sees the head tracker as lost).
    """

    def __init__(self, get_angles, port=DEFAULT_PORT, log=print, echo=None):
        self.get_angles = get_angles
        self.port = port
        self.log = log
        self.echo = echo  # called with each line received, if set
        self.device_status = None  # last "CTPPM1 ..." line, decoded
        self.nmea = {}  # sentence type ("GPGGA", ...) -> its latest line
        self.connected = False
        self.sent = 0
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start()
        return self

    def stop(self):
        self.stop_event.set()
        self.thread.join(timeout=2)

    def status(self):
        """Short text for a status line."""
        if not self.connected:
            return "ESP32 -"
        d = self.device_status
        if d is None:
            return "ESP32 waiting"
        ppm = {"1": "on", "0": "off"}.get(d.get("ppm"), "?")
        return f"ESP32 ppm {ppm} bad {d.get('bad', '?')}"

    def _run(self):
        error = None
        while not self.stop_event.is_set():
            fd = None
            try:
                if not os.path.exists(self.port):
                    raise OSError(f"{self.port} not present (Bluetooth not connected?)")
                fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                tty.setraw(fd)
                self.log(f"serial: {self.port} opened")
                error = None
                self.connected = True
                self._talk(fd)
            except OSError as failure:
                message = str(failure).splitlines()[0]
                if message != error:
                    self.log(f"serial: {message} (retrying every 2 s)")
                    error = message
            finally:
                self.connected = False
                self.device_status = None
                self.nmea = {}
                if fd is not None:
                    try:
                        os.close(fd)
                    except OSError:
                        pass
            self.stop_event.wait(2)

    def _talk(self, fd):
        pending = b""
        last_hello = None
        seq = 0
        next_send = time.monotonic()
        while not self.stop_event.is_set():
            timeout = max(0.0, next_send - time.monotonic())
            if select.select([fd], [], [], timeout)[0]:
                data = os.read(fd, 4096)
                if not data:
                    raise OSError(f"{self.port} closed")
                pending += data
                *lines, pending = pending.split(b"\n")
                pending = pending[-512:]  # never grow without a newline
                for line in lines:
                    line = line.strip(b"\r")
                    if line.startswith(HELLO):
                        last_hello = time.monotonic()
                        self.device_status = dict(
                            item.split("=", 1) for item in line.decode(errors="replace").split()[1:]
                            if "=" in item)
                    if line.startswith(b"$"):
                        text = line.decode(errors="replace")
                        self.nmea[text[1:].split(",", 1)[0]] = text
                    if self.echo and line:
                        self.echo(line.decode(errors="replace"))
            now = time.monotonic()
            if now < next_send:
                continue
            next_send = max(next_send + 1 / RATE_HZ, now)
            if last_hello is None or now - last_hello > HELLO_TIMEOUT:
                continue  # not (or no longer) a CTPPM1 device: send nothing
            angles = self.get_angles()
            if angles is None:
                data = packet(seq, False)
            else:
                roll, pitch, yaw = angles
                data = packet(seq, True, yaw, pitch, roll)
            try:
                os.write(fd, data)
                self.sent += 1
            except BlockingIOError:
                pass  # Bluetooth busy: drop this one, the next comes in 20 ms
            seq += 1


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_PORT
    link = CtSerial(lambda: (0.0, 0.0, 0.0), port, echo=print).start()
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        link.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
