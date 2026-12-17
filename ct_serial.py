#!/usr/bin/env python3
"""Send head angles to the ESP32 PPM bridge (ref/taranis_telem_udp.ino) over serial.

The packet is camtrack's (ref/ctppm.h), 12 bytes, little-endian:
    'C' 'T'  flags (bit 0 = valid)  seq  int16 yaw, pitch, roll (1/100 °)  crc16
crc16-CCITT (polynomial 0x1021, start 0xFFFF) over the first 10 bytes.
Signs: yaw + = right, pitch + = up, roll + = tilted right.

Like camtrack, nothing is sent until the device has said "CTPPM1": a port
that is something else (or nothing) never receives packets.

    ./ct_serial.py              send 0, 0, 0 to /dev/rfcomm0 and show what comes back
    python ct_serial.py COM7    Windows: the same on COM7 (default: auto)

On Windows the ESP32 is a Bluetooth "serial over Bluetooth" COM port. With
the port "auto", every COM port is opened in turn and listened to (nothing
is sent) until one says CTPPM1.
"""

import os
import struct
import sys
import threading
import time

from vive_platform import WINDOWS

if WINDOWS:
    import ctypes as C
    import winreg
    from ctypes import wintypes as W
else:
    import select
    import tty

DEFAULT_PORT = "auto" if WINDOWS else "/dev/rfcomm0"
SCAN_LISTEN = 3.0  # "auto": seconds to wait for CTPPM1 on each port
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


class PosixPort:
    """A tty in raw mode, non-blocking."""

    def __init__(self, path):
        if not os.path.exists(path):
            raise OSError(f"{path} not present (Bluetooth not connected?)")
        self.path = path
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            tty.setraw(self.fd)
        except BaseException:
            os.close(self.fd)
            raise

    def wait(self, timeout):
        """True if data can be read within `timeout` seconds."""
        return bool(select.select([self.fd], [], [], timeout)[0])

    def read(self):
        data = os.read(self.fd, 4096)
        if not data:
            raise OSError(f"{self.path} closed")
        return data

    def write(self, data):
        os.write(self.fd, data)  # BlockingIOError if busy

    def close(self):
        try:
            os.close(self.fd)
        except OSError:
            pass


if WINDOWS:
    kernel32 = C.WinDLL("kernel32", use_last_error=True)
    kernel32.CreateFileW.argtypes = [W.LPCWSTR, W.DWORD, W.DWORD, C.c_void_p, W.DWORD,
                                     W.DWORD, W.HANDLE]
    kernel32.CreateFileW.restype = W.HANDLE
    for _name in ("GetCommState", "SetCommState", "SetCommTimeouts", "ClearCommError",
                  "CloseHandle"):
        getattr(kernel32, _name).argtypes = [W.HANDLE] + (
            [C.c_void_p] * (2 if _name == "ClearCommError" else
                            0 if _name == "CloseHandle" else 1))
    kernel32.BuildCommDCBW.argtypes = [W.LPCWSTR, C.c_void_p]
    kernel32.ReadFile.argtypes = [W.HANDLE, C.c_void_p, W.DWORD, C.POINTER(W.DWORD), C.c_void_p]
    kernel32.WriteFile.argtypes = [W.HANDLE, C.c_void_p, W.DWORD, C.POINTER(W.DWORD), C.c_void_p]


def list_ports():
    """Windows: the COM ports, e.g. ["COM3", "COM7"]."""
    try:
        key = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM")
    except OSError:
        return []
    ports = []
    with key:
        index = 0
        while True:
            try:
                ports.append(str(winreg.EnumValue(key, index)[1]))
            except OSError:
                break
            index += 1
    return sorted(set(ports), key=lambda p: (len(p), p))


class WindowsPort:
    """A COM port: 8N1, no flow control, reads that never wait."""

    def __init__(self, name):
        self.path = name
        # Opening a Bluetooth port connects to the device: it can take seconds.
        self.handle = kernel32.CreateFileW("\\\\.\\" + name, 0xC0000000, 0, None, 3, 0, None)
        if self.handle == W.HANDLE(-1).value:
            raise OSError(f"{name}: {C.FormatError(C.get_last_error()).strip()}")
        try:
            dcb = C.create_string_buffer(28)  # struct DCB
            C.c_uint32.from_buffer(dcb).value = 28
            if not (kernel32.GetCommState(self.handle, dcb)
                    and kernel32.BuildCommDCBW(
                        "baud=115200 parity=N data=8 stop=1 xon=off odsr=off octs=off "
                        "dtr=on rts=on", dcb)
                    and kernel32.SetCommState(self.handle, dcb)):
                raise OSError(f"{name}: cannot configure the port")
            # ReadFile returns at once with what is there; WriteFile gives up after 20 ms.
            timeouts = (W.DWORD * 5)(0xFFFFFFFF, 0, 0, 0, 20)
            kernel32.SetCommTimeouts(self.handle, timeouts)
        except BaseException:
            kernel32.CloseHandle(self.handle)
            raise

    def _waiting(self):
        errors, status = W.DWORD(), (W.DWORD * 3)()  # COMSTAT: flags, cbInQue, cbOutQue
        if not kernel32.ClearCommError(self.handle, C.byref(errors), status):
            raise OSError(f"{self.path} closed")
        return status[1]

    def wait(self, timeout):
        deadline = time.monotonic() + timeout
        while not self._waiting():
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.002)
        return True

    def read(self):
        size = min(max(self._waiting(), 1), 4096)
        buf, count = C.create_string_buffer(size), W.DWORD()
        if not kernel32.ReadFile(self.handle, buf, size, C.byref(count), None):
            raise OSError(f"{self.path} closed")
        return buf.raw[:count.value]

    def write(self, data):
        count = W.DWORD()
        if not kernel32.WriteFile(self.handle, data, len(data), C.byref(count), None):
            raise OSError(f"{self.path} closed")
        if count.value < len(data):
            raise BlockingIOError  # Bluetooth busy

    def close(self):
        kernel32.CloseHandle(self.handle)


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

    def _open(self, port):
        return WindowsPort(port) if WINDOWS else PosixPort(port)

    def _run(self):
        if self.port == "auto":
            return self._scan()
        error = None
        while not self.stop_event.is_set():
            link = None
            try:
                link = self._open(self.port)
                self.log(f"serial: {self.port} opened")
                error = None
                self.connected = True
                self._talk(link)
            except OSError as failure:
                message = str(failure).splitlines()[0]
                if message != error:
                    self.log(f"serial: {message} (retrying every 2 s)")
                    error = message
            finally:
                self._disconnected(link)
            self.stop_event.wait(2)

    def _disconnected(self, link):
        self.connected = False
        self.device_status = None
        self.nmea = {}
        if link is not None:
            link.close()

    def _scan(self):
        """Windows, port "auto": find the COM port that says CTPPM1, and stay on it."""
        self.found, reported = None, None
        while not self.stop_event.is_set():
            ports = list_ports()
            found = self.found
            if found in ports:  # the last good port first
                ports.remove(found)
                ports.insert(0, found)
            for port in ports:
                if self.stop_event.is_set():
                    return
                link = None
                try:
                    link = self._open(port)
                    self._talk(link, listen=SCAN_LISTEN, name=port)
                except OSError as failure:
                    if port == self.found:
                        self.log(f"serial: {port}: {str(failure).splitlines()[0]}")
                finally:
                    self._disconnected(link)
            summary = ", ".join(ports) or "no COM port"
            if summary != reported and not self.stop_event.is_set():
                self.log(f"serial: no CTPPM1 device on {summary} (searching every 2 s)")
                reported = summary
            self.stop_event.wait(2)

    def _talk(self, link, listen=None, name=None):
        """Exchange with the device until it fails. With `listen`: give up
        (return False) if it has not said CTPPM1 within that many seconds."""
        pending = b""
        last_hello = None
        seq = 0
        opened = next_send = time.monotonic()
        while not self.stop_event.is_set():
            if listen and last_hello is None and time.monotonic() - opened > listen:
                return False
            timeout = max(0.0, next_send - time.monotonic())
            if link.wait(timeout):
                data = link.read()
                pending += data
                *lines, pending = pending.split(b"\n")
                pending = pending[-512:]  # never grow without a newline
                for line in lines:
                    line = line.strip(b"\r")
                    if line.startswith(HELLO):
                        if last_hello is None and name:
                            self.log(f"serial: ESP32 found on {name}")
                            self.found, self.connected = name, True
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
                link.write(data)
                self.sent += 1
            except BlockingIOError:
                pass  # Bluetooth busy: drop this one, the next comes in 20 ms
            seq += 1
        return last_hello is not None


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
