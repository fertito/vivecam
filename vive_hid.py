#!/usr/bin/env python3
"""Power a first-generation HTC Vive on/off over HID, without OpenVR/SteamVR.

    sudo ./vive_hid.py setup    install the udev rule (once)
    ./vive_hid.py on            turn the headset display on
    ./vive_hid.py on --wait     same, but wait for the headset to be plugged in
    ./vive_hid.py off           turn it off
    ./vive_hid.py status        show USB, HID and video state
    ./vive_hid.py imu           print raw IMU values until Ctrl+C

Linux: uses the kernel hidraw interface directly. Windows: uses hid.dll
(vive_hid_win.py); no setup is needed there. Only the standard library either way.
Packet layout from Monado (src/xrt/drivers/vive/vive_protocol.[ch], BSL-1.0).
"""

import argparse
import os
import struct
import subprocess
import sys
import time
from pathlib import Path

from vive_platform import WINDOWS

if WINDOWS:
    import vive_hid_win
else:
    import fcntl
    import select

MAINBOARD = (0x0BB4, 0x2C87)  # HTC: display power, IPD, proximity
LIGHTHOUSE = (0x28DE, 0x2000)  # Valve: IMU and lighthouse sensors
DEVICES = {MAINBOARD: "mainboard", LIGHTHOUSE: "IMU/lighthouse"}

SYSFS = Path("/sys")
RULES_PATH = Path("/etc/udev/rules.d/70-vive.rules")
# "uaccess" covers the user at the local seat; the plugdev group covers SSH.
# The file must sort before 73-seat-late.rules for uaccess to work.
RULES = "# HTC Vive (first generation): non-root HID access\n" + "".join(
    f'KERNEL=="hidraw*", ATTRS{{idVendor}}=="{vid:04x}", ATTRS{{idProduct}}=="{pid:04x}", '
    'MODE="0660", GROUP="plugdev", TAG+="uaccess"\n'
    for vid, pid in DEVICES
)

REPORT_SIZE = 64
REPORT_ID = 0x04
POWER_TYPE = 0x2978
INFO_TYPE = 0x2987
IMU_REPORT_ID = 0x20
IMU_SAMPLE = "<3h3hIB"  # accel x y z, gyro x y z, time (ticks), sequence number


class ViveError(Exception):
    pass


def power_report(on):
    """Build the 64-byte feature report that switches the display."""
    report = bytearray(REPORT_SIZE)
    struct.pack_into("<BHB", report, 0, REPORT_ID, POWER_TYPE, 56)
    report[4] = 0x01 if on else 0x00
    report[10] = 0x02
    report[12] = 0x01 if on else 0x00
    report[45] = 0x7A if on else 0x7C
    return report


def hid_feature_ioctl(nr, size):
    """_IOC(_IOC_READ | _IOC_WRITE, 'H', nr, size) from linux/hidraw.h."""
    return (3 << 30) | (size << 16) | (ord("H") << 8) | nr


class LinuxHid:
    """A hidraw node. read(timeout) returns one report, or None if none came."""

    def __init__(self, fd, path):
        self.fd, self.path = fd, path

    def fileno(self):
        return self.fd

    def read(self, timeout=0):
        if not select.select([self.fd], [], [], timeout)[0]:
            return None
        try:
            return os.read(self.fd, 64)
        except BlockingIOError:
            return None

    def set_feature(self, report):
        fcntl.ioctl(self.fd, hid_feature_ioctl(0x06, len(report)), report)

    def get_feature(self, report_id, size):
        buf = bytearray(size)
        buf[0] = report_id
        count = fcntl.ioctl(self.fd, hid_feature_ioctl(0x07, size), buf)
        return bytes(buf[:count])

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None


def set_feature(device, report):
    device.set_feature(report)


def get_feature(device, report_id, size=REPORT_SIZE):
    return device.get_feature(report_id, size)


def _open_linux(path, flags):
    try:
        return LinuxHid(os.open(path, flags | os.O_CLOEXEC), path)
    except PermissionError:
        raise ViveError(f"No permission to open {path}. Run: sudo ./vive_hid.py setup") from None


def _open_windows(path, read=True, write=True):
    try:
        return vive_hid_win.HidDevice(path, read, write)
    except PermissionError:
        raise ViveError(f"Windows refused access to {path} "
                        "(is another program holding it exclusively?)") from None


def _pick_windows(ids, minimum_input=0, minimum_feature=0):
    """On Windows: the interface-0 collection of `ids` with the largest reports
    meeting the minimums, as (path, input length, feature length), or None."""
    choices = [(path, inp, feat) for found, interface, path, inp, feat
               in vive_hid_win.find_devices(DEVICES)
               if found == ids and interface == 0
               and inp >= minimum_input and feat >= minimum_feature]
    return max(choices, key=lambda c: (c[2], c[1]) if minimum_feature else (c[1], c[2]),
               default=None)


def find_hidraw():
    """Return [((vid, pid), interface number, device path)] for Vive devices.

    On Windows, an interface can appear several times (one path per collection).
    """
    if WINDOWS:
        return [(ids, interface, path) for ids, interface, path, _i, _f
                in vive_hid_win.find_devices(DEVICES)]
    found = []
    for node in sorted(SYSFS.glob("class/hidraw/hidraw*")):
        try:
            hid_dir = (node / "device").resolve()
            uevent = (hid_dir / "uevent").read_text()
            fields = dict(l.split("=", 1) for l in uevent.splitlines() if "=" in l)
            _bus, vid, pid = (int(x, 16) for x in fields["HID_ID"].split(":"))
            if (vid, pid) not in DEVICES:
                continue
            interface = int((hid_dir.parent / "bInterfaceNumber").read_text(), 16)
        except (OSError, KeyError, ValueError):
            continue  # unplugged while scanning, or not a USB device
        found.append(((vid, pid), interface, f"/dev/{node.name}"))
    return found


def find_mainboard():
    if WINDOWS:
        # The collection that takes the 64-byte power and info reports.
        choice = _pick_windows(MAINBOARD, minimum_feature=REPORT_SIZE) or _pick_windows(MAINBOARD)
        return choice and choice[0]
    for ids, interface, path in find_hidraw():
        if ids == MAINBOARD and interface == 0:
            return path
    return None


def open_mainboard(wait=False):
    path = find_mainboard()
    if path is None and wait:
        print("Waiting for the Vive (Ctrl+C to stop)...", flush=True)
        while path is None:
            time.sleep(0.5)
            path = find_mainboard()
        time.sleep(1)  # let udev apply permissions
    if path is None:
        raise ViveError(
            "Vive mainboard (0bb4:2c87) not found.\n"
            "Check that the link box has its 12V power supply, that USB is connected "
            "to this computer,\nand that the headset cable is in the link box. "
            "Then run: ./vive_hid.py status"
        )
    if WINDOWS:
        return _open_windows(path), path
    return _open_linux(path, os.O_RDWR), path


def open_status():
    """Open the mainboard's status reports (non-blocking).

    Keep reading them with drain() while the headset is in use: left
    unread, the headset restarts itself about every 30 seconds.
    """
    if WINDOWS:
        choice = _pick_windows(MAINBOARD, minimum_input=1)
        if choice is None:
            raise ViveError("Vive mainboard (0bb4:2c87) not found")
        return _open_windows(choice[0], write=False)
    path = find_mainboard()
    if path is None:
        raise ViveError("Vive mainboard (0bb4:2c87) not found")
    return _open_linux(path, os.O_RDONLY | os.O_NONBLOCK)


def drain(device):
    """Read and discard every report waiting on `device`; return how many."""
    count = 0
    while device.read(0) is not None:
        count += 1
    return count


def open_imu():
    """Open the IMU (non-blocking) and start its reports."""
    start = bytearray([0x04, 0, 0, 0, 0])
    if WINDOWS:
        return _open_imu_windows(start)
    path = next((p for ids, i, p in find_hidraw() if ids == LIGHTHOUSE and i == 0), None)
    if path is None:
        raise ViveError("Vive IMU (28de:2000) not found. Run: ./vive_hid.py status")
    device = _open_linux(path, os.O_RDWR | os.O_NONBLOCK)
    # Without this request (as Monado and OpenHMD send it), the device stays silent.
    try:
        set_feature(device, start)
    except BaseException:
        device.close()
        raise
    return device


def _open_imu_windows(start):
    # The collection that carries the 52-byte IMU reports (ID 0x20).
    choice = _pick_windows(LIGHTHOUSE, minimum_input=52)
    if choice is None:
        raise ViveError("Vive IMU (28de:2000) not found. Run: vive_hid.py status")
    device = _open_windows(choice[0])
    try:
        if device.feature_length:
            device.set_feature(start)
        else:
            # The start request belongs to another collection of the same interface.
            other = _pick_windows(LIGHTHOUSE, minimum_feature=len(start))
            if other is None:
                raise ViveError("cannot start the Vive IMU: no collection takes report 4")
            sender = _open_windows(other[0], read=False)
            try:
                sender.set_feature(start)
            finally:
                sender.close()
    except BaseException:
        device.close()
        raise
    return device


def read_imu(device):
    """Return the newest sample waiting (see IMU_SAMPLE), or None.

    Each report holds the last 3 samples; the newest has the highest
    sequence number, which wraps at 256.
    """
    newest = None
    while True:
        data = device.read(0)
        if data is None:
            return newest
        if len(data) < 52 or data[0] != IMU_REPORT_ID:
            continue
        samples = [struct.unpack_from(IMU_SAMPLE, data, 1 + 17 * i) for i in range(3)]
        for sample in samples:
            if all((sample[7] - other[7]) & 0xFF < 128 for other in samples):
                newest = sample


def format_imu(sample):
    ax, ay, az, gx, gy, gz, _time, _seq = sample
    return f"acc {ax:6} {ay:6} {az:6}  gyro {gx:6} {gy:6} {gz:6}"


def decode_edid_vendor(value):
    return "".join(chr(ord("@") + ((value >> shift) & 0x1F)) for shift in (10, 5, 0))


def read_info(device):
    """Read the mainboard's description of its own display."""
    report = get_feature(device, REPORT_ID)
    if len(report) < 16:
        raise ViveError(f"short device info report ({len(report)} bytes)")
    _id, kind, length = struct.unpack_from("<BHB", report)
    if kind != INFO_TYPE or length != 60:
        raise ViveError(f"unexpected device info report: {report[:16].hex(' ')}")
    (vendor,) = struct.unpack_from(">H", report, 4)
    (product,) = struct.unpack_from("<H", report, 6)
    (firmware,) = struct.unpack_from("<I", report, 12)
    return decode_edid_vendor(vendor), product, firmware


def video_outputs():
    """Yield (connector, EDID vendor, first mode) for connected outputs."""
    if WINDOWS:
        import vive_display_win
        yield from vive_display_win.video_outputs()
        return
    for connector in sorted(SYSFS.glob("class/drm/card*-*")):
        try:
            if (connector / "status").read_text().strip() != "connected":
                continue
            edid = (connector / "edid").read_bytes()
            modes = (connector / "modes").read_text().split()
        except OSError:
            continue
        vendor = "?"
        if len(edid) >= 10:
            vendor = decode_edid_vendor(int.from_bytes(edid[8:10], "big"))
        yield connector.name, vendor, modes[0] if modes else "no mode"


def cmd_setup(_args):
    if WINDOWS:
        print("Nothing to install on Windows: the Vive's HID devices need no setup.")
        return
    if os.geteuid() != 0:
        raise ViveError("setup needs root. Run: sudo ./vive_hid.py setup")
    RULES_PATH.write_text(RULES)
    RULES_PATH.chmod(0o644)
    subprocess.run(["udevadm", "control", "--reload"], check=True)
    subprocess.run(
        ["udevadm", "trigger", "--action=add", "--subsystem-match=hidraw"], check=True
    )
    print(f"Installed {RULES_PATH}. No reboot needed.")


def cmd_power(args):
    on = args.command == "on"
    device, path = open_mainboard(wait=on and args.wait)
    try:
        set_feature(device, power_report(on))
    finally:
        device.close()
    print(f"Power {args.command} command accepted by {path}.")


def cmd_status(_args):
    nodes = find_hidraw()
    if not WINDOWS:
        if os.geteuid() == 0:
            print("Running as root: the access column says nothing about your normal user.")
        if not RULES_PATH.exists():
            print("udev rule not installed. Run: sudo ./vive_hid.py setup")
    print("HID:")
    for ids, interface, path in nodes:
        access = _windows_access(path) if WINDOWS else (
            "ok" if os.access(path, os.R_OK | os.W_OK) else "NO PERMISSION")
        print(f"  {path}  {ids[0]:04x}:{ids[1]:04x}  if{interface}  {DEVICES[ids]}  {access}")
    for ids, name in DEVICES.items():
        if not any(node[0] == ids for node in nodes):
            print(f"  {ids[0]:04x}:{ids[1]:04x} {name}: not found")

    if find_mainboard():
        try:
            device, _path = open_mainboard()
            try:
                vendor, product, firmware = read_info(device)
            finally:
                device.close()
            print(f"  display: {vendor} 0x{product:04x}, firmware {firmware}")
        except (OSError, ViveError) as error:
            print(f"  display info unavailable: {error}")

    print("Connected video outputs:")
    for name, vendor, mode in video_outputs():
        note = "  <- Vive" if vendor == "HVR" else ""
        print(f"  {name}  {vendor}  {mode}{note}")


def _windows_access(path):
    try:
        vive_hid_win.HidDevice(path).close()
        return "ok"
    except OSError as error:
        return f"cannot open ({error.strerror or error})"


def cmd_imu(_args):
    device = open_imu()
    try:
        print("Raw IMU values (acceleration: 8192 = 1 g). Ctrl+C to stop.")
        while True:
            sample = read_imu(device)
            if sample:
                print(f"\r{format_imu(sample)}", end="", flush=True)
            time.sleep(0.1)
    finally:
        device.close()
        print()


def main():
    parser = argparse.ArgumentParser(
        description="Control a first-generation HTC Vive over HID."
    )
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("setup", help="install the udev rule (needs root)").set_defaults(run=cmd_setup)
    on = commands.add_parser("on", help="turn the display on")
    on.add_argument("--wait", action="store_true", help="wait for the headset to be plugged in")
    on.set_defaults(run=cmd_power)
    commands.add_parser("off", help="turn the display off").set_defaults(run=cmd_power)
    commands.add_parser("status", help="show USB, HID and video state").set_defaults(run=cmd_status)
    commands.add_parser("imu", help="print raw IMU values").set_defaults(run=cmd_imu)
    args = parser.parse_args()
    try:
        args.run(args)
    except (ViveError, OSError, subprocess.CalledProcessError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    return 0


if __name__ == "__main__":
    sys.exit(main())
