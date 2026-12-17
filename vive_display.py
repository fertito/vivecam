#!/usr/bin/env python3
"""Show a test pattern directly on an HTC Vive, without OpenVR/SteamVR.

    ./vive_display.py                 show the pattern until Ctrl+C
    ./vive_display.py --seconds 10    show it for 10 seconds

Asks Xorg to lease the headset's output (RandR 1.6), then drives the leased
output with kernel modesetting (KMS). The desktop stays on the other screens.
Closing the lease, even by a crash, gives the output back to Xorg.
Needs an Xorg session and only the standard library, libxcb and libxcb-randr.

On Windows (vive_display_win.py), the headset is instead a monitor of the
desktop, covered by a frameless window; SteamVR's Direct Display Mode must be
off for Windows to show that monitor (see vivecam_mode.py).
"""

import argparse
import ctypes as C
import mmap
import os
import select
import struct
import sys
import time

import vive_hid
from vive_platform import WINDOWS

if not WINDOWS:
    import fcntl

# ---------------------------------------------------------------- X11 lease


class Cookie(C.Structure):
    _fields_ = [("sequence", C.c_uint)]


class ScreenIterator(C.Structure):
    _fields_ = [("data", C.POINTER(C.c_uint32)), ("rem", C.c_int), ("index", C.c_int)]


class XLease:
    """Lease the Vive's connector and a free CRTC from the X server."""

    def __init__(self):
        self.xcb = C.CDLL("libxcb.so.1")
        self.randr = C.CDLL("libxcb-randr.so.0")
        self.libc = C.CDLL(None)
        self.libc.free.argtypes = [C.c_void_p]
        self.xcb.xcb_connect.restype = C.c_void_p
        self.conn = C.c_void_p(self.xcb.xcb_connect(None, None))
        if self.xcb.xcb_connection_has_error(self.conn):
            raise vive_hid.ViveError("cannot connect to Xorg; run this from the desktop session")
        self.xcb.xcb_get_setup.restype = C.c_void_p
        self.xcb.xcb_setup_roots_iterator.restype = ScreenIterator
        setup = C.c_void_p(self.xcb.xcb_get_setup(self.conn))
        self.root = self.xcb.xcb_setup_roots_iterator(setup).data[0]
        # Leases are only offered to clients that announce RandR 1.6.
        self._call(self.randr, "xcb_randr_query_version", C.c_uint32(1), C.c_uint32(6))

    def close(self):
        """Disconnect from Xorg. Close the Display first."""
        if self.conn:
            self.xcb.xcb_disconnect(self.conn)
            self.conn = None

    def _call(self, lib, name, *args):
        """Send a request and return its reply pointer (None on X error)."""
        request = getattr(lib, name)
        request.restype = Cookie
        cookie = request(self.conn, *args)
        get_reply = getattr(lib, name + "_reply")
        get_reply.restype = C.c_void_p
        error = C.c_void_p()
        reply = get_reply(self.conn, cookie, C.byref(error))
        if error:
            self.libc.free(error)
        return C.c_void_p(reply) if reply else None

    def _list(self, name, reply, ctype=C.c_uint32):
        data = getattr(self.randr, name)
        data.restype = C.POINTER(ctype)
        length = getattr(self.randr, name + "_length")
        return data(reply)[: length(reply)]

    def _edid_vendor(self, output):
        atom = self._call(self.xcb, "xcb_intern_atom", C.c_uint8(1), C.c_uint16(4), b"EDID")
        edid_atom = struct.unpack_from("<I", C.string_at(atom, 12), 8)[0]
        self.libc.free(atom)
        reply = self._call(
            self.randr, "xcb_randr_get_output_property", C.c_uint32(output),
            C.c_uint32(edid_atom), C.c_uint32(0), C.c_uint32(0), C.c_uint32(64),
            C.c_uint8(0), C.c_uint8(0),
        )
        if reply is None:
            return None
        edid = bytes(self._list("xcb_randr_get_output_property_data", reply, C.c_uint8))
        self.libc.free(reply)
        if len(edid) < 10:
            return None
        return vive_hid.decode_edid_vendor(int.from_bytes(edid[8:10], "big"))

    def _find(self):
        """Return (output, crtc) for the Vive, or None if it is not there."""
        resources = self._call(
            self.randr, "xcb_randr_get_screen_resources", C.c_uint32(self.root)
        )
        if resources is None:
            raise vive_hid.ViveError("Xorg did not return its screen resources")
        timestamp = struct.unpack_from("<I", C.string_at(resources, 16), 12)[0]
        outputs = self._list("xcb_randr_get_screen_resources_outputs", resources)
        self.libc.free(resources)
        for output in outputs:
            if self._edid_vendor(output) != "HVR":
                continue
            info = self._call(
                self.randr, "xcb_randr_get_output_info", C.c_uint32(output), C.c_uint32(timestamp)
            )
            if info is None:
                continue
            crtcs = self._list("xcb_randr_get_output_info_crtcs", info)
            self.libc.free(info)
            for crtc in crtcs:
                reply = self._call(
                    self.randr, "xcb_randr_get_crtc_info", C.c_uint32(crtc), C.c_uint32(timestamp)
                )
                if reply is None:
                    continue
                mode = struct.unpack_from("<I", C.string_at(reply, 24), 20)[0]
                self.libc.free(reply)
                if mode == 0:
                    return output, crtc
            raise vive_hid.ViveError("no free display pipe (CRTC) for the Vive")
        return None

    def acquire(self, timeout=10):
        """Return a DRM master file descriptor limited to the Vive."""
        deadline = time.monotonic() + timeout
        while (found := self._find()) is None:
            if time.monotonic() > deadline:
                raise vive_hid.ViveError(
                    "Xorg sees no Vive display. Check the HDMI cable, then run: "
                    "./vive_hid.py status"
                )
            time.sleep(0.5)
        output, crtc = found
        lease_id = self.xcb.xcb_generate_id(self.conn)
        reply = self._call(
            self.randr, "xcb_randr_create_lease", C.c_uint32(self.root), C.c_uint32(lease_id),
            C.c_uint16(1), C.c_uint16(1),
            C.byref(C.c_uint32(crtc)), C.byref(C.c_uint32(output)),
        )
        if reply is None:
            raise vive_hid.ViveError("Xorg refused the lease (is another program using the Vive?)")
        fds = self.randr.xcb_randr_create_lease_reply_fds
        fds.restype = C.POINTER(C.c_int)
        fd = fds(self.conn, reply)[0]
        self.libc.free(reply)
        os.set_inheritable(fd, False)
        return fd


# ------------------------------------------------------------ KMS (drm_mode.h)

MODE_INFO = "<I10H3I32s"  # struct drm_mode_modeinfo


class Display:
    """Scan out CPU-drawn buffers on the single leased connector.

    `pixels` is always safe to draw into. It is the visible buffer until
    enable_flip() adds a second one; after that, flip() shows what was drawn.
    """

    always_present = False  # what is drawn shows without flip() (Windows: True)

    def __init__(self, fd, size=None):
        self.fd = fd
        self.crtc, self.connector = self._resources()
        self.mode = self._pick_mode(size)
        fields = struct.unpack(MODE_INFO, self.mode)
        self.width, self.height = fields[1], fields[6]
        self.refresh = fields[0] * 1000 / (fields[4] * fields[9])

        self.fb, self.pixels = self._new_buffer()
        self.front = None  # the visible (fb, pixels) when flipping

    def _new_buffer(self):
        create = self._ioctl(0xB2, "<6IQ", self.height, self.width, 32, 0, 0, 0, 0)
        handle, self.pitch, size = create[4], create[5], create[6]
        fb = self._ioctl(0xAE, "<7I", 0, self.width, self.height, self.pitch, 32, 24, handle)[0]
        offset = self._ioctl(0xB3, "<IIQ", handle, 0, 0)[2]
        return fb, mmap.mmap(self.fd, size, offset=offset)

    def _ioctl(self, nr, fmt, *values):
        """Run the DRM_IOWR ioctl `nr` and return the updated struct fields."""
        buf = bytearray(struct.pack(fmt, *values))
        fcntl.ioctl(self.fd, (3 << 30) | (len(buf) << 16) | (ord("d") << 8) | nr, buf)
        return struct.unpack(fmt, buf)

    def _resources(self):
        fmt = "<4Q8I"
        counts = self._ioctl(0xA0, fmt, *[0] * 12)
        if counts[5] != 1 or counts[6] != 1:
            raise vive_hid.ViveError(f"unexpected lease: {counts[5]} CRTCs, {counts[6]} connectors")
        crtcs, connectors = (C.c_uint32 * 1)(), (C.c_uint32 * 1)()
        self._ioctl(
            0xA0, fmt, 0, C.addressof(crtcs), C.addressof(connectors), 0, 0, 1, 1, 0, 0, 0, 0, 0
        )
        return crtcs[0], connectors[0]

    def modes(self):
        """Return the connector's modes as raw drm_mode_modeinfo structs."""
        fmt = "<4Q12I"
        size = struct.calcsize(MODE_INFO)
        count = self._ioctl(0xA7, fmt, *[0] * 8, self.connector, *[0] * 7)[4]
        if not count:
            raise vive_hid.ViveError("the Vive reports no video mode")
        modes = C.create_string_buffer(size * count)
        self._ioctl(0xA7, fmt, 0, C.addressof(modes), 0, 0, count, 0, 0, 0, self.connector, *[0] * 7)
        return [modes.raw[i : i + size] for i in range(0, size * count, size)]

    def _pick_mode(self, size):
        """Return the mode of `size` ("WxH"), or the preferred one if size is None."""
        found = self.modes()
        if size is None:
            # DRM_MODE_TYPE_PREFERRED is bit 3 of the "type" field.
            return next((m for m in found if struct.unpack(MODE_INFO, m)[13] & 8), found[0])
        for mode in found:
            fields = struct.unpack(MODE_INFO, mode)
            if f"{fields[1]}x{fields[6]}" == size:
                return mode
        names = sorted({mode_name(m) for m in found})
        raise vive_hid.ViveError(f"the Vive has no {size} mode; it offers: {', '.join(names)}")

    def show(self):
        connector = C.c_uint32(self.connector)
        self._ioctl(
            0xA2, "<Q7I68s", C.addressof(connector), 1, self.crtc, self.fb, 0, 0, 0, 1, self.mode
        )

    def off(self):
        """Stop the video signal (disable the CRTC)."""
        self._ioctl(0xA2, "<Q7I68s", 0, 0, self.crtc, 0, 0, 0, 0, 0, bytes(68))

    def enable_flip(self):
        """Switch to double buffering. Call once, after show()."""
        self.front = self.fb, self.pixels
        self.fb, self.pixels = self._new_buffer()

    def flip(self):
        """Show `pixels` at the next refresh, wait for it, and swap buffers."""
        # DRM_MODE_PAGE_FLIP_EVENT = 1: the fd becomes readable once flipped.
        self._ioctl(0xB0, "<4IQ", self.crtc, self.fb, 1, 0, 0)
        if not select.select([self.fd], [], [], 1)[0]:
            raise vive_hid.ViveError("the Vive display stopped refreshing")
        os.read(self.fd, 1024)
        (self.fb, self.pixels), self.front = self.front, (self.fb, self.pixels)

    def vblank(self):
        """Return (frame counter, timestamp in ns) of the last refresh."""
        result = self._ioctl(0x3B, "<IIQq", self.crtc, 0, 0, 0)
        return result[2], result[3]

    def pump(self):
        """Nothing to do here (Windows: handles the window's messages)."""

    def close(self):
        self.pixels.close()
        if self.front:
            self.front[1].close()
        os.close(self.fd)  # ends the lease; the kernel frees the buffers


def mode_name(mode):
    fields = struct.unpack(MODE_INFO, mode)
    return f"{fields[1]}x{fields[6]}"


def power_on(on=True):
    """Ask the headset's mainboard to turn its display on (or off)."""
    device, _path = vive_hid.open_mainboard()
    try:
        vive_hid.set_feature(device, vive_hid.power_report(on))
    finally:
        device.close()


def power_off_quietly():
    """Turn the headset's screens off, ignoring errors (it may be unplugged).

    Call when done: once no image is sent, powered screens fill with noise.
    """
    try:
        power_on(False)
    except (vive_hid.ViveError, OSError):
        pass


def open_vive(size=None, timeout=10):
    """Turn the headset on and return (lease, display). Keep both while in use.

    `size` ("WxH") picks a video mode other than the headset's native one.
    """
    if WINDOWS:
        import vive_display_win
        return vive_display_win.open_vive(size, timeout)
    power_on()
    lease = XLease()
    try:
        return lease, Display(lease.acquire(timeout), size)
    except BaseException:
        lease.close()
        raise


# -------------------------------------------------------------- test pattern

LETTERS = {
    "L": ["#....", "#....", "#....", "#....", "#....", "#....", "#####"],
    "R": ["####.", "#...#", "#...#", "####.", "#.#..", "#..#.", "#...#"],
}


def draw_pattern(display):
    """Draw one grid per eye: red-tinted L on the left, blue-tinted R on the right."""
    width, height, pitch = display.width, display.height, display.pitch
    eye = width // 2
    image = bytearray(pitch * height)

    def rect(x, y, w, h, color):
        x0, y0, x1, y1 = max(x, 0), max(y, 0), min(x + w, width), min(y + h, height)
        row = color.to_bytes(4, "little") * (x1 - x0)
        for line in range(y0, y1):
            start = line * pitch + x0 * 4
            image[start : start + len(row)] = row

    for left, name, background, accent in (
        (0, "L", 0x200808, 0xC04040),
        (eye, "R", 0x080820, 0x4060C0),
    ):
        cx, cy = left + eye // 2, height // 2
        rect(left, 0, eye, height, background)
        for step in range(-600, 601, 100):
            if abs(step) < eye // 2:
                rect(cx + step - 1, 0, 2, height, 0x505050)
            rect(left, cy + step - 1, eye, 2, 0x505050)
        rect(cx - 2, cy - 300, 4, 600, 0xB0B0B0)
        rect(cx - 300, cy - 2, 600, 4, 0xB0B0B0)
        cell = 20
        for row, line in enumerate(LETTERS[name]):
            for col, dot in enumerate(line):
                if dot == "#":
                    rect(cx - 250 + col * cell, cy - 220 + row * cell, cell, cell, accent)
        for i, color in enumerate((0xB00000, 0x00B000, 0x0000B0, 0xB0B0B0)):
            rect(cx - 200 + i * 100, cy + 120, 100, 80, color)

    display.pixels[: len(image)] = bytes(image)


def restore_desktop():
    """Windows: undo what open_vive() changed in the desktop. Linux: nothing."""
    if WINDOWS:
        import vive_display_win
        vive_display_win.restore_desktop()


def main():
    parser = argparse.ArgumentParser(description="Show a test pattern directly on an HTC Vive.")
    parser.add_argument("--seconds", type=float, help="stop after this long (default: until Ctrl+C)")
    parser.add_argument("--restart", action="store_true",
                        help="after 3 s, stop the signal for 0.5 s and start it again")
    parser.add_argument("--mode", metavar="WxH", help="video mode, e.g. 640x480 (default: native)")
    args = parser.parse_args()
    display = None
    if WINDOWS:
        import vive_platform
        if running := vive_platform.steamvr_running():
            print(f"error: SteamVR is running ({', '.join(running)}). Close it first.",
                  file=sys.stderr)
            return 1
    try:
        _lease, display = open_vive(args.mode)
        draw_pattern(display)
        display.show()
        # Some headset states only light the screens once a signal is there.
        time.sleep(1)
        power_on()
        if args.restart:
            time.sleep(2)
            print("Restarting the signal.", flush=True)
            display.off()
            time.sleep(0.5)
            display.show()
            time.sleep(1)
            power_on()
        print(f"Showing {display.width}x{display.height} at {display.refresh:.2f} Hz. "
              "Ctrl+C to stop.", flush=True)

        status = vive_hid.open_status()  # read, or the headset restarts itself
        time.sleep(0.5)
        first = display.vblank()  # None on Windows
        start = time.monotonic()
        while args.seconds is None or time.monotonic() - start < args.seconds:
            time.sleep(0.1)
            display.pump()
            vive_hid.drain(status)
        if first:
            first_frame, first_time = first
            frame, stamp = display.vblank()
        if first and stamp > first_time:
            rate = (frame - first_frame) * 1e9 / (stamp - first_time)
            print(f"Measured refresh: {rate:.2f} Hz over {frame - first_frame} frames.")
    except (vive_hid.ViveError, OSError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print()
    finally:
        if display:
            display.close()
            power_off_quietly()
        restore_desktop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
