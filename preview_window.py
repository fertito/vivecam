#!/usr/bin/env python3
"""A small window showing images: X11 with libxcb only, or Windows with GDI only.

    ./preview_window.py             show /dev/video0 (Windows: camera 0) until closed

The window can be resized; the image keeps its proportions, black around it.
"""

import ctypes as C
import sys

import cv2
import numpy as np

from vive_platform import WINDOWS

XCB_COPY_FROM_PARENT = 0
XCB_WINDOW_CLASS_INPUT_OUTPUT = 1
XCB_CW_BACK_PIXEL = 0x2
XCB_CW_EVENT_MASK = 0x800
XCB_EVENT_MASK_STRUCTURE_NOTIFY = 0x20000
XCB_IMAGE_FORMAT_Z_PIXMAP = 2
XCB_PROP_MODE_REPLACE = 0
XCB_ATOM_ATOM = 4
XCB_ATOM_STRING = 31
XCB_ATOM_WM_NAME = 39
XCB_CONFIGURE_NOTIFY = 22
XCB_CLIENT_MESSAGE = 33
XCB_DESTROY_NOTIFY = 17


class ScreenIterator(C.Structure):
    _fields_ = [("data", C.c_void_p), ("rem", C.c_int), ("index", C.c_int)]


def letterbox(frame, canvas):
    """Scale a BGR image into the BGRA `canvas`, keeping its proportions."""
    h, w = canvas.shape[:2]
    fh, fw = frame.shape[:2]
    scale = min(w / fw, h / fh)
    sw, sh = max(1, int(fw * scale)), max(1, int(fh * scale))
    x0, y0 = (w - sw) // 2, (h - sh) // 2
    small = cv2.resize(frame, (sw, sh), interpolation=cv2.INTER_AREA)
    canvas[y0:y0 + sh, x0:x0 + sw] = cv2.cvtColor(small, cv2.COLOR_BGR2BGRA)


class WindowsPreview:
    """A Windows window that shows BGR images. closed becomes True when the user closes it.

    Keys typed in it count as typed in the terminal (vive_platform.Keyboard).
    """

    def __init__(self, title="vive_cam", width=320, height=240):
        import win_window
        self.window = win_window.Window(title, width=width, height=height)
        self.canvas = None

    @property
    def closed(self):
        return self.window.closed

    def show(self, frame):
        """Draw a BGR image, scaled to fit the window. Returns False once closed."""
        import win_window
        win_window.pump()
        if self.closed:
            return False
        w, h = max(self.window.width, 1), max(self.window.height, 1)
        if self.canvas is None or self.canvas.shape[:2] != (h, w):
            self.canvas = np.zeros((h, w, 4), np.uint8)
        letterbox(frame, self.canvas)
        return self.window.show(self.canvas, w, h)

    def close(self):
        self.window.close()


class X11Preview:
    """An X11 window that shows BGR images. closed becomes True when the user closes it."""

    def __init__(self, title="vive_cam", width=320, height=240):
        self.xcb = C.CDLL("libxcb.so.1")
        self.libc = C.CDLL(None)
        self.libc.free.argtypes = [C.c_void_p]
        x = self.xcb
        x.xcb_connect.restype = C.c_void_p
        x.xcb_get_setup.restype = C.c_void_p
        x.xcb_setup_roots_iterator.restype = ScreenIterator
        x.xcb_generate_id.restype = C.c_uint32
        x.xcb_poll_for_event.restype = C.c_void_p
        x.xcb_intern_atom_reply.restype = C.c_void_p

        self.conn = C.c_void_p(x.xcb_connect(None, None))
        if x.xcb_connection_has_error(self.conn):
            raise OSError("cannot connect to Xorg (no desktop session?)")
        screen = x.xcb_setup_roots_iterator(C.c_void_p(x.xcb_get_setup(self.conn))).data
        raw = C.string_at(screen, 40)
        root, black = (int.from_bytes(raw[o:o + 4], "little") for o in (0, 12))
        visual = int.from_bytes(raw[32:36], "little")
        self.depth = raw[38]
        if self.depth not in (24, 32):
            raise OSError(f"unsupported screen depth {self.depth}")

        self.width, self.height = width, height
        self.window = x.xcb_generate_id(self.conn)
        values = (C.c_uint32 * 2)(black, XCB_EVENT_MASK_STRUCTURE_NOTIFY)
        x.xcb_create_window(
            self.conn, C.c_uint8(XCB_COPY_FROM_PARENT), C.c_uint32(self.window),
            C.c_uint32(root), C.c_int16(0), C.c_int16(0), C.c_uint16(width),
            C.c_uint16(height), C.c_uint16(0), C.c_uint16(XCB_WINDOW_CLASS_INPUT_OUTPUT),
            C.c_uint32(visual), C.c_uint32(XCB_CW_BACK_PIXEL | XCB_CW_EVENT_MASK), values)
        title = title.encode()
        x.xcb_change_property(
            self.conn, C.c_uint8(XCB_PROP_MODE_REPLACE), C.c_uint32(self.window),
            C.c_uint32(XCB_ATOM_WM_NAME), C.c_uint32(XCB_ATOM_STRING), C.c_uint8(8),
            C.c_uint32(len(title)), title)
        # Ask the window manager for a message instead of killing us on close.
        self.protocols = self._atom(b"WM_PROTOCOLS")
        self.delete = self._atom(b"WM_DELETE_WINDOW")
        x.xcb_change_property(
            self.conn, C.c_uint8(XCB_PROP_MODE_REPLACE), C.c_uint32(self.window),
            C.c_uint32(self.protocols), C.c_uint32(XCB_ATOM_ATOM), C.c_uint8(32),
            C.c_uint32(1), C.byref(C.c_uint32(self.delete)))
        self.gc = x.xcb_generate_id(self.conn)
        x.xcb_create_gc(self.conn, C.c_uint32(self.gc), C.c_uint32(self.window),
                        C.c_uint32(0), None)
        x.xcb_map_window(self.conn, C.c_uint32(self.window))
        x.xcb_flush(self.conn)
        self.closed = False
        self.canvas = None

    def _atom(self, name):
        cookie = self.xcb.xcb_intern_atom(self.conn, C.c_uint8(0), C.c_uint16(len(name)), name)
        reply = self.xcb.xcb_intern_atom_reply(self.conn, C.c_uint(cookie), None)
        if not reply:
            raise OSError(f"Xorg did not return the atom {name.decode()}")
        atom = int.from_bytes(C.string_at(reply, 12)[8:12], "little")
        self.libc.free(reply)
        return atom

    def _events(self):
        """Handle pending window events: resize and close."""
        while not self.closed:
            event = self.xcb.xcb_poll_for_event(self.conn)
            if not event:
                if self.xcb.xcb_connection_has_error(self.conn):
                    self.closed = True
                return
            data = C.string_at(event, 32)
            self.libc.free(event)
            kind = data[0] & 0x7F
            if kind == XCB_CONFIGURE_NOTIFY:
                self.width = int.from_bytes(data[20:22], "little")
                self.height = int.from_bytes(data[22:24], "little")
            elif kind == XCB_CLIENT_MESSAGE:
                if int.from_bytes(data[12:16], "little") == self.delete:
                    self.close()
            elif kind == XCB_DESTROY_NOTIFY:
                self.closed = True

    def show(self, frame):
        """Draw a BGR image, scaled to fit the window. Returns False once closed."""
        self._events()
        if self.closed:
            return False
        w, h = max(self.width, 1), max(self.height, 1)
        if self.canvas is None or self.canvas.shape[:2] != (h, w):
            self.canvas = np.zeros((h, w, 4), np.uint8)
        letterbox(frame, self.canvas)
        # Requests are limited in size: send the image in bands of rows.
        rows = max(1, 60000 // w)
        for top in range(0, h, rows):
            band = np.ascontiguousarray(self.canvas[top:top + rows])
            self.xcb.xcb_put_image(
                self.conn, C.c_uint8(XCB_IMAGE_FORMAT_Z_PIXMAP), C.c_uint32(self.window),
                C.c_uint32(self.gc), C.c_uint16(w), C.c_uint16(band.shape[0]), C.c_int16(0),
                C.c_int16(top), C.c_uint8(0), C.c_uint8(self.depth), C.c_uint32(band.nbytes),
                band.ctypes.data_as(C.c_void_p))
        self.xcb.xcb_flush(self.conn)
        return True

    def close(self):
        if self.conn:
            if not self.closed:
                self.xcb.xcb_destroy_window(self.conn, C.c_uint32(self.window))
                self.xcb.xcb_flush(self.conn)
            self.xcb.xcb_disconnect(self.conn)
            self.conn = None
        self.closed = True


PreviewWindow = WindowsPreview if WINDOWS else X11Preview


def main():
    if WINDOWS:
        camera = cv2.VideoCapture(int(sys.argv[1]) if len(sys.argv) > 1 else 0, cv2.CAP_DSHOW)
    else:
        camera = cv2.VideoCapture(sys.argv[1] if len(sys.argv) > 1 else "/dev/video0",
                                  cv2.CAP_V4L2)
    window = PreviewWindow("preview test")
    try:
        while True:
            ok, frame = camera.read()
            if not ok or not window.show(frame):
                break
    except KeyboardInterrupt:
        pass
    finally:
        window.close()
        camera.release()
    return 0


if __name__ == "__main__":
    sys.exit(main())
