"""Windows windows drawn with GDI only (no GUI toolkit), via ctypes.

Window(...)     a window showing a BGRA image (rows top to bottom)
take_keys()     keys typed while one of these windows had the focus, in the
                encoding of vive_platform.Keyboard

All windows live on the thread that created them; call pump() (or show())
often, or Windows marks them as not responding.
"""

import ctypes as C
from ctypes import wintypes as W

user32 = C.WinDLL("user32", use_last_error=True)
gdi32 = C.WinDLL("gdi32", use_last_error=True)
kernel32 = C.WinDLL("kernel32", use_last_error=True)

# Coordinates in physical pixels, whatever the scaling of each monitor.
try:
    user32.SetProcessDpiAwarenessContext(C.c_void_p(-4))  # PER_MONITOR_AWARE_V2
except AttributeError:
    pass

LRESULT = C.c_ssize_t
WNDPROC = C.WINFUNCTYPE(LRESULT, W.HWND, W.UINT, W.WPARAM, W.LPARAM)

WS_POPUP, WS_OVERLAPPEDWINDOW, WS_VISIBLE = 0x80000000, 0x00CF0000, 0x10000000
WS_EX_TOPMOST, WS_EX_TOOLWINDOW, WS_EX_NOACTIVATE = 0x8, 0x80, 0x08000000
SW_HIDE, SW_SHOWNOACTIVATE = 0, 4
WM_DESTROY, WM_SIZE, WM_PAINT, WM_CLOSE, WM_ERASEBKGND = 0x2, 0x5, 0xF, 0x10, 0x14
WM_SETCURSOR, WM_MOUSEACTIVATE, WM_KEYDOWN, WM_CHAR = 0x20, 0x21, 0x100, 0x102
MA_NOACTIVATE, HTCLIENT = 3, 1
PM_REMOVE = 1
CW_USEDEFAULT = -0x80000000
IDC_ARROW = 32512
BLACK_BRUSH = 4
SWP_NOACTIVATE, SWP_NOZORDER = 0x10, 0x4
ARROWS = {0x26: b"\x1b[A", 0x28: b"\x1b[B", 0x27: b"\x1b[C", 0x25: b"\x1b[D"}


class WNDCLASSEXW(C.Structure):
    _fields_ = [("cbSize", W.UINT), ("style", W.UINT), ("lpfnWndProc", WNDPROC),
                ("cbClsExtra", C.c_int), ("cbWndExtra", C.c_int), ("hInstance", W.HINSTANCE),
                ("hIcon", W.HICON), ("hCursor", W.HANDLE), ("hbrBackground", W.HBRUSH),
                ("lpszMenuName", W.LPCWSTR), ("lpszClassName", W.LPCWSTR), ("hIconSm", W.HICON)]


class BITMAPINFOHEADER(C.Structure):
    _fields_ = [("biSize", W.DWORD), ("biWidth", W.LONG), ("biHeight", W.LONG),
                ("biPlanes", W.WORD), ("biBitCount", W.WORD), ("biCompression", W.DWORD),
                ("biSizeImage", W.DWORD), ("biXPelsPerMeter", W.LONG),
                ("biYPelsPerMeter", W.LONG), ("biClrUsed", W.DWORD), ("biClrImportant", W.DWORD)]


user32.DefWindowProcW.argtypes = [W.HWND, W.UINT, W.WPARAM, W.LPARAM]
user32.DefWindowProcW.restype = LRESULT
user32.RegisterClassExW.argtypes = [C.POINTER(WNDCLASSEXW)]
user32.RegisterClassExW.restype = W.ATOM
user32.CreateWindowExW.argtypes = [W.DWORD, W.LPCWSTR, W.LPCWSTR, W.DWORD, C.c_int, C.c_int,
                                   C.c_int, C.c_int, W.HWND, W.HMENU, W.HINSTANCE, W.LPVOID]
user32.CreateWindowExW.restype = W.HWND
user32.DestroyWindow.argtypes = [W.HWND]
user32.ShowWindow.argtypes = [W.HWND, C.c_int]
user32.SetWindowPos.argtypes = [W.HWND, W.HWND, C.c_int, C.c_int, C.c_int, C.c_int, W.UINT]
user32.GetDC.argtypes = [W.HWND]
user32.GetDC.restype = W.HDC
user32.ReleaseDC.argtypes = [W.HWND, W.HDC]
user32.ValidateRect.argtypes = [W.HWND, C.c_void_p]
user32.GetClientRect.argtypes = [W.HWND, C.POINTER(W.RECT)]
user32.PeekMessageW.argtypes = [C.POINTER(W.MSG), W.HWND, W.UINT, W.UINT, W.UINT]
user32.TranslateMessage.argtypes = [C.POINTER(W.MSG)]
user32.DispatchMessageW.argtypes = [C.POINTER(W.MSG)]
user32.DispatchMessageW.restype = LRESULT
user32.LoadCursorW.argtypes = [W.HINSTANCE, C.c_void_p]
user32.LoadCursorW.restype = W.HANDLE
user32.SetCursor.argtypes = [W.HANDLE]
kernel32.GetModuleHandleW.argtypes = [W.LPCWSTR]
kernel32.GetModuleHandleW.restype = W.HMODULE
gdi32.GetStockObject.argtypes = [C.c_int]
gdi32.GetStockObject.restype = W.HGDIOBJ
gdi32.SetDIBitsToDevice.argtypes = [W.HDC, C.c_int, C.c_int, W.DWORD, W.DWORD, C.c_int, C.c_int,
                                    W.UINT, W.UINT, C.c_void_p, C.c_void_p, W.UINT]
gdi32.SetDIBitsToDevice.restype = C.c_int

_windows = {}  # hwnd -> Window
_keys = []


def take_keys():
    """Return and forget the keys typed in these windows."""
    keys = _keys[:]
    del _keys[:]
    return keys


@WNDPROC
def _window_proc(hwnd, message, wparam, lparam):
    window = _windows.get(hwnd)
    if window is not None:
        result = window._message(message, wparam, lparam)
        if result is not None:
            return result
    return user32.DefWindowProcW(hwnd, message, wparam, lparam)


_CLASS = "vivecam_window"
_registered = False


def _register():
    global _registered
    if _registered:
        return
    cls = WNDCLASSEXW()
    cls.cbSize = C.sizeof(cls)
    cls.lpfnWndProc = _window_proc
    cls.hInstance = kernel32.GetModuleHandleW(None)
    cls.hbrBackground = gdi32.GetStockObject(BLACK_BRUSH)
    cls.lpszClassName = _CLASS
    if not user32.RegisterClassExW(C.byref(cls)):
        raise C.WinError(C.get_last_error())
    _registered = True


def pump():
    """Handle the pending messages of every window of this thread."""
    msg = W.MSG()
    while user32.PeekMessageW(C.byref(msg), None, 0, 0, PM_REMOVE):
        user32.TranslateMessage(C.byref(msg))
        user32.DispatchMessageW(C.byref(msg))


class Window:
    """A window showing BGRA images.

    popup=True: no frame, always on top, never takes the keyboard focus,
    no mouse cursor over it, not in the taskbar (the headset's screen).
    Otherwise a normal resizable window (the preview). `closed` becomes True
    once the user closes it.
    """

    def __init__(self, title, x=None, y=None, width=640, height=480, popup=False):
        _register()
        self.popup = popup
        self.closed = False
        self.width, self.height = width, height
        self.image = None  # (pixels buffer, width, height, pitch) last shown
        if popup:
            style, ex_style = WS_POPUP, WS_EX_TOPMOST | WS_EX_TOOLWINDOW | WS_EX_NOACTIVATE
        else:
            style, ex_style = WS_OVERLAPPEDWINDOW, 0
        if x is None:
            x = y = CW_USEDEFAULT
        self.cursor = None if popup else user32.LoadCursorW(None, C.c_void_p(IDC_ARROW))
        self.hwnd = user32.CreateWindowExW(ex_style, _CLASS, title, style, x, y, width, height,
                                           None, None, kernel32.GetModuleHandleW(None), None)
        if not self.hwnd:
            raise C.WinError(C.get_last_error())
        _windows[self.hwnd] = self
        # Shown without activation: the keyboard focus stays in the terminal.
        user32.ShowWindow(self.hwnd, SW_SHOWNOACTIVATE)
        self._update_size()
        pump()

    def _update_size(self):
        rect = W.RECT()
        if user32.GetClientRect(self.hwnd, C.byref(rect)):
            self.width, self.height = rect.right - rect.left, rect.bottom - rect.top

    def _message(self, message, wparam, lparam):
        if message == WM_SIZE:
            self.width, self.height = lparam & 0xFFFF, (lparam >> 16) & 0xFFFF
        elif message == WM_ERASEBKGND:
            return 1  # the image covers everything: no flicker
        elif message == WM_PAINT:
            self._blit()
            user32.ValidateRect(self.hwnd, None)
            return 0
        elif message == WM_SETCURSOR and (lparam & 0xFFFF) == HTCLIENT:
            user32.SetCursor(self.cursor)
            return 1
        elif message == WM_MOUSEACTIVATE and self.popup:
            return MA_NOACTIVATE
        elif message == WM_KEYDOWN and wparam in ARROWS:
            _keys.append(ARROWS[wparam])
        elif message == WM_CHAR:
            key = chr(wparam).lower().encode("ascii", "ignore")
            if key and key >= b" ":
                _keys.append(key)
        elif message == WM_CLOSE:
            self.close()
            return 0
        elif message == WM_DESTROY:
            self.closed = True
            _windows.pop(self.hwnd, None)
        return None

    def move(self, x, y, width, height):
        user32.SetWindowPos(self.hwnd, None, x, y, width, height, SWP_NOACTIVATE | SWP_NOZORDER)
        self._update_size()

    def show(self, pixels, width, height, pitch=None):
        """Draw a BGRA image (any buffer: bytearray, numpy array...) at the top left."""
        pump()
        if self.closed:
            return False
        self.image = (pixels, width, height, pitch or width * 4)
        self._blit()
        return True

    def _blit(self):
        if self.image is None or self.closed:
            return
        pixels, width, height, pitch = self.image
        header = BITMAPINFOHEADER()
        header.biSize = C.sizeof(header)
        header.biWidth = pitch // 4  # GDI rows have no padding of their own
        header.biHeight = -height  # negative: the first row is the top
        header.biPlanes, header.biBitCount = 1, 32
        buffer = (C.c_char * (pitch * height)).from_buffer(pixels)
        dc = user32.GetDC(self.hwnd)
        try:
            gdi32.SetDIBitsToDevice(dc, 0, 0, width, height, 0, 0, 0, height,
                                    buffer, C.byref(header), 0)
        finally:
            user32.ReleaseDC(self.hwnd, dc)

    def hide(self):
        user32.ShowWindow(self.hwnd, SW_HIDE)

    def unhide(self):
        user32.ShowWindow(self.hwnd, SW_SHOWNOACTIVATE)

    def close(self):
        if not self.closed:
            self.closed = True
            user32.DestroyWindow(self.hwnd)
            _windows.pop(self.hwnd, None)
            pump()
