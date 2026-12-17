"""The Vive's screens on Windows: a borderless window on the headset's monitor.

Linux leases the headset's output from Xorg; Windows has no such lease for a
program like this one. Instead the headset must be a normal monitor of the
desktop ("extended mode"), and a frameless, always-on-top window covers it.

SteamVR's Direct Display Mode (its default) hides the headset from the
desktop, and then this module cannot find it. That is SteamVR's setting,
switched in SteamVR itself; vivecam never changes it (see vivecam_mode.py).

If the headset is connected but not part of the desktop, open_vive() extends
the desktop to it, and restore_desktop() takes it off again at the end.
"""

import ctypes as C
import time
from ctypes import wintypes as W

import vive_hid
import win_window

user32 = C.WinDLL("user32", use_last_error=True)
dwmapi = C.WinDLL("dwmapi")

QDC_ALL_PATHS = 0x1
DISPLAYCONFIG_PATH_ACTIVE = 0x1
GET_SOURCE_NAME, GET_TARGET_NAME = 1, 2
SDC_TOPOLOGY_EXTEND, SDC_APPLY = 0x4, 0x80
ENUM_CURRENT_SETTINGS = -1
DM_POSITION, DM_PELSWIDTH, DM_PELSHEIGHT = 0x20, 0x80000, 0x100000
CDS_UPDATEREGISTRY, CDS_NORESET = 0x1, 0x10000000


class LUID(C.Structure):
    _fields_ = [("LowPart", W.DWORD), ("HighPart", W.LONG)]


class PATH_SOURCE(C.Structure):
    _fields_ = [("adapterId", LUID), ("id", C.c_uint32), ("modeInfoIdx", C.c_uint32),
                ("statusFlags", C.c_uint32)]


class PATH_TARGET(C.Structure):
    _fields_ = [("adapterId", LUID), ("id", C.c_uint32), ("modeInfoIdx", C.c_uint32),
                ("outputTechnology", C.c_uint32), ("rotation", C.c_uint32),
                ("scaling", C.c_uint32), ("refreshNumerator", C.c_uint32),
                ("refreshDenominator", C.c_uint32), ("scanLineOrdering", C.c_uint32),
                ("targetAvailable", W.BOOL), ("statusFlags", C.c_uint32)]


class PATH_INFO(C.Structure):
    _fields_ = [("sourceInfo", PATH_SOURCE), ("targetInfo", PATH_TARGET), ("flags", C.c_uint32)]


class MODE_INFO(C.Structure):
    _fields_ = [("raw", C.c_byte * 64)]  # not looked at


class INFO_HEADER(C.Structure):
    _fields_ = [("type", C.c_uint32), ("size", C.c_uint32), ("adapterId", LUID),
                ("id", C.c_uint32)]


class TARGET_NAME(C.Structure):
    _fields_ = [("header", INFO_HEADER), ("flags", C.c_uint32),
                ("outputTechnology", C.c_uint32), ("edidManufactureId", C.c_uint16),
                ("edidProductCodeId", C.c_uint16), ("connectorInstance", C.c_uint32),
                ("monitorFriendlyDeviceName", W.WCHAR * 64), ("monitorDevicePath", W.WCHAR * 128)]


class SOURCE_NAME(C.Structure):
    _fields_ = [("header", INFO_HEADER), ("viewGdiDeviceName", W.WCHAR * 32)]


class DEVMODEW(C.Structure):
    _fields_ = [("dmDeviceName", W.WCHAR * 32), ("dmSpecVersion", W.WORD),
                ("dmDriverVersion", W.WORD), ("dmSize", W.WORD), ("dmDriverExtra", W.WORD),
                ("dmFields", W.DWORD), ("dmPositionX", W.LONG), ("dmPositionY", W.LONG),
                ("dmDisplayOrientation", W.DWORD), ("dmDisplayFixedOutput", W.DWORD),
                ("dmColor", C.c_short), ("dmDuplex", C.c_short), ("dmYResolution", C.c_short),
                ("dmTTOption", C.c_short), ("dmCollate", C.c_short),
                ("dmFormName", W.WCHAR * 32), ("dmLogPixels", W.WORD),
                ("dmBitsPerPel", W.DWORD), ("dmPelsWidth", W.DWORD), ("dmPelsHeight", W.DWORD),
                ("dmDisplayFlags", W.DWORD), ("dmDisplayFrequency", W.DWORD),
                ("dmICMMethod", W.DWORD), ("dmICMIntent", W.DWORD), ("dmMediaType", W.DWORD),
                ("dmDitherType", W.DWORD), ("dmReserved1", W.DWORD), ("dmReserved2", W.DWORD),
                ("dmPanningWidth", W.DWORD), ("dmPanningHeight", W.DWORD)]


assert C.sizeof(PATH_INFO) == 72 and C.sizeof(DEVMODEW) == 220

user32.GetDisplayConfigBufferSizes.argtypes = [C.c_uint32, C.POINTER(C.c_uint32),
                                               C.POINTER(C.c_uint32)]
user32.QueryDisplayConfig.argtypes = [C.c_uint32, C.POINTER(C.c_uint32), C.c_void_p,
                                      C.POINTER(C.c_uint32), C.c_void_p, C.c_void_p]
user32.DisplayConfigGetDeviceInfo.argtypes = [C.c_void_p]
user32.SetDisplayConfig.argtypes = [C.c_uint32, C.c_void_p, C.c_uint32, C.c_void_p, C.c_uint32]
user32.EnumDisplaySettingsW.argtypes = [W.LPCWSTR, W.DWORD, C.POINTER(DEVMODEW)]
user32.ChangeDisplaySettingsExW.argtypes = [W.LPCWSTR, C.c_void_p, W.HWND, W.DWORD, C.c_void_p]
user32.ChangeDisplaySettingsExW.restype = W.LONG


class Monitor:
    """A monitor Windows knows of. `active`: part of the desktop.

    When active: gdi_name (\\\\.\\DISPLAYn), x, y, width, height (physical
    pixels, desktop coordinates) and refresh (Hz).
    """

    def __init__(self, name, path, vendor, active):
        self.name, self.path, self.vendor, self.active = name, path, vendor, active
        self.gdi_name = None
        self.x = self.y = self.width = self.height = self.refresh = 0

    @property
    def is_vive(self):
        return self.vendor == "HVR"

    def __str__(self):
        where = (f"{self.width}x{self.height} at ({self.x}, {self.y}), {self.refresh} Hz"
                 if self.active else "connected, not on the desktop")
        return f"{self.name or '?'} [{self.vendor}]  {where}"


def _vendor(target):
    # The device path holds the EDID's PNP ID: \\?\DISPLAY#HVR0AA9#...
    parts = target.monitorDevicePath.split("#")
    if len(parts) > 1 and len(parts[1]) >= 3:
        return parts[1][:3].upper()
    value = target.edidManufactureId
    return vive_hid.decode_edid_vendor(((value & 0xFF) << 8) | (value >> 8))


def monitors():
    """Return every connected monitor (a Monitor each), active or not."""
    paths_n, modes_n = C.c_uint32(), C.c_uint32()
    for _attempt in range(5):  # the configuration may change between the two calls
        if user32.GetDisplayConfigBufferSizes(QDC_ALL_PATHS, C.byref(paths_n), C.byref(modes_n)):
            return []
        paths = (PATH_INFO * paths_n.value)()
        modes = (MODE_INFO * modes_n.value)()
        result = user32.QueryDisplayConfig(QDC_ALL_PATHS, C.byref(paths_n), paths,
                                           C.byref(modes_n), modes, None)
        if result == 0:
            break
        if result != 122:  # ERROR_INSUFFICIENT_BUFFER
            return []
    else:
        return []

    found = {}
    for path in paths[: paths_n.value]:
        target = path.targetInfo
        if not target.targetAvailable:
            continue
        key = (target.adapterId.LowPart, target.adapterId.HighPart, target.id)
        name = TARGET_NAME()
        name.header.type, name.header.size = GET_TARGET_NAME, C.sizeof(name)
        name.header.adapterId, name.header.id = target.adapterId, target.id
        if user32.DisplayConfigGetDeviceInfo(C.byref(name)):
            continue
        active = bool(path.flags & DISPLAYCONFIG_PATH_ACTIVE)
        monitor = found.get(key)
        if monitor is None:
            monitor = found[key] = Monitor(name.monitorFriendlyDeviceName,
                                           name.monitorDevicePath, _vendor(name), False)
        if active and not monitor.active:
            monitor.active = True
            source = SOURCE_NAME()
            source.header.type, source.header.size = GET_SOURCE_NAME, C.sizeof(source)
            source.header.adapterId = path.sourceInfo.adapterId
            source.header.id = path.sourceInfo.id
            if user32.DisplayConfigGetDeviceInfo(C.byref(source)) == 0:
                monitor.gdi_name = source.viewGdiDeviceName
                _read_position(monitor)
    return list(found.values())


def _read_position(monitor):
    mode = DEVMODEW()
    mode.dmSize = C.sizeof(mode)
    if user32.EnumDisplaySettingsW(monitor.gdi_name, ENUM_CURRENT_SETTINGS, C.byref(mode)):
        monitor.x, monitor.y = mode.dmPositionX, mode.dmPositionY
        monitor.width, monitor.height = mode.dmPelsWidth, mode.dmPelsHeight
        monitor.refresh = mode.dmDisplayFrequency


def find_vive():
    """Return the Vive's Monitor, or None if Windows does not show it."""
    return next((m for m in monitors() if m.is_vive), None)


def video_outputs():
    """Yield (name, EDID vendor, mode) like vive_hid.video_outputs() on Linux."""
    for monitor in monitors():
        mode = f"{monitor.width}x{monitor.height}" if monitor.active else "not on the desktop"
        yield monitor.name or monitor.path, monitor.vendor, mode


# ----------------------------------------------------- desktop on and off

_extended_by_us = False


def extend_desktop():
    """Extend the desktop to every connected monitor (as Win+P, Extend)."""
    global _extended_by_us
    if user32.SetDisplayConfig(0, None, 0, None, SDC_TOPOLOGY_EXTEND | SDC_APPLY):
        raise vive_hid.ViveError("Windows refused to extend the desktop to the Vive")
    _extended_by_us = True


def remove_from_desktop(monitor):
    """Take one monitor off the desktop; the others stay as they are."""
    mode = DEVMODEW()
    mode.dmSize = C.sizeof(mode)
    mode.dmFields = DM_POSITION | DM_PELSWIDTH | DM_PELSHEIGHT  # all zero: detach
    result = user32.ChangeDisplaySettingsExW(monitor.gdi_name, C.byref(mode), None,
                                             CDS_UPDATEREGISTRY | CDS_NORESET, None)
    if result == 0:
        result = user32.ChangeDisplaySettingsExW(None, None, None, 0, None)
    if result != 0:
        raise vive_hid.ViveError(f"Windows refused to take the Vive off the desktop ({result})")


def restore_desktop():
    """If open_vive() extended the desktop to the Vive, take the Vive off it again."""
    global _extended_by_us
    if not _extended_by_us:
        return
    _extended_by_us = False
    vive = find_vive()
    if vive and vive.active:
        try:
            remove_from_desktop(vive)
        except vive_hid.ViveError:
            pass


HIDDEN_HELP = (
    "Windows does not show the Vive as a monitor. Either its HDMI (or the link box) "
    "is not connected, or SteamVR's Direct Display Mode hides it. "
    "Run: vivecam_mode.py vivecam")


# ------------------------------------------------------------------ display

class Display:
    """A frameless window covering the Vive's monitor, drawn from `pixels`.

    Same interface as the Linux Display: draw into `pixels` (BGRA rows of
    `pitch` bytes), show() once, then flip() for each new image. On Windows
    every image must be flipped (always_present), with or without
    enable_flip(); enable_flip() adds the wait for the compositor's refresh.
    """

    always_present = True

    def __init__(self, monitor):
        self.monitor = monitor
        self.width, self.height = monitor.width, monitor.height
        self.refresh = monitor.refresh
        self.pitch = self.width * 4
        self.pixels = bytearray(self.pitch * self.height)
        self.vsync = False
        self.window = None

    def show(self):
        if self.window is None:
            m = self.monitor
            self.window = win_window.Window("vive_cam: headset", m.x, m.y, m.width, m.height,
                                            popup=True)
        else:
            self.window.unhide()
        self._present()

    def _present(self):
        if self.window is None or self.window.closed:
            raise vive_hid.ViveError("the headset window was closed")
        self.window.show(self.pixels, self.width, self.height, self.pitch)

    def off(self):
        if self.window:
            self.window.hide()

    def enable_flip(self):
        self.vsync = True

    def flip(self):
        self._present()
        if self.vsync:
            dwmapi.DwmFlush()  # returns at the compositor's next refresh

    def pump(self):
        win_window.pump()

    def vblank(self):
        return None  # not available through GDI

    def close(self):
        if self.window:
            self.window.close()
            self.window = None


class NoLease:
    """Stands in for the Linux XLease: nothing to give back here."""

    def close(self):
        pass


def open_vive(size=None, timeout=10):
    """Turn the headset on and return (lease, display), as on Linux."""
    if size is not None:
        raise vive_hid.ViveError("--mode is not available on Windows: the headset "
                                 "uses the mode Windows gives its monitor")
    from vive_display import power_on
    power_on()
    deadline = time.monotonic() + timeout
    while True:
        vive = find_vive()
        if vive and vive.active and vive.width:
            return NoLease(), Display(vive)
        if vive and not _extended_by_us:
            extend_desktop()  # connected but off the desktop
            continue
        if time.monotonic() >= deadline:
            if vive:
                raise vive_hid.ViveError("the Vive's monitor is not on the desktop yet")
            raise vive_hid.ViveError(HIDDEN_HELP)
        time.sleep(0.5)
