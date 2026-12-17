"""HID access on Windows (hid.dll, setupapi), standing in for Linux's hidraw.

Windows splits a USB HID interface into one device path per top-level
collection ("...&mi_00&col01#..."). Each path only carries some of the
interface's reports, so the caller picks a path by its report sizes
(HidP_GetCaps): see find_devices() and HidDevice.

Devices are opened shared: SteamVR, if it starts, can open them too.
Only the standard library is needed.
"""

import ctypes as C
import re
from ctypes import wintypes as W

setupapi = C.WinDLL("setupapi", use_last_error=True)
hid = C.WinDLL("hid", use_last_error=True)
kernel32 = C.WinDLL("kernel32", use_last_error=True)

INVALID_HANDLE = W.HANDLE(-1).value
GENERIC_READ, GENERIC_WRITE = 0x80000000, 0x40000000
FILE_SHARE_READ, FILE_SHARE_WRITE = 1, 2
OPEN_EXISTING = 3
FILE_FLAG_OVERLAPPED = 0x40000000
DIGCF_PRESENT, DIGCF_DEVICEINTERFACE = 0x2, 0x10
ERROR_IO_PENDING = 997
ERROR_NO_MORE_ITEMS = 259
WAIT_OBJECT_0, WAIT_TIMEOUT = 0, 0x102


class GUID(C.Structure):
    _fields_ = [("Data1", W.DWORD), ("Data2", W.WORD), ("Data3", W.WORD), ("Data4", W.BYTE * 8)]


class SP_DEVICE_INTERFACE_DATA(C.Structure):
    _fields_ = [("cbSize", W.DWORD), ("InterfaceClassGuid", GUID), ("Flags", W.DWORD),
                ("Reserved", C.c_size_t)]


class HIDP_CAPS(C.Structure):
    _fields_ = [("Usage", W.USHORT), ("UsagePage", W.USHORT),
                ("InputReportByteLength", W.USHORT), ("OutputReportByteLength", W.USHORT),
                ("FeatureReportByteLength", W.USHORT), ("Reserved", W.USHORT * 17),
                ("Counts", W.USHORT * 10)]


class OVERLAPPED(C.Structure):
    _fields_ = [("Internal", C.c_size_t), ("InternalHigh", C.c_size_t),
                ("Offset", W.DWORD), ("OffsetHigh", W.DWORD), ("hEvent", W.HANDLE)]


hid.HidD_GetHidGuid.argtypes = [C.POINTER(GUID)]
hid.HidD_GetPreparsedData.argtypes = [W.HANDLE, C.POINTER(C.c_void_p)]
hid.HidD_GetPreparsedData.restype = W.BOOLEAN
hid.HidD_FreePreparsedData.argtypes = [C.c_void_p]
hid.HidP_GetCaps.argtypes = [C.c_void_p, C.POINTER(HIDP_CAPS)]
hid.HidP_GetCaps.restype = C.c_long
hid.HidD_SetFeature.argtypes = [W.HANDLE, C.c_void_p, W.ULONG]
hid.HidD_SetFeature.restype = W.BOOLEAN
hid.HidD_GetFeature.argtypes = [W.HANDLE, C.c_void_p, W.ULONG]
hid.HidD_GetFeature.restype = W.BOOLEAN
hid.HidD_SetNumInputBuffers.argtypes = [W.HANDLE, W.ULONG]
hid.HidD_SetNumInputBuffers.restype = W.BOOLEAN

setupapi.SetupDiGetClassDevsW.argtypes = [C.POINTER(GUID), W.LPCWSTR, W.HWND, W.DWORD]
setupapi.SetupDiGetClassDevsW.restype = W.HANDLE
setupapi.SetupDiEnumDeviceInterfaces.argtypes = [
    W.HANDLE, C.c_void_p, C.POINTER(GUID), W.DWORD, C.POINTER(SP_DEVICE_INTERFACE_DATA)]
setupapi.SetupDiGetDeviceInterfaceDetailW.argtypes = [
    W.HANDLE, C.POINTER(SP_DEVICE_INTERFACE_DATA), C.c_void_p, W.DWORD,
    C.POINTER(W.DWORD), C.c_void_p]
setupapi.SetupDiDestroyDeviceInfoList.argtypes = [W.HANDLE]

kernel32.CreateFileW.argtypes = [W.LPCWSTR, W.DWORD, W.DWORD, C.c_void_p, W.DWORD, W.DWORD,
                                 W.HANDLE]
kernel32.CreateFileW.restype = W.HANDLE
kernel32.CloseHandle.argtypes = [W.HANDLE]
kernel32.CreateEventW.argtypes = [C.c_void_p, W.BOOL, W.BOOL, W.LPCWSTR]
kernel32.CreateEventW.restype = W.HANDLE
kernel32.ResetEvent.argtypes = [W.HANDLE]
kernel32.ReadFile.argtypes = [W.HANDLE, C.c_void_p, W.DWORD, C.POINTER(W.DWORD),
                              C.POINTER(OVERLAPPED)]
kernel32.WaitForSingleObject.argtypes = [W.HANDLE, W.DWORD]
kernel32.WaitForSingleObject.restype = W.DWORD
kernel32.GetOverlappedResult.argtypes = [W.HANDLE, C.POINTER(OVERLAPPED), C.POINTER(W.DWORD),
                                         W.BOOL]
kernel32.CancelIoEx.argtypes = [W.HANDLE, C.POINTER(OVERLAPPED)]

PATH_IDS = re.compile(r"vid_([0-9a-f]{4})&pid_([0-9a-f]{4})(?:&mi_([0-9a-f]{2}))?", re.I)


def _error():
    return C.WinError(C.get_last_error())


def _hid_paths():
    """Yield the device path of every HID collection present."""
    guid = GUID()
    hid.HidD_GetHidGuid(C.byref(guid))
    info = setupapi.SetupDiGetClassDevsW(C.byref(guid), None, None,
                                          DIGCF_PRESENT | DIGCF_DEVICEINTERFACE)
    if info == INVALID_HANDLE:
        raise _error()
    try:
        index = 0
        while True:
            data = SP_DEVICE_INTERFACE_DATA()
            data.cbSize = C.sizeof(data)
            if not setupapi.SetupDiEnumDeviceInterfaces(info, None, C.byref(guid), index,
                                                        C.byref(data)):
                return
            index += 1
            needed = W.DWORD()
            setupapi.SetupDiGetDeviceInterfaceDetailW(info, C.byref(data), None, 0,
                                                      C.byref(needed), None)
            if needed.value < 8:
                continue
            detail = C.create_string_buffer(needed.value)
            # cbSize: the fixed part of SP_DEVICE_INTERFACE_DETAIL_DATA_W (8 on 64-bit).
            C.c_uint32.from_buffer(detail).value = 8 if C.sizeof(C.c_void_p) == 8 else 6
            if setupapi.SetupDiGetDeviceInterfaceDetailW(info, C.byref(data), detail,
                                                         needed, None, None):
                yield C.wstring_at(C.addressof(detail) + 4)
    finally:
        setupapi.SetupDiDestroyDeviceInfoList(info)


_caps_cache = {}


def _caps(path):
    """Return (input, feature) report lengths of a collection, or None."""
    if path in _caps_cache:
        return _caps_cache[path]
    # Access 0: enough to read the capabilities, and allowed on any collection.
    handle = kernel32.CreateFileW(path, 0, FILE_SHARE_READ | FILE_SHARE_WRITE, None,
                                  OPEN_EXISTING, 0, None)
    if handle == INVALID_HANDLE:
        return None
    try:
        data = C.c_void_p()
        if not hid.HidD_GetPreparsedData(handle, C.byref(data)):
            return None
        try:
            caps = HIDP_CAPS()
            if hid.HidP_GetCaps(data, C.byref(caps)) != 0x110000:  # HIDP_STATUS_SUCCESS
                return None
        finally:
            hid.HidD_FreePreparsedData(data)
    finally:
        kernel32.CloseHandle(handle)
    _caps_cache[path] = result = (caps.InputReportByteLength, caps.FeatureReportByteLength)
    return result


def find_devices(wanted):
    """Return [((vid, pid), interface, path, input length, feature length)].

    `wanted` is a collection of (vid, pid); other devices are not opened.
    """
    found = []
    for path in _hid_paths():
        match = PATH_IDS.search(path)
        if not match:
            continue
        ids = (int(match[1], 16), int(match[2], 16))
        if ids not in wanted:
            continue
        caps = _caps(path)
        if caps is None:
            continue  # unplugged while scanning
        found.append((ids, int(match[3] or "0", 16), path, *caps))
    return found


class HidDevice:
    """One HID collection, opened shared, with non-blocking reads.

    read(timeout) returns one input report (report ID first, as on Linux) or
    None if none came within `timeout` seconds. Errors raise OSError: for
    example when the headset is unplugged.
    """

    def __init__(self, path, read=True, write=True):
        self.path = path
        self.input_length, self.feature_length = _caps(path) or (0, 0)
        access = (GENERIC_READ if read else 0) | (GENERIC_WRITE if write else 0)
        self.handle = kernel32.CreateFileW(path, access, FILE_SHARE_READ | FILE_SHARE_WRITE,
                                           None, OPEN_EXISTING, FILE_FLAG_OVERLAPPED, None)
        if self.handle == INVALID_HANDLE:
            self.handle = None
            raise _error()
        self.event = kernel32.CreateEventW(None, True, False, None)
        self.overlapped = OVERLAPPED()
        self.overlapped.hEvent = self.event
        self.buffer = C.create_string_buffer(max(self.input_length, 1))
        self.pending = False
        # The IMU sends ~330 reports/s: room for a few hundred ms of them.
        hid.HidD_SetNumInputBuffers(self.handle, 256)

    def read(self, timeout=0):
        if self.input_length == 0:
            return None
        if not self.pending:
            kernel32.ResetEvent(self.event)
            if not kernel32.ReadFile(self.handle, self.buffer, self.input_length, None,
                                     C.byref(self.overlapped)):
                if C.get_last_error() != ERROR_IO_PENDING:
                    raise _error()
            self.pending = True
        if kernel32.WaitForSingleObject(self.event, int(timeout * 1000)) != WAIT_OBJECT_0:
            return None
        self.pending = False
        count = W.DWORD()
        if not kernel32.GetOverlappedResult(self.handle, C.byref(self.overlapped),
                                            C.byref(count), False):
            raise _error()
        return self.buffer.raw[:count.value]

    def _feature_buffer(self, data):
        size = max(self.feature_length, len(data))
        buf = C.create_string_buffer(size)
        C.memmove(buf, bytes(data), len(data))
        return buf, size

    def set_feature(self, report):
        # Windows wants exactly the collection's feature length: pad with zeros.
        buf, size = self._feature_buffer(report)
        if not hid.HidD_SetFeature(self.handle, buf, size):
            raise _error()

    def get_feature(self, report_id, size):
        buf, length = self._feature_buffer(bytes([report_id]) + bytes(size - 1))
        if not hid.HidD_GetFeature(self.handle, buf, length):
            raise _error()
        return buf.raw[:length]

    def close(self):
        if self.handle is None:
            return
        if self.pending:
            kernel32.CancelIoEx(self.handle, C.byref(self.overlapped))
            count = W.DWORD()
            kernel32.GetOverlappedResult(self.handle, C.byref(self.overlapped),
                                         C.byref(count), True)
            self.pending = False
        kernel32.CloseHandle(self.handle)
        kernel32.CloseHandle(self.event)
        self.handle = None
