"""Names of the DirectShow video capture devices, in OpenCV's CAP_DSHOW order.

    python win_cameras.py        print "index  name" for each camera

OpenCV opens Windows cameras by index but cannot name them; DirectShow's
device enumerator lists them in the same order. COM through ctypes only.
"""

import ctypes as C
import sys
import uuid
from ctypes import wintypes as W

HRESULT = C.c_long


class GUID(C.Structure):
    _fields_ = [("Data1", W.DWORD), ("Data2", W.WORD), ("Data3", W.WORD), ("Data4", W.BYTE * 8)]


def _guid(text):
    return GUID.from_buffer_copy(uuid.UUID(text).bytes_le)


CLSID_SystemDeviceEnum = _guid("62BE5D10-60EB-11d0-BD3B-00A0C911CE86")
IID_ICreateDevEnum = _guid("29840822-5B84-11D0-BD3B-00A0C911CE86")
CLSID_VideoInputDeviceCategory = _guid("860BB310-5D01-11d0-BD3B-00A0C911CE86")
IID_IPropertyBag = _guid("55272A00-42CB-11CE-8135-00AA004BB851")
VT_BSTR = 8


class VARIANT(C.Structure):
    _fields_ = [("vt", W.USHORT), ("reserved", W.USHORT * 3), ("value", C.c_void_p),
                ("extra", C.c_void_p)]


def _method(obj, index, *argtypes):
    """Function `index` of a COM object's vtable, called as f(obj, ...)."""
    vtable = C.cast(obj, C.POINTER(C.POINTER(C.c_void_p))).contents
    return C.WINFUNCTYPE(HRESULT, C.c_void_p, *argtypes)(vtable[index])


def _release(obj):
    if obj:
        C.WINFUNCTYPE(C.c_ulong, C.c_void_p)(
            C.cast(obj, C.POINTER(C.POINTER(C.c_void_p))).contents[2])(obj)


def list_cameras():
    """Return the names of the video capture devices; index = OpenCV index."""
    ole32 = C.WinDLL("ole32")
    oleaut32 = C.WinDLL("oleaut32")
    ole32.CoInitializeEx.argtypes = [C.c_void_p, W.DWORD]
    ole32.CoInitializeEx.restype = HRESULT
    ole32.CoCreateInstance.argtypes = [C.POINTER(GUID), C.c_void_p, W.DWORD, C.POINTER(GUID),
                                       C.POINTER(C.c_void_p)]
    ole32.CoCreateInstance.restype = HRESULT
    oleaut32.VariantClear.argtypes = [C.POINTER(VARIANT)]
    initialized = ole32.CoInitializeEx(None, 0x2)  # COINIT_APARTMENTTHREADED
    names = []
    try:
        devices = C.c_void_p()
        if ole32.CoCreateInstance(C.byref(CLSID_SystemDeviceEnum), None, 1,  # INPROC_SERVER
                                  C.byref(IID_ICreateDevEnum), C.byref(devices)) < 0:
            return names
        monikers = C.c_void_p()
        # ICreateDevEnum::CreateClassEnumerator; S_FALSE (1) and no enumerator: no camera.
        result = _method(devices, 3, C.POINTER(GUID), C.POINTER(C.c_void_p), W.DWORD)(
            devices, C.byref(CLSID_VideoInputDeviceCategory), C.byref(monikers), 0)
        if result == 0 and monikers:
            next_moniker = _method(monikers, 3, W.ULONG, C.POINTER(C.c_void_p),
                                   C.POINTER(W.ULONG))
            while True:
                moniker, fetched = C.c_void_p(), W.ULONG()
                if next_moniker(monikers, 1, C.byref(moniker), C.byref(fetched)) != 0 \
                        or not fetched.value:
                    break
                names.append(_friendly_name(moniker, oleaut32) or f"camera {len(names)}")
                _release(moniker)
            _release(monikers)
        _release(devices)
    finally:
        if initialized >= 0:
            ole32.CoUninitialize()
    return names


def _friendly_name(moniker, oleaut32):
    bag = C.c_void_p()
    # IMoniker::BindToStorage (after IUnknown 0-2, IPersist 3, IPersistStream 4-7, BindToObject 8)
    if _method(moniker, 9, C.c_void_p, C.c_void_p, C.POINTER(GUID), C.POINTER(C.c_void_p))(
            moniker, None, None, C.byref(IID_IPropertyBag), C.byref(bag)) < 0 or not bag:
        return None
    try:
        value = VARIANT()
        # IPropertyBag::Read
        if _method(bag, 3, W.LPCWSTR, C.POINTER(VARIANT), C.c_void_p)(
                bag, "FriendlyName", C.byref(value), None) < 0:
            return None
        try:
            return C.wstring_at(value.value) if value.vt == VT_BSTR and value.value else None
        finally:
            oleaut32.VariantClear(C.byref(value))
    finally:
        _release(bag)


if __name__ == "__main__":
    for index, name in enumerate(list_cameras()):
        print(f"{index}  {name}")
    sys.exit(0)
