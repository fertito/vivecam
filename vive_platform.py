"""What differs between Linux and Windows, apart from the devices themselves.

    WINDOWS          True on Windows
    config_dir()     where the view, camera and IMU bias are saved
    Keyboard         single key presses from the terminal, without Enter
    steamvr_running()  names of the SteamVR processes that are running

On Windows, the HMD is driven through a normal desktop monitor instead of a
DRM lease. SteamVR, in its default Direct Display Mode, hides that monitor and
owns the headset: vive_cam and SteamVR therefore never run at the same time
(see vivecam_mode.py).
"""

import os
import sys
from pathlib import Path

WINDOWS = sys.platform == "win32"

# SteamVR's server, compositor and status window. Any of them running means
# SteamVR is using (or about to use) the headset.
STEAMVR_PROCESSES = ("vrserver", "vrcompositor", "vrmonitor")


def config_dir():
    if WINDOWS:
        base = Path(os.environ.get("APPDATA") or Path.home() / "AppData" / "Roaming")
    else:
        base = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")
    return base / "vivecam"


# ------------------------------------------------------------------ processes

def _process_names_windows():
    import ctypes as C
    from ctypes import wintypes as W

    class PROCESSENTRY32W(C.Structure):
        _fields_ = [("dwSize", W.DWORD), ("cntUsage", W.DWORD), ("th32ProcessID", W.DWORD),
                    ("th32DefaultHeapID", C.c_size_t), ("th32ModuleID", W.DWORD),
                    ("cntThreads", W.DWORD), ("th32ParentProcessID", W.DWORD),
                    ("pcPriClassBase", W.LONG), ("dwFlags", W.DWORD),
                    ("szExeFile", W.WCHAR * 260)]

    kernel32 = C.WinDLL("kernel32", use_last_error=True)
    kernel32.CreateToolhelp32Snapshot.restype = W.HANDLE
    kernel32.CreateToolhelp32Snapshot.argtypes = [W.DWORD, W.DWORD]
    kernel32.Process32FirstW.argtypes = [W.HANDLE, C.POINTER(PROCESSENTRY32W)]
    kernel32.Process32NextW.argtypes = [W.HANDLE, C.POINTER(PROCESSENTRY32W)]
    kernel32.CloseHandle.argtypes = [W.HANDLE]
    snapshot = kernel32.CreateToolhelp32Snapshot(0x2, 0)  # TH32CS_SNAPPROCESS
    if snapshot in (None, W.HANDLE(-1).value):
        return set()
    names = set()
    try:
        entry = PROCESSENTRY32W()
        entry.dwSize = C.sizeof(entry)
        ok = kernel32.Process32FirstW(snapshot, C.byref(entry))
        while ok:
            names.add(entry.szExeFile.lower())
            ok = kernel32.Process32NextW(snapshot, C.byref(entry))
    finally:
        kernel32.CloseHandle(snapshot)
    return names


def _process_names_linux():
    names = set()
    for comm in Path("/proc").glob("[0-9]*/comm"):
        try:
            names.add(comm.read_text().strip().lower())
        except OSError:
            continue  # the process ended while scanning
    return names


def steamvr_running():
    """Return the sorted names of the SteamVR processes running (empty if none)."""
    if WINDOWS:
        names = {n[:-4] if n.endswith(".exe") else n for n in _process_names_windows()}
    else:
        names = _process_names_linux()
    return sorted(set(STEAMVR_PROCESSES) & names)


# ------------------------------------------------------------------- keyboard

# Windows console: the second code after "\x00" or "\xe0" -> the VT sequence
# that a Linux terminal sends for the same arrow key.
_WINDOWS_ARROWS = {"H": b"\x1b[A", "P": b"\x1b[B", "M": b"\x1b[C", "K": b"\x1b[D"}


def enable_terminal_colors():
    """Let the Windows console understand the VT sequences of the status lines."""
    if not WINDOWS:
        return
    import ctypes as C
    kernel32 = C.WinDLL("kernel32")
    handle = kernel32.GetStdHandle(-11)  # STD_OUTPUT_HANDLE
    mode = C.c_uint32()
    if kernel32.GetConsoleMode(handle, C.byref(mode)):
        kernel32.SetConsoleMode(handle, mode.value | 0x4)  # ENABLE_VIRTUAL_TERMINAL_PROCESSING


class Keyboard:
    """Keys typed in the terminal (and, on Windows, in this program's windows).

    read_keys() returns lowercase letters as bytes, and arrows as the VT
    sequences b"\\x1b[A" (up), B (down), C (right), D (left).
    """

    def __init__(self):
        self.active = sys.stdin.isatty()
        self.saved = None

    def start(self):
        if self.active and not WINDOWS:
            import termios
            import tty
            self.saved = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin)
        return self

    def restore(self):
        if self.saved is not None:
            import termios
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.saved)
            self.saved = None

    def read_keys(self):
        """Return the keys typed since the last call, without waiting."""
        if WINDOWS:
            return self._read_windows()
        if not self.active:
            return []
        import select
        if not select.select([sys.stdin], [], [], 0)[0]:
            return []
        data = os.read(sys.stdin.fileno(), 256).lower().replace(b"\x1bo", b"\x1b[")
        keys = []
        while data:
            size = 3 if data.startswith(b"\x1b[") else 1
            # Arrow keys were lowercased with the letters; restore their final byte.
            keys.append(data[:size].upper() if size == 3 else data[:size])
            data = data[size:]
        return keys

    def _read_windows(self):
        keys = []
        if self.active:
            import msvcrt
            while msvcrt.kbhit():
                char = msvcrt.getwch()
                if char in ("\x00", "\xe0"):  # an arrow or function key: one more code
                    key = _WINDOWS_ARROWS.get(msvcrt.getwch())
                    if key:
                        keys.append(key)
                    continue
                key = char.lower().encode("ascii", "ignore")
                if key:
                    keys.append(key)
        if "win_window" in sys.modules:  # keys typed in the preview or headset window
            keys += sys.modules["win_window"].take_keys()
        return keys
