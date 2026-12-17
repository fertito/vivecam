"""SteamVR's Direct Display Mode, switched the way SteamVR's own button does it.

SteamVR's status window (vrmonitor) handles the URLs
vrmonitor://directmode/disable-noui and vrmonitor://directmode/enable-noui:
the same action as Settings > Developer > Direct Display Mode, without the
confirmation dialog. SteamVR then restarts by itself in the new mode.
vrmonitor only acts on such a URL when it is already running, so SteamVR is
started first if needed, and closed again afterwards (politely, as its close
button does) unless it was running before.

Nothing here writes SteamVR's files or talks to the graphics driver: SteamVR
does the switch. steamvr.vrsettings is only read, to know the current mode,
and vrmonitor's log only read, to know when SteamVR is ready: while it starts
or restarts, it ignores both the URLs and the request to close.

DirectModeSession is what vive_cam uses: turn Direct Display Mode off at the
start if it is on, and back on at the end. A marker file remembers that
vive_cam turned it off, so that a session that crashed is put right later
(by the next vive_cam, or by vivecam_mode.py steamvr).
"""

import json
import re
import subprocess
import time
import winreg
from pathlib import Path

import vive_display_win
import vive_hid
import vive_platform
from vive_hid import ViveError

URL = "vrmonitor://directmode/{}-noui"
MARKER = vive_platform.config_dir() / "direct_mode_off_by_vivecam"
SWITCH_TIMEOUT = 45  # seconds for SteamVR to switch and restart


def vrmonitor_path():
    """SteamVR's vrmonitor.exe, as registered for vrmonitor:// URLs, or None."""
    try:
        command = winreg.QueryValue(winreg.HKEY_CLASSES_ROOT, r"vrmonitor\shell\open\command")
    except OSError:
        return None
    match = re.match(r'\s*"([^"]+)"', command) or re.match(r"\s*(\S+)", command)
    return match[1] if match and Path(match[1]).exists() else None


def steam_path():
    try:
        with winreg.OpenKey(winreg.HKEY_CURRENT_USER, r"Software\Valve\Steam") as key:
            return Path(winreg.QueryValueEx(key, "SteamPath")[0])
    except OSError:
        return Path(r"C:\Program Files (x86)\Steam")


def settings_path():
    return steam_path() / "config" / "steamvr.vrsettings"


# ------------------------------------------------------------ vrmonitor's log

# States in which vrmonitor handles URLs and can be closed.
LISTENING = rb"to 'SteamVRSystemState_(Connecting|NotReady|Ready|Standby)'"
# After a switch: a new vrmonitor has started and settled.
RESTARTED = rb"startup with PID.*?to 'SteamVRSystemState_(NotReady|Ready|Standby)'"


def _log_path():
    return steam_path() / "logs" / "vrmonitor.txt"


def _log_size():
    try:
        return _log_path().stat().st_size
    except OSError:
        return 0


def _wait_log(pattern, offset, timeout):
    """Wait until `pattern` is written in vrmonitor's log after `offset`.

    Returns False on timeout, or at once if the log cannot be read.
    """
    regex = re.compile(pattern, re.S)
    deadline = time.monotonic() + timeout
    while True:
        try:
            with open(_log_path(), "rb") as log:
                if log.seek(0, 2) < offset:
                    offset = 0  # a new vrmonitor started a new log
                log.seek(offset)
                if regex.search(log.read()):
                    return True
        except OSError:
            return False
        if time.monotonic() > deadline:
            return False
        time.sleep(0.5)


def is_enabled():
    """True if Direct Display Mode is on (SteamVR's default), False if off,
    None if SteamVR's settings cannot be read."""
    try:
        settings = json.loads(settings_path().read_text(encoding="utf-8"))
    except FileNotFoundError:
        return True  # never changed
    except (OSError, ValueError):
        return None
    section = settings.get("direct_mode")
    return bool(section.get("enable", True)) if isinstance(section, dict) else True


def _wait(condition, timeout, step=0.5):
    deadline = time.monotonic() + timeout
    while not condition():
        if time.monotonic() > deadline:
            return False
        time.sleep(step)
    return True


def _running(*names):
    running = vive_platform.steamvr_running()
    return all(name in running for name in names)


def close_steamvr(timeout=40):
    """Ask SteamVR to quit (as its close button does); True once it has.

    The request is repeated: SteamVR ignores it while it is starting.
    """
    deadline = time.monotonic() + timeout
    while vive_platform.steamvr_running():
        if time.monotonic() > deadline:
            return False
        # Without /F, taskkill asks the window to close: SteamVR saves and ends.
        subprocess.run(["taskkill", "/IM", "vrmonitor.exe"], capture_output=True)
        _wait(lambda: not vive_platform.steamvr_running(), 3)
    return True


def _switched(enable):
    """True once SteamVR has switched: its setting changed and, with the headset
    connected, Windows hides (enable) or shows (disable) its monitor."""
    if is_enabled() is not enable:
        return False
    if vive_hid.find_mainboard() is None:
        return True  # headset not connected: only the setting can tell
    return (vive_display_win.find_vive() is None) == enable


def set_direct_mode(enable, keep_running=False, log=print):
    """Have SteamVR switch Direct Display Mode on or off, and wait for it.

    SteamVR is started if needed. Afterwards it is closed, unless it was
    running before or keep_running is set.
    """
    exe = vrmonitor_path()
    if exe is None:
        raise ViveError("SteamVR is not installed (no vrmonitor:// handler)")
    was_running = bool(vive_platform.steamvr_running())
    if not was_running:
        log("SteamVR: starting it, to switch Direct Display Mode...")
        offset = _log_size()
        subprocess.Popen([exe])
        if not _wait(lambda: _running("vrmonitor"), 20):
            raise ViveError("SteamVR did not start")
        if not _wait_log(LISTENING, offset, 40):
            time.sleep(5)  # no log to tell: give it time to listen
    log(f"SteamVR: turning Direct Display Mode {'on' if enable else 'off'}...")
    url = URL.format("enable" if enable else "disable")
    offset = _log_size()
    subprocess.Popen([exe, url])
    if not _wait(lambda: _switched(enable), SWITCH_TIMEOUT / 2):
        subprocess.Popen([exe, url])  # once more: SteamVR may have been busy
        if not _wait(lambda: _switched(enable), SWITCH_TIMEOUT / 2):
            raise ViveError("SteamVR did not switch Direct Display Mode "
                            f"{'on' if enable else 'off'}; do it in SteamVR > Settings > "
                            "Developer")
    # SteamVR restarts after the switch: let it come back before anything else.
    _wait_log(RESTARTED, offset, 40)
    if not (was_running or keep_running):
        if not close_steamvr():
            log("SteamVR: still running; close it from its window")
            return
    log(f"SteamVR: Direct Display Mode {'on' if enable else 'off'}")


class DirectModeSession:
    """For vive_cam: Direct Display Mode off during the session, on again after.

    If Direct Display Mode was already off and vive_cam did not do it (the
    user chose so, or vivecam_mode.py vivecam), it is left off at the end.
    """

    def __init__(self, log=print):
        self.log = log
        self.restore = False

    def begin(self):
        enabled = is_enabled()
        if enabled is False:
            self.restore = MARKER.exists()  # off by an earlier vive_cam that crashed
            return
        if enabled is None:
            # Settings unreadable: trust what Windows shows of the headset.
            if vive_hid.find_mainboard() is None or vive_display_win.find_vive() is not None:
                return
        set_direct_mode(False, log=self.log)
        MARKER.parent.mkdir(parents=True, exist_ok=True)
        MARKER.write_text("Direct Display Mode turned off by vive_cam; "
                          "it turns it on again when it stops.\n")
        self.restore = True

    def end(self):
        """Turn Direct Display Mode on again if begin() turned it off.

        If SteamVR is running now (the user started it), it is left running.
        """
        if not self.restore:
            return
        set_direct_mode(True, keep_running=bool(vive_platform.steamvr_running()), log=self.log)
        MARKER.unlink(missing_ok=True)
        self.restore = False
