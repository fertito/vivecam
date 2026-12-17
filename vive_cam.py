#!/usr/bin/env python3
"""Show a live webcam in both eyes of an HTC Vive, without OpenVR/SteamVR.

    ./vive_cam.py
    ./vive_cam.py --zoom 1.5 --left 40 --right -40
    ./vive_cam.py --camera macrosilicon     (a camera by name; --list-cameras)

Positions are in display pixels from the center of each eye; positive is right.

Keys, in the terminal:
    Up / Down  or  + / -    zoom in / out
    Left / Right            move both images
    S / D                   move the left-eye image left / right
    K / L                   move the right-eye image left / right
    W                       save this view and camera; they are loaded at the next start
    R                       reset to zoom 1, centered
    C                       with --imu: center (current direction = yaw 0)
    P                       open / close the preview window on the laptop screen
    Q                       quit

The saved view and camera live in ~/.config/vivecam/view.json (Windows:
%APPDATA%\\vivecam\\view.json). Options given on the command line take precedence over it.

Needs OpenCV. To install it inside this project:
    python3 -m venv .venv && .venv/bin/pip install opencv-python-headless
Windows:
    py -3 -m venv .venv && .venv\\Scripts\\pip install opencv-python-headless

Windows: the headset must be a monitor of the desktop, so SteamVR must be
closed and its Direct Display Mode off. vive_cam refuses to start while
SteamVR runs, and steps aside if SteamVR starts. If Direct Display Mode is
on, vive_cam has SteamVR turn it off at the start and on again at the end
(about 15 s each; --keep-direct-mode to skip). See vivecam_mode.py.
"""

import argparse
import json
import os
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

import vive_platform
from vive_platform import WINDOWS

VENV_PYTHON = Path(__file__).resolve().parent / ".venv" / (
    "Scripts/python.exe" if WINDOWS else "bin/python")

try:
    import cv2
    import numpy as np
except ImportError:
    venv = VENV_PYTHON.parent.parent
    if Path(sys.prefix).resolve() == venv or not VENV_PYTHON.exists():
        sys.exit("error: OpenCV is missing. Run:\n" + (
            "  py -3 -m venv .venv && .venv\\Scripts\\pip install opencv-python-headless"
            if WINDOWS else
            "  python3 -m venv .venv && .venv/bin/pip install opencv-python-headless"))
    if WINDOWS:
        # No exec on Windows: run the project's Python as a child, in this console.
        import signal
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # Ctrl+C is for the child
        sys.exit(subprocess.call([str(VENV_PYTHON), __file__, *sys.argv[1:]]))
    os.execv(VENV_PYTHON, [str(VENV_PYTHON), __file__, *sys.argv[1:]])

import ct_serial
import preview_window
import vive_display
import vive_orientation
import vive_hid
from vive_hid import ViveError

ZOOM_MIN, ZOOM_MAX, ZOOM_STEP = 0.2, 8.0, 1.05
MOVE_MAX, MOVE_STEP = 1080, 10  # 1080 = one eye's width

# key: (zoom factor, left-eye move, right-eye move)
KEYS = {
    b"\x1b[A": (ZOOM_STEP, 0, 0), b"+": (ZOOM_STEP, 0, 0), b"=": (ZOOM_STEP, 0, 0),
    b"\x1b[B": (1 / ZOOM_STEP, 0, 0), b"-": (1 / ZOOM_STEP, 0, 0),
    b"\x1b[C": (1, MOVE_STEP, MOVE_STEP), b"\x1b[D": (1, -MOVE_STEP, -MOVE_STEP),
    b"s": (1, -MOVE_STEP, 0), b"d": (1, MOVE_STEP, 0),
    b"k": (1, 0, -MOVE_STEP), b"l": (1, 0, MOVE_STEP),
}


def limit(value, low, high):
    return min(max(value, low), high)


class View:
    """Zoom (1 = image as wide as one eye) and horizontal position per eye."""

    def __init__(self, zoom=1.0, left=0, right=0):
        self.zoom = limit(zoom, ZOOM_MIN, ZOOM_MAX)
        self.left = limit(left, -MOVE_MAX, MOVE_MAX)
        self.right = limit(right, -MOVE_MAX, MOVE_MAX)

    def press(self, key):
        """Return the view after one key press."""
        if key == b"r":
            return View()
        factor, left, right = KEYS.get(key, (1, 0, 0))
        return View(self.zoom * factor, self.left + left, self.right + right)

    def __eq__(self, other):
        return (round(self.zoom, 4), self.left, self.right) == (
            round(other.zoom, 4), other.left, other.right)

    def __str__(self):
        return f"--zoom {self.zoom:.2f} --left {self.left} --right {self.right}"


CONFIG = vive_platform.config_dir() / "view.json"


def load_config():
    """Return (saved view, saved camera); defaults for what was never saved."""
    try:
        saved = json.loads(CONFIG.read_text())
        view = View(float(saved["zoom"]), int(saved["left"]), int(saved["right"]))
        return view, str(saved.get("camera", DEFAULT_CAMERA))
    except FileNotFoundError:
        pass
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as error:
        print(f"warning: ignoring {CONFIG}: {error}", file=sys.stderr)
    return View(), DEFAULT_CAMERA


def save_config(view, camera):
    CONFIG.parent.mkdir(parents=True, exist_ok=True)
    data = {"zoom": round(view.zoom, 4), "left": view.left, "right": view.right,
            "camera": camera}
    temporary = CONFIG.with_suffix(".tmp")
    temporary.write_text(json.dumps(data, indent=2) + "\n")
    temporary.replace(CONFIG)  # never leaves a half-written file


def eye_image(frame, width, height, zoom, shift, out=None):
    """Scale `frame` (BGRA) into a width x height image, black around it."""
    h, w = frame.shape[:2]
    scale = zoom * width / w
    # Maps the frame's center to the eye's center, plus the shift.
    x = (width - 1) / 2 + shift - scale * (w - 1) / 2
    y = (height - 1) / 2 - scale * (h - 1) / 2
    matrix = np.float32([[scale, 0, x], [0, scale, y]])
    return cv2.warpAffine(frame, matrix, (width, height), dst=out, flags=cv2.INTER_LINEAR)


_buffers = {}


def buffer(name, shape):
    """Return a reusable image buffer, so each frame allocates nothing."""
    if name not in _buffers or _buffers[name].shape != shape:
        _buffers[name] = np.empty(shape, np.uint8)
    return _buffers[name]


def draw(display, frame, view):
    eye, height = display.width // 2, display.height
    frame = cv2.cvtColor(frame, cv2.COLOR_BGR2BGRA, dst=buffer("bgra", (*frame.shape[:2], 4)))
    left = eye_image(frame, eye, height, view.zoom, view.left, buffer("left", (height, eye, 4)))
    same = view.left == view.right
    right = left if same else eye_image(
        frame, eye, height, view.zoom, view.right, buffer("right", (height, eye, 4))
    )
    screen = np.frombuffer(display.pixels, np.uint8, display.pitch * height)
    screen = screen.reshape(height, display.pitch // 4, 4)
    screen[:, :eye] = left
    screen[:, eye : 2 * eye] = right


class StatusBlock:
    """A few status lines at the bottom of the terminal, redrawn in place."""

    def __init__(self):
        self.height = 0  # lines currently drawn; the cursor is at the end of the last
        self.lock = threading.RLock()

    def _to_top(self):
        return f"\x1b[{self.height - 1}F" if self.height > 1 else "\r"

    def show(self, lines):
        width = max(20, shutil.get_terminal_size().columns - 1)
        lines = [line[:width] for line in lines]  # a wrapped line would break the redraw
        with self.lock:
            out = self._to_top() + "\n".join(line + "\x1b[K" for line in lines)
            if len(lines) < self.height:
                out += "\x1b[J"  # erase lines left over below
            self.height = len(lines)
            print(out, end="", flush=True)

    def message(self, text):
        """Print `text` as a normal line above the status lines."""
        with self.lock:
            if self.height:
                print(self._to_top() + "\x1b[J", end="")
            self.height = 0
            print(text, flush=True)


STATUS = StatusBlock()


def note(message):
    """Print a timestamped event on its own line, for tracking glitches."""
    STATUS.message(f"{time.strftime('%H:%M:%S')}  {message}")


def is_black(frame):
    """True if the camera image is (almost) entirely black."""
    return int(frame[::16, ::16].max()) < 24


class PanelRefresher:
    """Restart the laptop panel's video output, in the background.

    On this Intel chip, starting or stopping the Vive's signal can starve the
    panel's output (kernel: "pipe A underrun"), leaving it black or striped.
    Turning the panel off and on again through Xorg repairs it.
    """

    DELAY = 3  # seconds after the Vive starts or stops: let things settle

    def __init__(self, enabled):
        self.enabled = enabled
        self.due = None
        self.thread = None
        self.warned = False

    def schedule(self):
        if self.enabled:
            self.due = time.monotonic() + self.DELAY

    def poll(self):
        """Start a due refresh; call often."""
        if self.due is None or time.monotonic() < self.due:
            return
        if self.thread and self.thread.is_alive():
            return  # the previous one is still running; try again next call
        self.due = None
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def finish(self):
        """At exit: wait for a scheduled refresh, run it, and wait for the end."""
        if self.due is not None:
            time.sleep(max(0, self.due - time.monotonic()))
            self.due = time.monotonic()
            self.poll()
        if self.thread:
            self.thread.join(timeout=15)

    def run(self):
        try:
            # DPMS off and on restarts only the panel's output. (xrandr --off and
            # --auto also restart the Vive's leased output, which then fails.)
            dpms_was_on = "DPMS is Enabled" in subprocess.run(
                ["xset", "q"], capture_output=True, text=True, timeout=10, check=True).stdout
            subprocess.run(["xset", "dpms", "force", "off"], timeout=10, check=True)
            time.sleep(1)
            subprocess.run(["xset", "dpms", "force", "on"], timeout=10, check=True)
            if not dpms_was_on:
                subprocess.run(["xset", "-dpms"], timeout=10, check=True)
            note("laptop panel refreshed")
        except (OSError, subprocess.SubprocessError) as error:
            if not self.warned:
                note(f"cannot refresh the laptop panel: {error}")
                self.warned = True


class Link:
    """A device that may come and go: errors are logged, then it is reopened.

    get() returns the open device, or None while it is missing; it tries to
    open it again every RETRY seconds. Each different error is logged once.
    """

    RETRY = 2

    def __init__(self, name, open_device, close_device):
        self.name, self.open_device, self.close_device = name, open_device, close_device
        self.device, self.error, self.retry_at = None, None, 0

    def get(self):
        if self.device is None and time.monotonic() >= self.retry_at:
            try:
                self.device = self.open_device()
                if self.error:
                    note(f"{self.name}: back")
                self.error = None
            except (ViveError, OSError, cv2.error) as error:
                self.fail(error)
        return self.device

    def fail(self, error):
        """Log `error`, close the device, and try again later."""
        message = str(error).splitlines()[0]
        if message != self.error:
            note(f"{self.name}: {message} (retrying every {self.RETRY} s)")
            self.error = message
        self.close()
        self.retry_at = time.monotonic() + self.RETRY

    def close(self):
        if self.device is not None:
            try:
                self.close_device(self.device)
            except (ViveError, OSError):
                pass
            self.device = None


DEFAULT_CAMERA = "0" if WINDOWS else "/dev/video0"
V4L = Path("/sys/class/video4linux")


def list_cameras():
    """Return [(/dev path, name)] of capture devices, skipping metadata nodes.

    Windows: [(index, name)], the index being OpenCV's DirectShow number.
    """
    if WINDOWS:
        import win_cameras
        return [(str(i), name) for i, name in enumerate(win_cameras.list_cameras())]
    found = []
    for node in sorted(V4L.glob("video*"), key=lambda n: int(n.name[5:])):
        try:
            if (node / "index").read_text().strip() != "0":
                continue  # a second node of the same device (metadata, not images)
            found.append((f"/dev/{node.name}", (node / "name").read_text().strip()))
        except OSError:
            continue
    return found


def find_camera(spec):
    """Turn "/dev/videoN", "N" or part of a device name into a /dev path.

    Windows: "N" or part of a device name into a camera index (as text).
    """
    if WINDOWS:
        if spec.isdigit():
            return spec
        cameras = list_cameras()
        for index, name in cameras:
            if spec.lower() in name.lower():
                return index
        listing = "\n".join(f"  {index}  {name}" for index, name in cameras) or "  none"
        raise ViveError(f"no camera matches {spec!r}. Cameras:\n{listing}")
    if spec.startswith("/"):
        return spec
    if spec.isdigit():
        return f"/dev/video{spec}"
    cameras = list_cameras()
    by_id = Path("/dev/v4l/by-id")
    for path, name in cameras:
        aliases = [name] + [
            link.name for link in (by_id.glob("*") if by_id.exists() else [])
            if link.resolve() == Path(path)
        ]
        if any(spec.lower() in alias.lower() for alias in aliases):
            return path
    listing = "\n".join(f"  {path}  {name}" for path, name in cameras) or "  none"
    raise ViveError(f"no camera matches {spec!r}. Cameras:\n{listing}")


def open_camera(path):
    if WINDOWS:
        import win_cameras
        count = len(win_cameras.list_cameras())
        if int(path) >= count:  # checked here: OpenCV would only print a warning
            raise ViveError(f"camera {path} not found ({count} camera(s); --list-cameras)")
        # DirectShow: lower latency than Media Foundation, and settable formats.
        camera = cv2.VideoCapture(int(path), cv2.CAP_DSHOW)
    else:
        camera = cv2.VideoCapture(path, cv2.CAP_V4L2)
    if not camera.isOpened():
        raise ViveError(f"cannot open camera {path}; is another program using it?")
    camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*("YUY2" if WINDOWS else "YUYV")))
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    # Keep only the newest image: with the default queue of several images,
    # any frame drawn late makes the picture fall further behind.
    camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return camera


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--camera", metavar="NAME",
                        help="/dev/videoN (Linux), N, or part of the device name, e.g. macrosilicon "
                             f"(default: the saved one, else {DEFAULT_CAMERA}); W saves it too")
    parser.add_argument("--list-cameras", action="store_true",
                        help="list the cameras and capture devices, then quit")
    parser.add_argument("--zoom", type=float,
                        help=f"{ZOOM_MIN} to {ZOOM_MAX}; 1 = as wide as one eye "
                             "(default: the saved view, else 1)")
    parser.add_argument("--left", type=int, metavar="PX",
                        help="left-eye image position, positive = right (default: saved, else 0)")
    parser.add_argument("--right", type=int, metavar="PX",
                        help="right-eye image position, positive = right (default: saved, else 0)")
    parser.add_argument("--seconds", type=float, help="stop after this long")
    parser.add_argument("--imu", action="store_true",
                        help="show the head's roll, pitch and yaw (degrees) in the terminal; "
                             "C centers")
    parser.add_argument("--serial", metavar="PORT", default=ct_serial.DEFAULT_PORT,
                        help="with --imu: send the angles to the ESP32 PPM bridge on this port "
                             f"whenever it is connected (default: {ct_serial.DEFAULT_PORT})")
    parser.add_argument("--no-serial", action="store_true", help="with --imu: send nothing")
    parser.add_argument("--serial-echo", action="store_true",
                        help="print every line the ESP32 sends (NMEA, CTPPM1 status)")
    parser.add_argument("--preview", action="store_true",
                        help="open a small window with the camera image on the laptop screen "
                             "(P opens and closes it while running)")
    parser.add_argument("--preview-fps", type=float, default=10,
                        help="preview window updates per second (default: 10; each costs CPU)")
    parser.add_argument("--imu-raw", action="store_true",
                        help="show the headset's raw IMU values in the terminal")
    parser.add_argument("--mode", metavar="WxH",
                        help="video mode (default: native 2160x1200). The first-generation "
                             "Vive shows nothing in other modes and may need a power cut after")
    parser.add_argument("--fps", type=float, default=30,
                        help="most images drawn per second (default: 30)")
    parser.add_argument("--no-flip", action="store_true",
                        help="draw into the visible buffer (may tear) instead of flipping two")
    parser.add_argument("--no-panel-refresh", action="store_true",
                        help="do not restart the laptop panel's output after the Vive starts "
                             "or stops (it repairs a black or striped panel; Linux only)")
    parser.add_argument("--keep-direct-mode", action="store_true",
                        help="Windows: do not have SteamVR turn its Direct Display Mode off "
                             "at the start and on again at the end")
    parser.add_argument("--threads", type=int, default=1,
                        help="CPU threads for drawing (default: 1, leaves a core free)")
    args = parser.parse_args()

    if args.list_cameras:
        for path, name in list_cameras():
            print(f"{path}  {name}")
        return 0
    if WINDOWS:
        vive_platform.enable_terminal_colors()
        if running := vive_platform.steamvr_running():
            print(f"error: SteamVR is running ({', '.join(running)}): it owns the headset.\n"
                  "Close SteamVR, then start vive_cam again. "
                  "To see both modes: vivecam_mode.py status", file=sys.stderr)
            return 1
    direct_mode = None
    if WINDOWS and not args.keep_direct_mode:
        import steamvr_direct
        direct_mode = steamvr_direct.DirectModeSession(log=note)
        try:
            direct_mode.begin()
        except (ViveError, OSError) as error:
            note(f"cannot turn SteamVR's Direct Display Mode off: {error}")
        except KeyboardInterrupt:
            print("\nInterrupted. If SteamVR stays in the wrong mode: vivecam_mode.py steamvr")
            return 130
    saved, saved_camera = load_config()
    camera_spec = args.camera or saved_camera
    view = View(
        saved.zoom if args.zoom is None else args.zoom,
        saved.left if args.left is None else args.left,
        saved.right if args.right is None else args.right,
    )
    cv2.setNumThreads(args.threads)
    interval = 1 / args.fps if args.fps > 0 else 0
    next_draw = 0
    keyboard = vive_platform.Keyboard()
    terminal = keyboard.active

    def open_cam():
        path = find_camera(camera_spec)
        camera = open_camera(path)
        note(f"camera: {path} opened")
        return camera

    def open_display():
        lease, display = vive_display.open_vive(args.mode, timeout=0)
        display.started = False  # show() not called yet
        note("Vive: display opened")
        return lease, display

    def close_display(pair):
        lease, display = pair
        try:
            display.close()
        finally:
            lease.close()

    # The panel problem is Linux's (Intel + Xorg); Windows has no such repair.
    panel = PanelRefresher(not args.no_panel_refresh and not WINDOWS)
    camera = Link("camera", open_cam, lambda c: c.release())
    vive = Link("Vive", open_display, close_display)
    imu = Link("IMU", vive_hid.open_imu, lambda d: d.close()) if args.imu_raw else None
    tracker = vive_orientation.ImuTracker(log=note).start() if args.imu else None
    serial = None
    if tracker and not args.no_serial:
        serial = ct_serial.CtSerial(tracker.filter.angles, args.serial, log=note,
                                    echo=(lambda line: note(f"ESP32: {line}"))
                                    if args.serial_echo else None).start()
    # Unread, the headset's status reports make it restart about every 30 s.
    status = Link("headset status", vive_hid.open_status, lambda d: d.close())
    steamvr_checked = 0
    imu_shown = 0
    preview, preview_wanted, preview_shown = None, args.preview, 0
    headset_seen, headset_checked = True, 0
    frame = None
    frames, start = 0, None
    camera_black = False
    try:
        if terminal:
            print("Up/Down: zoom   Left/Right: move both   S/D: left eye   K/L: right eye   "
                  "W: save   R: reset   P: preview   Q: quit" + ("   C: center" if tracker else ""))
            keyboard.start()
        while args.seconds is None or start is None or time.monotonic() - start < args.seconds:
            new_image = False
            if cam := camera.get():
                waited = time.monotonic()
                try:
                    ok, image = cam.read()  # waits for the next image
                except cv2.error as error:
                    ok = False
                waited = time.monotonic() - waited
                if not ok:
                    camera.fail("sends no images")
                else:
                    if waited > 0.3:
                        note(f"camera: no image for {waited:.1f} s")
                    if is_black(image) != camera_black:
                        camera_black = not camera_black
                        note("camera: sends black images" if camera_black else "camera: image back")
                    frame, new_image = image, True
            if not new_image:
                time.sleep(0.05)  # no camera: keep the keys and the reconnections going

            keys = keyboard.read_keys()
            if b"q" in keys:
                break
            for key in keys:
                view = view.press(key)
            if b"w" in keys:
                try:
                    save_config(view, camera_spec)
                    note(f"view saved: {view}")
                except OSError as error:
                    note(f"cannot save to {CONFIG}: {error}")
            if b"p" in keys:
                preview_wanted = not (preview and not preview.closed)
                if not preview_wanted and preview:
                    preview.close()
            if preview_wanted and frame is not None and (
                    time.monotonic() - preview_shown >= 1 / max(args.preview_fps, 0.1)):
                preview_shown = time.monotonic()
                try:
                    if preview is None or preview.closed:
                        preview = preview_window.PreviewWindow("vive_cam: camera")
                    if not preview.show(frame):
                        preview_wanted = False  # closed with the mouse
                except OSError as error:
                    note(f"preview: {error}")
                    preview_wanted = False
            if tracker and b"c" in keys:
                tracker.filter.center()
            if tracker and time.monotonic() - imu_shown > 0.2:
                imu_shown = time.monotonic()
                angles = tracker.filter.angles()
                text = ("" if angles is None else
                        "roll {:+6.1f} pitch {:+6.1f} yaw {:+6.1f}  ".format(*angles))
                if serial:
                    text += serial.status() + "  "
                f = tracker.filter
                state = "hold still..." if angles is None else ("" if serial else
                                                                 f"bias {f.bias_source}")
                short = f"z{view.zoom:.2f} L{view.left:+} R{view.right:+}"
                lines = [f"{short}  {text}{state}"]
                if serial:
                    nmea = dict(serial.nmea)  # the serial thread keeps updating it
                    lines += [nmea[kind] for kind in sorted(nmea)]
                STATUS.show(lines)
            elif keys and not imu and not tracker:
                print(f"\r{view}         ", end="", flush=True)
            if imu and (fd := imu.get()) is not None:
                try:
                    sample = vive_hid.read_imu(fd)  # also empties the queue
                except OSError as error:
                    imu.fail(error)
                    sample = None
                if sample and time.monotonic() - imu_shown > 0.2:
                    imu_shown = time.monotonic()
                    print(f"\r{view}  {vive_hid.format_imu(sample)}", end="", flush=True)

            if (fd := status.get()) is not None:
                try:
                    vive_hid.drain(fd)
                except OSError as error:
                    status.fail(error)
            panel.poll()
            if vive.device:
                vive.device[1].pump()  # Windows: keep the headset window responding
            now = time.monotonic()
            if WINDOWS and now - steamvr_checked > 2:
                steamvr_checked = now
                if running := vive_platform.steamvr_running():
                    # SteamVR wants the headset: give everything back to it.
                    note(f"SteamVR started ({', '.join(running)}): vive_cam stops")
                    break
            if now - headset_checked > 0.5:
                # The headset can restart by itself; its USB vanishes for a few
                # seconds. The video output then needs a fresh start.
                headset_checked = now
                present = vive_hid.find_mainboard() is not None
                if headset_seen and not present:
                    vive.fail("headset disconnected or restarting")
                    panel.schedule()
                headset_seen = present
            if frame is None or now < next_draw or not (pair := vive.get()):
                continue  # nothing to show, over --fps, or no headset right now
            next_draw = max(next_draw + interval, now)
            display = pair[1]
            try:
                draw(display, frame, view)
                if not display.started:
                    display.show()
                    vive_display.power_on()  # again, now that a signal is there
                    if not args.no_flip:
                        display.enable_flip()
                    display.started = True
                    panel.schedule()
                    if start is None:
                        start = time.monotonic()
                elif not args.no_flip or display.always_present:
                    flipping = time.monotonic()
                    display.flip()
                    flipping = time.monotonic() - flipping
                    if flipping > 0.05:
                        note(f"Vive: display stalled for {flipping:.2f} s")
                frames += 1
            except (ViveError, OSError) as error:
                vive.fail(error)
                panel.schedule()
    except KeyboardInterrupt:
        pass
    finally:
        keyboard.restore()
        if preview:
            preview.close()
        if serial:
            serial.stop()
        if tracker:
            tracker.stop()
        for link in (imu, status, vive, camera):
            if link:
                link.close()
        vive_display.power_off_quietly()  # unfed screens would show noise
        vive_display.restore_desktop()  # Windows: the desktop as it was found
        if direct_mode and direct_mode.restore:
            print("\nGiving the headset back to SteamVR (Direct Display Mode on)...", flush=True)
            try:
                direct_mode.end()
            except (ViveError, OSError) as error:
                note(f"cannot turn SteamVR's Direct Display Mode on again: {error}. "
                     "Run: vivecam_mode.py steamvr")
            except KeyboardInterrupt:
                note("interrupted. To give the headset back to SteamVR: vivecam_mode.py steamvr")
        if panel.enabled:
            panel.schedule()  # stopping the Vive's signal can also break the panel
            print("\nRepairing the laptop panel...", flush=True)
            panel.finish()
    if frames:
        print(f"\n{frames / (time.monotonic() - start):.1f} images/s")
        if (view, camera_spec) != load_config():
            print(f"Not saved (press W to save). To reuse it: ./vive_cam.py {view}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
