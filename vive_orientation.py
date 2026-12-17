#!/usr/bin/env python3
"""Head orientation (roll, pitch, yaw) from the Vive's IMU, with gyro bias compensation.

    ./vive_orientation.py         print the angles until Ctrl+C (C + Enter: center)

Same method as camtrack (ref/fusion.py, ImuOrientationFilter, IMU-only mode):
  - The gyroscope is integrated into an orientation (quaternion); gravity,
    measured by the accelerometer, pulls roll and pitch to the true horizon.
  - The gyroscope's bias (its reading when still, which makes yaw drift) is
    measured at start, refined whenever the headset is put down, and saved
    between sessions in ~/.config/vivecam/imu_bias.json (Windows:
    %APPDATA%\\vivecam\\imu_bias.json).
  - Nothing measures yaw itself (no magnetometer): center() makes the current
    direction straight ahead. Two centerings a minute or more apart, looking
    ahead each time, also correct the bias from the drift seen in between.

Angles in degrees, with camtrack's signs (ref/ctppm.h):
    roll   positive = head tilted to the right
    pitch  positive = looking up
    yaw    positive = turned to the right
"""

import json
import math
import sys
import threading
import time

import vive_hid
import vive_platform
from vive_hid import ViveError

G = 9.80665
ACC_SCALE = 4 * G / 32768  # ±4 g full scale, in m/s²
GYRO_SCALE = 8.726646 / 32768  # ±500 °/s full scale, in rad/s
TICK_HZ = 48e6  # the IMU's sample clock
# IMU axes to head axes (x right, y up, z backwards): on this first-generation
# Vive, y and z point the other way (checked worn: level head = roll 0).
AXES = (1, -1, -1)

BIAS_FILE = vive_platform.config_dir() / "imu_bias.json"


# ------------------------------------------------------------------ quaternions
# (w, x, y, z), rotating head coordinates into world coordinates.

def q_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def q_normalize(q):
    n = math.sqrt(sum(c * c for c in q))
    return tuple(c / n for c in q)


def q_rotate(q, v):
    """Rotate vector v by quaternion q."""
    w, x, y, z = q_mul(q_mul(q, (0.0, *v)), (q[0], -q[1], -q[2], -q[3]))
    return x, y, z


def q_from_up(up):
    """Smallest rotation taking the head's measured "up" onto the world's +y."""
    ux, uy, uz = up
    n = math.sqrt(ux * ux + uy * uy + uz * uz)
    ux, uy, uz = ux / n, uy / n, uz / n
    # axis = up x (0, 1, 0), angle = acos(up . (0, 1, 0))
    axis = (-uz, 0.0, ux)
    s = math.sqrt(axis[0] ** 2 + axis[2] ** 2)
    if s < 1e-9:
        return (1.0, 0.0, 0.0, 0.0) if uy > 0 else (0.0, 1.0, 0.0, 0.0)
    angle = math.atan2(s, uy)
    k = math.sin(angle / 2) / s
    return q_normalize((math.cos(angle / 2), axis[0] * k, 0.0, axis[2] * k))


def euler(q):
    """Return (roll, pitch, yaw) in radians: yaw about up, then pitch, then roll."""
    w, x, y, z = q
    r02 = 2 * (x * z + w * y)
    r12 = 2 * (y * z - w * x)
    r22 = 1 - 2 * (x * x + y * y)
    r10 = 2 * (x * y + w * z)
    r11 = 1 - 2 * (x * x + z * z)
    pitch = math.asin(max(-1.0, min(1.0, -r12)))
    return math.atan2(r10, r11), pitch, math.atan2(r02, r22)


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


# ---------------------------------------------------------------------- filter

def q_from_rotvec(v):
    angle = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if angle < 1e-12:
        return (1.0, v[0] / 2, v[1] / 2, v[2] / 2)
    k = math.sin(angle / 2) / angle
    return (math.cos(angle / 2), v[0] * k, v[1] * k, v[2] * k)


class OrientationFilter:
    """Mahony-type complementary filter (head axes), as camtrack's ImuOrientationFilter.

    Gyro bias: measured at start if the headset is still, else taken from the
    last session; then refined over every 1 s window at rest (headset put down).
    Measured on a Vive: 0.12 °/s noise put down, never below 0.86 °/s worn.
    """

    INIT_SAMPLES = 600  # ~0.6 s still at start
    INIT_MAX_STD = 0.05  # rad/s: more than this during init = moving, start over
    REST_N = 1000  # samples (1 s)
    REST_STD = math.radians(0.25)  # gyro, per axis
    REST_ACC_STD = 0.15  # accelerometer, m/s², per axis
    REST_MAX_STEP = math.radians(0.5)  # further from the bias: a real slow turn

    # Learning from re-centering: between two manual centerings the user looks
    # "ahead", so the yaw left over is drift.
    LEARN_MIN_S = 60
    LEARN_MAX_YAW = math.radians(15)

    def __init__(self, tilt_gain=0.5, saved_bias=None, on_rest=None):
        self.kp = tilt_gain
        self.q = None  # None until initialized
        self.bias = [0.0, 0.0, 0.0]
        self.saved_bias = saved_bias
        self.bias_source = None  # "rest", "saved" or "approximate"
        self.on_rest = on_rest
        self.rest_count = 0
        self.yaw_offset = 0.0  # set by center()
        self.center_last = None  # (time, rest_count) of the last centering
        self.learned_deg_min = None
        self.last_tick = None
        self.lock = threading.Lock()
        self._sums_reset()

    def _sums_reset(self):
        self.n = 0
        self.sum = [0.0] * 6  # gyro xyz, acc xyz
        self.sum2 = [0.0] * 6

    def _sums_add(self, gyro, acc):
        self.n += 1
        for i, v in enumerate((*gyro, *acc)):
            self.sum[i] += v
            self.sum2[i] += v * v

    def _sums_stats(self):
        n = self.n
        mean = [s / n for s in self.sum]
        std = [math.sqrt(max(0.0, s2 / n - m * m)) for s2, m in zip(self.sum2, mean)]
        return mean, std

    @property
    def initialized(self):
        return self.q is not None

    def add(self, acc, gyro, tick):
        """One sample: acc in m/s², gyro in rad/s (head axes), tick from the IMU clock."""
        if self.last_tick is None:
            self.last_tick = tick
            return
        dt = ((tick - self.last_tick) & 0xFFFFFFFF) / TICK_HZ
        self.last_tick = tick
        if not 0 < dt < 0.05:
            return  # a gap (headset restarted): skip it
        with self.lock:
            if self.q is None:
                self._init(acc, gyro)
            else:
                self._track_rest(acc, gyro, dt)
                self._integrate(acc, gyro, dt)

    def _init(self, acc, gyro):
        self._sums_add(gyro, acc)
        if self.n < self.INIT_SAMPLES:
            return
        mean, std = self._sums_stats()
        self._sums_reset()
        if max(std[:3]) > self.INIT_MAX_STD:
            return  # moving: start over
        if max(std[:3]) <= self.REST_STD:
            self.bias, self.bias_source = mean[:3], "rest"
        elif self.saved_bias is not None:
            # worn: the mean would include the head's motion
            self.bias, self.bias_source = list(self.saved_bias), "saved"
        else:
            self.bias, self.bias_source = mean[:3], "approximate"
        self.q = q_from_up(mean[3:])
        self.yaw_offset = euler(self.q)[2]  # the direction at start is straight ahead

    def _track_rest(self, acc, gyro, dt):
        """Gather a 1 s window; if the headset is put down, refine the bias."""
        if not dt < 0.01:
            self._sums_reset()
            return
        self._sums_add(gyro, acc)
        if self.n < self.REST_N:
            return
        mean, std = self._sums_stats()
        self._sums_reset()
        if max(std[:3]) > self.REST_STD or max(std[3:]) > self.REST_ACC_STD:
            return
        err = [m - b for m, b in zip(mean[:3], self.bias)]
        # an approximate start can be wrong by more than REST_MAX_STEP
        if (self.bias_source != "approximate"
                and math.sqrt(sum(e * e for e in err)) > self.REST_MAX_STEP):
            return
        rate = 1.0 if self.bias_source != "rest" else 0.2
        self.bias = [b + rate * e for b, e in zip(self.bias, err)]
        self.bias_source = "rest"
        self.rest_count += 1
        if self.on_rest:
            self.on_rest(list(self.bias))

    def _integrate(self, acc, gyro, dt):
        w = [g - b for g, b in zip(gyro, self.bias)]
        norm = math.sqrt(sum(c * c for c in acc))
        if 0.85 * G < norm < 1.15 * G:  # not accelerating much: acc points up
            a = [c / norm for c in acc]
            v = q_rotate((self.q[0], -self.q[1], -self.q[2], -self.q[3]), (0.0, 1.0, 0.0))
            # Turning by (a x v) brings the estimated up (v) toward the measured one (a).
            e = (a[1] * v[2] - a[2] * v[1], a[2] * v[0] - a[0] * v[2], a[0] * v[1] - a[1] * v[0])
            w = [wi + self.kp * ei for wi, ei in zip(w, e)]
        self.q = q_normalize(q_mul(self.q, q_from_rotvec([c * dt for c in w])))

    def angles(self):
        """Return (roll, pitch, yaw) in degrees, or None before initialization.

        Signs as camtrack: roll + = tilted right, pitch + = up, yaw + = right.
        """
        with self.lock:
            if self.q is None:
                return None
            roll, pitch, yaw = euler(self.q)  # here roll and yaw are positive to the left
        return -math.degrees(roll), math.degrees(pitch), -math.degrees(wrap(yaw - self.yaw_offset))

    def center(self):
        """Make the current direction straight ahead (yaw 0; roll and pitch stay true).

        Two centerings at least a minute apart, with the headset worn in between,
        also correct the gyro bias from the yaw drift seen between them.
        """
        with self.lock:
            if self.q is None:
                return
            now = time.monotonic()
            yaw = wrap(euler(self.q)[2] - self.yaw_offset)
            last, self.center_last = self.center_last, (now, self.rest_count)
            if (last is not None and now - last[0] >= self.LEARN_MIN_S
                    and abs(yaw) <= self.LEARN_MAX_YAW and last[1] == self.rest_count):
                rate = yaw / (now - last[0])
                # world "up" in head axes; only half: "ahead" is only known to a few degrees
                up = q_rotate((self.q[0], -self.q[1], -self.q[2], -self.q[3]), (0.0, 1.0, 0.0))
                self.bias = [b + 0.5 * rate * u for b, u in zip(self.bias, up)]
                self.learned_deg_min = math.degrees(rate) * 60
            self.yaw_offset = euler(self.q)[2]


# ----------------------------------------------------------- bias persistence

def load_bias():
    try:
        bias = json.loads(BIAS_FILE.read_text())["gyro_bias_rad_s"]
        if len(bias) == 3 and all(abs(float(b)) < 0.1 for b in bias):
            return [float(b) for b in bias]
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return None


def bias_saver():
    """Return on_rest(bias), which saves the bias at most every 10 s."""
    last = [-1e9]

    def save(bias):
        if time.monotonic() - last[0] < 10:
            return
        last[0] = time.monotonic()
        try:
            BIAS_FILE.parent.mkdir(parents=True, exist_ok=True)
            temporary = BIAS_FILE.with_suffix(".tmp")
            temporary.write_text(json.dumps({"gyro_bias_rad_s": bias}) + "\n")
            temporary.replace(BIAS_FILE)
        except OSError:
            pass

    return save


# ---------------------------------------------------------------------- reader

def head_sample(raw):
    """Raw IMU tuple -> (acc m/s², gyro rad/s, tick), in head axes."""
    ax, ay, az, gx, gy, gz, tick, _seq = raw
    acc = [s * v * ACC_SCALE for s, v in zip(AXES, (ax, ay, az))]
    gyro = [s * v * GYRO_SCALE for s, v in zip(AXES, (gx, gy, gz))]
    return acc, gyro, tick


class ImuTracker:
    """Read every IMU sample in a background thread and keep the orientation.

    Survives the headset being unplugged or restarting: errors go to log(),
    and the IMU is reopened every 2 seconds.
    """

    def __init__(self, log=print):
        self.log = log
        self.filter = OrientationFilter(saved_bias=load_bias(), on_rest=bias_saver())
        self.samples = 0
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start()
        return self

    def stop(self):
        self.stop_event.set()
        self.thread.join(timeout=2)

    def _run(self):
        error = None
        while not self.stop_event.is_set():
            fd = status = None
            try:
                fd = vive_hid.open_imu()
                # Unread, the headset's status reports make it restart every ~30 s.
                status = vive_hid.open_status()
                if error:
                    self.log("IMU: back")
                error = None
                self._read(fd, status)
            except (ViveError, OSError) as failure:
                message = str(failure).splitlines()[0]
                if message != error:
                    self.log(f"IMU: {message} (retrying every 2 s)")
                    error = message
                self.stop_event.wait(2)
            finally:
                for handle in (fd, status):
                    if handle is not None:
                        handle.close()

    def _read(self, fd, status):
        last_seq = None
        while not self.stop_event.is_set():
            data = fd.read(0.5)
            if data is None:
                raise ViveError("no data")
            vive_hid.drain(status)
            while data is not None:
                report, data = data, fd.read(0)
                if len(report) < 52 or report[0] != vive_hid.IMU_REPORT_ID:
                    continue
                # Each report repeats the last 3 samples: keep the new ones, oldest first.
                samples = [vive_hid.struct.unpack_from(vive_hid.IMU_SAMPLE, report, 1 + 17 * i)
                           for i in range(3)]
                if last_seq is None:
                    last_seq = (max(s[7] for s in samples) - 1) & 0xFF
                new = [s for s in samples if 0 < (s[7] - last_seq) & 0xFF < 128]
                new.sort(key=lambda s: (s[7] - last_seq) & 0xFF)
                for raw in new:
                    self.filter.add(*head_sample(raw))
                    self.samples += 1
                if new:
                    last_seq = new[-1][7]

    def status(self):
        f = self.filter
        if f.q is None:
            return "hold still..."
        learned = "" if f.learned_deg_min is None else f", drift learned {f.learned_deg_min:+.2f}°/min"
        return f"bias: {f.bias_source} ({f.rest_count} at rest){learned}"


def _read_line_linux(keyboard):
    """Linux: True if "c" + Enter was typed; `keyboard` empties once input closes."""
    import select
    if select.select(keyboard, [], [], 0.2)[0]:
        line = sys.stdin.readline()
        if not line:
            keyboard.clear()  # input closed: stop watching it
        return line.strip().lower() == "c"
    if not keyboard:
        time.sleep(0.2)
    return False


def main():
    tracker = ImuTracker().start()
    keyboard = [sys.stdin]
    keys = vive_platform.Keyboard() if vive_platform.WINDOWS else None
    print("Hold the headset still for a moment. Type C" + ("" if keys else " + Enter")
          + " to center, Ctrl+C to stop.")
    try:
        while True:
            if keys:
                time.sleep(0.2)
                center = b"c" in keys.read_keys()
            else:
                center = _read_line_linux(keyboard)
            if center:
                tracker.filter.center()
            angles = tracker.filter.angles()
            text = ("" if angles is None else
                    "roll {:+6.1f}  pitch {:+6.1f}  yaw {:+6.1f}  ".format(*angles))
            print(f"\r{text}{tracker.status()}      ", end="", flush=True)
    except KeyboardInterrupt:
        print()
    finally:
        tracker.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
