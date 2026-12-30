# ======================================================================================================
# 1. THE ROBOT: the AUBO SDK, the arm's kinematics, Look At, saved paths and cameras.
#    Nothing here depends on your program: the parts to change are 2 (connection) and 3 (your blocks).
#    Poses are lists of 6 numbers [x, y, z, rx, ry, rz] in metres and radians in the arm's base frame,
#    joints are lists of 6 angles in radians.
# ======================================================================================================
import collections
import datetime
import importlib.util
import json
import math
import os
import random
import signal
import struct
import subprocess
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "data")
SIMULATE = "--simulate" in sys.argv   # run without a robot: the moves are only timed and logged


class ProgramError(Exception):
    """Something the program can't go on from: it stops the arm and ends."""


class RobotFault(ProgramError):
    """Trouble with the robot itself: a try block doesn't hold it, the program ends."""


class ProgramStop(BaseException):
    """The program ends without an error (it was stopped, or another part of it failed)."""


class PartStop(BaseException):
    """A stop block: ends the part of the program it is in."""


class Interrupted(Exception):
    """A move was ended by robot.interrupt()."""


# ---------------------------------------------------------------- logging and time
def log(*text, kind="Log"):
    print("%s  %s: %s" % (datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3], kind, " ".join(show(t) for t in text)), flush=True)


def warn(*text):
    log(*text, kind="Warning")


def error(text):
    """An error block: the program stops here."""
    raise ProgramError(show(text) or "stopped by an error block")


def failed(problem):
    """Something in a try block couldn't be done: the lines after this one say what happens then. Trouble with the robot
    or in another part of the program still ends it."""
    if isinstance(problem, RobotFault) or problem is _Run.failed:
        raise problem
    log("try: %s" % problem, kind="Info")


def show(v):
    """A value as the app writes it: poses in m and degrees, joints in degrees."""
    if isinstance(v, Pose):
        return "x %.3f  y %.3f  z %.3f m  rx %.1f  ry %.1f  rz %.1f deg" % (*v[:3], *np.degrees(v[3:]))
    if isinstance(v, Joints):
        return "  ".join("J%d %.1f" % (i + 1, a) for i, a in enumerate(np.degrees(v))) + " deg"
    if isinstance(v, float) and math.isfinite(v):
        return ("%.4f" % v).rstrip("0").rstrip(".") if abs(v) >= 5e-5 else "0"
    return str(v)


def join(a, b):
    return show(a) + show(b)


class _Run:
    """What all parts of the program share."""
    stop = threading.Event()
    failed = None            # the error of a thread or of a move that nobody waits for
    threads = {}
    scripts = []             # scripts started by run_script
    started = timer = time.perf_counter()


def check():
    """End this part of the program when it has been stopped or another part failed."""
    if _Run.stop.is_set():
        raise ProgramStop()
    if _Run.failed is not None and threading.current_thread() is threading.main_thread():
        raise _Run.failed


def wait(seconds):
    """A delay block. wait(0) only gives the other threads a turn."""
    end = time.perf_counter() + seconds
    while True:
        check()
        left = end - time.perf_counter()
        time.sleep(max(0.001, min(left, 0.02)))
        if left <= 0:
            return


def wait_until(condition, timeout=10):
    """Wait for condition() to be true; after `timeout` seconds the program stops (0 = wait for ever)."""
    t0 = time.perf_counter()
    while not condition():
        if timeout > 0 and time.perf_counter() - t0 >= timeout:
            raise ProgramError("still waiting after %g s" % timeout)
        wait(0.02)


def wait_for_continue():
    """Pauses this part of the program until you press Enter."""
    try:
        input("Waiting: press Enter to go on ")
    except EOFError:                 # on Windows Ctrl+C ends the waiting this way
        raise KeyboardInterrupt() from None
    check()


def timer():
    return round(time.perf_counter() - _Run.timer, 3)


def reset_timer():
    _Run.timer = time.perf_counter()


def stop_here():
    """A stop block: ends the main program, or the thread it is called in. The others go on."""
    raise PartStop()


def _guard(work, *args):
    """Runs beside the main program: an error in here ends the whole program."""
    try:
        work(*args)
    except (ProgramStop, PartStop, Interrupted):
        pass
    except Exception as e:
        if _Run.failed is None:
            _Run.failed = e


def start_thread(blocks):
    """Run a function beside the main program. Only the main program may move the arm."""
    old = _Run.threads.get(blocks.__name__)
    if old is not None and old.is_alive():
        return warn("%s is still running: it isn't started again" % blocks.__name__)
    t = _Run.threads[blocks.__name__] = threading.Thread(target=_guard, args=(blocks,), daemon=True)
    t.start()


# ---------------------------------------------------------------- numbers
def same(a, b):
    """Equal, with numbers compared to within a billionth (0.1 + 0.2 is 0.3)."""
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return abs(a - b) < 1e-9
    if a is None or b is None:
        return a is b
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        if isinstance(a, (Pose, Joints)) and isinstance(b, (Pose, Joints)) and type(a) is not type(b):
            return False
        return len(a) == len(b) and all(same(x, y) for x, y in zip(a, b))
    return show(a) == show(b)


def less(a, b):
    """a < b, but not when they are the same but for the rounding of fractions."""
    return a < b and not same(a, b)


def given(v):
    """None can't be used where a value is needed."""
    if v is None:
        raise ProgramError("got None here: check for it with an if block first, or use a try block")
    return v


def number(v):
    """What a script's function returned or a variable holds, as a number."""
    given(v)
    try:
        return v if isinstance(v, (int, float)) else float(v)
    except (TypeError, ValueError):
        raise ProgramError("needs a number, but got " + show(v)[:60]) from None


def rounded(v):
    return math.floor(abs(v) + 0.5) * (1 if v >= 0 else -1)


def random_number(a, b):
    a, b = min(a, b), max(a, b)
    return random.randint(int(a), int(b)) if a == int(a) and b == int(b) and b - a > 1 else random.uniform(a, b)


# ---------------------------------------------------------------- poses and joints
class Pose(list):
    """[x, y, z, rx, ry, rz] in m and rad; q: the joints it was made from, if any."""
    q = None


class Joints(list):
    """Six joint angles in rad."""


def pose(x, y, z, rx, ry, rz, unit="deg"):
    k = math.pi / 180 if unit == "deg" else 1.0
    return Pose([x, y, z, rx * k, ry * k, rz * k])


def joints(j1, j2, j3, j4, j5, j6, unit="deg"):
    k = math.pi / 180 if unit == "deg" else 1.0
    return robot.arm.checked([j * k for j in (j1, j2, j3, j4, j5, j6)])


def as_pose(v):
    if isinstance(given(v), Pose):
        return v
    try:
        v = [float(x) for x in v]
    except (TypeError, ValueError):
        v = []
    if len(v) != 6:
        raise ProgramError("a pose is a list of 6 numbers (x, y, z in m, rx, ry, rz in rad)")
    return Pose(v)


def as_joints(v):
    if isinstance(given(v), Joints):
        return v
    try:
        v = [float(x) for x in v]
    except (TypeError, ValueError):
        v = []
    if len(v) != 6:
        raise ProgramError("joints are a list of 6 angles (rad)")
    return robot.arm.checked(v)


def pose_value(p, name):
    """One value of a pose: x, y, z in m, rx, ry, rz in degrees."""
    i = ("x", "y", "z", "rx", "ry", "rz").index(name)
    v = as_pose(p)[i]
    return v if i < 3 else math.degrees(v)


def joint_value(q, number):
    """One joint's angle in degrees."""
    return math.degrees(as_joints(q)[number - 1])


def rot_vec(v):
    """Rotation matrix of a rotation vector (axis x angle)."""
    a = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if a < 1e-12:
        return np.eye(3)
    x, y, z = v[0] / a, v[1] / a, v[2] / a
    c, s = math.cos(a), math.sin(a)
    t = 1 - c
    return np.array([[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
                     [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
                     [t * x * z - s * y, t * y * z + s * x, t * z * z + c]])


def vec_rot(m):
    """Rotation vector of a rotation matrix."""
    w = np.array([m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1]]) / 2
    s, c = math.sqrt(w @ w), (m[0, 0] + m[1, 1] + m[2, 2] - 1) / 2
    if s > 1e-9:
        return w * (math.atan2(s, c) / s)
    if c > 0:
        return w
    d = np.sqrt(np.maximum((np.diag(m) + 1) / 2, 0))   # half a turn: the axis from the diagonal, signs from the largest part
    i = int(np.argmax(d))
    axis = m[:, i] + np.eye(3)[i]
    return axis / np.linalg.norm(axis) * math.pi


def matrix(p):
    """4 x 4 matrix of a pose: R = Rz Ry Rx."""
    m = np.eye(4)
    m[:3, :3] = rot_vec([0, 0, p[5]]) @ rot_vec([0, p[4], 0]) @ rot_vec([p[3], 0, 0])
    m[:3, 3] = p[:3]
    return m


def pose_of(m):
    ry = math.asin(max(-1.0, min(1.0, -m[2, 0])))
    if abs(m[2, 0]) < 0.999999:
        rx, rz = math.atan2(m[2, 1], m[2, 2]), math.atan2(m[1, 0], m[0, 0])
    else:
        rx, rz = 0.0, math.atan2(-m[0, 1], m[1, 1])
    return Pose([float(m[0, 3]), float(m[1, 3]), float(m[2, 3]), rx, ry, rz])


def inverse(m):
    o = np.eye(4)
    o[:3, :3] = m[:3, :3].T
    o[:3, 3] = -m[:3, :3].T @ m[:3, 3]
    return o


def turn_part(a, b, u):
    """The rotation u (0 to 1) of the way from a to b."""
    return rot_vec(vec_rot(b @ a.T) * u) @ a


class Arm:
    """Forward and inverse kinematics from the arm model in data/robot.json, in the world frame of the app."""

    def __init__(self, d):
        self.base = np.array(d["base"])
        self.chain = [(np.array(j["origin"]), None if j["axis"] is None else np.array(j["axis"], float)) for j in d["chain"]]
        self.lower, self.upper = np.array(d["lower"]), np.array(d["upper"])

    def frames(self, q):
        """The flange's matrix, and every joint's axis and origin."""
        m, axes, origins, i = self.base, [], [], 0
        for origin, axis in self.chain:
            m = m @ origin
            if axis is not None:
                axes.append(m[:3, :3] @ axis)
                origins.append(m[:3, 3])
                r = np.eye(4)
                r[:3, :3] = rot_vec(axis * q[i])
                m = m @ r
                i += 1
        return m, axes, origins

    def flange(self, q):
        return self.frames(q)[0]

    def solve(self, target, near):
        """Joints that put the flange at `target`, from the solution nearest `near`, or None."""
        q, damp, last = np.array(near, float), 0.02, 1e9
        for _ in range(60):
            m, axes, origins = self.frames(q)
            dp, dr = target[:3, 3] - m[:3, 3], vec_rot(target[:3, :3] @ m[:3, :3].T)
            pe, ae = math.sqrt(dp @ dp), math.sqrt(dr @ dr)
            if pe < 1e-4 and ae < 5e-4:
                q = self.near(q, near)
                return q if self.inside(q) else None
            err = pe + ae * 0.2
            damp = max(1e-4, damp * 0.5) if err < last else min(1.0, damp * 4)
            last = min(last, err)
            e = np.concatenate([dp * min(1.0, 0.25 / max(pe, 1e-9)), dr * min(1.0, 0.6 / max(ae, 1e-9))])
            jac = np.empty((6, 6))
            for k in range(6):
                a, r = axes[k], m[:3, 3] - origins[k]
                jac[:, k] = (a[1] * r[2] - a[2] * r[1], a[2] * r[0] - a[0] * r[2], a[0] * r[1] - a[1] * r[0], a[0], a[1], a[2])
            q = q + jac.T @ np.linalg.solve(jac @ jac.T + damp * damp * np.eye(6), e)
        return None

    def solve_any(self, target, near):
        """solve(), then from a few usual arm shapes."""
        d = math.pi / 180
        best = None
        for seed in (near, [0, 0, 90 * d, 0, 90 * d, 0], [0, 30 * d, 100 * d, 0, 90 * d, 0], [90 * d, 0, 90 * d, 0, 90 * d, 0], [-90 * d, 0, 90 * d, 0, 90 * d, 0]):
            q = self.solve(target, seed)
            if q is None:
                continue
            q = self.near(q, near)
            if seed is near:
                return q
            if best is None or np.max(np.abs(q - near)) < np.max(np.abs(best - near)):
                best = q
        return best

    def near(self, q, other):
        """Every joint by whole turns as near to `other` as its limits allow."""
        o = np.array(q, float)
        for i in range(6):
            turns = [v for v in (o[i] + k * 2 * math.pi for k in range(-3, 4)) if self.lower[i] - 1e-6 <= v <= self.upper[i] + 1e-6]
            if turns:
                o[i] = min(turns, key=lambda v: abs(v - other[i]))
        return o

    def inside(self, q):
        return bool(np.all(q >= self.lower - 1e-3) and np.all(q <= self.upper + 1e-3))

    def checked(self, q):
        for i in range(6):
            if not self.lower[i] - 1e-6 <= q[i] <= self.upper[i] + 1e-6:
                raise ProgramError("J%d is outside its limits (%.0f to %.0f deg)" % (i + 1, math.degrees(self.lower[i]), math.degrees(self.upper[i])))
        return Joints(float(x) for x in q)


class Speed:
    """One move's speed: speeds up, holds and slows down along whichever of distance and turn takes longest."""
    LIN_ACC, RAD, RAD_ACC = 1.2, math.radians(60), math.radians(80)

    def __init__(self, dist, turn, percent, max_mps, joint=False):
        self.dist, self.turn, self.max_mps, self.joint = dist, turn, max_mps, joint
        self.set(percent)

    @staticmethod
    def _time(d, v, a):
        return 0.0 if d <= 0 else 2 * math.sqrt(d / a) if d <= v * v / a else d / v + v / a

    def set(self, percent):
        p = max(0.0001, min(100.0, percent)) / 100
        tl, tr = self._time(self.dist, p * self.max_mps, self.LIN_ACC), self._time(self.turn, p * self.RAD, self.RAD_ACC)
        turning = tr > tl
        self._d, self._v, self._a = (self.turn, p * self.RAD, self.RAD_ACC) if turning else (self.dist, p * self.max_mps, self.LIN_ACC)
        self.time = max(tl, tr)
        # moveLine takes m/s, or rad/s when the tool moves less than 1 mm
        k = self.dist / self.turn if turning and not self.joint and self.dist >= 1e-3 else 1.0
        if not turning and not self.joint and self.dist < 1e-3 and self.turn > 1e-4:
            k = self.turn / self.dist
        self.v, self.a = self._v * k, self._a * k
        return self

    def nothing(self):
        return self.dist < 1e-5 and self.turn < 1e-4

    def fit(self, seconds):
        """The speed that makes the move take this long; False when even 100 % is too slow."""
        if seconds <= self.set(100).time:
            return seconds >= self.time - 0.005
        lo, hi = 0.0001, 100.0
        for _ in range(60):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if self.set(mid).time > seconds else (lo, mid)
        self.set(hi)
        return True

    def part(self, t):
        """How much of the move is done after t seconds (0 to 1)."""
        if self._d <= 0 or t >= self.time:
            return 1.0
        if t <= 0:
            return 0.0
        ta = min(self._v / self._a, self.time / 2)
        if t < ta:
            s = self._a * t * t / 2
        elif t < self.time - ta:
            s = self._a * ta * ta / 2 + self._a * ta * (t - ta)
        else:
            s = self._d - self._a * (self.time - t) ** 2 / 2
        return min(1.0, max(0.0, s / self._d))


# ---------------------------------------------------------------- the arm
class Robot:
    """One AUBO arm through pyaubo_sdk. Moves run one at a time, like the app's program mode."""
    PATH_BUFFER = "prog"

    def __init__(self, ip, port=30004, user="aubo", password="123456"):
        self.ip, self.port, self.user, self.password = ip, port, user, password
        with open(os.path.join(DATA, "robot.json"), encoding="utf-8") as f:
            self.setup = json.load(f)
        self.arm = Arm(self.setup)
        self._lock = threading.RLock()          # one SDK call at a time
        self._client = self._motion = self._state = self._io = self._manage = None
        self._percent, self._seconds = 100.0, None
        self._pendant = None                    # the teach pendant's speed, put back at the end
        self._q = np.array(self.setup["start"]) # the joints as last commanded or read
        self._outputs = [False] * 4
        self._outputs_ready = False
        self._busy = None                       # the thread of a move nobody waits for
        self._moving = False
        self._cut = False
        self._uploaded = None
        self._facing = None                     # Look At: what the moves arrive facing

    # ------------------------------------------------------------ connection
    def connect(self):
        if SIMULATE:
            return log("simulating: no robot is used", kind="Info")
        import pyaubo_sdk
        c = self._client = pyaubo_sdk.RpcClient()
        c.setRequestTimeout(3000)
        c.connect(self.ip, self.port)
        if not c.hasConnected():
            raise RobotFault("can't connect to the robot at %s:%s" % (self.ip, self.port))
        c.login(self.user, self.password)
        names = c.getRobotNames()
        if not names:
            raise ProgramError("the controller has no robot")
        r = c.getRobotInterface(names[0])
        self._motion, self._state, self._io, self._manage = r.getMotionControl(), r.getRobotState(), r.getIoControl(), r.getRobotManage()
        r.getRobotConfig().setTcpOffset([0.0] * 6)    # poses are the flange's
        self._pendant = self._call(self._motion.getSpeedFraction)
        self._percent = max(1.0, min(100.0, self._pendant * 100))
        self.read_joints()
        log("connected to %s at %s" % (names[0], self.ip), kind="Info")

    def prepare(self):
        """Right before the program: the blocks' speed is the real speed, so the pendant's % waits until the end."""
        if not SIMULATE:
            self._ready()
            self._call(self._motion.clearPath)
            self._call(self._motion.startMove)
            self._call(self._motion.setSpeedFraction, 1.0)

    def close(self, stop=False):
        """stop: something went wrong, nothing may keep moving."""
        if SIMULATE or self._client is None:
            return
        try:
            if stop:
                self.stop()
            if self._pendant is not None:
                self._call(self._motion.setSpeedFraction, self._pendant)
            self._client.logout()
            self._client.disconnect()
        except Exception as e:
            log("closing the connection: %s" % e, kind="Info")

    def _call(self, f, *args):
        with self._lock:
            return f(*args)

    def _send(self, what, f, *args):
        """A command the controller has to accept (code 0)."""
        with self._lock:
            check()
            code = f(*args)
        if isinstance(code, (int, float)) and code != 0:
            raise RobotFault("the robot refused %s (code %d)" % (what, code))

    def trouble(self):
        """Why the arm must not move now, or None."""
        mode = str(self._call(self._state.getSafetyModeType)).split(".")[-1]
        if "EmergencyStop" in mode:
            return "emergency stop"
        if mode in ("ProtectiveStop", "SafeguardStop") or self._call(self._state.isCollisionOccurred):
            return "protective stop"
        return "robot fault" if mode in ("Fault", "Violation") else None

    def _ready(self):
        why = self.trouble()
        if why:
            raise RobotFault("the robot can't move: " + why)

    def stop(self):
        """Stop the arm in whatever it does."""
        if SIMULATE:
            return
        for f, a in ((self._motion.stopMove, (True, True)), (self._motion.stopJoint, (8.0,)), (self._motion.stopLine, (4.0, 8.0)), (self._motion.clearPath, ())):
            try:
                self._call(f, *a)
            except Exception:
                pass

    def emergency_stop(self):
        """Quick stop, then power off, which closes the joint brakes. It goes over the network: it doesn't replace the red
        button on the teach pendant."""
        if SIMULATE or self._motion is None:
            return
        got = self._lock.acquire(timeout=0.5)    # whatever another thread is waiting for must not hold this up
        try:
            for f, a in ((self._motion.stopMove, (True, True)), (self._motion.stopJoint, (15.0,))):
                try:
                    f(*a)
                except Exception:
                    pass
            end = time.perf_counter() + 0.6
            while time.perf_counter() < end:
                try:
                    if self._state.isSteady():
                        break
                except Exception:
                    break
                time.sleep(0.02)
            code = self._manage.poweroff()
            if code:
                log("the arm stopped, but it refused to power off (code %s)" % code, kind="Error")
            else:
                log("emergency stop: the arm is stopped and powered off. Power it on again from the teach pendant", kind="Error")
        finally:
            if got:
                self._lock.release()

    # ------------------------------------------------------------ where the arm is
    def read_joints(self):
        if not SIMULATE:
            q = self._call(self._state.getJointPositions)
            if q is None or len(q) < 6:
                raise RobotFault("can't read the robot's joints")
            self._q = np.array(q[:6], float)
        return Joints(float(x) for x in self._q)

    def read_pose(self):
        q = self.read_joints()
        return self.joints_to_pose(q)

    def joints_to_pose(self, q):
        q = as_joints(q)
        p = pose_of(inverse(self.arm.base) @ self.arm.flange(q))
        p.q = q
        return p

    def pose_to_joints(self, p):
        """Joints that reach a pose: the solution nearest to where the arm is."""
        p = as_pose(p)
        if p.q is not None:
            return p.q
        q = self.arm.solve_any(self.arm.base @ matrix(p), np.array(self.read_joints()))
        if q is None:
            raise ProgramError("the arm can't reach this pose")
        return Joints(float(x) for x in q)

    def ik_solvable(self, a, b, line=True):
        """Can the arm get from pose a to pose b? line: along the straight line move() takes; else only both poses count."""
        a, b, base = as_pose(a), as_pose(b), self.arm.base
        q0 = a.q if a.q is not None else self.arm.solve_any(base @ matrix(a), np.array(self.read_joints()))
        if q0 is None:
            return False
        q0, a, end = np.array(q0), matrix(a), matrix(b)
        if not line:
            return b.q is not None or self.arm.solve_any(base @ end, q0) is not None
        turn = float(np.linalg.norm(vec_rot(end[:3, :3] @ a[:3, :3].T)))
        speed = Speed(float(np.linalg.norm(end[:3, 3] - a[:3, 3])), turn, 100, self.setup["max_mps"])
        try:
            return speed.nothing() or bool(self._line(q0, a, end, speed))
        except ProgramError:
            return False

    def offset_pose(self, a, b, frame="base"):
        """b added to a: along the base's axes, or along a's own (tool) axes."""
        a, b = matrix(as_pose(a)), matrix(as_pose(b))
        if frame == "tool":
            return pose_of(a @ b)
        m = np.eye(4)
        m[:3, :3], m[:3, 3] = b[:3, :3] @ a[:3, :3], a[:3, 3] + b[:3, 3]
        return pose_of(m)

    def offset_joints(self, a, b):
        return self.arm.checked([x + y for x, y in zip(as_joints(a), as_joints(b))])

    # ------------------------------------------------------------ speed
    def set_speed(self, percent):
        """Speed of every move after this one, 1 to 100 %."""
        if percent <= 0:
            raise ProgramError("the speed must be over 0 %")
        if percent > 100:
            warn("%g%% is over the most: 100%% is used" % percent)
        self._percent, self._seconds = min(100.0, percent), None

    def set_move_time(self, seconds):
        """Every move after this one takes this long, until set_speed."""
        if seconds <= 0:
            raise ProgramError("the time must be over 0 s")
        self._seconds = seconds

    # ------------------------------------------------------------ moves
    def start_at(self, target, percent=25):
        """The start block: all joints to the start pose, slowly."""
        target = as_pose(target)
        q = getattr(target, "q", None) or self.pose_to_joints(target)
        if SIMULATE:
            self._q = np.array(q)
            return
        self._start(self._move, True, True, q, percent, None)

    def move(self, target, wait=True):
        """Straight line (moveLine) to a pose. wait=False: the program goes on while the arm is on its way."""
        self._start(self._move, wait, False, self._faced(as_pose(target)), self._percent, self._seconds)

    def move_joints(self, target, wait=True):
        """All joints at once (moveJoint)."""
        self._start(self._move, wait, True, as_joints(target), self._percent, self._seconds)

    def move_arc(self, via, target, wait=True):
        """An arc from where the tool is, through via's place, to a pose. The tool turns evenly to the
        target's rx, ry, rz; via's own aren't used."""
        self._start(self._arc, wait, as_pose(via), self._faced(as_pose(target)), self._percent, self._seconds)

    def move_spline(self, *points, wait=True):
        """One smooth curve through poses and joints, without stopping at them."""
        if len(points) < 2:
            raise ProgramError("a spline needs at least two points")
        self._start(self._spline, wait, points, self._percent, self._seconds)

    def move_path(self, name, wait=True):
        """A saved path (data/paths) at its own speed; first to its start at the set speed."""
        path = _load(os.path.join("paths", name + ".json"), None)
        if path is None:
            raise ProgramError("no path %s in data/paths" % name)
        if path["too_fast"]:
            if not SIMULATE:
                raise ProgramError("%s is too fast for the arm: %s" % (name, path["too_fast"]))
            warn("%s is too fast for the arm: %s" % (name, path["too_fast"]))
        self._start(self._path, wait, name, path, self._percent, self._seconds)

    def is_moving(self):
        return self._moving

    def interrupt(self):
        """End the move that is going on and wait until the arm stands."""
        if self._moving:
            self._cut = True
            while self._moving and self._cut:
                wait(0.005)

    def wait_until_still(self):
        if self._busy is not None:
            while self._busy.is_alive():
                wait(0.01)
            check()

    def _start(self, work, wait_for_it, *args):
        if threading.current_thread() is not threading.main_thread():
            raise ProgramError("only the main program may move the arm, not a thread")
        if self._busy is not None and self._busy.is_alive():
            warn("the arm is still on the move before: this one waits for it")
            self.wait_until_still()
        check()
        self._moving, self._cut = True, False
        if wait_for_it:
            self._run_move(work, *args)
        else:
            self._busy = threading.Thread(target=_guard, args=(self._run_move, work) + args, daemon=True)
            self._busy.start()

    def _run_move(self, work, *args):
        try:
            work(*args)
        except Interrupted:
            pass
        finally:
            self._moving = self._cut = False

    def _tick(self, seconds=0.01):
        wait(seconds)
        if self._cut:
            raise Interrupted()

    def _halt(self):
        """Stop in the middle of a move, ready for the next one."""
        if SIMULATE:
            return
        self.stop()
        last = None
        for _ in range(80):
            time.sleep(0.025)
            q = np.array(self.read_joints())
            if last is not None and np.max(np.abs(q - last)) < 2e-4:
                break
            last = q
        self._call(self._motion.clearPath)
        self._call(self._motion.startMove)

    def _move(self, joint, target, percent, seconds):
        q0 = np.array(self.read_joints())
        base = self.arm.base
        if joint:
            speed = Speed(0, float(np.max(np.abs(np.array(target) - q0))), percent, self.setup["max_mps"], True)
        else:
            a, b = inverse(base) @ self.arm.flange(q0), matrix(target)
            turn = float(np.linalg.norm(vec_rot(b[:3, :3] @ a[:3, :3].T)))
            speed = Speed(float(np.linalg.norm(b[:3, 3] - a[:3, 3])), turn, percent, self.setup["max_mps"])
        if speed.nothing():
            return
        self._fit(speed, seconds)
        way = [q0, np.array(target)] if joint else self._line(q0, a, b, speed)
        if not SIMULATE:
            self._ready()
            self._send("the move", self._motion.moveJoint if joint else self._motion.moveLine, [float(x) for x in target], speed.a, speed.v, 0.0, 0.0)
        self._follow(speed.time, lambda t: self._along(way, speed.part(t)), lambda q: self._there(joint, target, q))

    def _arc(self, via, target, percent, seconds):
        q0 = np.array(self.read_joints())
        start, end = inverse(self.arm.base) @ self.arm.flange(q0), matrix(target)
        a, b = matrix(via)[:3, 3] - start[:3, 3], end[:3, 3] - start[:3, 3]
        n = np.cross(a, b)
        la, lb, ln = np.linalg.norm(a), np.linalg.norm(b), np.linalg.norm(n)
        if min(la, lb, np.linalg.norm(a - b)) < 1e-3 or ln < 1e-3 * la * lb:
            raise ProgramError("no arc goes through these places: they are on one line or two of them are the same (use move)")
        c = np.cross(b * (a @ a) - a * (b @ b), n) / (2 * ln * ln)       # the centre, seen from the start
        axis, out = n / ln, -c
        sweep = math.atan2(np.cross(out, b - c) @ axis, out @ (b - c)) % (2 * math.pi)

        def at(u):
            m = np.eye(4)
            m[:3, :3] = turn_part(start[:3, :3], end[:3, :3], u)
            m[:3, 3] = start[:3, 3] + c + rot_vec(axis * sweep * u) @ out
            return m

        turn = float(np.linalg.norm(vec_rot(end[:3, :3] @ start[:3, :3].T)))
        speed = Speed(float(np.linalg.norm(c)) * sweep, turn, percent, self.setup["max_mps"])
        self._fit(speed, seconds)
        way = self._tool_way(q0, speed, at, "the arm can't reach along this arc", "this arc passes a singularity or a joint limit")
        self._play(way, speed)

    def _spline(self, points, percent, seconds):
        q0 = np.array(self.read_joints())
        way = [q0]
        for p in points:
            if isinstance(p, Joints):
                q = p
            else:
                p = as_pose(p)
                q = p.q if p.q is not None else self.arm.solve_any(self.arm.base @ matrix(p), way[-1])
                if q is None:
                    raise ProgramError("the arm can't reach this pose")
            if np.linalg.norm(np.array(q) - way[-1]) > 1e-4:             # the same place twice is one point
                way.append(np.array(q, float))
        if len(way) < 2:
            return
        curve, turn = self._curve(way)
        speed = Speed(0, turn, percent, self.setup["max_mps"], True)
        self._fit(speed, seconds)
        self._play(curve, speed)

    def _play(self, way, speed):
        """Move along evenly spaced joints in the speed's time. The arm gets them as a timed path, a point every 10 ms:
        the controller's own moveCircle took longer than planned and ended away from its target."""
        n = max(2, min(20000, int(math.ceil(speed.time / 0.01))))
        dt = speed.time / n
        x = np.array([speed.part(i * dt) for i in range(n + 1)]) * (len(way) - 1)
        w = np.array(way)
        i = np.minimum(x.astype(int), len(w) - 2)
        t = (x - i)[:, None]
        slope = np.concatenate([[w[1] - w[0]], (w[2:] - w[:-2]) / 2, [w[-1] - w[-2]]])
        pts = w[i] + (3 * t ** 2 - 2 * t ** 3) * (w[i + 1] - w[i]) + (t ** 3 - 2 * t ** 2 + t) * slope[i] + (t ** 3 - t ** 2) * slope[i + 1]
        fast = np.max(np.abs(np.diff(pts, axis=0)), axis=0) / dt
        for j in range(6):
            if fast[j] > self.setup["vmax"][j]:
                raise ProgramError("this curve is too fast for J%d (%.0f deg/s, it can do %.0f): set a lower speed" % (j + 1, math.degrees(fast[j]), math.degrees(self.setup["vmax"][j])))
        if not SIMULATE:
            self._ready()
            self._upload("the curve", pts, dt)
            for _ in range(25):
                self._tick(0.02)             # half a second for the controller to settle after the upload
            self._ready()
            self._call(self._motion.startMove)
            self._send("the curve", self._motion.movePathBuffer, self.PATH_BUFFER)
        self._follow(speed.time, lambda t: self._along(pts, min(1.0, t / speed.time)), lambda q: self._there(True, pts[-1], q))

    def _curve(self, p):
        """A natural cubic spline through joints: points an equal turn of the busiest joint apart, and its whole turn."""
        p = np.array(p)
        h = np.linalg.norm(np.diff(p, axis=0), axis=1)
        n = len(h)
        m = np.zeros_like(p)                     # second derivatives, 0 at both ends
        if n > 1:
            k = np.diag(2 * (h[:-1] + h[1:])) + np.diag(h[1:-1], 1) + np.diag(h[1:-1], -1)
            slope = np.diff(p, axis=0) / h[:, None]
            m[1:-1] = np.linalg.solve(k, 6 * np.diff(slope, axis=0))
        fine = [p[:1]]
        for i in range(n):
            b = np.linspace(0, 1, max(4, int(math.ceil(h[i] / math.radians(0.5)))) + 1)[1:, None]
            a = 1 - b
            fine.append(a * p[i] + b * p[i + 1] + ((a ** 3 - a) * m[i] + (b ** 3 - b) * m[i + 1]) * h[i] ** 2 / 6)
        fine = np.concatenate(fine)
        if np.any(fine < self.arm.lower - 1e-3) or np.any(fine > self.arm.upper + 1e-3):
            raise ProgramError("the curve goes past a joint limit (put another point in between)")
        turn = np.concatenate([[0], np.cumsum(np.max(np.abs(np.diff(fine, axis=0)), axis=1))])
        at = np.linspace(0, turn[-1], max(3, int(math.ceil(turn[-1] / math.radians(0.5))) + 1))
        return np.stack([np.interp(at, turn, fine[:, j]) for j in range(6)], axis=1), float(turn[-1])

    @staticmethod
    def _fit(speed, seconds):
        if seconds is not None and not speed.fit(seconds):
            warn("too fast: %g s asked, it takes %.2f s at 100%%" % (seconds, speed.time))

    @staticmethod
    def _along(way, u):
        x = u * (len(way) - 1)
        i = min(int(x), len(way) - 2)
        return way[i] + (way[i + 1] - way[i]) * (x - i)

    def _line(self, q0, a, b, speed):
        def at(u):
            m = np.eye(4)
            m[:3, :3], m[:3, 3] = turn_part(a[:3, :3], b[:3, :3], u), a[:3, 3] + (b[:3, 3] - a[:3, 3]) * u
            return m
        return self._tool_way(q0, speed, at, "the arm can't reach along this straight line (try move_joints)", "this straight line passes a singularity or a joint limit (try move_joints)")

    def _tool_way(self, q0, speed, at, unreachable, singular):
        """Joints every 5 mm / 1 degree of the tool's way, checked before the arm sets off."""
        n = int(max(1, min(2000, math.ceil(max(speed.dist / 0.005, speed.turn / math.radians(1))))))
        way = [q0]
        for i in range(1, n + 1):
            q = self.arm.solve(self.arm.base @ at(i / n), way[-1])
            if q is None:
                raise ProgramError(unreachable)
            if np.max(np.abs(q - way[-1])) > math.radians(20):
                raise ProgramError(singular)
            way.append(q)
        return way

    def _there(self, joint, target, q):
        if joint:
            return np.max(np.abs(q - np.array(target))) < 0.02
        a, b = inverse(self.arm.base) @ self.arm.flange(q), matrix(target)
        return np.linalg.norm(a[:3, 3] - b[:3, 3]) < 0.003 and np.linalg.norm(vec_rot(a[:3, :3] @ b[:3, :3].T)) < 0.02

    def _follow(self, seconds, at, there):
        """Wait for a command the controller is carrying out; without a robot, play it."""
        t0, started, idle = time.perf_counter(), False, 0
        try:
            while True:
                t = time.perf_counter() - t0
                if SIMULATE:
                    self._q = at(t)
                    if t >= seconds:
                        return
                elif self._call(self._motion.getExecId) != -1:
                    started, idle = True, 0
                else:
                    idle += 1
                    if idle >= 2 and (started or t > 1) and t >= seconds * 0.9 and there(np.array(self.read_joints())):
                        return
                    if started and idle >= 8 or not started and t > 3:
                        for _ in range(10):      # the state may come in a little later than the stop
                            why = self.trouble()
                            if why:
                                raise RobotFault("the robot stopped: " + why)
                            time.sleep(0.05)
                        raise RobotFault("the robot stopped before it got there" if started else "the robot didn't start moving")
                self._tick(0.01 if SIMULATE else 0.03)
        except Interrupted:
            self._halt()
            raise

    def _path(self, name, path, percent, seconds):
        q0, pts = np.array(self.read_joints()), np.array(path["joints"])
        for j in range(6):                       # joints counted in whole turns as near to the arm as their limits allow
            o = round((q0[j] - pts[0, j]) / (2 * math.pi)) * 2 * math.pi
            if o and np.all(pts[:, j] + o >= self.arm.lower[j]) and np.all(pts[:, j] + o <= self.arm.upper[j]):
                pts[:, j] += o
        dt, total = path["dt"], path["dt"] * (len(pts) - 1)
        self._move(True, Joints(float(x) for x in pts[0]), percent, seconds)
        if not SIMULATE:
            key = (name, tuple(pts[0]))
            if self._uploaded != key:
                self._upload("path " + name, pts, dt)
                self._uploaded = key
        for _ in range(25):
            self._tick(0.02)                 # half a second for the controller to settle after the upload
        if not SIMULATE:
            self._ready()
            self._call(self._motion.startMove)
            self._send("the path", self._motion.movePathBuffer, self.PATH_BUFFER)
        self._follow(total, lambda t: self._along(pts, min(1.0, t / total)), lambda q: self._there(True, pts[-1], q))
        for _ in range(25):
            self._tick(0.02)

    def _upload(self, name, pts, dt):
        """Load the path's points into the controller's buffer; nothing moves yet."""
        log("uploading %s" % name, kind="Info")
        m, buf = self._motion, self.PATH_BUFFER
        self._uploaded = None
        self._call(m.pathBufferFree, buf)
        self._call(m.pathBufferAlloc, buf, 2, len(pts))
        for i in range(0, len(pts), 40):
            self._tick(0.001)
            self._call(m.pathBufferAppend, buf, pts[i:i + 40].tolist())
        self._send(name, m.pathBufferEval, buf, self.setup["amax"], self.setup["vmax"], dt)
        t0 = time.perf_counter()
        while not self._call(m.pathBufferValid, buf):
            if time.perf_counter() - t0 > 30 + len(pts) * 0.008:
                raise RobotFault("the path wasn't accepted in time: " + name)
            self._tick(0.05)

    # ------------------------------------------------------------ end effector
    def set_outputs(self, *on):
        """The tool flange's four digital outputs: 0 or 1 each."""
        want = [bool(v) for v in on]
        if not SIMULATE:
            io = self._io

            def late(seconds, good):
                """The outputs that still aren't right after so many seconds."""
                t0 = time.perf_counter()
                while True:
                    left = [i for i in range(len(want)) if not good(i)]
                    if not left or time.perf_counter() - t0 > seconds:
                        return left
                    wait(0.02)

            def switched(i):
                return bool(self._call(io.getToolDigitalOutput, i)) == want[i]

            if not self._outputs_ready:
                for i in range(len(want)):
                    self._send("end effector output %d" % (i + 1), io.setToolIoInput, i, False)
                late(1, lambda i: not self._call(io.isToolIoInput, i))       # changing a pin's direction takes a moment
            for i, v in enumerate(want):
                self._send("end effector output %d" % (i + 1), io.setToolDigitalOutput, i, v)
            left = late(0.5, switched)
            for i in left:                                                   # a second try
                self._send("end effector output %d" % (i + 1), io.setToolDigitalOutput, i, want[i])
            for i in late(1, switched) if left else []:
                warn("end effector output %d doesn't switch %s" % (i + 1, "on" if want[i] else "off"))
        self._outputs = want
        self._outputs_ready = True

    def output(self, number):
        """True while this end effector output (1 to 4) is on."""
        if number not in (1, 2, 3, 4):
            raise ProgramError("the end effector outputs are 1 to 4")
        return self._outputs[int(number) - 1] if SIMULATE else bool(self._call(self._io.getToolDigitalOutput, int(number) - 1))

    # ------------------------------------------------------------ Look At
    def look_at(self, target, speed=50):
        """Turn the tool to a target on the spot at this speed (100 % is 60 deg/s): "primary target", an object's name, or a pose.
        Every move() after it arrives facing the target as well: its own rx, ry, rz aren't used. speed=None: only the moves, no turn now."""
        if threading.current_thread() is not threading.main_thread():
            raise ProgramError("only the main program may move the arm, not a thread")
        self.wait_until_still()
        if speed is not None and speed <= 0:
            raise ProgramError("the speed must be over 0 %")
        before, self._facing = self._facing, given(target)
        if speed is None:
            return
        if speed > 100:
            warn("%g%% is over the most: 100%% is used" % speed)
        try:
            self._start(self._move, True, False, self._faced(self.read_pose()), min(100.0, speed), None)
        except ProgramError:
            self._facing = before            # in a try block the program goes on
            raise

    def _faced(self, p):
        """The pose with the rx, ry, rz that face the look_at target from there; as it is while nothing is looked at."""
        if self._facing is None:
            return p
        flange = self.arm.flange(np.array(self.read_joints()))
        if self._facing == "primary target":
            to = primary_place(flange)
        elif isinstance(self._facing, str):
            to = object_place(self._facing, flange)[:3, 3]
        else:
            to = (self.arm.base @ matrix(as_pose(self._facing)))[:3, 3]
        if to is None:
            raise ProgramError(NO_PRIMARY)
        m = self.arm.base @ matrix(p)
        m[:3, :3] = facing(self.setup["look"], m[:3, 3], to, m[:3, :3])
        if self.arm.solve_any(m, self._q) is None:
            raise ProgramError("the arm can't reach this place while looking at %s" % (self._facing if isinstance(self._facing, str) else "the pose"))
        return pose_of(inverse(self.arm.base) @ m)

    def stop_looking(self):
        self._facing = None


def facing(setup, at, to, now):
    """The flange's rotation that looks from flange position `at` to `to`, with the Look At component's tool and offsets."""
    offset, position = matrix([0, 0, 0] + setup["offset"])[:3, :3], np.array(setup["position"])
    eye, r = at, now
    for _ in range(6 if np.linalg.norm(position) > 1e-9 else 1):
        z = to - eye
        n = np.linalg.norm(z)
        if n < 1e-8:
            break
        z = z / n
        x = np.cross([0, 0, 1], z)
        if np.linalg.norm(x) < 1e-6:
            x = np.cross([1, 0, 0], z)
        x = x / np.linalg.norm(x)
        r = np.column_stack([x, np.cross(z, x), z]) @ offset
        eye = at + r @ position
    return r


# ---------------------------------------------------------------- objects and the primary target
def _load(name, default):
    path = os.path.join(DATA, name)
    if not os.path.exists(path):
        return default
    with open(path, encoding="utf-8") as f:
        return json.load(f)


OBJECTS = _load("objects.json", {})     # name -> matrix in the world, or on the flange when it rides on the arm
POINTS = _load("points.json", {})       # saved points: name -> joints


def object_place(name, flange=None):
    """An object's 4 x 4 matrix in the world."""
    o = OBJECTS[name]
    if not o["on_arm"]:
        return np.array(o["matrix"])
    return (robot.arm.flange(robot.read_joints()) if flange is None else flange) @ np.array(o["matrix"])


def point(name):
    """A saved point from the app's Bookmarks."""
    return robot.joints_to_pose(Joints(POINTS[name]))


def primary_place(flange=None):
    """The primary tracking target's position in the world, or None. Of several
    cameras the one added to the scene first has it (Camera.all is in that order), the next one while that one sees nothing.
    A script's target in pixels or in its camera's frame was turned into the world's when it came (Camera._place)."""
    for cam in Camera.all:
        info = cam.info
        p = info.get("world") if info else None
        if p is None or not cam.running():
            continue
        return np.array(p, float)
    return None


def target_seen():
    return primary_place() is not None


NO_PRIMARY = "no primary target to look at (None): check for it with an if block first, or use a try block"


def primary_target():
    """The primary target's position with the tool's direction as it is now, or None while there is no target."""
    p = primary_place()
    if p is None:
        return None
    now = robot.read_pose()
    p = inverse(robot.arm.base)[:3, :3] @ (p - robot.arm.base[:3, 3])
    return Pose([float(x) for x in p] + list(now[3:]))


# ---------------------------------------------------------------- cameras
class Camera:
    """A camera in a process of its own (runtime folder): an OpenCV script ("opencv"), a "webcam", or a "sony" over USB.
    A "sim" camera is one of the app's simulated views: it has no picture here until it is set up as another kind."""
    all = []

    def __init__(self, name, kind, device=-1, script=None, enabled=True, inputs=None):
        """inputs: what the script's input fields hold, {"Distance (m)": 1.0}."""
        self.name, self.kind, self.device, self.script, self.enabled, self.inputs = name, kind, device, script, enabled, inputs or {}
        self.master = enabled        # its switch in the app: off, no line below runs it
        self._stdin_lock, self._told, self._was, self._still_since = threading.Lock(), 0.0, None, 0.0
        self.frame = self.info = self._process = self._film = self._placed = None
        self._places = collections.deque(maxlen=60)       # (time, its matrix with z forward and y down)
        self.error = ""
        Camera.all.append(self)

    def is_on(self):
        return self.enabled

    def is_sending(self):
        """Its pictures are coming in."""
        return self.enabled and self.running() and self.frame is not None

    def is_recording(self):
        return self._film is not None

    def running(self):
        return self._process is not None and self._process.poll() is None

    def _start(self):
        if self.kind == "sim":
            return
        if self.kind == "opencv" and not self.script:
            return warn("%s has no script" % self.name)
        host = {"opencv": ["script_host.py", "camera", os.path.join(HERE, self.script or ""), str(self.device)],
                "webcam": ["webcam_proc.py", str(self.device), "30"], "sony": ["sony_proc.py", str(self.device)]}[self.kind]
        self.frame = self.info = None
        self.error = ""
        p = self._process = subprocess.Popen([sys.executable, "-u", os.path.join(HERE, "runtime", host[0])] + host[1:], cwd=os.path.join(HERE, "runtime"),
                                             stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, **_OWN_GROUP)
        threading.Thread(target=self._read, args=(p,), daemon=True).start()

    def _read(self, p):
        while True:
            head = p.stdout.read(5)
            if len(head) < 5:
                return
            body = p.stdout.read(struct.unpack(">I", head[1:])[0])
            if p is not self._process:
                return
            kind = head[:1]
            if kind == b"F":
                self.frame = body
            elif kind == b"T":
                info = json.loads(body)
                self._tell_app()
                self._place(info)
                self.info = info
            elif kind == b"I" and "set" not in json.loads(body):     # the script is loaded
                self._tell(cmd="inputs", values={k: repr(v) for k, v in self.inputs.items()})
            elif kind == b"E":
                self.error = body.decode("utf-8", "replace")
                log("%s: %s" % (self.name, self.error), kind="Camera")

    def _place(self, info):
        """info["world"]: the script's primary target in the world, with the camera's place when the picture was taken.
        target_space "pixel" (or none): [x px, y px, depth m], with HFOV and VFOV; "camera": metres, x right, y down, z forward."""
        was, p, space = self._placed, info.get("primary"), str(info.get("space") or "pixel")
        if was and was["world"] is not None and all(was.get(k) == info.get(k) for k in ("primary", "at", "view", "space")):
            info["world"] = was["world"]             # the same picture as before
        elif p is None or space == "world":
            info["world"] = p
        elif p[2] <= 0 or not self._places:
            info["world"] = None                     # no depth there
        else:
            if space not in ("camera", "cam", "m", "metric"):
                view = info.get("view") or [None, None]
                p = [(p[i] / info["size"][i] - 0.5) * 2 * math.tan(math.radians((view[i] or (90, 60)[i]) / 2)) * p[2] for i in (0, 1)] + [p[2]]
            m = min(self._places, key=lambda q: abs(q[0] - info["at"]))[1]
            info["world"] = [float(x) for x in m[:3, :3] @ np.array(p, float) + m[:3, 3]]
        self._placed = info

    def _tell(self, **what):
        try:
            with self._stdin_lock:
                self._process.stdin.write((json.dumps(what) + "\n").encode())
                self._process.stdin.flush()
        except (OSError, AttributeError, ValueError):
            pass

    def _tell_app(self):
        """What the app tells its camera scripts too (`app`): where the camera is, the arm's joints and the time."""
        now = time.perf_counter()
        if now - self._told < 0.05 or self.name not in OBJECTS:
            return
        self._told = now
        try:
            q = robot.read_joints() if OBJECTS[self.name]["on_arm"] else None
        except Exception:
            return                              # the program itself says when the arm doesn't answer
        at = time.time()
        m = object_place(self.name, None if q is None else robot.arm.flange(q)) @ np.diag([1.0, -1.0, -1.0, 1.0])   # z forward, y down
        self._places.append((at, m))
        if self._was is None or np.abs(m - self._was).max() > 0.0004:
            self._still_since, self._was = (now if self._was is not None else 0.0), m
        moving = self._still_since > 0 and now - self._still_since < 0.25
        arm = None if q is None else {"joints": list(q), "moving": moving}
        self._tell(cmd="app", app={"time": at, "camera": m.tolist(), "camera_moving": moving, "sim": arm if SIMULATE else None,
                                   "real": None if SIMULATE else arm, "playing": True, "playhead": None})

    def _is_off(self):
        return warn("%s was switched off in the app: it doesn't run (enabled=False where the cameras are set up)" % self.name)

    def enable(self):
        if not self.master:
            return self._is_off()
        self.enabled = True
        if not self.running():
            self._start()

    def disable(self):
        self.stop_recording(quiet=True)
        self.enabled = False
        p, self._process = self._process, None
        self.frame = self.info = None
        if p is not None:
            try:
                p.stdin.write(b'{"cmd": "close"}\n')
                p.stdin.close()
                p.wait(1.0)
            except (OSError, subprocess.TimeoutExpired):
                p.kill()

    def set_up(self, kind, device=-1):
        on = self.enabled
        self.disable()
        self.kind, self.device = kind, device
        if on:
            self.enable()

    def use_script(self, script):
        self.script = script
        self.set_up("opencv", self.device)

    def _picture(self, seconds=5.0):
        end = time.perf_counter() + seconds
        while self.frame is None and time.perf_counter() < end:
            wait(0.03)
        return self.frame

    def _file(self, folder, ending):
        os.makedirs(os.path.join(HERE, folder), exist_ok=True)
        name = "".join("_" if c in '<>:"/\\|?*' else c for c in self.name)
        return os.path.join(HERE, folder, "%s_%s%s" % (name, datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3], ending))

    def take_photo(self):
        if self.kind == "sim":
            return warn("%s is a simulated camera: no photo was taken" % self.name)
        if not self.master:
            return self._is_off()
        jpg = self._picture() if self.enabled else None
        if jpg is None:
            return warn("%s: no picture came from the camera, no photo was taken" % self.name if self.enabled else "%s is disabled: no photo was taken" % self.name)
        path = self._file("photos", ".jpg")
        with open(path, "wb") as f:
            f.write(jpg)
        log("photo saved: " + os.path.relpath(path, HERE), kind="Info")

    def start_recording(self):
        """A Sony camera records on its own card, the others to the recordings folder."""
        if not self.master:
            return self._is_off()
        if not self.enabled or self._film is not None:
            return warn("%s is recording already" % self.name if self._film is not None else "%s is disabled: nothing is recorded" % self.name)
        if self.kind == "sim":
            return warn("%s is a simulated camera: it can't be recorded" % self.name)
        self._film = threading.Event()
        if self.kind == "sony":
            self._tell(cmd="rec", on=True)
        else:
            self._filming = threading.Thread(target=self._record, args=(self._film,), daemon=True)
            self._filming.start()
        log("%s: recording" % self.name, kind="Info")

    def _record(self, stop, fps=25):
        import cv2
        out, path, due = None, None, 0
        while not stop.is_set():
            time.sleep(0.005)
            jpg = self.frame
            now = time.perf_counter()
            if jpg is None or now < due:
                continue
            img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            if out is None:
                path = self._file("recordings", ".avi")
                size = (img.shape[1], img.shape[0])
                out, due = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"MJPG"), fps, size), now
            while due <= now:                    # a steady rate, whatever the camera's own is
                out.write(img if (img.shape[1], img.shape[0]) == size else cv2.resize(img, size))
                due += 1 / fps
        if out is not None:
            out.release()
            log("%s: saved %s" % (self.name, os.path.relpath(path, HERE)), kind="Info")
        else:
            warn("%s: no picture came from the camera, nothing was saved" % self.name)

    def stop_recording(self, quiet=False):
        film, self._film = self._film, None
        if film is None:
            return None if quiet else warn("%s isn't recording" % self.name)
        film.set()
        if self.kind == "sony":
            self._tell(cmd="rec", on=False)
            log("%s: recording stopped, the film is on the camera's card" % self.name, kind="Info")
        else:
            self._filming.join(5)


# Ctrl+C goes to the main program only: it stops the arm first and closes the others after
_OWN_GROUP = {"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == "nt" else {"start_new_session": True}


# ---------------------------------------------------------------- Python scripts
def load_script(path):
    """A script whose functions the program calls: name = load_script("scripts/name.py"), then name.function(...)."""
    path = os.path.join(HERE, path)
    if os.path.dirname(path) not in sys.path:
        sys.path.insert(0, os.path.dirname(path))
    name = os.path.splitext(os.path.basename(path))[0]
    spec = importlib.util.spec_from_file_location(name, path)
    module = sys.modules[name] = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def run_script(path, wait_for_it=True):
    """Run a script on its own. Waiting, a script that fails stops the program."""
    path = os.path.join(HERE, path)
    p = subprocess.Popen([sys.executable, "-u", os.path.join(HERE, "runtime", "run_script.py"), path], cwd=os.path.dirname(path), stdin=subprocess.DEVNULL, **_OWN_GROUP)
    _Run.scripts.append(p)
    if not wait_for_it:
        return
    while p.poll() is None:
        wait(0.02)
    if p.returncode:
        raise ProgramError("%s failed (exit code %s)" % (os.path.basename(path), p.returncode))


# ---------------------------------------------------------------- running it all
def run(program):
    """Connect, run the program, and leave the arm standing however it ends. Ctrl+C is an emergency stop."""
    def ctrl_c(*_):
        raise KeyboardInterrupt()
    for name in ("SIGTERM", "SIGBREAK"):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), ctrl_c)
    code, bad = 1, True
    try:
        robot.connect()
        if not SIMULATE and "--yes" not in sys.argv:
            input("The arm starts moving when you press Enter. Keep the emergency stop within reach. ")
        for cam in Camera.all:
            if cam.enabled:
                cam.enable()
        robot.prepare()
        _Run.started = _Run.timer = time.perf_counter()
        log("program started (Ctrl+C stops the arm and powers it off)", kind="Info")
        try:
            program()
        except PartStop:
            pass
        robot.wait_until_still()
        while any(t.is_alive() for t in _Run.threads.values()):
            wait(0.02)
        check()
        code, bad = 0, False
        log("program finished after %.1f s" % (time.perf_counter() - _Run.started), kind="Info")
    except KeyboardInterrupt:
        signal.signal(signal.SIGINT, signal.SIG_IGN)     # once is enough: nothing may break into the stop
        _Run.stop.set()
        robot.emergency_stop()
        log("stopped with Ctrl+C", kind="Info")
    except ProgramStop:
        if _Run.failed is not None:
            log(_Run.failed, kind="Error")
        else:
            code = 0
            log("program stopped", kind="Info")
    except Exception as e:
        log(e if isinstance(e, ProgramError) else "%s: %s" % (type(e).__name__, e), kind="Error")
        if not isinstance(e, ProgramError):
            import traceback
            traceback.print_exc()
    finally:
        _Run.stop.set()
        robot.close(stop=bad)
        for cam in Camera.all:
            cam.disable()
        for p in _Run.scripts:
            if bad and p.poll() is None:
                p.kill()
    sys.stdout.flush()
    os._exit(code)
