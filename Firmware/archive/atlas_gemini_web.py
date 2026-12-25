"""
ATLAS UNIFIED MISSION CONTROL SERVER (v3)

  1. Live FPV camera (Picamera2 native / OpenCV fallback)
  2. 5-axis arm: sliders, arm joystick (and I/J/K/L keys), presets, IK canvas
  3. Mobile base: joystick and W/A/S/D (or arrow keys), ramped wheel commands
  4. Vision autopilot: MANUAL / APPROACH / AUTONOMOUS (explore), committed avoidance
  5. 3D robot view: arm and base drawn from live telemetry, wheel arrows scale with speed

Safety:
  * Drive commands expire after 0.4 s unless renewed. Speed ramps. E-STOP is instant.
  * RELEASE of joints uses tx_pwm(0, 0), which this lgpio build accepts.
  * ROLL OFF releases only the wrist roll. Shoulder, elbow, pitch and gripper keep holding.
  * Autonomy moves the arm to PARK and waits for it. The arm is locked while autonomy runs:
    sliders, joystick, presets and dance are refused until you leave autonomy or press E-STOP.
  * Floor learning is guarded, so a wall cannot be learned as floor.
  * Autonomy turns itself off if the web page stops polling for 3 seconds.

Calibration constants you may need to flip are marked JOG_*_SIGN and WHEEL_VIS_FLIP below.
"""

import time
import math
import random
import threading
import urllib.parse
from http.server import HTTPServer, BaseHTTPRequestHandler
from socketserver import ThreadingMixIn

try:
    import cv2
    import numpy as np
    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False

try:
    from picamera2 import Picamera2
    HAS_PICAM2 = True
except ImportError:
    HAS_PICAM2 = False

# ==================== PINS ====================
# Mobile base (L298N). ENA/ENB must be tied HIGH in hardware.
PIN_MOTOR_IN1 = 5    # left back
PIN_MOTOR_IN2 = 6    # left forward
PIN_MOTOR_IN3 = 13   # right back
PIN_MOTOR_IN4 = 19   # right forward

# Arm (buck converter 5 V rail)
PIN_SERVO_S1 = 17    # gripper
PIN_SERVO_S2 = 27    # wrist roll
PIN_SERVO_S3 = 22    # wrist pitch
PIN_SERVO_S4 = 23    # elbow
PIN_SERVO_S5 = 24    # left shoulder
PIN_SERVO_S6 = 25    # right shoulder (mirrored: 180 - s5)

# ==================== CALIBRATION CONSTANTS ====================
PARK_POSE = (9.0, 175.0, 140.0, 360.0, 10.0)     # (s5, s4, s3, s2, s1)
READY_POSE = (9.0, 143.0, 60.0, 360.0, 60.0)

JOG_DEG_PER_CALL = 1.5      # degrees per /jog call (~10 calls/s from the joystick)
JOG_SHOULDER_SIGN = +1      # stick right -> shoulder s5 increases (arm moves forward)
JOG_ELBOW_SIGN = -1         # stick up -> elbow s4 decreases (arm raises)
WHEEL_VIS_FLIP = 1          # set to -1 if the 3D wheel arrows spin opposite to the real wheels

# ==================== DRIVETRAIN ====================
class DrivetrainController:
    ACCEL = 2.2        # max effort change per second when speeding up
    DECEL = 3.5        # when slowing down (keeps the tall arm from tipping)
    MIN_WHEEL = 0.30   # below this the motors usually stall
    DEFAULT_TTL = 0.4

    def __init__(self):
        self.lock = threading.Lock()
        self.tl = self.tr = 0.0      # target
        self.cl = self.cr = 0.0      # applied (ramped), read by telemetry
        self.expires = 0.0
        self.last_applied = None
        self.kind = None
        self.left = self.right = None
        self.GPIO = None
        self._init_hw()
        threading.Thread(target=self._loop, daemon=True).start()

    def _init_hw(self):
        try:
            from gpiozero import Motor
            self.left = Motor(forward=PIN_MOTOR_IN2, backward=PIN_MOTOR_IN1)
            self.right = Motor(forward=PIN_MOTOR_IN4, backward=PIN_MOTOR_IN3)
            self.kind = "gpiozero"
            print("[SUCCESS] Drivetrain via gpiozero (speed control).")
            return
        except Exception as e:
            print(f"[WARN] gpiozero motor init: {e}")
        try:
            import RPi.GPIO as G
            G.setmode(G.BCM)
            G.setwarnings(False)
            for p in (PIN_MOTOR_IN1, PIN_MOTOR_IN2, PIN_MOTOR_IN3, PIN_MOTOR_IN4):
                G.setup(p, G.OUT, initial=G.LOW)
            self.GPIO = G
            self.kind = "rpigpio"
            print("[SUCCESS] Drivetrain via RPi.GPIO (on/off only).")
        except Exception as e:
            print(f"[WARN] RPi.GPIO motor init: {e}")
            print("[WARN] NO MOTORS FOUND: dry-run mode")

    @staticmethod
    def slew(cur, tgt, dt, accel, decel, min_wheel):
        if cur * tgt < 0:
            tgt = 0.0
        if tgt != 0.0 and abs(cur) < min_wheel and abs(tgt) > abs(cur):
            cur = math.copysign(min_wheel, tgt)
        lim = (accel if abs(tgt) > abs(cur) else decel) * dt
        new = cur + max(-lim, min(lim, tgt - cur))
        if tgt == 0.0 and abs(new) < min_wheel:
            new = 0.0
        return new

    def set_target(self, left, right, ttl=DEFAULT_TTL):
        with self.lock:
            self.tl = max(-1.0, min(1.0, float(left)))
            self.tr = max(-1.0, min(1.0, float(right)))
            self.expires = time.time() + ttl

    def stop_now(self):
        with self.lock:
            self.tl = self.tr = self.cl = self.cr = 0.0
            self.expires = 0.0
            self._apply(0.0, 0.0)

    def _loop(self):
        last = time.time()
        while True:
            time.sleep(0.02)
            now = time.time()
            dt = min(0.1, now - last)
            last = now
            with self.lock:
                tl, tr = (self.tl, self.tr) if now < self.expires else (0.0, 0.0)
                self.cl = self.slew(self.cl, tl, dt, self.ACCEL, self.DECEL, self.MIN_WHEEL)
                self.cr = self.slew(self.cr, tr, dt, self.ACCEL, self.DECEL, self.MIN_WHEEL)
                self._apply(self.cl, self.cr)

    def _apply(self, left, right):
        if self.kind is None:
            return
        if self.last_applied is not None and abs(left - self.last_applied[0]) < 0.01 \
                and abs(right - self.last_applied[1]) < 0.01:
            return
        self.last_applied = (left, right)
        if self.kind == "gpiozero":
            for motor, v in ((self.left, left), (self.right, right)):
                if v > 0.02:
                    motor.forward(min(1.0, v))
                elif v < -0.02:
                    motor.backward(min(1.0, -v))
                else:
                    motor.stop()
        else:
            G = self.GPIO
            G.output(PIN_MOTOR_IN2, left > 0.02)
            G.output(PIN_MOTOR_IN1, left < -0.02)
            G.output(PIN_MOTOR_IN4, right > 0.02)
            G.output(PIN_MOTOR_IN3, right < -0.02)


drivetrain = DrivetrainController()


# ==================== ARM ====================
class ArmController:
    KEYS = ("s5", "s4", "s3", "s2", "s1")

    def __init__(self):
        self.lock = threading.Lock()
        self.cur = {"s5": 9.0, "s4": 143.0, "s3": 60.0, "s2": 360.0, "s1": 60.0}
        self.tgt = dict(self.cur)
        self.vel_scale = 0.0
        self.locked = False
        self.roll_off = False
        self.roll_resume = False
        self.hw = False
        self.kind = None
        self.handle = None
        self.lg = None
        self.GPIO = None
        self.servos = {}
        self.pwm_channels = {}
        # (pin, min_us, max_us, max_deg)
        self.pin_configs = {
            "s1": (PIN_SERVO_S1, 500.0, 2500.0, 180.0),
            "s2": (PIN_SERVO_S2, 500.0, 2500.0, 360.0),
            "s3": (PIN_SERVO_S3, 500.0, 2500.0, 360.0),
            "s4": (PIN_SERVO_S4, 544.0, 2500.0, 180.0),
            "s5": (PIN_SERVO_S5, 500.0, 2500.0, 180.0),
            "s6": (PIN_SERVO_S6, 500.0, 2500.0, 180.0),
        }
        self._init_hardware()
        threading.Thread(target=self._motion_worker, daemon=True).start()

    # ---- hardware ----
    def _init_hardware(self):
        try:
            import lgpio
            for chip in (0, 4):
                try:
                    self.handle = lgpio.gpiochip_open(chip)
                    break
                except Exception:
                    self.handle = None
            if self.handle is not None:
                for pin, *_ in self.pin_configs.values():
                    lgpio.gpio_claim_output(self.handle, pin, 0)
                self.lg = lgpio
                self.kind = "lgpio"
                print("[SUCCESS] Arm servos via native lgpio tx_servo.")
        except Exception as e:
            print(f"[WARN] lgpio unavailable: {e}")

        if self.kind is None:
            try:
                from gpiozero import AngularServo
                for name, (pin, min_us, max_us, max_deg) in self.pin_configs.items():
                    self.servos[name] = AngularServo(pin, min_angle=0, max_angle=max_deg,
                                                     min_pulse_width=min_us / 1e6,
                                                     max_pulse_width=max_us / 1e6)
                self.kind = "gpiozero"
                print("[SUCCESS] Arm servos via gpiozero (software PWM).")
            except Exception as e:
                print(f"[WARN] gpiozero servo init: {e}")

        if self.kind is None:
            try:
                import RPi.GPIO as G
                G.setmode(G.BCM)
                G.setwarnings(False)
                for name, (pin, min_us, max_us, max_deg) in self.pin_configs.items():
                    G.setup(pin, G.OUT)
                    pwm = G.PWM(pin, 50)
                    pwm.start(7.5)
                    self.pwm_channels[name] = pwm
                self.GPIO = G
                self.kind = "rpi"
                print("[SUCCESS] Arm servos via RPi.GPIO PWM.")
            except Exception as e:
                print(f"[WARN] RPi.GPIO PWM arm init: {e}")

        if self.kind is None:
            print("[WARN] NO ARM HARDWARE: dry-run mode")
            return
        self.hw = True
        self._staggered_start()

    def _write_joint(self, name, angle):
        pin, min_us, max_us, max_deg = self.pin_configs[name]
        deg = max(0.0, min(max_deg, float(angle)))
        pulse = min_us + (deg / max_deg) * (max_us - min_us)
        if self.kind == "lgpio":
            self.lg.tx_servo(self.handle, pin, int(round(pulse)), 50)
        elif self.kind == "gpiozero":
            try:
                self.servos[name].angle = deg
            except Exception:
                pass
        elif self.kind == "rpi":
            self.pwm_channels[name].ChangeDutyCycle(pulse / 20000.0 * 100.0)

    def _cut_joint(self, name):
        """Stop the pulse on one joint. This lgpio build rejects tx_servo(..., 0, ...), so use tx_pwm."""
        pin = self.pin_configs[name][0]
        try:
            if self.kind == "lgpio":
                try:
                    self.lg.tx_pwm(self.handle, pin, 0, 0)
                except Exception:
                    self.lg.gpio_write(self.handle, pin, 0)
            elif self.kind == "gpiozero":
                self.servos[name].detach()
            elif self.kind == "rpi":
                self.pwm_channels[name].ChangeDutyCycle(0)
        except Exception:
            pass

    def _apply_angles(self, c):
        s6 = 180.0 - c["s5"]                 # mirrored shoulder
        for name, ang in (("s1", c["s1"]), ("s3", c["s3"]), ("s4", c["s4"]),
                          ("s5", c["s5"]), ("s6", s6)):
            self._write_joint(name, ang)
        if not self.roll_off:
            self._write_joint("s2", c["s2"])

    def _staggered_start(self):
        c = self.cur
        order = [("s5", c["s5"]), ("s6", 180.0 - c["s5"]), ("s4", c["s4"]),
                 ("s3", c["s3"]), ("s2", c["s2"]), ("s1", c["s1"])]
        for name, ang in order:
            self._write_joint(name, ang)
            time.sleep(0.25)

    # ---- commands ----
    def set_targets(self, s5, s4, s3, s2, s1, force=False):
        with self.lock:
            if self.locked and not force:
                return False
            if self.roll_off:
                self.roll_off = False
                self.roll_resume = True
            self.tgt = {
                "s5": max(0.0, min(180.0, float(s5))),
                "s4": max(0.0, min(180.0, float(s4))),
                "s3": max(0.0, min(360.0, float(s3))),
                "s2": max(0.0, min(360.0, float(s2))),
                "s1": max(0.0, min(180.0, float(s1))),
            }
            return True

    def jog(self, dx, dy):
        """Joystick / key jog: dx moves the shoulder, dy moves the elbow."""
        with self.lock:
            if self.locked:
                return False
            dx = max(-1.0, min(1.0, float(dx)))
            dy = max(-1.0, min(1.0, float(dy)))
            self.tgt["s5"] = max(0.0, min(180.0, self.tgt["s5"] + JOG_SHOULDER_SIGN * dx * JOG_DEG_PER_CALL))
            self.tgt["s4"] = max(0.0, min(180.0, self.tgt["s4"] + JOG_ELBOW_SIGN * dy * JOG_DEG_PER_CALL))
            return True

    def relax_roll(self):
        """Releases ONLY the wrist roll. Shoulder, elbow, pitch and gripper keep holding."""
        with self.lock:
            if self.locked:
                return False
            self.roll_off = True
            self.tgt["s2"] = self.cur["s2"]
            if self.hw:
                self._cut_joint("s2")
            return True

    def relax_joint(self, name):
        """Release PWM for one displayed servo."""
        name = str(name).lower()
        if name not in ("s1", "s2", "s3", "s4", "s5"):
            return False
        with self.lock:
            if self.locked:
                return False
            if name == "s2":
                self.roll_off = True
            if self.hw:
                self._cut_joint(name)
            return True

    def halt(self):
        with self.lock:
            self.tgt = dict(self.cur)
            self.vel_scale = 0.0
            return tuple(round(self.cur[k], 1) for k in self.KEYS)

    def snapshot(self):
        with self.lock:
            return {k: round(self.cur[k], 1) for k in self.KEYS}

    def lock_for_autonomy(self):
        with self.lock:
            self.locked = True

    def unlock(self):
        with self.lock:
            self.locked = False

    def at_pose(self, pose, tol=4.0):
        if not self.hw:
            return True
        s5, s4, s3, _s2, s1 = pose
        with self.lock:
            return all(abs(self.cur[k] - v) <= tol
                       for k, v in (("s5", s5), ("s4", s4), ("s3", s3), ("s1", s1)))

    def _motion_worker(self):
        """50 Hz synchronized S-curve smoother."""
        MAX_STEP = 0.85
        while True:
            with self.lock:
                if self.roll_resume:
                    if self.hw:
                        self._write_joint("s2", self.cur["s2"])
                    self.roll_resume = False
                dist = {k: self.tgt[k] - self.cur[k] for k in self.KEYS}
                mx = max(abs(v) for v in dist.values())
                if mx > 0.15:
                    self.vel_scale = min(1.0, self.vel_scale + 0.08)
                    decel = min(1.0, max(0.15, mx / 12.0))
                    ratio = min(mx, MAX_STEP * self.vel_scale * decel) / mx
                    for k in self.KEYS:
                        self.cur[k] += dist[k] * ratio
                    if self.hw:
                        self._apply_angles(self.cur)
                else:
                    self.vel_scale = 0.0
            time.sleep(0.02)


arm = ArmController()


# ==================== VISION AUTOPILOT ====================
class VisionAutopilot:
    """Floor-color segmentation -> approach / explore with committed avoidance."""

    CAM_TILT_DEG = 15.0
    CAM_VFOV_DEG = 48.8        # Pi Cam v2 ~48.8, v1 ~41, v3 ~50
    HORIZON_MARGIN = 0.05

    PW, PH = 320, 240
    PATCH_FRAC = (0.30, 0.70, 0.86, 0.98)
    L_WEIGHT = 0.25
    MAX_THR = 48.0
    TEMPORAL_ALPHA = 0.5
    WALL_WIDTH_FRAC = 0.65
    BIG_AREA_FRAC = 0.14
    HEARTBEAT_TIMEOUT = 3.0
    DEFAULT_SENS = 5

    CONFIRM_APPROACH = 3
    CONFIRM_EXPLORE = 4
    LOST_HOLD = 0.35
    ARRIVE_BOTTOM = 0.85
    APPROACH_SPEED = 0.40
    TURN_GAIN = 0.65
    ERR_DEADBAND = 0.06

    BANDS = 5
    BAND_OCC = 0.15
    BAND_MIN_ROWS = 3
    EXPLORE_SPEED = 0.34
    PIVOT_SPEED = 0.42
    BACKUP_SPEED = 0.35
    STEER_FREE_ABOVE = 0.35
    AVOID_CLOSE = 0.72
    AVOID_CLEAR = 0.45
    CLEAR_HOLD = 0.4
    BACKUP_CLOSE = 0.90
    BACKUP_COOLDOWN = 1.5
    AVOID_MAX = 3.0
    CIRCLE_WINDOW = 15.0
    CIRCLE_COUNT = 4
    FOUND_PAUSE = 1.2
    BACKUP_TIME = 0.6
    PIVOT_TIME = 0.7
    COOLDOWN = 4.5
    WANDER_MIN = 7.0
    WANDER_MAX = 12.0
    ARM_TIMEOUT = 8.0

    def __init__(self):
        self.lock = threading.Lock()
        self.mode = "off"
        self.state = "IDLE"
        self.sens = self.DEFAULT_SENS
        self.debug = False
        self.last_poll = time.time()
        self.proc_ms = 0.0
        self._err_printed = False

        h = 0.5 - 0.5 * math.tan(math.radians(self.CAM_TILT_DEG)) / math.tan(math.radians(self.CAM_VFOV_DEG / 2.0))
        self.roi_top = int(max(0.0, h + self.HORIZON_MARGIN) * self.PH)
        fx0, fx1, fy0, fy1 = self.PATCH_FRAC
        self.patch = (int(fx0 * self.PW), int(fx1 * self.PW), int(fy0 * self.PH), int(fy1 * self.PH))
        if HAS_CV2:
            self.wmat = np.array([[self.L_WEIGHT, 1.0, 1.0]], np.float32)
            self.k3 = np.ones((3, 3), np.uint8)
            self.acc = np.zeros((self.PH, self.PW), np.float32)
        self.floor = None
        self._reset()

    def _reset(self):
        self.confirm = 0
        self.err_f = 0.0
        self.last_seen = 0.0
        self.last_cmd = (0.0, 0.0)
        self.queue = []
        self.maneuver = None
        self.cooldown_until = 0.0
        self.avoiding = False
        self.avoid_dir = 1
        self.avoid_start = 0.0
        self.clear_since = 0.0
        self.no_avoid_until = 0.0
        self.avoid_events = []
        self.last_backup = 0.0
        self.next_wander = time.time() + self.WANDER_MIN
        self.nofloor_tries = 0
        self.patch_bad_since = 0.0
        self.stowing = False
        self.stow_deadline = 0.0
        if HAS_CV2:
            self.acc[:] = 0

    @property
    def enabled(self):
        return self.mode != "off"

    def set_mode(self, mode):
        mode = mode if mode in ("off", "approach", "explore") else "off"
        if mode != "off" and not HAS_CV2:
            mode = "off"
        with self.lock:
            self.mode = mode
            self.last_poll = time.time()
            self._reset()
            self.floor = None
        if mode == "off":
            arm.unlock()
            drivetrain.set_target(0.0, 0.0, ttl=0.05)     # ramps to a stop
        else:
            arm.lock_for_autonomy()
            arm.set_targets(*PARK_POSE, force=True)
            with self.lock:
                self.stowing = True
                self.stow_deadline = time.time() + self.ARM_TIMEOUT

    def poll(self):
        self.last_poll = time.time()

    def sensitivity(self):
        s = self.sens
        return 34.0 - 2.4 * s, 200.0 - 16.0 * s

    def status(self):
        return {"mode": self.mode, "state": self.state if HAS_CV2 else "NO_CV2",
                "arm_locked": arm.locked, "sens": self.sens}

    # ---------- helpers ----------
    def _comp(self, v):
        v = max(-1.0, min(1.0, v))
        if abs(v) < 0.04:
            return 0.0
        return math.copysign(0.28 + 0.28 * abs(v), v)

    def _wheels(self, fwd, turn):
        return self._comp(fwd + turn), self._comp(fwd - turn)

    def _pivot(self, d):
        return self._wheels(0.0, self.PIVOT_SPEED * d)

    def _back(self):
        b = self._comp(-self.BACKUP_SPEED)
        return b, b

    def _drive(self, l, r):
        self.last_cmd = (l, r)
        drivetrain.set_target(l, r, ttl=0.3)

    def _approach_step(self, err, bottom):
        if bottom >= self.ARRIVE_BOTTOM:
            self._drive(0.0, 0.0)
            return "ARRIVED"
        turn = 0.0 if abs(err) < self.ERR_DEADBAND else self.TURN_GAIN * err
        fwd = self.APPROACH_SPEED * max(0.0, 1.0 - 1.4 * abs(err))
        self._drive(*self._wheels(fwd, turn))
        return "TRACK"

    def _queue_run(self, items, now):
        self.queue = list(items)
        self.maneuver = None
        self._run_maneuvers(now)

    def _run_maneuvers(self, now):
        if self.maneuver is None and self.queue:
            name, dur, l, r = self.queue.pop(0)
            self.maneuver = (name, now + dur, l, r)
        if self.maneuver is not None:
            name, until, l, r = self.maneuver
            if now < until:
                self._drive(l, r)
                self.state = name
                return True
            self.maneuver = None
            if self.queue:
                return self._run_maneuvers(now)
        return False

    # ---------- behavior ----------
    def _behave(self, now, closeness, best_ok, err, bottom, patch_bad):
        mode = self.mode
        if mode == "off":
            self.state = "SEE" if best_ok else "IDLE"
            return

        if self.stowing:
            if arm.at_pose(PARK_POSE):
                with self.lock:
                    self.stowing = False
            elif now > self.stow_deadline:
                print("[WARN] arm did not reach PARK in time: autonomy off")
                self.set_mode("off")
                return
            else:
                self._drive(0.0, 0.0)
                self.state = "STOWING"
                return

        if patch_bad:
            if mode == "approach":
                self._drive(0.0, 0.0)
                self.state = "NOFLOOR"
                return
            if self._run_maneuvers(now):
                return
            if now - self.last_backup > self.BACKUP_COOLDOWN:
                self.nofloor_tries += 1
                self.last_backup = now
            if self.nofloor_tries >= 3:
                self.nofloor_tries = 0
                self.floor = None
                self._drive(0.0, 0.0)
                self.state = "RELEARN"
                return
            b, _ = self._back()
            pl, pr = self._pivot(random.choice((-1, 1)))
            self._queue_run([("BACKUP", self.BACKUP_TIME, b, b),
                             ("TURN", self.PIVOT_TIME, pl, pr)], now)
            return
        if self.maneuver is None:
            self.nofloor_tries = 0

        if mode == "approach":
            if best_ok:
                self.state = self._approach_step(err, bottom)
            elif now - self.last_seen < self.LOST_HOLD and self.last_cmd != (0.0, 0.0):
                self._drive(*self.last_cmd)
                self.state = "TRACK"
            else:
                self._drive(0.0, 0.0)
                self.state = "IDLE"
            return

        self._explore(now, closeness, best_ok, err, bottom)

    def _explore(self, now, c, best_ok, err, bottom):
        if self._run_maneuvers(now):
            return

        if best_ok:
            self.state = self._approach_step(err, bottom)
            if self.state == "ARRIVED":
                pl, pr = self._pivot(random.choice((-1, 1)))
                b, _ = self._back()
                self.cooldown_until = now + self.FOUND_PAUSE + self.BACKUP_TIME + self.PIVOT_TIME + self.COOLDOWN
                self._queue_run([("FOUND", self.FOUND_PAUSE, 0.0, 0.0),
                                 ("BACKUP", self.BACKUP_TIME, b, b),
                                 ("TURN", self.PIVOT_TIME, pl, pr)], now)
            return

        mid = self.BANDS // 2
        center = max(c[mid - 1:mid + 2])
        left = sum(c[:mid]) / mid
        right = sum(c[mid + 1:]) / mid
        side = 1 if left > right else (-1 if right > left else random.choice((-1, 1)))

        if self.avoiding:
            if center < self.AVOID_CLEAR:
                if self.clear_since == 0.0:
                    self.clear_since = now
                if now - self.clear_since > self.CLEAR_HOLD:
                    self.avoiding = False
                    self.clear_since = 0.0
                    self.no_avoid_until = now + 0.6
            else:
                self.clear_since = 0.0

        if not self.avoiding and center > self.AVOID_CLOSE and \
                (now >= self.no_avoid_until or center > self.BACKUP_CLOSE):
            self.avoiding = True
            self.avoid_start = now
            self.avoid_dir = side
            self.clear_since = 0.0
            self.avoid_events = [t for t in self.avoid_events if now - t < self.CIRCLE_WINDOW] + [now]
            if len(self.avoid_events) >= self.CIRCLE_COUNT:
                self.avoid_events = []
                self.avoiding = False
                self.no_avoid_until = now + 1.5
                b, _ = self._back()
                pl, pr = self._pivot(random.choice((-1, 1)))
                self._queue_run([("BACKUP", 1.0, b, b),
                                 ("TURN", random.uniform(1.4, 2.2), pl, pr)], now)
                return

        if self.avoiding:
            if now - self.avoid_start > self.AVOID_MAX:
                self.avoiding = False
                self.no_avoid_until = now + 0.8
                self.avoid_dir = -self.avoid_dir
                b, _ = self._back()
                pl, pr = self._pivot(self.avoid_dir)
                self._queue_run([("BACKUP", 0.7, b, b), ("TURN", 1.0, pl, pr)], now)
                return
            if center > self.BACKUP_CLOSE and now - self.last_backup > self.BACKUP_COOLDOWN:
                self.last_backup = now
                b, _ = self._back()
                self._queue_run([("BACKUP", self.BACKUP_TIME, b, b)], now)
                return
            self._drive(*self._pivot(self.avoid_dir))
            self.state = "AVOID"
            return

        if now > self.next_wander:
            pl, pr = self._pivot(random.choice((-1, 1)))
            self.next_wander = now + random.uniform(self.WANDER_MIN, self.WANDER_MAX)
            self._queue_run([("SCAN", 0.35, pl, pr)], now)
            return
        lc = max(0.0, left - self.STEER_FREE_ABOVE)
        rc = max(0.0, right - self.STEER_FREE_ABOVE)
        diff = lc - rc
        turn = 0.45 * diff if abs(diff) > 0.10 else 0.0
        fwd = self.EXPLORE_SPEED * (1.0 - 0.6 * center)
        self._drive(*self._wheels(fwd, turn))
        self.state = "EXPLORE"

    # ---------- per-frame ----------
    def _process(self, frame):
        t0 = time.perf_counter()
        now = time.time()
        if self.mode != "off" and now - self.last_poll > self.HEARTBEAT_TIMEOUT:
            print("[WARN] web UI heartbeat lost: autonomy off")
            self.set_mode("off")

        H, W = frame.shape[:2]
        PW, PH = self.PW, self.PH
        min_thr, min_area = self.sensitivity()
        small = frame if (W, H) == (PW, PH) else cv2.resize(frame, (PW, PH), interpolation=cv2.INTER_AREA)
        small = cv2.GaussianBlur(small, (3, 3), 0)
        lab = cv2.cvtColor(small, cv2.COLOR_BGR2LAB)

        px0, px1, py0, py1 = self.patch
        patch_lab = lab[py0:py1, px0:px1]
        cur = np.median(patch_lab.reshape(-1, 3), axis=0)
        if self.floor is None:
            self.floor = cur.astype(np.float32)
        floor_img = np.empty_like(lab)
        floor_img[:] = np.rint(self.floor).astype(np.uint8)
        dist = cv2.transform(cv2.absdiff(lab, floor_img), self.wmat).reshape(PH, PW)

        own = np.empty_like(patch_lab)
        own[:] = np.rint(cur).astype(np.uint8)
        texture = cv2.transform(cv2.absdiff(patch_lab, own), self.wmat)
        spread = float(np.percentile(texture, 85))
        thr = min(self.MAX_THR, max(min_thr, 2.0 * spread + 6.0))

        raw = (dist > thr).astype(np.uint8) * 255
        roi_top = self.roi_top
        raw[:roi_top, :] = 0
        cv2.accumulateWeighted(raw.astype(np.float32), self.acc, self.TEMPORAL_ALPHA)
        mask = (self.acc > 140).astype(np.uint8) * 255
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.k3)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.k3)

        patch_mask = mask[py0:py1, px0:px1].mean() / 255.0
        patch_dist = float(np.median(dist[py0:py1, px0:px1]))
        if patch_dist < 0.5 * thr and patch_mask < 0.15:
            self.floor = 0.92 * self.floor + 0.08 * cur.astype(np.float32)
        not_floor = patch_mask > 0.50 or patch_dist > 0.8 * thr
        if not_floor:
            if self.patch_bad_since == 0.0:
                self.patch_bad_since = now
        else:
            self.patch_bad_since = 0.0
        patch_bad = self.patch_bad_since > 0.0 and now - self.patch_bad_since > 1.0

        n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        big_area = self.BIG_AREA_FRAC * PW * (PH - roi_top)
        blobs = []
        for i in range(1, n):
            x, y, w, h, a = (int(v) for v in stats[i])
            if a < min_area:
                continue
            if w > self.WALL_WIDTH_FRAC * PW and y <= roi_top + 4:
                kind = "wall"
            elif a > big_area:
                kind = "big"
            else:
                kind = "obj"
            blobs.append((kind, x, y, w, h, a, i))

        mode = self.mode
        target_kinds = ("obj", "big") if mode == "approach" else ("obj",)
        if mode == "explore" and now < self.cooldown_until:
            target_kinds = ()
        cands = [b for b in blobs if b[0] in target_kinds]
        best = max(cands, key=lambda b: (b[2] + b[4], b[5])) if cands else None

        self.confirm = self.confirm + 1 if best else 0
        need = self.CONFIRM_APPROACH if mode == "approach" else self.CONFIRM_EXPLORE
        best_ok = best is not None and self.confirm >= need
        err = bottom = 0.0
        if best:
            _, bx, by, bw, bh, _, _ = best
            raw_err = ((bx + bw / 2.0) - PW / 2.0) / (PW / 2.0)
            self.err_f = raw_err if self.confirm <= 1 else 0.4 * self.err_f + 0.6 * raw_err
            err = self.err_f
            bottom = (by + bh) / float(PH)
        if best_ok:
            self.last_seen = now

        closeness = [0.0] * self.BANDS
        if mode == "explore":
            obst = ("wall", "big") + (("obj",) if now < self.cooldown_until else ())
            ids = [b[6] for b in blobs if b[0] in obst]
            if ids:
                lut = np.zeros(n, bool)
                lut[ids] = True
                roi = lut[labels[roi_top:]]
                hroi = roi.shape[0]
                bw_px = PW // self.BANDS
                for k in range(self.BANDS):
                    rows = np.flatnonzero(roi[:, k * bw_px:(k + 1) * bw_px].mean(axis=1) > self.BAND_OCC)
                    if rows.size >= self.BAND_MIN_ROWS:
                        closeness[k] = float((rows[-1] + 1) / float(hroi))

        self._behave(now, closeness, best_ok, err, bottom, patch_bad)

        s = W / float(PW)
        if self.debug:
            ov = cv2.resize(mask, (W, H), interpolation=cv2.INTER_NEAREST)
            red = np.zeros_like(frame)
            red[:, :, 2] = 255
            blend = cv2.addWeighted(frame, 0.55, red, 0.45, 0)
            frame[ov > 0] = blend[ov > 0]
        cv2.line(frame, (0, int(roi_top * s)), (W, int(roi_top * s)), (255, 255, 0), 1)
        cv2.rectangle(frame, (int(px0 * s), int(py0 * s)), (int(px1 * s), int(py1 * s)), (0, 255, 255), 1)
        for kind, x, y, w, h, a, i in blobs:
            if best is not None and i == best[6]:
                col = (0, 0, 255) if self.state == "ARRIVED" else (0, 255, 0)
            elif kind == "obj":
                col = (255, 0, 255)
            else:
                col = (0, 140, 255)
            cv2.rectangle(frame, (int(x * s), int(y * s)), (int((x + w) * s), int((y + h) * s)), col, 2)
        if mode == "explore":
            bw_px = PW // self.BANDS
            for k in range(self.BANDS):
                yy = int((roi_top + closeness[k] * (PH - roi_top)) * s)
                cv2.line(frame, (int(k * bw_px * s), yy), (int((k + 1) * bw_px * s), yy), (0, 140, 255), 2)
        self.proc_ms = 0.8 * self.proc_ms + 0.2 * (time.perf_counter() - t0) * 1000.0
        label = f"{mode.upper()} | {self.state} | {self.proc_ms:.0f}ms | S{self.sens}"
        cv2.putText(frame, label, (6, H - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (102, 252, 241), 1)
        return frame

    def process(self, frame):
        try:
            return self._process(frame)
        except Exception as e:
            drivetrain.stop_now()
            if not self._err_printed:
                print(f"[WARN] vision error: {e}")
                self._err_printed = True
            return frame


autopilot = VisionAutopilot()


# ==================== CAMERA ====================
class CameraStreamer:
    CAM_W, CAM_H = 320, 240

    def __init__(self):
        self.lock = threading.Lock()
        self.last_frame = None
        self.frame_id = 0
        self.running = False
        self.picam2 = None
        self.cap = None
        self._create_placeholder("Camera Starting...")
        self.start()

    def _publish(self, jpeg_bytes):
        with self.lock:
            self.last_frame = jpeg_bytes
            self.frame_id += 1

    def _create_placeholder(self, text):
        if HAS_CV2:
            img = np.zeros((240, 320, 3), dtype=np.uint8)
            img[:] = (18, 22, 26)
            cv2.putText(img, text, (40, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (102, 252, 241), 2)
            _, jpeg = cv2.imencode('.jpg', img)
            self._publish(jpeg.tobytes())

    def start(self):
        if HAS_PICAM2:
            try:
                print("[INFO] Launching Picamera2...")
                self.picam2 = Picamera2()
                kwargs = dict(
                    main={"size": (self.CAM_W, self.CAM_H), "format": "RGB888"},
                    buffer_count=3,
                    controls={"FrameDurationLimits": (33333, 33333)},
                )
                try:
                    config = self.picam2.create_video_configuration(queue=False, **kwargs)
                except TypeError:
                    config = self.picam2.create_video_configuration(**kwargs)
                self.picam2.configure(config)
                self.picam2.start()
                self.running = True
                print("[SUCCESS] Picamera2 streaming active!")
                threading.Thread(target=self._picam2_worker, daemon=True).start()
                return
            except Exception as e:
                print(f"[WARN] Picamera2 init error: {e}. Trying OpenCV...")
        if HAS_CV2:
            try:
                cap = cv2.VideoCapture(0)
                if cap.isOpened():
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.CAM_W)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.CAM_H)
                    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                    self.cap = cap
                    self.running = True
                    print("[SUCCESS] OpenCV camera active!")
                    threading.Thread(target=self._opencv_worker, daemon=True).start()
                    return
            except Exception as e:
                print(f"[WARN] OpenCV camera error: {e}")

    def _encode_and_publish(self, frame):
        frame = autopilot.process(frame)
        _, jpeg = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 60])
        self._publish(jpeg.tobytes())

    def _picam2_worker(self):
        while self.running:
            try:
                frame = self.picam2.capture_array()
                if frame is not None and HAS_CV2:
                    self._encode_and_publish(frame)
            except Exception:
                drivetrain.stop_now()
                time.sleep(0.05)

    def _opencv_worker(self):
        while self.running:
            try:
                ret, frame = self.cap.read()
                if ret and frame is not None and HAS_CV2:
                    self._encode_and_publish(frame)
                else:
                    time.sleep(0.02)
            except Exception:
                drivetrain.stop_now()
                time.sleep(0.05)

    def get_frame(self):
        with self.lock:
            return self.frame_id, self.last_frame


camera = CameraStreamer()


# ==================== WEB INTERFACE ====================
HTML_PAGE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
<title>ATLAS // MISSION CONTROL</title>
<style>
  * { box-sizing: border-box; -webkit-tap-highlight-color: transparent; }
  body { margin: 0; padding: 10px; background: #0b0c10; color: #c5c6c7;
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    user-select: none; -webkit-user-select: none; text-align: center; }
  .container { max-width: 520px; margin: 0 auto; background: #1f2833; padding: 14px;
    border-radius: 18px; border: 1px solid #45a29e44; box-shadow: 0 12px 40px rgba(0,0,0,0.85); }
  .title-bar { display: flex; justify-content: space-between; align-items: center;
    padding-bottom: 8px; border-bottom: 1px solid #45a29e33; margin-bottom: 10px; }
  .title { font-size: 16px; font-weight: 800; color: #66fcf1; letter-spacing: 1px; }
  .badge { background: #45a29e22; color: #66fcf1; font-size: 11px; font-weight: 600;
    padding: 3px 8px; border-radius: 20px; border: 1px solid #66fcf144; }
  .sec-label { font-size: 11px; font-weight: 700; color: #66fcf1; text-align: left;
    text-transform: uppercase; letter-spacing: 1px; margin: 12px 0 6px 2px; }
  .card-box { background: #0b0c10; padding: 10px; border-radius: 12px;
    border: 1px solid #45a29e33; margin-bottom: 10px; }
  .video-frame { position: relative; width: 100%; height: 230px; background: #0b0c10;
    border-radius: 12px; overflow: hidden; border: 2px solid #66fcf166; }
  .cam-img { width: 100%; height: 100%; object-fit: cover; display: block; }
  .hud { position: absolute; top: 6px; left: 8px; font-size: 10px; font-weight: 700;
    color: #66fcf1; background: rgba(11, 12, 16, 0.75); padding: 2px 6px; border-radius: 4px; }
  canvas { touch-action: none; }
  #view3d { width: 100%; height: 240px; display: block; border-radius: 8px;
    border: 1px solid #45a29e44; background: radial-gradient(circle at 50% 30%, #1a2430, #0b0c10); cursor: grab; }
  #armCanvas { width: 100%; height: 120px; background: #0b0c10; border-radius: 8px;
    border: 1px solid #45a29e44; display: block; cursor: crosshair; }
  .readouts { display: grid; grid-template-columns: repeat(5, 1fr); gap: 4px;
    margin: 8px 0; font-size: 10px; color: #888; }
  .val { font-weight: 700; color: #66fcf1; font-size: 11px; }
  .slider-row { display: flex; align-items: center; justify-content: space-between; font-size: 11px; margin: 4px 0; }
  .slider-row label { width: 74px; text-align: left; color: #45a29e; font-weight: 600; }
  .slider-row input[type=range] { flex-grow: 1; margin: 0 8px; accent-color: #66fcf1; }
  .row-2 { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; align-items: start; margin-top: 8px; }
  .btn-act { background: #1f2833; color: #66fcf1; border: 1px solid #45a29e66;
    padding: 8px 4px; border-radius: 6px; font-weight: 700; font-size: 11px; cursor: pointer; }
  .btn-act:active, .btn-act.on { background: #66fcf1; color: #0b0c10; }
  .btn-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 6px; margin-top: 8px; }
  .btn-auto { background: #45a29e; color: #0b0c10; font-weight: 800; font-size: 13px; padding: 12px 4px; border: none; }
  .btn-relax { border-color: #ffaa4466; color: #ffaa44; }
  .mini-relax { padding: 4px 7px; font-size: 9px; border-color: #ffaa4466; color: #ffaa44; }
  .btn-dance { background: #45a29e; color: #0b0c10; font-weight: 800; border: none; }
  .preset-grid { display: grid; grid-template-columns: repeat(5, 1fr); gap: 5px; margin-top: 8px; }
  .stop-btn { width: 100%; margin-top: 8px; padding: 12px; background: #ff555522; color: #ff5555;
    border: 2px solid #ff5555; border-radius: 8px; font-weight: 800; font-size: 13px; cursor: pointer; letter-spacing: 1px; }
  .stop-btn:active { background: #ff5555; color: #fff; }
  .key-hint { font-size: 10px; color: #888; margin-top: 6px; }
  .joy-label { font-size: 10px; color: #45a29e; margin-bottom: 4px; }
  .speed-bar { display: flex; align-items: center; justify-content: space-between; font-size: 11px; margin-bottom: 8px; }
  #status-line { font-size: 12px; color: #66fcf1; margin-top: 6px; }
  .locked { color: #ffaa44; font-weight: 700; }
  @media (max-width: 420px) { .row-2 { grid-template-columns: 1fr; } }
</style>
</head>
<body>
<div class="container">
  <div class="title-bar">
    <div class="title">&#x1F916; ATLAS MISSION CONTROL</div>
    <div class="badge" id="badge">ONLINE</div>
  </div>

  <div class="video-frame">
    <img id="liveFeed" class="cam-img" src="" alt="Camera connecting..." />
    <div class="hud">&#x25CF; LIVE FPV FEED</div>
  </div>

  <div class="sec-label">&#x1F4CD; ROBOT VIEW (drag to rotate)</div>
  <div class="card-box">
    <canvas id="view3d" width="520" height="340"></canvas>
    <div class="key-hint" id="telLine">WHEELS L 0.00 | R 0.00 &nbsp; ARM from telemetry</div>
    <pre id="telemetryPanel" style="text-align:left;font-size:10px;color:#9fe8e4;white-space:pre-wrap;margin:6px 0 0"></pre>
  </div>

  <div class="sec-label">&#x1F9BE; ARM <span id="armLock" class="locked"></span></div>
  <div class="card-box">
    <canvas id="armCanvas" width="400" height="150"></canvas>
    <div class="readouts">
      <div>SHL: <span class="val" id="valS5">9°</span></div>
      <div>ELB: <span class="val" id="valS4">143°</span></div>
      <div>PIT: <span class="val" id="valS3">60°</span></div>
      <div>ROL: <span class="val" id="valS2">360°</span></div>
      <div>GRP: <span class="val" id="valS1">60°</span></div>
    </div>
    <div class="row-2">
      <div>
        <div class="joy-label">ARM JOYSTICK (left/right = shoulder, up/down = elbow; or I J K L)</div>
        <canvas id="armJoy" width="160" height="160" style="margin:0 auto; display:block; background:#141c24; border-radius:50%;"></canvas>
      </div>
      <div>
        <div class="slider-row"><label>Shoulder</label><input type="range" id="slS5" min="0" max="180" value="9" oninput="onSliderChange()"><button class="mini-relax" onclick="relaxJoint('s5')">RELAX</button></div>
        <div class="slider-row"><label>Elbow</label><input type="range" id="slS4" min="0" max="180" value="143" oninput="onSliderChange()"><button class="mini-relax" onclick="relaxJoint('s4')">RELAX</button></div>
        <div class="slider-row"><label>Pitch</label><input type="range" id="slS3" min="0" max="360" value="60" oninput="onSliderChange()"><button class="mini-relax" onclick="relaxJoint('s3')">RELAX</button></div>
        <div class="slider-row"><label>Roll</label><input type="range" id="slS2" min="0" max="360" value="360" oninput="onSliderChange()"><button class="mini-relax" onclick="relaxJoint('s2')">RELAX</button></div>
        <div class="slider-row"><label>Gripper</label><input type="range" id="slS1" min="0" max="180" value="60" oninput="onSliderChange()"><button class="mini-relax" onclick="relaxJoint('s1')">RELAX</button></div>
      </div>
    </div>
    <div class="preset-grid">
      <button class="btn-act" onclick="setPose(9, 175, 140, 360, 10)">PARK</button>
      <button class="btn-act" onclick="setPose(9, 143, 60, 360, 60)">READY</button>
      <button class="btn-act" onclick="setPose(55, 120, 90, 360, 60)">REACH</button>
      <button class="btn-act btn-relax" onclick="relaxRoll()">ROLL OFF</button>
      <button class="btn-act btn-dance" onclick="startDance()">&#x2728; DANCE</button>
    </div>
    <div class="key-hint">ROLL OFF releases only the wrist roll. The other joints keep holding.</div>
  </div>

  <div class="sec-label">&#x1F69B; BASE</div>
  <div class="card-box">
    <div class="row-2" style="margin-top:0">
      <div>
        <div class="joy-label">BASE JOYSTICK (or W A S D / arrows)</div>
        <canvas id="joystickCanvas" width="200" height="200" style="margin:0 auto; display:block; background:#141c24; border-radius:50%;"></canvas>
      </div>
      <div>
        <div class="speed-bar" style="flex-direction:column; align-items:stretch">
          <span>DRIVE SPEED: <b id="speedVal" style="color:#66fcf1;">80%</b></span>
          <input type="range" id="speedSlider" min="30" max="100" value="80" style="accent-color:#66fcf1;" oninput="updateSpeed(this.value)">
        </div>
        <div class="speed-bar" style="flex-direction:column; align-items:stretch">
          <span>DETECTION SENSITIVITY: <b id="sensVal" style="color:#66fcf1;">5</b></span>
          <input type="range" id="sensSlider" min="1" max="10" value="5" style="accent-color:#66fcf1;" oninput="setSens(this.value)">
        </div>
      </div>
    </div>
    <div class="btn-grid">
      <button class="btn-act btn-auto" id="modeExplore" onclick="setMode('explore')">AUTONOMOUS</button>
      <button class="btn-act" id="modeApproach" onclick="setMode('approach')">APPROACH</button>
      <button class="btn-act" id="modeOff" onclick="setMode('off')">MANUAL</button>
    </div>
    <div id="status-line">MODE: -- | STATE: --</div>
    <div class="key-hint">Keys: W/A/S/D drive | I/J/K/L arm | Space or X = E-STOP. Base and arm joysticks are ignored during autonomy.</div>
    <button class="stop-btn" onclick="emergencyStop()">&#x26A0;&#xFE0F; EMERGENCY STOP</button>
  </div>
</div>

<script>
// ---------------- startup ----------------
document.addEventListener('DOMContentLoaded', () => {
  document.getElementById('liveFeed').src = '/video_feed';
  drawArm();
  drawJoystick(joyCenterX, joyCenterY);
  drawArmJoy(0, 0);
  requestAnimationFrame(frame3d);
});

// ---------------- state ----------------
let armLocked = false;
let isDancing = false;
let tel = null;                       // latest telemetry from the Pi
let wheelL = 0, wheelR = 0;           // applied wheel efforts from telemetry
let phaseL = 0, phaseR = 0;           // visual spin phase
let lastFrameT = performance.now();
let armAngles = {s5: 9, s4: 143, s3: 60, s2: 360, s1: 60};

// ---------------- telemetry ----------------
async function pollTel() {
  try {
    const r = await fetch('/telemetry');
    tel = await r.json();
    applyTel();
  } catch (e) { /* link down: keep last values */ }
}
setInterval(pollTel, 150);

function applyTel() {
  if (!tel) return;
  armLocked = !!tel.arm_locked;
  document.getElementById('armLock').innerText = armLocked ? '(LOCKED FOR AUTONOMY)' : '';
  for (const m of ['off', 'approach', 'explore']) {
    const id = m === 'off' ? 'modeOff' : (m === 'approach' ? 'modeApproach' : 'modeExplore');
    document.getElementById(id).classList.toggle('on', tel.mode === m);
  }
  document.getElementById('status-line').innerText = 'MODE: ' + tel.mode.toUpperCase() + ' | STATE: ' + tel.state;
  document.getElementById('sensVal').innerText = tel.sens;
  document.getElementById('sensSlider').value = tel.sens;
  wheelL = tel.wheels.l; wheelR = tel.wheels.r;
  document.getElementById('telLine').innerText =
    'WHEELS L ' + wheelL.toFixed(2) + ' | R ' + wheelR.toFixed(2) + '   (arrows show spin)';
  armAngles = tel.arm;
  document.getElementById('telemetryPanel').textContent =
    'DRIVE target  L ' + Number(tel.drive_target.l).toFixed(2) +
    '  R ' + Number(tel.drive_target.r).toFixed(2) + '\\n' +
    'DRIVE applied  L ' + Number(tel.drive_applied.l).toFixed(2) +
    '  R ' + Number(tel.drive_applied.r).toFixed(2) +
    '  HW ' + tel.drive_hw + '\\n' +
    'ARM current   ' + JSON.stringify(tel.arm) + '\\n' +
    'ARM target    ' + JSON.stringify(tel.arm_target) + '\\n' +
    'ARM velocity  ' + Number(tel.arm_velocity).toFixed(2) +
    '  roll PWM ' + (tel.roll_off ? 'OFF' : 'ON');
}

// ---------------- 3D robot view ----------------
const v3 = document.getElementById('view3d');
const g3 = v3.getContext('2d');
let cam3 = {yaw: -0.7, pitch: 0.45};
let drag3 = null;
v3.addEventListener('pointerdown', (e) => {
  drag3 = {x: e.clientX, y: e.clientY, yaw: cam3.yaw, pitch: cam3.pitch};
  v3.setPointerCapture(e.pointerId);
});
v3.addEventListener('pointermove', (e) => {
  if (!drag3) return;
  cam3.yaw = drag3.yaw + (e.clientX - drag3.x) * 0.01;
  cam3.pitch = Math.max(-0.2, Math.min(1.4, drag3.pitch + (e.clientY - drag3.y) * 0.01));
});
v3.addEventListener('pointerup', () => { drag3 = null; });
v3.addEventListener('pointercancel', () => { drag3 = null; });

// World units: x forward, y left, z up. Ground is z = 0.
function project(x, y, z) {
  const cy = Math.cos(cam3.yaw), sy = Math.sin(cam3.yaw);
  const X = cy * x - sy * y;
  const Y1 = sy * x + cy * y;
  const cp = Math.cos(cam3.pitch), sp = Math.sin(cam3.pitch);
  const sY = z * cp - Y1 * sp;
  const dep = Y1 * cp + z * sp;
  const s = 5.0 / (5.0 + dep);
  const K = 66;
  return [v3.width / 2 + X * s * K, v3.height / 2 + 40 - sY * s * K, dep];
}

function drawPoly(pts, fill, stroke, lw) {
  g3.beginPath();
  g3.moveTo(pts[0][0], pts[0][1]);
  for (let i = 1; i < pts.length; i++) g3.lineTo(pts[i][0], pts[i][1]);
  g3.closePath();
  if (fill) { g3.fillStyle = fill; g3.fill(); }
  if (stroke) { g3.strokeStyle = stroke; g3.lineWidth = lw || 1; g3.stroke(); }
}

function drawLine3(a, b, col, lw) {
  g3.beginPath();
  g3.moveTo(a[0], a[1]);
  g3.lineTo(b[0], b[1]);
  g3.strokeStyle = col;
  g3.lineWidth = lw;
  g3.stroke();
}

function wheelCenter(side) {
  return [0.0, side * 0.95, 0.35];
}

function drawWheel(side, effort, phase) {
  const c = wheelCenter(side);
  const R = 0.35, half = 0.12;
  const faceY = c[1] + side * half;
  const ring = [];
  for (let i = 0; i < 28; i++) {
    const t = (i / 28) * Math.PI * 2;
    ring.push(project(c[0] + R * Math.cos(t), faceY, c[2] + R * Math.sin(t)));
  }
  drawPoly(ring, '#1b1f24', '#66fcf1aa', 2);

  // spin tick: shows the wheel turning
  const tk = [c[0] + R * 0.9 * Math.cos(phase), faceY, c[2] + R * 0.9 * Math.sin(phase)];
  drawLine3(project(c[0], faceY, c[2]), project(...tk), '#c5c6c7', 2);

  // direction arrow: arc length and thickness scale with |effort|
  const mag = Math.min(1, Math.abs(effort));
  if (mag > 0.03) {
    const dir = (effort >= 0 ? 1 : -1) * WHEEL_VIS_FLIP;
    const sweep = dir * (0.4 + 2.2 * mag);
    const start = 0.2;
    const rr = R * 0.7;
    const pts = [];
    for (let i = 0; i <= 14; i++) {
      const t = start + sweep * (i / 14);
      pts.push(project(c[0] + rr * Math.cos(t), faceY + side * 0.01, c[2] + rr * Math.sin(t)));
    }
    const col = effort >= 0 ? '#45f0a0' : '#ffaa44';
    g3.beginPath();
    g3.moveTo(pts[0][0], pts[0][1]);
    for (let i = 1; i < pts.length; i++) g3.lineTo(pts[i][0], pts[i][1]);
    g3.strokeStyle = col;
    g3.lineWidth = 1.5 + 4 * mag;
    g3.lineCap = 'round';
    g3.stroke();
    // arrowhead at the end of the arc
    const e = pts[pts.length - 1], p = pts[pts.length - 2];
    const ang = Math.atan2(e[1] - p[1], e[0] - p[0]);
    const hs = 6 + 10 * mag;
    g3.beginPath();
    g3.moveTo(e[0], e[1]);
    g3.lineTo(e[0] - hs * Math.cos(ang - 0.45), e[1] - hs * Math.sin(ang - 0.45));
    g3.moveTo(e[0], e[1]);
    g3.lineTo(e[0] - hs * Math.cos(ang + 0.45), e[1] - hs * Math.sin(ang + 0.45));
    g3.strokeStyle = col;
    g3.lineWidth = 2 + 3 * mag;
    g3.stroke();
  }
}

function drawChassis() {
  const x0 = -1.0, x1 = 1.0, y0 = -0.8, y1 = 0.8, z0 = 0.30, z1 = 0.62;
  const corners = [
    [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
    [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]
  ].map(p => project(p[0], p[1], p[2]));
  const faces = [
    {idx: [4, 5, 6, 7], col: 'rgba(69,162,158,0.55)'},   // top
    {idx: [0, 1, 5, 4], col: 'rgba(31,40,51,0.85)'},     // front (-y side)
    {idx: [1, 2, 6, 5], col: 'rgba(31,40,51,0.85)'},
    {idx: [2, 3, 7, 6], col: 'rgba(31,40,51,0.85)'},
    {idx: [3, 0, 4, 7], col: 'rgba(31,40,51,0.85)'},
    {idx: [0, 1, 2, 3], col: 'rgba(11,12,16,0.9)'}
  ];
  faces.forEach(f => f.depth = f.idx.reduce((s, i) => s + corners[i][2], 0) / 4);
  faces.sort((a, b) => b.depth - a.depth);
  faces.forEach(f => drawPoly(f.idx.map(i => corners[i]), f.col, '#45a29e88', 1));
}

function drawGrid() {
  for (let i = -4; i <= 4; i++) {
    drawLine3(project(-2.6, i * 0.55, 0), project(2.6, i * 0.55, 0), '#45a29e22', 1);
    drawLine3(project(i * 0.55, -2.2, 0), project(i * 0.55, 2.2, 0), '#45a29e22', 1);
  }
  drawLine3(project(-2.7, 0, 0.01), project(2.7, 0, 0.01), '#ff666688', 2);
  drawLine3(project(0, -2.3, 0.01), project(0, 2.3, 0.01), '#66fcf188', 2);
  drawLine3(project(0, 0, 0), project(0, 0, 1.8), '#ffffff66', 2);
}

function armPoints() {
  const s5 = armAngles.s5, s4 = armAngles.s4, s3 = armAngles.s3, s2 = armAngles.s2, s1 = armAngles.s1;
  const M = [-0.25, 0, 0.62];
  const L1 = 0.9, L2 = 0.75, Lw = 0.35;
  const a = (99 - s5) * Math.PI / 180;                    // matches the 2D IK canvas
  const E = [M[0] + L1 * Math.cos(a), 0, M[2] + L1 * Math.sin(a)];
  const g = (270 - s4) * Math.PI / 180;
  const b = a - Math.PI + g;
  const W = [E[0] + L2 * Math.cos(b), 0, E[2] + L2 * Math.sin(b)];
  const pa = (60 - s3) * 0.5 * Math.PI / 180;             // wrist pitch, same convention as the 2D canvas
  const T = [W[0] + Lw * Math.cos(pa), 0, W[2] + Lw * Math.sin(pa)];
  const perp = [-Math.sin(pa), 0, Math.cos(pa)];
  const roll = s2 * Math.PI / 180;
  const spread = 0.08 + 0.18 * (s1 / 180);
  const u = [perp[0] * Math.cos(roll), perp[1] * Math.cos(roll) + Math.sin(roll), perp[2] * Math.cos(roll)];
  const F1 = [T[0] + spread * u[0], T[1] + spread * u[1], T[2] + spread * u[2]];
  const F2 = [T[0] - spread * u[0], T[1] - spread * u[1], T[2] - spread * u[2]];
  return {M, E, W, T, F1, F2};
}

function drawArm3() {
  const P = armPoints();
  const pm = project(...P.M), pe = project(...P.E), pw = project(...P.W);
  const pt = project(...P.T), pf1 = project(...P.F1), pf2 = project(...P.F2);
  drawLine3(pm, pe, '#45a29e', 9);
  drawLine3(pe, pw, '#66fcf1', 7);
  drawLine3(pw, pt, '#c5c6c7', 5);
  drawLine3(pt, pf1, '#ff5555', 4);
  drawLine3(pt, pf2, '#ff5555', 4);
  [[pm, '#fff', 6], [pe, '#66fcf1', 5], [pw, '#66fcf1', 5], [pt, '#ff5555', 4]].forEach(([p, col, r]) => {
    g3.beginPath();
    g3.arc(p[0], p[1], r * (5 / (5 + p[2])) * 1.4, 0, Math.PI * 2);
    g3.fillStyle = col;
    g3.fill();
  });
}

function frame3d(now) {
  const dt = Math.min(0.1, (now - lastFrameT) / 1000);
  lastFrameT = now;
  phaseL += dt * wheelL * 8;
  phaseR += dt * wheelR * 8;
  g3.clearRect(0, 0, v3.width, v3.height);

  drawGrid();
  // ground shadow
  const shadow = [];
  for (let i = 0; i < 32; i++) {
    const t = i / 32 * Math.PI * 2;
    shadow.push(project(1.4 * Math.cos(t), 1.1 * Math.sin(t), 0));
  }
  drawPoly(shadow, 'rgba(0,0,0,0.35)', null);

  // back wheels first, then chassis, then front wheels and arm (crude depth order)
  drawWheel(-1, wheelL, phaseL);
  drawWheel(+1, wheelR, phaseR);
  drawChassis();
  drawArm3();

  g3.fillStyle = '#66fcf1';
  g3.font = '11px Arial';
  g3.fillText('FRONT', project(1.3, 0, 0.3)[0] - 14, project(1.3, 0, 0.3)[1]);
  requestAnimationFrame(frame3d);
}

// ---------------- 2D arm IK canvas ----------------
const aCanvas = document.getElementById('armCanvas');
const aCtx = aCanvas.getContext('2d');
const basePos = { x: 90, y: 125 };
const L1 = 80, L2 = 56;
let curS5 = 9, curS4 = 143, curS3 = 60, curS2 = 360, curS1 = 60;
let isArmInteracting = false;

function updateUI() {
  document.getElementById('valS5').innerText = Math.round(curS5) + '°';
  document.getElementById('valS4').innerText = Math.round(curS4) + '°';
  document.getElementById('valS3').innerText = Math.round(curS3) + '°';
  document.getElementById('valS2').innerText = Math.round(curS2) + '°';
  document.getElementById('valS1').innerText = Math.round(curS1) + '°';
  document.getElementById('slS5').value = curS5;
  document.getElementById('slS4').value = curS4;
  document.getElementById('slS3').value = curS3;
  document.getElementById('slS2').value = curS2;
  document.getElementById('slS1').value = curS1;
  drawArm();
}

function onSliderChange() {
  if (armLocked) { updateUI(); return; }
  curS5 = parseInt(document.getElementById('slS5').value);
  curS4 = parseInt(document.getElementById('slS4').value);
  curS3 = parseInt(document.getElementById('slS3').value);
  curS2 = parseInt(document.getElementById('slS2').value);
  curS1 = parseInt(document.getElementById('slS1').value);
  updateUI();
  sendArmState();
}

function setPose(s5, s4, s3, s2, s1) {
  if (armLocked) return;
  curS5 = s5; curS4 = s4; curS3 = s3; curS2 = s2; curS1 = s1;
  updateUI();
  sendArmState(true);
}

function relaxRoll() {
  if (armLocked) return;
  fetch('/relax').catch(() => {});
}
function relaxJoint(name) {
  if (armLocked) return;
  fetch(`/relax_joint?joint=${name}`).catch(() => {});
}

let lastArmSentTime = 0, armPending = false, armController = null;
function sendArmState(immediate = false) {
  if (armLocked) return;
  const now = Date.now();
  const elapsed = now - lastArmSentTime;
  if (immediate || elapsed >= 35) {
    lastArmSentTime = now;
    armPending = false;
    if (armController) armController.abort();
    armController = new AbortController();
    fetch(`/set?shoulder=${curS5}&elbow=${curS4}&pitch=${curS3}&roll=${curS2}&gripper=${curS1}`,
      { signal: armController.signal }).catch(() => {});
  } else if (!armPending) {
    armPending = true;
    setTimeout(() => { if (armPending) sendArmState(true); }, 35 - elapsed);
  }
}

function solveIK(targetX, targetY) {
  if (armLocked) return;
  let dx = targetX - basePos.x;
  let dy = basePos.y - targetY;
  let dist = Math.sqrt(dx * dx + dy * dy);
  dist = Math.max(Math.abs(L1 - L2) + 2, Math.min(L1 + L2 - 2, dist));
  let alpha = Math.atan2(dy, dx);
  let cosB = Math.max(-1, Math.min(1, (L1 * L1 + dist * dist - L2 * L2) / (2 * L1 * dist)));
  let beta = Math.acos(cosB);
  let cosC = Math.max(-1, Math.min(1, (L1 * L1 + L2 * L2 - dist * dist) / (2 * L1 * L2)));
  let gamma = Math.acos(cosC);
  let s5 = Math.round(99 - (alpha + beta) * 180 / Math.PI);
  let s4 = Math.round(270 - gamma * 180 / Math.PI);
  if (s5 >= 0 && s5 <= 180 && s4 >= 0 && s4 <= 180) {
    curS5 = s5; curS4 = s4;
    updateUI();
    sendArmState();
  }
}

function drawArm() {
  aCtx.clearRect(0, 0, aCanvas.width, aCanvas.height);
  let sRad = (99 - curS5) * Math.PI / 180.0;
  let elbowX = basePos.x + L1 * Math.cos(sRad);
  let elbowY = basePos.y - L1 * Math.sin(sRad);
  let gammaRad = (270 - curS4) * Math.PI / 180.0;
  let eRad = sRad - Math.PI + gammaRad;
  let wristX = elbowX + L2 * Math.cos(eRad);
  let wristY = elbowY - L2 * Math.sin(eRad);
  let pRad = ((60 - curS3) * 0.5) * Math.PI / 180.0;
  let tipX = wristX + 24 * Math.cos(pRad);
  let tipY = wristY - 24 * Math.sin(pRad);
  aCtx.fillStyle = '#45a29e44';
  aCtx.fillRect(basePos.x - 24, basePos.y, 48, 14);
  [[basePos.x, basePos.y, elbowX, elbowY, 8, '#45a29e'],
   [elbowX, elbowY, wristX, wristY, 6, '#66fcf1'],
   [wristX, wristY, tipX, tipY, 4, '#ff5555']].forEach(([x1, y1, x2, y2, w, col]) => {
    aCtx.beginPath(); aCtx.moveTo(x1, y1); aCtx.lineTo(x2, y2);
    aCtx.lineWidth = w; aCtx.strokeStyle = col; aCtx.stroke();
  });
  [[basePos.x, basePos.y, 6, '#fff'], [elbowX, elbowY, 5, '#66fcf1'], [wristX, wristY, 6, '#ff5555']]
    .forEach(([x, y, r, col]) => { aCtx.beginPath(); aCtx.arc(x, y, r, 0, Math.PI * 2); aCtx.fillStyle = col; aCtx.fill(); });
}

aCanvas.addEventListener('pointerdown', (e) => {
  if (armLocked) return;
  isArmInteracting = true;
  aCanvas.setPointerCapture(e.pointerId);
  const r = aCanvas.getBoundingClientRect();
  solveIK(e.clientX - r.left, e.clientY - r.top);
});
aCanvas.addEventListener('pointermove', (e) => {
  if (isArmInteracting) {
    const r = aCanvas.getBoundingClientRect();
    solveIK(e.clientX - r.left, e.clientY - r.top);
  }
});
aCanvas.addEventListener('pointerup', () => { isArmInteracting = false; });
aCanvas.addEventListener('pointercancel', () => { isArmInteracting = false; });

// ---------------- arm joystick + I/J/K/L ----------------
const ajCanvas = document.getElementById('armJoy');
const ajCtx = ajCanvas.getContext('2d');
let ajDown = false, ajX = 0, ajY = 0;

function drawArmJoy(x, y) {
  const cx = ajCanvas.width / 2, cy = ajCanvas.height / 2, R = 62, K = 22;
  ajCtx.clearRect(0, 0, ajCanvas.width, ajCanvas.height);
  ajCtx.beginPath(); ajCtx.arc(cx, cy, R, 0, Math.PI * 2);
  ajCtx.strokeStyle = '#45a29e44'; ajCtx.lineWidth = 2; ajCtx.stroke();
  ajCtx.beginPath(); ajCtx.arc(cx + x * R * 0.85, cy - y * R * 0.85, K, 0, Math.PI * 2);
  ajCtx.fillStyle = '#66fcf1'; ajCtx.fill();
}

function setArmJoy(clientX, clientY) {
  const r = ajCanvas.getBoundingClientRect();
  const cx = r.left + r.width / 2, cy = r.top + r.height / 2;
  let dx = (clientX - cx) / (r.width * 0.42), dy = (clientY - cy) / (r.height * 0.42);
  const d = Math.hypot(dx, dy);
  if (d > 1) { dx /= d; dy /= d; }
  ajX = dx; ajY = -dy;                  // up on the stick = positive
  drawArmJoy(ajX, ajY);
}
ajCanvas.addEventListener('pointerdown', (e) => {
  ajDown = true; ajCanvas.setPointerCapture(e.pointerId); setArmJoy(e.clientX, e.clientY);
});
ajCanvas.addEventListener('pointermove', (e) => { if (ajDown) setArmJoy(e.clientX, e.clientY); });
ajCanvas.addEventListener('pointerup', () => { ajDown = false; ajX = 0; ajY = 0; drawArmJoy(0, 0); });
ajCanvas.addEventListener('pointercancel', () => { ajDown = false; ajX = 0; ajY = 0; drawArmJoy(0, 0); });

setInterval(() => {
  let dx = ajX, dy = ajY;
  if (keys['j']) dx -= 1;
  if (keys['l']) dx += 1;
  if (keys['i']) dy += 1;
  if (keys['k']) dy -= 1;
  dx = Math.max(-1, Math.min(1, dx));
  dy = Math.max(-1, Math.min(1, dy));
  if (dx !== 0 || dy !== 0) {
    fetch(`/jog?dx=${dx.toFixed(2)}&dy=${dy.toFixed(2)}`).then(r => r.text()).then(t => {
      if (t === 'LOCKED') return;
      armLockedFlash(false);
    }).catch(() => {});
  }
}, 100);

function armLockedFlash() {}

// ---------------- base joystick + WASD ----------------
const jCanvas = document.getElementById('joystickCanvas');
const jCtx = jCanvas.getContext('2d');
const joyCenterX = jCanvas.width / 2, joyCenterY = jCanvas.height / 2;
const baseRadius = 80, knobRadius = 24;
let isJoyDragging = false, speedScale = 0.8, lastDriveL = 0, lastDriveR = 0;

function updateSpeed(v) {
  speedScale = parseInt(v) / 100.0;
  document.getElementById('speedVal').innerText = v + '%';
}
function sendDrive(l, r) {
  l = Math.round(l * speedScale * 100) / 100;
  r = Math.round(r * speedScale * 100) / 100;
  if (l === 0 && r === 0 && lastDriveL === 0 && lastDriveR === 0) return;
  lastDriveL = l; lastDriveR = r;
  fetch(`/drive?left=${l}&right=${r}`).catch(() => {});
}
// Keepalive: the Pi expires a drive command after 0.4 s.
setInterval(() => {
  if (lastDriveL !== 0 || lastDriveR !== 0) fetch(`/drive?left=${lastDriveL}&right=${lastDriveR}`).catch(() => {});
}, 150);

function drawJoystick(x, y) {
  jCtx.clearRect(0, 0, jCanvas.width, jCanvas.height);
  jCtx.beginPath(); jCtx.arc(joyCenterX, joyCenterY, baseRadius, 0, Math.PI * 2);
  jCtx.strokeStyle = '#45a29e44'; jCtx.lineWidth = 2; jCtx.stroke();
  if (x !== joyCenterX || y !== joyCenterY) {
    jCtx.beginPath(); jCtx.moveTo(joyCenterX, joyCenterY); jCtx.lineTo(x, y);
    jCtx.lineWidth = 4; jCtx.strokeStyle = '#66fcf166'; jCtx.stroke();
  }
  jCtx.beginPath(); jCtx.arc(x, y, knobRadius, 0, Math.PI * 2);
  const grad = jCtx.createRadialGradient(x - 4, y - 4, 2, x, y, knobRadius);
  grad.addColorStop(0, '#66fcf1'); grad.addColorStop(1, '#45a29e');
  jCtx.fillStyle = grad; jCtx.shadowColor = '#66fcf1aa'; jCtx.shadowBlur = 10;
  jCtx.fill(); jCtx.shadowBlur = 0;
}
function handleJoy(clientX, clientY) {
  const r = jCanvas.getBoundingClientRect();
  let dx = (clientX - r.left) * (jCanvas.width / r.width) - joyCenterX;
  let dy = (clientY - r.top) * (jCanvas.height / r.height) - joyCenterY;
  const dist = Math.sqrt(dx * dx + dy * dy);
  if (dist > baseRadius) { dx = dx / dist * baseRadius; dy = dy / dist * baseRadius; }
  drawJoystick(joyCenterX + dx, joyCenterY + dy);
  const nx = dx / baseRadius, ny = -dy / baseRadius;
  sendDrive(Math.max(-1, Math.min(1, ny + nx)), Math.max(-1, Math.min(1, ny - nx)));
}
function releaseJoy() {
  isJoyDragging = false;
  drawJoystick(joyCenterX, joyCenterY);
  sendDrive(0, 0);
}
jCanvas.addEventListener('pointerdown', (e) => {
  isJoyDragging = true;
  jCanvas.setPointerCapture(e.pointerId);
  handleJoy(e.clientX, e.clientY);
});
jCanvas.addEventListener('pointermove', (e) => { if (isJoyDragging) handleJoy(e.clientX, e.clientY); });
jCanvas.addEventListener('pointerup', releaseJoy);
jCanvas.addEventListener('pointercancel', releaseJoy);

// ---------------- keyboard ----------------
const keys = {};
window.addEventListener('keydown', (e) => {
  if (e.repeat) return;
  const k = e.key.toLowerCase();
  keys[k] = true;
  if (k === ' ' || k === 'x') { emergencyStop(); return; }
  handleKey();
});
window.addEventListener('keyup', (e) => {
  delete keys[e.key.toLowerCase()];
  handleKey();
});
function handleKey() {
  let v = 0, w = 0;
  if (keys['w'] || keys['arrowup']) v += 1;
  if (keys['s'] || keys['arrowdown']) v -= 1;
  if (keys['a'] || keys['arrowleft']) w -= 1;
  if (keys['d'] || keys['arrowright']) w += 1;
  if (v === 0 && w === 0) {
    if (!isJoyDragging) { drawJoystick(joyCenterX, joyCenterY); sendDrive(0, 0); }
  } else {
    drawJoystick(joyCenterX + w * 40, joyCenterY - v * 40);
    sendDrive(Math.max(-1, Math.min(1, v + w)), Math.max(-1, Math.min(1, v - w)));
  }
}

// ---------------- autonomy + E-stop ----------------
function setMode(m) {
  fetch(`/auto?mode=${m}`).then(() => pollTel()).catch(() => {});
}
function setSens(v) {
  document.getElementById('sensVal').innerText = v;
  fetch(`/tune?sens=${v}`).catch(() => {});
}
function emergencyStop() {
  isDancing = false;
  isArmInteracting = false;
  ajDown = false; ajX = 0; ajY = 0; drawArmJoy(0, 0);
  if (armController) armController.abort();
  armPending = false;
  lastDriveL = 0; lastDriveR = 0;
  isJoyDragging = false;
  drawJoystick(joyCenterX, joyCenterY);
  fetch('/estop').then(r => r.text()).then(t => {
    const v = t.split(',').map(Number);
    if (v.length === 5 && v.every(Number.isFinite)) {
      [curS5, curS4, curS3, curS2, curS1] = v;
      updateUI();
    }
  }).catch(() => {});
  pollTel();
}

async function startDance() {
  if (isDancing || armLocked) return;
  isDancing = true;
  const moves = [
    {s5: 9,  s4: 170, s3: 40,  s2: 360, s1: 60, hold: 1500},
    {s5: 45, s4: 110, s3: 60,  s2: 180, s1: 10, hold: 1600},
    {s5: 20, s4: 143, s3: 100, s2: 360, s1: 60, hold: 1600},
    {s5: 9,  s4: 143, s3: 60,  s2: 180, s1: 20, hold: 1400},
    {s5: 9,  s4: 143, s3: 60,  s2: 360, s1: 60, hold: 1200}
  ];
  for (const m of moves) {
    if (!isDancing || armLocked) break;
    setPose(m.s5, m.s4, m.s3, m.s2, m.s1);
    await new Promise(r => setTimeout(r, m.hold));
  }
  isDancing = false;
}
</script>
</body>
</html>
"""


# ==================== HTTP SERVER ====================
class ThreadedHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True


class MissionControlHandler(BaseHTTPRequestHandler):
    def _send(self, body, ctype="text/plain", code=200):
        data = body.encode() if isinstance(body, str) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        import json
        parsed = urllib.parse.urlparse(self.path)
        q = urllib.parse.parse_qs(parsed.query)
        path = parsed.path

        def num(name, default=0.0):
            try:
                return float(q.get(name, [default])[0])
            except (TypeError, ValueError):
                return float(default)

        if path == "/video_feed":
            self.send_response(200)
            self.send_header("Cache-Control", "no-cache, private")
            self.send_header("Pragma", "no-cache")
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
            self.end_headers()
            try:
                last_id = -1
                while True:
                    fid, frame = camera.get_frame()
                    if frame and fid != last_id:
                        last_id = fid
                        self.wfile.write(b"--FRAME\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(frame)).encode() + b"\r\n\r\n" + frame + b"\r\n")
                    else:
                        time.sleep(0.004)
            except Exception:
                pass

        elif path == "/drive":
            if autopilot.enabled:
                self._send("IGNORED")
                return
            drivetrain.set_target(num("left"), num("right"))
            self._send("OK")

        elif path == "/set":
            ok = arm.set_targets(num("shoulder", 9), num("elbow", 143), num("pitch", 60),
                                 num("roll", 360), num("gripper", 60))
            self._send("OK" if ok else "LOCKED")

        elif path == "/jog":
            ok = arm.jog(num("dx"), num("dy"))
            self._send("OK" if ok else "LOCKED")

        elif path == "/relax_joint":
            name = q.get("joint", [""])[0]
            self._send("OK" if arm.relax_joint(name) else "LOCKED")

        elif path == "/relax":
            self._send("OK" if arm.relax_roll() else "LOCKED")

        elif path == "/estop":
            autopilot.set_mode("off")
            drivetrain.stop_now()
            angles = arm.halt()
            self._send(",".join(f"{v:.1f}" for v in angles))

        elif path == "/auto":
            autopilot.set_mode(q.get("mode", ["off"])[0])
            self._send("OK")

        elif path in ("/auto_status", "/telemetry"):
            autopilot.poll()
            body = {
                "mode": autopilot.mode,
                "state": autopilot.state if HAS_CV2 else "NO_CV2",
                "arm_locked": arm.locked,
                "sens": autopilot.sens,
                "arm": arm.snapshot(),
                "arm_target": dict(arm.tgt),
                "arm_velocity": round(arm.vel_scale, 3),
                "roll_off": bool(arm.roll_off),
                "wheels": {"l": round(drivetrain.cl, 3), "r": round(drivetrain.cr, 3)},
                "drive_target": {"l": round(drivetrain.tl, 3), "r": round(drivetrain.tr, 3)},
                "drive_applied": {"l": round(drivetrain.cl, 3), "r": round(drivetrain.cr, 3)},
                "drive_hw": drivetrain.kind or "dry-run",
                "drive_expires_in": round(max(0.0, drivetrain.expires - time.time()), 3),
            }
            self._send(json.dumps(body), "application/json")

        elif path == "/tune":
            if "sens" in q:
                try:
                    autopilot.sens = max(1, min(10, int(float(q["sens"][0]))))
                except ValueError:
                    pass
            self._send("OK")

        else:
            self._send(HTML_PAGE, "text/html")

    def log_message(self, format, *args):
        pass


def main():
    server = ThreadedHTTPServer(("0.0.0.0", 8080), MissionControlHandler)
    print("\n" + "=" * 60)
    print("      ATLAS MISSION CONTROL ONLINE")
    print("  --> Local:   http://localhost:8080")
    print("  --> Network: http://<PI_IP_ADDRESS>:8080")
    print("=" * 60 + "\n")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down...")
    finally:
        autopilot.set_mode("off")
        drivetrain.stop_now()
        if camera.running and camera.picam2 is not None:
            try:
                camera.picam2.stop()
            except Exception:
                pass


if __name__ == "__main__":
    main()

