"""
Stewart platform controller core.   R008: 3-RRSR (3 legs, 3 servos on the base + 3 on the platform).

  pose (tx, ty, tz [mm], roll, pitch, yaw [deg])  --IK-->  6 servo angles  --calibration-->  PCA9685 ticks (R013)
                                                    +-> URDF joint states (all joints, loops closed)
  servo order: [base_0, base_1, base_2, top_0, top_1, top_2]  (= PCA9685 CH10..CH15, calibration.json, R013)

Uses the design's own kinematics (src/kinematics.py + src/params.py) so controller and CAD can never drift apart.
Backends (controller/backends.py): sim (print), serial (Arduino + PCA9685 firmware), pca9685 (I2C from a Pi).
"""
import json, math, os, sys, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))
import params as P          # noqa: E402
import kinematics as K      # noqa: E402

T_PL_HOME = np.eye(4)
T_PL_HOME[2, 3] = K.H0
SERVO_NAMES = [f"base_{i}" for i in range(3)] + [f"top_{i}" for i in range(3)]


class PoseError(ValueError):
    pass


class Stewart:
    def __init__(self, backend=None, calibration=os.path.join(HERE, "calibration.json")):
        self.backend = backend
        self.cal = json.load(open(calibration, encoding="utf-8"))["servos"]
        self.pose = (0.0,) * 6
        self.angles = [0.0] * 6

    # ------------------------------------------------------------ kinematics
    @staticmethod
    def solve(pose):
        """Servo angles (deg) for a pose, or raise PoseError with the reason."""
        ok, d = K.check(pose)
        if d is None:
            raise PoseError(f"unreachable pose {pose}")
        if not ok:
            raise PoseError(f"pose {pose} outside limits: servo {d[0]:.0f}/{P.SERVO_LIMIT}, "
                            f"S-joint A {d[1]:.0f}/{P.A_LIMIT}, gimbal {d[2]:.2f}/{P.GIMBAL_MIN}")
        return K.ik(pose)

    def servo_deg(self, angles):
        """model angles (0 = home) -> calibrated servo angles 0..180 (R013)."""
        return [c["home_deg"] + c["direction"] * (a + c["trim_deg"]) for c, a in zip(self.cal, angles)]

    def pulses(self, angles):
        """R013: PCA9685 ticks (50 Hz) per servo from the measured 0/90/180 deg points (calib.h angleToTicks)."""
        out = []
        for c, d in zip(self.cal, self.servo_deg(angles)):
            d = min(max(d, 0.0), 180.0)
            if d <= 90:
                v = c["p0"] + (c["p90"] - c["p0"]) * d / 90.0
            else:
                v = c["p90"] + (c["p180"] - c["p90"]) * (d - 90.0) / 90.0
            out.append(int(round(v)))
        return out

    @property
    def channels(self):
        return [c["channel"] for c in self.cal]

    # ------------------------------------------------------------ motion
    def move_to(self, pose, duration=0.0, rate_hz=50):
        """Linear move in pose space (every intermediate pose is IK-checked before anything is sent)."""
        start = np.array(self.pose, float)
        goal = np.array(pose, float)
        steps = max(1, int(duration * rate_hz))
        path = [tuple(float(x) for x in start + (goal - start) * (k / steps)) for k in range(1, steps + 1)]
        sols = [self.solve(p) for p in path]          # raises before moving if any point is bad
        for p, a in zip(path, sols):
            self._send(p, a)
            if steps > 1:
                time.sleep(1.0 / rate_hz)

    def _send(self, pose, angles):
        self.pose, self.angles = tuple(pose), list(angles)
        if self.backend:
            self.backend.write(self.pulses(angles))

    def home(self, duration=1.0):
        self.move_to((0, 0, 0, 0, 0, 0), duration)

    # ------------------------------------------------------------ URDF joint states
    @staticmethod
    def joint_states(pose):
        """dict joint_name -> value (rad or m) for urdf/<REV>/stewart.urdf, including loop-closure joints b_i."""
        f0, f = K.frames(), K.frames(pose)
        if f is None:
            raise PoseError(f"unreachable pose {pose}")
        js = {"plat_x": pose[0] / 1000, "plat_y": pose[1] / 1000, "plat_z": pose[2] / 1000,
              "plat_yaw": math.radians(pose[5]), "plat_pitch": math.radians(pose[4]), "plat_roll": math.radians(pose[3])}
        Tp0, Tp = T_PL_HOME, f["T_platform"] @ T_PL_HOME
        o = lambda L0, a, b: np.linalg.inv(L0[a]) @ L0[b]
        for i, (L0, L) in enumerate(zip(f0["legs"], f["legs"])):
            js[f"servo_lo_{i}"] = math.radians(L["ab"])          # URDF axis (0,0,SERVO_AXIS) -> value == angle
            js[f"servo_up_{i}"] = math.radians(L["at"])
            js[f"elbow_{i}"] = K.joint_angle(L["crank_lo"], L["rod"], o(L0, "crank_lo", "rod"), (0, 1, 0))
            js[f"n_{i}"] = K.joint_angle(L["crank_up"], L["swivel"], o(L0, "crank_up", "swivel"), (0, 0, 1))
            js[f"a_{i}"] = K.joint_angle(L["swivel"], L["yoke"], o(L0, "swivel", "yoke"), (1, 0, 0))
            js[f"b_{i}"] = K.joint_angle(L["rod"], L["yoke"], o(L0, "rod", "yoke"), (0, 1, 0))   # loop closure
        return js
