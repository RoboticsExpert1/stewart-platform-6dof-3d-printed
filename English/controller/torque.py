"""Real-time servo torque estimate (quasi-static, same statics as src/strength.py, D-22).

Upper body = platform + deck (max(CAD, 200 g)) + 3 upper leg chains + payload, CoM from strength.body().
Load = (payload + body) * g * load_factor, straight down. Each leg pushes the upper body at the S centre with
F_i = f_i * rod_i + g_i * t_i (6x6, statically determinate); servo torque = moment of F_i about the servo shaft.
    tm = TorqueModel(payload_kg=0.5, load_factor=1.2)
    tau = tm.torques(pose)      # [base_0, base_1, base_2, top_0, top_1, top_2] in N.m (magnitude)
"""
import os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))
import params as P          # noqa: E402
import kinematics as K      # noqa: E402
import strength as S        # noqa: E402


class TorqueModel:
    def __init__(self, payload_kg=None, load_factor=1.2):
        self.set(P.PAYLOAD_KG if payload_kg is None else payload_kg, load_factor)

    def set(self, payload_kg, load_factor):
        self.payload, self.factor = payload_kg, load_factor
        self.m, self.zc, *_ = S.body(payload_kg)

    def torques(self, pose):
        f = K.frames(tuple(pose))
        if f is None:
            return None
        com = (f["T_platform"] @ np.array([0, 0, K.H0 + self.zc, 1]))[:3]
        fg = S.leg_forces(f, np.array([0, 0, -self.m * S.G * self.factor]), com)
        lo, up = [], []
        for Lg, Ks, (fi, gi) in zip(f["legs"], K.LEGS, fg):
            F = fi * Lg["rod_dir"] + gi * Ks["t"]
            lo.append(abs(Ks["t"] @ np.cross(Lg["Cl"] - Ks["Sb"], F)) / 1000)
            Pw = Lg["crank_up"][:3, 3] - P.SW_DROP * Lg["n"]
            up.append(abs(Lg["n"] @ np.cross(Lg["Cu"] - Pw, F)) / 1000)
        return lo + up
