"""Kinematics (numpy only) - single source for IK, part frames, joint angles, workspace report.
Used by: src/build.py (FreeCAD placements), src/assembly.py, src/export_urdf.py, controller/.
Run:  python src/kinematics.py   -> build/<REV>/kinematics_report.txt

R008 architecture 3-RRSR (D-18). Servo order everywhere: [base_0, base_1, base_2, top_0, top_1, top_2].
  base angle ab : + = crank tip UP   (rotation about +t)       home: crank horizontal, pointing radially IN
  top  angle at : + = CCW seen from above (rotation about +n)  home: crank radial, pointing OUT
Leg plane: the rod moves in the plane {p : p.t = Sb.t} (elbow axis = t). The S-joint centre Cu is ROD_B_OFF
on the -t side of that plane (yoke beside the rod), so the top servo keeps (Cu - Sb).t = -ROD_B_OFF and
the base servo keeps |Cu + ROD_B_OFF t - Cl| = ROD_L. Both are closed form (a cos x + b sin x = c).

Frames are 4x4 homogeneous matrices (mm) mapping PART frame -> WORLD.
  mount    : base servo mount. origin shaft axis (in rod plane) projected to Z=0, X=u=t (shaft out), Y=z x t, Z=up
  crank_lo : origin on shaft at crank boss outer face, Z=shaft out (t), Y=crank direction, X=Y x Z
  rod      : origin elbow axis in the rod mid-plane, Y=t, Z=rod (elbow -> top bearing), X=Y x Z
  yoke     : origin S centre, X=A, Y=B(=t), Z=X x Y
  swivel   : origin S centre, Z=n (platform normal), X=A, Y=n x A
  crank_up : origin on top shaft at crank boss outer face, Z=shaft out (-n, down), Y=crank direction, X=Y x Z
  mount_up : top servo 'mount frame' (same convention as mount, so the same dummy servo fits): X=-n, Y=t_p, Z=r_p
  platform : world placement of the platform body (identity at home)
"""
import math, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import params as P

A, L = P.CRANK_A, P.ROD_L
OFF = P.ROD_B_OFF
Z = np.array([0.0, 0.0, 1.0])
SERVO_AXIS = [1, 1, 1, -1, -1, -1]      # servo rotation axis in the crank part frame (+Z or -Z); URDF uses this


def unit(v):
    return v / np.linalg.norm(v)


def rotm(roll, pitch, yaw):
    r, p, y = map(math.radians, (roll, pitch, yaw))
    Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def H(o, x, y, z):
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x, y, z, o
    return m


def legs_static():
    out = []
    for i in range(3):
        r, t = (np.array(v) for v in P.leg_axes(i))
        m0 = P.RB * r + OFF * t                     # mount origin (Z=0); rod plane passes through it
        out.append(dict(r=r, t=t, m0=m0, Sb=m0 + P.SHAFT_Z * Z))
    return out


LEGS = legs_static()
H0 = P.SHAFT_Z + math.sqrt(L * L - ((P.RP + A) - (P.RB - A)) ** 2)   # S-centre height at home


def platform_T(pose):
    """platform body transform (home world -> world): rotate about (0,0,H0) then translate."""
    tx, ty, tz, rr, pp, yy = pose
    T = np.eye(4)
    T[:3, :3] = rotm(rr, pp, yy)
    T[:3, 3] = np.array([tx, ty, tz + H0]) - T[:3, :3] @ np.array([0, 0, H0])
    return T


def _trig(a, b, c):
    """a cos x + b sin x = c ; root closest to 0, or None."""
    R = math.hypot(a, b)
    if R < 1e-12 or abs(c) > R:
        return None
    ph, d = math.atan2(b, a), math.acos(c / R)
    cands = [((ph + s * d) + math.pi) % (2 * math.pi) - math.pi for s in (1, -1)]
    return min(cands, key=abs)


def _solve(T):
    """returns per-leg (ab, at, Cu, Cl) in radians / mm, or None."""
    R = T[:3, :3]
    res = []
    for Lg in LEGS:
        r, t, Sb = Lg["r"], Lg["t"], Lg["Sb"]
        Pw = (T @ np.append(P.RP * r + [0, 0, H0], 1))[:3]     # top shaft axis at the S-centre plane
        rp, tp = R @ r, R @ t
        at = _trig(A * (rp @ t), A * (tp @ t), -OFF - (Pw - Sb) @ t)
        if at is None:
            return None
        Cu = Pw + A * (math.cos(at) * rp + math.sin(at) * tp)
        d = Cu + OFF * t - Sb
        ab = _trig(-(d @ r), d @ Z, (d @ d + A * A - L * L) / (2 * A))
        if ab is None:
            return None
        Cl = Sb + A * (-math.cos(ab) * r + math.sin(ab) * Z)
        res.append((ab, at, Cu, Cl))
    return res


def ik(pose):
    """servo angles (deg) [base_0..2, top_0..2] or None if unreachable."""
    s = _solve(platform_T(pose))
    if s is None:
        return None
    return [math.degrees(x[0]) for x in s] + [math.degrees(x[1]) for x in s]


def frames(pose=(0, 0, 0, 0, 0, 0)):
    """All part frames + joint data for one pose. Returns dict or None if unreachable."""
    T = platform_T(pose)
    s = _solve(T)
    if s is None:
        return None
    R = T[:3, :3]
    n = R @ Z
    legs = []
    for Lg, (ab, at, Cu, Cl) in zip(LEGS, s):
        r, t, Sb = Lg["r"], Lg["t"], Lg["Sb"]
        rp, tp = R @ r, R @ t
        Pw = (T @ np.append(P.RP * r + [0, 0, H0], 1))[:3]
        d_lo = -math.cos(ab) * r + math.sin(ab) * Z
        d_up = math.cos(at) * rp + math.sin(at) * tp
        rod = unit(Cu + OFF * t - Cl)
        Av = np.cross(t, n)
        gimbal = np.linalg.norm(Av)                  # |B x n| -> 0 at gimbal lock
        Av = Av / gimbal
        if Av @ rp < 0:
            Av = -Av
        bendA = math.degrees(math.atan2(t @ n, t @ np.cross(n, Av)))
        legs.append(dict(
            ab=math.degrees(ab), at=math.degrees(at), Cl=Cl, Cu=Cu, rod_dir=rod, A=Av, n=n, bendA=bendA, gimbal=gimbal,
            mount=H(Lg["m0"], t, np.cross(Z, t), Z),
            crank_lo=H(Sb - P.ELB_BACK * t, np.cross(d_lo, t), d_lo, t),
            rod=H(Cl, np.cross(t, rod), t, rod),
            yoke=H(Cu, Av, t, np.cross(Av, t)),
            swivel=H(Cu, Av, np.cross(n, Av), n),
            crank_up=H(Pw + P.SW_DROP * n, np.cross(d_up, -n), d_up, -n),
            mount_up=H(Pw + (P.SW_DROP - P.ELB_BACK) * n - P.SHAFT_Z * rp, -n, tp, rp),
        ))
    return dict(T_platform=T, legs=legs)


def joint_angle(T_parent, T_child, T_origin, axis):
    """URDF-style joint value: T_child = T_parent @ T_origin @ Rot(axis, q). Returns q (rad)."""
    Rrel = (T_parent[:3, :3] @ T_origin[:3, :3]).T @ T_child[:3, :3]
    ax = np.array(axis, float)
    p = np.cross(ax, [1, 0, 0])
    if np.linalg.norm(p) < 1e-6:
        p = np.cross(ax, [0, 1, 0])
    p = unit(p)
    q = Rrel @ p
    return math.atan2(np.cross(p, q) @ ax, p @ q)


def check(pose):
    """(ok, (max |servo| deg, max |bendA| deg, min gimbal)) ; (False, None) if unreachable."""
    f = frames(pose)
    if f is None:
        return False, None
    lg = f["legs"]
    ms = max(max(abs(Lg["ab"]), abs(Lg["at"])) for Lg in lg)
    ba = max(abs(Lg["bendA"]) for Lg in lg)
    gm = min(Lg["gimbal"] for Lg in lg)
    ok = ms <= P.SERVO_LIMIT and ba <= P.A_LIMIT and gm > P.GIMBAL_MIN
    return ok, (ms, ba, gm)


def axis_range(k, step=0.5, mx=80.0):
    """single-axis reachable range (lo, hi) for pose component k."""
    rng = []
    for sgn in (1, -1):
        v = 0.0
        while v < mx:
            p = [0.0] * 6
            p[k] = sgn * (v + step)
            if not check(p)[0]:
                break
            v += step
        rng.append(sgn * v)
    return rng[1], rng[0]


COMBOS = [(15, 15, 10, 8, 8, 10), (-15, 10, -10, -8, 8, -10), (20, 0, 0, 0, 0, 15), (0, 0, 15, 10, 0, 0),
          (10, -10, 5, 5, -5, 10), (-10, -10, 0, 0, 10, -10)]


def main():
    lines = [f"Rev {P.REV}  kinematics report (3-RRSR, 3 legs, 6 servos)", "=" * 60]
    lines.append(f"home S-centre height H0 = {H0:.2f} mm")
    f = frames()
    lines.append("home servo angles: " + ", ".join(f"{x:.2f}" for x in ik((0,) * 6)))
    lines.append(f"home gimbal |B x n|: {min(Lg['gimbal'] for Lg in f['legs']):.3f}")
    lines.append("")
    lines.append(f"Range (limits: servo +/-{P.SERVO_LIMIT}, S-joint A {P.A_LIMIT} deg, gimbal > {P.GIMBAL_MIN})")
    for k, name in enumerate(["tx", "ty", "tz", "roll", "pitch", "yaw"]):
        lo, hi = axis_range(k)
        lines.append(f"  {name:6s}: {lo:+6.1f} .. {hi:+6.1f}")
    for pose in COMBOS:
        ok, d = check(pose)
        lines.append(f"combined {pose}: {'OK' if ok else 'FAIL'} "
                     + (f"servo {d[0]:.0f}, A-bend {d[1]:.0f}, gimbal {d[2]:.2f}" if d else "unreachable"))
    rep = "\n".join(lines)
    print(rep)
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "build", P.REV)
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "kinematics_report.txt"), "w", encoding="utf-8") as fh:
        fh.write(rep + "\n")


if __name__ == "__main__":
    main()
