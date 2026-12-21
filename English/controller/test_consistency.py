"""Consistency test (R008, 3-RRSR): URDF forward kinematics with controller joint_states == CAD frames
(kinematics.frames), and the 3 loop closures (rod top bearing == yoke) hold.   python controller/test_consistency.py"""
import math, os, sys
import xml.etree.ElementTree as ET
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from stewart import Stewart, PoseError, K, P   # noqa: E402

URDF = os.path.join(HERE, "..", "urdf", P.REV, "stewart.urdf")


def rpy_m(r, p, y):
    return K.rotm(math.degrees(r), math.degrees(p), math.degrees(y))


def axis_rot(ax, q):
    ax = np.array(ax, float) / np.linalg.norm(ax)
    Kx = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + math.sin(q) * Kx + (1 - math.cos(q)) * Kx @ Kx


def load():
    root = ET.parse(URDF).getroot()
    J = {}
    for j in root.findall("joint"):
        o = j.find("origin")
        T = np.eye(4)
        T[:3, :3] = rpy_m(*map(float, o.get("rpy").split()))
        T[:3, 3] = np.array(list(map(float, o.get("xyz").split()))) * 1000
        ax = j.find("axis")
        J[j.find("child").get("link")] = (j.get("name"), j.get("type"), j.find("parent").get("link"), T,
                                           list(map(float, ax.get("xyz").split())) if ax is not None else None)
    return J


def fk(J, js, link, cache):
    if link == "base_link":
        return np.eye(4)
    if link in cache:
        return cache[link]
    name, typ, parent, T, ax = J[link]
    M = fk(J, js, parent, cache) @ T
    q = js.get(name, 0.0)
    if typ == "revolute":
        R = np.eye(4)
        R[:3, :3] = axis_rot(ax, q)
        M = M @ R
    elif typ == "prismatic":
        D = np.eye(4)
        D[:3, 3] = np.array(ax) * q * 1000
        M = M @ D
    cache[link] = M
    return M


def main():
    J = load()
    worst_frame, worst_loop = 0.0, 0.0
    poses = [(0, 0, 0, 0, 0, 0), (15, -10, 8, 5, -7, 8), (-12, 10, -8, -5, 5, -8), (0, 0, 15, 10, 0, 0)]
    for pose in poses:
        js = Stewart.joint_states(pose)
        f = K.frames(pose)
        cache = {}
        for i, L in enumerate(f["legs"]):
            for link, key in ((f"crank_lo_{i}", "crank_lo"), (f"rod_{i}", "rod"), (f"crank_up_{i}", "crank_up"),
                              (f"swivel_{i}", "swivel"), (f"yoke_{i}", "yoke"), (f"servo_up_body_{i}", "mount_up")):
                d = np.abs(fk(J, js, link, cache) - L[key]).max()
                worst_frame = max(worst_frame, d)
            Tr, Ty = fk(J, js, f"rod_{i}", cache), fk(J, js, f"yoke_{i}", cache)
            gap = np.linalg.norm((Tr @ np.array([0, -P.ROD_B_OFF, P.ROD_L, 1]))[:3] - Ty[:3, 3])
            par = np.linalg.norm(np.cross(Tr[:3, 1], Ty[:3, 1]))
            worst_loop = max(worst_loop, gap + par)
        print(f"pose {pose}: servo deg {[round(x, 2) for x in Stewart.solve(pose)]}")
    print(f"max |URDF FK - CAD frame| = {worst_frame:.2e}   max loop-closure error = {worst_loop:.2e}")
    try:
        Stewart.solve((0, 0, 0, 0, 0, 40))
        print("limit check FAILED to reject")
        ok_lim = False
    except PoseError as e:
        print("limit check OK ->", e)
        ok_lim = True
    ok = worst_frame < 1e-3 and worst_loop < 1e-3 and ok_lim   # mm; limited by URDF decimal rounding
    print("RESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
