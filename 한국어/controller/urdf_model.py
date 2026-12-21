"""URDF loader + forward kinematics + STL meshes for the controller's 3D view (numpy only, no ROS).

    m = UrdfModel("urdf/R010/stewart.urdf")
    T = m.fk(Stewart.joint_states(pose))      # dict link -> 4x4 world transform in MILLIMETRES
    for link, mesh_file, T_vis, rgba in m.visuals: ...   # mesh vertices are in mm (part-frame STLs)

The URDF is the one written by src/export_urdf.py (tree + loop-closure joints b_i computed by the controller).
"""
import math, os, struct
import xml.etree.ElementTree as ET
import numpy as np


def rpy_matrix(r, p, y):
    """URDF rpy: R = Rz(y) Ry(p) Rx(r)"""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_rot(ax, q):
    ax = np.asarray(ax, float) / np.linalg.norm(ax)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K


def origin_T(el):
    """<origin xyz rpy> -> 4x4 (mm)"""
    T = np.eye(4)
    if el is not None:
        T[:3, :3] = rpy_matrix(*map(float, el.get("rpy", "0 0 0").split()))
        T[:3, 3] = np.array(list(map(float, el.get("xyz", "0 0 0").split()))) * 1000.0
    return T


def load_stl(path):
    """binary or ASCII STL -> (N, 3, 3) float32 triangles"""
    with open(path, "rb") as fh:
        data = fh.read()
    if len(data) >= 84:
        n = struct.unpack_from("<I", data, 80)[0]
        if 84 + 50 * n == len(data):
            rec = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]),
                                count=n, offset=84)
            return np.array(rec["v"], dtype=np.float32)
    pts = [list(map(float, ln.split()[1:4])) for ln in data.decode("ascii", "ignore").splitlines()
           if ln.strip().startswith("vertex")]
    return np.array(pts, dtype=np.float32).reshape(-1, 3, 3)


class UrdfModel:
    def __init__(self, path):
        self.path = path
        root = ET.parse(path).getroot()
        base = os.path.dirname(os.path.abspath(path))
        mats = {}
        for m in root.findall("material"):
            c = m.find("color")
            if c is not None:
                mats[m.get("name")] = tuple(map(float, c.get("rgba").split()))
        self.visuals = []                       # (link, mesh file, T_link_mesh (mm), rgba)
        self.links = []
        for ln in root.findall("link"):
            self.links.append(ln.get("name"))
            for v in ln.findall("visual"):
                g = v.find("geometry/mesh")
                if g is None:
                    continue
                mat = v.find("material")
                rgba = mats.get(mat.get("name"), (0.7, 0.7, 0.7, 1)) if mat is not None else (0.7, 0.7, 0.7, 1)
                sc = float(g.get("scale", "1 1 1").split()[0])          # 0.001 = mesh in mm
                T = origin_T(v.find("origin"))
                S = np.diag([sc * 1000.0] * 3 + [1.0])                   # mesh units -> mm
                self.visuals.append((ln.get("name"), os.path.join(base, g.get("filename")), T @ S, rgba))
        self.joints = {}                        # child -> (name, type, parent, T_origin (mm), axis)
        for j in root.findall("joint"):
            ax = j.find("axis")
            self.joints[j.find("child").get("link")] = (
                j.get("name"), j.get("type"), j.find("parent").get("link"), origin_T(j.find("origin")),
                np.array(list(map(float, ax.get("xyz").split()))) if ax is not None else None)
        roots = [l for l in self.links if l not in self.joints]
        self.root = roots[0] if roots else "base_link"

    def fk(self, js):
        """joint values (rad / m) -> {link: 4x4 world transform, mm}"""
        out = {self.root: np.eye(4)}

        def get(link):
            if link in out:
                return out[link]
            name, typ, parent, T, ax = self.joints[link]
            M = get(parent) @ T
            q = js.get(name, 0.0)
            if typ in ("revolute", "continuous"):
                R = np.eye(4)
                R[:3, :3] = axis_rot(ax, q)
                M = M @ R
            elif typ == "prismatic":
                D = np.eye(4)
                D[:3, 3] = ax * q * 1000.0
                M = M @ D
            out[link] = M
            return M

        for l in self.links:
            get(l)
        return out
