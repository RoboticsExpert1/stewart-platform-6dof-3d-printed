"""
Torque & strength analysis (numpy only).  python src/strength.py  -> build/<REV>/strength_report.txt
R009 (D-22). Loads and allowables: params.py P-300..P-322 (ASSUMED values are marked there).

Statics (servos locked, joint friction 0):
  Upper body = platform + top servos + top cranks + swivels (+ yokes, half rods) with the load at the common CoM.
  Each leg pushes the upper body at the S centre Cu with  F_i = f_i * rod_i + g_i * t_i
    f = in-plane force (the rod is pinned about t at the elbow -> in-plane force lies on the rod line)
    g = out-of-plane force (carried by the rod as a CANTILEVER from the elbow -> elbow moment)
  6 unknowns (f_i, g_i) x 3 legs = 6 equilibrium equations -> statically determinate.
  The 3-revolute S joint (B, A, n through Cu) passes force only, so every S-joint link sees F_i through Cu.
Checked per pose sample x load case: servo torques, rod (bending+axial, buckling), crank arms (base & top),
swivel hub & slab, 688 pairs (elbow, top crank tip) and singles (A, B), servo output-shaft bending.
"""
import glob, json, math, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import params as P
import kinematics as K

G = 9.81
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
BODY_T = getattr(P, "ROD_BODY_T", P.ROD_T)          # rod body thickness along t (R009 may thicken the body)
LIP_T = getattr(P, "CR_LIP_T", 0.0)                  # gap between the two 688 in a crank tip (R009)
BRG_SPAN = P.BRG_W + LIP_T                           # centre distance of the two bearings in a crank tip


# ---------------------------------------------------------------- section properties (mm)
def rect(b, h):
    """b = width (in the bending plane's neutral-axis direction), h = depth (stress varies along h)."""
    return b * h, b * h * h / 6.0


def torsion_W(b, c):
    """rectangular section b >= c: tau_max = T / (alpha b c^2)."""
    b, c = max(b, c), min(b, c)
    r = b / c
    alpha = 0.208 + (0.333 - 0.208) * (1 - math.exp(-(r - 1) * 0.9))   # 0.208 (square) .. 0.333 (thin)
    return alpha * b * c * c


def vm(s, t):
    return math.sqrt(s * s + 3 * t * t)


# ---------------------------------------------------------------- masses (kg) from the latest massprops
def masses():
    p = os.path.join(ROOT, "build", P.REV, "part_frame", "massprops.json")
    if not os.path.exists(p):
        p = sorted(glob.glob(os.path.join(ROOT, "build", "R*", "part_frame", "massprops.json")))[-1]
    mp = json.load(open(p, encoding="utf-8"))
    g = lambda k: mp.get(k, {"mass_g": 0.0})["mass_g"] / 1000.0
    per_leg = (0.055 + g("crank") + g("dummy_horn") + g("dummy_brg_crank") + g("swivel") + g("dummy_brg_swivel")
               + 2 * g("pin") + g("yoke") + g("dummy_brg_yoke") + g("dummy_bolt_top") + g("dummy_bolt_a")
               + g("dummy_bolt_b") + 0.5 * (g("rod") + g("dummy_bolt_elbow")))
    deck = max(g("deck"), getattr(P, "DECK_MASS_KG", 0.0))      # R010: payload deck (budget 200 g)
    return g("platform") + g("dummy_bolt_deck"), per_leg, p, deck, g


def z_platform_top():
    u_ear = -P.ELB_BACK - P.CR_BOSS_T + P.HORN_RECESS_H - P.HORN_TOP_ABOVE_CASE - (P.SRV_H_CASE - P.SRV_H_EAR)
    return (P.SW_DROP - P.ELB_BACK) - (u_ear + P.SRV_EAR_T)


def body(payload=None):
    """total moving mass (kg) and CoM height in the platform frame (S-centre plane = 0)."""
    payload = P.PAYLOAD_KG if payload is None else payload
    m_pl, m_leg, src, m_deck, _ = masses()
    zt = z_platform_top()
    zd = zt + getattr(P, "DECK_GAP", 0.0) + getattr(P, "DECK_T", 0.0)     # deck top (payload face)
    parts = [(m_pl, zt - P.PL_T / 2), (3 * m_leg, 0.55 * zt), (m_deck, zd - 6.0), (payload, zd + P.PAYLOAD_H)]
    m = sum(a for a, _ in parts)
    return m, sum(a * z for a, z in parts) / m, m_pl, m_leg, src, m_deck


# ---------------------------------------------------------------- statics
def leg_forces(f, load_F, com):
    """solve F_i = f_i rod_i + g_i t_i such that sum F_i + load = 0, sum (Cu_i - com) x F_i = 0."""
    A = np.zeros((6, 6))
    for i, (Lg, Ks) in enumerate(zip(f["legs"], K.LEGS)):
        for j, d in enumerate((Lg["rod_dir"], Ks["t"])):
            A[:3, 2 * i + j] = d
            A[3:, 2 * i + j] = np.cross(Lg["Cu"] - com, d)
    x = np.linalg.solve(A, -np.concatenate([load_F, np.zeros(3)]))
    return [(x[2 * i], x[2 * i + 1]) for i in range(3)]


def evaluate(pose, load_F, zc):
    """all checked quantities for one pose & load (N, mm, N.mm, MPa)."""
    f = K.frames(pose)
    T = f["T_platform"]
    com = (T @ np.array([0, 0, K.H0 + zc, 1]))[:3]
    fg = leg_forces(f, load_F, com)
    out = []
    a, s_rod = P.CRANK_A, P.ROD_L
    w_sec = P.ROD_W - (P.ROD_W - getattr(P, "ROD_W_TOP", P.ROD_W)) * P.ROD_LUG_R / P.ROD_L   # tapered rod (R009)
    A_rod, Zx_rod = rect(w_sec, BODY_T)                         # weak axis: stress across the thickness (t)
    Wt_rod = torsion_W(w_sec, BODY_T)
    A_arm, Zx_arm = rect(P.CR_ARM_W, P.CR_T)                    # out-of-plane bending of a crank arm
    _, Zz_arm = rect(P.CR_T, P.CR_ARM_W)                        # in-plane bending
    Wt_arm = torsion_W(P.CR_ARM_W, P.CR_T)
    hub = 2 * P.SW_HUB_HALF
    Z_hub = (hub ** 4 - math.pi * P.M4_TAP ** 4 / 64 * 12) / (6 * hub)   # square minus bolt hole (approx)
    _, Zy_slab = rect(2 * P.SW_SLAB_HALF_W, P.SW_SLAB_T)
    _, Zx_slab = rect(P.SW_SLAB_T, 2 * P.SW_SLAB_HALF_W)
    Wt_slab = torsion_W(2 * P.SW_SLAB_HALF_W, P.SW_SLAB_T)
    for Lg, Ks, (fi, gi) in zip(f["legs"], K.LEGS, fg):
        t, rod, n, Cu, Cl = Ks["t"], Lg["rod_dir"], Lg["n"], Lg["Cu"], Lg["Cl"]
        F = fi * rod + gi * t
        Sb = Ks["Sb"]
        O = Lg["crank_up"][:3, 3]                                # top crank origin (boss outer face on shaft)
        d_up = Lg["crank_up"][:3, 1]
        d_lo = Lg["crank_lo"][:3, 1]
        Pw = O - P.SW_DROP * n
        r = {}
        r["tau_top"] = abs(n @ np.cross(Cu - Pw, F)) / 1000
        r["tau_base"] = abs(t @ np.cross(Cl - Sb, F)) / 1000
        Me = np.cross(Cu - Cl, F)                                 # moment the crank puts on the rod at the elbow
        # rod: section at the body start (lug edge)
        sec = Cl + P.ROD_LUG_R * rod
        Ms = np.cross(Cu - sec, F)
        Xr = np.cross(t, rod)
        sig = abs(fi) / A_rod + abs(Ms @ Xr) / Zx_rod
        r["rod_vm"] = vm(sig, abs(Ms @ rod) / Wt_rod)
        if hasattr(P, "ROD_SLOT_W"):                              # R010: section at the start of the slot
            z0 = P.ROD_SLOT_Z[0] - P.ROD_SLOT_W / 2
            ws = P.ROD_W - (P.ROD_W - P.ROD_W_TOP) * z0 / P.ROD_L - P.ROD_SLOT_W
            Ms2 = np.cross(Cu - (Cl + z0 * rod), F)
            A2, Z2 = rect(ws, BODY_T)
            r["rod_slot_vm"] = vm(abs(fi) / A2 + abs(Ms2 @ Xr) / Z2, abs(Ms2 @ rod) / torsion_W(ws, BODY_T))
        r["rod_comp"] = max(0.0, -fi)
        r["rod_g"] = abs(gi)
        r["elbow_M"] = np.linalg.norm(Me - (Me @ t) * t) / 1000
        # R021: single elbow 688 (crank tip) - radial + moment (edge-load estimate)
        pc = Cl - (P.ELB_BACK + P.BRG_FLOOR_T + P.BRG_W / 2) * t
        Mc = -Me + np.cross(Cl - pc, -F)
        Fp = F - (F @ t) * t
        Mp = Mc - (Mc @ t) * t
        r["brg_elbow"] = np.linalg.norm(Fp) + 2 * np.linalg.norm(Mp) / P.BRG_PITCH_D
        # R021: printed rod pin root (bending across the layers)
        arm = P.BRG_FLANGE_T + P.BRG_FLOOR_T + P.BRG_W / 2
        zp = math.pi * (P.PIN_D ** 4 - P.M4_TAP ** 4) / (32 * P.PIN_D)
        r["pin_root"] = np.linalg.norm(F) * arm / zp
        # base crank arm at the hub (plate mid-plane)
        up = -P.ELB_BACK - P.CR_BOSS_T + P.CR_T / 2
        q = Sb + up * t + P.CR_HUB_R * d_lo
        Mq = np.cross(Cl - q, -F) - Me
        Xc = np.cross(d_lo, t)
        s = abs(Mq @ Xc) / Zx_arm + abs(Mq @ t) / Zz_arm + abs(F @ d_lo) / A_arm
        r["crank_lo_vm"] = vm(s, abs(Mq @ d_lo) / Wt_arm)
        # base servo shaft bending at the horn face
        uh = -P.ELB_BACK - P.CR_BOSS_T + P.HORN_RECESS_H
        h = Sb + uh * t
        Mh = np.cross(Cl - h, -F) - Me
        r["shaft_lo"] = np.linalg.norm(Mh - (Mh @ t) * t) / 1000
        # top crank arm at the hub
        q = O + (P.CR_BOSS_T - P.CR_T / 2) * n + P.CR_HUB_R * d_up
        Mq = np.cross(Cu - q, F)
        Xc = np.cross(d_up, -n)
        s = abs(Mq @ Xc) / Zx_arm + abs(Mq @ n) / Zz_arm + abs(F @ d_up) / A_arm
        r["crank_up_vm"] = vm(s, abs(Mq @ d_up) / Wt_arm)
        # R021: single top-crank 688 (n axis)
        pc = O + a * d_up + (P.BRG_FLOOR_T + P.BRG_W / 2) * n
        Mc = np.cross(Cu - pc, F)
        Fp = F - (F @ n) * n
        Mp = Mc - (Mc @ n) * n
        r["brg_top"] = np.linalg.norm(Fp) + 2 * np.linalg.norm(Mp) / P.BRG_PITCH_D
        # top servo shaft bending at the horn face
        h = O + (P.CR_BOSS_T - P.HORN_RECESS_H) * n
        Mh = np.cross(Cu - h, F)
        r["shaft_up"] = np.linalg.norm(Mh - (Mh @ n) * n) / 1000
        # swivel hub (top junction) and slab (junction with the hub, Z = SW_HUB_ZMIN)
        Mh = np.cross(-(P.SW_DROP - P.BRG_FLANGE_T) * n, F)
        r["swivel_hub"] = np.linalg.norm(Mh) / Z_hub
        Av = Lg["A"]
        Ys = np.cross(n, Av)
        ps = Cu + (-P.UJ_BACK - P.SW_SLAB_T / 2) * Av + P.SW_HUB_ZMIN * n
        Ms = np.cross(Cu - ps, F)
        r["swivel_slab"] = vm(abs(Ms @ Ys) / Zy_slab + abs(Ms @ Av) / Zx_slab, abs(Ms @ n) / Wt_slab)
        # single 688: A (swivel) and B (rod top) - radial + moment from the offset of Cu (edge-load estimate)
        for key, ax, off in (("brg_A", Av, P.UJ_BACK + P.BRG_FLOOR_T + P.BRG_W / 2),
                             ("brg_B", t, P.YK_T / 2 - P.BRG_FLOOR_T - P.BRG_W / 2)):
            Fr = np.linalg.norm(F - (F @ ax) * ax)
            r[key] = Fr + 2 * Fr * off / P.BRG_PITCH_D
        out.append(r)
    return out


def sample_poses(n=600, seed=3):
    rng = np.random.default_rng(seed)
    lims = [K.axis_range(k) for k in range(6)]
    poses = [(0,) * 6]
    for k in range(6):
        for v in lims[k]:
            p = [0.0] * 6
            p[k] = v
            poses.append(tuple(p))
    while len(poses) < n:
        p = tuple(rng.uniform(lo, hi) for lo, hi in lims)
        if K.check(p)[0]:
            poses.append(p)
    return poses


def cases_for(m):
    dyn = [np.array([P.DYN_LAT * G * m * math.cos(a), P.DYN_LAT * G * m * math.sin(a), -P.DYN_VERT * m * G])
           for a in np.radians(np.arange(0, 360, 30))]
    return {"static": [np.array([0, 0, -m * G])], "peak": dyn + [np.array([0, 0, -P.DYN_VERT * m * G])]}


def analyse(payload, poses):
    """rows (status, name, value, allow, unit, SF, case, note), body data, worst-pose table"""
    m, zc, m_pl, m_leg, src, m_deck = body(payload)
    worst, where = {"static": {}, "peak": {}}, {"static": {}, "peak": {}}
    for c, loads in cases_for(m).items():
        for p in poses:
            for Lf in loads:
                for li, r in enumerate(evaluate(p, Lf, zc)):
                    for k, v in r.items():
                        if v > worst[c].get(k, -1):
                            worst[c][k], where[c][k] = v, (tuple(round(x, 1) for x in p), li)
    w, ws = worst["peak"], worst["static"]
    rows = []

    def row(name, val, allow, unit, case="peak", note="", assumed=False):
        sf = allow / val if val > 0 else float("inf")
        ok = "OK " if val <= allow else ("CHK" if assumed else "NG ")   # CHK = over an ASSUMED allowable -> bench test
        rows.append((ok, name, val, allow, unit, sf, case, note))

    tc, tp = P.SRV_STALL_NM * P.SRV_CONT_FRAC, P.SRV_STALL_NM * P.SRV_PEAK_FRAC
    row("base servo torque (hold)", ws["tau_base"], tc, "N.m", "static", f"{ws['tau_base'] / P.SRV_STALL_NM * 100:.0f}% stall")
    row("top servo torque (hold)", ws["tau_top"], tc, "N.m", "static", f"{ws['tau_top'] / P.SRV_STALL_NM * 100:.0f}% stall")
    row("base servo torque (peak)", w["tau_base"], tp, "N.m", "peak", f"{w['tau_base'] / P.SRV_STALL_NM * 100:.0f}% stall")
    row("top servo torque (peak)", w["tau_top"], tp, "N.m", "peak", f"{w['tau_top'] / P.SRV_STALL_NM * 100:.0f}% stall")
    sa = P.PLA_UTS / P.SF_PLA
    row("rod body @elbow lug", w["rod_vm"], sa, "MPa", "peak", f"g max {w['rod_g']:.1f} N")
    if "rod_slot_vm" in w:
        row("rod body @slot start", w["rod_slot_vm"], sa, "MPa", "peak", f"slot {P.ROD_SLOT_W:.0f} wide")
    Iin = BODY_T * P.ROD_W_TOP ** 3 / 12
    Iout = (P.ROD_W_TOP - getattr(P, "ROD_SLOT_W", 0.0)) * BODY_T ** 3 / 12
    pcr = min(math.pi ** 2 * P.PLA_E * Iin / P.ROD_L ** 2, math.pi ** 2 * P.PLA_E * Iout / (0.7 * P.ROD_L) ** 2)
    row("rod buckling (compression)", w["rod_comp"], pcr / P.SF_PLA, "N", "peak", f"Pcr {pcr:.0f} N (narrowest section)")
    row("base crank arm @hub", w["crank_lo_vm"], sa, "MPa")
    row("top crank arm @hub", w["crank_up_vm"], sa, "MPa")
    row("swivel hub (bending)", w["swivel_hub"], sa, "MPa")
    row("swivel slab @hub", w["swivel_slab"], sa, "MPa")
    if hasattr(P, "DECK_T"):
        # deck = circular plate simply supported on the post circle, payload as a 20 mm radius patch at the centre
        Wd = P.DYN_VERT * G * payload
        t_eq, note = P.DECK_T, ""
        if hasattr(P, "DECK_SKIN"):
            # R013 skin + grid ribs: one grid pitch as a T-section (skin flange + one rib), stress at the rib tip ->
            # equivalent solid thickness t_eq = sqrt(6 Z / b) (ribs in the other direction ignored: conservative)
            b, s_, wr, h = P.DECK_GRID, P.DECK_SKIN, P.RIB_W, P.DECK_T - P.DECK_SKIN
            A1, A2 = b * s_, wr * h
            yc = (A1 * (h + s_ / 2) + A2 * h / 2) / (A1 + A2)            # from the rib tip
            I = b * s_ ** 3 / 12 + A1 * (h + s_ / 2 - yc) ** 2 + wr * h ** 3 / 12 + A2 * (h / 2 - yc) ** 2
            t_eq = math.sqrt(6 * (I / max(yc, P.DECK_T - yc)) / b)
            note = f"ribbed: skin {s_} + ribs {wr}x{h} @ {b} -> t_eq {t_eq:.1f} mm"
        sd = 3 * Wd / (2 * math.pi * t_eq ** 2) * ((1 + 0.35) * math.log(P.DECK_POST_R / 20.0) + 1)
        row("deck plate (payload at centre)", sd, sa, "MPa", "peak", note)
    ba = P.BRG_C0 / P.SF_BRG
    row("688 elbow (single, edge-load est.)", w["brg_elbow"], ba, "N", "peak", f"elbow moment {w['elbow_M']:.2f} N.m")
    row("688 top crank (single, edge-load est.)", w["brg_top"], ba, "N", "peak")
    row("printed rod pin root", w["pin_root"], sa, "MPa", "peak", f"dia {P.PIN_D}")
    row("688 single A (edge-load est.)", w["brg_A"], ba, "N")
    row("688 single B (edge-load est.)", w["brg_B"], ba, "N")
    # base tip-over: lateral peak on the moving mass at its highest CoM, CoM shifted by the workspace
    _, _, _, _, gm = masses()
    m_stat = gm("base_plate") + 3 * (gm("servo_mount") + 0.055 + gm("crank") + gm("dummy_horn") + gm("dummy_brg_crank")
                                     + 0.5 * gm("rod"))
    R, worst_tip = P.BASE_D / 2, (0.0, 1.0, 1.0)
    for p in poses:                                     # per pose: real CoM of the moving body
        c = (K.platform_T(p) @ np.array([0, 0, K.H0 + zc, 1]))[:3]
        M_over = P.DYN_LAT * m * G * (c[2] + P.BASE_T) / 1000
        M_rest = G * (m_stat * R + m * (R - math.hypot(c[0], c[1]))) / 1000
        if M_over / M_rest > worst_tip[0]:
            worst_tip = (M_over / M_rest, M_over, M_rest)
    row("base tip-over if NOT screwed down", worst_tip[1], worst_tip[2] / 1.5, "N.m", "peak",
        f"restoring {worst_tip[2]:.2f}, SF 1.5 -> over: screw the base to the table (3 rim holes)", True)
    row("base servo shaft bending", ws["shaft_lo"], P.SRV_SHAFT_M_NM, "N.m", "static", "allow ASSUMED", True)
    row("top servo shaft bending", ws["shaft_up"], P.SRV_SHAFT_M_NM, "N.m", "static", "allow ASSUMED", True)
    row("base servo shaft bending", w["shaft_lo"], P.SRV_SHAFT_M_NM, "N.m", "peak", "allow ASSUMED", True)
    row("top servo shaft bending", w["shaft_up"], P.SRV_SHAFT_M_NM, "N.m", "peak", "allow ASSUMED", True)
    return rows, (m, zc, m_pl, m_leg, src, m_deck), where


def capacity(poses, strict):
    """largest payload (kg, 10 g steps) with no NG (strict: also no CHK)."""
    ok = lambda pl: all(r[0].startswith("OK") or (not strict and r[0].startswith("CHK")) for r in analyse(pl, poses)[0])
    lo, hi = 0.0, 3.0
    if not ok(lo):
        return 0.0
    while hi - lo > 0.01:
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if ok(mid) else (lo, mid)
    return lo


def main():
    poses = sample_poses()
    rows, (m, zc, m_pl, m_leg, src, m_deck), where = analyse(P.PAYLOAD_KG, poses)
    lines = [f"Rev {P.REV}  torque & strength report (3-RRSR)", "=" * 72,
             f"moving mass {m:.3f} kg = platform {m_pl * 1000:.0f} g + deck {m_deck * 1000:.0f} g (budget {getattr(P, 'DECK_MASS_KG', 0) * 1000:.0f}) "
             f"+ 3 x upper leg chain {m_leg * 1000:.0f} g + payload {P.PAYLOAD_KG} kg  |  CoM {zc:.0f} mm above S plane",
             f"[masses: {os.path.relpath(src, ROOT)}]  poses: {len(poses)} (single-axis limits + random reachable)",
             f"load cases: static = 1 g ; peak = {P.DYN_VERT} g vertical + {P.DYN_LAT} g lateral (12 dirs) and {P.DYN_VERT} g alone",
             f"payload CoM {P.PAYLOAD_H:.0f} mm above the deck top", ""]
    lines.append(f"{'':3s}{'item':32s}{'max':>9s}{'allow':>9s} {'unit':5s}{'SF':>6s}  case    note")
    for ok, name, val, allow, unit, sf, case, note in rows:
        lines.append(f"{ok}{name:32s}{val:9.2f}{allow:9.2f} {unit:5s}{sf:6.2f}  {case:7s} {note}")
    ng = [r for r in rows if r[0].startswith("NG")]
    chk = [r for r in rows if r[0].startswith("CHK")]
    lines.append("")
    lines.append(f"RESULT @ payload {P.PAYLOAD_KG} kg: {'ALL OK' if not ng else f'{len(ng)} item(s) NG'}"
                 + (f"  /  {len(chk)} item(s) over an ASSUMED allowable -> verify by bench test (DESIGN.md T-1)" if chk else ""))
    sub = poses[:13] + poses[13::5]
    grid = [round(0.1 * k, 1) for k in range(0, 31)]
    res = {pl: analyse(pl, sub)[0] for pl in grid}
    lines.append(f"PAYLOAD LIMIT PER ITEM (deck {m_deck * 1000:.0f} g included, {len(sub)} poses, 0.1 kg steps, max 3 kg):")
    lim = {}
    for j, r in enumerate(rows):
        okp = [pl for pl in grid if res[pl][j][0].startswith("OK")]
        lim[j] = max(okp) if okp and min(okp) == 0.0 else (0.0 if not okp else max(okp))
        tag = ">= 3.0" if lim[j] >= 3.0 else (" < 0.1" if not okp else f"{lim[j]:6.1f}")
        lines.append(f"  {r[1]:32s} {r[6]:7s} {tag} kg" + ("   (ASSUMED allowable)" if "ASSUMED" in r[7] else ("   (only if the base is NOT screwed down)" if "tip-over" in r[1] else "")))
    for k in ("tau_base", "tau_top", "rod_vm", "brg_elbow", "shaft_lo", "shaft_up"):
        lines.append(f"  worst {k:10s} at pose {where['peak'][k][0]} leg {where['peak'][k][1]}")
    rep = "\n".join(lines)
    print(rep)
    out = os.path.join(ROOT, "build", P.REV)
    os.makedirs(out, exist_ok=True)
    open(os.path.join(out, "strength_report.txt"), "w", encoding="utf-8").write(rep + "\n")
    return 0 if not ng else 1


if __name__ == "__main__":
    sys.exit(main())