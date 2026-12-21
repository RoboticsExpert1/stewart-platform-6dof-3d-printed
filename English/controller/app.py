"""Stewart platform controller (PySide6 + pyqtgraph OpenGL).   R011: 3-RRSR, 6 x MG996R, Arduino + PCA9685

    python controller/app.py                  # starts in TEST MODE (GUI only)
    python controller/app.py --port COM5      # pre-selects the Arduino port

Left : the URDF (urdf/<REV>/stewart.urdf, from src/export_urdf.py) in 3D, driven by the same kinematics as the
       hardware (Stewart.joint_states -> URDF forward kinematics). Servos over 90 % of the torque limit turn red.
Right: connection + TEST MODE, torque limit, tabs [manual sliders | sequence], servo table (angle, pulse, torque).

TEST MODE checked   -> everything runs in the GUI only, nothing is sent.
TEST MODE unchecked -> connects (if needed) and sends every commanded pose to the Arduino (P u0..u5).

Safety (every 20 ms step, before drawing or sending):
  1. the commanded pose moves toward the target at the set speed (no jumps),
  2. IK + joint limits (servo +/-70 deg, S-joint A 40 deg, gimbal),
  3. torque: the 6 servo torques (controller/torque.py, payload + 200 g deck, x load factor) must all stay under
     the limit (% of MG996R stall). A step that breaks 2 or 3 is halved up to 6 times, then the platform holds
     the last valid pose and the status turns red.
Sequences are checked completely (waypoints + 20 samples per segment) before they start.
Needs: pip install PySide6 pyqtgraph PyOpenGL numpy pyserial
"""
import argparse, json, math, os, subprocess, sys, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from stewart import Stewart, PoseError, K, P          # noqa: E402
from urdf_model import UrdfModel, load_stl            # noqa: E402
from torque import TorqueModel                        # noqa: E402
import backends                                       # noqa: E402

from PySide6 import QtCore, QtGui, QtWidgets          # noqa: E402
import pyqtgraph as pg                                # noqa: E402
import pyqtgraph.opengl as gl                         # noqa: E402

ROOT = os.path.join(HERE, "..")
URDF = os.path.join(ROOT, "urdf", P.REV, "stewart.urdf")
SEQ_DIR = os.path.join(HERE, "sequences")
AXES = [("tx", "X", "mm"), ("ty", "Y", "mm"), ("tz", "Z", "mm"), ("roll", "Roll", "°"), ("pitch", "Pitch", "°"),
        ("yaw", "Yaw", "°")]
SERVO_NAMES = ["Base 0", "Base 1", "Base 2", "Top 0", "Top 1", "Top 2"]
SERVO_LINKS = [f"servo_lo_body_{i}" for i in range(3)] + [f"servo_up_body_{i}" for i in range(3)]
RATE_HZ = 50
V_LIN, V_ANG = 60.0, 60.0          # mm/s, deg/s at 100 % speed
SLIDER_RES = 10
RED, GREEN, GREY = "#c00", "#070", "#666"


def ensure_urdf():
    if not os.path.exists(URDF):
        print("URDF not found -> running src/export_urdf.py")
        subprocess.check_call([sys.executable, os.path.join(ROOT, "src", "export_urdf.py")])


def _register_headlight_shader():
    """'shaded' lights from a fixed diagonal and leaves top faces dark -> headlight (light along the view) + key."""
    from pyqtgraph.opengl import shaders as S
    if "headlight" in getattr(S.ShaderProgram, "names", {}):
        return
    vs = S.getShaderProgram("shaded").shaders[0]
    S.ShaderProgram("headlight", [vs, S.FragmentShader("""
        #ifdef GL_ES
        precision mediump float;
        #endif
        varying vec4 v_color;
        varying vec3 v_normal;
        void main() {
            float head = abs(v_normal.z);
            float key = max(dot(v_normal, normalize(vec3(0.4, 0.6, 1.0))), 0.0);
            vec3 rgb = v_color.rgb * (0.30 + 0.45 * head + 0.35 * key);
            gl_FragColor = vec4(min(rgb, vec3(1.0)), v_color.a);
        }
    """)])


def smoothstep(x):
    x = min(max(x, 0.0), 1.0)
    return x * x * (3 - 2 * x)


class Viewer(gl.GLViewWidget):
    """3D view of the URDF; set_joint_states() moves every link mesh."""

    def __init__(self, model):
        super().__init__()
        _register_headlight_shader()
        self.model = model
        self.setBackgroundColor((235, 238, 242))
        self.setCameraPosition(distance=720, elevation=22, azimuth=-55)
        self.opts["center"] = QtGui.QVector3D(0, 0, 120)
        g = gl.GLGridItem()
        g.setSize(400, 400)
        g.setSpacing(20, 20)
        g.setColor((150, 150, 160, 120))
        g.translate(0, 0, -P.BASE_T - 0.5)          # table surface (under the base plate)
        self.addItem(g)
        cache, self.parts, self.by_link = {}, [], {}
        for link, fn, T_vis, rgba in model.visuals:
            if fn not in cache:
                cache[fn] = gl.MeshData(vertexes=load_stl(fn))
            rgba = tuple(0.15 + 0.85 * c for c in rgba[:3]) + (1.0,)
            it = gl.GLMeshItem(meshdata=cache[fn], color=rgba, shader="headlight", smooth=False, drawEdges=False,
                               glOptions="opaque")
            self.addItem(it)
            self.parts.append((link, T_vis, it))
            self.by_link.setdefault(link, []).append((it, rgba))

    def set_joint_states(self, js):
        T = self.model.fk(js)
        for link, T_vis, it in self.parts:
            M = T[link] @ T_vis
            it.setTransform(QtGui.QMatrix4x4(*M.flatten().tolist()))

    def highlight(self, link, on):
        for it, rgba in self.by_link.get(link, []):
            it.setColor((0.95, 0.15, 0.1, 1.0) if on else rgba)


class App(QtWidgets.QWidget):
    def __init__(self, port=None):
        super().__init__()
        self.setWindowTitle(f"Stewart platform controller — {P.REV} (3-RRSR)")
        self.st = Stewart(None)
        self.tm = TorqueModel()
        self.cur = np.zeros(6)          # commanded (valid) pose
        self.target = np.zeros(6)
        self.demo_t0 = None
        self.seq = None                 # running sequence state
        self.backend = None
        self.last_send = None
        self.hot = [False] * 6

        ensure_urdf()
        self.view = Viewer(UrdfModel(URDF))
        panel = self._panel()
        scroll = QtWidgets.QScrollArea()
        scroll.setWidget(panel)
        scroll.setWidgetResizable(True)
        scroll.setMinimumWidth(500)
        split = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        split.addWidget(self.view)
        split.addWidget(scroll)
        split.setStretchFactor(0, 3)
        split.setSizes([880, 520])
        lay = QtWidgets.QHBoxLayout(self)
        lay.setContentsMargins(4, 4, 4, 4)
        lay.addWidget(split)
        self.resize(1420, 900)
        if port:
            self.port_box.setCurrentText(port)

        self._update_limit_label()
        self._apply(np.zeros(6))
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(int(1000 / RATE_HZ))

    # ================================================================== UI
    def _panel(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)

        # ---- connection + test mode
        gb = QtWidgets.QGroupBox("Connection / Mode (Arduino + PCA9685)")
        h = QtWidgets.QGridLayout(gb)
        self.test_chk = QtWidgets.QCheckBox("Test mode — GUI only (untick to drive the real servos)")
        self.test_chk.setChecked(True)
        f = self.test_chk.font()
        f.setBold(True)
        self.test_chk.setFont(f)
        self.test_chk.toggled.connect(self._test_toggled)
        self.port_box = QtWidgets.QComboBox()
        self.port_box.setEditable(True)
        self._refresh_ports()
        rb = QtWidgets.QPushButton("↻")
        rb.setFixedWidth(30)
        rb.clicked.connect(self._refresh_ports)
        self.conn_btn = QtWidgets.QPushButton("Connect")
        self.conn_btn.clicked.connect(self._toggle_conn)
        self.mode_lbl = QtWidgets.QLabel()
        h.addWidget(self.test_chk, 0, 0, 1, 4)
        h.addWidget(QtWidgets.QLabel("Port"), 1, 0)
        h.addWidget(self.port_box, 1, 1)
        h.addWidget(rb, 1, 2)
        h.addWidget(self.conn_btn, 1, 3)
        h.addWidget(self.mode_lbl, 2, 0, 1, 4)
        v.addWidget(gb)
        self._mode_text()

        # ---- torque limit
        gb = QtWidgets.QGroupBox("Torque limit (computed live, poses over it are blocked)")
        g = QtWidgets.QGridLayout(gb)
        self.payload = QtWidgets.QDoubleSpinBox()
        self.payload.setRange(0.0, 3.0)
        self.payload.setSingleStep(0.1)
        self.payload.setValue(P.PAYLOAD_KG)
        self.payload.setSuffix(" kg")
        self.factor = QtWidgets.QDoubleSpinBox()
        self.factor.setRange(1.0, 3.0)
        self.factor.setSingleStep(0.1)
        self.factor.setValue(1.2)
        self.factor.setSuffix(" g")
        self.lim_pct = QtWidgets.QSpinBox()
        self.lim_pct.setRange(10, 90)
        self.lim_pct.setValue(int(round(P.SRV_CONT_FRAC * 100)))
        self.lim_pct.setSuffix(" % of stall")
        self.lim_lbl = QtWidgets.QLabel()
        for wdg in (self.payload, self.factor, self.lim_pct):
            wdg.valueChanged.connect(self._limits_changed)
        g.addWidget(QtWidgets.QLabel("Payload"), 0, 0)
        g.addWidget(self.payload, 0, 1)
        g.addWidget(QtWidgets.QLabel("Load factor"), 0, 2)
        g.addWidget(self.factor, 0, 3)
        g.addWidget(QtWidgets.QLabel("Limit"), 1, 0)
        g.addWidget(self.lim_pct, 1, 1)
        g.addWidget(self.lim_lbl, 1, 2, 1, 2)
        v.addWidget(gb)

        # ---- tabs
        tabs = QtWidgets.QTabWidget()
        tabs.addTab(self._manual_tab(), "Manual")
        tabs.addTab(self._seq_tab(), "Sequence")
        v.addWidget(tabs)

        # ---- speed (shared)
        h = QtWidgets.QHBoxLayout()
        self.speed = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.speed.setRange(5, 100)
        self.speed.setValue(50)
        self.speed_lbl = QtWidgets.QLabel()
        self.speed.valueChanged.connect(self._speed_text)
        self._speed_text()
        h.addWidget(QtWidgets.QLabel("Max speed"))
        h.addWidget(self.speed)
        h.addWidget(self.speed_lbl)
        v.addLayout(h)

        # ---- servo table
        gb = QtWidgets.QGroupBox("Servos (PCA9685 channel = calibration.json, zero = board 11–16 calibration)")
        t = QtWidgets.QVBoxLayout(gb)
        self.table = QtWidgets.QTableWidget(6, 6)
        self.table.setHorizontalHeaderLabels(["Channel", "Servo", "Angle (°)", "tick (servo°)", "Torque (N·m)", "Load (%)"])
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        self.table.verticalHeader().setDefaultSectionSize(24)
        self.table.setFixedHeight(6 * 24 + 30)
        for i in range(6):
            for c, txt in enumerate((f"CH{self.st.channels[i]}", SERVO_NAMES[i], "", "", "", "")):
                it = QtWidgets.QTableWidgetItem(txt)
                it.setTextAlignment(QtCore.Qt.AlignCenter)
                self.table.setItem(i, c, it)
        t.addWidget(self.table)
        self.joint_lbl = QtWidgets.QLabel()
        t.addWidget(self.joint_lbl)
        v.addWidget(gb)

        self.status = QtWidgets.QLabel()
        self.status.setWordWrap(True)
        self.status.setMinimumHeight(40)
        v.addWidget(self.status)
        info = QtWidgets.QLabel(f"{P.REV} · computed with the 200 g deck · base screwed to the desk\n"
                                "3D: left-drag rotate, wheel zoom, middle-drag pan · red servo = 90 % of the torque limit or more")
        info.setStyleSheet(f"color: {GREY}")
        v.addWidget(info)
        v.addStretch(1)
        return w

    def _manual_tab(self):
        w = QtWidgets.QWidget()
        g = QtWidgets.QGridLayout(w)
        self.sliders, self.spins = [], []
        for k, (key, name, unit) in enumerate(AXES):
            lo, hi = K.axis_range(k)
            s = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            s.setRange(int(math.floor(lo * SLIDER_RES)), int(math.ceil(hi * SLIDER_RES)))
            sp = QtWidgets.QDoubleSpinBox()
            sp.setRange(lo, hi)
            sp.setDecimals(1)
            sp.setSingleStep(0.5)
            sp.setSuffix(f" {unit}")
            sp.setFixedWidth(90)
            s.valueChanged.connect(lambda val, kk=k: self._slider(kk, val))
            sp.valueChanged.connect(lambda val, kk=k: self._spin(kk, val))
            g.addWidget(QtWidgets.QLabel(name), k, 0)
            g.addWidget(s, k, 1)
            g.addWidget(sp, k, 2)
            g.addWidget(QtWidgets.QLabel(f"{lo:+.0f}…{hi:+.0f}"), k, 3)
            self.sliders.append(s)
            self.spins.append(sp)
        h = QtWidgets.QHBoxLayout()
        for text, fn in (("Home", self._home), ("Demo", self._demo), ("Stop", self._stop)):
            b = QtWidgets.QPushButton(text)
            b.clicked.connect(fn)
            h.addWidget(b)
        g.addLayout(h, 6, 0, 1, 4)
        return w

    def _seq_tab(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        self.seq_table = QtWidgets.QTableWidget(0, 8)
        self.seq_table.setHorizontalHeaderLabels(["X", "Y", "Z", "Roll", "Pitch", "Yaw", "Move s", "Hold s"])
        self.seq_table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        self.seq_table.verticalHeader().setDefaultSectionSize(22)
        self.seq_table.setMinimumHeight(200)
        v.addWidget(self.seq_table)
        h = QtWidgets.QHBoxLayout()
        for text, fn in (("+ Current pose", self._seq_add), ("Delete", self._seq_del), ("▲", lambda: self._seq_move(-1)),
                         ("▼", lambda: self._seq_move(1)), ("Check", self._seq_check_btn)):
            b = QtWidgets.QPushButton(text)
            b.clicked.connect(fn)
            h.addWidget(b)
        v.addLayout(h)
        h = QtWidgets.QHBoxLayout()
        self.loop_chk = QtWidgets.QCheckBox("Loop")
        h.addWidget(self.loop_chk)
        for text, fn in (("▶ Play", self._seq_play), ("■ Stop", self._stop), ("Open", self._seq_load),
                         ("Save", self._seq_save)):
            b = QtWidgets.QPushButton(text)
            b.clicked.connect(fn)
            h.addWidget(b)
        v.addLayout(h)
        h = QtWidgets.QHBoxLayout()
        h.addWidget(QtWidgets.QLabel("Examples"))
        self.example_box = QtWidgets.QComboBox()
        self._refresh_examples()
        h.addWidget(self.example_box, 1)
        b = QtWidgets.QPushButton("Load")
        b.clicked.connect(lambda: self._seq_load(os.path.join(SEQ_DIR, self.example_box.currentText())))
        h.addWidget(b)
        v.addLayout(h)
        self.seq_lbl = QtWidgets.QLabel("Sequence: stopped")
        v.addWidget(self.seq_lbl)
        return w

    def _speed_text(self):
        f = self.speed.value() / 100
        self.speed_lbl.setText(f"{self.speed.value()} % ({V_LIN * f:.0f} mm/s, {V_ANG * f:.0f} °/s)")

    def _refresh_ports(self):
        cur = self.port_box.currentText()
        self.port_box.clear()
        try:
            from serial.tools import list_ports
            self.port_box.addItems([p.device for p in list_ports.comports()])
        except Exception:
            pass
        if cur:
            self.port_box.setCurrentText(cur)

    def _refresh_examples(self):
        os.makedirs(SEQ_DIR, exist_ok=True)
        self.example_box.clear()
        self.example_box.addItems(sorted(f for f in os.listdir(SEQ_DIR) if f.endswith(".json")))

    # ================================================================== limits / validity
    def _torque_limit(self):
        return P.SRV_STALL_NM * self.lim_pct.value() / 100

    def _update_limit_label(self):
        self.lim_lbl.setText(f"= {self._torque_limit():.2f} N·m / servo")

    def _limits_changed(self):
        self.tm.set(self.payload.value(), self.factor.value())
        self._update_limit_label()
        bad = self.check(self.cur)
        self._apply(self.cur, force=True)
        if bad:
            self._stop()
            self._error(f"The current pose is over the new limit → move it toward Home. {bad}")

    def check(self, pose):
        """None if the pose may be commanded, else the reason (str)."""
        try:
            Stewart.solve(tuple(pose))
        except PoseError as e:
            return f"Mechanism limit: {e}"
        tau = self.tm.torques(pose)
        lim = self._torque_limit()
        over = [(SERVO_NAMES[i], x) for i, x in enumerate(tau) if x > lim]
        if over:
            return "Torque limit: " + ", ".join(f"{n} {x:.2f} N·m" for n, x in over) + f" > {lim:.2f}"
        return None

    # ================================================================== target input
    def _slider(self, k, val):
        self._stop_motion()
        self.target[k] = val / SLIDER_RES
        self._sync_widget(self.spins[k], self.target[k])

    def _spin(self, k, x):
        self._stop_motion()
        self.target[k] = x
        self._sync_widget(self.sliders[k], int(round(x * SLIDER_RES)))

    @staticmethod
    def _sync_widget(wdg, val):
        wdg.blockSignals(True)
        wdg.setValue(val)
        wdg.blockSignals(False)

    def _set_target_widgets(self, pose):
        for k in range(6):
            self._sync_widget(self.sliders[k], int(round(pose[k] * SLIDER_RES)))
            self._sync_widget(self.spins[k], float(pose[k]))

    def _stop_motion(self):
        self.demo_t0 = None
        if self.seq is not None:
            self.seq = None
            self.seq_lbl.setText("Sequence: stopped")

    def _home(self):
        self._stop_motion()
        self.target[:] = 0
        self._set_target_widgets(self.target)

    def _stop(self):
        self._stop_motion()
        self.target[:] = self.cur
        self._set_target_widgets(self.target)

    def _demo(self):
        self._stop_motion()
        self.demo_t0 = time.time()

    # ================================================================== sequence
    def _seq_rows(self):
        rows = []
        for r in range(self.seq_table.rowCount()):
            vals = []
            for c in range(8):
                it = self.seq_table.item(r, c)
                try:
                    vals.append(float(it.text()) if it and it.text().strip() else (1.0 if c >= 6 else 0.0))
                except ValueError:
                    raise ValueError(f"Row {r + 1}: {self.seq_table.horizontalHeaderItem(c).text()} is not a number")
            rows.append(dict(pose=vals[:6], move_s=max(0.1, vals[6]), hold_s=max(0.0, vals[7])))
        return rows

    def _seq_set_rows(self, rows):
        self.seq_table.setRowCount(0)
        for wp in rows:
            r = self.seq_table.rowCount()
            self.seq_table.insertRow(r)
            for c, val in enumerate(list(wp["pose"]) + [wp.get("move_s", 1.0), wp.get("hold_s", 0.0)]):
                it = QtWidgets.QTableWidgetItem(f"{val:g}")
                it.setTextAlignment(QtCore.Qt.AlignCenter)
                self.seq_table.setItem(r, c, it)

    def _seq_add(self):
        rows = self._safe_rows()
        if rows is None:
            return
        r = self.seq_table.currentRow()
        wp = dict(pose=[round(float(x), 1) for x in self.cur], move_s=1.5, hold_s=0.5)
        at = r + 1 if r >= 0 else len(rows)
        rows.insert(at, wp)
        self._seq_set_rows(rows)
        self.seq_table.selectRow(at)

    def _seq_del(self):
        r = self.seq_table.currentRow()
        if r >= 0:
            self.seq_table.removeRow(r)

    def _seq_move(self, d):
        r = self.seq_table.currentRow()
        rows = self._safe_rows()
        if rows is None or r < 0 or not 0 <= r + d < len(rows):
            return
        rows[r], rows[r + d] = rows[r + d], rows[r]
        self._seq_set_rows(rows)
        self.seq_table.selectRow(r + d)

    def _safe_rows(self):
        try:
            return self._seq_rows()
        except ValueError as e:
            self._error(str(e))
            return None

    def _seq_validate(self, rows):
        """check every waypoint and 20 samples per segment (from the current pose). -> (bad row index, reason)"""
        prev = np.array(self.cur)
        for i, wp in enumerate(rows):
            goal = np.array(wp["pose"])
            for s in np.linspace(0, 1, 21)[1:]:
                why = self.check(prev + (goal - prev) * s)
                if why:
                    return i, why
            prev = goal
        if self.loop_chk.isChecked() and rows:            # last -> first when looping
            goal = np.array(rows[0]["pose"])
            for s in np.linspace(0, 1, 21)[1:]:
                why = self.check(prev + (goal - prev) * s)
                if why:
                    return 0, "Loop path from the last point back to the first: " + why
        return None, None

    def _mark_rows(self, bad):
        for r in range(self.seq_table.rowCount()):
            for c in range(8):
                it = self.seq_table.item(r, c)
                if it:
                    it.setBackground(QtGui.QColor("#f8c0c0") if r == bad else QtGui.QColor("white"))

    def _seq_check_btn(self):
        rows = self._safe_rows()
        if rows is None:
            return
        bad, why = self._seq_validate(rows)
        self._mark_rows(bad)
        if bad is None:
            tot = sum(w["move_s"] + w["hold_s"] for w in rows)
            self._ok(f"Sequence check OK: {len(rows)} points, about {tot:.1f} s (mechanism and torque limits passed)")
        else:
            self._error(f"Sequence point {bad + 1} (or the path to it) is not reachable: {why}")

    def _seq_play(self):
        rows = self._safe_rows()
        if not rows:
            return
        bad, why = self._seq_validate(rows)
        self._mark_rows(bad)
        if bad is not None:
            self._error(f"Not played — point {bad + 1} is not reachable: {why}")
            return
        self._stop_motion()
        self.seq = dict(rows=rows, i=0, phase="move", t0=time.time(), start=np.array(self.cur))
        self.seq_lbl.setText(f"Sequence: 1/{len(rows)} moving")
        self._ok(f"Sequence playing: {len(rows)} points (pre-check passed)")

    def _seq_step(self):
        s = self.seq
        wp = s["rows"][s["i"]]
        goal = np.array(wp["pose"])
        t = time.time() - s["t0"]
        if s["phase"] == "move":
            self.target[:] = s["start"] + (goal - s["start"]) * smoothstep(t / wp["move_s"])
            if t >= wp["move_s"] and np.abs(self.cur - goal).max() < 0.05:   # arrived (speed limit may lag)
                s.update(phase="hold", t0=time.time())
                self.seq_lbl.setText(f"Sequence: {s['i'] + 1}/{len(s['rows'])} holding {wp['hold_s']:g} s")
        elif t >= wp["hold_s"]:
            s["i"] += 1
            if s["i"] >= len(s["rows"]):
                if not self.loop_chk.isChecked():
                    self.seq = None
                    self.seq_lbl.setText("Sequence: done")
                    return
                s["i"] = 0
            s.update(phase="move", t0=time.time(), start=np.array(self.cur))
            self.seq_lbl.setText(f"Sequence: {s['i'] + 1}/{len(s['rows'])} moving")
        self._set_target_widgets(self.target)

    def _seq_save(self):
        rows = self._safe_rows()
        if not rows:
            return
        fn, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save sequence", SEQ_DIR, "JSON (*.json)")
        if fn:
            json.dump({"rev": P.REV, "waypoints": rows}, open(fn, "w", encoding="utf-8"), indent=1)
            self._refresh_examples()
            self._ok(f"Saved: {fn}")

    def _seq_load(self, fn=None):
        if not fn:
            fn, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Open sequence", SEQ_DIR, "JSON (*.json)")
        if not fn or not os.path.isfile(fn):
            return
        data = json.load(open(fn, encoding="utf-8"))
        self._seq_set_rows(data["waypoints"])
        self._mark_rows(None)
        self._ok(f"Loaded: {os.path.basename(fn)} ({len(data['waypoints'])} points) — press 'Check' or 'Play'")

    # ================================================================== motion loop
    def _tick(self):
        if self.demo_t0 is not None:
            t = time.time() - self.demo_t0
            ramp = min(1.0, t / 2.0)
            self.target[:] = ramp * np.array([15 * math.cos(t), 15 * math.sin(t), 6 * math.sin(2 * t),
                                              5 * math.sin(t), 5 * math.cos(t), 8 * math.sin(0.5 * t)])
            self._set_target_widgets(self.target)
        elif self.seq is not None:
            self._seq_step()
        d = self.target - self.cur
        if not np.any(np.abs(d) > 1e-6):
            return
        lim = np.array([V_LIN] * 3 + [V_ANG] * 3) * self.speed.value() / 100 / RATE_HZ
        step = np.clip(d, -lim, lim)
        why = None
        over_now = self.check(self.cur) is not None      # already over the torque limit (payload/limit changed)
        tau_now = max(self.tm.torques(self.cur))
        for _ in range(6):                      # shrink the step until the next pose is valid
            cand = self.cur + step
            why = self.check(cand)
            if why is None:
                self._apply(cand)
                return
            if over_now and why.startswith("Torque") and max(self.tm.torques(cand)) < tau_now:
                self._apply(cand)                # over the limit, but this step LOWERS the worst torque -> allowed
                self._error("Over the torque limit — only moves that lower the torque are allowed. " + why)
                return
            step = step / 2
        if self.seq is not None or self.demo_t0 is not None:
            self._stop_motion()
            why = "Automatic motion stopped — " + why
        self._error(f"Move blocked → keeping the last valid pose. {why}")

    def _apply(self, pose, force=False):
        ang = Stewart.solve(tuple(pose))
        self.cur = np.array(pose, float)
        us = self.st.pulses(ang)
        tau = self.tm.torques(pose)
        lim = self._torque_limit()
        self.view.set_joint_states(Stewart.joint_states(tuple(pose)))
        for i in range(6):
            pct = tau[i] / lim * 100
            tcol = QtGui.QColor(RED if pct > 90 else ("#b60" if pct > 70 else "#000"))
            acol = QtGui.QColor(RED if abs(ang[i]) > 0.9 * P.SERVO_LIMIT else "#000")
            sd = self.st.servo_deg(ang)
            for c, txt in ((2, f"{ang[i]:+.1f}"), (3, f"{us[i]} ({sd[i]:.0f}°)"), (4, f"{tau[i]:.3f}"), (5, f"{pct:.0f}")):
                it = self.table.item(i, c)
                it.setText(txt)
                it.setForeground(tcol if c >= 4 else acol)
            hot = pct > 90
            if hot != self.hot[i]:
                self.view.highlight(SERVO_LINKS[i], hot)
                self.hot[i] = hot
        ok, (ms, ba, gm) = K.check(tuple(pose))
        self.joint_lbl.setText(f"Max servo {ms:.0f}/{P.SERVO_LIMIT}°   S-joint A {ba:.0f}/{P.A_LIMIT}°   Gimbal {gm:.2f}   "
                               f"Max torque {max(tau):.2f}/{lim:.2f} N·m")
        self._ok("Pose " + ", ".join(f"{x:+.1f}" for x in pose))
        if self._live() and (force or us != self.last_send):
            try:
                self.backend.write(us)
                self.last_send = us
            except Exception as e:
                self._go_test_mode(f"Send error → switched to test mode: {e}")

    def _ok(self, msg):
        self.status.setStyleSheet(f"color: {GREEN}")
        self.status.setText(msg)

    def _error(self, msg):
        self.status.setStyleSheet(f"color: {RED}")
        self.status.setText(msg)

    # ================================================================== test mode / serial
    def _live(self):
        return self.backend is not None and not self.test_chk.isChecked()

    def _mode_text(self):
        if self.test_chk.isChecked():
            txt = "Test mode: GUI only (nothing is sent)" + (" · connected" if self.backend else " · not connected")
            col = GREY
        else:
            txt, col = f"Live: sending to {self.port_box.currentText()}", RED
        self.mode_lbl.setText(txt)
        self.mode_lbl.setStyleSheet(f"color: {col}; font-weight: bold")

    def _test_toggled(self, test):
        if not test:                                     # -> live
            if self.backend is None and not self._connect():
                self._go_test_mode("Connection failed → staying in test mode")
                return
            r = QtWidgets.QMessageBox.question(
                self, "Live mode", "The current GUI pose will be sent to the servos right away.\n"
                f"Pose: {', '.join(f'{x:+.1f}' for x in self.cur)}\n\nHave you checked the servo power and the area around the robot?")
            if r != QtWidgets.QMessageBox.Yes:
                self._go_test_mode("Cancelled → test mode")
                return
            self.last_send = None
            self._apply(self.cur, force=True)
        self._mode_text()

    def _go_test_mode(self, msg):
        self.test_chk.blockSignals(True)
        self.test_chk.setChecked(True)
        self.test_chk.blockSignals(False)
        self._mode_text()
        self._error(msg)

    def _toggle_conn(self):
        if self.backend is None:
            self._connect()
        else:
            self._disconnect()
        self._mode_text()

    def _connect(self):
        port = self.port_box.currentText().strip()
        if not port:
            self._error("Pick a port")
            return False
        self.mode_lbl.setText(f"Connecting to {port}… (Arduino resets, 2 s)")
        QtWidgets.QApplication.processEvents()
        try:
            self.backend = backends.make("serial", port=port)
        except Exception as e:
            self.backend = None
            self._error(f"Connection failed: {e}")
            return False
        self.conn_btn.setText("Disconnect")
        self._ok(f"{port} connected")
        self._mode_text()
        return True

    def _disconnect(self):
        try:
            if self.backend is not None:
                self.backend.ser.close()
        except Exception:
            pass
        self.backend = None
        self.conn_btn.setText("Connect")
        if not self.test_chk.isChecked():
            self._go_test_mode("Disconnected → test mode")

    def closeEvent(self, ev):
        self._disconnect()
        super().closeEvent(ev)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="Arduino serial port, e.g. COM5 (connect from the panel)")
    ap.add_argument("--snapshot", help="render the window to this PNG and exit (test)")
    a = ap.parse_args()
    app = QtWidgets.QApplication(sys.argv)
    pg.setConfigOptions(antialias=True)
    w = App(a.port)
    w.show()
    if a.snapshot:
        def snap():
            w._seq_load(os.path.join(SEQ_DIR, "axis_check.json"))
            w.target[:] = (10, -8, 10, 6, -4, 8)
            for _ in range(200):
                w._tick()
            QtWidgets.QApplication.processEvents()
            w.grab().save(a.snapshot)
            app.quit()
        QtCore.QTimer.singleShot(800, snap)
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
