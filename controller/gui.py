"""Slider GUI for the Stewart platform.
  python controller/gui.py                      # simulation (prints pulses)
  python controller/gui.py --serial COM5        # Arduino firmware
  python controller/gui.py --pca9685            # Raspberry Pi + PCA9685
Poses outside the limits are rejected (status line turns red) and nothing is sent.
"""
import argparse, math, os, sys, threading, time
import tkinter as tk
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from stewart import Stewart, PoseError
import backends

AXES = [("tx", -32, 32, "mm"), ("ty", -37, 37, "mm"), ("tz", -26, 39, "mm"),     # R008 3-RRSR workspace
        ("roll", -13, 21, "deg"), ("pitch", -15, 15, "deg"), ("yaw", -20, 20, "deg")]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--serial")
    ap.add_argument("--pca9685", action="store_true")
    a = ap.parse_args()
    be = backends.make("serial", port=a.serial) if a.serial else (
        backends.make("pca9685") if a.pca9685 else backends.make("sim", verbose=False))
    st = Stewart(be)

    root = tk.Tk()
    root.title("Stewart platform")
    vars_ = []
    for k, (n, lo, hi, unit) in enumerate(AXES):
        tk.Label(root, text=f"{n} [{unit}]").grid(row=k, column=0, sticky="e")
        v = tk.DoubleVar(value=0.0)
        tk.Scale(root, variable=v, from_=lo, to=hi, resolution=0.5, orient="horizontal", length=360,
                 command=lambda _=None: apply()).grid(row=k, column=1)
        vars_.append(v)
    status = tk.Label(root, text="", anchor="w", width=70)
    status.grid(row=7, column=0, columnspan=3, sticky="w")

    def apply(pose=None):
        pose = pose or tuple(v.get() for v in vars_)
        try:
            st.move_to(pose)
            us = st.pulses(st.angles)
            status.config(fg="black", text="servo " + " ".join(f"{x:+5.1f}" for x in st.angles) + "  |  us " + " ".join(map(str, us)))
        except PoseError as e:
            status.config(fg="red", text=str(e))

    def home():
        for v in vars_:
            v.set(0.0)
        apply()

    def demo():
        def run():
            t0 = time.time()
            while time.time() - t0 < 10:
                t = time.time() - t0
                pose = (15 * math.cos(t * 2), 15 * math.sin(t * 2), 5 * math.sin(t * 4), 6 * math.sin(t * 2), 6 * math.cos(t * 2), 0)
                root.after(0, apply, pose)
                time.sleep(0.02)
            root.after(0, home)
        threading.Thread(target=run, daemon=True).start()

    tk.Button(root, text="Home", command=home).grid(row=6, column=0)
    tk.Button(root, text="Demo (10 s circle + wobble)", command=demo).grid(row=6, column=1)
    home()
    root.mainloop()


if __name__ == "__main__":
    main()
