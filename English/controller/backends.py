"""Output backends: write([t0..t5]) sends six PCA9685 tick values (50 Hz, 0..4095), servo order (R013)."""


class SimBackend:
    def __init__(self, verbose=True):
        self.verbose = verbose
        self.last = None

    def write(self, ticks):
        self.last = list(ticks)
        if self.verbose:
            print("PCA9685 ticks:", " ".join(f"{u:4d}" for u in ticks))


class SerialBackend:
    """Arduino + PCA9685 running controller/firmware/stewart_pca9685/stewart_pca9685.ino.
    Line protocol (R013): 'T t0 t1 t2 t3 t4 t5\\n' = ticks in servo order; the firmware CH[] table maps them to
    PCA9685 channels (default CH10..CH15 = board ports 11..16, same as calibration.json)."""

    def __init__(self, port, baud=115200):
        import serial  # pip install pyserial
        import time
        self.ser = serial.Serial(port, baud, timeout=0.1)
        time.sleep(2.0)          # Uno/Nano resets when the port opens

    def write(self, ticks):
        self.ser.reset_input_buffer()     # drop the firmware's "OK" replies so they never pile up
        self.ser.write(("T " + " ".join(str(int(u)) for u in ticks) + "\n").encode("ascii"))


class PCA9685Backend:
    """(alternative) PCA9685 driven directly from a Raspberry Pi over I2C. pip install adafruit-circuitpython-pca9685"""

    def __init__(self, channels=(10, 11, 12, 13, 14, 15), address=0x40):
        import board, busio
        from adafruit_pca9685 import PCA9685
        self.pca = PCA9685(busio.I2C(board.SCL, board.SDA), address=address)
        self.pca.frequency = 50
        self.ch = channels

    def write(self, ticks):
        for c, t in zip(self.ch, ticks):
            self.pca.channels[c].duty_cycle = int(t) << 4      # 12-bit tick -> 16-bit duty


def make(name, **kw):
    return {"sim": SimBackend, "serial": SerialBackend, "pca9685": PCA9685Backend}[name](**kw)
