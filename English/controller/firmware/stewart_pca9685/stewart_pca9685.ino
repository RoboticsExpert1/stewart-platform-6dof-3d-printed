// Stewart platform firmware: Arduino (Uno/Nano) + PCA9685 16-ch PWM board  (R013)
// PC -> Arduino over USB serial 115200:
//   "T t0 t1 t2 t3 t4 t5\n"  PCA9685 ticks (50 Hz, 0..4095) in servo order base_0..2, top_0..2   (R013, used by app.py)
//   "P u0 u1 u2 u3 u4 u5\n"  pulse widths in microseconds (legacy)
//   "H\n"                    all servos to their calibrated 90 deg (= home crank position)
//   "X\n"                    all outputs OFF
// Arduino replies "OK" / "ERR" per line.
//
// R013 zero points: the 6 MG996R calibrated on board ports 11..16 (= CH10..CH15, G-J1..G-J6) in
// Dual_6-DOF_Robot_arm/servo_calibration_dual. Same oscillator / frequency settings as that calibration.
// Wiring: Arduino A4(SDA) -> PCA9685 SDA, A5(SCL) -> SCL, 5V -> VCC (logic), GND -> GND
//         PCA9685 V+ / GND <- separate 5-6 V supply, >= 10 A peak for six MG996R. Common GND.
//         Servo i (base_0, base_1, base_2, top_0, top_1, top_2) -> PCA9685 CH[i] (must match controller/calibration.json).
// Library: Adafruit PWM Servo Driver Library (Library Manager).
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
const uint8_t  CH[6]     = {10, 11, 12, 13, 14, 15};
const uint16_t P90[6]    = {296, 297, 308, 297, 301, 283};   // calibrated 90 deg ticks (home)
const uint16_t T_MIN = 80, T_MAX = 520;                       // tick safety clamp (~0..180 deg of these servos)
const int US_MIN = 600, US_MAX = 2400;
char buf[64];
uint8_t n = 0;

void home() {
  for (uint8_t i = 0; i < 6; i++) pwm.setPWM(CH[i], 0, P90[i]);
}

void setup() {
  Serial.begin(115200);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);   // same as the calibration firmware
  pwm.setPWMFreq(50);
  delay(10);
  home();
  Serial.println("stewart_pca9685 R013 ready");
}

bool parse6(char *p, long *v) {
  for (uint8_t i = 0; i < 6; i++) {
    char *end;
    v[i] = strtol(p, &end, 10);
    if (end == p) return false;
    p = end;
  }
  return true;
}

void handle(char *s) {
  long v[6];
  if (s[0] == 'H') { home(); Serial.println("OK"); return; }
  if (s[0] == 'X') { for (uint8_t i = 0; i < 6; i++) pwm.setPWM(CH[i], 0, 0); Serial.println("OK"); return; }
  if ((s[0] != 'T' && s[0] != 'P') || !parse6(s + 1, v)) { Serial.println("ERR"); return; }   // keep position
  for (uint8_t i = 0; i < 6; i++) {
    if (s[0] == 'T') pwm.setPWM(CH[i], 0, constrain(v[i], T_MIN, T_MAX));
    else pwm.writeMicroseconds(CH[i], constrain(v[i], US_MIN, US_MAX));
  }
  Serial.println("OK");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { buf[n] = 0; handle(buf); n = 0; }
    else if (n < sizeof(buf) - 1) buf[n++] = c;
    else n = 0;
  }
}
