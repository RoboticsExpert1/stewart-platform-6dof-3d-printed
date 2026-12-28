# 3D-Printed Stewart Platform (6-DOF, MG996R ×6)

[English](README.md) | [한국어](README.ko.md)

[![Watch the build video](https://img.youtube.com/vi/wZ4mBSUarbU/maxresdefault.jpg)](https://youtu.be/wZ4mBSUarbU)

[![The platform moving](docs/operation.gif)](https://youtu.be/wZ4mBSUarbU)

A desktop 6-DOF Stewart platform you can print on any 256 mm bed. Three legs, six MG996R hobby servos (one at the base and one at the top of every leg), 12 small bearings and M4 screws driven straight into the plastic: no nuts, no ball joints, and fewer supports.

| | |
|---|---|
| Video | https://youtu.be/wZ4mBSUarbU |

> **Subtitles in 21 languages.** Turn on CC in the video and pick your language: Korean, Dutch, German, Russian, Vietnamese, Bengali, Spanish, Arabic, English, Ukrainian, Italian, Indonesian, Japanese, Chinese (Traditional), Thai, Turkish, Portuguese, Polish, French, Filipino, Hindi.

## What's in this repo

| Path | Contents |
|---|---|
| [3D Model/stewart_platform_R023_assembly.step](3D%20Model/stewart_platform_R023_assembly.step) | Final assembly (design revision R023) in the home pose, real CAD solids, 64 parts |
| [3D Model/test_coupon_R023.stl](3D%20Model/test_coupon_R023.stl) | Fit test for the bearing pockets and pins, **print first** (not part of the assembly STEP) |
| [English/](English) | **Controller with an English UI** (everything below is inside it) |
| [한국어/](한국어) | The same controller with a Korean UI |
| [English/controller/](English/controller) | Python control app (PySide6 GUI, 3D view, sliders, sequences, torque estimate) |
| [English/controller/firmware/stewart_pca9685/](English/controller/firmware/stewart_pca9685) | Arduino sketch for the PCA9685 servo board |
| [English/controller/sequences/](English/controller/sequences) | Example motions (`axis_check`, `wave_circle`, `lift_twist_tilt`) |
| [English/urdf/R022/](English/urdf/R022) | URDF + meshes the controller loads |
| [English/src/](English/src) | Kinematics, strength check and URDF export used to design it |

> **Update (R023): bearing fit fixed.** As you saw in the video, the bearings were too tight and had to be filed to fit (R022 pocket Ø15.95, smaller than the 16.0 mm 688 bearing). This upload widens the bearing pocket to **Ø16.10** and removes the snap lip, so the bearings press in without filing. Only the parts with a bearing pocket changed: crank ×6, yoke ×3, swivel ×3 and test_coupon. Motion and controller are unchanged (the controller still uses `urdf/R022/`, same geometry).

## How it works

Each leg is crank → rod → yoke/swivel → top crank (3-RRSR). The six servo angles are solved from the desired top-plate pose (X, Y, Z, Roll, Pitch, Yaw) by inverse kinematics in `English/controller/stewart.py`. Kutzbach–Grübler: 17 links, 18 one-DOF joints → M = 6.

Workspace around the home pose:

| Axis | Range |
|---|---|
| X | ±32.5 mm |
| Y | ±37.5 mm |
| Z | −26.5 … +39 mm |
| Roll / Pitch | −13.5 … +21° / ±15.5° |
| Yaw | ±20.5° |

Design payload 0.5 kg (strength checked by calculation, not load-tested).

## Printed parts

Export each print body from the STEP. PLA, 0.4 mm nozzle, 0.2 mm layers, 4 walls, 5 top/bottom, 40 % gyroid (plates 20 %), **fewer supports** (only where needed), elephant-foot compensation 0.15 mm. About 590 g in total.

| Part | Qty | Orientation |
|---|---|---|
| test_coupon ([test_coupon_R023.stl](3D%20Model/test_coupon_R023.stl)) | 1 | as is — **print first** to check bearing / pin fit |
| base_plate | 1 | as is |
| servo_mount | 3 | floor down, 5 mm brim |
| platform | 1 | upside down |
| deck | 1 | upside down |
| crank | 6 | horn recess down |
| rod | 3 | flat, both pins up |
| yoke | 3 | bearing pocket up |
| swivel | 3 | bearing pocket up |
| pin | 6 | shoulder down, 3 mm brim |

## Purchased parts

| Item | Qty |
|---|---|
| MG996R servo + metal round horn (PCD 14, M3) | 6 |
| 688 bearing (8×16×5) | 12 |
| M3×4 / M3×10 | 24 / 6 |
| M4×8 / M4×10 / M4×12 / M4×16 | 21 / 18 / 3 / 6 |
| M4 washer Ø9 | 12 |
| Arduino Uno or Nano | 1 |
| PCA9685 16-channel PWM board | 1 |
| 5–6 V power supply, **≥ 10 A** | 1 |

## Wiring

- Arduino A4 → PCA9685 SDA, A5 → SCL, 5V → VCC (logic), GND common.
- Servo power: separate 5–6 V ≥ 10 A supply into the PCA9685 V+ terminal. **Never power the servos from the Arduino 5V.**
- Servos base_0, base_1, base_2, top_0, top_1, top_2 → PCA9685 channels 10–15.
- Route the three top-servo cables down through the platform centre hole with some slack.

## Firmware

Open `English/controller/firmware/stewart_pca9685/stewart_pca9685.ino` in the Arduino IDE, install **Adafruit PWM Servo Driver Library** from the Library Manager and upload.
Serial 115200: `T t0..t5` (PCA9685 ticks), `H` (home), `X` (all off).
`P90[]` holds the home tick of each of my servos — recalibrate it for yours.

## Controller

```
cd English
pip install -r requirements.txt
python controller/app.py            # or run_controller.bat
python controller/app.py --port COM5
python controller/test_consistency.py   # checks URDF vs CAD (or run_test.bat)
```

Use the `English/` folder for the English UI. The `한국어/` folder has the same code with a Korean UI; only the on-screen text differs.

1. Starts in **test mode**: nothing is sent, the 3D view shows the result.
2. Move the six sliders (X, Y, Z, Roll, Pitch, Yaw) or load a sequence from the Sequence tab and play it.
3. When it looks right, connect the Arduino port and untick test mode — the real robot follows.

## Assembly

1. Print `test_coupon`. It has three pockets (Ø16.05 / 16.10 / 16.15) and three pins (Ø8.00 / 8.05 / 8.15), marked with 1, 2 and 3 dots. The parts use the 2-dot size: the 688 should press into that pocket without filing, and the pin should fit the inner race without play.
2. Press one 688 into every crank, yoke and swivel **from the side opposite the pin**, until it sits against the wall.
3. Base: base_plate → servo_mount (M4×8 ×3), base servos M4×10 ×4.
4. Platform: top servos into their windows, M4×8 ×4.
5. Send `H` (home), fit horns, M3×10 centre screw, cranks with M3×4 ×4.
6. Elbow: rod pin into the base-crank bearing, washer + M4×10.
7. Swivel + yoke: loose pin, washer + M4×12.
8. Swivel → top crank: loose pin, washer + M4×16.
9. Close each leg at home height: rod top pin into the yoke bearing, washer + M4×10.
10. Deck: washer + M4×16 ×3. Screw the base to the desk through its 3 rim holes.

## Limits

- MG996R gear backlash stays in the system (a few tenths of a degree).
- Servo limit ±70°; keep moves inside the workspace above.
- Fits depend on your printer: print the test coupon first.

## License

[LSC Personal Use License v1.2](LICENSE.en.md) (Korean original: [LICENSE](LICENSE)). Free for personal, non-commercial use. You may freely publish videos, photos and posts of what you built if you link to the original YouTube video or channel and, if you changed anything, say what differs from the original (section 3-1). Commercial use, company or institutional use, and redistributing the files need prior written permission.

## Author

LEE SUCHEOL (이수철) · YouTube [Roboticist Lee Sucheol (@robotics_expert)](https://www.youtube.com/@robotics_expert) · GitHub [RoboticsExpert1](https://github.com/RoboticsExpert1)
