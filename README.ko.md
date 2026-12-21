# 3D 프린터로 만드는 스튜어트 플랫폼 (6자유도, MG996R ×6)

[English](README.md) | [한국어](README.ko.md)

[![제작 영상 보기](https://img.youtube.com/vi/wZ4mBSUarbU/maxresdefault.jpg)](https://youtu.be/wZ4mBSUarbU)

[![움직이는 모습](docs/operation.gif)](https://youtu.be/wZ4mBSUarbU)

256 mm 베드면 출력할 수 있는 책상 위 6자유도 스튜어트 플랫폼입니다. 다리 3개, 취미용 서보 MG996R 6개(다리마다 아래 1개, 위 1개), 작은 베어링 12개, 플라스틱에 바로 박는 M4 볼트로 만듭니다. 너트와 볼 조인트가 필요 없고, 서포트는 최소한으로만 쓰도록 설계했습니다.

| | |
|---|---|
| 영상 | https://youtu.be/wZ4mBSUarbU |

> **21개 언어 자막을 지원합니다.** 영상에서 자막(CC)을 켜고 언어를 고르세요: 한국어, 네덜란드어, 독일어, 러시아어, 베트남어, 벵골어, 스페인어, 아랍어, 영어, 우크라이나어, 이탈리아어, 인도네시아어, 일본어, 중국어(번체), 태국어, 튀르키예어, 포르투갈어, 폴란드어, 프랑스어, 필리핀어, 힌디어.

## 들어 있는 것

| 경로 | 내용 |
|---|---|
| `3D Model/stewart_platform_R022_assembly.step` | 최종 조립품(설계 R022), 홈 자세, 실제 CAD 솔리드 64개 부품 |
| `한국어/` | **한국어 화면 제어 프로그램** (아래 항목이 모두 이 안에 있음) |
| `English/` | 같은 제어 프로그램의 영어 화면판 |
| `한국어/controller/` | 파이썬 제어 프로그램 (PySide6 화면, 3D 보기, 슬라이더, 시퀀스, 토크 추정) |
| `한국어/controller/firmware/stewart_pca9685/` | PCA9685 서보 보드용 아두이노 스케치 |
| `한국어/controller/sequences/` | 예제 동작 (`axis_check`, `wave_circle`, `lift_twist_tilt`) |
| `한국어/urdf/R022/` | 제어 프로그램이 읽는 URDF와 메쉬 |
| `한국어/src/` | 설계에 쓴 기구학, 강도 계산, URDF 내보내기 |

## 움직이는 원리

다리 하나는 크랭크 → 로드 → 요크/스위블 → 위 크랭크(3-RRSR)입니다. 원하는 위 판 자세(X, Y, Z, Roll, Pitch, Yaw)를 넣으면 `한국어/controller/stewart.py`의 역기구학이 서보 6개의 각도를 계산합니다. Kutzbach–Grübler로 세면 링크 17개, 1자유도 관절 18개 → 자유도 6입니다.

홈 자세 기준 움직임 범위:

| 축 | 범위 |
|---|---|
| X | ±32.5 mm |
| Y | ±37.5 mm |
| Z | −26.5 … +39 mm |
| Roll / Pitch | −13.5 … +21° / ±15.5° |
| Yaw | ±20.5° |

설계 탑재 하중은 0.5 kg입니다(계산으로 강도 확인, 실제 하중 시험은 하지 않음).

## 출력 부품

STEP에서 부품 몸체를 하나씩 내보내 출력하세요. PLA, 0.4 노즐, 레이어 0.2 mm, 벽 4, 상하 5, 인필 40% 자이로이드(판 20%), **서포트 최소**(필요한 곳만), 코끼리발 보정 0.15 mm. 총 약 590 g입니다.

| 부품 | 수량 | 출력 방향 |
|---|---|---|
| test_coupon | 1 | 그대로 — **가장 먼저** 출력해서 베어링·핀 끼움 확인 |
| base_plate | 1 | 그대로 |
| servo_mount | 3 | 바닥 아래, 브림 5 mm |
| platform | 1 | 뒤집어서 |
| deck | 1 | 뒤집어서 |
| crank | 6 | 혼 자리 아래 |
| rod | 3 | 눕혀서, 핀 2개 위 |
| yoke | 3 | 베어링 포켓 위 |
| swivel | 3 | 베어링 포켓 위 |
| pin | 6 | 어깨 아래, 브림 3 mm |

## 구매품

| 품목 | 수량 |
|---|---|
| MG996R 서보 + 메탈 원형 혼 (PCD 14, M3) | 6 |
| 688 베어링 (8×16×5) | 12 |
| M3×4 / M3×10 | 24 / 6 |
| M4×8 / M4×10 / M4×12 / M4×16 | 21 / 18 / 3 / 6 |
| M4 와셔 Ø9 | 12 |
| 아두이노 Uno 또는 Nano | 1 |
| PCA9685 16채널 PWM 보드 | 1 |
| 5–6 V 전원, **10 A 이상** | 1 |

## 배선

- 아두이노 A4 → PCA9685 SDA, A5 → SCL, 5V → VCC(로직), GND 공통.
- 서보 전원은 5–6 V 10 A 이상 별도 전원을 PCA9685 V+ 단자에 연결합니다. **아두이노 5V로 서보를 돌리지 마세요.**
- 서보 base_0, base_1, base_2, top_0, top_1, top_2 → PCA9685 채널 10~15.
- 위 서보 3개 케이블은 플랫폼 가운데 구멍으로 여유 있게 내립니다.

## 펌웨어

아두이노 IDE에서 `한국어/controller/firmware/stewart_pca9685/stewart_pca9685.ino`를 열고, 라이브러리 매니저에서 **Adafruit PWM Servo Driver Library**를 설치한 뒤 업로드합니다.
시리얼 115200: `T t0..t5`(PCA9685 틱), `H`(홈), `X`(전체 끔).
`P90[]`은 제 서보의 홈 틱 값입니다. 본인 서보에 맞게 다시 맞추세요.

## 제어 프로그램

```
cd 한국어
pip install -r requirements.txt
python controller/app.py            # 또는 run_controller.bat
python controller/app.py --port COM5
python controller/test_consistency.py   # URDF와 CAD 일치 확인 (또는 run_test.bat)
```

영어 화면이 필요하면 `English/` 폴더를 쓰세요. 코드는 같고 화면 글자만 다릅니다.

1. **테스트 모드**로 시작합니다. 로봇에는 아무것도 보내지 않고 3D 화면에서만 움직입니다.
2. 슬라이더 6개(X, Y, Z, Roll, Pitch, Yaw)를 움직이거나, 시퀀스 탭에서 예제를 불러와 재생합니다.
3. 화면에서 확인했으면 아두이노 포트를 연결하고 테스트 모드를 해제합니다. 실제 로봇이 따라 움직입니다.

## 조립 순서 (요약)

1. `test_coupon` 출력. 688이 눌러서 '딱' 들어가고 안 빠지는지, 핀이 내륜에 흔들림 없이 끼워지는지 확인.
2. 크랭크·요크·스위블에 688을 **핀 반대면에서** 턱을 넘어 걸릴 때까지 눌러 끼움.
3. 베이스: base_plate → servo_mount (M4×8 ×3), 베이스 서보 M4×10 ×4.
4. 플랫폼: 위 서보를 창에 넣고 M4×8 ×4.
5. `H`(홈) 보내고 혼, 중심 나사 M3×10, 크랭크 M3×4 ×4.
6. 팔꿈치: 로드 핀을 아래 크랭크 베어링에, 와셔 + M4×10.
7. 스위블 + 요크: 별도 핀, 와셔 + M4×12.
8. 스위블 → 위 크랭크: 별도 핀, 와셔 + M4×16.
9. 홈 높이에서 다리 닫기: 로드 윗 핀을 요크 베어링에, 와셔 + M4×10.
10. 데크: 와셔 + M4×16 ×3. 베이스는 테두리 구멍 3개로 책상에 고정.

## 한계

- MG996R 기어 백래시(0.몇 도)는 남습니다.
- 서보 한계 ±70°. 위 움직임 범위 안에서 쓰세요.
- 끼움은 프린터마다 다릅니다. 시험편부터 출력하세요.

## 라이선스

[LICENSE](LICENSE)(한국어 원문, 우선)를 따릅니다. 영어 번역은 [LICENSE.en.md](LICENSE.en.md)입니다.

## 만든 사람

LEE SUCHEOL (이수철) · 유튜브 [@robotics_expert](https://www.youtube.com/@robotics_expert) · 깃허브 [RoboticsExpert1](https://github.com/RoboticsExpert1)
