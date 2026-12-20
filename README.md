# HOOPS Final Project — Source Code

| 파일 | 용도 |
| --- | --- |
| `EV3Remote_final.cs` | Windows용 EV3 주행 제어 프로그램 (2026-12-15 v4) |
| `shot_sim_v2.py` | 궤적 계산과 정지 위치·Heading 오차 민감도 해석 (2026-12-19 v2) |
| `hoops_servo_bt/hoops_servo_bt.ino` | Arduino의 발사 및 각도 Servo 제어 (12-17 Preset 변경 포함) |
| `hoops_controller.py` | 노트북용 발사·각도 제어 프로그램 |

EV3 프로그램은 Windows Forms를 지원하는 .NET Framework용 C# 소스다.
Arduino 스케치는 Arduino IDE에서 `hoops_servo_bt.ino`를 연다.
조종 앱의 Python 의존성은 `pyserial`이다.
궤적 해석용 Python 의존성은 `numpy`, `matplotlib`, `openpyxl`, `Pillow`이다.
해석 결과 폴더를 인수로 넘길 경우 실행 전에 해당 폴더를 만든다.
