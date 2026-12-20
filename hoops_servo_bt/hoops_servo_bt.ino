/*
 * Hoops 로봇 — 노트북 블루투스 명령으로 각도 서보 + 발사부 서보 제어 (BT04 / HC-06 호환)
 * 2026-12-09  (12-03 버전에 발사부 추가)
 * 2026-12-15  발사부 속도 명령(V) 추가. 이전 버전: 새 폴더\hoops_servo_bt_backup_1209
 *
 * 노트북에서 받는 명령 (줄 끝에 '\n')
 *   1 / 2 / 3 / 4  → 각도 서보를 X1~X4에 정해둔 각도로 이동
 *   A47            → 각도 서보를 47도로 이동 (0~180, 연습 때 각도 찾기용)
 *   F1 / F0        → 발사부 ON (설정한 속도로 회전) / OFF (정지)
 *   V80            → 발사부 속도를 80%로 (0~100. 켜져 있으면 바로 적용. 전원 켤 때는 100%)
 *   S1490          → 발사부 정지값을 1490us로 바꿈 (1300~1700, OFF인데 천천히 돌 때 정지값 찾기용)
 *
 * 아두이노가 보내는 응답 (줄 끝 "\r\n")
 *   READY / OK X1 35 / OK A 47 / OK LAUNCH ON / OK LAUNCH OFF / OK SPEED 80 / OK STOP 1490 /
 *   ERR range / ERR <명령>
 *
 * 핀 배치
 *   D6  : 발사부 서보 신호 (360° 연속회전 MG996R, 주황)
 *   D9  : 각도 서보 신호   (180° MG996R, 주황)
 *   D10 : BT04 TXD  (아두이노가 받는 쪽)
 *   D11 : BT04 RXD  (분압 저항 거쳐서 연결, 5V 직접 연결 금지)
 *   서보 전원(빨강)은 별도 배터리에서, 서보 GND(갈색)는 아두이노 GND와 공통으로
 */
 
#include <Servo.h>
#include <SoftwareSerial.h>
 
const int AIM_PIN = 9;
const int LAUNCH_PIN = 6;
SoftwareSerial bt(10, 11);   // (RX, TX) = (BT04 TXD, BT04 RXD)
 
// ---- 각도 서보 ----
// 포인트별 각도 [deg] {X1, X2, X3, X4} — 연습 때 찾은 값으로 바꾸고 USB로 다시 업로드
// 조종 프로그램 이름: X1 = 코너 3점, X2 = 코너 2점, X3 = 중앙 2점, X4 = 중앙 3점 (키보드 1~4)
// 실제 발사 각도 63°, 72°, 70°, 40° → 서보 각도 (보정: 실제 = 서보 + 30°)
// 2026-12-17 코너 3점 65° → 63°, 중앙 2점 42° → 70°, 중앙 3점 35° → 40°. 처음 기본값: {35, 45, 55, 65}
int ANGLE[4] = {33, 42, 40, 10};
const int STEP_DELAY_MS = 8;   // 1도당 이동 시간. 0이면 즉시 이동
 
// ---- 발사부 서보 (360° 연속회전) ----
// 속도 100%일 때 신호. 2400 = Servo 라이브러리가 낼 수 있는 최대값 (2026-12-17, 이전 2000)
// 100%보다 느리게: 프로그램 속도 슬라이더로. 예) 2400일 때 80% = 정지값 + 720us
const int LAUNCH_RUN_US = 2400;
// OFF일 때 신호. S 명령으로 바꿀 수 있지만 전원을 끄면 이 값으로 돌아간다.
// 연습 때 찾은 정지값을 여기 적고 다시 업로드
int launchStopUs = 1500;
const int STOP_US_MIN = 1300;
const int STOP_US_MAX = 1700;
// 발사부 속도 [%]. V 명령으로 바꿀 수 있고, 전원을 켜면 이 값으로 시작한다
int launchSpeedPct = 100;
 
const unsigned int MAX_CMD_LEN = 24;
 
Servo aimServo;
Servo launchServo;
 
int currentAngle;
int targetAngle;
int pendingPoint = 0;          // 이동 중인 목표: 1~4 = X1~X4, 0 = A 명령
bool movePending = false;      // 이동이 끝나면 OK 응답을 보내야 함
unsigned long lastStepMs = 0;
 
bool launchOn = false;
 
String btBuf = "";
String usbBuf = "";
bool btOverflow = false;
bool usbOverflow = false;
 
void reply(const String& msg) {
  bt.println(msg);
  Serial.println(msg);
}
 
// ---- 발사부 ----
// 속도 0% = 정지값, 100% = 정지값 + (LAUNCH_RUN_US - 1500). 정지값을 보정해도 0%에서 멈춘다
int launchRunUs() {
  return launchStopUs + (int)((long)(LAUNCH_RUN_US - 1500) * launchSpeedPct / 100);
}
 
void setLaunch(bool on) {
  launchOn = on;
  launchServo.writeMicroseconds(on ? launchRunUs() : launchStopUs);
}
 
// ---- 각도 서보: 이동 중에도 명령(특히 F0 비상 정지)을 바로 받도록 loop에서 1도씩 움직인다 ----
void startMove(int target, int point) {
  targetAngle = constrain(target, 0, 180);
  pendingPoint = point;
  movePending = true;
  if (STEP_DELAY_MS == 0) {
    currentAngle = targetAngle;
    aimServo.write(currentAngle);
  }
}
 
void updateMove() {
  if (!movePending) return;
  if (currentAngle != targetAngle) {
    unsigned long now = millis();
    if (now - lastStepMs < (unsigned long)STEP_DELAY_MS) return;
    lastStepMs = now;
    currentAngle += (targetAngle > currentAngle) ? 1 : -1;
    aimServo.write(currentAngle);
    if (currentAngle != targetAngle) return;
  }
  movePending = false;
  if (pendingPoint > 0) {
    reply("OK X" + String(pendingPoint) + " " + String(currentAngle));
  } else {
    reply("OK A " + String(currentAngle));
  }
}
 
// "47"처럼 숫자만 있으면 true. "A" 뒤가 비었거나 글자가 섞이면 false
bool parseNumber(const String& s, int& out) {
  if (s.length() == 0 || s.length() > 5) return false;
  for (unsigned int i = 0; i < s.length(); i++) {
    if (!isDigit(s[i])) return false;
  }
  out = s.toInt();
  return true;
}
 
void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
 
  // BT04 모듈이 스스로 보내는 상태 메시지 (+DISC:SUCCESS 등)는 명령이 아니다
  if (cmd[0] == '+') {
    if (cmd.startsWith("+DISC")) setLaunch(false);   // 블루투스 연결이 끊겼다고 알려오면 발사부 정지
    return;
  }
 
  int value;
  if (cmd.length() == 1 && cmd[0] >= '1' && cmd[0] <= '4') {
    int idx = cmd[0] - '1';
    startMove(ANGLE[idx], idx + 1);
  }
  else if (cmd[0] == 'A' || cmd[0] == 'a') {
    if (!parseNumber(cmd.substring(1), value)) { reply("ERR " + cmd); return; }
    if (value < 0 || value > 180) { reply("ERR range"); return; }
    startMove(value, 0);
  }
  else if (cmd == "F1" || cmd == "f1") {
    setLaunch(true);
    reply("OK LAUNCH ON");
  }
  else if (cmd == "F0" || cmd == "f0") {
    setLaunch(false);
    reply("OK LAUNCH OFF");
  }
  else if (cmd[0] == 'S' || cmd[0] == 's') {
    if (!parseNumber(cmd.substring(1), value)) { reply("ERR " + cmd); return; }
    if (value < STOP_US_MIN || value > STOP_US_MAX) { reply("ERR range"); return; }
    launchStopUs = value;
    if (!launchOn) launchServo.writeMicroseconds(launchStopUs);   // OFF 상태면 바로 적용
    reply("OK STOP " + String(launchStopUs));
  }
  else if (cmd[0] == 'V' || cmd[0] == 'v') {
    if (!parseNumber(cmd.substring(1), value)) { reply("ERR " + cmd); return; }
    if (value < 0 || value > 100) { reply("ERR range"); return; }
    launchSpeedPct = value;
    if (launchOn) launchServo.writeMicroseconds(launchRunUs());      // 켜져 있으면 바로 적용
    reply("OK SPEED " + String(launchSpeedPct));
  }
  else {
    reply("ERR " + cmd);
  }
}
 
// 한 글자씩 모아서 줄이 끝나면 명령 처리. 너무 긴 줄은 통째로 버린다
void feed(char c, String& buf, bool& overflow) {
  if (c == '\n' || c == '\r') {
    if (!overflow) handleCommand(buf);
    buf = "";
    overflow = false;
  } else if (buf.length() < MAX_CMD_LEN) {
    buf += c;
  } else {
    overflow = true;
  }
}
 
void setup() {
  Serial.begin(9600);   // USB 테스트용 (경기 중엔 USB 분리)
  bt.begin(9600);       // BT04 기본 속도
  btBuf.reserve(MAX_CMD_LEN);
  usbBuf.reserve(MAX_CMD_LEN);
 
  // 켜지자마자 발사부가 돌지 않도록 정지 신호를 먼저 정해두고 연결
  launchServo.writeMicroseconds(launchStopUs);
  launchServo.attach(LAUNCH_PIN);
 
  currentAngle = ANGLE[0];
  targetAngle = currentAngle;
  aimServo.write(currentAngle);
  aimServo.attach(AIM_PIN);
 
  reply("READY");
}
 
void loop() {
  // 블루투스와 USB 시리얼 둘 다 같은 명령을 받음 (버퍼는 따로)
  while (bt.available()) feed(bt.read(), btBuf, btOverflow);
  while (Serial.available()) feed(Serial.read(), usbBuf, usbOverflow);
  updateMove();
}
