/*
 * arduino_pin_test.ino — 핀↔모터 매핑 검증용 스케치
 * (주행용 아님! 테스트 후 반드시 arduino_integrated 재업로드)
 *
 * 사용법: 이 스케치 업로드 → tools/motor_mapping_test.py 실행
 *
 * 시리얼 명령 (115200, 1글자):
 *   a/b = 조향 우/좌       (핀 2/22/23 — 실측 확정 2026-07-08)
 *   c/d = 왼쪽바퀴 전/후진  (핀 4/26/27)
 *   e/f = 오른쪽바퀴 전/후진 (핀 3/24/25)
 *   0   = 전체 정지
 * 각 구동은 1.2초 후 자동 정지 (안전)
 */
struct Ch { const char* name; int pwm, in1, in2; };
Ch chan[3] = {
  {"STEER", 2, 22, 23},   // IN1=우회전, IN2=좌회전 (실측)
  {"LEFT",  4, 26, 27},   // IN1=전진,   IN2=후진   (실측)
  {"RIGHT", 3, 24, 25},   // IN1=전진,   IN2=후진   (실측)
};
const int TEST_PWM = 120;

void drive(int i, int v) {
  if (v > 0)      { digitalWrite(chan[i].in1, HIGH); digitalWrite(chan[i].in2, LOW);  analogWrite(chan[i].pwm, v); }
  else if (v < 0) { digitalWrite(chan[i].in1, LOW);  digitalWrite(chan[i].in2, HIGH); analogWrite(chan[i].pwm, -v); }
  else            { digitalWrite(chan[i].in1, LOW);  digitalWrite(chan[i].in2, LOW);  analogWrite(chan[i].pwm, 0); }
}

void stopAll() { for (int i = 0; i < 3; i++) drive(i, 0); }

unsigned long tstop = 0;

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 3; i++) {
    pinMode(chan[i].pwm, OUTPUT);
    pinMode(chan[i].in1, OUTPUT);
    pinMode(chan[i].in2, OUTPUT);
  }
  stopAll();
  Serial.println("PINTEST READY");
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    int ch = -1, dir = 0;
    if      (c == 'a') { ch = 0; dir = +1; }   // 조향 우
    else if (c == 'b') { ch = 0; dir = -1; }   // 조향 좌
    else if (c == 'c') { ch = 1; dir = +1; }   // 왼바퀴 전진
    else if (c == 'd') { ch = 1; dir = -1; }   // 왼바퀴 후진
    else if (c == 'e') { ch = 2; dir = +1; }   // 오른바퀴 전진
    else if (c == 'f') { ch = 2; dir = -1; }   // 오른바퀴 후진
    else if (c == '0') { stopAll(); tstop = 0; Serial.println("STOP"); return; }
    else return;
    stopAll();
    drive(ch, dir * TEST_PWM);
    tstop = millis() + 1200;
    Serial.print("DRIVE "); Serial.print(chan[ch].name);
    Serial.println(dir > 0 ? " +" : " -");
  }
  if (tstop && millis() > tstop) { stopAll(); tstop = 0; Serial.println("AUTOSTOP"); }
}
