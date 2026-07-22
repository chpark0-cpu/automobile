/*
 * steer_calib.ino — 조향 가변저항(A2) 캘리브용 임시 스케치
 * (테스트 후 arduino_integrated 재업로드 필수)
 *
 * - POT(A2) 값을 100ms마다 "POT <val>" 로 출력
 * - 시리얼 1글자 명령으로 조향모터 조그(jog):
 *     r = 우회전(IN1 HIGH) 방향으로 짧게 구동
 *     l = 좌회전(IN2 HIGH) 방향으로 짧게 구동
 *     s / 0 = 조향 정지
 *   각 조그는 350ms 후 자동 정지 (끝단 스톨 부담 최소화 — 반복해서 끝까지 보냄)
 *
 * 조향 핀(실측 확정): PWM 2, IN1 22(우), IN2 23(좌)
 */
const int STEER_PWM = 2, STEER_IN1 = 22, STEER_IN2 = 23, POT = A2;
const int JOG_PWM = 110;
const unsigned long JOG_MS = 350;

unsigned long tstop = 0, treport = 0;

void steer(int dir) {  // +1 우, -1 좌, 0 정지
  if (dir > 0)      { digitalWrite(STEER_IN1, HIGH); digitalWrite(STEER_IN2, LOW);  analogWrite(STEER_PWM, JOG_PWM); }
  else if (dir < 0) { digitalWrite(STEER_IN1, LOW);  digitalWrite(STEER_IN2, HIGH); analogWrite(STEER_PWM, JOG_PWM); }
  else              { digitalWrite(STEER_IN1, LOW);  digitalWrite(STEER_IN2, LOW);  analogWrite(STEER_PWM, 0); }
}

void setup() {
  Serial.begin(115200);
  pinMode(POT, INPUT);
  pinMode(STEER_PWM, OUTPUT);
  pinMode(STEER_IN1, OUTPUT);
  pinMode(STEER_IN2, OUTPUT);
  steer(0);
  Serial.println("STEERCALIB READY");
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if      (c == 'r') { steer(+1); tstop = millis() + JOG_MS; }
    else if (c == 'l') { steer(-1); tstop = millis() + JOG_MS; }
    else if (c == 's' || c == '0') { steer(0); tstop = 0; }
  }
  if (tstop && millis() > tstop) { steer(0); tstop = 0; }
  if (millis() - treport >= 100) {
    treport = millis();
    Serial.print("POT ");
    Serial.println(analogRead(POT));
  }
}
