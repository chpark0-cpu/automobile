/*
 * analog_scan.ino — 조향 피드백 가변저항이 실제로 어느 아날로그 핀에 있는지 찾기.
 * A0~A15 전부 100ms마다 출력. 동시에 r/l 로 조향모터 조그(핀 2/22/23).
 * 조향을 움직이는 동안 크게 변하는 채널이 진짜 조향 POT.
 */
const int STEER_PWM = 2, STEER_IN1 = 22, STEER_IN2 = 23;
const int JOG_PWM = 130;
const unsigned long JOG_MS = 350;
unsigned long tstop = 0, treport = 0;

void steer(int dir) {
  if (dir > 0)      { digitalWrite(STEER_IN1, HIGH); digitalWrite(STEER_IN2, LOW);  analogWrite(STEER_PWM, JOG_PWM); }
  else if (dir < 0) { digitalWrite(STEER_IN1, LOW);  digitalWrite(STEER_IN2, HIGH); analogWrite(STEER_PWM, JOG_PWM); }
  else              { digitalWrite(STEER_IN1, LOW);  digitalWrite(STEER_IN2, LOW);  analogWrite(STEER_PWM, 0); }
}

void setup() {
  Serial.begin(115200);
  pinMode(STEER_PWM, OUTPUT); pinMode(STEER_IN1, OUTPUT); pinMode(STEER_IN2, OUTPUT);
  steer(0);
  Serial.println("ANALOGSCAN READY");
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
    Serial.print("A");
    for (int i = 0; i < 16; i++) { Serial.print(' '); Serial.print(analogRead(A0 + i)); }
    Serial.println();
  }
}
