/*
 * 아두이노 통합 스케치 — 2026 AI 자율주행 경진대회
 * (ros2_book driving.ino 기반 + 후진 + HC-SR04 6ch 통합)
 *
 * 기능:
 *  1) 조향: **개루프 시간제어 + 소프트웨어 위치추정**, -7..+7 단계
 *     (2026-07-08 스캔 시엔 POT 미장착이라 개루프로 구현.
 *      2026-07-15 조향 피드백 POT을 A6에 장착 → 매 주기 "P <adc>"로 송신
 *      (steering_pot_publisher_node용 모니터/향후 폐루프 데이터). 단 제어 자체는
 *      아직 개루프 유지 — 폐루프 전환은 별도 캘리브레이션 필요)
 *  2) 구동: 좌/우 후륜 모터 PWM. **음수 = 후진** (미션④ 후진주차 필수 — 기존은 전진만)
 *  3) 초음파: HC-SR04 ×6 라운드로빈(슬롯당 1개) 측정 → 100ms마다 일괄 송신
 *  4) 워치독: 500ms 동안 명령 없으면 구동 정지 + 조향 중앙복귀 (출발 전 정지·안전)
 *
 * 시리얼 프로토콜 (115200 baud — serial_bridge_node.py와 일치):
 *  PC→아두이노:  "s{steer}l{left}r{right}\n"   예) "s-3l-85r-85\n" (후진 좌3단)
 *                steer -7..7 / left,right -255..255 (음수=후진)
 *  아두이노→PC:  "U d0 d1 d2 d3 d4 d5\n"        거리[cm], 무효=-1
 *                채널: 0,1,2=전방 좌/중/우, 3,4=후방 좌/우, 5=예비 (SETUP_CHECKLIST)
 *                "P <adc>\n"                     조향 POT raw(A6, 0~1023) — steering_pot_publisher_node
 *
 * 보드: Arduino Mega (핀 22~39 사용 — Uno 불가).
 * 모터드라이버: PWM(EN)+IN1/IN2 분리형 (조향 2/22/23, 우 3/24/25, 좌 4/26/27).
 * ✅ 핀·극성 실측 확정 (2026-07-08 채널 테스트, pin_test.ino로 6방향 전수 확인):
 *    2/22/23=조향(IN1 HIGH=우회전) / 3/24/25=우측바퀴(IN1 HIGH=전진) / 4/26/27=좌측바퀴(IN1 HIGH=전진)
 *    ※ mega_motor_controller.ino의 라벨(L=2,S=3,R=4)은 실배선과 다름 — 참조 금지.
 *
 * 조향 개루프 원리: 조향위치를 알려주는 센서가 없으므로 소프트웨어로 추정(steer_est).
 *   매 제어주기 목표(target_step)와 추정치를 비교해 부족한 방향으로 모터를 돌리고,
 *   그동안 추정치를 STEER_RATE_STEPS_PER_S 비율로 적분한다. 목표 도달(데드밴드) 시 정지.
 *   📏 STEER_RATE_STEPS_PER_S = 모터가 lock→lock(14스텝) 이동에 걸리는 시간으로 실측 보정.
 *   ⚠️ 전제: 모터 정지 시 조향이 그 위치를 유지(자동복원 스프링 없음). 만약 중앙으로 튕겨
 *      돌아가면 "유지 모드"(정지 대신 약한 PWM 홀드)가 필요 — 실차 확인 항목.
 *   ⚠️ 부팅 시 조향이 물리적으로 중앙이라고 가정(steer_est=0). 시작 전 앞바퀴를 정면으로.
 */

// ---------------- 핀 (PWM(EN) + IN1/IN2 분리형 드라이버, 실측 확정 2026-07-08) ----------------
const int STEERING_PWM = 2;      // 조향 모터 PWM(EN)
const int STEERING_IN1 = 22;     // 조향 방향 IN1 (HIGH=우회전, 실측)
const int STEERING_IN2 = 23;     // 조향 방향 IN2 (HIGH=좌회전, 실측)
const int RIGHT_PWM = 3;         // 우측 바퀴 PWM(EN)
const int RIGHT_IN1 = 24;        // 우측 방향 IN1 (HIGH=전진, 실측)
const int RIGHT_IN2 = 25;        // 우측 방향 IN2 (HIGH=후진, 실측)
const int LEFT_PWM = 4;          // 좌측 바퀴 PWM(EN)
const int LEFT_IN1 = 26;         // 좌측 방향 IN1 (실배선 HIGH=후진 — 마운트 극성 반대, setMotor 호출에서 -left_cmd로 보정)
const int LEFT_IN2 = 27;         // 좌측 방향 IN2 (실배선 HIGH=전진)
const int STEER_POT = A6;        // 조향 피드백 가변저항 (2026-07-15 A6 장착, "P <adc>"로 송신)

// 초음파: 모터 IN(22~27)과의 충돌 회피로 28~39로 이동 (채널 순서 규약은 불변)
const int N_SONAR = 6;
const int TRIG_PIN[N_SONAR] = {28, 30, 32, 34, 36, 38};
const int ECHO_PIN[N_SONAR] = {29, 31, 33, 35, 37, 39};

// ---------------- 조향(개루프) 파라미터 (📏 실차 보정) ----------------
const bool STEERING_ENABLED = true;    // 개루프는 폭주 위험 없음(목표 도달 시 정지) → 기본 활성
const int MAX_STEERING_STEP = 7;       // 조향 명령 단수 (±7 = 풀락)
const int STEERING_SPEED = 140;        // 조향모터 PWM (움직일 때). 📏 저속에서 안 돌면 상향
const float STEER_DEADBAND_STEP = 0.5; // |목표-추정| 이 이하면 정지(미세진동 방지)
// 모터를 켠 동안 추정 조향위치가 초당 몇 스텝 변하는가.
// 📏 실측: 조향을 한쪽 끝에 두고 반대 끝까지 도는 시간 T초 측정 → 14.0 / T 로 설정.
const float STEER_RATE_STEPS_PER_S = 14.0;  // (초기값: lock→lock 1초 가정)

// ---------------- 조향 POT 자동 캘리브레이션 ("CAL" 명령) ----------------
// 개루프 추정을 무시하고 조향모터를 좌/우 하드스톱까지 직접 구동 → 그때 POT ADC 실측.
const unsigned long CAL_DRIVE_MS = 1500;  // 한 방향 구동 시간(하드스톱 도달 여유). 📏 span 작으면 상향
const unsigned long CAL_SETTLE_MS = 150;  // 모터 정지 후 POT 안정 대기

// ---------------- 타이밍 ----------------
const unsigned long CONTROL_MS = 20;    // 조향/구동 갱신
const unsigned long PING_MS = 25;       // 초음파 슬롯 간격 (6ch 풀사이클 150ms ≈ 6.7Hz)
const unsigned long REPORT_MS = 100;    // 거리 송신 주기
const unsigned long POT_MS = 50;        // 조향 POT 송신 주기 (20Hz — 피드백 응답성)
const unsigned long WATCHDOG_MS = 500;  // 명령 두절 시 정지
const unsigned long ECHO_TIMEOUT_US = 20000UL;  // ≈3.4m

// ---------------- 상태 ----------------
int target_step = 0;            // 목표 조향단수 (-7..+7, +는 좌 — pure_pursuit 규약)
float steer_est = 0.0;          // 소프트웨어 추정 조향위치 (센서 없음, 개루프 적분)
int left_cmd = 0, right_cmd = 0;
int dist_cm[N_SONAR];
unsigned long t_last_cmd = 0, t_ctrl = 0, t_ping = 0, t_report = 0, t_pot = 0;
byte ping_idx = 0;

const unsigned int MAX_INPUT = 24;
char in_buf[MAX_INPUT];
unsigned int in_pos = 0;

void setup() {
  Serial.begin(115200);
  pinMode(STEERING_PWM, OUTPUT);
  pinMode(STEERING_IN1, OUTPUT);
  pinMode(STEERING_IN2, OUTPUT);
  pinMode(RIGHT_PWM, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT);
  pinMode(RIGHT_IN2, OUTPUT);
  pinMode(LEFT_PWM, OUTPUT);
  pinMode(LEFT_IN1, OUTPUT);
  pinMode(LEFT_IN2, OUTPUT);
  for (int i = 0; i < N_SONAR; i++) {
    pinMode(TRIG_PIN[i], OUTPUT);
    pinMode(ECHO_PIN[i], INPUT);
    digitalWrite(TRIG_PIN[i], LOW);
    dist_cm[i] = -1;
  }
  pinMode(STEER_POT, INPUT);   // 조향 POT (아날로그 입력)
  // 부팅 시 전 모터 명시적 정지 (전원 인가 순간 폭주 방지)
  setMotor(STEERING_PWM, STEERING_IN1, STEERING_IN2, 0);
  setMotor(LEFT_PWM, LEFT_IN1, LEFT_IN2, 0);
  setMotor(RIGHT_PWM, RIGHT_IN1, RIGHT_IN2, 0);
}

void loop() {
  unsigned long now = millis();

  // 1) 시리얼 명령 수신 (논블로킹)
  while (Serial.available() > 0) processIncomingByte(Serial.read());

  // 2) 워치독: 명령 두절 → 구동 정지 + 조향 중앙복귀 (신호 끊기면 직진·정지)
  if (now - t_last_cmd > WATCHDOG_MS) { left_cmd = 0; right_cmd = 0; target_step = 0; }

  // 3) 조향(개루프) + 구동 출력
  if (now - t_ctrl >= CONTROL_MS) {
    float dt = (now - t_ctrl) / 1000.0;   // 실제 경과(초)
    t_ctrl = now;
    steeringControl(dt);
    // 좌측 모터는 마운트 극성이 반대 → 부호 반전으로 보정(핀 26/27 유지, 전진 시 27이 HIGH). 2026-07-17 실차 수정
    setMotor(LEFT_PWM, LEFT_IN1, LEFT_IN2, -left_cmd);
    setMotor(RIGHT_PWM, RIGHT_IN1, RIGHT_IN2, right_cmd);
  }

  // 4) 초음파 라운드로빈 (슬롯당 1개 — pulseIn 블로킹 최대 20ms 허용)
  if (now - t_ping >= PING_MS) {
    t_ping = now;
    dist_cm[ping_idx] = readSonarCm(ping_idx);
    ping_idx = (ping_idx + 1) % N_SONAR;
  }

  // 5) 거리 일괄 송신
  if (now - t_report >= REPORT_MS) {
    t_report = now;
    Serial.print("U");
    for (int i = 0; i < N_SONAR; i++) { Serial.print(' '); Serial.print(dist_cm[i]); }
    Serial.println();
  }

  // 6) 조향 POT(A6) 송신 — steering_pot_publisher_node가 "P <adc>" 파싱
  if (now - t_pot >= POT_MS) {
    t_pot = now;
    Serial.print("P ");
    Serial.println(analogRead(STEER_POT));
  }
}

// ---------------- 조향 (개루프: 소프트웨어 위치추정 bang-bang) ----------------
// 센서가 없으므로 steer_est(추정 조향위치)를 목표(target_step)로 몰아간다.
// 부족한 방향으로 모터를 돌리면서, 그 시간만큼 추정치를 적분한다.
void steeringControl(float dt) {
  if (!STEERING_ENABLED) { maintainSteering(); return; }

  float err = target_step - steer_est;

  // 데드밴드: 추정상 목표 도달 → 모터 정지 (조향은 그 위치를 유지한다고 가정)
  if (fabs(err) <= STEER_DEADBAND_STEP) { maintainSteering(); return; }

  // 부족한 방향으로 구동 + 추정치 적분 (+는 좌, -는 우)
  float d = STEER_RATE_STEPS_PER_S * dt;
  if (err > 0) { steerLeft();  steer_est += d; }   // 더 왼쪽으로
  else         { steerRight(); steer_est -= d; }   // 더 오른쪽으로

  // 추정치 물리 한계로 클램프 (풀락 넘어서 계속 적분되지 않게)
  if (steer_est >  MAX_STEERING_STEP) steer_est =  MAX_STEERING_STEP;
  if (steer_est < -MAX_STEERING_STEP) steer_est = -MAX_STEERING_STEP;
}

void steerRight() {  // IN1 HIGH = 우회전 (실측). steer_est 감소 방향.
  digitalWrite(STEERING_IN1, HIGH); digitalWrite(STEERING_IN2, LOW);
  analogWrite(STEERING_PWM, STEERING_SPEED);
}
void steerLeft() {   // IN2 HIGH = 좌회전 (실측). steer_est 증가 방향.
  digitalWrite(STEERING_IN1, LOW); digitalWrite(STEERING_IN2, HIGH);
  analogWrite(STEERING_PWM, STEERING_SPEED);
}
void maintainSteering() {
  digitalWrite(STEERING_IN1, LOW); digitalWrite(STEERING_IN2, LOW);
  analogWrite(STEERING_PWM, 0);
}

// ---------------- 조향 POT 자동 캘리브레이션 ("CAL") ----------------
// 조향모터를 한쪽 하드스톱까지 밀고(고정시간), 정지·안정 후 POT ADC 중앙값 반환.
int calDriveToEnd(bool go_left) {
  if (go_left) steerLeft(); else steerRight();
  unsigned long t0 = millis();
  while (millis() - t0 < CAL_DRIVE_MS) {
    analogRead(STEER_POT);   // 구동 중 폴링(값은 버림) — 하드스톱 도달까지 대기
    delay(10);
  }
  maintainSteering();        // 모터 정지
  delay(CAL_SETTLE_MS);      // POT 안정 대기
  // 안정 후 15회 읽어 중앙값(튐값 제거)
  int s[15];
  for (int i = 0; i < 15; i++) { s[i] = analogRead(STEER_POT); delay(5); }
  for (int i = 0; i < 15; i++)
    for (int j = i + 1; j < 15; j++)
      if (s[j] < s[i]) { int t = s[i]; s[i] = s[j]; s[j] = t; }
  return s[7];               // 중앙값
}

// "CAL" 수신 시 실행(블로킹 ~4s). 좌/우 하드스톱 ADC 측정 → "CL"/"CR" 송신 → 중앙 복귀.
void runCalibration() {
  // 안전: 구동바퀴 완전 정지(차가 움직이지 않도록)
  left_cmd = 0; right_cmd = 0;
  setMotor(LEFT_PWM, LEFT_IN1, LEFT_IN2, 0);
  setMotor(RIGHT_PWM, RIGHT_IN1, RIGHT_IN2, 0);

  int adc_left  = calDriveToEnd(true);   // 좌 하드스톱 → +step 방향(=adc_left, +20°)
  int adc_right = calDriveToEnd(false);  // 우 하드스톱 → -step 방향(=adc_right, -20°)

  Serial.print("CL "); Serial.println(adc_left);
  Serial.print("CR "); Serial.println(adc_right);

  // 지금 물리 위치는 우 하드스톱 → 추정치 동기화 후 개루프가 중앙으로 복귀
  steer_est = -MAX_STEERING_STEP;
  target_step = 0;
  t_last_cmd = millis();     // 워치독 리셋
}

// ---------------- 구동 (PWM(EN)+IN1/IN2, 음수 = 후진) ----------------
void setMotor(int pin_pwm, int in1, int in2, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW);
    analogWrite(pin_pwm, speed);
  } else if (speed < 0) {
    digitalWrite(in1, LOW); digitalWrite(in2, HIGH);
    analogWrite(pin_pwm, -speed);
  } else {
    digitalWrite(in1, LOW); digitalWrite(in2, LOW);   // coast 정지
    analogWrite(pin_pwm, 0);
  }
}

// ---------------- 초음파 ----------------
int readSonarCm(byte i) {
  digitalWrite(TRIG_PIN[i], LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN[i], HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN[i], LOW);
  unsigned long us = pulseIn(ECHO_PIN[i], HIGH, ECHO_TIMEOUT_US);
  if (us == 0) return -1;
  return (int)(us / 58UL);
}

// ---------------- 명령 파싱: "s{steer}l{left}r{right}" ----------------
void processIncomingByte(const byte b) {
  if (b == '\n' || b == '\r') {
    if (in_pos > 0) {
      in_buf[in_pos] = 0;
      if (strcmp(in_buf, "CAL") == 0) {
        runCalibration();     // 조향 POT 자동 캘리브레이션(블로킹)
      } else {
        int s, l, r;
        if (sscanf(in_buf, "s%dl%dr%d", &s, &l, &r) == 3) {
          target_step = constrain(s, -MAX_STEERING_STEP, MAX_STEERING_STEP);
          left_cmd = constrain(l, -255, 255);
          right_cmd = constrain(r, -255, 255);
          t_last_cmd = millis();
        }
      }
      in_pos = 0;
    }
  } else if (in_pos < MAX_INPUT - 1) {
    in_buf[in_pos++] = (char)b;
  }
}
