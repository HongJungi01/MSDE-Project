#include <Arduino.h>

// ================================================================
// [디버깅용 PID 속도/조향 제어 스케치]
// 시리얼로 속도·각도 명령을 받아 PID로 구동/조향 모터 제어
// 엔코더/가변저항 피드백을 실시간 모니터링
//
// 시리얼 명령 (115200 baud):
//   V<speed>,A<angle>\n
//   speed: -15 ~ 15 (encoder ticks/50ms, 양수=전진, 음수=후진)
//   angle: -20 ~ 20 (조향 각도, 양수·음수 방향은 pot 매핑)
//
// 시리얼 피드백 (50ms 주기):
//   E<encoder_delta>,P<pot_value>,C<encoder_cumulative>\n
// ================================================================

// --- 핀 번호 ---
const int RMS = 11;   // 구동 모터 PWM
const int RMD = 12;   // 구동 모터 DIR
const int LMS = 9;    // 조향 모터 PWM
const int LMD = 10;   // 조향 모터 DIR

// --- 엔코더 상수 ---
const int TICKS_PER_REV = 288;  // 바퀴 1회전당 엔코더 틱 (측정: 8회전=1152, 차동×2)

// --- 엔코더 핀 ---
const int interruptPinA = 3;
const int interruptPinB = 2;
volatile long EncoderCount = 0;
long EncoderCount_prev = 0;
int E_R = 0;  // 50ms당 엔코더 델타

// --- 조향 상수 ---
const int St_M = 510;   // 조향 중립 pot 값
const int St_D = 380;   // 조향 최대 편차 (pot 범위: 130~890)

// --- 조향 PID 변수 (ATEN SteerCon 기반) ---
int st_encoder_val = 0;
float st_kp = 0.1;
float st_ki = 0;
float st_kd = 2.0;
float st_Vmax = 24.0;
float st_Vmin = -24.0;
float st_e = 0, st_e_prev = 0;
float st_inte = 0, st_inte_prev = 0;
float st_V = 0;
unsigned long st_t = 0, st_t_prev = 0;
int st_dt = 0;

// --- 구동 PID 변수 ---
const int Sp_MAX_R = 15;
const int Sp_MIN_R = -15;
float Sp_kp_R = 0.3;
float Sp_ki_R = 0.000001;
float Sp_kd_R = 0.05;
float Sp_Vmax_R = 24.0;
float Sp_Vmin_R = -24.0;
float Sp_e_R = 0, Sp_e_prev_R = 0;
float Sp_inte_R = 0, Sp_inte_prev_R = 0;
float Sp_V_R = 0;
unsigned long Sp_T_R = 0, Sp_T_prev_R = 0;
int Sp_dT_R = 0;
int Sp_PWM_F_R = 0;  // 누적 PWM

// --- 제어 입력 ---
int speedCmd = 0;    // -15 ~ 15
int angleCmd = 0;    // -20 ~ 20
int steerTarget = 0; // pot 목표값 (매핑 결과)

// --- 타이밍 ---
unsigned long lastFeedback = 0;
const unsigned long FEEDBACK_INTERVAL = 50; // 50ms
unsigned long lastSpeedPID = 0;
const unsigned long SPEED_PID_INTERVAL = 50; // 50ms (엔코더 틱 충분히 누적되도록)
unsigned long lastCommand = 0;
const unsigned long CMD_TIMEOUT = 500;      // 500ms 타임아웃

// --- PWM 데드존 ---
const int PWM_DEADZONE = 5;  // PWM 절대값 5 미만은 출력 안 함

// --- 시리얼 파싱 ---
char cmdBuf[32];
uint8_t cmdIdx = 0;

void setup() {
  Serial.begin(115200);

  pinMode(RMS, OUTPUT);
  pinMode(RMD, OUTPUT);
  pinMode(LMS, OUTPUT);
  pinMode(LMD, OUTPUT);

  pinMode(interruptPinA, INPUT_PULLUP);
  pinMode(interruptPinB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(interruptPinA), ISR_EncoderA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(interruptPinB), ISR_EncoderB, CHANGE);

  analogWrite(RMS, 0);
  digitalWrite(RMD, 0);
  analogWrite(LMS, 0);
  digitalWrite(LMD, 0);

  delay(500);
  Serial.println("DEBUG_NANO READY");
}

void loop() {
  // --- 시리얼 명령 수신 ---
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdIdx > 0) {
        cmdBuf[cmdIdx] = '\0';
        parseCommand(cmdBuf);
        cmdIdx = 0;
        lastCommand = millis();
      }
    } else {
      if (cmdIdx < sizeof(cmdBuf) - 1) {
        cmdBuf[cmdIdx++] = c;
      }
    }
  }

  // --- 타임아웃: 명령 없으면 정지 ---
  if (millis() - lastCommand > CMD_TIMEOUT) {
    speedCmd = 0;
    angleCmd = 0;
  }

  // --- 각도 → pot 목표값 매핑 ---
  steerTarget = map(angleCmd, -20, 20, St_M + St_D, St_M - St_D);
  steerTarget = constrain(steerTarget, St_M - St_D, St_M + St_D);

  // --- 조향 PID (매 루프, 위치제어라 빨라야 함) ---
  SteerCon(steerTarget);

  // --- 속도 PID (50ms 주기, 엔코더 틱 누적 후 비교) ---
  if (millis() - lastSpeedPID >= SPEED_PID_INTERVAL) {
    lastSpeedPID = millis();
    E_R = (int)(EncoderCount - EncoderCount_prev);
    EncoderCount_prev = EncoderCount;
    SpeedCon_R(speedCmd);
  }

  // --- 피드백 전송 (50ms 주기) ---
  if (millis() - lastFeedback >= FEEDBACK_INTERVAL) {
    lastFeedback = millis();

    noInterrupts();
    long enc = EncoderCount;
    interrupts();

    int pot = analogRead(A0);

    Serial.print("E");
    Serial.print(E_R);
    Serial.print(",P");
    Serial.print(pot);
    Serial.print(",C");
    Serial.println(enc);
  }

  delay(1);
}

// ================================================================
// 명령 파싱: "V<speed>,A<angle>"
// ================================================================
void parseCommand(const char* cmd) {
  const char* vPtr = NULL;
  const char* aPtr = NULL;

  for (const char* p = cmd; *p; p++) {
    if (*p == 'V' || *p == 'v') vPtr = p + 1;
    if (*p == 'A' || *p == 'a') aPtr = p + 1;
  }

  if (vPtr) speedCmd = constrain(atoi(vPtr), -15, 15);
  if (aPtr) angleCmd = constrain(atoi(aPtr), -20, 20);
}

// ================================================================
// 조향 PID 제어 (ATEN SteerCon 기반)
// ================================================================
void SteerCon(int Q) {
  int val = constrain(Q, St_M - 420, St_M + 420);
  st_encoder_val = analogRead(A0);

  st_t = millis();
  st_dt = (int)(st_t - st_t_prev);
  if (st_dt <= 0) st_dt = 1;

  float Theta = (float)st_encoder_val;
  float Theta_d = (float)val;

  st_e = Theta_d - Theta;
  st_inte = st_inte_prev + ((float)st_dt * (st_e + st_e_prev) / 2.0);
  st_V = st_kp * st_e + st_ki * st_inte + (st_kd * (st_e - st_e_prev) / (float)st_dt);

  if (st_V > st_Vmax) {
    st_V = st_Vmax;
    st_inte = st_inte_prev;
  }
  if (st_V < st_Vmin) {
    st_V = st_Vmin;
    st_inte = st_inte_prev;
  }

  int PWMval = (int)(255.0 * fabs(st_V) / st_Vmax);
  if (PWMval > 150) PWMval = 150;

  if (PWMval < PWM_DEADZONE) {
    analogWrite(LMS, 0);
    digitalWrite(LMD, 0);
  } else if (st_V > 0.5) {
    analogWrite(LMS, PWMval);
    digitalWrite(LMD, 0);
  } else if (st_V < -0.5) {
    analogWrite(LMS, PWMval);
    digitalWrite(LMD, 1);
  } else {
    analogWrite(LMS, 0);
    digitalWrite(LMD, 0);
  }

  st_t_prev = st_t;
  st_inte_prev = st_inte;
  st_e_prev = st_e;
}

// ================================================================
// 구동 PID 제어 (누적 PWM 방식)
// ================================================================
void SpeedCon_R(int spd) {
  int Sp_val_R;
  if (spd > 0) {
    Sp_val_R = spd;
  } else if (spd < 0) {
    Sp_val_R = spd;
  } else {
    Sp_val_R = 0;
  }
  Sp_val_R = constrain(Sp_val_R, Sp_MIN_R, Sp_MAX_R);

  int Sp_encoder_val_R = E_R;

  Sp_T_R = millis();
  Sp_dT_R = (int)(Sp_T_R - Sp_T_prev_R);
  if (Sp_dT_R <= 0) Sp_dT_R = 1;

  Sp_e_R = (float)Sp_val_R - (float)Sp_encoder_val_R;
  Sp_inte_R = Sp_inte_prev_R + ((float)Sp_dT_R * (Sp_e_R + Sp_e_prev_R) / 2.0);
  float Sp_deri_R = (Sp_e_R - Sp_e_prev_R) / (float)Sp_dT_R;
  Sp_V_R = Sp_kp_R * Sp_e_R + Sp_ki_R * Sp_inte_R + Sp_kd_R * Sp_deri_R;

  if (Sp_V_R > Sp_Vmax_R) {
    Sp_V_R = Sp_Vmax_R;
    Sp_inte_R = Sp_inte_prev_R;
  } else if (Sp_V_R < Sp_Vmin_R) {
    Sp_V_R = Sp_Vmin_R;
    Sp_inte_R = Sp_inte_prev_R;
  }

  int Sp_PWMval_R = (int)(250.0 * Sp_V_R / Sp_Vmax_R);
  Sp_PWM_F_R = Sp_PWM_F_R + Sp_PWMval_R;
  Sp_PWM_F_R = constrain(Sp_PWM_F_R, -250, 250);

  if (Sp_PWM_F_R >= PWM_DEADZONE) {
    analogWrite(RMS, Sp_PWM_F_R);
    digitalWrite(RMD, 0);   // 전진
  } else if (Sp_PWM_F_R <= -PWM_DEADZONE) {
    analogWrite(RMS, -Sp_PWM_F_R);
    digitalWrite(RMD, 1);   // 후진
  } else {
    analogWrite(RMS, 0);
    digitalWrite(RMD, 0);
  }

  Sp_T_prev_R = Sp_T_R;
  Sp_inte_prev_R = Sp_inte_R;
  Sp_e_prev_R = Sp_e_R;
}

// ================================================================
// 엔코더 ISR
// ================================================================
void ISR_EncoderA() {
  bool PinB = digitalRead(interruptPinB);
  bool PinA = digitalRead(interruptPinA);

  if (PinB == LOW) {
    if (PinA == HIGH) EncoderCount++;
    else              EncoderCount--;
  } else {
    if (PinA == HIGH) EncoderCount--;
    else              EncoderCount++;
  }
}

void ISR_EncoderB() {
  bool PinB = digitalRead(interruptPinA);
  bool PinA = digitalRead(interruptPinB);

  if (PinA == LOW) {
    if (PinB == HIGH) EncoderCount--;
    else              EncoderCount++;
  } else {
    if (PinB == HIGH) EncoderCount++;
    else              EncoderCount--;
  }
}