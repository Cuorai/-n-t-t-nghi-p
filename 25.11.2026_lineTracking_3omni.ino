#include <Arduino.h>
#include <math.h>

// ============================================================================
// 1. KHỐI KHAI BÁO CHÂN 8 CẢM BIẾN IR (ANALOG PINS) - DỄ DÀNG THAY ĐỔI
// ============================================================================
const uint8_t NUM_SENSORS = 8;
const uint8_t IR_PINS[NUM_SENSORS] = {
  A0, // Cảm biến 0 (ngoài cùng bên trái)
  A1, // Cảm biến 1
  A2, // Cảm biến 2
  A3, // Cảm biến 3
  A4, // Cảm biến 4
  A5, // Cảm biến 5
  A6, // Cảm biến 6
  A7  // Cảm biến 7 (ngoài cùng bên phải)
};

// Chọn true nếu line tối trên nền sáng, false nếu line sáng trên nền tối
const bool LINE_IS_DARK = true;

// Ngưỡng phân biệt line (nếu dùng ngưỡng cố định hoặc làm chuẩn ban đầu)
const int IR_THRESHOLD = 500;

// Bật/tắt tự động hiệu chuẩn (calibration) min/max trong 2 giây đầu khi khởi động
const bool ENABLE_AUTO_CALIBRATION = true;

// ============================================================================
// 2. KHỐI KHAI BÁO CHÂN 3 ĐỘNG CƠ (CHỈ 1 CHÂN DIR + 1 CHÂN PWM)
// ============================================================================
// Động cơ 1
const uint8_t M1_PWM    = 2;
const uint8_t M1_DIR    = 22;
const bool    M1_INVERT = false; // Đổi thành true nếu quay ngược chiều mong muốn

// Động cơ 2
const uint8_t M2_PWM    = 3;
const uint8_t M2_DIR    = 24;
const bool    M2_INVERT = false;

// Động cơ 3
const uint8_t M3_PWM    = 4;
const uint8_t M3_DIR    = 26;
const bool    M3_INVERT = false;

// ============================================================================
// 3. KHỐI CẤU HÌNH ĐỘNG HỌC OMNI 3 BÁNH & THÔNG SỐ PID
// ============================================================================
// Góc đặt của 3 bánh theo radian (mặc định cách nhau 120 độ = 2*PI/3)
const float WHEEL_ANGLE_RAD[3] = {
  0.0f,                  // Bánh 1: 0 deg
  2.0f * PI / 3.0f,      // Bánh 2: 120 deg
  4.0f * PI / 3.0f       // Bánh 3: 240 deg
};

// Tốc độ tịnh tiến cơ bản theo trục tiến (Vx) và ngang (Vy)
float BASE_VX = 90.0f;   // Tốc độ chạy dọc line (0..255)
float BASE_VY = 0.0f;    // Tốc độ bù ngang nếu cần

// Thông số bộ điều khiển PID cho góc lệch line
float KP = 38.0f;
float KI = 0.05f;
float KD = 14.0f;

// Giới hạn tích phân I và giới hạn PWM đầu ra
const float INTEGRAL_MAX = 120.0f;
const int   MAX_PWM       = 220;   // Giới hạn an toàn (tối đa 255)
const int   DEADBAND_PWM  = 18;    // Ngưỡng bù ma sát khởi động nhỏ

// ============================================================================
// BIẾN NỘI BỘ
// ============================================================================
int sensorMin[NUM_SENSORS];
int sensorMax[NUM_SENSORS];
float lastPosition = 0.0f;
float lastError    = 0.0f;
float integralErr  = 0.0f;
unsigned long lastMicros = 0;

// ============================================================================
// HÀM HỖ TRỢ CẢM BIẾN IR
// ============================================================================
void initSensors() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    pinMode(IR_PINS[i], INPUT);
    sensorMin[i] = 1023;
    sensorMax[i] = 0;
  }

  if (ENABLE_AUTO_CALIBRATION) {
    unsigned long startMs = millis();
    while (millis() - startMs < 2000) {
      for (uint8_t i = 0; i < NUM_SENSORS; i++) {
        int val = analogRead(IR_PINS[i]);
        if (val < sensorMin[i]) sensorMin[i] = val;
        if (val > sensorMax[i]) sensorMax[i] = val;
      }
      delay(5);
    }
  }
}

// Trả về giá trị chuẩn hóa [0.0 .. 1.0], 1.0 nghĩa là đang đè lên line
float readNormalizedSensor(uint8_t index) {
  int raw = analogRead(IR_PINS[index]);
  float norm = 0.0f;

  if (ENABLE_AUTO_CALIBRATION && (sensorMax[index] - sensorMin[index] > 80)) {
    norm = (float)(raw - sensorMin[index]) / (float)(sensorMax[index] - sensorMin[index]);
    norm = constrain(norm, 0.0f, 1.0f);
    if (LINE_IS_DARK) {
      norm = 1.0f - norm; // Giá trị analog thấp = tối = trên line
    }
  } else {
    if (LINE_IS_DARK) {
      norm = (raw < IR_THRESHOLD) ? 1.0f : 0.0f;
    } else {
      norm = (raw > IR_THRESHOLD) ? 1.0f : 0.0f;
    }
  }
  return norm;
}

// Tính vị trí line trong khoảng [-3.5 .. +3.5] (0.0 là chính giữa)
float readLinePosition() {
  float weightedSum = 0.0f;
  float totalWeight = 0.0f;

  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    float weight = readNormalizedSensor(i);
    if (weight > 0.15f) { // Lọc nhiễu nền nhẹ
      float pos = (float)i - ((NUM_SENSORS - 1) / 2.0f); // -3.5 .. +3.5
      weightedSum += weight * pos;
      totalWeight += weight;
    }
  }

  if (totalWeight <= 0.05f) {
    // Mất line: giữ hướng theo phía lệch gần nhất
    return (lastPosition >= 0.0f) ? 3.5f : -3.5f;
  }

  lastPosition = weightedSum / totalWeight;
  return lastPosition;
}

// ============================================================================
// HÀM ĐIỀU KHIỂN ĐỘNG CƠ & ĐỘNG HỌC 3 BÁNH OMNI
// ============================================================================
void initMotors() {
  uint8_t pwmPins[3] = {M1_PWM, M2_PWM, M3_PWM};
  uint8_t dirPins[3] = {M1_DIR, M2_DIR, M3_DIR};

  for (uint8_t i = 0; i < 3; i++) {
    pinMode(pwmPins[i], OUTPUT);
    pinMode(dirPins[i], OUTPUT);
    analogWrite(pwmPins[i], 0);
    digitalWrite(dirPins[i], LOW);
  }
}

void setSingleMotor(uint8_t pwmPin, uint8_t dirPin, bool invert, float speedCmd) {
  if (invert) speedCmd = -speedCmd;

  int pwmVal = (int)round(fabs(speedCmd));
  if (pwmVal > 1) {
    pwmVal += DEADBAND_PWM;
  } else {
    pwmVal = 0;
  }
  pwmVal = constrain(pwmVal, 0, MAX_PWM);

  if (speedCmd > 0.5f) {
    digitalWrite(dirPin, HIGH);
  } else if (speedCmd < -0.5f) {
    digitalWrite(dirPin, LOW);
  } else {
    pwmVal = 0;
  }

  analogWrite(pwmPin, pwmVal);
}

// V_i = -sin(theta_i) * Vx + cos(theta_i) * Vy + R * omega
void driveOmni3(float vx, float vy, float omega) {
  float wheelSpeed[3];
  float maxMag = 0.0f;

  for (uint8_t i = 0; i < 3; i++) {
    wheelSpeed[i] = -sin(WHEEL_ANGLE_RAD[i]) * vx +
                     cos(WHEEL_ANGLE_RAD[i]) * vy +
                     omega;
    float mag = fabs(wheelSpeed[i]);
    if (mag > maxMag) maxMag = mag;
  }

  // Chuẩn hóa tỷ lệ nếu có bánh vượt quá MAX_PWM để giữ quỹ đạo ổn định
  if (maxMag > MAX_PWM && maxMag > 0.0f) {
    float scale = (float)MAX_PWM / maxMag;
    for (uint8_t i = 0; i < 3; i++) {
      wheelSpeed[i] *= scale;
    }
  }

  setSingleMotor(M1_PWM, M1_DIR, M1_INVERT, wheelSpeed[0]);
  setSingleMotor(M2_PWM, M2_DIR, M2_INVERT, wheelSpeed[1]);
  setSingleMotor(M3_PWM, M3_DIR, M3_INVERT, wheelSpeed[2]);
}

// ============================================================================
// VÒNG LẶP CHÍNH
// ============================================================================
void setup() {
  Serial.begin(115200);
  initMotors();
  initSensors();
  lastMicros = micros();
}

void loop() {
  unsigned long nowMicros = micros();
  float dt = (nowMicros - lastMicros) / 1000000.0f;
  if (dt <= 0.0f || dt > 0.1f) dt = 0.01f;
  lastMicros = nowMicros;

  // Sai số vị trí line (Setpoint = 0.0)
  float error = readLinePosition();

  // Tích phân và vi phân PID
  integralErr += error * dt;
  integralErr = constrain(integralErr, -INTEGRAL_MAX, INTEGRAL_MAX);

  float derivativeErr = (error - lastError) / dt;
  lastError = error;

  // Omega là tốc độ góc xoay để đưa robot về tâm line
  float omega = (KP * error) + (KI * integralErr) + (KD * derivativeErr);

  // Giảm nhẹ tốc độ tiến khi vào cua gắt để bám line chính xác hơn
  float turnFactor = constrain(1.0f - (fabs(error) / 7.0f), 0.45f, 1.0f);
  float vx = BASE_VX * turnFactor;

  driveOmni3(vx, BASE_VY, omega);
}