const int PIN_DIR1 = 28;
const int PIN_PWM1 = 2;
/////////////1//////////////////
const int PIN_DIR2 = 12;
const int PIN_PWM2 = 11;
/////////////2//////////////////
const int PIN_DIR3 = 24;
const int PIN_PWM3 = 44;
/////////////3//////////////////
void setup() {
  pinMode(PIN_DIR1, OUTPUT);
  pinMode(PIN_PWM1, OUTPUT);
  digitalWrite(PIN_DIR1, LOW);
  analogWrite(PIN_PWM1, 0);
/////////////1//////////////////
  pinMode(PIN_DIR2, OUTPUT);
  pinMode(PIN_PWM2, OUTPUT);
  digitalWrite(PIN_DIR2, LOW);
  analogWrite(PIN_PWM2, 0);
/////////////2//////////////////
  pinMode(PIN_DIR3, OUTPUT);
  pinMode(PIN_PWM3, OUTPUT);
  digitalWrite(PIN_DIR3, LOW);
  analogWrite(PIN_PWM3, 0);
/////////////3//////////////////
}

void setMotor1L() {
  digitalWrite(PIN_DIR1, HIGH);
  analogWrite(PIN_PWM1, 200);
}
void setMotor1R() {
  digitalWrite(PIN_DIR1, LOW);
  analogWrite(PIN_PWM1, 200);
}
/////////////1//////////////////
void setMotor2L() {
  digitalWrite(PIN_DIR2, HIGH);
  analogWrite(PIN_PWM2, 200);
}
void setMotor2R() {
  digitalWrite(PIN_DIR2, LOW);
  analogWrite(PIN_PWM2, 200);
}
/////////////2//////////////////
void setMotor3L() {
  digitalWrite(PIN_DIR3, HIGH);
  analogWrite(PIN_PWM3, 200);
}
void setMotor3R() {
  digitalWrite(PIN_DIR3, LOW);
  analogWrite(PIN_PWM3, 200);
}
/////////////3//////////////////
void stopMotor1() {
  analogWrite(PIN_PWM1, 0);
}
void stopMotor2() {
  analogWrite(PIN_PWM2, 0);
}
void stopMotor3() {
  analogWrite(PIN_PWM3, 0);
}
/////////////STOP//////////////////
void loop() {
  setMotor2L();
  setMotor1L();
  setMotor3L();
  delay(1000);
  stopMotor1();
  stopMotor2();
  stopMotor3();
  delay(1000);
/////////////p1////////////////// 
  setMotor2R();
  setMotor1R();
  setMotor3R();
  delay(1000);
  stopMotor1();
  stopMotor2();
  stopMotor3();
  delay(1000);
/////////////p2//////////////////
  setMotor2L();
  //setMotor1R();
  setMotor3R();
  delay(2000);
  stopMotor1();
  stopMotor2();
  stopMotor3();
  delay(1000);
/////////////p3//////////////////
  setMotor2R();
  //setMotor1L();
  setMotor3L();
  delay(2000);
  stopMotor1();
  stopMotor2();
  stopMotor3();
  delay(1000);
/////////////p4//////////////////
}