const int NUM_SENSORS = 8;
const int sensorPins[NUM_SENSORS] = {A0, A1, A2, A3, A4, A5, A6, A7};
int sensorValues[NUM_SENSORS];

void setup() {
  Serial.begin(9600);
  while (!Serial) {
    ; // Chờ cổng Serial sẵn sàng (nếu cần)
  }

  // Các chân Analog trên Arduino Mega mặc định là INPUT,
  // nhưng khai báo rõ ràng vẫn tốt cho tính minh bạch:
  for (int i = 0; i < NUM_SENSORS; i++) {
    pinMode(sensorPins[i], INPUT);
  }

  Serial.println("=== Doc gia tri 8 cam bien IR (A0 - A7) ===");
}

void loop() {
  // Đọc giá trị từ cả 8 cảm biến
  for (int i = 0; i < NUM_SENSORS; i++) {
    sensorValues[i] = analogRead(sensorPins[i]);
  }

  // Hiển thị giá trị trên cùng một dòng để dễ theo dõi
  for (int i = 0; i < NUM_SENSORS; i++) {
    Serial.print("S");
    Serial.print(i); // S0 tương ứng A0, S7 tương ứng A7
    Serial.print(": ");
    Serial.print(sensorValues[i]);

    if (i < NUM_SENSORS - 1) {
      Serial.print(" | ");
    }
  }
  Serial.println();

  delay(200); // Tạm dừng 200ms để dễ đọc trên Serial Monitor
}