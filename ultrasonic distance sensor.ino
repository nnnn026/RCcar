const int TRIG_PIN = 9;
const int ECHO_PIN = 10;
const int TRIG_PIN2 = 5;
const int ECHO_PIN2 = 6;

void setup() {
  Serial.begin(9600);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(TRIG_PIN2, OUTPUT);
  pinMode(ECHO_PIN2, INPUT);
}

// 거리(cm) 측정, 실패 시 -1
float measure(int trig, int echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  unsigned long duration = pulseIn(echo, HIGH, 30000);
  if (duration == 0) return -1;
  return duration * 0.034 / 2.0;
}

void loop() {
  float d1 = measure(TRIG_PIN, ECHO_PIN);
  delay(50);                       // 신호 간섭 방지
  float d2 = measure(TRIG_PIN2, ECHO_PIN2);

  Serial.print(d1, 1);
  Serial.print(",");
  Serial.println(d2, 1);           // 예: 12.3,45.6
  delay(100);
}
