// Encoder wiring check: send 'G' -> motor runs at PWM 255 for 3 s,
// then prints the edges seen on channel A (pin 2) and B (pin 3) and the
// share of samples where each pin was HIGH. A working channel gives
// thousands of edges and about 50 % HIGH; a missing one gives ~0 edges.
const int EN = 9, IN1 = 8, IN2 = 7, ENC_A = 2, ENC_B = 3;
volatile unsigned long edgesA = 0, edgesB = 0;
void isrA() { edgesA++; }
void isrB() { edgesB++; }

void setup() {
  Serial.begin(115200);
  pinMode(EN, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENC_A, INPUT); pinMode(ENC_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_A), isrA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), isrB, CHANGE);
  analogWrite(EN, 0);
  Serial.println("READY");
}

void loop() {
  if (Serial.available() && Serial.read() == 'G') {
    edgesA = edgesB = 0;
    unsigned long hiA = 0, hiB = 0, n = 0;
    digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); analogWrite(EN, 255);
    unsigned long t0 = millis();
    while (millis() - t0 < 3000) { hiA += digitalRead(ENC_A); hiB += digitalRead(ENC_B); n++; }
    analogWrite(EN, 0); digitalWrite(IN1, LOW);
    Serial.print("A_edges="); Serial.print(edgesA);
    Serial.print(" B_edges="); Serial.print(edgesB);
    Serial.print(" A_high%="); Serial.print(100.0 * hiA / n, 1);
    Serial.print(" B_high%="); Serial.println(100.0 * hiB / n, 1);
  }
}
