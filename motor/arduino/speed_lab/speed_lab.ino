// =====================================================================
// CIE 318 Bonus - DC motor speed control (L298N + Arduino UNO + encoder)
// One sketch for all experiments. MATLAB sends one command line, the
// sketch runs it and streams one data line every sample period.
//
// Command (comma separated, ends with '\n'):
//   mode,hi,lo,period_ms,high_ms,dir,dur_ms,Ts_ms,Kp,Ki,CPR,Tf[,bip,esign,uffHi,uffLo,iband]
//   mode = 'O' open loop : hi/lo = PWM levels (0..255) of a square wave
//   mode = 'P' PI control: hi/lo = reference speed levels [rpm, output shaft]
//   dir  = 1 forward (IN1=H, IN2=L), 0 reverse
//   Kp, Ki, CPR, Tf only used in 'P' mode (Tf = filter time constant [s], 0 = no filter)
//   bip = 1: PI output may be negative (reverse drive brakes the motor), esign = encoder sign
//   uffHi/uffLo: feedforward PWM added for the hi/lo reference (from the static map)
//   iband: the integrator only runs while |error| < iband [rpm] (0 = always)
// Data line : t_ms,ref,u,count,yf      (yf = filtered speed used by the PI)
// End line  : END   (or FAULT if the encoder stops counting in PI mode)
// Send 'S' at any time to stop.
//
// Wiring (same as Lab 3/4): ENA=9, IN1=8, IN2=7, encoder A=2, B=3
// =====================================================================

const int EN = 9, IN1 = 8, IN2 = 7, ENC_A = 2, ENC_B = 3;

volatile long count = 0;
volatile uint8_t prevAB = 0;
// x4 quadrature decoding table: index = (previous AB << 2) | new AB
const int8_t QEM[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void isrEnc() {
  uint8_t ab = (((PIND >> 2) & 1) << 1) | ((PIND >> 3) & 1);   // A = pin 2, B = pin 3
  count += QEM[(prevAB << 2) | ab];
  prevAB = ab;
}

void motor(int pwm, int dir) {
  digitalWrite(IN1, dir ? HIGH : LOW);
  digitalWrite(IN2, dir ? LOW : HIGH);
  analogWrite(EN, constrain(pwm, 0, 255));
}

void stopMotor() { analogWrite(EN, 0); digitalWrite(IN1, LOW); digitalWrite(IN2, LOW); }

long readCount() { noInterrupts(); long c = count; interrupts(); return c; }

void setup() {
  Serial.begin(115200);
  pinMode(EN, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENC_A, INPUT); pinMode(ENC_B, INPUT);       // encoder has built-in pull-ups
  prevAB = (((PIND >> 2) & 1) << 1) | ((PIND >> 3) & 1);
  attachInterrupt(digitalPinToInterrupt(ENC_A), isrEnc, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), isrEnc, CHANGE);
  stopMotor();
  Serial.println("READY");
}

void runCommand(String line) {
  float v[18]; int n = 0;
  char mode = line.charAt(0);
  int start = line.indexOf(',') + 1;
  while (start > 0 && n < 16) {
    int end = line.indexOf(',', start);
    String tok = (end < 0) ? line.substring(start) : line.substring(start, end);
    v[n++] = tok.toFloat();
    if (end < 0) break;
    start = end + 1;
  }
  if (n < 7) { Serial.println("ERR"); return; }

  float hi = v[0], lo = v[1];
  unsigned long period = v[2], highT = v[3];
  int dir = (int)v[4];
  unsigned long dur = v[5], TsMs = v[6];
  float Kp = v[7], Ki = v[8], CPR = v[9], Tf = v[10];
  int bip = (n > 11) ? (int)v[11] : 0;           // 1: u may go negative = reverse drive (active braking)
  float esign = (n > 12 && v[12] < 0) ? -1 : 1;  // encoder sign (forward counts down -> -1)
  float uMin = bip ? -255 : 0;
  float uffHi = (n > 13) ? v[13] : 0, uffLo = (n > 14) ? v[14] : 0;  // feedforward PWM for hi/lo reference
  float iband = (n > 15) ? v[15] : 0;  // integrate only when |e| < iband (0 = always)
  float Ts = TsMs / 1000.0;

  // Tustin low-pass filter 1/(Tf s + 1): yf = a*yf + b*(y + yprev)
  float a = 0, b = 1;
  if (Tf > 0) { a = (2 * Tf - Ts) / (2 * Tf + Ts); b = Ts / (2 * Tf + Ts); }

  float I = 0, yf = 0, yPrev = 0, u = 0;
  int stuck = 0;                       // samples with high PWM but no encoder counts
  int stuckMax = 500 / TsMs;           // 0.5 s -> encoder fault, stop the motor
  noInterrupts(); count = 0; interrupts();
  long cPrev = 0;
  unsigned long t0 = millis(), next = t0;

  while (millis() - t0 < dur) {
    if (Serial.available() && Serial.peek() == 'S') { Serial.read(); break; }
    if ((long)(millis() - next) < 0) continue;
    next += TsMs;
    unsigned long t = millis() - t0;
    float ref = ((t % period) < highT) ? hi : lo;

    long c = readCount();
    if (mode == 'P') {
      float y = (c - cPrev) * 60.0 / (CPR * Ts) * esign * (dir ? 1 : -1);  // rpm in the commanded direction
      if (!bip) y = fabs(y);
      yf = (Tf > 0) ? a * yf + b * (y + yPrev) : y;
      yPrev = y;
      float e = ref - yf;
      float uff = ((t % period) < highT) ? uffHi : uffLo;
      if (iband <= 0 || fabs(e) < iband)                 // conditional integration
        I = constrain(I + Ts * e, (uMin - uff) / Ki, (255.0 - uff) / Ki);  // backward Euler
                                                         // 1/s -> Ts z/(z-1), limited so uff + Ki*I stays in range
      u = constrain(uff + Kp * e + Ki * I, uMin, 255);   // PWM limits
    } else {
      u = ref;
    }
    // safety: in PI mode a lost encoder reads as zero speed and the
    // integrator would hold PWM 255 forever, so stop if nothing is counted
    if (mode == 'P' && fabs(u) > 200 && c == cPrev) stuck++; else stuck = 0;
    if (stuck > stuckMax) { stopMotor(); Serial.println("FAULT"); break; }
    cPrev = c;
    if (u >= 0) motor((int)(u + 0.5), dir);
    else        motor((int)(-u + 0.5), !dir);              // reverse drive = brake

    Serial.print(t); Serial.print(',');
    Serial.print(ref, 2); Serial.print(',');
    Serial.print(u, 2); Serial.print(',');
    Serial.print(c); Serial.print(',');
    Serial.println(yf, 2);
  }
  stopMotor();
  Serial.println("END");
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.length() > 0 && (line.charAt(0) == 'O' || line.charAt(0) == 'P')) runCommand(line);
  }
}
