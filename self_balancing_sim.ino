/*
  Self-Balancing Two-Wheel Robot - Simulation Firmware
  Team 49 · ESG-451 Capstone
  Board:  Espressif ESP32-S3-DevKitC-1
  Sensor: MPU-6050 IMU (GY-521 module)

  What it does (200 times per second):
    1. Read accelerometer + gyroscope over I2C
    2. Blend them into one tilt angle (complementary filter)
    3. Safety cut-off if tilt > 45 degrees
    4. Proportional control: motor speed = Kp x angle
    5. Drive the motor driver (LEDs stand in for motors in Wokwi)
*/

#include <Wire.h>

// ================= PINS (ESP32-S3-DevKitC-1) =================
const int SDA_PIN = 8,  SCL_PIN = 9;                 // MPU-6050
const int L_PWM = 4,  L_IN1 = 5,  L_IN2 = 6;         // Left motor
const int R_PWM = 7,  R_IN1 = 15, R_IN2 = 16;        // Right motor
const int STBY  = 17;                                // Driver enable
const int L_ENC_A = 10, L_ENC_B = 11;                // Left encoder
const int R_ENC_A = 12, R_ENC_B = 13;                // Right encoder

// ================= IMU =================
const uint8_t MPU = 0x68;
const float ALPHA = 0.98;                // complementary filter weight (98% gyro)
const unsigned long LOOP_US = 5000;      // 5 ms = 200 Hz
const float DT = LOOP_US / 1e6;
float angle = 0, accelAngle = 0, gyroRate = 0;

// ================= CONTROL =================
const float Kp = 8.0;                    // how hard to react per degree of tilt
const float TILT_LIMIT = 45.0;           // safety cut-off angle (FR-06)
int speed = 0;

// ================= MOTORS =================
const int PWM_FREQ = 20000;   // 20 kHz, no audible whine
const int PWM_BITS = 8;       // duty 0-255
const int DEADBAND = 30;      // lowest duty that turns a wheel (set to 0 in Wokwi to see dimming better)
volatile long leftCount = 0, rightCount = 0;

// ================= TIMING =================
unsigned long nextLoop = 0, lastPrint = 0;

// ---------- IMU functions ----------
void imuBegin() {
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  Wire.beginTransmission(MPU);
  Wire.write(0x6B); Wire.write(0);              // wake up the MPU-6050
  if (Wire.endTransmission() != 0) {
    Serial.println("MPU-6050 not found - check wiring!");
    while (true) delay(1000);
  }
  Serial.println("MPU-6050 ready");
}

void imuUpdate() {
  // Read 14 bytes: accel X,Y,Z, temp, gyro X,Y,Z
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, (uint8_t)14);
  int16_t ax = Wire.read() << 8 | Wire.read();
  int16_t ay = Wire.read() << 8 | Wire.read();
  int16_t az = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();                              // skip temperature
  int16_t gx = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read(); Wire.read(); Wire.read();    // skip gyro Y, Z

  accelAngle = atan2((float)ay, (float)az) * 180.0 / PI; // degrees
  gyroRate   = gx / 131.0;                               // deg/s

  // Complementary filter
  angle = ALPHA * (angle + gyroRate * DT) + (1 - ALPHA) * accelAngle;
}

// ---------- Motor functions ----------
void IRAM_ATTR leftISR()  { leftCount  += digitalRead(L_ENC_B) ? -1 : 1; }
void IRAM_ATTR rightISR() { rightCount += digitalRead(R_ENC_B) ? 1 : -1; }  // mirrored side

void motorsBegin() {
  int outs[] = {L_IN1, L_IN2, R_IN1, R_IN2, STBY};
  for (int p : outs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }   // start disabled
  ledcAttach(L_PWM, PWM_FREQ, PWM_BITS);
  ledcAttach(R_PWM, PWM_FREQ, PWM_BITS);

  pinMode(L_ENC_A, INPUT_PULLUP); pinMode(L_ENC_B, INPUT_PULLUP);
  pinMode(R_ENC_A, INPUT_PULLUP); pinMode(R_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(L_ENC_A), leftISR, RISING);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), rightISR, RISING);
}

void motorsEnable(bool on) { digitalWrite(STBY, on); }

// speed: -255 (full reverse) to +255 (full forward)
void setMotor(int pwmPin, int in1, int in2, int spd) {
  spd = constrain(spd, -255, 255);
  if (spd == 0) {
    digitalWrite(in1, LOW); digitalWrite(in2, LOW); ledcWrite(pwmPin, 0);
    return;
  }
  digitalWrite(in1, spd > 0);
  digitalWrite(in2, spd < 0);
  ledcWrite(pwmPin, DEADBAND + (abs(spd) * (255 - DEADBAND)) / 255);
}

void drive(int left, int right) {
  setMotor(L_PWM, L_IN1, L_IN2, left);
  setMotor(R_PWM, R_IN1, R_IN2, right);
}

// ---------- Main ----------
void setup() {
  Serial.begin(115200);
  imuBegin();
  motorsBegin();
  motorsEnable(true);
  nextLoop = micros();
}

void loop() {
  // Fixed 200 Hz loop (overflow-safe)
  if ((long)(micros() - nextLoop) < 0) return;
  nextLoop += LOOP_US;

  imuUpdate();

  // Safety cut-off, then proportional control
  if (fabs(angle) > TILT_LIMIT) {
    speed = 0;
  } else {
    speed = constrain(angle * Kp, -255, 255);
  }
  drive(speed, speed);

  // Print 20x per second
  if (millis() - lastPrint >= 50) {
    lastPrint = millis();
    Serial.printf("angle:%.1f  speed:%d  left:%ld  right:%ld\n",
                  angle, speed, leftCount, rightCount);
  }
}
