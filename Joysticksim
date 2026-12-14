#include <Wire.h>
#include <Adafruit_MPU6050.h>

Adafruit_MPU6050 mpu;
const int JOY_Y = 1, JOY_X = 2, JOY_SW = 14;
const int LED_L = 4, LED_R = 5;

void setup() {
  Serial.begin(115200);
  Wire.begin(8, 9);                 // SDA, SCL
  if (!mpu.begin()) Serial.println("MPU6050 not found");
  pinMode(JOY_SW, INPUT_PULLUP);
  ledcAttach(LED_L, 20000, 8);      // 20 kHz, 8-bit PWM (ESP32 core 3.x)
  ledcAttach(LED_R, 20000, 8);
}

void loop() {
  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);
  float tilt = atan2(a.acceleration.x, a.acceleration.z) * 180 / PI;

  int fwd  = map(analogRead(JOY_Y), 0, 4095, -255, 255);
  int turn = map(analogRead(JOY_X), 0, 4095, -255, 255);

  int left  = constrain(fwd + turn, -255, 255);
  int right = constrain(fwd - turn, -255, 255);
  ledcWrite(LED_L, abs(left));      // brightness = motor speed
  ledcWrite(LED_R, abs(right));

  Serial.printf("tilt %.1f  L %d  R %d\n", tilt, left, right);
  delay(10);
}
