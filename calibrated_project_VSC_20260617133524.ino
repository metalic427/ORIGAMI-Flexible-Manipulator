#include <Servo.h>
#include <Wire.h>

// ======================
// MPU6050
// ======================
#define MPU_ADDR 0x68

int16_t accX, accY, accZ;

// ======================
// SERVOS
// ======================
Servo motor1;
Servo motor2;
Servo motor3;

const int m1Pin = 3;
const int m2Pin = 5;
const int m3Pin = 6;

// Inputs
const int joyXPin = A0;
const int joyYPin = A1;
const int potZPin = A2;

// Base angles
int base1 = 90;
int base2 = 90;
int base3 = 90;

// Gains (ONLY for control)
float gainXY = 0.10;
float gainZ  = 0.10;

int deadzone = 20;

// ======================
// CONTINUUM MODEL
// ======================
float L = 85.0;     // mm (arm length)
float r = 12.54;    // mm (tendon radius)

// Position
float posX = 0;
float posY = 0;
float posZ = 0;

// Servo → tendon scaling (TUNE THIS)
float k = 0.05;

// ======================
// TIMING
// ======================
unsigned long lastTime = 0;

// ======================
// SETUP
// ======================
void setup() {

  Serial.begin(9600);

  motor1.attach(m1Pin);
  motor2.attach(m2Pin);
  motor3.attach(m3Pin);

  // MPU init
  Wire.begin();
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);
}

// ======================
// LOOP
// ======================
void loop() {

  if (millis() - lastTime < 100) return;
  lastTime = millis();

  // ======================
  // 🔹 RAW INPUTS
  // ======================
  int joyX = analogRead(joyXPin);
  int joyY = analogRead(joyYPin);
  int potZ = analogRead(potZPin);

  int X = joyX - 512;
  int Y = joyY - 512;

  if (abs(X) < deadzone) X = 0;
  if (abs(Y) < deadzone) Y = 0;

  float x = X * gainXY;
  float y = Y * gainXY;
  float z = (potZ - 512) * gainZ;

  // ======================
  // 🔹 SERVO CONTROL
  // ======================
  float a1 = base1 + x - z;
  float a2 = base2 - 0.5 * x + y - z;
  float a3 = base3 - 0.5 * x - y - z;

  a1 = constrain(a1, 20, 160);
  a2 = constrain(a2, 20, 160);
  a3 = constrain(a3, 20, 160);

  motor1.write(a1);
  motor2.write(a2);
  motor3.write(a3);

  // ======================
  // 🔹 READ MPU (optional)
  // ======================
  readMPU();

  // ======================
  // 🔥 CONTINUUM KINEMATICS
  // ======================

  // Servo → tendon displacement
  float d1 = (a1 - 90) * k;
  float d2 = (a2 - 90) * k;
  float d3 = (a3 - 90) * k;

  // Curvature components
  float kx = (2.0 / (3.0 * r)) * (d1 - (d2 + d3) / 2.0);
  float ky = (2.0 / (1.732 * r)) * (d2 - d3);

  float kappa = sqrt(kx * kx + ky * ky);

  // Position calculation
  if (kappa < 0.0001) {
    posX = 0;
    posY = 0;
    posZ = L;
  } else {
    posX = (1 - cos(kappa * L)) / (kappa * kappa) * kx;
    posY = (1 - cos(kappa * L)) / (kappa * kappa) * ky;
    posZ = sin(kappa * L) / kappa;
  }

  // ======================
  // 🔹 ORIGINAL SERIAL OUTPUT
  // ======================
  Serial.print("JoyX: "); Serial.print(joyX);
  Serial.print(" JoyY: "); Serial.print(joyY);
  Serial.print(" PotZ: "); Serial.print(potZ);

  Serial.print(" | AccX: "); Serial.print(accX);
  Serial.print(" AccY: "); Serial.print(accY);
  Serial.print(" AccZ: "); Serial.print(accZ);

  Serial.print(" | M1: "); Serial.print(a1);
  Serial.print(" M2: "); Serial.print(a2);
  Serial.print(" M3: "); Serial.println(a3);

  Serial.print(" ARM_X: "); Serial.print(posX, 2);
  Serial.print(" ARM_Y: "); Serial.print(posY, 2);
  Serial.print(" ARM_Z: "); Serial.println(posZ, 2);
}

// ======================
// MPU FUNCTION
// ======================
void readMPU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 6, true);

  accX = Wire.read() << 8 | Wire.read();
  accY = Wire.read() << 8 | Wire.read();
  accZ = Wire.read() << 8 | Wire.read();
}