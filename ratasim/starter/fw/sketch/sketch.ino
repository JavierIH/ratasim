// An Arduino sketch on the starter robot: a left wall follower, cell by cell, as example/main.c is, on an Uno's or a
// Nano's pins: a TB6612, encoders on interrupts, four Sharp GP2Y0A51 and an MPU-6050. wiring.h tells the simulator what
// is on each pin; the sketch is the robot's own, as the Arduino IDE compiles it.
//
//   ratasim starter --fw sketch --maze stairs
#include <Wire.h>

const byte PWM_L = 5, IN1_L = 7, IN2_L = 8, PWM_R = 6, IN1_R = 9, IN2_R = 10;
const byte ENC_LA = 2, ENC_LB = 4, ENC_RA = 3, ENC_RB = 11;
const byte BUTTON = 12;
const byte SHARP_FL = A0, SHARP_SL = A1, SHARP_SR = A2, SHARP_FR = A3;
const int MPU = 0x68;

const float CELL_MM = 180;
const float MM_PER_COUNT = 0.15674;     // channel A's edges: two of the four of a period
const int SIDE_MM = 71, FRONT_MM = 55;  // the walls' readings in the middle of a cell
const int WALL_SIDE_MM = 110, WALL_FRONT_MM = 140;      // nearer: a wall
const int CRUISE = 90;                  // of analogWrite's 255

volatile long countL = 0, countR = 0;
float heading = 0, target = 0;          // deg, positive to the left
float gyroZero = 0;
unsigned long lastGyro = 0;

void encoderL() { countL += digitalRead(ENC_LA) != digitalRead(ENC_LB) ? 1 : -1; }
void encoderR() { countR += digitalRead(ENC_RA) != digitalRead(ENC_RB) ? 1 : -1; }

float travelled() {
  noInterrupts();
  const long sum = countL + countR;
  interrupts();
  return sum * MM_PER_COUNT / 2;
}

void motor(byte pwm, byte in1, byte in2, int duty) {
  digitalWrite(in1, duty > 0);
  digitalWrite(in2, duty < 0);
  analogWrite(pwm, min(abs(duty), 255));
}
void motors(int left, int right) {
  motor(PWM_L, IN1_L, IN2_L, left);
  motor(PWM_R, IN1_R, IN2_R, right);
}

void mpuWrite(byte reg, byte value) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}
float gyroRate() {                      // deg/s about its z axis
  Wire.beginTransmission(MPU);
  Wire.write(0x47);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, 2);
  const int raw = Wire.read() << 8 | Wire.read();
  return raw / 16.4;                    // +-2000 deg/s
}
void updateHeading() {
  const unsigned long now = micros();
  heading += (gyroRate() - gyroZero) * (now - lastGyro) * 1e-6;
  lastGyro = now;
}

int distance(byte pin) {                // a Sharp's voltage to mm
  const float volts = analogRead(pin) * 5.0 / 1023;
  return volts < 0.25 ? 300 : 10 * (6.46 / volts - 1.15);
}
int front() { return (distance(SHARP_FL) + distance(SHARP_FR)) / 2; }

void stopFor(int ms) {
  motors(0, 0);
  for (const unsigned long t0 = millis(); millis() - t0 < (unsigned long)ms;) updateHeading();
}

void forward(float mm) {
  const float from = travelled();
  float d;
  while ((d = travelled() - from) < mm && front() > FRONT_MM) {
    updateHeading();
    float speed = CRUISE;
    if (d < 40) speed = 38 + (CRUISE - 38) * d / 40;
    if (mm - d < 50) speed = 32 + (CRUISE - 32) * (mm - d) / 50;
    float steer = 3 * (target - heading);
    const int left = distance(SHARP_SL), right = distance(SHARP_SR);
    if (left < WALL_SIDE_MM && right < WALL_SIDE_MM) steer += 0.4 * (left - right);
    else if (left < WALL_SIDE_MM) steer += 0.8 * (left - SIDE_MM);
    else if (right < WALL_SIDE_MM) steer -= 0.8 * (right - SIDE_MM);
    motors(speed - steer, speed + steer);
  }
  stopFor(150);
}

// The front wall at FRONT_MM (the middle of the cell) and square to it, by its two front sensors, 55 mm apart: their
// difference in mm is about its angle in degrees. What its gyro has drifted ends here.
void alignFront() {
  int still = 0;
  for (const unsigned long t0 = millis(); millis() - t0 < 700 && still < 40;) {
    const int left = distance(SHARP_FL), right = distance(SHARP_FR);
    const int error = (left + right) / 2 - FRONT_MM, duty = constrain(2 * error, -50, 50);
    const float steer = 3 * constrain(right - left, -10, 10);
    still = abs(error) <= 1 && abs(right - left) <= 1 ? still + 1 : 0;
    motors(duty - steer, duty + steer);
  }
  lastGyro = micros();
  heading = target;
  stopFor(50);
}

void turn(float degrees) {              // in place, positive to the left
  target += degrees;
  for (int still = 0; still < 60;) {
    updateHeading();
    const float error = target - heading;
    float duty = constrain(4.5 * error, -90, 90);
    if (abs(duty) < 23 && abs(error) > 0.5) duty = duty < 0 ? -23 : 23;
    still = abs(error) < 1 ? still + 1 : 0;
    motors(-duty, duty);
  }
  stopFor(100);
}

void setup() {
  Serial.begin(115200);
  for (byte pin : {PWM_L, IN1_L, IN2_L, PWM_R, IN1_R, IN2_R, (byte)LED_BUILTIN}) pinMode(pin, OUTPUT);
  pinMode(BUTTON, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_LA), encoderL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_RA), encoderR, CHANGE);
  Wire.begin();
  Wire.setClock(400000);
  mpuWrite(0x6B, 0);                    // awake
  mpuWrite(0x1B, 0x18);                 // +-2000 deg/s
  Serial.println(F("wall follower: press its button"));
  while (digitalRead(BUTTON) == HIGH) delay(10);
  while (digitalRead(BUTTON) == LOW) delay(10);
  digitalWrite(LED_BUILTIN, HIGH);
  delay(1000);
  for (int i = 0; i < 200; i++) gyroZero += gyroRate() / 200;
  lastGyro = micros();
  Serial.println(F("go"));
}

void loop() {
  static int cells = 0;
  const bool left = distance(SHARP_SL) < WALL_SIDE_MM, right = distance(SHARP_SR) < WALL_SIDE_MM;
  const bool ahead = front() < WALL_FRONT_MM;
  Serial.print(millis());
  Serial.print(F(" ms cell "));
  Serial.print(++cells);
  Serial.println(!left ? F(": left") : !ahead ? F(": ahead") : !right ? F(": right") : F(": back"));
  if (ahead) alignFront();
  if (!left) turn(90);
  else if (ahead && !right) turn(-90);
  else if (ahead) turn(180);
  forward(CELL_MM);
}
