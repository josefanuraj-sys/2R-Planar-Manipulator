
#include <PinChangeInterrupt.h>
#include <math.h>

// -------------------- Link lengths --------------------
float L1 = 100.0;   // change to your actual link 1 length
float L2 = 100.0;   // change to your actual link 2 length

// -------------------- Encoder pins --------------------
const int pinA2 = 2;
const int pinB2 = 3;
const int pinA = 9;
const int pinB = 8;

// -------------------- Motor pins --------------------
const int EN1  = 10;
const int IN1A = 11;
const int IN1B = 12;
const int EN2  = 5;
const int IN2A = 6;
const int IN2B = 7;

// -------------------- Homing switches --------------------
const int homeSwitch1 = 13;
const int homeSwitch2 = 4;

// -------------------- Encoder variables --------------------
volatile long encoder_position = 0;
volatile long encoder_position2 = 0;

volatile float deg = 0;
volatile float deg2 = 0;

bool prevA = 0;
bool prevB = 0;
bool prevA2 = 0;
bool prevB2 = 0;

// -------------------- Homing --------------------
bool homed1 = false;
bool homed2 = false;

float homeOffset1 = -190.0;
float homeOffset2 = -116.5;

// -------------------- Target angles --------------------
float target_angle1 = 0;
float target_angle2 = 0;

float start_angle1 = 0;
float start_angle2 = 0;

float desired_angle1 = 0;
float desired_angle2 = 0;

// -------------------- Trajectory --------------------
float T = 0.5;
float dt = 0.005;
float t = 0;

float a0_1, a2_1, a3_1;
float a0_2, a2_2, a3_2;

bool trajectoryRunning = false;

unsigned long prevTime = 0;

// -------------------- PID values --------------------
float Kp1 = 100;
float Ki1 = 0;
float Kd1 = 0.05;

float Kp2 = 180;
float Ki2 = 0;
float Kd2 = 1;

float error1 = 0;
float error2 = 0;

float prevError1 = 0;
float prevError2 = 0;

float integral1 = 0;
float integral2 = 0;

// -------------------- PWM settings --------------------
int minPWM1 = 150;
int minPWM2 = 110;

int maxPWM1 = 225;
int maxPWM2 = 225;

float deadband = 0.5;

float homeT = 1;
float homeDt = 0.005;

// -------------------- SETUP --------------------
void setup() {
  Serial.begin(115200);

  pinMode(pinA, INPUT);
  pinMode(pinB, INPUT);
  pinMode(pinA2, INPUT);
  pinMode(pinB2, INPUT);

  pinMode(homeSwitch1, INPUT_PULLUP);
  pinMode(homeSwitch2, INPUT_PULLUP);

  pinMode(EN1, OUTPUT);
  pinMode(IN1A, OUTPUT);
  pinMode(IN1B, OUTPUT);

  pinMode(EN2, OUTPUT);
  pinMode(IN2A, OUTPUT);
  pinMode(IN2B, OUTPUT);

  attachInterrupt(digitalPinToInterrupt(pinA2), encoderISR2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(pinB2), encoderISR2, CHANGE);

  attachPCINT(digitalPinToPCINT(pinA), encoderISR, CHANGE);
  attachPCINT(digitalPinToPCINT(pinB), encoderISR, CHANGE);

  stopJoint1();
  stopJoint2();

  Serial.println("System started");
  Serial.println("Homing both joints...");
}

// -------------------- LOOP --------------------
void loop() {
  if (!homed1) {
    homeJoint1WithOffset();
  }

  if (!homed2) {
    homeJoint2WithOffset();
  }

  readSerialXYTarget();

  if (millis() - prevTime >= 5) {
    prevTime += 5;

    if (trajectoryRunning) {
      computeTrajectory();
      t += dt;

      if (t >= T) {
        t = T;
        desired_angle1 = target_angle1;
        desired_angle2 = target_angle2;
        trajectoryRunning = false;
      }
    }

    PIDcontrolJoint1(desired_angle1);
    PIDcontrolJoint2(desired_angle2);

    Serial.print("Des1:");
    Serial.print(desired_angle1);
    Serial.print(",Act1:");
    Serial.print(deg);
    Serial.print(",Des2:");
    Serial.print(desired_angle2);
    Serial.print(",Act2:");
    Serial.println(deg2);
  }
}

// -------------------- INVERSE KINEMATICS --------------------
bool inverseKinematics(float x, float y, float &theta1_deg, float &theta2_deg) {
  float r2 = x * x + y * y;
  float r = sqrt(r2);

  if (r > (L1 + L2) || r < abs(L1 - L2)) {
    return false;
  }

  float cosTheta2 = (r2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);
  cosTheta2 = constrain(cosTheta2, -1.0, 1.0);

  float theta2 = acos(cosTheta2);

  float theta1 = atan2(y, x) - atan2(L2 * sin(theta2), L1 + L2 * cos(theta2));

  theta1_deg = theta1 * 180.0 / PI;
  theta2_deg = theta2 * 180.0 / PI;

  return true;
}

// -------------------- SERIAL INPUT X Y --------------------
void readSerialXYTarget() {
  if (Serial.available() > 0) {
    float x = Serial.parseFloat();
    float y = Serial.parseFloat();

    while (Serial.available() > 0) {
      Serial.read();
    }

    float ik_theta1 = 0;
    float ik_theta2 = 0;

    if (inverseKinematics(x, y, ik_theta1, ik_theta2)) {
      start_angle1 = deg;
      start_angle2 = deg2;

      target_angle1 = ik_theta2;
      target_angle2 = -ik_theta1;

      planTrajectory();

      Serial.print("XY Target: ");
      Serial.print(x);
      Serial.print(",");
      Serial.println(y);

      Serial.print("IK Angles: ");
      Serial.print(target_angle1);
      Serial.print(",");
      Serial.println(target_angle2);
    } 
    else {
      Serial.println("Target out of workspace");
    }
  }
}

// -------------------- HOME OFFSET TRAJECTORY JOINT 1 --------------------
void moveJoint1ToOffsetTrajectory(float offset) {
  float start = deg;
  float localT = 0;

  float a0 = start;
  float a2 = 3.0 * (offset - start) / (homeT * homeT);
  float a3 = -2.0 * (offset - start) / (homeT * homeT * homeT);

  while (localT <= homeT) {
    float setpoint = a0 + a2 * localT * localT + a3 * localT * localT * localT;
    PIDcontrolJoint1(setpoint);

    localT += homeDt;
    delay(5);
  }

  while (abs(deg - offset) > 0.8) {
    PIDcontrolJoint1(offset);
  }

  stopJoint1();
}

// -------------------- HOME OFFSET TRAJECTORY JOINT 2 --------------------
void moveJoint2ToOffsetTrajectory(float offset) {
  float start = deg2;
  float localT = 0;

  float a0 = start;
  float a2 = 3.0 * (offset - start) / (homeT * homeT);
  float a3 = -2.0 * (offset - start) / (homeT * homeT * homeT);

  while (localT <= homeT) {
    float setpoint = a0 + a2 * localT * localT + a3 * localT * localT * localT;
    PIDcontrolJoint2(setpoint);

    localT += homeDt;
    delay(5);
  }

  while (abs(deg2 - offset) > 0.8) {
    PIDcontrolJoint2(offset);
  }

  stopJoint2();
}

// -------------------- TRAJECTORY PLAN --------------------
void planTrajectory() {
  a0_1 = start_angle1;
  a2_1 = 3.0 * (target_angle1 - start_angle1) / (T * T);
  a3_1 = -2.0 * (target_angle1 - start_angle1) / (T * T * T);

  a0_2 = start_angle2;
  a2_2 = 3.0 * (target_angle2 - start_angle2) / (T * T);
  a3_2 = -2.0 * (target_angle2 - start_angle2) / (T * T * T);

  t = 0;
  trajectoryRunning = true;

  integral1 = 0;
  integral2 = 0;
  prevError1 = 0;
  prevError2 = 0;
}

// -------------------- COMPUTE TRAJECTORY --------------------
void computeTrajectory() {
  desired_angle1 = a0_1 + a2_1 * t * t + a3_1 * t * t * t;
  desired_angle2 = a0_2 + a2_2 * t * t + a3_2 * t * t * t;
}

// -------------------- HOMING JOINT 1 --------------------
void homeJoint1WithOffset() {
  Serial.println("Homing Joint 1...");

  while (digitalRead(homeSwitch1) == HIGH) {
    analogWrite(EN1, 225);
    digitalWrite(IN1A, HIGH);
    digitalWrite(IN1B, LOW);
  }

  stopJoint1();
  delay(300);

  noInterrupts();
  encoder_position = 0;
  deg = 0;
  interrupts();

  moveJoint1ToOffsetTrajectory(homeOffset1);

  stopJoint1();
  delay(300);

  noInterrupts();
  encoder_position = 0;
  deg = 0;
  interrupts();

  homed1 = true;
  Serial.println("Joint 1 homing complete. Offset is now 0 degree.");
}

// -------------------- HOMING JOINT 2 --------------------
void homeJoint2WithOffset() {
  Serial.println("Homing Joint 2...");

  while (digitalRead(homeSwitch2) == HIGH) {
    analogWrite(EN2, 222);
    digitalWrite(IN2A, HIGH);
    digitalWrite(IN2B, LOW);
    delay(10);
    analogWrite(EN2, 100);
    delay(40);
  }

  stopJoint2();
  delay(300);

  noInterrupts();
  encoder_position2 = 0;
  deg2 = 0;
  interrupts();

  moveJoint2ToOffsetTrajectory(homeOffset2);

  stopJoint2();
  delay(300);

  noInterrupts();
  encoder_position2 = 0;
  deg2 = 0;
  interrupts();

  homed2 = true;

  target_angle1 = deg;
  target_angle2 = deg2;
  desired_angle1 = deg;
  desired_angle2 = deg2;

  Serial.println("Both joints homed.");
  Serial.println("Type XY coordinates like: 120 50");
}

// -------------------- PID JOINT 1 --------------------
void PIDcontrolJoint1(float setpoint) {
  error1 = setpoint - deg;

  if (abs(error1) <= deadband) {
    stopJoint1();
    integral1 = 0;
    return;
  }

  integral1 += error1 * dt;
  float derivative1 = (error1 - prevError1) / dt;

  float output1 = Kp1 * error1 + Ki1 * integral1 + Kd1 * derivative1;

  prevError1 = error1;

  driveJoint1(output1);
}

// -------------------- PID JOINT 2 --------------------
void PIDcontrolJoint2(float setpoint) {
  error2 = setpoint - deg2;

  if (abs(error2) <= deadband) {
    stopJoint2();
    integral2 = 0;
    return;
  }

  integral2 += error2 * dt;
  float derivative2 = (error2 - prevError2) / dt;

  float output2 = Kp2 * error2 + Ki2 * integral2 + Kd2 * derivative2;

  prevError2 = error2;

  driveJoint2(output2);
}

// -------------------- DRIVE JOINT 1 --------------------
void driveJoint1(float output) {
  int pwm = constrain(abs(output), 0, maxPWM1);

  if (pwm > 0 && pwm < minPWM1) {
    pwm = minPWM1;
  }

  if (output > 0) {
    digitalWrite(IN1A, HIGH);
    digitalWrite(IN1B, LOW);
  } else {
    digitalWrite(IN1A, LOW);
    digitalWrite(IN1B, HIGH);
  }

  analogWrite(EN1, pwm);
}

// -------------------- DRIVE JOINT 2 --------------------
void driveJoint2(float output) {
  int pwm = constrain(abs(output), 0, maxPWM2);

  if (pwm > 0 && pwm < minPWM2) {
    pwm = minPWM2;
  }

  if (output > 0) {
    digitalWrite(IN2A, HIGH);
    digitalWrite(IN2B, LOW);
  } else {
    digitalWrite(IN2A, LOW);
    digitalWrite(IN2B, HIGH);
  }

  analogWrite(EN2, pwm);
}

// -------------------- STOP JOINT 1 --------------------
void stopJoint1() {
  analogWrite(EN1, 0);
  digitalWrite(IN1A, LOW);
  digitalWrite(IN1B, LOW);
}

// -------------------- STOP JOINT 2 --------------------
void stopJoint2() {
  analogWrite(EN2, 0);
  digitalWrite(IN2A, LOW);
  digitalWrite(IN2B, LOW);
}

// -------------------- ENCODER ISR JOINT 1 --------------------
void encoderISR() {
  bool currA = digitalRead(pinA);
  bool currB = digitalRead(pinB);
  bool XOR1 = prevA ^ currA;
  bool XOR2 = prevB ^ currB;
  bool OR_result = XOR1 | XOR2;

  if (OR_result) {
    if (prevA == currB) {
      encoder_position++;
    } else {
      encoder_position--;
    }

    deg = ((360.0 * encoder_position) / 48.0) / 29.0;
  }

  prevA = currA;
  prevB = currB;
}

// -------------------- ENCODER ISR JOINT 2 --------------------
void encoderISR2() {
  bool currA2 = digitalRead(pinA2);
  bool currB2 = digitalRead(pinB2);
  bool XOR1 = prevA2 ^ currA2;
  bool XOR2 = prevB2 ^ currB2;
  bool OR_result = XOR1 | XOR2;

  if (OR_result) {
    if (prevA2 == currB2) {
      encoder_position2++;
    } else {
      encoder_position2--;
    }

    deg2 = ((360.0 * encoder_position2) / 48.0) / 29.0;
  }

  prevA2 = currA2;
  prevB2 = currB2;
}