#include "WiFiS3.h"

// ================= WIFI =================
char ssid[] = "BuggyNetworkW10";
char pass[] = "MyS3cretToKn0w";

WiFiServer server(5200);

// ================= MOTOR PINS =================
const int enA = 9;
const int in1 = 8;
const int in2 = 7;

const int enB = 3;
const int in3 = 5;
const int in4 = 4;

// ================= ULTRASONIC =================
const int trigPin = 2;
const int echoPin = 6;

// ================= ENCODERS / CHIP PINS =================
// Using digital pins
const int directEncoderPin = 14;

const int latchPin4021 = 12;
const int clockPin4021 = 11;
const int dataPin4021  = 10;
const int reset4040Pin = 0;  

// ================= VARIABLES =================
int baseSpeed = 105;
int turnSpeed = 100;

long duration;
float obstacleDistance;

// wheel constants
const float wheelCircumference = 20.4;
const float ticksPerRev = 8.0;
const float cmPerTick = wheelCircumference / ticksPerRev;

// buggy geometry
const float trackWidth = 14.0;
const float turn90Ticks = (PI * trackWidth / 4.0) / cmPerTick;

// motor correction
float leftScalar  = 1.10;   // increase if left wheel is weaker
float rightScalar = 1.00;
float k = 8.0;              // proportional correction gain

// encoder tracking
volatile unsigned long directTicks = 0;
byte prev4021 = 0;
unsigned long chipTicks = 0;

// ================= SETUP =================
void setup() {
  WiFi.beginAP(ssid, pass);
  server.begin();

  pinMode(enA, OUTPUT);
  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);

  pinMode(enB, OUTPUT);
  pinMode(in3, OUTPUT);
  pinMode(in4, OUTPUT);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  pinMode(directEncoderPin, INPUT_PULLUP);
  pinMode(latchPin4021, OUTPUT);
  pinMode(clockPin4021, OUTPUT);
  pinMode(dataPin4021, INPUT);
  pinMode(reset4040Pin, OUTPUT);

  digitalWrite(latchPin4021, LOW);
  digitalWrite(clockPin4021, LOW);

  attachInterrupt(digitalPinToInterrupt(directEncoderPin), countTick, CHANGE);

  reset4040();
  prev4021 = read4021();

  stopMotors();
}

// ================= MAIN LOOP =================
void loop() {
  WiFiClient client = server.available();

  if (client && client.connected()) {
    if (client.available()) {
      String msg = client.readStringUntil('\n');
      msg.trim();

      //processing

      if (msg.startsWith("F")) {
        float dist = msg.substring(1).toFloat();
        moveForward(dist);
      }
      else if (msg == "L90") {
        turnLeft90();
      }
      else if (msg == "R90") {
        turnRight90();
      }

      
    }
  }
}

//  MOTOR FUNCTIONS 
void stopMotors() {
  analogWrite(enA, 0);
  analogWrite(enB, 0);

  digitalWrite(in1, LOW);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, LOW);
}

void driveForwardCorrected() {
  unsigned long leftCount = directTicks;
  unsigned long rightCount = chipTicks;

  long error = leftCount - rightCount;
  int correction = (int)(k * error);

  int leftPWM = constrain((int)(baseSpeed * leftScalar) - correction, 90, 255);
  int rightPWM = constrain((int)(baseSpeed * rightScalar) + correction, 90, 255);

  analogWrite(enA, leftPWM);
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);

  analogWrite(enB, rightPWM);
  digitalWrite(in3, HIGH);
  digitalWrite(in4, LOW);
}

void turnLeft() {
  int leftPWM = constrain((int)(turnSpeed * leftScalar), 90, 255);
  int rightPWM = constrain((int)(baseSpeed * rightScalar), 90, 255);

  analogWrite(enA, leftPWM);
  digitalWrite(in1, LOW);
  digitalWrite(in2, HIGH);

  analogWrite(enB, rightPWM);
  digitalWrite(in3, HIGH);
  digitalWrite(in4, LOW);
}

void turnRight() {
  int leftPWM = constrain((int)(baseSpeed * leftScalar), 90, 255);
  int rightPWM = constrain((int)(turnSpeed * rightScalar), 90, 255);

  analogWrite(enA, leftPWM);
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);

  analogWrite(enB, rightPWM);
  digitalWrite(in3, LOW);
  digitalWrite(in4, HIGH);
}

// ================= ULTRASONIC =================
float readUltrasonic() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  duration = pulseIn(echoPin, HIGH, 25000);
  if (duration == 0) {
    return -1;
  }

  return (duration * 0.0343) / 2.0;
}

// ================= ENCODER FUNCTIONS =================
void countTick() {
  directTicks++;
}

void reset4040() {
  digitalWrite(reset4040Pin, HIGH);
  delayMicroseconds(20);
  digitalWrite(reset4040Pin, LOW);
  delayMicroseconds(20);
}

byte read4021() {
  digitalWrite(latchPin4021, HIGH);
  delayMicroseconds(20);
  digitalWrite(latchPin4021, LOW);

  return shiftIn(dataPin4021, clockPin4021, LSBFIRST);
}

void updateChipTicks() {
  byte currentVal = read4021();
  int diff = currentVal - prev4021;

  if (diff < 0) {
    diff += 256;
  }

  chipTicks += diff;
  prev4021 = currentVal;
}

void resetEncoders() {
  noInterrupts();
  directTicks = 0;
  interrupts();

  chipTicks = 0;
  reset4040();
  prev4021 = read4021();
}

// ================= MOVEMENT FUNCTIONS =================
void moveForward(float targetCm) {
  resetEncoders();

  while (true) {
    updateChipTicks();

    float obstacle = readUltrasonic();
    if (obstacle > 0 && obstacle < 20) {
      stopMotors();
      return;
    }

    float avgTicks = (directTicks + chipTicks) / 2.0;
    float dist = avgTicks * cmPerTick;

    if (dist >= targetCm) {
      break;
    }

    driveForwardCorrected();
  }

  stopMotors();
  delay(200);
}

void turnLeft90() {
  resetEncoders();

  while (true) {
    updateChipTicks();

    float avgTicks = (directTicks + chipTicks) / 2.0;

    if (avgTicks >= turn90Ticks) {
      break;
    }

    turnLeft();
  }

  stopMotors();
  delay(200);
}

void turnRight90() {
  resetEncoders();

  while (true) {
    updateChipTicks();

    float avgTicks = (directTicks + chipTicks) / 2.0;

    if (avgTicks >= turn90Ticks) {
      break;
    }

    turnRight();
  }

  stopMotors();
  delay(200);
}
