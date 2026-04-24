#include <Arduino.h>
#include <Servo.h>

// ============================================================
// Robot program for AE Challenge 2026 (Arduino UNO)
// Missions:
// 1) START -> CP1: logic gate bit placement
// 2) CP1 -> CP2: maze pickup and carry core block
// 3) CP2 -> FINISH: fully automatic, place core block into finish slot
//
// NOTE:
// - All pin assignments and timing constants below are meant to be tuned
//   on your actual robot before competition.
// - This version is automatic-only (no manual control commands).
// ============================================================

// --------------------------- Pins ---------------------------
// Motor driver (L298N/TB6612 style, PWM + direction)
const uint8_t PIN_MOTOR_L_PWM = 5;
const uint8_t PIN_MOTOR_L_IN1 = 8;
const uint8_t PIN_MOTOR_L_IN2 = 7;

const uint8_t PIN_MOTOR_R_PWM = 6;
const uint8_t PIN_MOTOR_R_IN1 = 4;
const uint8_t PIN_MOTOR_R_IN2 = 3;

// 5-channel analog line sensors: left -> right
const uint8_t PIN_LINE[5] = {A0, A1, A2, A3, A4};

// Optional start button (active LOW)
const uint8_t PIN_START_BUTTON = 2;

// Servo gripper + arm
const uint8_t PIN_SERVO_CLAW = 9;
const uint8_t PIN_SERVO_ARM = 10;

// ------------------------ Servo setup ------------------------
Servo servoClaw;
Servo servoArm;

const int CLAW_OPEN_ANGLE = 110;
const int CLAW_CLOSE_ANGLE = 58;

const int ARM_UP_ANGLE = 35;
const int ARM_DOWN_ANGLE = 120;
const int ARM_CARRY_ANGLE = 65;

// ---------------------- Drive tuning -------------------------
int BASE_SPEED = 120;       // 0..255
int TURN_SPEED = 110;
int MAX_SPEED = 180;

float KP = 22.0f;
float KD = 16.0f;

// Sensor calibration / threshold
int sensorMin[5] = {1023, 1023, 1023, 1023, 1023};
int sensorMax[5] = {0, 0, 0, 0, 0};
int sensorVal[5] = {0, 0, 0, 0, 0};
int sensorBin[5] = {0, 0, 0, 0, 0};

// Dynamic threshold from calibration
int sensorThr[5] = {512, 512, 512, 512, 512};

// If your sensor outputs inverted colors, flip this to true.
bool invertLineColor = false;

// --------------------- Mission states ------------------------
enum RunMode {
  MODE_IDLE,
  MODE_AUTO
};

enum MissionState {
  ST_WAIT_START,
  ST_M1_TO_LOGIC,
  ST_M1_SOLVE_LOGIC,
  ST_M1_TO_CP1,
  ST_M2_TO_CORE,
  ST_M2_PICK_CORE,
  ST_M2_TO_CP2,
  ST_M3_TO_FINISH,
  ST_M3_DROP_CORE,
  ST_DONE
};

RunMode runMode = MODE_IDLE;
MissionState mission = ST_WAIT_START;

// Output targets for logic gates (received before run)
// Example command: OUT 1 0 1
int targetAND = 1;
int targetOR = 0;
int targetXOR = 1;

// -------------------- Route definition -----------------------
// Route script for intersections.
// 'L' left, 'R' right, 'S' straight, 'U' u-turn, 'P' pickup, 'D' drop, 'C' checkpoint marker

const char ROUTE_M1_TO_LOGIC[] = {'S', 'L', 'S'};
const uint8_t ROUTE_M1_TO_LOGIC_LEN = sizeof(ROUTE_M1_TO_LOGIC);

const char ROUTE_M1_TO_CP1[] = {'R', 'S', 'C'};
const uint8_t ROUTE_M1_TO_CP1_LEN = sizeof(ROUTE_M1_TO_CP1);

const char ROUTE_M2_TO_CORE[] = {'S', 'L', 'S', 'R', 'P'};
const uint8_t ROUTE_M2_TO_CORE_LEN = sizeof(ROUTE_M2_TO_CORE);

const char ROUTE_M2_TO_CP2[] = {'U', 'S', 'R', 'S', 'C'};
const uint8_t ROUTE_M2_TO_CP2_LEN = sizeof(ROUTE_M2_TO_CP2);

const char ROUTE_M3_TO_FINISH[] = {'S', 'L', 'S', 'R', 'S', 'D'};
const uint8_t ROUTE_M3_TO_FINISH_LEN = sizeof(ROUTE_M3_TO_FINISH);

uint8_t routeIndex = 0;

// ------------------- Runtime helpers -------------------------
long lastFollowError = 0;
unsigned long stateEnterMs = 0;

// -------------------------------------------------------------
// Basic hardware control
// -------------------------------------------------------------
void setMotorRaw(int pwmPin, int in1, int in2, int speedVal) {
  speedVal = constrain(speedVal, -255, 255);
  if (speedVal >= 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    analogWrite(pwmPin, speedVal);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    analogWrite(pwmPin, -speedVal);
  }
}

void setDrive(int left, int right) {
  left = constrain(left, -MAX_SPEED, MAX_SPEED);
  right = constrain(right, -MAX_SPEED, MAX_SPEED);
  setMotorRaw(PIN_MOTOR_L_PWM, PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, left);
  setMotorRaw(PIN_MOTOR_R_PWM, PIN_MOTOR_R_IN1, PIN_MOTOR_R_IN2, right);
}

void stopDrive() {
  setDrive(0, 0);
}

// -------------------------------------------------------------
// Sensors
// -------------------------------------------------------------
void readLineSensors() {
  for (int i = 0; i < 5; i++) {
    sensorVal[i] = analogRead(PIN_LINE[i]);
    bool onLine = sensorVal[i] < sensorThr[i];
    if (invertLineColor) {
      onLine = !onLine;
    }
    sensorBin[i] = onLine ? 1 : 0;
  }
}

void calibrateSensors(unsigned long ms = 2500) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    // Slowly oscillate to sample both line and background.
    int phase = ((millis() - t0) / 250) % 2;
    if (phase == 0) setDrive(80, -80);
    else setDrive(-80, 80);

    for (int i = 0; i < 5; i++) {
      int v = analogRead(PIN_LINE[i]);
      if (v < sensorMin[i]) sensorMin[i] = v;
      if (v > sensorMax[i]) sensorMax[i] = v;
    }
  }
  stopDrive();

  for (int i = 0; i < 5; i++) {
    sensorThr[i] = (sensorMin[i] + sensorMax[i]) / 2;
  }
}

bool isIntersection() {
  // Wide line / branch detection.
  int sum = sensorBin[0] + sensorBin[1] + sensorBin[2] + sensorBin[3] + sensorBin[4];
  bool sides = sensorBin[0] || sensorBin[4];
  return (sum >= 4) || (sum >= 3 && sides);
}

bool isLineLost() {
  int sum = sensorBin[0] + sensorBin[1] + sensorBin[2] + sensorBin[3] + sensorBin[4];
  return (sum == 0);
}

long lineErrorWeighted() {
  // Weights from left to right.
  const int w[5] = {-200, -100, 0, 100, 200};
  long num = 0;
  long den = 0;
  for (int i = 0; i < 5; i++) {
    if (sensorBin[i]) {
      num += w[i];
      den += 1;
    }
  }
  if (den == 0) return lastFollowError;
  return num / den;
}

void followLinePID() {
  readLineSensors();

  long err = lineErrorWeighted();
  long dErr = err - lastFollowError;
  lastFollowError = err;

  float corr = KP * (float)err + KD * (float)dErr;
  int left = (int)(BASE_SPEED - corr);
  int right = (int)(BASE_SPEED + corr);

  setDrive(left, right);
}

// -------------------------------------------------------------
// Motion primitives
// -------------------------------------------------------------
void driveForMs(int left, int right, unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    setDrive(left, right);
  }
  stopDrive();
}

void turnLeft90() {
  // Rotate until center sees line again.
  setDrive(-TURN_SPEED, TURN_SPEED);
  unsigned long t0 = millis();
  while (millis() - t0 < 700) {
    readLineSensors();
    if (sensorBin[2]) break;
  }
  stopDrive();
}

void turnRight90() {
  setDrive(TURN_SPEED, -TURN_SPEED);
  unsigned long t0 = millis();
  while (millis() - t0 < 700) {
    readLineSensors();
    if (sensorBin[2]) break;
  }
  stopDrive();
}

void turnAround() {
  setDrive(TURN_SPEED, -TURN_SPEED);
  unsigned long t0 = millis();
  while (millis() - t0 < 1300) {
    readLineSensors();
    if (sensorBin[2] && (millis() - t0 > 350)) break;
  }
  stopDrive();
}

void goStraightCross() {
  // Cross intersection and re-acquire line.
  driveForMs(BASE_SPEED, BASE_SPEED, 180);
}

void doRouteStep(char act) {
  if (act == 'L') {
    turnLeft90();
    goStraightCross();
  } else if (act == 'R') {
    turnRight90();
    goStraightCross();
  } else if (act == 'S') {
    goStraightCross();
  } else if (act == 'U') {
    turnAround();
    goStraightCross();
  }
}

// -------------------------------------------------------------
// Manipulator actions
// -------------------------------------------------------------
void clawOpen() {
  servoClaw.write(CLAW_OPEN_ANGLE);
  delay(220);
}

void clawClose() {
  servoClaw.write(CLAW_CLOSE_ANGLE);
  delay(220);
}

void armUp() {
  servoArm.write(ARM_UP_ANGLE);
  delay(250);
}

void armDown() {
  servoArm.write(ARM_DOWN_ANGLE);
  delay(280);
}

void armCarry() {
  servoArm.write(ARM_CARRY_ANGLE);
  delay(220);
}

void pickupBlock() {
  armDown();
  clawOpen();
  delay(100);
  clawClose();
  delay(120);
  armCarry();
}

void dropBlock() {
  armDown();
  delay(80);
  clawOpen();
  delay(120);
  armUp();
}

// -------------------------------------------------------------
// Logic solver for Mission 1
// -------------------------------------------------------------
struct BitPair {
  uint8_t a;
  uint8_t b;
};

BitPair solveAndTarget(int outVal) {
  if (outVal) return {1, 1};
  return {0, 0};
}

BitPair solveOrTarget(int outVal) {
  if (outVal) return {1, 0};
  return {0, 0};
}

BitPair solveXorTarget(int outVal) {
  if (outVal) return {1, 0};
  return {0, 0};
}

void placeBitsForGate(const char* gateName, BitPair bits) {
  // Placeholder sequence. Tune movement timing according to your mechanism.
  Serial.print(F("[M1] Place gate "));
  Serial.print(gateName);
  Serial.print(F(" <- ("));
  Serial.print(bits.a);
  Serial.print(F(","));
  Serial.print(bits.b);
  Serial.println(F(")"));

  // Pickup first bit from bit-stock area and place to input A.
  pickupBlock();
  driveForMs(90, 90, 260);
  dropBlock();
  driveForMs(-90, -90, 220);

  // Pickup second bit and place to input B.
  pickupBlock();
  driveForMs(90, 90, 300);
  dropBlock();
  driveForMs(-90, -90, 260);
}

void solveMission1Logic() {
  BitPair andBits = solveAndTarget(targetAND);
  BitPair orBits = solveOrTarget(targetOR);
  BitPair xorBits = solveXorTarget(targetXOR);

  placeBitsForGate("AND", andBits);
  placeBitsForGate("OR", orBits);
  placeBitsForGate("XOR", xorBits);
}

// -------------------------------------------------------------
// Route follower with scripted intersections
// -------------------------------------------------------------
bool runRouteScript(const char* route, uint8_t routeLen) {
  // Returns true when route completed.
  followLinePID();

  if (isIntersection()) {
    // Debounce intersection detection.
    delay(35);
    readLineSensors();
    if (!isIntersection()) return false;

    if (routeIndex < routeLen) {
      char act = route[routeIndex];
      routeIndex++;

      if (act == 'P') {
        stopDrive();
        pickupBlock();
      } else if (act == 'D') {
        stopDrive();
        dropBlock();
      } else if (act == 'C') {
        // Checkpoint marker: pass through slowly.
        driveForMs(80, 80, 250);
      } else {
        doRouteStep(act);
      }
    }
  } else if (isLineLost()) {
    // Recover using last direction of error.
    if (lastFollowError >= 0) setDrive(90, -90);
    else setDrive(-90, 90);
  }

  return (routeIndex >= routeLen);
}

void enterState(MissionState s) {
  mission = s;
  stateEnterMs = millis();
  routeIndex = 0;

  Serial.print(F("[STATE] -> "));
  Serial.println((int)mission);
}

// -------------------------------------------------------------
// Serial command parser
// -------------------------------------------------------------
void printHelp() {
  Serial.println(F("Commands:"));
  Serial.println(F("  AUTO                 : start full automatic run"));
  Serial.println(F("  OUT a o x            : set target outputs for AND/OR/XOR"));
  Serial.println(F("  CAL                  : sensor calibration"));
  Serial.println(F("  RESET                : reset mission to wait start"));
}

void processSerialCommands() {
  if (!Serial.available()) return;

  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  if (line.equalsIgnoreCase("HELP")) {
    printHelp();
    return;
  }

  if (line.equalsIgnoreCase("AUTO")) {
    runMode = MODE_AUTO;
    enterState(ST_M1_TO_LOGIC);
    return;
  }

  if (line.startsWith("OUT")) {
    int a, o, x;
    if (sscanf(line.c_str(), "OUT %d %d %d", &a, &o, &x) == 3) {
      targetAND = (a != 0);
      targetOR = (o != 0);
      targetXOR = (x != 0);
      Serial.print(F("Targets set: AND="));
      Serial.print(targetAND);
      Serial.print(F(" OR="));
      Serial.print(targetOR);
      Serial.print(F(" XOR="));
      Serial.println(targetXOR);
    } else {
      Serial.println(F("Usage: OUT <and> <or> <xor>"));
    }
    return;
  }

  if (line.equalsIgnoreCase("CAL")) {
    Serial.println(F("Calibrating sensors..."));
    calibrateSensors();
    Serial.println(F("Calibration done."));
    return;
  }

  if (line.equalsIgnoreCase("RESET")) {
    runMode = MODE_IDLE;
    enterState(ST_WAIT_START);
    stopDrive();
    return;
  }
}

// -------------------------------------------------------------
// Main mission runner
// -------------------------------------------------------------
void runAutoMission() {
  switch (mission) {
    case ST_WAIT_START:
      stopDrive();
      break;

    case ST_M1_TO_LOGIC:
      if (runRouteScript(ROUTE_M1_TO_LOGIC, ROUTE_M1_TO_LOGIC_LEN)) {
        stopDrive();
        enterState(ST_M1_SOLVE_LOGIC);
      }
      break;

    case ST_M1_SOLVE_LOGIC:
      solveMission1Logic();
      enterState(ST_M1_TO_CP1);
      break;

    case ST_M1_TO_CP1:
      if (runRouteScript(ROUTE_M1_TO_CP1, ROUTE_M1_TO_CP1_LEN)) {
        stopDrive();
        enterState(ST_M2_TO_CORE);
      }
      break;

    case ST_M2_TO_CORE:
      if (runRouteScript(ROUTE_M2_TO_CORE, ROUTE_M2_TO_CORE_LEN)) {
        stopDrive();
        enterState(ST_M2_PICK_CORE);
      }
      break;

    case ST_M2_PICK_CORE:
      pickupBlock();
      enterState(ST_M2_TO_CP2);
      break;

    case ST_M2_TO_CP2:
      if (runRouteScript(ROUTE_M2_TO_CP2, ROUTE_M2_TO_CP2_LEN)) {
        stopDrive();
        // Mission 3 must be fully automatic.
        runMode = MODE_AUTO;
        enterState(ST_M3_TO_FINISH);
      }
      break;

    case ST_M3_TO_FINISH:
      if (runRouteScript(ROUTE_M3_TO_FINISH, ROUTE_M3_TO_FINISH_LEN)) {
        stopDrive();
        enterState(ST_M3_DROP_CORE);
      }
      break;

    case ST_M3_DROP_CORE:
      dropBlock();
      enterState(ST_DONE);
      break;

    case ST_DONE:
      stopDrive();
      break;
  }
}

void setup() {
  pinMode(PIN_MOTOR_L_IN1, OUTPUT);
  pinMode(PIN_MOTOR_L_IN2, OUTPUT);
  pinMode(PIN_MOTOR_R_IN1, OUTPUT);
  pinMode(PIN_MOTOR_R_IN2, OUTPUT);
  pinMode(PIN_MOTOR_L_PWM, OUTPUT);
  pinMode(PIN_MOTOR_R_PWM, OUTPUT);

  pinMode(PIN_START_BUTTON, INPUT_PULLUP);

  Serial.begin(115200);
  delay(200);
  Serial.println(F("AE Challenge Robot Booting..."));

  servoClaw.attach(PIN_SERVO_CLAW);
  servoArm.attach(PIN_SERVO_ARM);
  clawOpen();
  armUp();

  calibrateSensors();

  runMode = MODE_IDLE;
  enterState(ST_WAIT_START);
  printHelp();
}

void loop() {
  processSerialCommands();

  // Hardware start button also starts auto run.
  if (mission == ST_WAIT_START && digitalRead(PIN_START_BUTTON) == LOW) {
    delay(30);
    if (digitalRead(PIN_START_BUTTON) == LOW) {
      runMode = MODE_AUTO;
      enterState(ST_M1_TO_LOGIC);
    }
  }

  if (runMode == MODE_AUTO) {
    runAutoMission();
  } else {
    stopDrive();
  }
}