/*
 * ============================================================
 *  BLUETOOTH AUTONOMOUS CAR - ARDUINO CONTROLLER
 * ============================================================
 * 
 * Works with HC-05/HC-06 Bluetooth Module
 * Communication: Laptop → Bluetooth → Arduino
 * 
 * Hardware:
 *   - 4 DC Motors (L298N Driver)
 *   - HC-SR04 Ultrasonic Sensor
 *   - Servo Motor (Camera Mount)
 *   - HC-05 Bluetooth Module
 * 
 * HC-05 Wiring:
 *   VCC → 5V
 *   GND → GND
 *   TXD → RX (Pin 0)
 *   RXD → TX (Pin 1)
 * 
 *  IMPORTANT: Remove HC-05 when uploading code!
 * 
 * Commands (from Laptop via Bluetooth):
 *   F - Forward    B - Backward
 *   L - Left       R - Right      S - Stop
 *   C - Center camera
 *   < - Pan left   > - Pan right
 *   U - Report distance
 *   Y - Slow  N - Normal  X - Fast
 * 
 * ============================================================
 */

#include <Servo.h>

// ============================================================
// PIN DEFINITIONS
// ============================================================

// L298N Motor Driver
#define ENA 5
#define IN1 8
#define IN2 9
#define ENB 6
#define IN3 10
#define IN4 11

// Ultrasonic Sensor
#define TRIG_PIN 2
#define ECHO_PIN 3

// Servo
#define SERVO_PIN 4

// ============================================================
// MOTOR SPEED PROFILES
// ============================================================

// Normal
int normalSpeed_Forward = 200;
int normalSpeed_Turn = 160;
int normalSpeed_Backward = 180;

// Slow
int slowSpeed_Forward = 150;
int slowSpeed_Turn = 120;
int slowSpeed_Backward = 130;

// Fast
int fastSpeed_Forward = 255;
int fastSpeed_Turn = 200;
int fastSpeed_Backward = 220;

// Current speeds
int currentSpeed_Forward = 200;
int currentSpeed_Turn = 160;
int currentSpeed_Backward = 180;

// ============================================================
// SERVO CONFIGURATION
// ============================================================

Servo cameraServo;
int currentServoAngle = 90;
int targetServoAngle = 90;
const int SERVO_STEP = 1;
const int SERVO_DELAY = 15;
unsigned long lastServoMove = 0;

// ============================================================
// SAFETY & STATE
// ============================================================

const int EMERGENCY_DISTANCE = 18;
const int WARNING_DISTANCE = 30;

bool emergencyStop = false;
bool autonomousMode = true;
unsigned long lastDistanceCheck = 0;
const unsigned long DISTANCE_CHECK_INTERVAL = 100;

char currentCmd = 'S';  // Persistent motor command
long currentDistance = 999;

unsigned long commandCount = 0;
unsigned long emergencyStopCount = 0;
unsigned long startTime = 0;

// ============================================================
// SETUP
// ============================================================

void setup() {
  // Serial for Bluetooth (HC-05 uses hardware serial)
  Serial.begin(9600);

  // Motor pins
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // Ultrasonic pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  // Initialize servo
  cameraServo.attach(SERVO_PIN);
  cameraServo.write(currentServoAngle);

  stopMotors();

  // Startup message
  delay(1000);  // Wait for Bluetooth connection
  Serial.println();
  Serial.println("============================================================");
  Serial.println("  BLUETOOTH AUTONOMOUS CAR - ARDUINO v4.0");
  Serial.println("============================================================");
  Serial.println("Communication: HC-05 Bluetooth Module");
  Serial.println("Baud Rate: 9600");
  Serial.println("============================================================");
  Serial.println("Pin Config:");
  Serial.println("  Motors: ENA=5, IN1=8, IN2=9, ENB=6, IN3=10, IN4=11");
  Serial.println("  Ultrasonic: TRIG=2, ECHO=3");
  Serial.println("  Servo: PIN=4");
  Serial.println("  HC-05: TX→RX(0), RX→TX(1)");
  Serial.println("============================================================");
  Serial.println();

  startTime = millis();
  currentDistance = getDistance();

  Serial.print("Initial Distance: ");
  Serial.print(currentDistance);
  Serial.println(" cm");
  Serial.println();
  Serial.println("Status: READY - Waiting for Bluetooth commands...");
  Serial.println();

  // Blink LED to indicate ready
  pinMode(LED_BUILTIN, OUTPUT);
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(200);
    digitalWrite(LED_BUILTIN, LOW);
    delay(200);
  }
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {
  unsigned long currentMillis = millis();

  // TASK 1: Smooth Servo Motion
  updateServoPosition(currentMillis);

  // TASK 2: Background Distance Monitoring
  if (currentMillis - lastDistanceCheck >= DISTANCE_CHECK_INTERVAL) {
    currentDistance = getDistance();
    lastDistanceCheck = currentMillis;

    if (autonomousMode) {
      checkEmergencySafety();
    }
  }

  // TASK 3: Process Bluetooth Commands
  if (Serial.available() > 0) {
    char command = Serial.read();

    // Blink LED on command received
    digitalWrite(LED_BUILTIN, HIGH);

    if (!emergencyStop || command == 'S' || command == 'B' || command == 'C' || command == '<' || command == '>') {
      executeCommand(command);
      commandCount++;

      // Store motor commands for persistence
      if (command == 'F' || command == 'B' || command == 'L' || command == 'R' || command == 'S') {
        currentCmd = command;
      }
    } else {
      if (command == 'F' || command == 'L' || command == 'R') {
        Serial.println("!BLOCKED:EMERGENCY");
      }
    }

    digitalWrite(LED_BUILTIN, LOW);
  }

  // TASK 4: Execute Persistent Motor Command
  switch (currentCmd) {
    case 'F': moveForward(); break;
    case 'B': moveBackward(); break;
    case 'L': turnLeft(); break;
    case 'R': turnRight(); break;
    default: stopMotors(); break;
  }
}

// ============================================================
// SERVO FUNCTIONS
// ============================================================

void updateServoPosition(unsigned long currentMillis) {
  if (currentServoAngle != targetServoAngle) {
    if (currentMillis - lastServoMove >= SERVO_DELAY) {

      if (currentServoAngle < targetServoAngle) {
        currentServoAngle += SERVO_STEP;
      } else if (currentServoAngle > targetServoAngle) {
        currentServoAngle -= SERVO_STEP;
      }

      if (abs(currentServoAngle - targetServoAngle) < SERVO_STEP) {
        currentServoAngle = targetServoAngle;
      }

      currentServoAngle = constrain(currentServoAngle, 0, 180);
      cameraServo.write(currentServoAngle);
      lastServoMove = currentMillis;
    }
  }
}

void setServoTarget(int angle) {
  targetServoAngle = constrain(angle, 0, 180);
}

void setServoTargetRelative(int deltaAngle) {
  targetServoAngle = constrain(targetServoAngle + deltaAngle, 0, 180);
}

// ============================================================
// ULTRASONIC FUNCTIONS
// ============================================================

long getDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 25000);
  long distance = duration * 0.034 / 2;

  if (distance == 0 || distance > 400) {
    return 999;
  }

  return distance;
}

void checkEmergencySafety() {
  if (currentDistance < EMERGENCY_DISTANCE && currentDistance > 0) {
    if (!emergencyStop) {
      emergencyStop = true;
      emergencyStopCount++;

      Serial.println();
      Serial.println(" EMERGENCY STOP @ 18cm ");
      Serial.print("Distance: ");
      Serial.print(currentDistance);
      Serial.println(" cm");
      Serial.println();

      currentCmd = 'S';
      stopMotors();
      delay(100);

      Serial.println(" Auto-Backup: 500ms");
      currentCmd = 'B';
      moveBackward();
      delay(500);
      stopMotors();
      delay(100);

      Serial.println(" Auto-Turn: 400ms");
      currentCmd = 'R';
      turnRight();
      delay(400);
      currentCmd = 'S';
      stopMotors();

      Serial.println(" Emergency Complete");
      Serial.println();
    }
  } else if (currentDistance >= EMERGENCY_DISTANCE && currentDistance < WARNING_DISTANCE) {
    // Warning zone
  } else if (currentDistance >= WARNING_DISTANCE || currentDistance >= 999) {
    if (emergencyStop) {
      emergencyStop = false;
      Serial.println(" Clear - Emergency Released");
      Serial.println();
    }
  }
}

// ============================================================
// COMMAND EXECUTION
// ============================================================

void executeCommand(char cmd) {
  switch (cmd) {

    // MOVEMENT
    case 'F':
      break;
    case 'B':
      emergencyStop = false;
      break;
    case 'L':
      break;
    case 'R':
      break;
    case 'S':
      emergencyStop = false;
      break;

    // CAMERA SERVO (SMOOTH)
    case 'C':
      setServoTarget(90);
      Serial.println("CAM:CENTER→90°");
      break;
    case '<':
      setServoTargetRelative(-15);
      Serial.print("CAM:LEFT→");
      Serial.print(targetServoAngle);
      Serial.println("°");
      break;
    case '>':
      setServoTargetRelative(15);
      Serial.print("CAM:RIGHT→");
      Serial.print(targetServoAngle);
      Serial.println("°");
      break;
    case 'H':
      setServoTarget(0);
      Serial.println("CAM:HOME→0°");
      break;
    case 'M':
      setServoTarget(180);
      Serial.println("CAM:MAX→180°");
      break;

    // DISTANCE QUERY
    case 'U':
      Serial.print("DIST:");
      Serial.println(currentDistance);
      break;

    // SPEED MODES
    case 'X':
      currentSpeed_Forward = fastSpeed_Forward;
      currentSpeed_Turn = fastSpeed_Turn;
      currentSpeed_Backward = fastSpeed_Backward;
      Serial.println("SPEED:FAST");
      break;
    case 'Y':
      currentSpeed_Forward = slowSpeed_Forward;
      currentSpeed_Turn = slowSpeed_Turn;
      currentSpeed_Backward = slowSpeed_Backward;
      Serial.println("SPEED:SLOW");
      break;
    case 'N':
      currentSpeed_Forward = normalSpeed_Forward;
      currentSpeed_Turn = normalSpeed_Turn;
      currentSpeed_Backward = normalSpeed_Backward;
      Serial.println("SPEED:NORMAL");
      break;

    // SYSTEM
    case 'E':
      autonomousMode = true;
      Serial.println("MODE:AUTO_SAFETY_ON");
      break;
    case 'D':
      autonomousMode = false;
      emergencyStop = false;
      Serial.println("MODE:MANUAL_OVERRIDE");
      break;

    // STATUS
    case '?':
      printQuickStatus();
      break;

    // CONNECTION TEST
    case 'P':  // Ping
      Serial.println("PONG");
      break;

    default:
      break;
  }
}

// ============================================================
// MOTOR CONTROL
// ============================================================

void moveForward() {
  analogWrite(ENA, currentSpeed_Forward);
  analogWrite(ENB, currentSpeed_Forward);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void moveBackward() {
  analogWrite(ENA, currentSpeed_Backward);
  analogWrite(ENB, currentSpeed_Backward);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void turnLeft() {
  analogWrite(ENA, currentSpeed_Turn);
  analogWrite(ENB, currentSpeed_Turn);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void turnRight() {
  analogWrite(ENA, currentSpeed_Turn);
  analogWrite(ENB, currentSpeed_Turn);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void stopMotors() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

// ============================================================
// STATUS
// ============================================================

void printQuickStatus() {
  Serial.println();
  Serial.println("========== STATUS ==========");

  unsigned long runtime = (millis() - startTime) / 1000;
  Serial.print("Runtime: ");
  Serial.print(runtime);
  Serial.println("s");

  Serial.print("Distance: ");
  Serial.print(currentDistance);
  Serial.println(" cm");

  Serial.print("Camera: ");
  Serial.print(currentServoAngle);
  Serial.print("° → ");
  Serial.print(targetServoAngle);
  Serial.println("°");

  Serial.print("Motor: ");
  Serial.println(currentCmd);

  Serial.print("Emergency: ");
  Serial.println(emergencyStop ? "ACTIVE" : "Clear");

  Serial.print("Commands: ");
  Serial.println(commandCount);

  Serial.print("E-Stops: ");
  Serial.println(emergencyStopCount);

  Serial.println("============================");
  Serial.println();
}

// ============================================================
// END
// ============================================================