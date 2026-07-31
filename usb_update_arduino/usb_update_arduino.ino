/*
 * ═══════════════════════════════════════════════════════════════════
 *  USB SERIAL AUTONOMOUS CAR - ARDUINO FINAL VERSION
 * ═══════════════════════════════════════════════════════════════════
 * 
 * Features:
 *  10Hz ultrasonic background polling
 *  18cm emergency stop (hardware safety)
 *  Smooth servo motion (1° steps @ 15ms)
 *  Persistent motors (non-blocking)
 *  4 concurrent tasks (multitasking)
 * 
 * Hardware Configuration:
 * ═══════════════════════════════════════════════════════════════════
 * L298N Motor Driver:
 *   ENA (Left Speed)     → Pin 5  (PWM)
 *   IN1 (Left Dir 1)     → Pin 8
 *   IN2 (Left Dir 2)     → Pin 9
 *   ENB (Right Speed)    → Pin 6  (PWM)
 *   IN3 (Right Dir 1)    → Pin 10
 *   IN4 (Right Dir 2)    → Pin 11
 * 
 * HC-SR04 Ultrasonic:
 *   TRIG                 → Pin 12
 *   ECHO                 → Pin 13
 * 
 * Servo Motor (Camera):
 *   Signal               → Pin 4
 * 
 * USB Connection:
 *   USB Cable            → Arduino USB Port (9600 baud)
 * ═══════════════════════════════════════════════════════════════════
 * 
 * Commands:
 * ─────────────────────────────────────────────────────────────────
 * Movement: F/B/L/R/S (Forward/Backward/Left/Right/Stop)
 * Speed: Y/N/X (Slow/Normal/Fast)
 * Camera: C/</>/ H/M (Center/Left/Right/Home/Max)
 * Query: U (Ultrasonic), P (Ping), ? (Status)
 * Safety: E/D (Enable/Disable autonomous safety)
 * ═══════════════════════════════════════════════════════════════════
 */

#include <Servo.h>

// ═══════════════════════════════════════════════════════════════════
// PIN DEFINITIONS
// ═══════════════════════════════════════════════════════════════════

// Motor Driver (L298N)
#define ENA 5       // PWM left motors
#define IN1 8       // Left direction A
#define IN2 9       // Left direction B
#define ENB 6       // PWM right motors
#define IN3 10      // Right direction A
#define IN4 11      // Right direction B

// Ultrasonic Sensor (HC-SR04)
#define TRIG_PIN 12
#define ECHO_PIN 13

// Servo Motor
#define SERVO_PIN 4

// ═══════════════════════════════════════════════════════════════════
// SPEED PROFILES (PWM: 0-255)
// ═══════════════════════════════════════════════════════════════════

// SLOW mode
int slowSpeed_Forward = 150;
int slowSpeed_Turn = 120;
int slowSpeed_Backward = 130;

// NORMAL mode (default)
int normalSpeed_Forward = 200;
int normalSpeed_Turn = 160;
int normalSpeed_Backward = 180;

// FAST mode
int fastSpeed_Forward = 255;
int fastSpeed_Turn = 200;
int fastSpeed_Backward = 220;

// Active speeds
int currentSpeed_Forward = 200;
int currentSpeed_Turn = 160;
int currentSpeed_Backward = 180;

// ═══════════════════════════════════════════════════════════════════
// SERVO CONFIGURATION (Smooth Motion)
// ═══════════════════════════════════════════════════════════════════

Servo cameraServo;

int currentServoAngle = 90;      // Current position
int targetServoAngle = 90;       // Target position

const int SERVO_STEP = 1;        // 1° per update
const int SERVO_DELAY = 15;      // 15ms between steps
unsigned long lastServoMove = 0;

// ═══════════════════════════════════════════════════════════════════
// SAFETY & STATE VARIABLES
// ═══════════════════════════════════════════════════════════════════

// Distance thresholds (cm)
const int EMERGENCY_DISTANCE = 18;   // Emergency stop
const int WARNING_DISTANCE = 30;     // Warning zone
const int SAFE_DISTANCE = 50;        // Safe zone

// System state
bool emergencyStop = false;
bool autonomousMode = true;

// Timing
unsigned long lastDistanceCheck = 0;
const unsigned long DISTANCE_CHECK_INTERVAL = 100;  // 10Hz

// Motor command (persistent)
char currentCmd = 'S';

// Sensor data
long currentDistance = 999;

// Statistics
unsigned long commandCount = 0;
unsigned long emergencyStopCount = 0;
unsigned long startTime = 0;

// ═══════════════════════════════════════════════════════════════════
// SETUP
// ═══════════════════════════════════════════════════════════════════

void setup() {
  // Initialize serial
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
  
  // Servo
  cameraServo.attach(SERVO_PIN);
  cameraServo.write(currentServoAngle);
  
  // Start with motors stopped
  stopMotors();
  
  // Startup banner
  delay(500);
  Serial.println();
  Serial.println("═══════════════════════════════════════════════════════════");
  Serial.println("   USB SERIAL AUTONOMOUS CAR - ARDUINO FINAL v1.0");
  Serial.println("═══════════════════════════════════════════════════════════");
  Serial.println("Communication: USB @ 9600 baud");
  Serial.println("Safety: 18cm emergency stop");
  Serial.println("Servo: Smooth motion (1° @ 15ms)");
  Serial.println("Motors: Persistent execution");
  Serial.println("═══════════════════════════════════════════════════════════");
  Serial.println();
  
  startTime = millis();
  currentDistance = getDistance();
  
  Serial.print("Initial Distance: ");
  Serial.print(currentDistance);
  Serial.println(" cm");
  Serial.println();
  Serial.println("Status: READY - Waiting for commands...");
  Serial.println();
  
  // LED blink (ready indicator)
  pinMode(LED_BUILTIN, OUTPUT);
  for(int i = 0; i < 3; i++) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(200);
    digitalWrite(LED_BUILTIN, LOW);
    delay(200);
  }
}

// ═══════════════════════════════════════════════════════════════════
// MAIN LOOP (Non-blocking Multitasking)
// ═══════════════════════════════════════════════════════════════════

void loop() {
  unsigned long currentMillis = millis();
  
  // ─────────────────────────────────────────────────────────────────
  // TASK 1: Smooth Servo Motion (Background)
  // ─────────────────────────────────────────────────────────────────
  updateServoPosition(currentMillis);
  
  // ─────────────────────────────────────────────────────────────────
  // TASK 2: Ultrasonic Distance Monitoring (10Hz)
  // ─────────────────────────────────────────────────────────────────
  if (currentMillis - lastDistanceCheck >= DISTANCE_CHECK_INTERVAL) {
    currentDistance = getDistance();
    lastDistanceCheck = currentMillis;
    
    // Emergency safety check
    if (autonomousMode) {
      checkEmergencySafety();
    }
  }
  
  // ─────────────────────────────────────────────────────────────────
  // TASK 3: Process Serial Commands
  // ─────────────────────────────────────────────────────────────────
  if (Serial.available() > 0) {
    char command = Serial.read();
    
    digitalWrite(LED_BUILTIN, HIGH);
    
    // Allow stop/backup/camera during emergency
    if (!emergencyStop || command == 'S' || command == 'B' || 
        command == 'C' || command == '<' || command == '>') {
      executeCommand(command);
      commandCount++;
      
      // Store motor commands for persistent execution
      if (command == 'F' || command == 'B' || command == 'L' || 
          command == 'R' || command == 'S') {
        currentCmd = command;
      }
    } 
    else {
      // Block forward movement during emergency
      if (command == 'F' || command == 'L' || command == 'R') {
        Serial.println("!BLOCKED:EMERGENCY");
      }
    }
    
    digitalWrite(LED_BUILTIN, LOW);
  }
  
  // ─────────────────────────────────────────────────────────────────
  // TASK 4: Execute Persistent Motor Command
  // ─────────────────────────────────────────────────────────────────
  switch (currentCmd) {
    case 'F': moveForward(); break;
    case 'B': moveBackward(); break;
    case 'L': turnLeft(); break;
    case 'R': turnRight(); break;
    default: stopMotors(); break;
  }
}

// ═══════════════════════════════════════════════════════════════════
// SERVO FUNCTIONS (Smooth Motion)
// ═══════════════════════════════════════════════════════════════════

void updateServoPosition(unsigned long currentMillis) {
  /*
   * Non-blocking smooth servo movement
   * Moves 1° every 15ms toward target
   */
  if (currentServoAngle != targetServoAngle) {
    if (currentMillis - lastServoMove >= SERVO_DELAY) {
      
      if (currentServoAngle < targetServoAngle) {
        currentServoAngle += SERVO_STEP;
      } 
      else if (currentServoAngle > targetServoAngle) {
        currentServoAngle -= SERVO_STEP;
      }
      
      // Prevent overshoot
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

// ═══════════════════════════════════════════════════════════════════
// ULTRASONIC SENSOR
// ═══════════════════════════════════════════════════════════════════

long getDistance() {
  /*
   * Measure distance using HC-SR04
   * Returns: distance in cm (0-400 range)
   */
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
  /*
   * Hardware-level autonomous emergency stop
   * Independent safety system (18cm threshold)
   */
  
  // ═══════════════════════════════════════════════════════════════
  // CRITICAL: Distance < 18cm
  // ═══════════════════════════════════════════════════════════════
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
      
      // Emergency sequence
      currentCmd = 'S';
      stopMotors();
      delay(100);
      
      Serial.println("→ Auto-Backup: 500ms");
      currentCmd = 'B';
      moveBackward();
      delay(500);
      stopMotors();
      delay(100);
      
      Serial.println("→ Auto-Turn: 400ms");
      currentCmd = 'R';
      turnRight();
      delay(400);
      currentCmd = 'S';
      stopMotors();
      
      Serial.println("✓ Emergency Complete");
      Serial.println();
    }
  }
  
  // ═══════════════════════════════════════════════════════════════
  // SAFE: Distance > 30cm
  // ═══════════════════════════════════════════════════════════════
  else if (currentDistance >= WARNING_DISTANCE || currentDistance >= 999) {
    if (emergencyStop) {
      emergencyStop = false;
      Serial.println("✓ Clear - Emergency Released");
      Serial.println();
    }
  }
}

// ═══════════════════════════════════════════════════════════════════
// COMMAND EXECUTION
// ═══════════════════════════════════════════════════════════════════

void executeCommand(char cmd) {
  
  switch(cmd) {
    
    // ─────────────────────────────────────────────────────────────
    // MOVEMENT
    // ─────────────────────────────────────────────────────────────
    case 'F':  // Forward
    case 'B':  // Backward
    case 'L':  // Left
    case 'R':  // Right
      break;
    
    case 'S':  // Stop
      emergencyStop = false;
      break;
    
    // ─────────────────────────────────────────────────────────────
    // CAMERA SERVO (Smooth)
    // ─────────────────────────────────────────────────────────────
    case 'C':  // Center (90°)
      setServoTarget(90);
      Serial.println("CAM:CENTER→90°");
      break;
    
    case '<':  // Pan left (-15°)
      setServoTargetRelative(-15);
      Serial.print("CAM:LEFT→");
      Serial.print(targetServoAngle);
      Serial.println("°");
      break;
    
    case '>':  // Pan right (+15°)
      setServoTargetRelative(15);
      Serial.print("CAM:RIGHT→");
      Serial.print(targetServoAngle);
      Serial.println("°");
      break;
    
    case 'H':  // Home (0°)
      setServoTarget(0);
      Serial.println("CAM:HOME→0°");
      break;
    
    case 'M':  // Max (180°)
      setServoTarget(180);
      Serial.println("CAM:MAX→180°");
      break;
    
    // ─────────────────────────────────────────────────────────────
    // DISTANCE QUERY
    // ─────────────────────────────────────────────────────────────
    case 'U':  // Ultrasonic distance
      Serial.print("DIST:");
      Serial.println(currentDistance);
      break;
    
    // ─────────────────────────────────────────────────────────────
    // SPEED MODES
    // ─────────────────────────────────────────────────────────────
    case 'X':  // Fast
      currentSpeed_Forward = fastSpeed_Forward;
      currentSpeed_Turn = fastSpeed_Turn;
      currentSpeed_Backward = fastSpeed_Backward;
      Serial.println("SPEED:FAST");
      break;
    
    case 'Y':  // Slow
      currentSpeed_Forward = slowSpeed_Forward;
      currentSpeed_Turn = slowSpeed_Turn;
      currentSpeed_Backward = slowSpeed_Backward;
      Serial.println("SPEED:SLOW");
      break;
    
    case 'N':  // Normal
      currentSpeed_Forward = normalSpeed_Forward;
      currentSpeed_Turn = normalSpeed_Turn;
      currentSpeed_Backward = normalSpeed_Backward;
      Serial.println("SPEED:NORMAL");
      break;
    
    // ─────────────────────────────────────────────────────────────
    // SYSTEM
    // ─────────────────────────────────────────────────────────────
    case 'E':  // Enable autonomous safety
      autonomousMode = true;
      Serial.println("MODE:AUTO_SAFETY_ON");
      break;
    
    case 'D':  // Disable (manual override)
      autonomousMode = false;
      emergencyStop = false;
      Serial.println("MODE:MANUAL_OVERRIDE");
      break;
    
    // ─────────────────────────────────────────────────────────────
    // DIAGNOSTICS
    // ─────────────────────────────────────────────────────────────
    case '?':  // Status report
      printStatus();
      break;
    
    case 'P':  // Ping test
      Serial.println("PONG");
      break;
  }
}

// ═══════════════════════════════════════════════════════════════════
// MOTOR CONTROL
// ═══════════════════════════════════════════════════════════════════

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

// ═══════════════════════════════════════════════════════════════════
// STATUS & DIAGNOSTICS
// ═══════════════════════════════════════════════════════════════════

void printStatus() {
  Serial.println();
  Serial.println("════════════ SYSTEM STATUS ════════════");
  
  unsigned long runtime = (millis() - startTime) / 1000;
  Serial.print("Runtime: ");
  Serial.print(runtime);
  Serial.println("s");
  
  Serial.print("Distance: ");
  Serial.print(currentDistance);
  Serial.println(" cm");
  
  Serial.print("Servo: ");
  Serial.print(currentServoAngle);
  Serial.print("° → ");
  Serial.print(targetServoAngle);
  Serial.println("°");
  
  Serial.print("Motor: ");
  Serial.println(currentCmd);
  
  Serial.print("Emergency: ");
  Serial.println(emergencyStop ? "ACTIVE" : "Clear");
  
  Serial.print("Autonomous: ");
  Serial.println(autonomousMode ? "ON" : "OFF");
  
  Serial.print("Commands: ");
  Serial.println(commandCount);
  
  Serial.print("Emergencies: ");
  Serial.println(emergencyStopCount);
  
  Serial.println("═══════════════════════════════════════");
  Serial.println();
}

// ═══════════════════════════════════════════════════════════════════
// END OF CODE
// ═══════════════════════════════════════════════════════════════════