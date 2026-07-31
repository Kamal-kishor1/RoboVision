/*
 * ============================================================
 *  USB SERIAL AUTONOMOUS CAR - ARDUINO CODE
 * ============================================================
 * 
 * Communication: Laptop → USB Cable → Arduino
 * No Bluetooth, Simple Serial @ 9600 baud
 * 
 * HARDWARE WIRING:
 * ════════════════════════════════════════════════════════════
 * 
 * L298N Motor Driver:
 *   ENA (Left Speed)     → Arduino Pin 5
 *   IN1 (Left Dir 1)     → Arduino Pin 8
 *   IN2 (Left Dir 2)     → Arduino Pin 9
 *   ENB (Right Speed)    → Arduino Pin 6
 *   IN3 (Right Dir 1)    → Arduino Pin 10
 *   IN4 (Right Dir 2)    → Arduino Pin 11
 * 
 * HC-SR04 Ultrasonic:
 *   TRIG                 → Arduino Pin 12
 *   ECHO                 → Arduino Pin 13
 *   VCC                  → 5V
 *   GND                  → GND
 * 
 * Servo Motor:
 *   Signal               → Arduino Pin 4
 *   VCC (Red)            → 5V
 *   GND (Brown)          → GND
 * 
 * USB Cable:
 *   Connect Laptop → Arduino USB Port
 *   (Uses built-in Serial: Pin 0=RX, Pin 1=TX)
 * 
 * ════════════════════════════════════════════════════════════
 * 
 * COMMANDS FROM LAPTOP:
 * ════════════════════════════════════════════════════════════
 * Movement:
 *   'F' - Forward
 *   'B' - Backward
 *   'L' - Turn Left
 *   'R' - Turn Right
 *   'S' - Stop
 * 
 * Camera Servo:
 *   'C' - Center (90°)
 *   '<' - Pan Left (-15°)
 *   '>' - Pan Right (+15°)
 *   'H' - Home (0°)
 *   'M' - Max (180°)
 * 
 * Speed Control:
 *   'Y' - Slow Mode
 *   'N' - Normal Mode
 *   'X' - Fast Mode
 * 
 * Queries:
 *   'U' - Report Ultrasonic Distance
 *   '?' - Full Status Report
 *   'P' - Ping Test (responds "PONG")
 * 
 * System:
 *   'E' - Enable Autonomous Safety
 *   'D' - Disable Autonomous Safety
 * 
 * ════════════════════════════════════════════════════════════
 */

#include <Servo.h>

// ════════════════════════════════════════════════════════════
// PIN DEFINITIONS
// ════════════════════════════════════════════════════════════

// Motor Driver Pins (L298N)
#define ENA 5      // PWM for left motors
#define IN1 8      // Left motor direction A
#define IN2 9      // Left motor direction B
#define ENB 6      // PWM for right motors
#define IN3 10     // Right motor direction A
#define IN4 11     // Right motor direction B

// Ultrasonic Sensor Pins (HC-SR04)
#define TRIG_PIN 12
#define ECHO_PIN 13

// Servo Motor Pin
#define SERVO_PIN 4

// ════════════════════════════════════════════════════════════
// MOTOR SPEED PROFILES (PWM: 0-255)
// ════════════════════════════════════════════════════════════

// NORMAL Mode (Default)
int normalSpeed_Forward = 200;
int normalSpeed_Turn = 160;
int normalSpeed_Backward = 180;

// SLOW Mode
int slowSpeed_Forward = 150;
int slowSpeed_Turn = 120;
int slowSpeed_Backward = 130;

// FAST Mode
int fastSpeed_Forward = 255;
int fastSpeed_Turn = 200;
int fastSpeed_Backward = 220;

// Current Active Speeds
int currentSpeed_Forward = 200;
int currentSpeed_Turn = 160;
int currentSpeed_Backward = 180;

// ════════════════════════════════════════════════════════════
// SERVO CONFIGURATION (Smooth Motion)
// ════════════════════════════════════════════════════════════

Servo cameraServo;

// Servo position tracking
int currentServoAngle = 90;    // Current actual position
int targetServoAngle = 90;     // Target position (smooth motion)

// Smooth motion parameters
const int SERVO_STEP = 1;      // Move 1° per update
const int SERVO_DELAY = 15;    // 15ms between steps
unsigned long lastServoMove = 0;

// ════════════════════════════════════════════════════════════
// SAFETY & STATE VARIABLES
// ════════════════════════════════════════════════════════════

// Distance thresholds (centimeters)
const int EMERGENCY_DISTANCE = 18;   // Emergency stop threshold
const int WARNING_DISTANCE = 30;     // Warning zone
const int SAFE_DISTANCE = 50;        // Safe distance

// System state flags
bool emergencyStop = false;          // Emergency stop active?
bool autonomousMode = true;          // Autonomous safety enabled?

// Timing variables
unsigned long lastDistanceCheck = 0;
const unsigned long DISTANCE_CHECK_INTERVAL = 100;  // 100ms = 10Hz

// Motor command persistence (FIX: motors keep running)
char currentCmd = 'S';               // Last motor command

// Sensor data
long currentDistance = 999;          // Current ultrasonic distance

// Statistics
unsigned long commandCount = 0;
unsigned long emergencyStopCount = 0;
unsigned long startTime = 0;

// ════════════════════════════════════════════════════════════
// SETUP FUNCTION
// ════════════════════════════════════════════════════════════

void setup() {
  // ══════════════════════════════════════════════════════════
  // 1. Initialize USB Serial Communication
  // ══════════════════════════════════════════════════════════
  Serial.begin(9600);
  
  // ══════════════════════════════════════════════════════════
  // 2. Configure Motor Driver Pins
  // ══════════════════════════════════════════════════════════
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  
  // ══════════════════════════════════════════════════════════
  // 3. Configure Ultrasonic Sensor Pins
  // ══════════════════════════════════════════════════════════
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  
  // ══════════════════════════════════════════════════════════
  // 4. Initialize Servo Motor
  // ══════════════════════════════════════════════════════════
  cameraServo.attach(SERVO_PIN);
  cameraServo.write(currentServoAngle);
  
  // ══════════════════════════════════════════════════════════
  // 5. Start with Motors Stopped
  // ══════════════════════════════════════════════════════════
  stopMotors();
  
  // ══════════════════════════════════════════════════════════
  // 6. Print Startup Banner
  // ══════════════════════════════════════════════════════════
  delay(500);  // Wait for serial connection
  Serial.println();
  Serial.println("============================================================");
  Serial.println("       USB SERIAL AUTONOMOUS CAR - ARDUINO v5.0");
  Serial.println("============================================================");
  Serial.println("Communication: USB Serial @ 9600 baud");
  Serial.println("============================================================");
  Serial.println("Hardware Configuration:");
  Serial.println("  Motors:");
  Serial.println("    ENA=5, IN1=8, IN2=9 (Left)");
  Serial.println("    ENB=6, IN3=10, IN4=11 (Right)");
  Serial.println("  Ultrasonic:");
  Serial.println("    TRIG=12, ECHO=13");
  Serial.println("  Servo:");
  Serial.println("    Signal=4");
  Serial.println("============================================================");
  Serial.println("Commands: F/B/L/R/S | Servo: C/</>  | Speed: Y/N/X");
  Serial.println("Safety: Emergency Stop @ 18cm");
  Serial.println("============================================================");
  Serial.println();
  
  // ══════════════════════════════════════════════════════════
  // 7. Record Start Time & Initial Distance
  // ══════════════════════════════════════════════════════════
  startTime = millis();
  currentDistance = getDistance();
  
  Serial.print("Initial Distance: ");
  Serial.print(currentDistance);
  Serial.println(" cm");
  Serial.println();
  Serial.println("Status: READY - Waiting for USB commands...");
  Serial.println();
  
  // ══════════════════════════════════════════════════════════
  // 8. Visual Indication (LED Blink)
  // ══════════════════════════════════════════════════════════
  pinMode(LED_BUILTIN, OUTPUT);
  for(int i=0; i<3; i++) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(200);
    digitalWrite(LED_BUILTIN, LOW);
    delay(200);
  }
}

// ════════════════════════════════════════════════════════════
// MAIN LOOP (Non-blocking Multi-tasking)
// ════════════════════════════════════════════════════════════

void loop() {
  unsigned long currentMillis = millis();
  
  // ══════════════════════════════════════════════════════════
  // TASK 1: Smooth Servo Motion (Background)
  // ══════════════════════════════════════════════════════════
  updateServoPosition(currentMillis);
  
  // ══════════════════════════════════════════════════════════
  // TASK 2: Background Distance Monitoring (10Hz)
  // ══════════════════════════════════════════════════════════
  if (currentMillis - lastDistanceCheck >= DISTANCE_CHECK_INTERVAL) {
    currentDistance = getDistance();
    lastDistanceCheck = currentMillis;
    
    // Check for emergency conditions
    if (autonomousMode) {
      checkEmergencySafety();
    }
  }
  
  // ══════════════════════════════════════════════════════════
  // TASK 3: Process USB Serial Commands
  // ══════════════════════════════════════════════════════════
  if (Serial.available() > 0) {
    char command = Serial.read();
    
    // Visual feedback (LED blink on command received)
    digitalWrite(LED_BUILTIN, HIGH);
    
    // Check if command is allowed during emergency
    if (!emergencyStop || command == 'S' || command == 'B' || 
        command == 'C' || command == '<' || command == '>') {
      
      // Execute the command
      executeCommand(command);
      commandCount++;
      
      // Store motor commands for persistent execution
      if (command == 'F' || command == 'B' || command == 'L' || 
          command == 'R' || command == 'S') {
        currentCmd = command;
      }
    } 
    else {
      // Block movement commands during emergency
      if (command == 'F' || command == 'L' || command == 'R') {
        Serial.println("!BLOCKED:EMERGENCY");
      }
    }
    
    digitalWrite(LED_BUILTIN, LOW);
  }
  
  // ══════════════════════════════════════════════════════════
  // TASK 4: Execute Persistent Motor Command
  // ══════════════════════════════════════════════════════════
  // This keeps motors running continuously until told to stop
  switch (currentCmd) {
    case 'F': moveForward(); break;
    case 'B': moveBackward(); break;
    case 'L': turnLeft(); break;
    case 'R': turnRight(); break;
    default: stopMotors(); break;
  }
}

// ════════════════════════════════════════════════════════════
// SERVO CONTROL FUNCTIONS (Smooth Motion)
// ════════════════════════════════════════════════════════════

void updateServoPosition(unsigned long currentMillis) {
  /*
   * Non-blocking smooth servo movement
   * Gradually moves from current to target angle
   * Called every loop iteration
   */
  
  if (currentServoAngle != targetServoAngle) {
    if (currentMillis - lastServoMove >= SERVO_DELAY) {
      
      // Move one step toward target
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
      
      // Constrain to valid servo range
      currentServoAngle = constrain(currentServoAngle, 0, 180);
      
      // Update physical servo position
      cameraServo.write(currentServoAngle);
      
      // Record time of this update
      lastServoMove = currentMillis;
    }
  }
}

void setServoTarget(int angle) {
  /*
   * Set absolute target angle for smooth movement
   */
  targetServoAngle = constrain(angle, 0, 180);
}

void setServoTargetRelative(int deltaAngle) {
  /*
   * Adjust target angle relative to current target
   */
  targetServoAngle = constrain(targetServoAngle + deltaAngle, 0, 180);
}

// ════════════════════════════════════════════════════════════
// ULTRASONIC SENSOR FUNCTIONS
// ════════════════════════════════════════════════════════════

long getDistance() {
  /*
   * Measure distance using HC-SR04 ultrasonic sensor
   * Returns: distance in centimeters (0-400 range)
   */
  
  // Send 10μs trigger pulse
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  
  // Read echo pulse (timeout 25ms = ~4.25m max range)
  long duration = pulseIn(ECHO_PIN, HIGH, 25000);
  
  // Calculate distance (speed of sound: 343 m/s = 0.0343 cm/μs)
  // Distance = (Time / 2) * Speed
  long distance = duration * 0.034 / 2;
  
  // Return 999 if out of range or no echo
  if (distance == 0 || distance > 400) {
    return 999;
  }
  
  return distance;
}

void checkEmergencySafety() {
  /*
   * Hardware-level autonomous emergency stop
   * Independent of laptop - provides fail-safe
   * Automatically backs up and turns when obstacle too close
   */
  
  // ══════════════════════════════════════════════════════════
  // CRITICAL ZONE: Distance < 18cm
  // ══════════════════════════════════════════════════════════
  if (currentDistance < EMERGENCY_DISTANCE && currentDistance > 0) {
    
    if (!emergencyStop) {
      // Trigger emergency sequence
      emergencyStop = true;
      emergencyStopCount++;
      
      Serial.println();
      Serial.println("🚨🚨🚨 EMERGENCY STOP @ 18cm 🚨🚨🚨");
      Serial.print("Critical Distance: ");
      Serial.print(currentDistance);
      Serial.println(" cm");
      Serial.println();
      
      // Step 1: Immediate stop
      currentCmd = 'S';
      stopMotors();
      delay(100);
      
      // Step 2: Backup maneuver
      Serial.println("→ Auto-Backup: 500ms");
      currentCmd = 'B';
      moveBackward();
      delay(500);
      stopMotors();
      delay(100);
      
      // Step 3: Escape turn
      Serial.println("→ Auto-Turn: 400ms");
      currentCmd = 'R';
      turnRight();
      delay(400);
      currentCmd = 'S';
      stopMotors();
      
      Serial.println("✓ Emergency Maneuver Complete");
      Serial.println();
    }
  }
  
  // ══════════════════════════════════════════════════════════
  // SAFE ZONE: Distance > 30cm
  // ══════════════════════════════════════════════════════════
  else if (currentDistance >= WARNING_DISTANCE || currentDistance >= 999) {
    if (emergencyStop) {
      emergencyStop = false;
      Serial.println("✓ Clear - Emergency Released");
      Serial.println();
    }
  }
}

// ════════════════════════════════════════════════════════════
// COMMAND EXECUTION
// ════════════════════════════════════════════════════════════

void executeCommand(char cmd) {
  /*
   * Execute commands received from laptop via USB
   */
  
  switch(cmd) {
    
    // ══════════════════════════════════════════════════════════
    // MOVEMENT COMMANDS
    // ══════════════════════════════════════════════════════════
    case 'F':  // Forward (handled by persistent execution in loop)
    case 'B':  // Backward
    case 'L':  // Left
    case 'R':  // Right
      break;
    
    case 'S':  // Stop
      emergencyStop = false;  // Clear emergency on manual stop
      break;
    
    // ══════════════════════════════════════════════════════════
    // CAMERA SERVO COMMANDS (Smooth Motion)
    // ══════════════════════════════════════════════════════════
    case 'C':  // Center camera (smooth to 90°)
      setServoTarget(90);
      Serial.println("CAM:CENTER→90°");
      break;
    
    case '<':  // Pan left (smooth -15°)
      setServoTargetRelative(-15);
      Serial.print("CAM:LEFT→");
      Serial.print(targetServoAngle);
      Serial.println("°");
      break;
    
    case '>':  // Pan right (smooth +15°)
      setServoTargetRelative(15);
      Serial.print("CAM:RIGHT→");
      Serial.print(targetServoAngle);
      Serial.println("°");
      break;
    
    case 'H':  // Home position (smooth to 0°)
      setServoTarget(0);
      Serial.println("CAM:HOME→0°");
      break;
    
    case 'M':  // Max position (smooth to 180°)
      setServoTarget(180);
      Serial.println("CAM:MAX→180°");
      break;
    
    // ══════════════════════════════════════════════════════════
    // DISTANCE QUERY
    // ══════════════════════════════════════════════════════════
    case 'U':  // Report current distance
      Serial.print("DIST:");
      Serial.println(currentDistance);
      break;
    
    // ══════════════════════════════════════════════════════════
    // SPEED MODE COMMANDS
    // ══════════════════════════════════════════════════════════
    case 'X':  // Fast mode
      currentSpeed_Forward = fastSpeed_Forward;
      currentSpeed_Turn = fastSpeed_Turn;
      currentSpeed_Backward = fastSpeed_Backward;
      Serial.println("SPEED:FAST");
      break;
    
    case 'Y':  // Slow mode
      currentSpeed_Forward = slowSpeed_Forward;
      currentSpeed_Turn = slowSpeed_Turn;
      currentSpeed_Backward = slowSpeed_Backward;
      Serial.println("SPEED:SLOW");
      break;
    
    case 'N':  // Normal mode (default)
      currentSpeed_Forward = normalSpeed_Forward;
      currentSpeed_Turn = normalSpeed_Turn;
      currentSpeed_Backward = normalSpeed_Backward;
      Serial.println("SPEED:NORMAL");
      break;
    
    // ══════════════════════════════════════════════════════════
    // SYSTEM COMMANDS
    // ══════════════════════════════════════════════════════════
    case 'E':  // Enable autonomous safety
      autonomousMode = true;
      Serial.println("MODE:AUTO_SAFETY_ON");
      break;
    
    case 'D':  // Disable autonomous safety (manual override)
      autonomousMode = false;
      emergencyStop = false;
      Serial.println("MODE:MANUAL_OVERRIDE");
      break;
    
    // ══════════════════════════════════════════════════════════
    // STATUS & DIAGNOSTIC COMMANDS
    // ══════════════════════════════════════════════════════════
    case '?':  // Full status report
      printQuickStatus();
      break;
    
    case 'P':  // Ping test (connection verification)
      Serial.println("PONG");
      break;
    
    // ══════════════════════════════════════════════════════════
    // UNKNOWN COMMAND
    // ══════════════════════════════════════════════════════════
    default:
      // Silently ignore unknown commands
      break;
  }
}

// ════════════════════════════════════════════════════════════
// MOTOR CONTROL FUNCTIONS
// ════════════════════════════════════════════════════════════

void moveForward() {
  /*
   * Drive forward at current speed profile
   */
  analogWrite(ENA, currentSpeed_Forward);
  analogWrite(ENB, currentSpeed_Forward);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void moveBackward() {
  /*
   * Drive backward at current speed profile
   */
  analogWrite(ENA, currentSpeed_Backward);
  analogWrite(ENB, currentSpeed_Backward);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void turnLeft() {
  /*
   * Pivot turn left (tank turn)
   * Left motors backward, right motors forward
   */
  analogWrite(ENA, currentSpeed_Turn);
  analogWrite(ENB, currentSpeed_Turn);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void turnRight() {
  /*
   * Pivot turn right (tank turn)
   * Left motors forward, right motors backward
   */
  analogWrite(ENA, currentSpeed_Turn);
  analogWrite(ENB, currentSpeed_Turn);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void stopMotors() {
  /*
   * Emergency stop - all motors off immediately
   */
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

// ════════════════════════════════════════════════════════════
// STATUS & DIAGNOSTICS
// ════════════════════════════════════════════════════════════

void printQuickStatus() {
  /*
   * Print detailed system status
   */
  Serial.println();
  Serial.println("========== SYSTEM STATUS ==========");
  
  // Runtime
  unsigned long runtime = (millis() - startTime) / 1000;
  Serial.print("Runtime: ");
  Serial.print(runtime);
  Serial.println(" seconds");
  
  // Distance
  Serial.print("Distance: ");
  Serial.print(currentDistance);
  Serial.println(" cm");
  
  // Servo position
  Serial.print("Camera: ");
  Serial.print(currentServoAngle);
  Serial.print("° → ");
  Serial.print(targetServoAngle);
  Serial.println("°");
  
  // Current motor command
  Serial.print("Motor Command: ");
  Serial.println(currentCmd);
  
  // Emergency status
  Serial.print("Emergency Stop: ");
  Serial.println(emergencyStop ? "ACTIVE" : "Clear");
  
  // Autonomous mode
  Serial.print("Autonomous Safety: ");
  Serial.println(autonomousMode ? "ENABLED" : "DISABLED");
  
  // Statistics
  Serial.print("Commands Received: ");
  Serial.println(commandCount);
  
  Serial.print("Emergency Events: ");
  Serial.println(emergencyStopCount);
  
  Serial.println("===================================");
  Serial.println();
}

// ════════════════════════════════════════════════════════════
// END OF CODE
// ════════════════════════════════════════════════════════════