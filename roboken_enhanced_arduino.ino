#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Servo.h>

// --- LCD (I2C 20x4) ---
LiquidCrystal_I2C lcd(0x27, 20, 4);

// --- Sensors ---
#define MS 9     // Middle Sensor
#define LS 12    // Left Sensor  
#define RS 6     // Right Sensor
#define LSS 22   // Left Special Sensor
#define RSS 2    // Right Special Sensor
#define WHEEL_IR 31
#define TRIG_PIN 42
#define ECHO_PIN 43

// --- Motor driver ---
#define ENA A4
#define ENB A0
#define LM1 A5
#define LM2 A6
#define RM1 A2
#define RM2 A1

// --- Servo/Gripper control ---
#define GRIPPER_SERVO_PIN 10
#define LIFT_SERVO_PIN 11
Servo gripperServo;
Servo liftServo;

// --- Variables ---
int motorSpeed = 140;       
int turnSpeed = 130;        
volatile long rotationCount = 0;   
int lastWheelState = LOW;
bool movingForward = false;
bool specialTurnsEnabled = false;

// --- Task state management ---
enum GameState {
  STATE_START,
  STATE_GET_ENGINE,
  STATE_PLACE_ENGINE,
  STATE_GET_WHEELS,
  STATE_PLACE_WHEELS,
  STATE_CLIMB_RAMP,
  STATE_GET_CABIN,
  STATE_DESCEND_RAMP,
  STATE_PLACE_CABIN,
  STATE_GET_TRAILER,
  STATE_PLACE_TRAILER,
  STATE_RETURN_HOME,
  STATE_COMPLETE
};

GameState currentState = STATE_START;
int wheelCount = 0;  // Track which wheel we're working on (0-3)

// --- Geometry & limits ---
const float wheelDiameter = 8.5;              
const float wheelCircumference = 3.1416 * wheelDiameter;
const int PULSES_PER_REV = 4;                 
const float CM_PER_PULSE = wheelCircumference / PULSES_PER_REV;
const float DEFAULT_TOLERANCE_CM = 10.0;
const float OBSTACLE_STOP_CM = 10.0;

// --- Enhanced waypoint system for ROBOKEN tasks ---
struct Waypoint {
  float distance;
  char action;        // 'T'=Turn, 'G'=Grab, 'P'=Place, 'C'=Climb, 'D'=Descend, 'H'=Home
  char direction;     // 'L', 'R', or 'F' (forward)
  float allowance;
  unsigned long durationMs;
  GameState nextState;
};

// Define waypoints based on your field layout - ADJUST THESE VALUES!
Waypoint gameWaypoints[] = {
  // From start to engine
  {50.0,  'T', 'R', 5.0, 0, STATE_GET_ENGINE},      // Turn toward engine
  {80.0,  'G', 'F', 5.0, 0, STATE_PLACE_ENGINE},    // Grab engine
  
  // From engine to chassis  
  {100.0, 'P', 'F', 5.0, 0, STATE_GET_WHEELS},      // Place engine on chassis
  
  // Wheel collection cycle (repeat 4 times)
  {120.0, 'T', 'L', 5.0, 0, STATE_GET_WHEELS},      // Turn toward wheel rack
  {140.0, 'G', 'F', 5.0, 0, STATE_PLACE_WHEELS},    // Grab wheel
  {160.0, 'P', 'F', 5.0, 0, STATE_GET_WHEELS},      // Place wheel
  
  // Ramp sequence
  {200.0, 'C', 'F', 5.0, 0, STATE_GET_CABIN},       // Climb ramp
  {210.0, 'G', 'F', 5.0, 0, STATE_DESCEND_RAMP},    // Grab cabin
  {220.0, 'D', 'F', 5.0, 0, STATE_PLACE_CABIN},     // Descend ramp
  {240.0, 'P', 'F', 5.0, 0, STATE_GET_TRAILER},     // Place cabin
  
  // Trailer sequence
  {260.0, 'G', 'F', 5.0, 0, STATE_PLACE_TRAILER},   // Grab trailer
  {280.0, 'P', 'F', 5.0, 0, STATE_RETURN_HOME},     // Place trailer
  
  // Return home
  {320.0, 'H', 'F', 10.0, 0, STATE_COMPLETE}        // Park at start zone
};

int nextWaypointIndex = 0;
unsigned long stateStartTime = 0;
const unsigned long STATE_TIMEOUT = 30000; // 30 second timeout per state

void setup() {
  Serial.begin(115200);
  lcd.init(); 
  lcd.backlight();
  lcd.setCursor(0,0); 
  lcd.print("ROBOKEN 2025 Robot");

  // Initialize pins
  pinMode(MS, INPUT); pinMode(LS, INPUT); pinMode(RS, INPUT);
  pinMode(LSS, INPUT); pinMode(RSS, INPUT); pinMode(WHEEL_IR, INPUT);
  pinMode(TRIG_PIN, OUTPUT); pinMode(ECHO_PIN, INPUT);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(LM1, OUTPUT); pinMode(LM2, OUTPUT);
  pinMode(RM1, OUTPUT); pinMode(RM2, OUTPUT);

  // Initialize servos
  gripperServo.attach(GRIPPER_SERVO_PIN);
  liftServo.attach(LIFT_SERVO_PIN);
  
  // Set initial servo positions
  gripperServo.write(0);   // Open gripper
  liftServo.write(90);     // Mid position
  
  stopMotors();
  stateStartTime = millis();
  
  Serial.println("Robot initialized. Ready for ROBOKEN 2025!");
}

void loop() {
  // Check for state timeout
  if (millis() - stateStartTime > STATE_TIMEOUT) {
    Serial.println("State timeout! Moving to next state.");
    advanceToNextState();
  }
  
  // Read sensors (INVERTED for white line)
  int irMS = (digitalRead(MS) == LOW);   
  int irLS = (digitalRead(LS) == LOW);
  int irRS = (digitalRead(RS) == LOW);
  int irLSS = (digitalRead(LSS) == LOW);
  int irRSS = (digitalRead(RSS) == LOW);
  int wheelState = digitalRead(WHEEL_IR);

  // Obstacle avoidance
  float obstacleDistance = getUltrasonicDistanceCM();
  if (obstacleDistance <= OBSTACLE_STOP_CM && obstacleDistance > 0) {
    stopMotors(); 
    lcd.setCursor(0,3); 
    lcd.print("OBSTACLE DETECTED");
    delay(500);
    return;
  }

  // Wheel rotation counting
  if (movingForward && wheelState == HIGH && lastWheelState == LOW) {
    rotationCount++;
  }
  lastWheelState = wheelState;
  float distanceCovered = rotationCount * CM_PER_PULSE;

  // Execute current game state
  executeGameState(irMS, irLS, irRS, irLSS, irRSS, distanceCovered);
  
  // Check waypoints
  checkWaypoints(distanceCovered, irLS, irRS);

  // Update LCD display
  updateDisplay(distanceCovered);
  
  delay(5);
}

void executeGameState(int irMS, int irLS, int irRS, int irLSS, int irRSS, float distance) {
  switch(currentState) {
    case STATE_START:
      // Robot should start moving forward from start zone
      if (irMS == 1 && irLS == 0 && irRS == 0) {
        moveForward();
      } else {
        handleLineFollowing(irMS, irLS, irRS, irLSS, irRSS);
      }
      break;
      
    case STATE_GET_ENGINE:
      // Navigate to engine and grab it
      if (obstacleDistance() < 15.0) { // Close to engine
        stopMotors();
        grabObject();
        delay(1000);
        advanceToNextState();
      } else {
        handleLineFollowing(irMS, irLS, irRS, irLSS, irRSS);
      }
      break;
      
    case STATE_PLACE_ENGINE:
      // Navigate to chassis and place engine
      if (obstacleDistance() < 15.0) { // Close to chassis
        stopMotors();
        placeObject();
        delay(1000);
        advanceToNextState();
      } else {
        handleLineFollowing(irMS, irLS, irRS, irLSS, irRSS);
      }
      break;
      
    case STATE_GET_WHEELS:
      // Get wheels one by one (4 total)
      if (obstacleDistance() < 15.0) { // Close to wheel rack
        stopMotors();
        grabObject();
        wheelCount++;
        delay(1000);
        if (wheelCount >= 4) {
          advanceToNextState();
        } else {
          currentState = STATE_PLACE_WHEELS;
        }
      } else {
        handleLineFollowing(irMS, irLS, irRS, irLSS, irRSS);
      }
      break;
      
    case STATE_PLACE_WHEELS:
      // Place wheel on chassis
      if (obstacleDistance() < 15.0) { // Close to chassis
        stopMotors();
        placeObject();
        delay(1000);
        if (wheelCount >= 4) {
          advanceToNextState();
        } else {
          currentState = STATE_GET_WHEELS;
        }
      } else {
        handleLineFollowing(irMS, irLS, irRS, irLSS, irRSS);
      }
      break;
      
    case STATE_CLIMB_RAMP:
      // Climb the ramp
      moveForward();
      // You'll need to detect when you're on the ramp (maybe by angle sensor or time)
      delay(3000); // Placeholder - replace with proper ramp detection
      advanceToNextState();
      break;
      
    case STATE_GET_CABIN:
      // Grab cabin from ramp
      if (obstacleDistance() < 15.0) {
        stopMotors();
        grabObject();
        delay(1000);
        advanceToNextState();
      } else {
        handleLineFollowing(irMS, irLS, irRS, irLSS, irRSS);
      }
      break;
      
    case STATE_DESCEND_RAMP:
      // Descend the ramp
      moveForward();
      delay(3000); // Placeholder
      advanceToNextState();
      break;
      
    case STATE_PLACE_CABIN:
      // Place cabin on chassis
      if (obstacleDistance() < 15.0) {
        stopMotors();
        placeObject();
        delay(1000);
        advanceToNextState();
      } else {
        handleLineFollowing(irMS, irLS, irRS, irLSS, irRSS);
      }
      break;
      
    case STATE_GET_TRAILER:
      // Get trailer
      if (obstacleDistance() < 15.0) {
        stopMotors();
        grabObject();
        delay(1000);
        advanceToNextState();
      } else {
        handleLineFollowing(irMS, irLS, irRS, irLSS, irRSS);
      }
      break;
      
    case STATE_PLACE_TRAILER:
      // Place trailer on chassis
      if (obstacleDistance() < 15.0) {
        stopMotors();
        placeObject();
        delay(1000);
        advanceToNextState();
      } else {
        handleLineFollowing(irMS, irLS, irRS, irLSS, irRSS);
      }
      break;
      
    case STATE_RETURN_HOME:
      // Navigate back to start zone
      handleLineFollowing(irMS, irLS, irRS, irLSS, irRSS);
      break;
      
    case STATE_COMPLETE:
      // Task complete - stop
      stopMotors();
      lcd.setCursor(0,3);
      lcd.print("TASK COMPLETE!");
      break;
  }
}

void advanceToNextState() {
  currentState = (GameState)((int)currentState + 1);
  stateStartTime = millis();
  
  Serial.print("Advanced to state: ");
  Serial.println((int)currentState);
}

void handleLineFollowing(int irMS, int irLS, int irRS, int irLSS, int irRSS) {
  // Enhanced line following with special sensors
  if (specialTurnsEnabled) {
    if (irLSS == 1) {
      junctionTurn('L');
      return;
    } else if (irRSS == 1) {
      junctionTurn('R');
      return;
    }
  }

  // Basic line following
  if (irMS == 1 && irLS == 0 && irRS == 0) {
    moveForward();   // On white line center
  } else if (irLS == 1) {
    junctionTurn('L');                    
  } else if (irRS == 1) {
    junctionTurn('R');                    
  } else if (irMS == 0 && irLS == 0 && irRS == 0) {
    stopMotors(); // Lost line
  }
}

void checkWaypoints(float distanceCovered, int irLS, int irRS) {
  if (nextWaypointIndex >= (int)(sizeof(gameWaypoints)/sizeof(gameWaypoints[0]))) {
    return; // No more waypoints
  }
  
  Waypoint &waypoint = gameWaypoints[nextWaypointIndex];
  float tolerance = waypoint.allowance > 0 ? waypoint.allowance : DEFAULT_TOLERANCE_CM;
  
  if (distanceCovered >= waypoint.distance - tolerance && 
      distanceCovered <= waypoint.distance + tolerance) {
    
    executeWaypointAction(waypoint, irLS, irRS);
    nextWaypointIndex++;
  }
}

void executeWaypointAction(Waypoint &waypoint, int irLS, int irRS) {
  switch(waypoint.action) {
    case 'T': // Turn
      if (waypoint.durationMs > 0) {
        (waypoint.direction == 'L') ? startTurningLeft() : startTurningRight();
        unsigned long t0 = millis();
        while (millis() - t0 < waypoint.durationMs) {
          delay(10);
        }
        moveForward();
      } else {
        if ((waypoint.direction == 'L' && irLS == 1) || 
            (waypoint.direction == 'R' && irRS == 1)) {
          junctionTurn(waypoint.direction);
        }
      }
      break;
      
    case 'G': // Grab object
      stopMotors();
      grabObject();
      break;
      
    case 'P': // Place object
      stopMotors();
      placeObject();
      break;
      
    case 'C': // Climb ramp
      // Implement ramp climbing logic
      break;
      
    case 'D': // Descend ramp
      // Implement ramp descending logic
      break;
      
    case 'H': // Return home
      currentState = STATE_COMPLETE;
      break;
  }
  
  if (waypoint.nextState != STATE_START) {
    currentState = waypoint.nextState;
    stateStartTime = millis();
  }
}

// --- Object manipulation functions ---
void grabObject() {
  Serial.println("Grabbing object...");
  
  // Lower the lift mechanism
  liftServo.write(45);
  delay(500);
  
  // Close gripper
  gripperServo.write(90);
  delay(1000);
  
  // Lift object
  liftServo.write(135);
  delay(500);
  
  lcd.setCursor(0,3);
  lcd.print("OBJECT GRABBED   ");
}

void placeObject() {
  Serial.println("Placing object...");
  
  // Lower object
  liftServo.write(45);
  delay(500);
  
  // Open gripper
  gripperServo.write(0);
  delay(1000);
  
  // Raise lift mechanism
  liftServo.write(90);
  delay(500);
  
  lcd.setCursor(0,3);
  lcd.print("OBJECT PLACED    ");
}

// --- Motor control functions ---
void moveForward() {
  movingForward = true;
  analogWrite(ENA, motorSpeed); 
  analogWrite(ENB, motorSpeed);
  digitalWrite(LM1, LOW); 
  digitalWrite(LM2, HIGH);
  digitalWrite(RM1, LOW); 
  digitalWrite(RM2, HIGH);
}

void startTurningLeft() {
  movingForward = false;
  analogWrite(ENA, turnSpeed); 
  analogWrite(ENB, turnSpeed);
  digitalWrite(LM1, LOW); 
  digitalWrite(LM2, HIGH);
  digitalWrite(RM1, HIGH); 
  digitalWrite(RM2, LOW);
}

void startTurningRight() {
  movingForward = false;
  analogWrite(ENA, turnSpeed); 
  analogWrite(ENB, turnSpeed);
  digitalWrite(LM2, HIGH); 
  digitalWrite(LM1, LOW);
  digitalWrite(RM2, LOW); 
  digitalWrite(RM1, HIGH);
}

void stopMotors() {
  movingForward = false;
  analogWrite(ENA, 0); 
  analogWrite(ENB, 0);
  digitalWrite(LM2, LOW); 
  digitalWrite(LM1, LOW);
  digitalWrite(RM2, LOW); 
  digitalWrite(RM1, LOW);
}

// --- Junction turn helper ---
void junctionTurn(char dir) {
  (dir == 'L') ? startTurningLeft() : startTurningRight();
  unsigned long t0 = millis();
  while ((digitalRead(MS) == HIGH) && millis() - t0 < 5000) {
    delay(10);
  }
  moveForward();
}

// --- Sensor functions ---
float getUltrasonicDistanceCM() {
  digitalWrite(TRIG_PIN, LOW); 
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); 
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long dur = pulseIn(ECHO_PIN, HIGH, 30000UL);
  return (dur == 0) ? -1.0 : (dur / 2.0) * 0.0343;
}

float obstacleDistance() {
  return getUltrasonicDistanceCM();
}

// --- Display function ---
void updateDisplay(float distanceCovered) {
  lcd.setCursor(0,1); 
  lcd.print("State: "); 
  lcd.print((int)currentState); 
  lcd.print("       ");
  
  lcd.setCursor(0,2); 
  lcd.print("Dist: "); 
  lcd.print(distanceCovered,1); 
  lcd.print("cm   ");
  
  lcd.setCursor(0,3);
  if (currentState != STATE_COMPLETE) {
    lcd.print("Wheels: "); 
    lcd.print(wheelCount); 
    lcd.print("/4     ");
  }
}