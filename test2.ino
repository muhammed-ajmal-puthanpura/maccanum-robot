#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

// =====================================================
// 1. WI-FI CONFIGURATION
// =====================================================
const char* WIFI_SSID     = "KUNJITHA'S WIFI";
const char* WIFI_PASSWORD = "Rayan@123";

WiFiUDP udp;
const uint16_t UDP_PORT = 8888;

// =====================================================
// 2. MOTOR PINS
// =====================================================
const int PWM_FL = 25;
const int FL_1   = 26;
const int FL_2   = 27;

const int FR_1   = 14;
const int FR_2   = 12;
const int PWM_FR = 13;

const int PWM_RL = 32;
const int RL_1   = 19;
const int RL_2   = 33;

const int RR_1   = 5;
const int RR_2   = 18;
const int PWM_RR = 17;

const int STBY_DRIVER_1 = -1;
const int STBY_DRIVER_2 = -1;

// =====================================================
// 2b. ULTRASONIC SENSOR (HC-SR04)
// =====================================================
const int TRIG_PIN = 4;
const int ECHO_PIN = 2;                 // via 1k/2k divider to GND
const float OBSTACLE_DIST_CM = 10.0f;
const unsigned long ULTRA_CHECK_INTERVAL_MS = 50;
unsigned long lastUltraCheck = 0;
bool obstacleAlertSent = false;         // prevents repeated alerts per move

// =====================================================
// 3. MPU6050
// =====================================================
Adafruit_MPU6050 mpu;
const int I2C_SDA   = 21;
const int I2C_SCL   = 22;
const int GYRO_AXIS = 1;      // Y axis
float gyroBias = 0.0f;

const int CALIBRATION_SAMPLES  = 500;
const int CALIBRATION_DELAY_MS = 3;

const bool GYRO_DEBUG = true;

// =====================================================
// 4. SPEED CONFIGURATION
// =====================================================
const int speedLevels[]   = {0, 210, 225, 240, 250, 255};
const int MAX_SPEED_LEVEL = 5;

const int STRAIGHT_BOOST = 15;
const int STRAFE_BOOST   = 0;
const int DIAG_BOOST     = 0;
const int MIN_MOVE_PWM   = 210;
//220 (was 255): at full PWM the strafe overshot one cell and slipped/spun
// on the floor. Tune by hand: press STRAFE R once and measure - short of
// 20 cm? raise it (230/240); past 20 cm? lower it (205/210). Re-flash to apply.
const int STRAFE_FIXED_PWM = 220;

const int   TURN_PWM        = 190;
const int   TURN_SLOW_PWM   = 160;
const float SLOWDOWN_ANGLE_DEG = 25.0f;
const float TURN_TOLERANCE_DEG = 2.5f;
const unsigned long TURN_TIMEOUT_MS = 5000;
// Calibrated gyro-integrated angle that yields a physical ~90 deg turn on
// this robot (the raw integral reads low for this gyro axis/mounting).
// Verify with a square test: four R90 turns must end facing the start
// direction; nudge this value if not.
const float TURN_TARGET_DEG = 72.0f;
const unsigned long MAX_MOVE_MS = 5000UL;

int effectivePWM(char direction, int speedLevel) {
  if (direction == 'A' || direction == 'D') {
    return STRAFE_FIXED_PWM;
  }
  int base = speedLevels[speedLevel];
  int boost = 0;
  switch (direction) {
    case 'W': case 'S': boost = STRAIGHT_BOOST; break;
    case 'Q': case 'E': case 'Z': case 'C': boost = DIAG_BOOST; break;
    default: boost = 0;
  }
  int pwm = base + boost;
  if (pwm < MIN_MOVE_PWM) pwm = MIN_MOVE_PWM;
  if (pwm > 255) pwm = 255;
  return pwm;
}

// =====================================================
// 5. MOVEMENT STATE
// =====================================================
bool isMoving = false;
unsigned long movementEndTime = 0;
char currentDirection = 'X';
int currentSpeedLevel = 2;
bool turnActive = false;      // non-blocking gyro turn in progress (section 11)

IPAddress lastRemoteIP;
uint16_t  lastRemotePort = 0;

// =====================================================
// 6. GYRO HEADING CORRECTION
// =====================================================
float STRAIGHT_HEADING_KP = 15.0f;
const int MAX_STRAIGHT_CORRECTION = 80;

float STRAFE_HEADING_KP = 10.0f;
const int MAX_STRAFE_CORRECTION = 60;

float headingError = 0.0f;
unsigned long lastHeadingMicros = 0;
unsigned long lastDebugPrint = 0;

void resetHeadingCorrection() {
  headingError = 0.0f;
  lastHeadingMicros = micros();
  lastDebugPrint = millis();
}

float readGyroAxisDPS();
void driveWheels(int fl, int fr, int rl, int rr);

void applyHeadingCorrection() {
  if (!isMoving) return;

  // Straight/strafe only. TODO(hardware): diagonals Q/E/Z/C are NOT
  // corrected here - a speed differential across the FL+RR (or FR+RL)
  // pair barely yaws a square wheelbase because those thrust lines pass
  // near the centre. Correcting yaw mid-diagonal needs a different
  // actuation strategy tuned on the real robot.
  if (currentDirection != 'W' && currentDirection != 'S' &&
      currentDirection != 'A' && currentDirection != 'D') return;

  unsigned long now = micros();
  float dt = (now - lastHeadingMicros) / 1000000.0f;
  lastHeadingMicros = now;

  if (dt > 0.05f) dt = 0.001f;
  if (dt <= 0.0f) return;

  float gyroRate = readGyroAxisDPS() - gyroBias;
  headingError += gyroRate * dt;

  int correction = 0;
  int basePWM = 0;

  if (currentDirection == 'W' || currentDirection == 'S') {
    correction = (int)(STRAIGHT_HEADING_KP * headingError);
    correction = constrain(correction, -MAX_STRAIGHT_CORRECTION, MAX_STRAIGHT_CORRECTION);
    basePWM = effectivePWM(currentDirection, currentSpeedLevel);

    int leftPWM  = constrain(basePWM + correction, MIN_MOVE_PWM, 255);
    int rightPWM = constrain(basePWM - correction, MIN_MOVE_PWM, 255);

    if (currentDirection == 'W') {
      driveWheels(-leftPWM, -rightPWM, -leftPWM, -rightPWM);
    } else {
      driveWheels( leftPWM,  rightPWM,  leftPWM,  rightPWM);
    }
  }

  if (currentDirection == 'A' || currentDirection == 'D') {
    correction = (int)(STRAFE_HEADING_KP * headingError);
    correction = constrain(correction, -MAX_STRAFE_CORRECTION, MAX_STRAFE_CORRECTION);
    int p = STRAFE_FIXED_PWM;
    basePWM = p;

    if (currentDirection == 'A') {
      driveWheels(-p + correction,  p - correction,
                   p + correction, -p - correction);
    } else {
      driveWheels( p + correction, -p - correction,
                  -p + correction,  p - correction);
    }
  }

  if (GYRO_DEBUG && millis() - lastDebugPrint >= 100) {
    lastDebugPrint = millis();
    Serial.print("Dir=");
    Serial.print(currentDirection);
    Serial.print(" rate=");
    Serial.print(gyroRate, 2);
    Serial.print(" err=");
    Serial.print(headingError, 2);
    Serial.print(" corr=");
    Serial.print(correction);
    Serial.print(" base=");
    Serial.println(basePWM);
  }
}

// =====================================================
// 7. MOTOR CONTROL
// =====================================================
void setMotor(int pwmPin, int in1, int in2, int speedValue) {
  speedValue = constrain(speedValue, -255, 255);
  if (speedValue > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  } else if (speedValue < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }
  analogWrite(pwmPin, abs(speedValue));
}

void driveWheels(int fl, int fr, int rl, int rr) {
  setMotor(PWM_FL, FL_1, FL_2, fl);
  setMotor(PWM_FR, FR_1, FR_2, fr);
  setMotor(PWM_RL, RL_1, RL_2, rl);
  setMotor(PWM_RR, RR_1, RR_2, rr);
}

void stopRobot() {
  driveWheels(0, 0, 0, 0);
  isMoving = false;
  turnActive = false;         // cancel any in-flight turn
  currentDirection = 'X';
  movementEndTime = 0;
  headingError = 0.0f;
  obstacleAlertSent = false;
}

// =====================================================
// 8. MPU6050
// =====================================================
float readGyroAxisDPS() {
  sensors_event_t accel, gyro, temp;
  mpu.getEvent(&accel, &gyro, &temp);
  float value;
  if (GYRO_AXIS == 0)      value = gyro.gyro.x;
  else if (GYRO_AXIS == 1) value = gyro.gyro.y;
  else                     value = gyro.gyro.z;
  return value * 180.0f / PI;
}

void calibrateGyroscope() {
  Serial.println();
  Serial.println("Gyroscope calibration. Keep robot still.");
  stopRobot();
  delay(500);
  double total = 0.0;
  for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
    total += readGyroAxisDPS();
    delay(CALIBRATION_DELAY_MS);
  }
  gyroBias = total / CALIBRATION_SAMPLES;
  Serial.print("Gyro bias: ");
  Serial.println(gyroBias, 4);
  Serial.print("Current gyro reading after calibration (should be ~0): ");
  Serial.println(readGyroAxisDPS() - gyroBias, 4);
}

// =====================================================
// 9. MECANUM MOVEMENT PATTERNS
// =====================================================
void moveForward(int pwm)    { driveWheels(-pwm, -pwm, -pwm, -pwm); }
void moveBackward(int pwm)   { driveWheels( pwm,  pwm,  pwm,  pwm); }
void strafeLeft(int pwm)     { driveWheels(-pwm,  pwm,  pwm, -pwm); }
void strafeRight(int pwm)    { driveWheels( pwm, -pwm, -pwm,  pwm); }
void diagFwdLeft(int pwm)    { driveWheels(   -pwm, 0, 0,    -pwm); }
void diagFwdRight(int pwm)   { driveWheels(0,    -pwm,    -pwm, 0); }
void diagBackLeft(int pwm)   { driveWheels(   0,  pwm,  pwm,    0); }
void diagBackRight(int pwm)  { driveWheels( pwm,    0,    0,  pwm); }

// =====================================================
// 9b. ULTRASONIC FUNCTIONS
// =====================================================
float getDistanceCM() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 30000);  // 30ms timeout (~5m)
  if (duration == 0) return 999.0f;
  return (duration * 0.0343f) / 2.0f;
}

bool checkObstacle() {
  float dist = getDistanceCM();
  return (dist > 0.0f && dist < OBSTACLE_DIST_CM);
}

void sendObstacleAlert() {
  stopRobot();
  if (lastRemotePort == 0) return;
  udp.beginPacket(lastRemoteIP, lastRemotePort);
  udp.print("OBSTACLE_DETECTED");
  udp.endPacket();
  Serial.println(">>> OBSTACLE_DETECTED sent");
}

// =====================================================
// 10. UDP HELPERS
// =====================================================
void sendReply(IPAddress remoteIP, uint16_t remotePort, const char* message) {
  udp.beginPacket(remoteIP, remotePort);
  udp.write(reinterpret_cast<const uint8_t*>(message), strlen(message));
  udp.endPacket();
}


// =====================================================
// 11. TURNING CONTROL (non-blocking state machine)
// =====================================================
// Turns advance from loop() via updateTurn(), so Wi-Fi maintenance, serial
// logging and UDP packet processing keep running while the robot rotates.
// The reply (TURN_DONE / ERROR) is sent asynchronously when the turn ends.
// Obstacle alerts stay disabled while turnActive: the robot would stop at an
// arbitrary angle the host cannot map back to the grid (same behaviour as
// the old blocking implementation).
float turnTargetDeg        = 0.0f;
float turnAccumDeg         = 0.0f;
unsigned long turnPrevMicros = 0;
unsigned long turnStartMs    = 0;
IPAddress turnRemoteIP;
uint16_t  turnRemotePort    = 0;

void startTurn(float targetAngle, IPAddress remoteIP, uint16_t remotePort) {
  stopRobot();                       // clears any previous turn
  turnTargetDeg   = targetAngle;
  turnAccumDeg    = 0.0f;
  turnPrevMicros  = micros();
  turnStartMs     = millis();
  turnRemoteIP    = remoteIP;
  turnRemotePort  = remotePort;
  turnActive      = true;

  Serial.print("Turning toward ");
  Serial.print(targetAngle);
  Serial.println(" deg.");

  if (targetAngle > 0) {
    driveWheels( TURN_PWM, -TURN_PWM,  TURN_PWM, -TURN_PWM);
    currentDirection = 'E';
  } else {
    driveWheels(-TURN_PWM,  TURN_PWM, -TURN_PWM,  TURN_PWM);
    currentDirection = 'Q';
  }
  isMoving = true;
}

void updateTurn() {
  if (!turnActive) return;

  unsigned long now = micros();
  float dt = (now - turnPrevMicros) / 1000000.0f;
  turnPrevMicros = now;

  float gyroRate = readGyroAxisDPS() - gyroBias;
  turnAccumDeg += gyroRate * dt;
  float remaining = turnTargetDeg - turnAccumDeg;

  if (fabs(remaining) <= TURN_TOLERANCE_DEG) {
    stopRobot();                     // clears turnActive
    Serial.print("Turn done. Est angle: ");
    Serial.println(turnAccumDeg, 2);
    sendReply(turnRemoteIP, turnRemotePort, "TURN_DONE");
    return;
  }

  if (fabs(remaining) <= SLOWDOWN_ANGLE_DEG) {
    int pwm = TURN_SLOW_PWM;
    if (turnTargetDeg > 0) driveWheels( pwm, -pwm,  pwm, -pwm);
    else                   driveWheels(-pwm,  pwm, -pwm,  pwm);
  }

  if (millis() - turnStartMs >= TURN_TIMEOUT_MS) {
    stopRobot();
    Serial.println("ERROR: TURN_TIMEOUT");
    sendReply(turnRemoteIP, turnRemotePort, "ERROR: TURN_TIMEOUT");
  }
}

// =====================================================
// 12. TIMED MOVEMENT
// =====================================================
void startTimedMovement(char direction, int speedLevel, unsigned long duration) {
  stopRobot();

  currentSpeedLevel = speedLevel;
  int pwm = effectivePWM(direction, speedLevel);

  switch (direction) {
    case 'W': moveForward(pwm);    break;
    case 'S': moveBackward(pwm);   break;
    case 'A': strafeLeft(pwm);     break;
    case 'D': strafeRight(pwm);    break;
    case 'Q': diagFwdLeft(pwm);    break;
    case 'E': diagFwdRight(pwm);   break;
    case 'Z': diagBackLeft(pwm);   break;
    case 'C': diagBackRight(pwm);  break;
    default:
      stopRobot();
      return;
  }

  currentDirection = direction;
  isMoving = true;
  movementEndTime = millis() + duration;
  obstacleAlertSent = false;
  resetHeadingCorrection();

  Serial.print(">>> START Dir=");  Serial.print(direction);
  Serial.print(" PWM=");           Serial.print(pwm);
  Serial.print(" ms=");            Serial.println(duration);
}

// =====================================================
// 13. COMMAND PROCESSING
// =====================================================
void processCommand(const char* raw, IPAddress remoteIP, uint16_t remotePort) {
  lastRemoteIP   = remoteIP;
  lastRemotePort = remotePort;

  char cmd[64];
  strncpy(cmd, raw, sizeof(cmd) - 1);
  cmd[sizeof(cmd) - 1] = '\0';
  int n = strlen(cmd);
  while (n > 0 && (cmd[n - 1] == '\n' || cmd[n - 1] == '\r' ||
                   cmd[n - 1] == ' '  || cmd[n - 1] == '\t')) {
    cmd[--n] = '\0';
  }
  for (int i = 0; cmd[i]; i++) cmd[i] = toupper(cmd[i]);

  Serial.print("RX: "); Serial.println(cmd);

  if (strcmp(cmd, "PING") == 0) {
    sendReply(remoteIP, remotePort, "PONG");
    return;
  }
  if (strcmp(cmd, "X0") == 0 || strcmp(cmd, "X") == 0) {
    stopRobot();
    sendReply(remoteIP, remotePort, "STOPPED");
    return;
  }
  if (strcmp(cmd, "R90") == 0 || strcmp(cmd, "L90") == 0) {
    if (turnActive) {
      sendReply(remoteIP, remotePort, "ERROR: BUSY");
      return;
    }
    // Reply (TURN_DONE / ERROR) is sent later by updateTurn().
    startTurn(cmd[0] == 'R' ? TURN_TARGET_DEG : -TURN_TARGET_DEG,
              remoteIP, remotePort);
    return;
  }

  if (n >= 4) {
    char dir = cmd[0];
    bool validDir = (dir == 'W' || dir == 'S' || dir == 'A' || dir == 'D' ||
                     dir == 'Q' || dir == 'E' || dir == 'Z' || dir == 'C');
    if (validDir) {
      char* comma = strchr(cmd, ',');
      if (!comma) {
        sendReply(remoteIP, remotePort, "ERROR: BAD_FORMAT");
        return;
      }
      *comma = '\0';
      int  speedLevel = atoi(cmd + 1);
      long duration   = atol(comma + 1);

      if (speedLevel < 1 || speedLevel > MAX_SPEED_LEVEL || duration <= 0) {
        sendReply(remoteIP, remotePort, "ERROR: BAD_ARGUMENT");
        return;
      }
      unsigned long dur = (unsigned long)duration;
      if (dur > MAX_MOVE_MS) dur = MAX_MOVE_MS;

      if (turnActive) {
        sendReply(remoteIP, remotePort, "ERROR: BUSY");
        return;
      }

      // -------- PRE-MOVE OBSTACLE CHECK --------
      // Block forward-facing moves (W/Q/E) if obstacle already in front
      if (dir == 'W' || dir == 'Q' || dir == 'E') {
        float dist = getDistanceCM();
        Serial.print("Pre-move distance: ");
        Serial.print(dist);
        Serial.println(" cm");
        if (dist > 0.0f && dist < OBSTACLE_DIST_CM) {
          Serial.println(">>> BLOCKED: obstacle already in front");
          stopRobot();
          sendReply(remoteIP, remotePort, "OBSTACLE_DETECTED");
          return;
        }
      }

      startTimedMovement(dir, speedLevel, dur);
      sendReply(remoteIP, remotePort, "MOVE_STARTED");
      return;
    }
  }

  sendReply(remoteIP, remotePort, "ERROR: UNKNOWN_COMMAND");
}
// =====================================================
// 14. WI-FI
// =====================================================
void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting Wi-Fi");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
    delay(400);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Connected. IP: ");
    Serial.println(WiFi.localIP());
    udp.begin(UDP_PORT);
    Serial.print("UDP port: ");
    Serial.println(UDP_PORT);
  } else {
    Serial.println("Wi-Fi connection failed.");
  }
}

// =====================================================
// 15. SETUP
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(200);

  int pins[] = {PWM_FL, FL_1, FL_2, PWM_FR, FR_1, FR_2,
                PWM_RL, RL_1, RL_2, PWM_RR, RR_1, RR_2};
  for (unsigned i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
    pinMode(pins[i], OUTPUT);
  }
  if (STBY_DRIVER_1 >= 0) {
    pinMode(STBY_DRIVER_1, OUTPUT);
    digitalWrite(STBY_DRIVER_1, HIGH);
  }
  if (STBY_DRIVER_2 >= 0) {
    pinMode(STBY_DRIVER_2, OUTPUT);
    digitalWrite(STBY_DRIVER_2, HIGH);
  }

  // Ultrasonic pins
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  stopRobot();

  Wire.begin(I2C_SDA, I2C_SCL);
  if (!mpu.begin(0x68, &Wire)) {
    Serial.println("ERROR: MPU6050 not detected.");
    while (true) { stopRobot(); delay(100); }
  }
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  Serial.println("MPU6050 OK.");

  connectWiFi();
  calibrateGyroscope();

  Serial.println("ROBOT_READY");
}

// =====================================================
// 16. MAIN LOOP
// =====================================================
void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    stopRobot();
    Serial.println("Wi-Fi lost. Reconnecting...");
    WiFi.reconnect();
    unsigned long t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
      delay(300);
    }
    if (WiFi.status() == WL_CONNECTED) {
      Serial.print("Reconnected. IP: ");
      Serial.println(WiFi.localIP());
      udp.begin(UDP_PORT);
    }
    return;
  }

  if (isMoving && !turnActive && (long)(millis() - movementEndTime) >= 0) {
    stopRobot();
    Serial.println("MOVEMENT_COMPLETE");
  }

  if (turnActive) {
    updateTurn();               // advance the non-blocking gyro turn
  }

  if (isMoving) {
    applyHeadingCorrection();
  }

  // -------- ALWAYS check ultrasonic (moving or idle) --------
  if (millis() - lastUltraCheck >= ULTRA_CHECK_INTERVAL_MS) {
    lastUltraCheck = millis();
    bool blocked = checkObstacle();

    if (blocked && isMoving && !turnActive && !obstacleAlertSent) {
      // Forward-facing moves only, never mid-turn: an arbitrary stop angle
      // cannot be mapped back to the grid cell in front of the robot.
      if (currentDirection == 'W' || currentDirection == 'Q' || currentDirection == 'E') {
        obstacleAlertSent = true;
        sendObstacleAlert();
      }
    }
  }

  int packetSize = udp.parsePacket();
  if (packetSize > 0) {
    IPAddress remoteIP   = udp.remoteIP();
    uint16_t  remotePort = udp.remotePort();
    char incoming[128];
    int len = udp.read(incoming, sizeof(incoming) - 1);
    if (len > 0) {
      incoming[len] = '\0';
      processCommand(incoming, remoteIP, remotePort);
    }
  }

  delay(1);
}