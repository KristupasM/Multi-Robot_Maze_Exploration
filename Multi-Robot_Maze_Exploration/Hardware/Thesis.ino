#include <WiFi.h>
#include <Wire.h>
#include <VL53L1X.h>
#include <math.h>

// WiFi / TCP 
const char*    ssid           = "NetworkName";
const char*    password       = "NetworkPassword";
IPAddress      controllerIP(172, 20, 10, 4);
const uint16_t controllerPort = 7777;
#define ROBOT_ID 1


// Per-robot constants
#if ROBOT_ID == 1
  constexpr float timePerCmMs          = 56.0f;
  constexpr float gyroBiasDps          = 0.364160f;
  constexpr int   leftTrim             = 0;
  constexpr int   rightTrim            = 0;
  constexpr bool  LEFT_WHEEL_IS_MOTOR1  = false;
  constexpr bool  RIGHT_WHEEL_IS_MOTOR1 = true;
  constexpr int   LEFT_FORWARD_SIGN     = +1;
  constexpr int   RIGHT_FORWARD_SIGN    = +1;
  constexpr int   XSHUT_FRONT_PIN       = D3;
  constexpr int   XSHUT_LEFT_PIN        = D2;
  constexpr int   XSHUT_RIGHT_PIN       = D4;

  // Drive / wall tuning
  constexpr int   MOTOR_SPEED           = 100;
  constexpr int   SIDE_WALL_RAW_MIN_MM  = 40;
  constexpr int   SIDE_WALL_RAW_MAX_MM  = 1200;
  constexpr int   SIDE_CELL_PITCH_MM    = 200;
  constexpr int   SIDE_WALL_BASE_MM     = 75;
  constexpr int   SIDE_WALL_NORM_MIN_MM = 10;
  constexpr int   SIDE_WALL_NORM_MAX_MM = 100;
  constexpr int   SIDE_DEADBAND_MM      = 6;
  constexpr float WALL_CENTER_KP        = 0.6f;
  constexpr float WALL_CENTER_KD        = 0.2f;
  constexpr int   WALL_CENTER_MAX_CORR  = 20;

  // Turn PD
  constexpr float TURN_KP               = 0.8f;
  constexpr float TURN_KD               = 0.005f;
  constexpr int   TURN_MIN_SPEED        = 35;
  constexpr int   TURN_MAX_SPEED        = 70;
  constexpr float TURN_SETTLE_DEG       = 1.5f;
  constexpr float TURN_SETTLE_DPS       = 5.0f;
  constexpr unsigned long TURN_TIMEOUT_MS  = 3000;
  constexpr unsigned long TURN_SETTLE_HOLD = 100;
  constexpr float YAW_SIGN = +1.0f;

#elif ROBOT_ID == 2
  constexpr float timePerCmMs          = 60.0f;
  constexpr float gyroBiasDps          = 0.491013f;
  constexpr int   leftTrim             = 0;
  constexpr int   rightTrim            = 0;
  constexpr bool  LEFT_WHEEL_IS_MOTOR1  = true;
  constexpr bool  RIGHT_WHEEL_IS_MOTOR1 = false;
  constexpr int   LEFT_FORWARD_SIGN     = -1;
  constexpr int   RIGHT_FORWARD_SIGN    = -1;
  constexpr int   XSHUT_FRONT_PIN       = D3;
  constexpr int   XSHUT_LEFT_PIN        = D2;
  constexpr int   XSHUT_RIGHT_PIN       = D4;

  // Drive / wall tuning
  constexpr int   MOTOR_SPEED           = 100;
  constexpr int   SIDE_WALL_RAW_MIN_MM  = 40;
  constexpr int   SIDE_WALL_RAW_MAX_MM  = 1200;
  constexpr int   SIDE_CELL_PITCH_MM    = 200;
  constexpr int   SIDE_WALL_BASE_MM     = 71;
  constexpr int   SIDE_WALL_NORM_MIN_MM = 50;
  constexpr int   SIDE_WALL_NORM_MAX_MM = 90;
  constexpr int   SIDE_DEADBAND_MM      = 6;
  constexpr float WALL_CENTER_KP        = 0.60f;
  constexpr float WALL_CENTER_KD        = 0.1f;
  constexpr int   WALL_CENTER_MAX_CORR  = 14;

  // Turn PD
  constexpr float TURN_KP               = 1.6f;
  constexpr float TURN_KD               = 0.005f;
  constexpr int   TURN_MIN_SPEED        = 40;
  constexpr int   TURN_MAX_SPEED        = 80;
  constexpr float TURN_SETTLE_DEG       = 1.5f;
  constexpr float TURN_SETTLE_DPS       = 5.0f;
  constexpr unsigned long TURN_TIMEOUT_MS  = 3000;
  constexpr unsigned long TURN_SETTLE_HOLD = 100;
  constexpr float YAW_SIGN = -1.0f;

#elif ROBOT_ID == 3
  constexpr float timePerCmMs          = 66.0f;
  constexpr float gyroBiasDps          = 0.404259f;
  constexpr int   leftTrim             = 0;
  constexpr int   rightTrim            = 0;
  constexpr bool  LEFT_WHEEL_IS_MOTOR1  = false;
  constexpr bool  RIGHT_WHEEL_IS_MOTOR1 = true;
  constexpr int   LEFT_FORWARD_SIGN     = +1;
  constexpr int   RIGHT_FORWARD_SIGN    = +1;
  constexpr int   XSHUT_FRONT_PIN       = D2;
  constexpr int   XSHUT_LEFT_PIN        = D3;
  constexpr int   XSHUT_RIGHT_PIN       = D4;

  // Drive / wall tuning
  constexpr int   MOTOR_SPEED           = 100;
  constexpr int   SIDE_WALL_RAW_MIN_MM  = 40;
  constexpr int   SIDE_WALL_RAW_MAX_MM  = 1200;
  constexpr int   SIDE_CELL_PITCH_MM    = 200;
  constexpr int   SIDE_WALL_BASE_MM     = 71;
  constexpr int   SIDE_WALL_NORM_MIN_MM = 50; 
  constexpr int   SIDE_WALL_NORM_MAX_MM = 90;
  constexpr int   SIDE_DEADBAND_MM      = 6;
  constexpr float WALL_CENTER_KP        = 0.60f;
  constexpr float WALL_CENTER_KD        = 0.1f;
  constexpr int   WALL_CENTER_MAX_CORR  = 14;

  // Turn PD
  constexpr float TURN_KP               = 1.6f;
  constexpr float TURN_KD               = 0.005f;
  constexpr int   TURN_MIN_SPEED        = 40;
  constexpr int   TURN_MAX_SPEED        = 80;
  constexpr float TURN_SETTLE_DEG       = 1.5f;
  constexpr float TURN_SETTLE_DPS       = 5.0f;
  constexpr unsigned long TURN_TIMEOUT_MS  = 3000;
  constexpr unsigned long TURN_SETTLE_HOLD = 100;
  constexpr float YAW_SIGN = -1.0f;
#endif

// I2C pins
constexpr int SDA_PIN = A4;
constexpr int SCL_PIN = A5;

// VL53L1X addresses
constexpr uint8_t ADDR_FRONT = 0x30;
constexpr uint8_t ADDR_LEFT  = 0x31;
constexpr uint8_t ADDR_RIGHT = 0x32;

VL53L1X tofFront, tofLeft, tofRight;
bool tof_ok_front = false, tof_ok_left = false, tof_ok_right = false;

int  lastFrontMm = -1, lastLeftMm = -1, lastRightMm = -1;
int  badFront = 0, badLeft = 0, badRight = 0;
bool frontValid = false, leftValid = false, rightValid = false;
bool tofFrameUpdated = false;

// Moving average filter for ToF readings
constexpr float TOF_EMA_ALPHA = 0.3f;
float emaFront = -1, emaLeft = -1, emaRight = -1;

constexpr int           STOP_DISTANCE_MM = 60;
constexpr unsigned long TOF_POLL_MS      = 70;
constexpr int           TOF_BAD_LIMIT    = 10;

// IMU
constexpr uint8_t IMU_ADDR      = 0x69;
constexpr uint8_t WHO_EXPECTED  = 0xEA;
constexpr uint8_t REG_BANK_SEL  = 0x7F;
constexpr uint8_t WHO_AM_I      = 0x00;
constexpr uint8_t PWR_MGMT_1    = 0x06;
constexpr uint8_t PWR_MGMT_2    = 0x07;
constexpr uint8_t GYRO_XOUT_H   = 0x33;
constexpr uint8_t GYRO_CONFIG_1 = 0x01;

bool  imu_ok     = false;
float gz_bias    = 0.0f;
float yawDeg     = 0.0f;
float yawRateDps = 0.0f;
unsigned long lastMicros = 0;

// Motor pins 
constexpr int DIR1_PIN    = D7;
constexpr int DIR2_PIN    = D8;
constexpr int PWM1_PIN    = D9;
constexpr int PWM2_PIN    = D10;

// Drive / turn constants 
constexpr int   DRIVE_CELL_MM = 220;
constexpr float DRIVE_CELL_CM = DRIVE_CELL_MM / 10.0f;

// Grid pose
int pose_r   = 0;
int pose_c   = 0;
int pose_hdg = 0;   // 0=N 1=E 2=S 3=W

// TCP state 
WiFiClient    client;
String        inLine;
unsigned long lastConnAttemptMs = 0;
bool          waitingAck        = false;
uint32_t      pendingAckSeq     = 0;
unsigned long lastStatusSentMs  = 0;
uint8_t       resendCount       = 0;
const unsigned long ACK_TIMEOUT_MS = 1500;
const uint8_t       MAX_RESENDS    = 8;
String lastStatusLine;
bool   motorsAreRunning = false;


//  HELPERS
static inline int16_t toInt16(uint8_t hi, uint8_t lo) {
  return (int16_t)((uint16_t)(hi << 8) | lo);
}

static float wrap360(float d) {
  while (d <    0.0f) d += 360.0f;
  while (d >= 360.0f) d -= 360.0f;
  return d;
}

static float shortestAngle(float cur, float tgt) {
  float d = tgt - cur;
  while (d >  180.0f) d -= 360.0f;
  while (d < -180.0f) d += 360.0f;
  return d;
}

static float yawForHeading(int h) {
  return (float)(((h % 4) + 4) % 4 * 90);
}

static char headingChar(int h) {
  static const char T[4] = {'N','E','S','W'};
  return T[((h % 4) + 4) % 4];
}

static int headingFromChar(char c) {
  if (c == 'N') return 0;
  if (c == 'E') return 1;
  if (c == 'S') return 2;
  return 3;
}

static int leftOf(int h)  { return (h + 3) % 4; }
static int rightOf(int h) { return (h + 1) % 4; }
static int backOf(int h)  { return (h + 2) % 4; }

static unsigned long driveMsForCell() {
  return (unsigned long)(DRIVE_CELL_CM * timePerCmMs);
}

static void i2cBusClear() {
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, INPUT_PULLUP);
  delay(5);
  if (digitalRead(SDA_PIN) == LOW) {
    pinMode(SCL_PIN, OUTPUT);
    for (int i = 0; i < 9; i++) {
      digitalWrite(SCL_PIN, HIGH); delayMicroseconds(5);
      digitalWrite(SCL_PIN, LOW);  delayMicroseconds(5);
    }
    pinMode(SCL_PIN, INPUT_PULLUP);
    delay(5);
  }
}


static bool normalizeSideWallMm(int rawMm, int &normMm) {
  if (rawMm < SIDE_WALL_RAW_MIN_MM || rawMm > SIDE_WALL_RAW_MAX_MM) return false;

  int k = (int)lroundf((rawMm - SIDE_WALL_BASE_MM) / (float)SIDE_CELL_PITCH_MM);
  normMm = rawMm - k * SIDE_CELL_PITCH_MM;

  return (normMm >= SIDE_WALL_NORM_MIN_MM && normMm <= SIDE_WALL_NORM_MAX_MM);
}


//  MOTORS
static void motorSetRaw(bool useMotor1, int speed) {
  speed = constrain(speed, -255, 255);
  int dPin = useMotor1 ? DIR1_PIN : DIR2_PIN;
  int pPin = useMotor1 ? PWM1_PIN : PWM2_PIN;
  if (speed >= 0) { digitalWrite(dPin, HIGH); analogWrite(pPin,  speed); }
  else            { digitalWrite(dPin, LOW);  analogWrite(pPin, -speed); }
}

static void setLeftWheel(int s) {
  motorSetRaw(LEFT_WHEEL_IS_MOTOR1,  LEFT_FORWARD_SIGN  * s);
}
static void setRightWheel(int s) {
  motorSetRaw(RIGHT_WHEEL_IS_MOTOR1, RIGHT_FORWARD_SIGN * s);
}

static void motorsStop() {
  analogWrite(PWM1_PIN, 0);
  analogWrite(PWM2_PIN, 0);
}

static void motorsForward(int base, int corr = 0) {
  setLeftWheel (constrain(base + leftTrim  - corr, 0, 255));
  setRightWheel(constrain(base + rightTrim + corr, 0, 255));
}

static void motorsTurnCW (int s) { setLeftWheel(+s); setRightWheel(-s); }
static void motorsTurnCCW(int s) { setLeftWheel(-s); setRightWheel(+s); }


//  IMU
static bool imuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission(true) == 0;
}

static bool imuReadBytes(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(IMU_ADDR, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

static bool imuSelectBank(uint8_t bank) {
  return imuWriteReg(REG_BANK_SEL, (uint8_t)(bank << 4));
}

static bool imuInit() {
  if (!imuSelectBank(0)) return false;
  uint8_t who = 0;
  if (!imuReadBytes(WHO_AM_I, &who, 1) || who != WHO_EXPECTED) {
    Serial.print("IMU WHO_AM_I=0x"); Serial.println(who, HEX);
    return false;
  }
  imuWriteReg(PWR_MGMT_1, 0x80); delay(100);
  imuWriteReg(PWR_MGMT_1, 0x01); delay(10);
  imuWriteReg(PWR_MGMT_2, 0x00); delay(10);
  if (!imuSelectBank(2)) return false;
  imuWriteReg(GYRO_CONFIG_1, 0x00); delay(10);
  imuSelectBank(0);
  Serial.println("IMU OK");
  return true;
}

static bool imuReadGzDps(float &out) {
  if (!imuSelectBank(0)) return false;
  uint8_t b[6];
  if (!imuReadBytes(GYRO_XOUT_H, b, 6)) return false;
  out = (float)toInt16(b[4], b[5]) / 131.0f;
  return true;
}

static void applyGyroBias() {
  gz_bias = gyroBiasDps;
  Serial.print("gz_bias = "); Serial.print(gz_bias, 6); Serial.println(" deg/s");
}

static void updateYaw() {
  if (!imu_ok) return;
  unsigned long nowUs = micros();
  float dt = (nowUs - lastMicros) / 1e6f;
  lastMicros = nowUs;
  if (dt <= 0.0f || dt > 0.2f) dt = 0.005f;

  float gz;
  if (imuReadGzDps(gz)) {
    yawRateDps = YAW_SIGN * gz - gz_bias;
    yawDeg = wrap360(yawDeg + yawRateDps * dt);
  }
}


//  ToF
static void tofAllResetLow() {
  pinMode(XSHUT_FRONT_PIN, OUTPUT);
  pinMode(XSHUT_LEFT_PIN,  OUTPUT);
  pinMode(XSHUT_RIGHT_PIN, OUTPUT);
  digitalWrite(XSHUT_FRONT_PIN, LOW);
  digitalWrite(XSHUT_LEFT_PIN,  LOW);
  digitalWrite(XSHUT_RIGHT_PIN, LOW);
}

static bool tofBringUpOne(VL53L1X &s, int xpin, uint8_t addr, const char *name) {
  digitalWrite(xpin, HIGH); delay(200);
  s.setTimeout(500);
  if (!s.init()) {
    Serial.print(name); Serial.println(" init failed");
    return false;
  }
  s.setAddress(addr); delay(10);
  s.setDistanceMode(VL53L1X::Short);
  s.setMeasurementTimingBudget(50000);
  s.startContinuous(60);
  Serial.print(name); Serial.print(" OK addr=0x"); Serial.println(addr, HEX);
  return true;
}

static bool tofSetupAll() {
  tof_ok_front = tof_ok_left = tof_ok_right = false;
  tofFront = VL53L1X(); tofLeft = VL53L1X(); tofRight = VL53L1X();
  tofAllResetLow(); delay(250);

  if (!tofBringUpOne(tofFront, XSHUT_FRONT_PIN, ADDR_FRONT, "Front")) {
    tofAllResetLow(); return false;
  }
  tof_ok_front = true;

  if (!tofBringUpOne(tofLeft, XSHUT_LEFT_PIN, ADDR_LEFT, "Left")) {
    tofAllResetLow(); return false;
  }
  tof_ok_left = true;

  if (!tofBringUpOne(tofRight, XSHUT_RIGHT_PIN, ADDR_RIGHT, "Right")) {
    tofAllResetLow(); return false;
  }
  tof_ok_right = true;

  badFront = badLeft = badRight = 0;
  frontValid = leftValid = rightValid = false;
  lastFrontMm = lastLeftMm = lastRightMm = -1;
  emaFront = emaLeft = emaRight = -1;
  return true;
}

static void updateToFReadings() {
  static unsigned long lastPoll = 0;
  unsigned long now = millis();
  tofFrameUpdated = false;
  if (now - lastPoll < TOF_POLL_MS) return;
  lastPoll = now;
  tofFrameUpdated = true;

  auto readOne = [](VL53L1X &s, bool ok, int &mm, bool &valid, int &bad, float &ema) {
    if (!ok) { valid = false; return; }
    uint16_t v = s.read();
    if (s.timeoutOccurred() || v == 0) { valid = false; bad++; }
    else {
      float raw = (float)v;
      if (ema < 0) ema = raw;
      else         ema += TOF_EMA_ALPHA * (raw - ema);
      mm = (int)(ema + 0.5f);
      valid = true; bad = 0;
    }
  };

  readOne(tofFront, tof_ok_front, lastFrontMm, frontValid,  badFront,  emaFront);
  readOne(tofLeft,  tof_ok_left,  lastLeftMm,  leftValid,   badLeft,   emaLeft);
  readOne(tofRight, tof_ok_right, lastRightMm, rightValid,  badRight,  emaRight);

  if (badFront >= TOF_BAD_LIMIT || badLeft >= TOF_BAD_LIMIT || badRight >= TOF_BAD_LIMIT) {
    Serial.println("ToF errors → reinit");
    tofSetupAll();
  }
}


//  WALL STEERING PD
static float wallPD_lastErr = 0.0f;
static bool  wallPD_init    = false;
static int   lastNormLeftMm = -1;
static int   lastNormRightMm = -1;

static void resetWallPD() {
  wallPD_lastErr = 0.0f;
  wallPD_init    = false;
  lastNormLeftMm = -1;
  lastNormRightMm = -1;
}

static int computeWallCorr() {
  int normL = -1, normR = -1;
  bool lOk = leftValid  && normalizeSideWallMm(lastLeftMm,  normL);
  bool rOk = rightValid && normalizeSideWallMm(lastRightMm, normR);

  if (!lOk || !rOk) {
    wallPD_init = false;
    lastNormLeftMm = -1;
    lastNormRightMm = -1;
    return 0;
  }

  lastNormLeftMm = normL;
  lastNormRightMm = normR;

  int errMm = normL - normR;
  if (abs(errMm) < SIDE_DEADBAND_MM) errMm = 0;

  float corr = WALL_CENTER_KP * (float)errMm;

  if (tofFrameUpdated && wallPD_init) {
    float derr = ((float)errMm - wallPD_lastErr) / (TOF_POLL_MS / 1000.0f);
    corr += WALL_CENTER_KD * derr;
  }

  wallPD_init    = true;
  wallPD_lastErr = (float)errMm;

  return constrain((int)lroundf(corr), -WALL_CENTER_MAX_CORR, WALL_CENTER_MAX_CORR);
}


//  Turn to global 90°
static void spinToYaw(float targetYaw) {
  if (!imu_ok) {
    constexpr int blindTurn90Ms = 400;
    float rem = shortestAngle(yawDeg, targetYaw);
    if (rem > 0) motorsTurnCW(TURN_MIN_SPEED);
    else         motorsTurnCCW(TURN_MIN_SPEED);
    delay(blindTurn90Ms);
    motorsStop();
    yawDeg = targetYaw;
    return;
  }

  unsigned long startMs    = millis();
  bool          settled    = false;
  unsigned long settledAt  = 0;

  while (millis() - startMs < TURN_TIMEOUT_MS) {
    updateYaw();

    float rem    = shortestAngle(yawDeg, targetYaw);
    float absRem = fabsf(rem);

    if (absRem <= TURN_SETTLE_DEG && fabsf(yawRateDps) <= TURN_SETTLE_DPS) {
      if (!settled) { settled = true; settledAt = millis(); }
      if (millis() - settledAt >= TURN_SETTLE_HOLD) break;
    } else {
      settled = false;
    }

    float u   = TURN_KP * rem - TURN_KD * yawRateDps;
    int   mag = constrain((int)lroundf(fabsf(u)), TURN_MIN_SPEED, TURN_MAX_SPEED);

    if (u >= 0.0f) motorsTurnCW(mag);
    else           motorsTurnCCW(mag);

    delay(4);
  }

  motorsStop();
  delay(150);

  for (int i = 0; i < 3; i++) { updateToFReadings(); delay(TOF_POLL_MS); }

  yawDeg = targetYaw;
  Serial.print("Turn done → yaw snapped to "); Serial.println(targetYaw, 0);
}


// Gyro heading correction during drive
constexpr float DRIVE_YAW_KP      = 1.2f;
constexpr int   DRIVE_YAW_MAX_CORR = 12;

constexpr int   FRONT_WALL_APPROACH_MM = 120;
constexpr int   FRONT_WALL_TARGET_MM   = 70;

static void driveOneCell() {
  unsigned long driveMs = driveMsForCell();
  Serial.print("driveOneCell "); Serial.print(driveMs); Serial.println(" ms");

  resetWallPD();
  motorsAreRunning = true;
  unsigned long startMs = millis();
  unsigned long lastDbg = 0;

  float driveTargetYaw = yawForHeading(pose_hdg);

  while (millis() - startMs < driveMs) {
    updateToFReadings();
    updateYaw();
    unsigned long elapsed = millis() - startMs;

    // Emergency obstacle stop
    if (frontValid && lastFrontMm > 0 && lastFrontMm <= STOP_DISTANCE_MM) {
      Serial.println("OBSTACLE — emergency stop");
      motorsStop();
      motorsAreRunning = false;
      if (elapsed >= driveMs / 2) {
        switch (pose_hdg) {
          case 0: pose_r += 1; break;
          case 1: pose_c += 1; break;
          case 2: pose_r -= 1; break;
          case 3: pose_c -= 1; break;
        }
        Serial.print("Cell done (obs stop). r="); Serial.print(pose_r);
        Serial.print(" c="); Serial.println(pose_c);
      }
      return;
    }

    if (elapsed >= driveMs * 2 / 5
        && frontValid && lastFrontMm > 0
        && lastFrontMm <= FRONT_WALL_APPROACH_MM
        && lastFrontMm <= FRONT_WALL_TARGET_MM) {
      Serial.print("Front wall precise stop at "); Serial.print(lastFrontMm); Serial.println(" mm");
      motorsStop();
      motorsAreRunning = false;
      switch (pose_hdg) {
        case 0: pose_r += 1; break;
        case 1: pose_c += 1; break;
        case 2: pose_r -= 1; break;
        case 3: pose_c -= 1; break;
      }
      Serial.print("Cell done (wall stop). r="); Serial.print(pose_r);
      Serial.print(" c="); Serial.println(pose_c);
      return;
    }

    // Combine wall-centering PD and gyro heading correction
    int wallCorr = computeWallCorr();

    // Gyro heading correction
    float yawErr  = shortestAngle(yawDeg, driveTargetYaw);
    int   yawCorr = constrain((int)lroundf(DRIVE_YAW_KP * yawErr), -DRIVE_YAW_MAX_CORR, DRIVE_YAW_MAX_CORR);

    int totalCorr = (wallCorr != 0) ? wallCorr : yawCorr;
    motorsForward(MOTOR_SPEED, totalCorr);

    if (millis() - lastDbg >= 120) {
      lastDbg = millis();
      Serial.print(" rawL="); Serial.print(lastLeftMm);
      Serial.print(" rawR="); Serial.print(lastRightMm);
      Serial.print(" normL="); Serial.print(lastNormLeftMm);
      Serial.print(" normR="); Serial.print(lastNormRightMm);
      Serial.print(" wCorr="); Serial.print(wallCorr);
      Serial.print(" yawErr="); Serial.print(yawErr, 1);
      Serial.print(" yCorr="); Serial.println(yawCorr);
    }

    delay(4);
  }

  motorsStop();
  motorsAreRunning = false;

  switch (pose_hdg) {
    case 0: pose_r += 1; break;
    case 1: pose_c += 1; break;
    case 2: pose_r -= 1; break;
    case 3: pose_c -= 1; break;
  }
  Serial.print("Cell done. r="); Serial.print(pose_r);
  Serial.print(" c="); Serial.println(pose_c);
}


// TURN COMMANDS
static void turnLeft90() {
  pose_hdg = leftOf(pose_hdg);
  float target = yawForHeading(pose_hdg);
  Serial.print("turnLeft → target="); Serial.println(target, 0);
  spinToYaw(target);
  Serial.print("Heading: "); Serial.println(headingChar(pose_hdg));
}

static void turnRight90() {
  pose_hdg = rightOf(pose_hdg);
  float target = yawForHeading(pose_hdg);
  Serial.print("turnRight → target="); Serial.println(target, 0);
  spinToYaw(target);
  Serial.print("Heading: "); Serial.println(headingChar(pose_hdg));
}

static void turnAround() {
  pose_hdg = backOf(pose_hdg);
  float target = yawForHeading(pose_hdg);
  Serial.print("turnAround → target="); Serial.println(target, 0);
  spinToYaw(target);
  Serial.print("Heading: "); Serial.println(headingChar(pose_hdg));
}


// WiFi / TCP
static void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.print("WiFi...");
  while (WiFi.status() != WL_CONNECTED) { delay(300); Serial.print("."); }
  Serial.print(" IP: "); Serial.println(WiFi.localIP());
}

static void resetAckState() {
  waitingAck = false; resendCount = 0; lastStatusLine = "";
}

static void connectController() {
  if (client.connected()) return;
  unsigned long now = millis();
  if (now - lastConnAttemptMs < 1500) return;
  lastConnAttemptMs = now;
  client.stop(); resetAckState();
  if (client.connect(controllerIP, controllerPort)) {
    Serial.println("TCP connected");
    client.print("{\"type\":\"hello\",\"robot\":"); client.print(ROBOT_ID);
    client.print(",\"fw\":\"real-v1\"}\n");
  }
}

static String buildStatusLine(uint32_t seq) {
  int wF = (frontValid && lastFrontMm > 0 && lastFrontMm <= STOP_DISTANCE_MM) ? 1 : 0;
  int wL = (leftValid  && lastLeftMm  > 0 && lastLeftMm  <= STOP_DISTANCE_MM) ? 1 : 0;
  int wR = (rightValid && lastRightMm > 0 && lastRightMm <= STOP_DISTANCE_MM) ? 1 : 0;

  int w[4] = {0, 0, 0, 0};
  w[pose_hdg]          = wF;
  w[leftOf(pose_hdg)]  = wL;
  w[rightOf(pose_hdg)] = wR;

  float tF = frontValid ? lastFrontMm / 1000.0f : -1.0f;
  float tL = leftValid  ? lastLeftMm  / 1000.0f : -1.0f;
  float tR = rightValid ? lastRightMm / 1000.0f : -1.0f;

  char buf[300];
  snprintf(buf, sizeof(buf),
    "{\"type\":\"status\",\"robot\":%d,\"cmd_seq\":%lu,\"r\":%d,\"c\":%d,"
    "\"heading\":\"%c\",\"tof_m\":{\"front\":%.3f,\"left\":%.3f,\"right\":%.3f},"
    "\"walls\":{\"N\":%d,\"E\":%d,\"S\":%d,\"W\":%d}}",
    ROBOT_ID, (unsigned long)seq, pose_r, pose_c, headingChar(pose_hdg),
    tF, tL, tR, w[0], w[1], w[2], w[3]);
  return String(buf) + "\n";
}

static void sendStatusWithAck(uint32_t seq) {
  if (!client.connected()) return;
  lastStatusLine   = buildStatusLine(seq);
  client.print(lastStatusLine);
  waitingAck       = true;
  pendingAckSeq    = seq;
  lastStatusSentMs = millis();
  resendCount      = 0;
}

static void maybeResend() {
  if (!waitingAck || !client.connected()) return;
  if (millis() - lastStatusSentMs < ACK_TIMEOUT_MS) return;
  if (resendCount >= MAX_RESENDS) { client.stop(); resetAckState(); return; }
  resendCount++;
  lastStatusSentMs = millis();
  client.print(lastStatusLine);
  Serial.print("RESEND seq="); Serial.print(pendingAckSeq);
  Serial.print(" #"); Serial.println(resendCount);
}

static void executeCommand(uint32_t seq, const String &cmd, int arg) {
  if (waitingAck) { Serial.println("WARN: cmd while awaiting ACK — ignored"); return; }

  if      (cmd == "MOVE")   { for (int i = 0; i < max(1, arg); i++) driveOneCell(); }
  else if (cmd == "LEFT")   { turnLeft90();  }
  else if (cmd == "RIGHT")  { turnRight90(); }
  else if (cmd == "AROUND") { turnAround();  }
  else if (cmd == "STOP")   { motorsStop(); motorsAreRunning = false; }
  else { Serial.print("Unknown cmd: "); Serial.println(cmd); }

  sendStatusWithAck(seq);
}

static void handleIncoming() {
  while (client.available()) {
    char ch = (char)client.read();
    if (ch == '\r') continue;

    if (ch == '\n') {
      inLine.trim();
      if (inLine.length() == 0) { inLine = ""; continue; }
      Serial.print("RX: "); Serial.println(inLine);

      if (inLine.startsWith("ACK ")) {
        unsigned long s = 0;
        if (sscanf(inLine.c_str(), "ACK %lu", &s) == 1 &&
            waitingAck && (uint32_t)s == pendingAckSeq) {
          waitingAck = false; resendCount = 0;
          Serial.print("ACK seq="); Serial.println(s);
        }
        inLine = ""; continue;
      }

      if (inLine.startsWith("CMD ")) {
        unsigned long seq = 0; char word[16] = {0};
        int a = 0, rr = 0, cc = 0; char hh = 'N';

        if (sscanf(inLine.c_str(), "CMD %lu %15s %d %d %c",
                   &seq, word, &rr, &cc, &hh) == 5
            && String(word) == "SETPOSE" && !waitingAck) {
          pose_r   = rr; pose_c = cc;
          pose_hdg = headingFromChar(hh);
          yawDeg   = yawForHeading(pose_hdg);
          Serial.print("SETPOSE r="); Serial.print(rr);
          Serial.print(" c="); Serial.print(cc);
          Serial.print(" h="); Serial.println(hh);
          sendStatusWithAck((uint32_t)seq);
          inLine = ""; continue;
        }

        int n = sscanf(inLine.c_str(), "CMD %lu %15s %d", &seq, word, &a);
        if (n >= 2) {
          String cmdStr = String(word);
          if (cmdStr == "MOVE" && n < 3) a = 1;
          executeCommand((uint32_t)seq, cmdStr, a);
        }
      }
      inLine = "";
    } else {
      inLine += ch;
      if (inLine.length() > 256) inLine = "";
    }
  }
}


// SETUP / LOOP
void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.print("\nRobot "); Serial.print(ROBOT_ID); Serial.println(" starting...");

  pinMode(DIR1_PIN, OUTPUT); pinMode(DIR2_PIN, OUTPUT);
  pinMode(PWM1_PIN, OUTPUT); pinMode(PWM2_PIN, OUTPUT);
  motorsStop();

  i2cBusClear();
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeout(200);

  imu_ok = imuInit();
  if (imu_ok) {
    if (CALIBRATE_BIAS_MODE) {
      runBiasCalibration();
    }
    applyGyroBias();
    yawDeg = 0.0f; yawRateDps = 0.0f;
    lastMicros = micros();
  } else {
    Serial.println("IMU FAILED");
  }

  Serial.println(tofSetupAll() ? "ToFs OK" : "ToFs FAILED");
  connectWiFi();
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) connectWiFi();
  connectController();
  updateToFReadings();
  updateYaw();

  if (client.connected()) {
    handleIncoming();
    maybeResend();
  }

  static unsigned long lastTofRetry = 0;
  if (millis() - lastTofRetry >= 5000) {
    lastTofRetry = millis();
    if (!(tof_ok_front && tof_ok_left && tof_ok_right)) {
      Serial.println("ToF retry...");
      tofSetupAll();
    }
  }

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    Serial.print("L:");  Serial.print(leftValid  ? lastLeftMm  : -1);
    Serial.print(" F:"); Serial.print(frontValid ? lastFrontMm : -1);
    Serial.print(" R:"); Serial.print(rightValid ? lastRightMm : -1);
    Serial.print(" nL:"); Serial.print(lastNormLeftMm);
    Serial.print(" nR:"); Serial.print(lastNormRightMm);
    Serial.print(" hdg:"); Serial.print(headingChar(pose_hdg));
    Serial.print(" yaw:"); Serial.print(yawDeg, 1);
    Serial.print(" rate:"); Serial.print(yawRateDps, 2);
    Serial.print(" r="); Serial.print(pose_r);
    Serial.print(" c="); Serial.print(pose_c);
    Serial.print(" TCP:"); Serial.println(client.connected() ? "OK" : "--");
  }

  delay(5);
}