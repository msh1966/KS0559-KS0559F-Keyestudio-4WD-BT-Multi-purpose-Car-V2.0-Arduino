#include <Arduino.h>
#include <Servo.h>
#ifdef __AVR__
#include <avr/pgmspace.h>
#endif

// Штатні контакти Keyestudio KS0559 / KS0559F, Project 17.
const uint8_t leftDir = 2, leftPwm = 5;
const uint8_t rightDir = 4, rightPwm = 6;
const uint8_t servoPin = A3, trigPin = 12, echoPin = 13;
const uint8_t lineLeftPin = 11, lineMiddlePin = 7, lineRightPin = 8;
const uint8_t matrixDataPin = A4, matrixClockPin = A5;

// Початкові значення. Після вимірювань уточніть їх разом із калібруванням у вебвікні.
const uint8_t effort = 125;
const uint8_t autoForwardEfforts[] = {80, 90, 100};
const uint8_t manualForwardEfforts[] = {90, 105, 125};
const uint16_t clearDrivingMs = 1000;
const uint16_t retreatMs = 1000;  // Номінально 20 см за 20 см/с заднім ходом.
const uint8_t maxRetreats = 3;
const uint8_t maxTurnsBeforeRetreat = 3;
const uint16_t left35Ms = 389, right35Ms = 389;
const uint16_t servoSettleMs = 300;
const uint16_t sweepStepMs = 83;  // 12 проміжків між крайніми відліками: 996 мс.
const uint16_t heartbeatLimitMs = 1100;
const uint16_t manualLimitMs = 420;
const uint16_t overrideIdleMs = 1000;
const uint16_t progressIntervalMs = 200;
const uint16_t lineSampleMs = 25, lineReportMs = 160;
const uint16_t lineLossMs = 2 * lineSampleMs;
const uint16_t lineUnknownSideLossMs = 3 * lineSampleMs;
const uint8_t lineConfirmSamples = 2;
const uint16_t lineSideMemoryMs = 175;
const uint16_t defaultLineQuarterMs = 625, maxLineQuarterMs = 2500;
const uint16_t calibrationMinMs = 100, calibrationMaxMs = 4000;
const uint8_t guardDistanceCm = 18;
const uint8_t forwardDistanceCm = 30;
const uint8_t autoFrontClearance[] = {15, 18, 20};
const uint8_t diagonalDistanceCm = 19;
const int8_t scanAngles[] = {-90, -75, -60, -45, -30, -15, 0, 15, 30, 45, 60, 75, 90};
const uint8_t scanCount = sizeof(scanAngles) / sizeof(scanAngles[0]);
const uint8_t scanCenter = scanCount / 2;

enum Phase : uint8_t { IDLE, SCAN, CENTER, DRIVE, SETTLE, MANUAL, CAL_CENTER, CAL_DRIVE, TRACK };
enum StopReason : uint8_t { OPERATOR = 1, LINK_TIMEOUT, NO_CLEARANCE, LINE_LOST };
const uint8_t calibrationBlocked = 4;

Servo scanner;
Phase phase = IDLE;
uint32_t phaseSince = 0, driveSince = 0, lastGuard = 0, lastHeartbeat = 0;
uint32_t lastManual = 0;
uint32_t lastProgress = 0, lastMovingEcho = 0;
uint32_t overrideIdleSince = 0;
uint32_t cycle = 0;
uint8_t scanIndex = 0, retreatCount = 0, autoTurnCount = 0;
int8_t autoTurnSide = 0;
int8_t sweepDirection = 1;
int16_t ranges[scanCount];
int8_t motion = 0;  // 1 і -1 — рух, інші від’ємні й додатні коди — повороти.
uint16_t motionMs = 0;
uint8_t speedLevel = 2;
bool heartbeatSeen = false;
bool avoidPending = false;
bool retreatExitPending = false;
bool temporaryManual = false;
bool overrideReleased = false;
bool manualForwardBlocked = false;
uint8_t calibrationTest = 0, calibrationDigits = 0, requestedTest = 0;
uint16_t requestedMs = 0;
uint32_t lastLineSeen = 0, lastLineSample = 0, lastLineSideAt = 0;
uint8_t lastLineMask = 0xff;
bool lookingForFirstLine = false;
int8_t lastLineSide = 0, lineEdgeSide = 0;
int16_t lineLeft = 0, lineRight = 0;
uint16_t leftLineQuarter = defaultLineQuarterMs, rightLineQuarter = defaultLineQuarterMs;
uint16_t requestedLeftQuarter = 0, requestedRightQuarter = 0;
uint8_t lineTimingDigits = 0;
uint8_t lineSweep = 0, lineCenterHits = 0, lineOppositeHits = 0;
int8_t lineSweepSide = 0;
uint32_t lineSweepStarted = 0;
uint16_t lineSweepDuration = 0;

enum MatrixImage : uint8_t { MATRIX_START, MATRIX_STOP, MATRIX_FORWARD, MATRIX_BACK, MATRIX_LEFT, MATRIX_RIGHT, MATRIX_UNSET };

// Символи штатного табло з прикладу Keyestudio Project 17.
const uint8_t matrixImages[][16]
#ifdef __AVR__
  PROGMEM
#endif
  = {
    {0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0x80, 0x40, 0x20, 0x10, 0x08, 0x04, 0x02, 0x01},
    {0x2E, 0x2A, 0x3A, 0x00, 0x02, 0x3E, 0x02, 0x00, 0x3E, 0x22, 0x3E, 0x00, 0x3E, 0x0A, 0x0E, 0x00},
    {0x00, 0x00, 0x00, 0x00, 0x00, 0x24, 0x12, 0x09, 0x12, 0x24},
    {0x00, 0x00, 0x00, 0x00, 0x00, 0x24, 0x48, 0x90, 0x48, 0x24},
    {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x44, 0x28, 0x10, 0x44, 0x28, 0x10, 0x44, 0x28, 0x10},
    {0x00, 0x10, 0x28, 0x44, 0x10, 0x28, 0x44, 0x10, 0x28, 0x44},
  };
MatrixImage matrixRequested = MATRIX_START, matrixShown = MATRIX_UNSET;

void matrixStart() {
  digitalWrite(matrixDataPin, HIGH);
  digitalWrite(matrixClockPin, HIGH);
  delayMicroseconds(3);
  digitalWrite(matrixDataPin, LOW);
  delayMicroseconds(3);
  digitalWrite(matrixClockPin, LOW);
}

void matrixSend(uint8_t value) {
  for (uint8_t bit = 0; bit < 8; ++bit) {
    digitalWrite(matrixDataPin, value & 1 ? HIGH : LOW);
    delayMicroseconds(3);
    digitalWrite(matrixClockPin, HIGH);
    delayMicroseconds(3);
    digitalWrite(matrixClockPin, LOW);
    value >>= 1;
  }
}

void matrixEnd() {
  digitalWrite(matrixDataPin, LOW);
  delayMicroseconds(3);
  digitalWrite(matrixClockPin, HIGH);
  delayMicroseconds(3);
  digitalWrite(matrixDataPin, HIGH);
  delayMicroseconds(3);
}

void refreshMatrix() {
  if (matrixShown == matrixRequested) return;
  matrixStart();
  matrixSend(0xC0);
  for (uint8_t column = 0; column < 16; ++column) {
    const uint8_t* data = &matrixImages[matrixRequested][column];
#ifdef __AVR__
    matrixSend(pgm_read_byte(data));
#else
    matrixSend(*data);
#endif
  }
  matrixEnd();
  matrixStart();
  matrixSend(0x8A);
  matrixEnd();
  matrixShown = matrixRequested;
}

void indicateDrive(int16_t left, int16_t right) {
  if (left < right) matrixRequested = MATRIX_LEFT;
  else if (left > right) matrixRequested = MATRIX_RIGHT;
  else if (left > 0) matrixRequested = MATRIX_FORWARD;
  else if (left < 0) matrixRequested = MATRIX_BACK;
  else matrixRequested = MATRIX_STOP;
}

void printEvent(char type, uint32_t now) {
  Serial.print(type);
  Serial.print(',');
  Serial.print(now);
}

void motor(uint8_t directionPin, uint8_t pwmPin, int8_t direction, uint8_t power) {
  analogWrite(pwmPin, 0);
  digitalWrite(directionPin, direction > 0 ? HIGH : LOW);
  if (direction != 0) analogWrite(pwmPin, direction > 0 ? 255 - power : power);
}

void setDrive(int8_t code, uint8_t power) {
  int8_t left = 0, right = 0;
  if (code != 0) {
    left = code < 0 ? -1 : 1;
    right = code == -1 || code > 1 ? -1 : 1;
  }
  motor(leftDir, leftPwm, left, power);
  motor(rightDir, rightPwm, right, power);
  indicateDrive(left, right);
}

void pointSensor(int8_t relativeAngle) {
  scanner.write(90 - relativeAngle);
}

uint16_t readEcho() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  const uint32_t echo = pulseIn(echoPin, HIGH, 12000UL);
  return echo >= 116 && echo <= 10440 ? static_cast<uint16_t>(echo) : 0;
}

void beginScan() {
  scanIndex = 0;
  pointSensor(scanAngles[0]);
  phaseSince = millis();
  phase = SCAN;
}

void reportMovement(char event, uint32_t now) {
  printEvent(event, now);
  Serial.print(','); Serial.print(cycle);
  Serial.print(','); Serial.print(motion);
  Serial.print(','); Serial.println(now - driveSince);
}

void finishDrive() {
  setDrive(0, 0);
  const uint32_t now = millis();
  if (phase != MANUAL) phase = SETTLE;
  phaseSince = now;
  reportMovement('M', now);
  motion = 0;
}

bool calibrating() {
  return phase == CAL_CENTER || phase == CAL_DRIVE;
}

void finishCalibration(uint8_t result) {
  setDrive(0, 0);
  const uint32_t now = millis();
  const uint32_t elapsed = phase == CAL_DRIVE ? now - driveSince : 0;
  motion = 0;
  phase = IDLE;
  heartbeatSeen = false;
  printEvent('K', now);
  Serial.print(','); Serial.print(calibrationTest);
  Serial.print(','); Serial.print(elapsed);
  Serial.print(','); Serial.println(result);
}

void stopRun(StopReason reason) {
  if (calibrating()) finishCalibration(reason);
  if (phase == DRIVE || (phase == MANUAL && motion != 0)) finishDrive();
  setDrive(0, 0);
  motion = 0;
  phase = IDLE;
  heartbeatSeen = false;
  temporaryManual = false;
  lineLeft = lineRight = 0;
  pointSensor(0);
  printEvent('X', millis());
  Serial.print(','); Serial.println(reason);
}

void beginManual() {
  pointSensor(0);
  phaseSince = millis();
  lastGuard = phaseSince;
  lastManual = phaseSince;
  manualForwardBlocked = false;
  overrideReleased = false;
  phase = MANUAL;
}

void startRun(bool manual) {
  cycle = manual ? 0 : 1;
  temporaryManual = false;
  avoidPending = false;
  retreatExitPending = false;
  retreatCount = 0;
  autoTurnCount = 0;
  autoTurnSide = 0;
  printEvent('B', millis());
  Serial.print(','); Serial.println(manual ? 1 : 0);
  if (manual) beginManual();
  else beginScan();
}

void reportEcho(int8_t angle, uint16_t echo) {
  printEvent('E', millis());
  Serial.print(','); Serial.print(cycle);
  Serial.print(','); Serial.print(angle);
  Serial.print(','); Serial.println(echo);
}

uint8_t forwardPower(bool automatic) {
  return automatic ? autoForwardEfforts[speedLevel] : manualForwardEfforts[speedLevel];
}

void applyMotion(uint16_t duration) {
  const uint8_t power = motion == 1 ? forwardPower(phase == DRIVE) : effort;
  setDrive(motion, power);
  driveSince = millis();
  lastGuard = driveSince;
  lastProgress = lastMovingEcho = driveSince;
  printEvent('D', driveSince);
  Serial.print(','); Serial.print(cycle);
  Serial.print(','); Serial.print(motion);
  Serial.print(','); Serial.print(power);
  Serial.print(','); Serial.println(duration);
}

void reportGuard(uint16_t echo, int8_t angle) {
  printEvent('G', millis());
  Serial.print(','); Serial.print(cycle);
  Serial.print(','); Serial.print(angle);
  Serial.print(','); Serial.println(echo);
}

void reportMode(bool manual) {
  printEvent('T', millis());
  Serial.print(','); Serial.println(manual ? 1 : 0);
}

void manualCommand(int8_t code) {
  const uint32_t now = millis();
  if (phase == IDLE || phase == TRACK || calibrating() || now - lastHeartbeat >= heartbeatLimitMs) return;
  if (phase != MANUAL) {
    if (code == 0) return;
    if (phase == DRIVE) finishDrive();
    motion = 0;
    temporaryManual = true;
    beginManual();
    reportMode(true);
  }
  if (code == 0) {
    if (motion != 0) finishDrive();
    manualForwardBlocked = false;
    // Свіжа нейтральна команда підтверджує, що пульт ще на зв’язку.
    if (temporaryManual && !overrideReleased) {
      overrideIdleSince = millis();
      overrideReleased = true;
    }
    if (temporaryManual && millis() - overrideIdleSince >= overrideIdleMs) {
      temporaryManual = false;
      avoidPending = false;
      retreatExitPending = false;
      retreatCount = 0;
      autoTurnCount = 0;
      autoTurnSide = 0;
      ++cycle;
      reportMode(false);
      beginScan();
    }
    return;
  }
  lastManual = millis();
  overrideReleased = false;
  if (code != 1) manualForwardBlocked = false;
  if (code == motion) return;
  if (motion != 0) finishDrive();
  if (code == 1) {
    if (manualForwardBlocked || millis() - phaseSince < servoSettleMs) return;
    const uint16_t echo = readEcho();
    if (echo && echo < guardDistanceCm * 58) {
      manualForwardBlocked = true;
      reportGuard(echo, 0);
      return;
    }
  }
  motion = code;
  applyMotion(0);
}

void beginCalibration(uint8_t test, uint16_t duration) {
  if (phase != IDLE || !heartbeatSeen || millis() - lastHeartbeat >= heartbeatLimitMs
      || test > 2 || duration < calibrationMinMs || duration > calibrationMaxMs) return;
  calibrationTest = test;
  motion = test == 0 ? -90 : test == 1 ? 90 : 1;
  motionMs = duration;
  pointSensor(0);
  phaseSince = millis();
  phase = CAL_CENTER;
}

bool calibrationObstacle() {
  const uint16_t echo = readEcho();
  return echo && echo < guardDistanceCm * 58;
}

void beginTracking() {
  phase = TRACK;
  const uint32_t now = millis();
  lastLineSeen = lastLineSideAt = lastProgress = now;
  lastLineSample = now - lineSampleMs;
  lastLineMask = 0xff;
  lookingForFirstLine = true;
  lastLineSide = lineEdgeSide = 0;
  lineSweep = lineCenterHits = lineOppositeHits = 0;
  printEvent('B', now);
  Serial.println(F(",2"));
}

void setLineDrive(int16_t left, int16_t right) {
  if (left != lineLeft) motor(leftDir, leftPwm, (left > 0) - (left < 0), left < 0 ? -left : left);
  if (right != lineRight) motor(rightDir, rightPwm, (right > 0) - (right < 0), right < 0 ? -right : right);
  lineLeft = left;
  lineRight = right;
  indicateDrive(left, right);
}

void reportLine(uint32_t now, uint8_t mask) {
  printEvent('Y', now);
  Serial.print(','); Serial.print(mask);
  Serial.print(','); Serial.print(lineLeft);
  Serial.print(','); Serial.println(lineRight);
}

void startLineSweep(uint32_t now, int8_t side) {
  ++lineSweep;
  lineCenterHits = lineOppositeHits = 0;
  lineSweepSide = side;
  lineSweepStarted = now;
  const uint16_t quarter = side < 0 ? leftLineQuarter : rightLineQuarter;
  // Спершу до 180° від початкового курсу, потім через нього до іншої межі.
  lineSweepDuration = quarter * (lineSweep == 1 ? 2U : 4U);
  const int16_t power = autoForwardEfforts[0];
  setLineDrive(side * power, -side * power);
}

void steerAlongLine(bool left, bool middle, bool right, uint32_t now) {
  const int8_t side = left == right ? 0 : left ? -1 : 1;
  const int8_t edge = middle ? 0 : side;
  // Один крайній сигнал одразу гальмує внутрішній борт, повторний підсилює поворот.
  const bool tightTurn = edge && edge == lineEdgeSide;
  lineEdgeSide = edge;
  if (side) {
    lastLineSide = side;
    lastLineSideAt = now;
  }
  const int16_t outer = autoForwardEfforts[0];
  const int16_t inner = middle ? outer - 28 : tightTurn ? -outer / 2 : 0;
  setLineDrive(side < 0 ? inner : outer, side > 0 ? inner : outer);
}

void trackLine(uint32_t now) {
  const bool sweepEnded = lineSweep && now - lineSweepStarted >= lineSweepDuration;
  const bool sampleDue = now - lastLineSample >= lineSampleMs;
  if (!sampleDue && !sweepEnded) return;
  lastLineSample = now;
  const bool left = digitalRead(lineLeftPin) == HIGH;
  const bool middle = digitalRead(lineMiddlePin) == HIGH;
  const bool right = digitalRead(lineRightPin) == HIGH;
  const uint8_t mask = (left ? 4 : 0) | (middle ? 2 : 0) | (right ? 1 : 0);
  const int16_t previousLeft = lineLeft, previousRight = lineRight;
  const uint32_t sinceLine = now - lastLineSeen;
  const bool recentSide = lastLineSide != 0 && lastLineSeen - lastLineSideAt <= lineSideMemoryMs;
  const bool sideAtLoss = recentSide && lastLineSeen == lastLineSideAt;
  bool stop = false;
  if (lineSweep) {
    if (sampleDue) {
      const bool oppositeEdge = mask == (lineSweepSide < 0 ? 1 : 4);
      lineCenterHits = middle ? lineCenterHits + 1 : 0;
      lineOppositeHits = oppositeEdge ? lineOppositeHits + 1 : 0;
    }
    if (lineCenterHits >= lineConfirmSamples || lineOppositeHits >= lineConfirmSamples) {
      // Якщо стрічка підтвердилася з протилежного боку, корекція поверне до неї.
      lineSweep = lineCenterHits = lineOppositeHits = 0;
      lookingForFirstLine = false;
      lastLineSeen = now;
      lineEdgeSide = 0;
      steerAlongLine(left, middle, right, now);
    } else if (sweepEnded) {
      if (lineSweep == 1) startLineSweep(now, -lineSweepSide);
      else {
        stop = true;
        setLineDrive(0, 0);
      }
    }
  } else if (mask) {
    lookingForFirstLine = false;
    lastLineSeen = now;
    steerAlongLine(left, middle, right, now);
  } else {
    lineEdgeSide = 0;
    if (lookingForFirstLine || sinceLine >= (sideAtLoss ? lineLossMs : lineUnknownSideLossMs)) {
      startLineSweep(now, recentSide ? lastLineSide : -1);
    } else if (!sideAtLoss && sinceLine >= lineLossMs) {
      setLineDrive(0, 0);
    } else if (lineLeft < 0 || lineRight < 0) {
      setLineDrive(lineLeft < 0 ? 0 : lineLeft, lineRight < 0 ? 0 : lineRight);
    }
  }

  // Кожна зміна керування має мітку часу Arduino для відтворення траєкторії.
  if (mask != lastLineMask || lineLeft != previousLeft || lineRight != previousRight || now - lastProgress >= lineReportMs) {
    lastLineMask = mask;
    lastProgress = now;
    reportLine(millis(), mask);
  }
  if (stop) stopRun(LINE_LOST);
}

void readCommands() {
  // Обмеження не дає потоку UART затримати перевірку зупинки.
  for (uint8_t count = 0; count < 16 && Serial.available(); ++count) {
    const int command = Serial.read();
    if (lineTimingDigits) {
      if (command >= '0' && command <= '9') {
        uint16_t &value = lineTimingDigits > 4 ? requestedLeftQuarter : requestedRightQuarter;
        value = value * 10 + command - '0';
        if (--lineTimingDigits == 0
            && requestedLeftQuarter > 0 && requestedLeftQuarter <= maxLineQuarterMs
            && requestedRightQuarter > 0 && requestedRightQuarter <= maxLineQuarterMs) {
          leftLineQuarter = requestedLeftQuarter;
          rightLineQuarter = requestedRightQuarter;
        }
        continue;
      }
      lineTimingDigits = 0;
    }
    if (calibrationDigits != 0) {
      if (command >= '0' && command <= '9') {
        if (calibrationDigits == 5) requestedTest = command - '0';
        else requestedMs = requestedMs * 10 + command - '0';
        if (--calibrationDigits == 0) beginCalibration(requestedTest, requestedMs);
        continue;
      }
      calibrationDigits = 0;
    }
    switch (command) {
      case 'Q': Serial.println(F("R,21")); break;
      case 'H': lastHeartbeat = millis(); heartbeatSeen = true; break;
      case 'C': calibrationDigits = 5; requestedMs = 0; break;
      case 'A':
        if (phase == IDLE) {
          requestedLeftQuarter = requestedRightQuarter = 0;
          lineTimingDigits = 8;
        }
        break;
      case '1': case '2': case '3':
        if (phase == IDLE) speedLevel = command - '1';
        break;
      case 'B': if (phase == IDLE && heartbeatSeen && millis() - lastHeartbeat < heartbeatLimitMs) startRun(false); break;
      case 'J': if (phase == IDLE && heartbeatSeen && millis() - lastHeartbeat < heartbeatLimitMs) startRun(true); break;
      case 'T':
        if (phase == IDLE && heartbeatSeen && millis() - lastHeartbeat < heartbeatLimitMs) beginTracking();
        break;
      case 'F': manualCommand(1); break;
      case 'V': manualCommand(-1); break;
      case 'L': manualCommand(-90); break;
      case 'R': manualCommand(90); break;
      case 'N': manualCommand(0); break;
      case 'S': stopRun(OPERATOR); break;
    }
  }
}

int16_t turnScore(int16_t diagonal, int16_t side) {
  // Близьке відлуння збоку блокує поворот у цей бік.
  if ((side >= 0 && side < guardDistanceCm) || (diagonal >= 0 && diagonal < 10)) return -1;
  return 55 * (diagonal < 0 ? forwardDistanceCm : diagonal)
       + 45 * (side < 0 ? forwardDistanceCm : side);
}

int16_t sectorDistance(int8_t firstAngle, int8_t lastAngle) {
  int16_t nearest = -1;
  for (uint8_t i = 0; i < scanCount; ++i) {
    if (scanAngles[i] >= firstAngle && scanAngles[i] <= lastAngle && ranges[i] >= 0
        && (nearest < 0 || ranges[i] < nearest)) nearest = ranges[i];
  }
  return nearest;
}

void chooseMotion() {
  const int16_t front = sectorDistance(-15, 15);
  const int16_t leftNear = sectorDistance(-45, -30), rightNear = sectorDistance(30, 45);
  const bool mustTurn = avoidPending;
  const bool afterRetreat = retreatExitPending;
  avoidPending = false;
  retreatExitPending = false;
  if (!mustTurn && (front < 0 || front >= autoFrontClearance[speedLevel])
      && (leftNear < 0 || leftNear >= diagonalDistanceCm)
      && (rightNear < 0 || rightNear >= diagonalDistanceCm)) {
    motion = 1;
    motionMs = 0;
  } else {
    const int16_t leftSide = sectorDistance(-90, -60), rightSide = sectorDistance(60, 90);
    const int16_t leftScore = turnScore(leftNear, leftSide), rightScore = turnScore(rightNear, rightSide);
    if ((leftScore < 0 && rightScore < 0) || autoTurnCount >= maxTurnsBeforeRetreat) {
      if (retreatCount >= maxRetreats) {
        stopRun(NO_CLEARANCE);
        return;
      }
      ++retreatCount;
      autoTurnCount = 0;
      autoTurnSide = 0;
      motion = -1;
      motionMs = retreatMs;
    } else {
      // Зберігаємо бік спроби, якщо він прохідний і протилежний не дає суттєво більшого просвіту.
      const bool left = leftScore >= 0 && (rightScore < 0 || leftScore - 1200 * autoTurnSide > rightScore);
      const int16_t diagonal = left ? leftNear : rightNear;
      const int16_t side = left ? leftSide : rightSide;
      const int16_t straight = ranges[scanCenter];
      uint8_t degrees = diagonal >= forwardDistanceCm ? 35 : diagonal >= 22 ? 55 : 70;
      if (afterRetreat) {
        // Після відступу змінюємо курс достатньо, щоб не заїхати назад у ту саму перешкоду.
        degrees = side >= 35 && diagonal < 22 ? 90 : degrees < 55 ? 55 : degrees;
      } else {
        if (degrees == 35 && autoTurnCount == 0 && straight >= 40) degrees = 20;
        if (autoTurnCount != 0 && diagonal < forwardDistanceCm && side >= 35) degrees = 90;
      }
      autoTurnSide = left ? -1 : 1;
      ++autoTurnCount;
      motion = autoTurnSide * degrees;
      motionMs = (static_cast<uint32_t>(left ? left35Ms : right35Ms) * degrees + 17) / 35;
    }
  }
  pointSensor(0);
  phaseSince = millis();
  phase = CENTER;
}

void scanWhileDriving(uint32_t now) {
  lastGuard = now;
  const int8_t angle = scanAngles[scanIndex];
  const uint16_t echo = readEcho();
  const uint8_t clearance = angle >= -15 && angle <= 15 ? autoFrontClearance[speedLevel] : guardDistanceCm;
  if (echo && echo < clearance * 58) {
    finishDrive();
    avoidPending = true;
    reportGuard(echo, angle);
    return;
  }
  lastProgress = millis();
  reportMovement('P', lastProgress);
  reportEcho(angle, echo);
  // На ходу обмежуємо розгортку до ±30°, щоб частіше перевіряти курс.
  if (scanIndex == scanCenter - 2) sweepDirection = 1;
  if (scanIndex == scanCenter + 2) sweepDirection = -1;
  scanIndex += sweepDirection;
  pointSensor(scanAngles[scanIndex]);
}

void checkManualForwardGuard(uint32_t now) {
  lastGuard = now;
  const uint16_t echo = readEcho();
  if (echo && echo < guardDistanceCm * 58) {
    finishDrive();
    manualForwardBlocked = true;
    reportGuard(echo, 0);
  } else if (now - lastMovingEcho >= 240) {
    lastMovingEcho = lastProgress = millis();
    reportMovement('P', lastProgress);
    reportEcho(0, echo);
  }
}

void setup() {
  pinMode(leftDir, OUTPUT); pinMode(leftPwm, OUTPUT);
  pinMode(rightDir, OUTPUT); pinMode(rightPwm, OUTPUT);
  setDrive(0, 0);
  pinMode(trigPin, OUTPUT);
  digitalWrite(trigPin, LOW);
  pinMode(echoPin, INPUT);
  pinMode(lineLeftPin, INPUT); pinMode(lineMiddlePin, INPUT); pinMode(lineRightPin, INPUT);
  scanner.attach(servoPin, 544, 2400);
  pointSensor(0);
  Serial.begin(9600);
  pinMode(matrixClockPin, OUTPUT);
  pinMode(matrixDataPin, OUTPUT);
  matrixRequested = MATRIX_START;
  refreshMatrix();
}

void runController() {
  readCommands();
  const uint32_t now = millis();
  if (phase == IDLE) return;
  if (now - lastHeartbeat >= heartbeatLimitMs) {
    stopRun(LINK_TIMEOUT);
    return;
  }
  switch (phase) {
    case SCAN: {
      if (now - phaseSince < (scanIndex == 0 ? servoSettleMs : sweepStepMs)) break;
      const uint16_t echo = readEcho();
      ranges[scanIndex] = echo ? echo / 58 : -1;
      reportEcho(scanAngles[scanIndex], echo);
      if (++scanIndex == scanCount) chooseMotion();
      else {
        pointSensor(scanAngles[scanIndex]);
        phaseSince = now;
      }
      break;
    }
    case CENTER:
      if (now - phaseSince >= servoSettleMs) {
        if (motion == 1) {
          // Повний огляд починається збоку. Перед пуском двигунів оновлюємо відлік прямо.
          const uint16_t echo = readEcho();
          ranges[scanCenter] = echo ? echo / 58 : -1;
          reportEcho(0, echo);
          if (echo && echo < autoFrontClearance[speedLevel] * 58) {
            chooseMotion();
            break;
          }
        }
        phase = DRIVE;
        applyMotion(motionMs);
        if (motion == 1) {
          scanIndex = scanCenter + 1;
          sweepDirection = 1;
          pointSensor(scanAngles[scanIndex]);
        }
      }
      break;
    case DRIVE:
      if (motion == 1) {
        if (now - driveSince >= clearDrivingMs) {
          retreatCount = 0;
          autoTurnCount = 0;
          autoTurnSide = 0;
        }
        if (now - lastGuard >= sweepStepMs) scanWhileDriving(now);
      } else if (now - driveSince >= motionMs) {
        if (motion == -1) avoidPending = retreatExitPending = true;
        finishDrive();
      }
      break;
    case SETTLE:
      if (now - phaseSince >= 120) {
        ++cycle;
        beginScan();
      }
      break;
    case MANUAL:
      if (motion != 0 && now - lastManual >= manualLimitMs) finishDrive();
      else if (motion == 1 && now - lastGuard >= 80) checkManualForwardGuard(now);
      else if (motion == 0 && now - lastGuard >= 320 && now - phaseSince >= servoSettleMs) {
        lastGuard = now;
        reportEcho(0, readEcho());
      }
      break;
    case CAL_CENTER:
      if (now - phaseSince < servoSettleMs) break;
      if (motion == 1 && calibrationObstacle()) {
        finishCalibration(calibrationBlocked);
        break;
      }
      setDrive(motion, motion == 1 ? forwardPower(true) : effort);
      driveSince = lastGuard = millis();
      phase = CAL_DRIVE;
      break;
    case CAL_DRIVE:
      if (now - driveSince >= motionMs) finishCalibration(0);
      else if (motion == 1 && now - lastGuard >= 80) {
        lastGuard = now;
        if (calibrationObstacle()) finishCalibration(calibrationBlocked);
      }
      break;
    case TRACK:
      trackLine(now);
      break;
    case IDLE: break;
  }
  const uint32_t progressNow = millis();
  if ((phase == DRIVE || phase == MANUAL) && motion != 0 && progressNow - lastProgress >= progressIntervalMs) {
    lastProgress = progressNow;
    reportMovement('P', progressNow);
  }
}

void loop() {
  runController();
  refreshMatrix();
}
