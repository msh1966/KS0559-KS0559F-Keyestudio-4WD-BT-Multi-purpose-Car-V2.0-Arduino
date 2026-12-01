#include <Arduino.h>
#include <Servo.h>

// Штатні контакти Keyestudio KS0559 / KS0559F, Project 17.
const uint8_t leftDir = 2, leftPwm = 5;
const uint8_t rightDir = 4, rightPwm = 6;
const uint8_t servoPin = A3, trigPin = 12, echoPin = 13;

// Початкові значення. Після вимірювань уточніть їх разом із калібруванням у вебвікні.
const uint8_t effort = 125;
const uint16_t forwardMs = 700;  // Номінально 14 см за 20 см/с.
const uint16_t forwardWithoutEchoMs = 350;
const uint16_t retreatMs = 1000;  // Номінально 20 см за 20 см/с заднім ходом.
const uint8_t maxRetreats = 3;
const uint16_t left35Ms = 389, left70Ms = 778;
const uint16_t right35Ms = 389, right70Ms = 778;
const uint16_t servoSettleMs = 300;
const uint16_t heartbeatLimitMs = 1100;
const uint16_t manualLimitMs = 420;
const uint16_t overrideIdleMs = 1000;
const uint16_t progressIntervalMs = 200;
const uint8_t guardDistanceCm = 18;
const uint8_t forwardDistanceCm = 30;
const uint8_t diagonalDistanceCm = 19;
const int8_t scanAngles[] = {-70, -35, 0, 35, 70};
const uint8_t scanCount = sizeof(scanAngles) / sizeof(scanAngles[0]);

enum Phase : uint8_t { IDLE, SCAN, CENTER, DRIVE, SETTLE, MANUAL };
enum StopReason : uint8_t { OPERATOR = 1, LINK_TIMEOUT, NO_CLEARANCE };

Servo scanner;
Phase phase = IDLE;
uint32_t phaseSince = 0, driveSince = 0, lastGuard = 0, lastHeartbeat = 0;
uint32_t lastManual = 0;
uint32_t lastProgress = 0, lastMovingEcho = 0;
uint32_t overrideIdleSince = 0;
uint32_t cycle = 0;
uint8_t scanIndex = 0, retreatCount = 0;
int16_t ranges[scanCount];
int8_t motion = 0;  // 1 і -1 — рух, інші від’ємні й додатні коди — повороти.
uint16_t motionMs = 0;
bool heartbeatSeen = false;
bool avoidPending = false;
bool temporaryManual = false;
bool overrideReleased = false;
bool manualForwardBlocked = false;

void printEvent(char type, uint32_t now) {
  Serial.print(type);
  Serial.print(',');
  Serial.print(now);
}

void motor(uint8_t directionPin, uint8_t pwmPin, int8_t direction) {
  analogWrite(pwmPin, 0);
  digitalWrite(directionPin, direction > 0 ? HIGH : LOW);
  if (direction != 0) analogWrite(pwmPin, direction > 0 ? 255 - effort : effort);
}

void setDrive(int8_t code) {
  int8_t left = 0, right = 0;
  if (code != 0) {
    left = code < 0 ? -1 : 1;
    right = code == -1 || code > 1 ? -1 : 1;
  }
  motor(leftDir, leftPwm, left);
  motor(rightDir, rightPwm, right);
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
  setDrive(0);
  const uint32_t now = millis();
  if (phase != MANUAL) phase = SETTLE;
  phaseSince = now;
  reportMovement('M', now);
  motion = 0;
}

void stopRun(StopReason reason) {
  if (phase == DRIVE || (phase == MANUAL && motion != 0)) finishDrive();
  setDrive(0);
  motion = 0;
  phase = IDLE;
  heartbeatSeen = false;
  temporaryManual = false;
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
  retreatCount = 0;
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

void applyMotion(uint16_t duration) {
  setDrive(motion);
  driveSince = millis();
  lastGuard = driveSince;
  lastProgress = lastMovingEcho = driveSince;
  printEvent('D', driveSince);
  Serial.print(','); Serial.print(cycle);
  Serial.print(','); Serial.print(motion);
  Serial.print(','); Serial.print(effort);
  Serial.print(','); Serial.println(duration);
}

void reportGuard(uint16_t echo) {
  printEvent('G', millis());
  Serial.print(','); Serial.print(cycle);
  Serial.print(','); Serial.println(echo);
}

void reportMode(bool manual) {
  printEvent('T', millis());
  Serial.print(','); Serial.println(manual ? 1 : 0);
}

void manualCommand(int8_t code) {
  const uint32_t now = millis();
  if (phase == IDLE || now - lastHeartbeat >= heartbeatLimitMs) return;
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
      retreatCount = 0;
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
      reportGuard(echo);
      return;
    }
  }
  motion = code;
  applyMotion(0);
}

void readCommands() {
  // Обмеження не дає потоку UART затримати перевірку зупинки.
  for (uint8_t count = 0; count < 16 && Serial.available(); ++count) {
    switch (Serial.read()) {
      case 'Q': Serial.println(F("R,4")); break;
      case 'H': lastHeartbeat = millis(); heartbeatSeen = true; break;
      case 'B': if (phase == IDLE && heartbeatSeen && millis() - lastHeartbeat < heartbeatLimitMs) startRun(false); break;
      case 'J': if (phase == IDLE && heartbeatSeen && millis() - lastHeartbeat < heartbeatLimitMs) startRun(true); break;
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
  if ((side >= 0 && side < guardDistanceCm) || (side < 0 && diagonal >= 0 && diagonal < 10)) return -1;
  return 55 * (diagonal < 0 ? forwardDistanceCm : diagonal)
       + 45 * (side < 0 ? forwardDistanceCm : side);
}

void chooseMotion() {
  const int16_t front = ranges[2], leftNear = ranges[1], rightNear = ranges[3];
  const bool mustTurn = avoidPending;
  avoidPending = false;
  if (!mustTurn && (front < 0 || front >= forwardDistanceCm)
      && (leftNear < 0 || leftNear >= diagonalDistanceCm)
      && (rightNear < 0 || rightNear >= diagonalDistanceCm)) {
    motion = 1;
    motionMs = front < 0 ? forwardWithoutEchoMs : forwardMs;
  } else {
    // Більша вага діагонального виміру, як у вебсимуляції.
    const int16_t leftScore = turnScore(leftNear, ranges[0]);
    const int16_t rightScore = turnScore(rightNear, ranges[4]);
    if (leftScore < 0 && rightScore < 0) {
      if (retreatCount >= maxRetreats) {
        stopRun(NO_CLEARANCE);
        return;
      }
      ++retreatCount;
      motion = -1;
      motionMs = retreatMs;
    } else {
      const bool left = leftScore > rightScore;
      const bool shortTurn = (left ? leftNear : rightNear) >= forwardDistanceCm;
      motion = (left ? -1 : 1) * (shortTurn ? 35 : 70);
      motionMs = left ? (shortTurn ? left35Ms : left70Ms) : (shortTurn ? right35Ms : right70Ms);
    }
  }
  pointSensor(0);
  phaseSince = millis();
  phase = CENTER;
}

void checkAutoForwardGuard(uint32_t now) {
  lastGuard = now;
  const uint16_t echo = readEcho();
  if (!echo || echo >= guardDistanceCm * 58) return;

  finishDrive();  // SETTLE → SCAN → поворот або відступ. Поточний заїзд триває.
  avoidPending = true;
  reportGuard(echo);
}

void checkManualForwardGuard(uint32_t now) {
  lastGuard = now;
  const uint16_t echo = readEcho();
  if (echo && echo < guardDistanceCm * 58) {
    finishDrive();
    manualForwardBlocked = true;
    reportGuard(echo);
  } else if (now - lastMovingEcho >= 240) {
    lastMovingEcho = lastProgress = millis();
    reportMovement('P', lastProgress);
    reportEcho(0, echo);
  }
}

void setup() {
  pinMode(leftDir, OUTPUT); pinMode(leftPwm, OUTPUT);
  pinMode(rightDir, OUTPUT); pinMode(rightPwm, OUTPUT);
  setDrive(0);
  pinMode(trigPin, OUTPUT);
  digitalWrite(trigPin, LOW);
  pinMode(echoPin, INPUT);
  // Межі 500–2480 мкс відповідають штатній формулі 500 + 11 * кут.
  scanner.attach(servoPin, 500, 2480);
  pointSensor(0);
  Serial.begin(9600);
}

void loop() {
  readCommands();
  const uint32_t now = millis();
  if (phase == IDLE) return;
  if (now - lastHeartbeat >= heartbeatLimitMs) {
    stopRun(LINK_TIMEOUT);
    return;
  }
  switch (phase) {
    case SCAN: {
      if (now - phaseSince < servoSettleMs) break;
      const uint16_t echo = readEcho();
      ranges[scanIndex] = echo ? echo / 58 : -1;
      reportEcho(scanAngles[scanIndex], echo);
      if (++scanIndex == scanCount) chooseMotion();
      else {
        pointSensor(scanAngles[scanIndex]);
        phaseSince = millis();
      }
      break;
    }
    case CENTER:
      if (now - phaseSince >= servoSettleMs) {
        phase = DRIVE;
        applyMotion(motionMs);
      }
      break;
    case DRIVE:
      if (now - driveSince >= motionMs) {
        if (motion == -1) avoidPending = true;
        if (motion == 1) retreatCount = 0;
        finishDrive();
      }
      else if (motion == 1 && now - lastGuard >= 80 && motionMs - (now - driveSince) > 12) checkAutoForwardGuard(now);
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
    case IDLE: break;
  }
  const uint32_t progressNow = millis();
  if ((phase == DRIVE || phase == MANUAL) && motion != 0 && progressNow - lastProgress >= progressIntervalMs) {
    lastProgress = progressNow;
    reportMovement('P', progressNow);
  }
}
