/*
  BallCollector_LCD
  ESP32-C3 + PCA9685 channel 0 + two active-LOW IR pairs + 16x2 LCD.

  OPERATING MODE: LCD_TEST_ONLY = false. The LCD text/face test is complete.
  Set LCD_TEST_ONLY = true only if you need to repeat the LCD-only test.

  Front signal: GPIO0. Rear signal: GPIO1. PCA9685 SDA/SCL: GPIO4/5.
  LCD RS/E/D4/D5/D6/D7: GPIO3/6/7/10/20/21. LCD R/W must be GND.
  Use native USB and Tools > USB CDC On Boot > Enabled.

  OPEN/CLOSED are estimates based on commands and travel timers.
  Rear CROSSED means blocked, then clear, during the current open cycle.
*/

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <LiquidCrystal.h>
#include <string.h>

#if !defined(CONFIG_IDF_TARGET_ESP32C3)
#error "Select ESP32C3 Dev Module for this pin map."
#endif
#if !ARDUINO_USB_CDC_ON_BOOT
#error "Enable Tools > USB CDC On Boot. GPIO20/21 are used by the LCD."
#endif

constexpr bool LCD_TEST_ONLY = false;  // Collector mode: sensors + servo + LCD.

constexpr uint8_t FRONT_PIN = 0, REAR_PIN = 1;
constexpr uint8_t SDA_PIN = 4, SCL_PIN = 5;
constexpr uint8_t SERVO_CHANNEL = 0, PCA_ADDRESS = 0x40;
constexpr uint8_t LCD_RS = 3, LCD_E = 6;
constexpr uint8_t LCD_D4 = 7, LCD_D5 = 10, LCD_D6 = 20, LCD_D7 = 21;

// Tested servo positions, NOT yet calibrated physical door endpoints.
constexpr uint16_t CLOSED_US = 1300, OPEN_US = 1700;
constexpr uint32_t OPEN_TRAVEL_MS = 800, CLOSE_TRAVEL_MS = 800;
constexpr uint32_t MIN_OPEN_MS = 2000, AUTO_CLOSE_MS = 10000;
constexpr uint32_t IDLE_FACE_MS = 3000, LOOK_MS = 600;
constexpr uint32_t DEBOUNCE_MS = 25, RESULT_MS = 1000;

enum class DoorState { CLOSED, OPENING, OPEN, CLOSING, FAULT };
enum class Cause { STARTUP, FRONT, REAR_PASSED, TIMEOUT, OBSTRUCTION };

// Pure input filter: the input must remain stable for DEBOUNCE_MS.
struct Beam {
  bool raw = false, blocked = false;
  uint32_t changedAt = 0;

  constexpr void begin(bool value, uint32_t now) {
    raw = blocked = value;
    changedAt = now;
  }

  constexpr bool sample(bool value, uint32_t now) {
    if (value != raw) {
      raw = value;
      changedAt = now;
    }
    if (blocked != raw && uint32_t(now - changedAt) >= DEBOUNCE_MS) {
      blocked = raw;
      return true;
    }
    return false;
  }
};

// Door logic uses timestamps, so animation never pauses the sensor logic.
struct Collector {
  DoorState state = DoorState::CLOSING;
  Cause cause = Cause::STARTUP;
  uint32_t stateSince = 0, openedAt = 0, idleSince = 0;
  uint32_t commandNumber = 0;
  bool frontArmed = false;
  bool rearArmed = false, rearSeen = false, rearPassed = false;

  constexpr void open(uint32_t now, bool rearBlocked, Cause why) {
    state = DoorState::OPENING;
    cause = why;
    stateSince = now;
    frontArmed = false;
    rearArmed = !rearBlocked;
    rearSeen = rearPassed = false;
    ++commandNumber;
  }

  constexpr void close(uint32_t now, Cause why) {
    state = DoorState::CLOSING;
    cause = why;
    stateSince = now;
    ++commandNumber;
  }

  constexpr void begin(uint32_t now, bool frontBlocked, bool rearBlocked) {
    stateSince = idleSince = now;
    if (frontBlocked || rearBlocked) {
      open(now, rearBlocked, Cause::OBSTRUCTION);
    } else {
      close(now, Cause::STARTUP);
    }
  }

  constexpr void fail() { state = DoorState::FAULT; }

  constexpr bool faceReady(uint32_t now, bool frontBlocked,
                           bool rearBlocked) const {
    return state == DoorState::CLOSED && !frontBlocked && !rearBlocked
        && uint32_t(now - idleSince) >= IDLE_FACE_MS;
  }

  constexpr void step(uint32_t now, bool frontBlocked, bool rearBlocked) {
    if (state == DoorState::FAULT) return;

    if (state == DoorState::CLOSED) {
      if (frontBlocked || rearBlocked) idleSince = now;
      if (!frontBlocked && !rearBlocked) frontArmed = true;
      if (frontArmed && frontBlocked) open(now, rearBlocked, Cause::FRONT);
      return;
    }

    if (state == DoorState::CLOSING) {
      if (frontBlocked || rearBlocked) {
        open(now, rearBlocked, Cause::OBSTRUCTION);
      } else if (uint32_t(now - stateSince) >= CLOSE_TRAVEL_MS) {
        state = DoorState::CLOSED;
        stateSince = idleSince = now;
        frontArmed = false;
      }
      return;
    }

    // Track a rear passage even if it occurs during opening/minimum-open time.
    // A rear beam already blocked when opening starts must clear first.
    if (!rearSeen && !rearBlocked) rearArmed = true;
    if (rearArmed && rearBlocked) {
      rearSeen = true;
      rearArmed = false;
    }
    if (rearSeen && !rearBlocked) rearPassed = true;

    if (state == DoorState::OPENING
        && uint32_t(now - stateSince) >= OPEN_TRAVEL_MS) {
      state = DoorState::OPEN;
      stateSince = openedAt = now;
    }

    if (state == DoorState::OPEN && !frontBlocked && !rearBlocked) {
      uint32_t elapsed = now - openedAt;
      if (rearPassed && elapsed >= MIN_OPEN_MS) {
        close(now, Cause::REAR_PASSED);
      } else if (elapsed >= AUTO_CLOSE_MS) {
        close(now, Cause::TIMEOUT);
      }
    }
  }
};

#ifdef COLLECTOR_SELF_TESTS
// Compile-time behavior tests: no test code runs on the board.
static_assert([]() constexpr {
  Beam b; b.begin(false, 0);
  b.sample(true, 1); b.sample(false, 10); b.sample(false, 50);
  if (b.blocked) return false;
  b.sample(true, 100); b.sample(true, 100 + DEBOUNCE_MS - 1);
  if (b.blocked) return false;
  b.sample(true, 100 + DEBOUNCE_MS);
  return b.blocked;
}(), "Short sensor glitches must not trigger detection");

static_assert([]() constexpr {
  Collector c; c.begin(0, false, false);
  c.step(CLOSE_TRAVEL_MS - 1, false, false);
  if (c.state != DoorState::CLOSING) return false;
  c.step(CLOSE_TRAVEL_MS, false, false);
  return c.state == DoorState::CLOSED;
}(), "Startup closure must use the configured travel time");

static_assert([]() constexpr {
  Collector c; c.begin(0, false, false);
  c.step(CLOSE_TRAVEL_MS, false, false);
  c.step(1000, false, false); c.step(1001, true, false);
  if (c.state != DoorState::OPENING) return false;
  uint32_t t = 1001 + OPEN_TRAVEL_MS;
  c.step(t, false, false);
  c.step(t + 1, false, true); c.step(t + 2, false, false);
  c.step(t + MIN_OPEN_MS - 1, false, false);
  if (!c.rearPassed || c.state != DoorState::OPEN) return false;
  c.step(t + MIN_OPEN_MS, false, false);
  return c.state == DoorState::CLOSING && c.cause == Cause::REAR_PASSED;
}(), "A rear passage must close only after the minimum-open interval");

static_assert([]() constexpr {
  Collector c; c.begin(0, false, false);
  c.step(CLOSE_TRAVEL_MS, false, false);
  c.step(1000, false, false); c.step(1001, true, false);
  c.step(1002, false, true); c.step(1003, false, false);
  c.step(1001 + OPEN_TRAVEL_MS, false, false);
  return c.rearPassed && c.state == DoorState::OPEN;
}(), "An early rear passage must be remembered");

static_assert([]() constexpr {
  Collector c; c.begin(0, false, false);
  c.step(CLOSE_TRAVEL_MS, false, false);
  c.step(1000, false, false); c.step(1001, true, true);
  c.step(1002, false, false);
  if (c.rearPassed) return false;
  c.step(1003, false, true); c.step(1004, false, false);
  return c.rearPassed;
}(), "An initially blocked rear beam must not count as a passage");

static_assert([]() constexpr {
  Collector c; c.begin(0, false, false);
  c.step(CLOSE_TRAVEL_MS, false, false);
  c.step(1000, false, false); c.step(1001, true, false);
  uint32_t t = 1001 + OPEN_TRAVEL_MS;
  c.step(t, false, false);
  c.step(t + AUTO_CLOSE_MS, true, false);
  if (c.state != DoorState::OPEN) return false;
  c.step(t + AUTO_CLOSE_MS + 1, false, false);
  return c.state == DoorState::CLOSING && c.cause == Cause::TIMEOUT;
}(), "Timeout closure must wait for both beams to clear");

static_assert([]() constexpr {
  Collector c; c.begin(0, false, false);
  c.step(1, true, false);
  return c.state == DoorState::OPENING && c.cause == Cause::OBSTRUCTION;
}(), "An obstruction during closure must cause reopening");

static_assert([]() constexpr {
  uint32_t start = 0xFFFFFF00u;
  Collector c; c.begin(start, false, false);
  c.step(uint32_t(start + CLOSE_TRAVEL_MS), false, false);
  if (c.state != DoorState::CLOSED) return false;
  return !c.faceReady(uint32_t(start + CLOSE_TRAVEL_MS + IDLE_FACE_MS - 1),
                       false, false)
      && c.faceReady(uint32_t(start + CLOSE_TRAVEL_MS + IDLE_FACE_MS),
                       false, false);
}(), "Travel and idle timing must work across millis rollover");
#endif

LiquidCrystal lcd(LCD_RS, LCD_E, LCD_D4, LCD_D5, LCD_D6, LCD_D7);
Adafruit_PWMServoDriver pwm(PCA_ADDRESS);
Beam front, rear;
Collector collector;
uint8_t previousScreen[2][16];
uint32_t testStartedAt = 0, lastPcaCheck = 0, sentCommand = 0;
DoorState lastLoggedState = DoorState::FAULT;
bool driverReady = false;

// Explicit prototypes also keep the Arduino preprocessor predictable.
void loadFace();
void putText(uint8_t screen[2][16], uint8_t row, const char* text);
void drawFace(uint8_t screen[2][16], uint32_t elapsed);
void commitScreen(const uint8_t screen[2][16]);
void renderScreen(uint32_t now);
void applyServoCommand();
void logDoorState();

void loadFace() {
  // Three gaze directions use slots 0..5; two lower smile halves use 6..7.
  for (uint8_t gaze = 0; gaze < 3; ++gaze) {
    uint16_t rows[8] = {
      0b0011111100, 0b0100000010, 0b1000000001, 0b1000000001,
      0b1000000001, 0b1000000001, 0b1000000001, 0b1000000001
    };
    uint16_t eyes = (1u << (7 - gaze)) | (1u << (4 - gaze));
    rows[3] |= eyes; rows[4] |= eyes;
    uint8_t left[8], right[8];
    for (uint8_t row = 0; row < 8; ++row) {
      left[row] = (rows[row] >> 5) & 0x1F;
      right[row] = rows[row] & 0x1F;
    }
    lcd.createChar(2 * gaze, left);
    lcd.createChar(2 * gaze + 1, right);
  }
  const uint16_t lower[8] = {
    0b1000000001, 0b1000000001, 0b1010000101, 0b1001001001,
    0b0100110010, 0b0010000100, 0b0001111000, 0b0000000000
  };
  uint8_t left[8], right[8];
  for (uint8_t row = 0; row < 8; ++row) {
    left[row] = (lower[row] >> 5) & 0x1F;
    right[row] = lower[row] & 0x1F;
  }
  lcd.createChar(6, left); lcd.createChar(7, right);
}

void putText(uint8_t screen[2][16], uint8_t row, const char* text) {
  for (uint8_t col = 0; col < 16 && text[col]; ++col)
    screen[row][col] = uint8_t(text[col]);
}

void drawFace(uint8_t screen[2][16], uint32_t elapsed) {
  const uint8_t gazeSequence[] = {0, 1, 2, 1};
  uint8_t gaze = gazeSequence[(elapsed / LOOK_MS) % 4];
  screen[0][7] = 2 * gaze; screen[0][8] = 2 * gaze + 1;
  screen[1][7] = 6; screen[1][8] = 7;
}

void commitScreen(const uint8_t screen[2][16]) {
  // Write changed runs only; do not clear/repaint the LCD in every loop.
  for (uint8_t row = 0; row < 2; ++row) {
    bool cursorInPlace = false;
    for (uint8_t col = 0; col < 16; ++col) {
      if (screen[row][col] != previousScreen[row][col]) {
        if (!cursorInPlace) lcd.setCursor(col, row);
        lcd.write(screen[row][col]);
        previousScreen[row][col] = screen[row][col];
        cursorInPlace = true;
      } else {
        cursorInPlace = false;
      }
    }
  }
}

void renderScreen(uint32_t now) {
  uint8_t screen[2][16];
  memset(screen, ' ', sizeof(screen));

  if (LCD_TEST_ONLY) {
    uint32_t elapsed = now - testStartedAt;
    if (elapsed < IDLE_FACE_MS) {
      putText(screen, 0, "LCD TEST OK");
      putText(screen, 1, "Face after 3 sec");
    } else {
      drawFace(screen, elapsed - IDLE_FACE_MS);
    }
  } else if (collector.state == DoorState::FAULT) {
    putText(screen, 0, "SERVO LINK ERROR");
    putText(screen, 1, "Check PCA9685");
  } else if (collector.faceReady(now, front.blocked, rear.blocked)) {
    drawFace(screen, uint32_t(now - collector.idleSince) - IDLE_FACE_MS);
  } else {
    switch (collector.state) {
      case DoorState::CLOSED:
        if (rear.blocked) {
          putText(screen, 0, "Rear: BLOCKED");
          putText(screen, 1, "Doors CLOSED");
        } else if (uint32_t(now - collector.stateSince) < RESULT_MS
                   && collector.cause == Cause::REAR_PASSED) {
          putText(screen, 0, "Rear: CROSSED");
          putText(screen, 1, "Doors CLOSED");
        } else if (uint32_t(now - collector.stateSince) < RESULT_MS
                   && collector.cause == Cause::TIMEOUT) {
          putText(screen, 0, "Wait timed out");
          putText(screen, 1, "Doors CLOSED");
        } else {
          putText(screen, 0, "Doors CLOSED");
          putText(screen, 1, "Waiting for ball");
        }
        break;
      case DoorState::OPENING:
        putText(screen, 0, collector.cause == Cause::OBSTRUCTION
                             ? "Path BLOCKED" : "Ball DETECTED");
        putText(screen, 1, "Doors OPENING");
        break;
      case DoorState::OPEN:
        putText(screen, 0, "Doors OPEN");
        putText(screen, 1, rear.blocked ? "Rear: BLOCKED"
            : front.blocked ? "Front: BLOCKED"
            : collector.rearPassed ? "Rear: CROSSED" : "Waiting for rear");
        break;
      case DoorState::CLOSING:
        putText(screen, 0, collector.cause == Cause::REAR_PASSED
                              ? "Rear: CROSSED"
                              : collector.cause == Cause::TIMEOUT
                                  ? "Wait timed out" : "Starting up");
        putText(screen, 1, "Doors CLOSING");
        break;
      case DoorState::FAULT: break;
    }
  }
  commitScreen(screen);
}

void applyServoCommand() {
  if (!driverReady || collector.state == DoorState::FAULT
      || sentCommand == collector.commandNumber) return;
  pwm.writeMicroseconds(SERVO_CHANNEL,
      collector.state == DoorState::OPENING ? OPEN_US : CLOSED_US);
  sentCommand = collector.commandNumber;
}

void logDoorState() {
  if (collector.state == lastLoggedState) return;
  lastLoggedState = collector.state;
  switch (collector.state) {
    case DoorState::CLOSED: Serial.println("DOORS: CLOSED (timed estimate)"); break;
    case DoorState::OPENING: Serial.println("DOORS: OPENING"); break;
    case DoorState::OPEN: Serial.println("DOORS: OPEN (timed estimate)"); break;
    case DoorState::CLOSING: Serial.println("DOORS: CLOSING"); break;
    case DoorState::FAULT: Serial.println("ERROR: PCA9685 link lost/not found"); break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);
  lcd.begin(16, 2);
  lcd.noCursor(); lcd.noBlink();
  loadFace();
  memset(previousScreen, 0xFF, sizeof(previousScreen));
  testStartedAt = millis();
  if (LCD_TEST_ONLY) {
    Serial.println("LCD-only test: servo control is disabled.");
    renderScreen(millis());
    return;
  }

  pinMode(FRONT_PIN, INPUT_PULLUP);
  pinMode(REAR_PIN, INPUT_PULLUP);
  uint32_t now = millis();
  front.begin(digitalRead(FRONT_PIN) == LOW, now);
  rear.begin(digitalRead(REAR_PIN) == LOW, now);

  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  Wire.setTimeOut(20);
  if (!pwm.begin()) {
    collector.fail();
    Serial.println("ERROR: PCA9685 not found at 0x40");
    renderScreen(millis());
    return;
  }
  pwm.setPWMFreq(50);
  delay(10);
  driverReady = true;
  now = millis();
  lastPcaCheck = now;
  collector.begin(now, front.blocked, rear.blocked);
  applyServoCommand();
  logDoorState();
  renderScreen(now);
  Serial.println("READY: front=GPIO0, rear=GPIO1; blocked=LOW.");
}

void loop() {
  uint32_t now = millis();
  if (LCD_TEST_ONLY) {
    renderScreen(now);
    delay(1);
    return;
  }

  if (front.sample(digitalRead(FRONT_PIN) == LOW, now))
    Serial.println(front.blocked ? "FRONT: BLOCKED" : "FRONT: CLEAR");
  if (rear.sample(digitalRead(REAR_PIN) == LOW, now))
    Serial.println(rear.blocked ? "REAR: BLOCKED" : "REAR: CLEAR");

  bool hadRearPassage = collector.rearPassed;
  collector.step(now, front.blocked, rear.blocked);
  if (!hadRearPassage && collector.rearPassed)
    Serial.println("REAR: CROSSED (blocked, then clear)");

  if (driverReady && uint32_t(now - lastPcaCheck) >= 1000) {
    lastPcaCheck = now;
    Wire.beginTransmission(PCA_ADDRESS);
    if (Wire.endTransmission() != 0) {
      collector.fail();
      pwm.setPWM(SERVO_CHANNEL, 0, 4096); // Best-effort pulse shutdown.
      driverReady = false;
    }
  }
  applyServoCommand();
  logDoorState();
  renderScreen(now);
  delay(1);
}
