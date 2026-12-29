#include <Arduino.h>
#include <EEPROM.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---------------- OLED ----------------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ---------------- Buttons & buzzer ----------------
#define PIN_BTN_LEFT   A1   // BUTTON 1
#define PIN_BTN_BACK   A2   // BUTTON 2
#define PIN_BTN_RIGHT  A3   // BUTTON 3
#define PIN_BTN_SELECT 7    // BUTTON 4
#define PIN_BUZZER     4

#define BTN_NONE   0
#define BTN_LEFT   1
#define BTN_BACK   2
#define BTN_RIGHT  3
#define BTN_SELECT 4

// ---------------- Pin configuration ----------------
// MUX select pins (read channels 1 through 14; skip 0 and 15)
#define MUX_S0 2
#define MUX_S1 3
#define MUX_S2 8
#define MUX_S3 9
#define MUX_SIG A0

// Motor pins
const int PWM_A = 10; // Right motor PWM
const int DIR_A = 12; // Right motor direction
const int PWM_B = 11; // Left motor PWM
const int DIR_B = 13; // Left motor direction

// If a wheel's forward direction is reversed, swap HIGH and LOW here.
const int RIGHT_FORWARD_LEVEL = HIGH;
const int LEFT_FORWARD_LEVEL  = HIGH;

// ---------------- Line follower settings ----------------
const int SENSOR_COUNT = 14;
const int CalibSpeed = 75;
const unsigned long CALIBRATION_TIME_MS = 3500;
const unsigned long TURN_TIMEOUT_MS = 3000;   // line khuje na pele ghora bondho
const unsigned long FINISH_HOLD_MS = 25;      // sob sensor black thakle stop
const bool FINISH_STOP = true;                // finish stop na chaile false

// Menu theke change howa setting (EEPROM e save hoy)
int   baseSpeed = 90;
float Kp = 3.0f;
float Kd = 60.0f;
int   gapTimeMs = 700;

// Sharp turn settings
const float SHARP_ERROR = 35.0f;              // eta er beshi error hole sharp turn dhora hobe
const unsigned long SHARP_HOLD_MS = 40;       // sharp turn e line harale kotokkhon shoja jabe
const int SPIN_BOOST = 25;                    // reverse ghurar somoy extra speed

// Follow chalar somoy use hoy
int runBase = 90;
int runMax = 140;

const float CENTER_POSITION = 75.0f;
const int sensorWeightValue[SENSOR_COUNT] = {
  10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130, 140
};

// ---------------- EEPROM ----------------
const int EEPROM_ADDRESS = 0;           // calibration
const int SETTINGS_ADDRESS = 64;        // settings
const uint16_t EEPROM_KEY = 8802;
const uint16_t SETTINGS_KEY = 4471;

struct CalibrationData {
  int minValue[SENSOR_COUNT];
  int maxValue[SENSOR_COUNT];
  uint16_t key;
};

struct SettingsData {
  int baseSpeed;
  float kp;
  float kd;
  int gapMs;
  uint16_t key;
};

// ---------------- Sensor variables ----------------
int sensorReading[SENSOR_COUNT];
int minValue[SENSOR_COUNT];
int maxValue[SENSOR_COUNT];
int referenceValue[SENSOR_COUNT];
uint8_t s[SENSOR_COUNT];
bool calibrated = false;

int sumOnSensor = 0;
long sensorWeightSum = 0;
float linePosition = 0;
float error = 0;
float previousError = 0;
uint8_t direction = 0;       // 1 = last line was on right, 2 = on left
unsigned long blackTimer = 0;
bool abortRun = false;

// ---------------- Menu ----------------
const int MENU_COUNT = 7;
const char* const menuNames[MENU_COUNT] = {
  "START", "CALIB", "SENSORS", "SPEED", "KP", "KD", "GAP TIME"
};

// ---------------- Prototypes ----------------
void readRaw();
void readSensors();
void computeError();
void handleLineLost();
void stopMotors();
void motor(int leftSpeed, int rightSpeed);
void leftMotorForward(int speed);
void leftMotorBackward(int speed);
void rightMotorForward(int speed);
void rightMotorBackward(int speed);
void setMotor(int pwmPin, int dirPin, int forwardLevel, int signedSpeed);

// =====================================================
//                   BUTTON / BUZZER
// =====================================================
void beep(int ms = 30) {
  digitalWrite(PIN_BUZZER, HIGH);
  delay(ms);
  digitalWrite(PIN_BUZZER, LOW);
}

int rawButton() {
  if (digitalRead(PIN_BTN_LEFT) == LOW) return BTN_LEFT;
  if (digitalRead(PIN_BTN_BACK) == LOW) return BTN_BACK;
  if (digitalRead(PIN_BTN_RIGHT) == LOW) return BTN_RIGHT;
  if (digitalRead(PIN_BTN_SELECT) == LOW) return BTN_SELECT;
  return BTN_NONE;
}

// Debounced button read. Press korle ekbar value dey ar beep kore.
// repeat = true hole Left/Right dhore rakhle bar bar value dey.
int getButton(bool repeat = false) {
  static int lastBtn = BTN_NONE;
  static unsigned long releaseTime = 0;
  static unsigned long holdStart = 0;
  static unsigned long lastRepeat = 0;

  int b = rawButton();
  unsigned long now = millis();

  if (b == BTN_NONE) {
    if (lastBtn != BTN_NONE) releaseTime = now;
    lastBtn = BTN_NONE;
    return BTN_NONE;
  }

  if (b != lastBtn) {
    if (now - releaseTime < 30) return BTN_NONE;  // bounce
    lastBtn = b;
    holdStart = now;
    lastRepeat = now;
    beep();
    return b;
  }

  if (repeat && (b == BTN_LEFT || b == BTN_RIGHT) &&
      now - holdStart > 400 && now - lastRepeat > 100) {
    lastRepeat = now;
    return b;
  }
  return BTN_NONE;
}

int waitButton() {
  while (true) {
    int b = getButton();
    if (b != BTN_NONE) return b;
  }
}

void waitRelease() {
  while (rawButton() != BTN_NONE) {}
  delay(50);
}

// =====================================================
//                   DISPLAY HELPERS
// =====================================================
void printC(const char* text, int y, int size) {
  int w = strlen(text) * 6 * size;
  int x = (SCREEN_WIDTH - w) / 2;
  if (x < 0) x = 0;
  display.setTextSize(size);
  display.setCursor(x, y);
  display.print(text);
}

void printC(const __FlashStringHelper* text, int y, int size) {
  int w = strlen_P((PGM_P)text) * 6 * size;
  int x = (SCREEN_WIDTH - w) / 2;
  if (x < 0) x = 0;
  display.setTextSize(size);
  display.setCursor(x, y);
  display.print(text);
}

void showMessage(const __FlashStringHelper* l1, const __FlashStringHelper* l2) {
  display.clearDisplay();
  printC(l1, 16, 1);
  printC(l2, 32, 1);
  printC(F("Press any button"), 52, 1);
  display.display();
  waitButton();
}

void drawMenu(int sel) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // Header
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(F("LINE FOLLOWER"));
  display.setCursor(104, 0);
  display.print(sel + 1);
  display.print('/');
  display.print(MENU_COUNT);
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

  // Arrows + item name
  display.setTextSize(2);
  display.setCursor(0, 28);
  display.print('<');
  display.setCursor(116, 28);
  display.print('>');
  printC(menuNames[sel], 28, 2);

  // Info line
  display.setTextSize(1);
  display.setCursor(24, 54);
  switch (sel) {
    case 0: display.print(calibrated ? F("Ready") : F("Not calibrated")); break;
    case 1: display.print(calibrated ? F("Calibrated") : F("Not calibrated")); break;
    case 3: display.print(F("Value: ")); display.print(baseSpeed); break;
    case 4: display.print(F("Value: ")); display.print(Kp, 1); break;
    case 5: display.print(F("Value: ")); display.print(Kd, 0); break;
    case 6: display.print(F("Value: ")); display.print(gapTimeMs); display.print(F(" ms")); break;
    default: break;
  }
  display.display();
}

// =====================================================
//                   EEPROM LOAD / SAVE
// =====================================================
void saveCalibration() {
  CalibrationData data;
  for (int i = 0; i < SENSOR_COUNT; i++) {
    data.minValue[i] = minValue[i];
    data.maxValue[i] = maxValue[i];
  }
  data.key = EEPROM_KEY;
  EEPROM.put(EEPROM_ADDRESS, data);
}

void loadCalibration() {
  CalibrationData data;
  EEPROM.get(EEPROM_ADDRESS, data);
  if (data.key == EEPROM_KEY) {
    for (int i = 0; i < SENSOR_COUNT; i++) {
      minValue[i] = data.minValue[i];
      maxValue[i] = data.maxValue[i];
      referenceValue[i] = (minValue[i] + maxValue[i]) / 2;
    }
    calibrated = true;
  } else {
    calibrated = false;
  }
}

void saveSettings() {
  SettingsData d;
  d.baseSpeed = baseSpeed;
  d.kp = Kp;
  d.kd = Kd;
  d.gapMs = gapTimeMs;
  d.key = SETTINGS_KEY;
  EEPROM.put(SETTINGS_ADDRESS, d);
}

void loadSettings() {
  SettingsData d;
  EEPROM.get(SETTINGS_ADDRESS, d);
  if (d.key == SETTINGS_KEY) {
    baseSpeed = constrain(d.baseSpeed, 20, 250);
    Kp = constrain(d.kp, 0.0f, 20.0f);
    Kd = constrain(d.kd, 0.0f, 300.0f);
    gapTimeMs = constrain(d.gapMs, 100, 3000);
  }
}

// =====================================================
//                   VALUE EDITOR
// =====================================================
bool editValue(const __FlashStringHelper* title, float &val, float step,
               float mn, float mx, uint8_t dec) {
  float v = val;
  bool redraw = true;

  while (true) {
    if (redraw) {
      char buf[12];
      dtostrf(v, 0, dec, buf);

      display.clearDisplay();
      display.setTextColor(SSD1306_WHITE);
      printC(title, 0, 1);
      display.drawLine(0, 10, 127, 10, SSD1306_WHITE);
      printC(buf, 22, 3);
      printC(F("< > change"), 46, 1);
      printC(F("SEL=save BACK=cancel"), 56, 1);
      display.display();
      redraw = false;
    }

    int b = getButton(true);
    if (b == BTN_LEFT)  { v = constrain(v - step, mn, mx); redraw = true; }
    if (b == BTN_RIGHT) { v = constrain(v + step, mn, mx); redraw = true; }
    if (b == BTN_SELECT) { val = v; return true; }
    if (b == BTN_BACK) return false;
  }
}

void editSpeed() {
  float v = baseSpeed;
  if (editValue(F("SPEED"), v, 5, 20, 250, 0)) {
    baseSpeed = (int)v;
    saveSettings();
  }
}

void editKp() {
  if (editValue(F("KP"), Kp, 0.5f, 0, 20, 1)) saveSettings();
}

void editKd() {
  if (editValue(F("KD"), Kd, 5, 0, 300, 0)) saveSettings();
}

void editGap() {
  float v = gapTimeMs;
  if (editValue(F("GAP TIME (ms)"), v, 50, 100, 3000, 0)) {
    gapTimeMs = (int)v;
    saveSettings();
  }
}

// =====================================================
//                   SENSOR VIEW
// =====================================================
void sensorView() {
  bool rawMode = false;

  while (true) {
    readSensors();

    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);

    if (!rawMode) {
      printC(F("SENSORS (digital)"), 0, 1);
      for (int i = 0; i < SENSOR_COUNT; i++) {
        int x = 8 + i * 8;
        if (s[i]) display.fillRect(x, 14, 7, 12, SSD1306_WHITE);
        else display.drawRect(x, 14, 7, 12, SSD1306_WHITE);
      }
      display.setCursor(0, 32);
      display.print(F("Sum: "));
      display.print(sumOnSensor);
      display.setCursor(0, 42);
      display.print(F("Err: "));
      if (sumOnSensor > 0) {
        float pos = (float)sensorWeightSum / (float)sumOnSensor;
        display.print(CENTER_POSITION - pos, 1);
      } else {
        display.print(F("--"));
      }
      printC(F("SEL=raw BACK=exit"), 56, 1);
    } else {
      printC(F("SENSORS (raw ADC)"), 0, 1);
      for (int i = 0; i < SENSOR_COUNT; i++) {
        display.setCursor((i % 4) * 32, 12 + (i / 4) * 10);
        display.print(sensorReading[i]);
      }
      printC(F("SEL=digital BACK=exit"), 56, 1);
    }
    display.display();

    int b = getButton();
    if (b == BTN_BACK) return;
    if (b == BTN_SELECT) rawMode = !rawMode;
  }
}

// =====================================================
//                   CALIBRATION
// =====================================================
void calibrateMenu() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  printC(F("CALIBRATION"), 0, 1);
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);
  printC(F("Put robot on line"), 20, 1);
  printC(F("SEL = start"), 38, 1);
  printC(F("BACK = cancel"), 50, 1);
  display.display();

  while (true) {
    int b = getButton();
    if (b == BTN_BACK) return;
    if (b == BTN_SELECT) break;
  }

  display.clearDisplay();
  printC(F("CALIBRATING..."), 28, 1);
  display.display();
  delay(500);

  for (int i = 0; i < SENSOR_COUNT; i++) {
    minValue[i] = 1023;
    maxValue[i] = 0;
  }

  // Spin in place so each sensor samples both black line and white floor.
  rightMotorForward(CalibSpeed);
  leftMotorBackward(CalibSpeed);

  unsigned long startTime = millis();
  while (millis() - startTime < CALIBRATION_TIME_MS) {
    readRaw();
    for (int i = 0; i < SENSOR_COUNT; i++) {
      if (sensorReading[i] < minValue[i]) minValue[i] = sensorReading[i];
      if (sensorReading[i] > maxValue[i]) maxValue[i] = sensorReading[i];
    }
  }

  stopMotors();
  delay(200);

  int goodCount = 0;
  for (int i = 0; i < SENSOR_COUNT; i++) {
    referenceValue[i] = (minValue[i] + maxValue[i]) / 2;
    if (maxValue[i] - minValue[i] >= 30) goodCount++;
  }

  saveCalibration();
  calibrated = true;

  beep(150);
  display.clearDisplay();
  printC(F("CALIBRATION DONE"), 8, 1);
  display.setTextSize(2);
  display.setCursor(30, 26);
  display.print(goodCount);
  display.print(F("/14"));
  display.setTextSize(1);
  printC(F("sensors OK"), 44, 1);
  if (goodCount < SENSOR_COUNT) printC(F("Some sensors weak!"), 54, 1);
  display.display();
  waitButton();
}

// =====================================================
//                   LINE FOLLOW
// =====================================================
void followLine() {
  if (!calibrated) {
    showMessage(F("Not calibrated!"), F("Run CALIB first"));
    return;
  }

  runBase = baseSpeed;
  runMax = constrain(baseSpeed + 50, 0, 255);

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  printC(F("RUNNING"), 16, 2);
  printC(F("BACK = stop"), 46, 1);
  display.display();
  waitRelease();
  delay(1000);

  error = 0;
  previousError = 0;
  direction = 0;
  blackTimer = 0;
  abortRun = false;

  while (true) {
    if (digitalRead(PIN_BTN_BACK) == LOW) break;

    readSensors();

    // Line nai: dash gap hote pare, sharp turn hote pare, ba line sotti shesh
    if (sumOnSensor == 0) {
      handleLineLost();
      if (abortRun) break;
      continue;
    }

    // Last kon dike line chilo mone rakho
    if (s[0] == 0 && s[SENSOR_COUNT - 1] == 1) direction = 1;
    if (s[0] == 1 && s[SENSOR_COUNT - 1] == 0) direction = 2;

    // Finish: sob sensor black
    if (FINISH_STOP && sumOnSensor == SENSOR_COUNT) {
      if (blackTimer == 0) blackTimer = millis();
      if (millis() - blackTimer >= FINISH_HOLD_MS) {
        stopMotors();
        beep(300);
        display.clearDisplay();
        printC(F("FINISH"), 20, 2);
        printC(F("BACK = menu"), 50, 1);
        display.display();
        waitRelease();
        while (waitButton() != BTN_BACK) {}
        return;
      }
    } else {
      blackTimer = 0;
    }

    computeError();

    float correction = (error * Kp) + ((error - previousError) * Kd);
    previousError = error;

    int leftSpeed = constrain((int)(runBase - correction), -runMax, runMax);
    int rightSpeed = constrain((int)(runBase + correction), -runMax, runMax);
    motor(leftSpeed, rightSpeed);
  }

  stopMotors();
  beep();
  waitRelease();
}

void handleLineLost() {
  // Last error boro hole sharp turn, chhoto hole dash gap
  bool sharp = fabs(error) >= SHARP_ERROR;
  unsigned long holdMs = sharp ? SHARP_HOLD_MS : (unsigned long)gapTimeMs;

  // Sharp turn e error-er sign dekhe dik thik kora (error < 0 mane line daan dike chilo)
  uint8_t turnDir = direction;
  if (sharp) turnDir = (error < 0) ? 1 : 2;

  // 1) Ektu shoja jao, line pele abar follow koro
  unsigned long startTime = millis();
  bool found = false;
  while (millis() - startTime < holdMs) {
    if (digitalRead(PIN_BTN_BACK) == LOW) { abortRun = true; return; }
    motor(runBase, runBase);
    readSensors();
    if (sumOnSensor > 0) {
      found = true;
      break;
    }
  }

  if (!found) {
    // 2) Ekta wheel reverse kore druto ghuro
    int spin = constrain(runBase + SPIN_BOOST, 0, 255);
    if (turnDir == 1) motor(spin, -spin);   // right e ghuro
    else motor(-spin, spin);                // left e ghuro

    startTime = millis();
    while (millis() - startTime < TURN_TIMEOUT_MS) {
      if (digitalRead(PIN_BTN_BACK) == LOW) { abortRun = true; return; }
      readSensors();
      if (s[6] == 1 || s[7] == 1) break;   // majhkhaner sensor line pailei thamo
    }
  }

  readSensors();
  if (sumOnSensor > 0) {
    computeError();
    previousError = error;   // derivative kick ekano
  }
}

void computeError() {
  linePosition = (float)sensorWeightSum / (float)sumOnSensor;
  error = CENTER_POSITION - linePosition;
}

// =====================================================
//                   SENSOR READING
// =====================================================
void readRaw() {
  // The mux channel numbers are 1..14. Channel 0 and channel 15 are skipped.
  for (int channel = 1; channel <= 14; channel++) {
    int index = channel - 1;

    digitalWrite(MUX_S0, (channel >> 0) & 1);
    digitalWrite(MUX_S1, (channel >> 1) & 1);
    digitalWrite(MUX_S2, (channel >> 2) & 1);
    digitalWrite(MUX_S3, (channel >> 3) & 1);

    delayMicroseconds(30);
    analogRead(MUX_SIG); // discard first conversion after switching channel
    sensorReading[index] = analogRead(MUX_SIG);
  }
}

void readSensors() {
  readRaw();
  sumOnSensor = 0;
  sensorWeightSum = 0;

  for (int i = 0; i < SENSOR_COUNT; i++) {
    int range = maxValue[i] - minValue[i];
    // Tomar sensor e black = low ADC, tai reading < reference mane line
    if (calibrated && range >= 30 && sensorReading[i] < referenceValue[i]) s[i] = 1;
    else s[i] = 0;

    sumOnSensor += s[i];
    sensorWeightSum += (long)s[i] * sensorWeightValue[i];
  }
}

// =====================================================
//                   MOTORS
// =====================================================
void motor(int leftSpeed, int rightSpeed) {
  if (leftSpeed < 0) leftMotorBackward(-leftSpeed);
  else leftMotorForward(leftSpeed);

  if (rightSpeed < 0) rightMotorBackward(-rightSpeed);
  else rightMotorForward(rightSpeed);
}

void setMotor(int pwmPin, int dirPin, int forwardLevel, int signedSpeed) {
  int magnitude = constrain(abs(signedSpeed), 0, 255);
  int dir = (signedSpeed >= 0)
              ? forwardLevel
              : (forwardLevel == HIGH ? LOW : HIGH);
  digitalWrite(dirPin, dir);
  analogWrite(pwmPin, magnitude);
}

void rightMotorForward(int speed) {
  setMotor(PWM_A, DIR_A, RIGHT_FORWARD_LEVEL, speed);
}

void rightMotorBackward(int speed) {
  setMotor(PWM_A, DIR_A, RIGHT_FORWARD_LEVEL, -speed);
}

void leftMotorForward(int speed) {
  setMotor(PWM_B, DIR_B, LEFT_FORWARD_LEVEL, speed);
}

void leftMotorBackward(int speed) {
  setMotor(PWM_B, DIR_B, LEFT_FORWARD_LEVEL, -speed);
}

void stopMotors() {
  analogWrite(PWM_A, 0);
  analogWrite(PWM_B, 0);
  digitalWrite(DIR_A, LOW);
  digitalWrite(DIR_B, LOW);
}

// =====================================================
//                   MENU LOOP
// =====================================================
void runMenuItem(int sel) {
  switch (sel) {
    case 0: followLine(); break;
    case 1: calibrateMenu(); break;
    case 2: sensorView(); break;
    case 3: editSpeed(); break;
    case 4: editKp(); break;
    case 5: editKd(); break;
    case 6: editGap(); break;
  }
}

void menuLoop() {
  int sel = 0;
  drawMenu(sel);

  while (true) {
    int b = getButton();
    if (b == BTN_NONE) continue;

    if (b == BTN_LEFT) sel = (sel + MENU_COUNT - 1) % MENU_COUNT;
    else if (b == BTN_RIGHT) sel = (sel + 1) % MENU_COUNT;
    else if (b == BTN_SELECT) runMenuItem(sel);

    drawMenu(sel);
  }
}

// =====================================================
//                   SETUP / LOOP
// =====================================================
// Runs once when the robot is switched on
void setup() {
  // Sensor multiplexer
  pinMode(MUX_S0, OUTPUT);
  pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT);
  pinMode(MUX_S3, OUTPUT);
  pinMode(MUX_SIG, INPUT);

  // Motors, stopped at first
  pinMode(PWM_A, OUTPUT);
  pinMode(DIR_A, OUTPUT);
  pinMode(PWM_B, OUTPUT);
  pinMode(DIR_B, OUTPUT);
  stopMotors();

  // Buttons connect the pin to GND, so pressed = LOW
  pinMode(PIN_BTN_LEFT, INPUT_PULLUP);
  pinMode(PIN_BTN_BACK, INPUT_PULLUP);
  pinMode(PIN_BTN_RIGHT, INPUT_PULLUP);
  pinMode(PIN_BTN_SELECT, INPUT_PULLUP);

  // Buzzer
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);

  // OLED at the usual address, 0x3C. Serial is left out on purpose: the screen
  // buffer takes 1 KB, and a Nano or Uno has only 2 KB of memory.
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    while (true) {   // no screen: one beep every second
      beep(100);
      delay(900);
    }
  }
  display.clearDisplay();
  display.display();

  // Bring back the saved calibration and settings
  loadCalibration();
  loadSettings();

  beep(100);
}

// The menu runs for as long as the robot is on
void loop() {
  menuLoop();
}
