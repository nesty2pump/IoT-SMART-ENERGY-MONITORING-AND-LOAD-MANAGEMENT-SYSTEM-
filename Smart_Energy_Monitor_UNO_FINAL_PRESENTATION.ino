/*
  FINAL PRESENTATION BUILD
  Arduino Uno + INA3221 + SSD1306 OLED + 4-channel relay
  2-load demo: 10 W bulb + 5 W bulb

  This keeps the SAME I2C startup order as the version that worked:
      Wire.begin();
      Wire.setClock(100000);
      oled.begin(...);
      findAndInitINA();

  It also adds an I2C timeout so a flaky INA connection should NOT freeze
  the whole Uno/Serial Monitor.

  WIRING
  ------------------------------------------------------------
  OLED SDA -------- A4
  INA SDA  -------- A4

  OLED SCL/SCK ---- A5
  INA SCL  -------- A5

  OLED VDD -------- 3.3 V
  INA VCC  -------- 3.3 V

  Arduino GND ----- COMMON GND
  OLED GND -------- COMMON GND
  INA GND  -------- COMMON GND
  Relay GND ------- COMMON GND
  5 V supply GND -- COMMON GND
  12 V supply GND - COMMON GND

  Relay VCC ------- 5 V
  Relay JD-VCC ---- 5 V

  Arduino D8 ------ Relay IN2  = CH1 = 10 W bulb
  Arduino D10 ----- Relay IN4  = CH2 = 5 W bulb

  Button:
  Arduino D7 ------ button ------ GND

  IMPORTANT:
  - DO NOT connect A4/SDA or A5/SCL directly to 3.3 V.
  - Load 1 is assumed on INA physical CH1.
  - Load 2 is assumed on INA physical CH3.
  - Relay board is assumed ACTIVE-LOW.
  - Budget is DISPLAY ONLY and never turns a load off.
  - Only LIMIT + AUTO can shed the 5 W bulb.

  SERIAL MONITOR
  ------------------------------------------------------------
  115200 baud
  Line ending: New Line

  COMMANDS
  CH1 ON
  CH1 OFF
  CH2 ON
  CH2 OFF
  ALL ON
  ALL OFF
  AUTO ON
  AUTO OFF
  LIMIT 12
  LIMIT 0
  TARIFF 225
  BUDGET 5
  STATUS
  RESET
  HELP
*/

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>
#include <ctype.h>
#include <string.h>
#include <stdlib.h>

// ---------------- Relay / button pins ----------------
const uint8_t RELAY_PIN[2] = {8, 10};  // D8->IN2, D10->IN4
const uint8_t BTN_PIN = 7;
const bool RELAY_ACTIVE_LOW = true;

// ---------------- INA3221 ----------------
uint8_t INA_ADDR = 0x40;
const float SHUNT_OHMS = 0.100f;       // R100
const float NOMINAL_LOAD_V = 12.0f;

// Load 1 -> INA CH1, Load 2 -> INA CH3
const uint8_t INA_PHYSICAL_CH[2] = {0, 2};

bool inaOK = false;

// ---------------- OLED ----------------
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
bool oledOK = false;

// ---------------- Measurements ----------------
struct LoadData {
  float busV;
  float signedA;
  float amps;
  float watts;
  double wh;
  bool valid;
  bool estimated;
};

LoadData loadData[2] = {};

// ---------------- Load state ----------------
bool requestedOn[2] = {false, false};
bool actualOn[2] = {false, false};

bool autoMode = false;
bool load2Shed = false;

float powerLimitW = 0.0f;    // 0 = disabled
float tariff = 225.0f;       // Naira/kWh
float displayBudgetN = 0.0f; // display only

// ---------------- Timing ----------------
// Uno is slower than ESP32, so do not hammer I2C unnecessarily.
const unsigned long SENSOR_INTERVAL_MS = 1000;
const unsigned long OLED_REFRESH_MS = 500;
const unsigned long PAGE_ROTATE_MS = 5000;
const unsigned long SERIAL_HEARTBEAT_MS = 2000;
const unsigned long INA_RETRY_MS = 3000;

unsigned long lastSensorMs = 0;
unsigned long lastOledMs = 0;
unsigned long lastPageMs = 0;
unsigned long lastSerialMs = 0;
unsigned long lastInaRetryMs = 0;

uint8_t oledPage = 0; // 0 total, 1 load1, 2 load2, 3 control

// ---------------- Button ----------------
bool lastButtonState = HIGH;
unsigned long lastButtonChangeMs = 0;
unsigned long buttonDownMs = 0;
bool longPressHandled = false;

// ---------------- Serial command buffer ----------------
char commandBuffer[40];
uint8_t commandPos = 0;

// ============================================================
// Utility
// ============================================================

float totalWatts() {
  return loadData[0].watts + loadData[1].watts;
}

double totalWh() {
  return loadData[0].wh + loadData[1].wh;
}

double totalKwh() {
  return totalWh() / 1000.0;
}

double totalCost() {
  return totalKwh() * tariff;
}

float nairaPerSecond(float watts) {
  return (watts / 1000.0f) * tariff / 3600.0f;
}

// ============================================================
// Relay
// ============================================================

void writeRelay(uint8_t index, bool on) {
  bool level;

  if (RELAY_ACTIVE_LOW) {
    level = on ? LOW : HIGH;
  } else {
    level = on ? HIGH : LOW;
  }

  digitalWrite(RELAY_PIN[index], level);
  actualOn[index] = on;
}

void applyRelays() {
  writeRelay(0, requestedOn[0]);
  writeRelay(1, requestedOn[1] && !load2Shed);
}

// ============================================================
// I2C helpers
// ============================================================

void clearWireTimeoutFlag() {
#if defined(WIRE_HAS_TIMEOUT)
  if (Wire.getWireTimeoutFlag()) {
    Wire.clearWireTimeoutFlag();
  }
#endif
}

bool wireTimedOut() {
#if defined(WIRE_HAS_TIMEOUT)
  if (Wire.getWireTimeoutFlag()) {
    Wire.clearWireTimeoutFlag();
    return true;
  }
#endif
  return false;
}

bool i2cPing(uint8_t addr) {
  clearWireTimeoutFlag();

  Wire.beginTransmission(addr);
  uint8_t err = Wire.endTransmission();

  if (wireTimedOut()) return false;
  return err == 0;
}

// ============================================================
// INA3221
// ============================================================

bool inaWrite16(uint8_t reg, uint16_t value) {
  clearWireTimeoutFlag();

  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg);
  Wire.write((uint8_t)(value >> 8));
  Wire.write((uint8_t)(value & 0xFF));

  uint8_t err = Wire.endTransmission();

  if (wireTimedOut()) return false;
  return err == 0;
}

bool inaRead16(uint8_t reg, int16_t &value) {
  clearWireTimeoutFlag();

  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg);

  // Keep the SAME repeated-start style as the working code.
  uint8_t err = Wire.endTransmission(false);

  if (wireTimedOut() || err != 0) return false;

  int n = Wire.requestFrom((int)INA_ADDR, 2);

  if (wireTimedOut() || n != 2) return false;

  uint16_t raw = ((uint16_t)Wire.read() << 8) | Wire.read();
  value = (int16_t)raw;

  return true;
}

bool findAndInitINA() {
  for (uint8_t addr = 0x40; addr <= 0x43; addr++) {
    if (i2cPing(addr)) {
      INA_ADDR = addr;

      // Same configuration used in the working code.
      if (!inaWrite16(0x00, 0x7727)) {
        inaOK = false;
        Serial.println(F("INA FOUND, CONFIG FAILED"));
        return false;
      }

      inaOK = true;
      Serial.print(F("INA3221 DETECTED @ 0x"));
      Serial.println(INA_ADDR, HEX);

      return true;
    }
  }

  inaOK = false;
  Serial.println(F("INA3221 NOT DETECTED"));
  return false;
}

void clearMeasurements() {
  for (uint8_t i = 0; i < 2; i++) {
    loadData[i].busV = 0;
    loadData[i].signedA = 0;
    loadData[i].amps = 0;
    loadData[i].watts = 0;
    loadData[i].valid = false;
    loadData[i].estimated = false;
  }
}

bool readINAChannel(uint8_t physicalChannel, LoadData &d) {
  uint8_t shuntReg = 0x01 + 2 * physicalChannel;
  uint8_t busReg = 0x02 + 2 * physicalChannel;

  int16_t rawShunt = 0;
  int16_t rawBus = 0;

  if (!inaRead16(shuntReg, rawShunt)) return false;
  if (!inaRead16(busReg, rawBus)) return false;

  // INA3221:
  // Shunt: bits 15:3, 40 uV/LSB
  // Bus:   bits 15:3, 8 mV/LSB
  int16_t shuntCounts = rawShunt / 8;
  int16_t busCounts = rawBus / 8;

  float shuntV = shuntCounts * 40e-6f;
  float busV = busCounts * 0.008f;

  float signedCurrent = shuntV / SHUNT_OHMS;
  float amps = fabsf(signedCurrent);

  if (amps < 0.005f) {
    amps = 0;
    signedCurrent = 0;
  }

  bool busUsable = busV > 1.0f && busV < 26.0f;
  float voltageForPower = busUsable ? busV : NOMINAL_LOAD_V;

  d.busV = busV;
  d.signedA = signedCurrent;
  d.amps = amps;
  d.watts = amps * voltageForPower;
  d.valid = true;
  d.estimated = (!busUsable && amps > 0.005f);

  if (amps == 0) {
    d.watts = 0;
    d.estimated = false;
  }

  return true;
}

void readINA3221() {
  if (!inaOK) return;

  if (!i2cPing(INA_ADDR)) {
    inaOK = false;
    clearMeasurements();
    Serial.println(F("INA LOST - WILL RETRY"));
    return;
  }

  bool ok1 = readINAChannel(INA_PHYSICAL_CH[0], loadData[0]);
  bool ok2 = readINAChannel(INA_PHYSICAL_CH[1], loadData[1]);

  if (!ok1 || !ok2) {
    inaOK = false;
    clearMeasurements();
    Serial.println(F("INA READ FAILED - WILL RETRY"));
  }
}

// ============================================================
// Automatic power limit
// ============================================================

void updateAutomaticControl(unsigned long now) {
  static unsigned long belowLimitSince = 0;

  if (!autoMode || powerLimitW <= 0.0f) {
    if (load2Shed) {
      load2Shed = false;
      applyRelays();
    }

    belowLimitSince = 0;
    return;
  }

  float p = totalWatts();

  if (!load2Shed && p > powerLimitW + 0.2f) {
    load2Shed = true;
    applyRelays();
    belowLimitSince = 0;

    Serial.println(F("AUTO: 5W BULB SHED"));
    return;
  }

  // Restore only after staying safely under the limit for 5 s.
  if (load2Shed && p < powerLimitW * 0.80f) {
    if (belowLimitSince == 0) {
      belowLimitSince = now;
    }

    if (now - belowLimitSince >= 5000) {
      load2Shed = false;
      applyRelays();
      belowLimitSince = 0;

      Serial.println(F("AUTO: 5W BULB RESTORED"));
    }
  } else {
    belowLimitSince = 0;
  }
}

// ============================================================
// OLED
// ============================================================

void drawOLED() {
  if (!oledOK) return;

  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setCursor(0, 0);

  if (oledPage == 0) {
    oled.println(F("SMART ENERGY TOTAL"));

    oled.print(F("Power: "));
    oled.print(totalWatts(), 2);
    oled.println(F(" W"));

    oled.print(F("Energy: "));
    oled.print(totalKwh(), 5);
    oled.println(F(" kWh"));

    oled.print(F("Cost: N"));
    oled.println(totalCost(), 4);

    oled.print(F("Rate: N"));
    oled.print(nairaPerSecond(totalWatts()), 6);
    oled.println(F("/s"));

    oled.print(F("INA: "));
    oled.println(inaOK ? F("OK") : F("RETRY"));

    oled.print(F("AUTO: "));
    oled.println(autoMode ? F("ON") : F("OFF"));
  }

  else if (oledPage == 1 || oledPage == 2) {
    uint8_t i = oledPage - 1;

    if (i == 0) {
      oled.println(F("LOAD1 - 10W BULB"));
    } else {
      oled.println(F("LOAD2 - 5W BULB"));
    }

    oled.print(F("Relay: "));
    if (i == 1 && load2Shed) {
      oled.println(F("SHED"));
    } else {
      oled.println(actualOn[i] ? F("ON") : F("OFF"));
    }

    oled.print(F("V: "));
    oled.print(loadData[i].busV, 2);
    oled.println(F(" V"));

    oled.print(F("I: "));
    oled.print(loadData[i].amps, 3);
    oled.println(F(" A"));

    oled.print(F("P: "));
    oled.print(loadData[i].watts, 2);
    oled.println(F(" W"));

    oled.print(F("Cost: N"));
    oled.println((loadData[i].wh / 1000.0) * tariff, 4);

    if (!loadData[i].valid) {
      oled.println(F("SENSOR RETRY"));
    } else if (loadData[i].signedA < -0.005f) {
      oled.println(F("CURRENT REVERSED"));
    } else if (loadData[i].estimated) {
      oled.println(F("POWER USES 12V EST"));
    }
  }

  else {
    oled.println(F("CONTROL"));

    oled.print(F("Limit: "));
    if (powerLimitW > 0) {
      oled.print(powerLimitW, 1);
      oled.println(F(" W"));
    } else {
      oled.println(F("OFF"));
    }

    oled.print(F("AUTO: "));
    oled.println(autoMode ? F("ON") : F("OFF"));

    oled.print(F("Budget: N"));
    oled.println(displayBudgetN, 2);

    oled.print(F("Cost: N"));
    oled.println(totalCost(), 4);

    oled.println(F("Budget display only"));
    oled.println(F("Short page/Long AUTO"));
  }

  oled.display();

  // If OLED transaction itself timed out, don't let that freeze the project.
  if (wireTimedOut()) {
    oledOK = false;
    Serial.println(F("OLED I2C TIMEOUT"));
  }
}

// ============================================================
// Button
// ============================================================

void handleButton(unsigned long now) {
  bool state = digitalRead(BTN_PIN);

  if (state != lastButtonState && now - lastButtonChangeMs >= 60) {
    lastButtonChangeMs = now;
    lastButtonState = state;

    if (state == LOW) {
      buttonDownMs = now;
      longPressHandled = false;
    } else {
      if (!longPressHandled) {
        oledPage = (oledPage + 1) % 4;
        lastPageMs = now;
      }
    }
  }

  if (state == LOW &&
      !longPressHandled &&
      now - buttonDownMs >= 1000) {

    autoMode = !autoMode;
    longPressHandled = true;

    if (!autoMode) {
      load2Shed = false;
      applyRelays();
    }

    Serial.print(F("AUTO "));
    Serial.println(autoMode ? F("ON") : F("OFF"));

    oledPage = 3;
    lastPageMs = now;
  }
}

// ============================================================
// Serial commands
// ============================================================

void printHelp() {
  Serial.println(F(""));
  Serial.println(F("=== COMMANDS ==="));
  Serial.println(F("CH1 ON / CH1 OFF  -> 10W bulb / IN2"));
  Serial.println(F("CH2 ON / CH2 OFF  -> 5W bulb / IN4"));
  Serial.println(F("ALL ON / ALL OFF"));
  Serial.println(F("LIMIT 12"));
  Serial.println(F("LIMIT 0"));
  Serial.println(F("AUTO ON / AUTO OFF"));
  Serial.println(F("TARIFF 225"));
  Serial.println(F("BUDGET 5  (DISPLAY ONLY)"));
  Serial.println(F("STATUS"));
  Serial.println(F("RESET"));
  Serial.println(F("HELP"));
  Serial.println(F(""));
}

void printStatus() {
  Serial.println(F("----- STATUS -----"));

  Serial.print(F("INA: "));
  Serial.println(inaOK ? F("OK") : F("NOT READY"));

  Serial.print(F("OLED: "));
  Serial.println(oledOK ? F("OK") : F("NOT READY"));

  for (uint8_t i = 0; i < 2; i++) {
    Serial.print(F("CH"));
    Serial.print(i + 1);
    Serial.print(F(": "));
    Serial.print(loadData[i].busV, 2);
    Serial.print(F("V "));
    Serial.print(loadData[i].amps, 3);
    Serial.print(F("A "));
    Serial.print(loadData[i].watts, 2);
    Serial.print(F("W Relay="));
    Serial.println(actualOn[i] ? F("ON") : F("OFF"));
  }

  Serial.print(F("TOTAL: "));
  Serial.print(totalWatts(), 2);
  Serial.println(F(" W"));

  Serial.print(F("COST: N"));
  Serial.println(totalCost(), 4);

  Serial.print(F("AUTO: "));
  Serial.println(autoMode ? F("ON") : F("OFF"));

  Serial.print(F("LIMIT: "));
  Serial.println(powerLimitW, 2);

  Serial.println(F("------------------"));
}

void setLoad(uint8_t index, bool on) {
  requestedOn[index] = on;
  applyRelays();

  Serial.print(F("CH"));
  Serial.print(index + 1);
  Serial.print(F(" requested "));
  Serial.println(on ? F("ON") : F("OFF"));
}

void processCommand(char *line) {
  for (uint8_t i = 0; line[i]; i++) {
    line[i] = toupper(line[i]);
  }

  char *cmd = strtok(line, " ");
  if (!cmd) return;

  if (strcmp(cmd, "HELP") == 0) {
    printHelp();
    return;
  }

  if (strcmp(cmd, "STATUS") == 0) {
    printStatus();
    return;
  }

  if (strcmp(cmd, "CH1") == 0) {
    char *arg = strtok(NULL, " ");
    if (!arg) return;

    if (strcmp(arg, "ON") == 0) setLoad(0, true);
    else if (strcmp(arg, "OFF") == 0) setLoad(0, false);

    return;
  }

  if (strcmp(cmd, "CH2") == 0) {
    char *arg = strtok(NULL, " ");
    if (!arg) return;

    if (strcmp(arg, "ON") == 0) setLoad(1, true);
    else if (strcmp(arg, "OFF") == 0) setLoad(1, false);

    return;
  }

  if (strcmp(cmd, "ALL") == 0) {
    char *arg = strtok(NULL, " ");
    if (!arg) return;

    if (strcmp(arg, "ON") == 0) {
      requestedOn[0] = true;
      requestedOn[1] = true;
    }
    else if (strcmp(arg, "OFF") == 0) {
      requestedOn[0] = false;
      requestedOn[1] = false;
    }
    else {
      return;
    }

    applyRelays();
    Serial.println(F("ALL command applied"));
    return;
  }

  if (strcmp(cmd, "AUTO") == 0) {
    char *arg = strtok(NULL, " ");
    if (!arg) return;

    if (strcmp(arg, "ON") == 0) {
      autoMode = true;
    }
    else if (strcmp(arg, "OFF") == 0) {
      autoMode = false;
      load2Shed = false;
      applyRelays();
    }

    Serial.print(F("AUTO "));
    Serial.println(autoMode ? F("ON") : F("OFF"));
    return;
  }

  if (strcmp(cmd, "LIMIT") == 0) {
    char *arg = strtok(NULL, " ");
    if (!arg) return;

    powerLimitW = atof(arg);

    if (powerLimitW < 0) powerLimitW = 0;

    if (powerLimitW == 0) {
      load2Shed = false;
      applyRelays();
    }

    Serial.print(F("LIMIT "));
    Serial.print(powerLimitW, 2);
    Serial.println(F(" W"));
    return;
  }

  if (strcmp(cmd, "TARIFF") == 0) {
    char *arg = strtok(NULL, " ");
    if (!arg) return;

    tariff = atof(arg);

    if (tariff < 0) tariff = 0;

    Serial.print(F("TARIFF N"));
    Serial.println(tariff, 2);
    return;
  }

  if (strcmp(cmd, "BUDGET") == 0) {
    char *arg = strtok(NULL, " ");
    if (!arg) return;

    displayBudgetN = atof(arg);

    if (displayBudgetN < 0) displayBudgetN = 0;

    Serial.println(F("Budget updated: DISPLAY ONLY"));
    return;
  }

  if (strcmp(cmd, "RESET") == 0) {
    loadData[0].wh = 0;
    loadData[1].wh = 0;

    Serial.println(F("Energy/cost reset"));
    return;
  }

  Serial.println(F("Unknown command. Type HELP"));
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\r') continue;

    if (c == '\n') {
      commandBuffer[commandPos] = '\0';

      if (commandPos > 0) {
        processCommand(commandBuffer);
      }

      commandPos = 0;
    }
    else if (commandPos < sizeof(commandBuffer) - 1) {
      commandBuffer[commandPos++] = c;
    }
  }
}

// ============================================================
// OLED re-init
// ============================================================

void tryReinitOLED() {
  if (oledOK) return;

  // Do not pre-ping. Direct init is what worked for your module.
  oledOK = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);

  if (oledOK) {
    Serial.println(F("OLED RECOVERED"));
  }
}

// ============================================================
// Setup / loop
// ============================================================

void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println(F("UNO ENERGY MONITOR BOOT"));

  // Prevent active-low relay glitches at startup.
  for (uint8_t i = 0; i < 2; i++) {
    digitalWrite(RELAY_PIN[i], HIGH);
    pinMode(RELAY_PIN[i], OUTPUT);
  }

  applyRelays();

  pinMode(BTN_PIN, INPUT_PULLUP);

  // SAME STARTUP ORDER AS THE CODE THAT WORKED.
  Wire.begin();
  Wire.setClock(100000);

#if defined(WIRE_HAS_TIMEOUT)
  // Key fix: if a flaky INA/OLED holds I2C, reset TWI instead of freezing forever.
  Wire.setWireTimeout(25000, true);
#endif

  // Direct OLED init - no preliminary ping.
  oledOK = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);

  if (oledOK) {
    oled.clearDisplay();
    oled.setTextColor(SSD1306_WHITE);
    oled.setTextSize(1);
    oled.setCursor(0, 0);
    oled.println(F("Smart Energy"));
    oled.println(F("Monitor - UNO"));
    oled.println(F("Starting..."));
    oled.display();

    Serial.println(F("OLED OK"));
  }
  else {
    Serial.println(F("OLED INIT FAILED"));
  }

  // Then INA init.
  findAndInitINA();

  printHelp();

  if (oledOK) {
    delay(400);
    drawOLED();
  }
}

void loop() {
  unsigned long now = millis();

  // Serial commands always serviced first.
  handleSerial();
  handleButton(now);

  // If INA disappears, retry only every 3 seconds, not every loop.
  if (!inaOK && now - lastInaRetryMs >= INA_RETRY_MS) {
    lastInaRetryMs = now;

    findAndInitINA();

    // The OLED can recover after a bad I2C event too.
    if (!oledOK) {
      tryReinitOLED();
    }
  }

  if (now - lastSensorMs >= SENSOR_INTERVAL_MS) {
    float dtHours = (lastSensorMs == 0)
      ? 0.0f
      : (now - lastSensorMs) / 3600000.0f;

    lastSensorMs = now;

    if (inaOK) {
      readINA3221();

      for (uint8_t i = 0; i < 2; i++) {
        if (loadData[i].valid && loadData[i].watts >= 0) {
          loadData[i].wh += loadData[i].watts * dtHours;
        }
      }
    }

    updateAutomaticControl(now);
  }

  if (now - lastPageMs >= PAGE_ROTATE_MS) {
    lastPageMs = now;
    oledPage = (oledPage + 1) % 4;
  }

  if (oledOK && now - lastOledMs >= OLED_REFRESH_MS) {
    lastOledMs = now;
    drawOLED();
  }

  // Heartbeat proves the Uno is still alive even if INA fails.
  if (now - lastSerialMs >= SERIAL_HEARTBEAT_MS) {
    lastSerialMs = now;

    Serial.print(F("ALIVE | INA "));
    Serial.print(inaOK ? F("OK") : F("RETRY"));
    Serial.print(F(" | L1 "));
    Serial.print(loadData[0].watts, 2);
    Serial.print(F("W | L2 "));
    Serial.print(loadData[1].watts, 2);
    Serial.print(F("W | Total "));
    Serial.print(totalWatts(), 2);
    Serial.println(F("W"));
  }
}
