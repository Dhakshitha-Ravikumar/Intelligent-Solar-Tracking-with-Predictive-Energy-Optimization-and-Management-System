/*
  ESP32 Solar Tracker with INA219 (no WiFi)
  -----------------------------------------
  2 LDR modules decide which side is brighter, and 2 servos (one per panel)
  turn the panels toward the light. The INA219 measures the panels' voltage,
  current and power. Everything is printed to the Serial Monitor (115200 baud).

  WIRING
  LDR left  : VCC 3.3V, GND, AO -> GPIO34 (DO unused)
  LDR right : VCC 3.3V, GND, AO -> GPIO35 (DO unused)
  Servo 1   : orange -> GPIO18, red -> 5V adapter (+), brown -> GND
  Servo 2   : orange -> GPIO19, red -> 5V adapter (+), brown -> GND
  INA219    : VCC 3.3V, GND, SDA -> GPIO21, SCL -> GPIO22
              VIN+ <- Panel(+),  VIN- -> 10k -> Panel(-)/GND
  All grounds connected. ESP32 VIN not connected.

  Libraries: "ESP32Servo" (Kevin Harrington), "Adafruit INA219" (Adafruit)
*/

#include <Wire.h>
#include <ESP32Servo.h>
#include <Adafruit_INA219.h>

// ---------- Pins ----------
const int PIN_LDR_LEFT  = 34;
const int PIN_LDR_RIGHT = 35;
const int PIN_SERVO1    = 18;
const int PIN_SERVO2    = 19;
const int PIN_SDA       = 21;
const int PIN_SCL       = 22;

// ---------- Settings ----------
const int  TOLERANCE      = 100;   // ignore small left/right differences (stops jitter)
const int  SERVO_MIN      = 10;    // east limit (degrees)
const int  SERVO_MAX      = 170;   // west limit (degrees)
const int  DARK_LEVEL     = 250;   // both LDRs below this = night
const bool REVERSE_DIR    = false; // true if the panels turn AWAY from the light
const bool MIRROR_SERVO2  = false; // true if servo 2 turns the opposite way to servo 1
const int  SERVO1_OFFSET  = 0;     // fine-tune servo 1 so both panels are parallel (e.g. -5 or 7)
const int  SERVO2_OFFSET  = 0;     // fine-tune servo 2 so both panels are parallel

// ---------- Speed ----------
const int  STEP_DELAY_MS  = 15;    // time between moves (lower = faster). Was 40.
const int  MAX_STEP       = 5;     // biggest move per step in degrees (used when the light is far off to one side)
const int  BIG_DIFF       = 1500;  // LDR difference at which the full MAX_STEP is used
const unsigned long PRINT_EVERY_MS = 1000;  // how often to print readings

Servo servo1, servo2;
Adafruit_INA219 ina219;            // default I2C address 0x40
bool inaOk = false;

int servoPos = 90;                 // start in the middle
unsigned long lastPrint = 0;
unsigned long lineCount = 0;

// LDR modules give LOWER values in bright light, so flip it: higher = brighter
int readLdr(int pin) {
  long sum = 0;
  for (int i = 0; i < 8; i++) sum += analogRead(pin);
  return 4095 - (sum / 8);
}

void moveServos(int pos) {
  int a1 = pos + SERVO1_OFFSET;
  int a2 = (MIRROR_SERVO2 ? 180 - pos : pos) + SERVO2_OFFSET;
  servo1.write(constrain(a1, 0, 180));
  servo2.write(constrain(a2, 0, 180));
}

// Lists every I2C device found, to help if the INA219 is not detected
void scanI2C() {
  Serial.print("I2C scan: ");
  int found = 0;
  for (byte addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("0x%02X ", addr);
      found++;
    }
  }
  Serial.println(found ? "" : "nothing found - check SDA/SCL/VCC/GND");
}

void printHeader() {
  Serial.println();
  Serial.println(" LDR Left | LDR Right | Angle | Voltage (V) | Current (mA) | Power (mW) | Status");
  Serial.println("----------+-----------+-------+-------------+--------------+------------+---------");
}

void setup() {
  Serial.begin(115200);
  delay(1500);                     // give the Serial Monitor time to connect
  Serial.println();
  Serial.println("=== ESP32 Solar Tracker starting ===");

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  // ---- INA219 ----
  Wire.begin(PIN_SDA, PIN_SCL);
  scanI2C();
  inaOk = ina219.begin();
  if (inaOk) {
    ina219.setCalibration_16V_400mA();   // best resolution for small panels (0.1 mA)
    Serial.println("INA219: found at 0x40");
  } else {
    Serial.println("INA219: NOT found - tracking still works, power readings will show '--'");
  }

  // ---- Servos ----
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  servo1.setPeriodHertz(50);
  servo2.setPeriodHertz(50);
  servo1.attach(PIN_SERVO1, 500, 2400);
  servo2.attach(PIN_SERVO2, 500, 2400);
  servo1.write(constrain(servoPos + SERVO1_OFFSET, 0, 180));
  delay(300);                      // start servos one at a time
  moveServos(servoPos);
  delay(500);
  Serial.println("Servos: centred at 90 degrees");

  printHeader();
}

void loop() {
  // ---- Tracking ----
  int left  = readLdr(PIN_LDR_LEFT);
  int right = readLdr(PIN_LDR_RIGHT);
  bool night = (left < DARK_LEVEL && right < DARK_LEVEL);
  const char* status;

  if (night) {
    status = "NIGHT";
    servoPos = max(SERVO_MIN, servoPos - 2);  // return east for sunrise
  } else {
    int diff = left - right;
    if (abs(diff) <= TOLERANCE) {
      status = "FACING";                      // pointing at the light, hold still
    } else {
      // Bigger difference = bigger step: fast when far off, gentle when close
      int stepSize = map(constrain(abs(diff), TOLERANCE, BIG_DIFF), TOLERANCE, BIG_DIFF, 1, MAX_STEP);
      int step = (diff > 0) ? -stepSize : stepSize;   // brighter on left -> turn left
      if (REVERSE_DIR) step = -step;
      int newPos = constrain(servoPos + step, SERVO_MIN, SERVO_MAX);
      status = (newPos == servoPos) ? "AT LIMIT" : (diff > 0 ? "TURN LEFT" : "TURN RIGHT");
      servoPos = newPos;
    }
  }
  moveServos(servoPos);

  // ---- Print readings ----
  if (millis() - lastPrint >= PRINT_EVERY_MS) {
    lastPrint = millis();

    if (lineCount > 0 && lineCount % 20 == 0) printHeader();   // repeat header every 20 lines
    lineCount++;

    Serial.printf(" %8d | %9d | %5d |", left, right, servoPos);

    if (inaOk) {
      float busV    = ina219.getBusVoltage_V();
      float shuntmV = ina219.getShuntVoltage_mV();
      float mA      = ina219.getCurrent_mA();
      float volts   = busV + shuntmV / 1000.0;   // true panel voltage
      if (fabs(mA) < 0.1) mA = 0;                // ignore noise below 0.1 mA
      float mW      = volts * mA;
      Serial.printf(" %11.2f | %12.2f | %10.2f |", volts, mA, mW);
    } else {
      Serial.print("          -- |           -- |         -- |");
    }

    Serial.printf(" %s\n", status);
  }

  delay(STEP_DELAY_MS)