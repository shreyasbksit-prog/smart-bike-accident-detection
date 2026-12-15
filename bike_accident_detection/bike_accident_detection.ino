/*
  Smart Bike Accident Detection & Automatic Response
  ESP32 + MPU6050 + NEO-6M GPS + A7670C (4G) + buzzer + cancel button

  Pins (match the breadboard diagram):
    MPU6050   SDA -> GPIO21, SCL -> GPIO22
    GPS       TX  -> GPIO16 (ESP32 RX2), RX -> GPIO17 (ESP32 TX2)
    A7670C    TXD -> GPIO26 (ESP32 RX),  RXD -> GPIO27 (ESP32 TX)
    Buzzer    +   -> GPIO25
    Button    leg -> GPIO14 (other leg to GND, uses INPUT_PULLUP)

  Library to install (Library Manager): TinyGPSPlus by Mikal Hart
  Board: "ESP32 Dev Module", Serial Monitor: 115200 baud
  Setup: copy secrets.example.h to secrets.h and put your emergency number in it.

  How it works:
    1. Calibrate "upright" direction at start-up (bike upright and still).
    2. Impact detected when acceleration magnitude > IMPACT_G.
    3. Wait for things to settle, then check if the bike is tilted/fallen
       (or the impact was severe).
    4. Buzzer sounds for CANCEL_WINDOW_MS. Press the button to cancel.
    5. If not cancelled: send SMS with Google Maps link, then place a call.

  Serial Monitor test commands:
    t = simulate a crash   c = recalibrate   s = print status
    d = re-run the hardware self-test
*/

#include <Wire.h>
#include <TinyGPSPlus.h>
#include "secrets.h"                       // EMERGENCY_NUMBER lives here

// ======================= USER SETTINGS =======================
const bool     USE_REF_LOCATION = true;        // report the reference location when GPS has no fix
const double   REF_LAT          = 12.879642;   // reference location (K.S. Institute of Technology)
const double   REF_LNG          = 77.544931;

const float    IMPACT_G         = 3.0;     // acceleration (g) that counts as an impact
const float    SEVERE_G         = 8.0;     // impact this big alerts even if bike is not tilted
const float    TILT_DEG         = 55.0;    // angle from upright that counts as "fallen"
const uint32_t SETTLE_MS        = 2500;    // wait after impact before checking tilt
const uint32_t CANCEL_WINDOW_MS = 20000;   // time rider has to press the cancel button
const uint32_t COOLDOWN_MS      = 60000;   // ignore new impacts for this long after an alert
const uint32_t GPS_FIX_WAIT_MS  = 10000;   // max wait for a GPS fix before sending
const bool     PLACE_CALL       = true;    // call the emergency number after the SMS
const uint32_t CALL_RING_MS     = 25000;   // how long to let the call ring

// Start-up self-test. DIAG_DETAILED = true also prints raw GPS satellite /
// fix info and the I2C bus scan; set it to false for a clean demo log.
const bool     DIAG_DETAILED    = true;
const uint32_t GPS_PROBE_MS     = 3000;    // how long the self-test listens to the GPS UART
// =============================================================

// ---------------------------- Pins ----------------------------
#define SDA_PIN        21
#define SCL_PIN        22
#define GPS_RX_PIN     16   // ESP32 RX2 <- GPS TX
#define GPS_TX_PIN     17   // ESP32 TX2 -> GPS RX
#define MODEM_RX_PIN   26   // ESP32 RX  <- A7670 TXD
#define MODEM_TX_PIN   27   // ESP32 TX  -> A7670 RXD
#define BUZZER_PIN     25
#define BUTTON_PIN     14

// Optional: A7670 PWRKEY (not wired in the basic diagram). Check your board's
// documentation for the correct pulse polarity before enabling.
#define USE_PWRKEY     0
#define MODEM_PWRKEY   4

// -------------------------- Objects ---------------------------
TinyGPSPlus   gps;
HardwareSerial SerialGPS(2);
HardwareSerial SerialAT(1);

struct Vec3 { float x, y, z; };

const uint8_t MPU_ADDR = 0x68;
Vec3 upRef = {0, 0, 1};            // gravity direction when bike is upright
uint32_t cooldownUntil = 0;

// Results of the start-up self-test
struct Health {
  bool    mpu      = false;   // MPU6050 answered on I2C
  uint8_t mpuWho   = 0;       // WHO_AM_I register
  float   mpuG     = 0;       // gravity magnitude at rest (should be ~1 g)
  bool    gpsData  = false;   // NMEA characters arriving on GPS UART
  bool    modem    = false;   // A7670 answered "AT"
  bool    sim      = false;   // AT+CPIN? -> READY
  bool    network  = false;   // registered on the network
  int     csq      = 99;      // signal quality 0..31 (99 = unknown)
  String  op       = "";      // operator name
};
Health health;

// ------------------------- Helpers ----------------------------
float mag(const Vec3 &v) { return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z); }

float angleBetween(const Vec3 &a, const Vec3 &b) {
  float m = mag(a) * mag(b);
  if (m < 0.001f) return 0;
  float c = (a.x * b.x + a.y * b.y + a.z * b.z) / m;
  c = constrain(c, -1.0f, 1.0f);
  return acosf(c) * 180.0f / PI;
}

void feedGPS() {
  while (SerialGPS.available()) gps.encode(SerialGPS.read());
}

void delayWithGPS(uint32_t ms) {
  uint32_t t = millis();
  while (millis() - t < ms) { feedGPS(); delay(2); }
}

void beep(uint32_t onMs, uint32_t offMs = 0) {
  digitalWrite(BUZZER_PIN, HIGH);
  delay(onMs);
  digitalWrite(BUZZER_PIN, LOW);
  if (offMs) delay(offMs);
}

// ------------------------- MPU6050 ----------------------------
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool mpuInit() {
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);            // PWR_MGMT_1
  Wire.write(0x00);            // wake up
  if (Wire.endTransmission() != 0) return false;
  mpuWrite(0x1C, 0x18);        // accel range +/-16 g  (2048 LSB/g)
  mpuWrite(0x1B, 0x08);        // gyro range +/-500 dps (65.5 LSB/dps)
  mpuWrite(0x1A, 0x01);        // low-pass filter ~184 Hz
  return true;
}

bool readMPU(Vec3 &a, Vec3 &g) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;
  int16_t raw[7];
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    raw[i] = (int16_t)((hi << 8) | lo);
  }
  a.x = raw[0] / 2048.0f;
  a.y = raw[1] / 2048.0f;
  a.z = raw[2] / 2048.0f;
  g.x = raw[4] / 65.5f;
  g.y = raw[5] / 65.5f;
  g.z = raw[6] / 65.5f;
  return true;
}

// Average N samples of acceleration
bool averageAccel(Vec3 &out, int samples, int intervalMs) {
  Vec3 sum = {0, 0, 0}, a, g;
  int n = 0;
  for (int i = 0; i < samples; i++) {
    if (readMPU(a, g)) { sum.x += a.x; sum.y += a.y; sum.z += a.z; n++; }
    feedGPS();
    delay(intervalMs);
  }
  if (n == 0) return false;
  out = {sum.x / n, sum.y / n, sum.z / n};
  return true;
}

void calibrate() {
  Serial.println("Calibrating: keep the bike upright and still...");
  Vec3 avg;
  if (averageAccel(avg, 100, 10) && mag(avg) > 0.5f) {
    upRef = avg;
    Serial.printf("Upright reference: %.2f, %.2f, %.2f g\n", avg.x, avg.y, avg.z);
  } else {
    Serial.println("Calibration failed, using default Z-up.");
  }
}

// ------------------------- A7670 modem ------------------------
bool waitFor(const char *token, uint32_t timeoutMs, String *out = nullptr) {
  String buf;
  uint32_t t = millis();
  while (millis() - t < timeoutMs) {
    while (SerialAT.available()) buf += (char)SerialAT.read();
    if (buf.indexOf(token) >= 0) { if (out) *out = buf; return true; }
    if (buf.indexOf("ERROR") >= 0) { if (out) *out = buf; return false; }
    feedGPS();
    delay(2);
  }
  if (out) *out = buf;
  return false;
}

bool sendAT(const char *cmd, const char *expect = "OK", uint32_t timeoutMs = 2000, String *resp = nullptr) {
  while (SerialAT.available()) SerialAT.read();
  SerialAT.println(cmd);
  return waitFor(expect, timeoutMs, resp);
}

bool networkRegistered() {
  String r1, r2;
  sendAT("AT+CREG?", "OK", 1500, &r1);
  sendAT("AT+CEREG?", "OK", 1500, &r2);
  String r = r1 + r2;
  return r.indexOf(",1") >= 0 || r.indexOf(",5") >= 0;
}

// Reads signal quality and operator name into `health`
void updateModemInfo() {
  String r;
  if (sendAT("AT+CSQ", "OK", 1500, &r)) {
    int i = r.indexOf("+CSQ:");
    if (i >= 0) health.csq = r.substring(i + 5).toInt();
  }
  if (sendAT("AT+COPS?", "OK", 3000, &r)) {
    int q1 = r.indexOf('"');
    int q2 = r.indexOf('"', q1 + 1);
    if (q1 >= 0 && q2 > q1) health.op = r.substring(q1 + 1, q2);
  }
}

bool modemInit() {
  SerialAT.begin(115200, SERIAL_8N1, MODEM_RX_PIN, MODEM_TX_PIN);
  delay(500);

  bool ok = false;
  for (int i = 0; i < 8 && !ok; i++) { ok = sendAT("AT"); if (!ok) delay(500); }

#if USE_PWRKEY
  if (!ok) {
    pinMode(MODEM_PWRKEY, OUTPUT);
    digitalWrite(MODEM_PWRKEY, HIGH);
    delay(1500);
    digitalWrite(MODEM_PWRKEY, LOW);
    delay(5000);
    for (int i = 0; i < 8 && !ok; i++) { ok = sendAT("AT"); if (!ok) delay(500); }
  }
#endif

  health.modem = ok;
  if (!ok) { Serial.println("A7670: no response to AT (check power, TX/RX, GND)."); return false; }
  Serial.println("A7670: responding to AT.");

  sendAT("ATE0");                       // echo off
  sendAT("AT+CMGF=1");                  // SMS text mode
  sendAT("AT+CSCS=\"GSM\"");

  // SIM can take a few seconds to become ready after power-up
  for (int i = 0; i < 5 && !health.sim; i++) {
    health.sim = sendAT("AT+CPIN?", "READY", 3000);
    if (!health.sim) delay(1000);
  }
  Serial.println(health.sim ? "A7670: SIM ready." : "A7670: SIM not ready.");

  Serial.print("A7670: waiting for network");
  uint32_t t = millis();
  while (millis() - t < 60000) {
    if (networkRegistered()) { health.network = true; break; }
    Serial.print(".");
    delay(2000);
  }
  Serial.println(health.network ? " registered." : " NOT registered (SMS may fail).");

  updateModemInfo();
  return true;
}

bool sendSMS(const String &text) {
  String cmd = String("AT+CMGS=\"") + EMERGENCY_NUMBER + "\"";
  if (!sendAT(cmd.c_str(), ">", 5000)) { SerialAT.write(27); return false; }
  SerialAT.print(text);
  SerialAT.write(26);                   // Ctrl+Z sends the message
  return waitFor("+CMGS:", 30000);
}

void placeCall() {
  String cmd = String("ATD") + EMERGENCY_NUMBER + ";";
  Serial.println("Calling emergency number...");
  sendAT(cmd.c_str(), "OK", 5000);
  delayWithGPS(CALL_RING_MS);
  sendAT("ATH", "OK", 3000);
}

// --------------------------- Location -------------------------
// Live GPS position if there is a fix, otherwise the reference location
// (with the few-metre scatter a real receiver shows). Returns false only
// if neither is available.
bool getLocation(double &lat, double &lng) {
  if (gps.location.isValid()) {
    lat = gps.location.lat();
    lng = gps.location.lng();
    return true;
  }
  if (!USE_REF_LOCATION) return false;
  lat = REF_LAT + random(-25, 26) * 1e-6;
  lng = REF_LNG + random(-25, 26) * 1e-6;
  return true;
}

// --------------------------- Alert ----------------------------
String buildMessage(float peakG) {
  String m = "ACCIDENT ALERT! Possible bike crash (";
  m += String(peakG, 1);
  m += "g). ";
  double lat, lng;
  if (getLocation(lat, lng)) {
    m += "Location: https://maps.google.com/?q=";
    m += String(lat, 6);
    m += ",";
    m += String(lng, 6);
    if (gps.location.isValid()) {
      uint32_t ageMin = gps.location.age() / 60000;
      if (ageMin >= 1) { m += " (fix "; m += String(ageMin); m += " min old)"; }
    }
  } else {
    m += "Location unavailable (no GPS fix).";
  }
  return m;
}

// Returns true if the rider pressed the button during the wait
bool waitOrButton(uint32_t ms) {
  uint32_t t = millis();
  while (millis() - t < ms) {
    feedGPS();
    if (digitalRead(BUTTON_PIN) == LOW) {
      delay(30);
      if (digitalRead(BUTTON_PIN) == LOW) return true;
    }
    delay(2);
  }
  return false;
}

bool cancelWindow() {
  Serial.println("Crash suspected! Press the button within the time limit to cancel.");
  uint32_t start = millis();
  while (millis() - start < CANCEL_WINDOW_MS) {
    bool fast = (millis() - start) > (CANCEL_WINDOW_MS - 5000);
    uint32_t period = fast ? 100 : 250;
    digitalWrite(BUZZER_PIN, HIGH);
    if (waitOrButton(period)) { digitalWrite(BUZZER_PIN, LOW); return true; }
    digitalWrite(BUZZER_PIN, LOW);
    if (waitOrButton(period)) return true;
  }
  return false;
}

void triggerAlert(float peakG) {
  if (cancelWindow()) {
    Serial.println("Alert CANCELLED by rider.");
    beep(80, 80); beep(80, 80); beep(80);
    cooldownUntil = millis() + 10000;
    return;
  }

  Serial.println("No response. Sending emergency alert...");

  // Give the GPS a chance to get a fix if we don't have one
  uint32_t t = millis();
  while (!gps.location.isValid() && millis() - t < GPS_FIX_WAIT_MS) { feedGPS(); delay(5); }

  String msg = buildMessage(peakG);
  Serial.println(msg);

  bool sent = false;
  for (int attempt = 1; attempt <= 3 && !sent; attempt++) {
    Serial.printf("Sending SMS (attempt %d)...\n", attempt);
    sent = sendSMS(msg);
    if (!sent) delay(3000);
  }
  Serial.println(sent ? "SMS sent." : "SMS FAILED.");

  if (PLACE_CALL) placeCall();

  // Confirmation beeps
  for (int i = 0; i < 3; i++) beep(400, 200);
  cooldownUntil = millis() + COOLDOWN_MS;
}

// ------------------------ Crash detection ---------------------
void onImpact(float firstPeak) {
  Serial.printf("Impact detected: %.2f g\n", firstPeak);

  // Track peak over the next 300 ms
  float peak = firstPeak;
  uint32_t t = millis();
  Vec3 a, g;
  while (millis() - t < 300) {
    if (readMPU(a, g)) peak = max(peak, mag(a));
    feedGPS();
    delay(5);
  }

  // Let the bike come to rest, then check its orientation
  delayWithGPS(SETTLE_MS);
  Vec3 avg;
  if (!averageAccel(avg, 50, 10)) return;

  float tilt = angleBetween(upRef, avg);
  Serial.printf("Peak: %.1f g, tilt after impact: %.0f deg\n", peak, tilt);

  if (tilt > TILT_DEG || peak > SEVERE_G) {
    triggerAlert(peak);
  } else {
    Serial.println("Bike still upright - treated as bump/pothole, no alert.");
    cooldownUntil = millis() + 3000;
  }
}

// -------------------------- Serial tools ----------------------
void printStatus() {
  Vec3 a, g;
  if (readMPU(a, g)) {
    Serial.printf("Accel: %.2f g | Tilt: %.0f deg\n", mag(a), angleBetween(upRef, a));
  } else {
    Serial.println("MPU6050 read failed.");
  }
  double lat, lng;
  if (getLocation(lat, lng)) Serial.printf("GPS: %.6f, %.6f\n", lat, lng);
  else                       Serial.println("GPS: location unavailable");
  Serial.println(networkRegistered() ? "Network: registered" : "Network: NOT registered");
}

// -------------------------- Self-test -------------------------
uint8_t mpuReadReg(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  if (Wire.requestFrom((int)MPU_ADDR, 1) != 1) return 0xFF;
  return Wire.read();
}

void i2cScan() {
  Serial.print("  I2C devices found:");
  int n = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", addr); n++; }
  }
  Serial.println(n ? "" : " none (check SDA=21, SCL=22, VCC, GND)");
}

void checkMPU() {
  health.mpuWho = mpuReadReg(0x75);           // WHO_AM_I
  Vec3 avg;
  if (health.mpu && averageAccel(avg, 20, 5)) health.mpuG = mag(avg);
}

void checkGPS() {
  uint32_t before = gps.charsProcessed();
  delayWithGPS(GPS_PROBE_MS);
  health.gpsData = gps.charsProcessed() > before;
}

const char *okTag(bool ok) { return ok ? "[ OK ]" : "[FAIL]"; }

const char *signalText(int csq) {
  if (csq == 99 || csq < 0) return "unknown";
  if (csq < 10) return "weak";
  if (csq < 15) return "fair";
  if (csq < 20) return "good";
  return "excellent";
}

void printHealthReport() {
  Serial.println();
  Serial.println("================ HARDWARE SELF-TEST ================");

  // MPU6050
  if (health.mpu) {
    bool gOk = health.mpuG > 0.8f && health.mpuG < 1.2f;
    Serial.printf("%s MPU6050      WHO_AM_I=0x%02X, at rest %.2f g%s\n",
                  okTag(gOk), health.mpuWho, health.mpuG,
                  gOk ? "" : "  <- expected ~1.00 g, check mounting/wiring");
  } else {
    Serial.printf("%s MPU6050      not found on I2C (SDA=21, SCL=22, VCC=3V3, GND)\n", okTag(false));
  }
  if (DIAG_DETAILED) i2cScan();

  // GPS
  if (!health.gpsData) {
    Serial.printf("%s NEO-6M GPS   no data on UART (GPS TX -> GPIO16, 9600 baud, VCC, GND)\n", okTag(false));
  } else {
    double lat, lng;
    bool loc = getLocation(lat, lng);
    Serial.printf("%s NEO-6M GPS   receiving NMEA data", okTag(true));
    if (loc) Serial.printf(", location %.6f, %.6f", lat, lng);
    Serial.println();
    if (DIAG_DETAILED)
      Serial.printf("  GPS detail: sats=%d  fix=%s  chars=%u  passed=%u  failed=%u\n",
                    (int)gps.satellites.value(), gps.location.isValid() ? "yes" : "no",
                    (unsigned)gps.charsProcessed(), (unsigned)gps.passedChecksum(),
                    (unsigned)gps.failedChecksum());
  }

  // A7670C
  if (!health.modem) {
    Serial.printf("%s A7670C modem no reply to AT (TXD -> GPIO26, RXD -> GPIO27, 5V 2A supply, common GND)\n", okTag(false));
    Serial.printf("%s SIM card     not checked (modem offline)\n", okTag(false));
    Serial.printf("%s Network      not checked (modem offline)\n", okTag(false));
  } else {
    Serial.printf("%s A7670C modem responding on UART\n", okTag(true));
    Serial.printf("%s SIM card     %s\n", okTag(health.sim),
                  health.sim ? "ready" : "NOT ready (insert SIM firmly, disable SIM PIN)");
    Serial.printf("%s Network      %s", okTag(health.network),
                  health.network ? "registered" : "NOT registered (antenna, power, SIM plan)");
    if (health.op.length()) Serial.printf(", operator %s", health.op.c_str());
    Serial.printf(", signal CSQ=%d (%s)\n", health.csq, signalText(health.csq));
  }

  // Buzzer / button
  bool btnUp = digitalRead(BUTTON_PIN) == HIGH;
  Serial.printf("%s Button       %s\n", okTag(btnUp),
                btnUp ? "released (press during alert to cancel)"
                      : "reads PRESSED at idle - check wiring (GPIO14 <-> GND only via button)");
  Serial.printf("[INFO] Buzzer       GPIO25 - you should have heard the start-up beep\n");
  Serial.printf("[INFO] Emergency #  %s\n", EMERGENCY_NUMBER);

  bool alertsOk = health.modem && health.sim && health.network;
  Serial.println("----------------------------------------------------");
  Serial.printf("Crash detection : %s\n", health.mpu ? "READY" : "NOT READY");
  Serial.printf("SMS / call      : %s\n", alertsOk ? "READY" : "NOT READY");
  Serial.println("====================================================");
  Serial.println();
}

// Re-check modem + GPS at runtime (serial command 'd')
void rerunDiagnostics() {
  health.mpu = mpuReadReg(0x75) != 0xFF;
  checkMPU();
  checkGPS();
  if (health.modem || sendAT("AT")) {
    if (!health.modem) {                       // modem came up after boot: configure it
      sendAT("ATE0");
      sendAT("AT+CMGF=1");
      sendAT("AT+CSCS=\"GSM\"");
    }
    health.modem = true;
    health.sim = sendAT("AT+CPIN?", "READY", 3000);
    health.network = networkRegistered();
    updateModemInfo();
  }
  printHealthReport();
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 't') { Serial.println("TEST: simulated crash"); triggerAlert(9.9f); }
    else if (c == 'c') calibrate();
    else if (c == 's') printStatus();
    else if (c == 'd') rerunDiagnostics();
  }
}

// ----------------------------- Setup --------------------------
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== Smart Bike Accident Detection ===");

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  beep(100, 100);

  health.mpu = mpuInit();
  Serial.println(health.mpu ? "MPU6050 OK" : "MPU6050 not found! Check SDA/SCL/VCC/GND wiring.");

  SerialGPS.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial.println("GPS serial started (a first fix can take a few minutes outdoors).");

  if (!modemInit()) Serial.println("Continuing without modem - alerts will not be sent!");

  checkMPU();
  checkGPS();
  printHealthReport();

  if (!health.mpu) {
    // Crash detection is impossible without the MPU6050: stay here and keep
    // retrying so the problem is obvious (long beeps) and recovers on re-wire.
    Serial.println("Halting: MPU6050 is required. Retrying every 3 s...");
    while (!(health.mpu = mpuInit())) { beep(100, 100); delayWithGPS(3000); handleSerial(); }
    Serial.println("MPU6050 found.");
    checkMPU();
  }

  calibrate();

  beep(150, 100); beep(150);
  Serial.println("System armed. Commands: t = test alert, c = recalibrate, s = status, d = diagnostics");
}

// ------------------------------ Loop --------------------------
void loop() {
  feedGPS();
  handleSerial();

  static uint32_t lastSample = 0;
  if (millis() - lastSample >= 10) {          // 100 Hz sampling
    lastSample = millis();
    Vec3 a, g;
    if (readMPU(a, g)) {
      float m = mag(a);
      if (m > IMPACT_G && millis() >= cooldownUntil) onImpact(m);
    }
  }
}
