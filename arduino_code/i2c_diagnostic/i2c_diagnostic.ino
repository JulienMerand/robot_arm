// I2C diagnostic for the TCA9548A multiplexer + 5x AS5600 encoders.
// Standalone: no other file needed. Open the Serial Monitor at 115200 baud.
//
// 1. Checks the SDA/SCL lines are idle HIGH (pull-ups present, no short).
// 2. Scans the main bus with every mux channel closed.
// 3. Looks for the mux at 0x70..0x77.
// 4. Opens each mux channel 0..7 and scans it.
// 5. For each joint, reads the AS5600 status (magnet), AGC and raw angle.
// 6. Then prints the raw angles continuously. Send 'r' to run the full diagnosis again.

#include <Wire.h>

#define TCA9548A_ADDRESS 0x70
#define AS5600_ADDRESS   0x36

// AS5600 registers
#define AS5600_STATUS    0x0B
#define AS5600_RAW_ANGLE 0x0C
#define AS5600_AGC       0x1A
#define AS5600_MAGNITUDE 0x1B

const uint8_t NUM_JOINTS = 5;
const uint8_t jointChannels[NUM_JOINTS] = {1, 2, 6, 3, 4};  // Same mapping as encoder.ino

uint8_t muxAddress = 0;  // 0 = not found

// Stepper driver pins, same as robot.h. All 7 drivers are released at boot
// so the joints can be turned by hand.
const uint8_t NUM_MOTORS = 7;
const uint8_t enaPins[NUM_MOTORS] = {38, 49, 44, 34, 30, 27, 22};
const uint8_t dirPins[NUM_MOTORS] = {39, 50, 45, 35, 31, 28, 23};
const uint8_t pulPins[NUM_MOTORS] = {40, 51, 46, 36, 32, 29, 24};
// setMotorsEnable(false) in robot.ino calls AccelStepper::enableOutputs(),
// which drives ENA HIGH, and that is what releases your drivers.
// If the motors stay locked, change this to LOW.
#define MOTOR_RELEASE_LEVEL HIGH

void releaseMotors() {
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    pinMode(pulPins[i], OUTPUT);
    digitalWrite(pulPins[i], LOW);  // No floating step input
    pinMode(dirPins[i], OUTPUT);
    digitalWrite(dirPins[i], LOW);
    pinMode(enaPins[i], OUTPUT);
    digitalWrite(enaPins[i], MOTOR_RELEASE_LEVEL);
  }
}

// ------------------------------------------------------------------
// Helpers
// ------------------------------------------------------------------

const char* i2cErrorText(uint8_t err) {
  switch (err) {
    case 0: return "OK";
    case 1: return "data too long";
    case 2: return "NACK on address (device absent)";
    case 3: return "NACK on data";
    case 5: return "timeout (bus stuck?)";
    default: return "other error";
  }
}

void printHex(uint8_t v) {
  Serial.print("0x");
  if (v < 0x10) Serial.print('0');
  Serial.print(v, HEX);
}

// Returns the endTransmission() code: 0 means the device answered.
uint8_t probe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission();
}

// Reads n bytes starting at reg. Returns 0 on success, an I2C error code,
// or 6 if the device sent fewer bytes than asked.
uint8_t readRegs(uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  uint8_t err = Wire.endTransmission();
  if (err) return err;
  if (Wire.requestFrom(addr, n) != n) return 6;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return 0;
}

// Opens one mux channel (0..7), or closes them all with 0xFF.
uint8_t selectMuxChannel(uint8_t channel) {
  if (!muxAddress) return 2;
  Wire.beginTransmission(muxAddress);
  Wire.write(channel > 7 ? 0 : (1 << channel));
  return Wire.endTransmission();
}

// Prints every address that answers on the bus as it is now.
uint8_t scanBus(const char* indent) {
  uint8_t found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    if (probe(addr) == 0) {
      Serial.print(indent);
      printHex(addr);
      if (addr == AS5600_ADDRESS) Serial.print("  (AS5600)");
      else if (addr >= 0x70 && addr <= 0x77) Serial.print("  (TCA9548A range)");
      Serial.println();
      found++;
    }
  }
  if (!found) {
    Serial.print(indent);
    Serial.println("nothing");
  }
  return found;
}

// ------------------------------------------------------------------
// Diagnosis
// ------------------------------------------------------------------

// Must run before Wire.begin(), while SDA/SCL are still plain GPIO.
int idleSda = -1, idleScl = -1;

void sampleLines() {
  pinMode(SDA, INPUT);  // No internal pull-up: we want to see the external ones
  pinMode(SCL, INPUT);
  delay(5);
  idleSda = digitalRead(SDA);
  idleScl = digitalRead(SCL);
}

void checkLines() {
  Serial.println(F("[1] SDA/SCL idle levels at boot (should both be HIGH)"));
  Serial.print(F("    SDA (pin ")); Serial.print(SDA); Serial.print(F("): "));
  Serial.println(idleSda ? "HIGH" : "LOW  <-- no pull-up, shorted to GND, or a device holding it");
  Serial.print(F("    SCL (pin ")); Serial.print(SCL); Serial.print(F("): "));
  Serial.println(idleScl ? "HIGH" : "LOW  <-- no pull-up, shorted to GND, or a device holding it");
}

void findMux() {
  Serial.println(F("[2] Looking for the TCA9548A at 0x70..0x77"));
  muxAddress = 0;
  for (uint8_t addr = 0x70; addr <= 0x77; addr++) {
    uint8_t err = probe(addr);
    if (err == 0 && !muxAddress) muxAddress = addr;
  }
  if (!muxAddress) {
    Serial.println(F("    NOT FOUND. Check mux power, GND, SDA/SCL wiring and its RESET pin (must be HIGH)."));
    return;
  }
  Serial.print(F("    Found at "));
  printHex(muxAddress);
  if (muxAddress != TCA9548A_ADDRESS) {
    Serial.print(F("  <-- encoder.ino expects "));
    printHex(TCA9548A_ADDRESS);
    Serial.print(F(": tie A0/A1/A2 to GND or change TCA9548A_ADDRESS"));
  }
  Serial.println();
}

void scanMainBus() {
  Serial.println(F("[3] Main bus with every mux channel closed"));
  selectMuxChannel(0xFF);
  scanBus("    ");
  if (probe(AS5600_ADDRESS) == 0) {
    Serial.println(F("    NOTE: an AS5600 answers with the mux closed, so it is wired"));
    Serial.println(F("          straight to the Arduino bus instead of behind a mux channel."));
  }
}

void scanChannels() {
  Serial.println(F("[4] Scanning each mux channel"));
  if (!muxAddress) {
    Serial.println(F("    skipped (no mux)"));
    return;
  }
  for (uint8_t ch = 0; ch < 8; ch++) {
    uint8_t err = selectMuxChannel(ch);
    Serial.print(F("    channel "));
    Serial.print(ch);
    if (err) {
      Serial.print(F(": could not select, "));
      Serial.println(i2cErrorText(err));
      continue;
    }
    Serial.print(F(": "));
    bool any = false;
    for (uint8_t addr = 1; addr < 127; addr++) {
      if (addr == muxAddress) continue;
      if (probe(addr) == 0) {
        printHex(addr);
        Serial.print(' ');
        any = true;
      }
    }
    Serial.println(any ? "" : "nothing");
  }
  selectMuxChannel(0xFF);
}

void checkJoints() {
  Serial.println(F("[5] Encoder of each joint"));
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    Serial.print(F("    Joint"));
    Serial.print(j + 1);
    Serial.print(F(" (channel "));
    Serial.print(jointChannels[j]);
    Serial.print(F("): "));

    uint8_t err = selectMuxChannel(jointChannels[j]);
    if (err) {
      Serial.print(F("mux select failed, "));
      Serial.println(i2cErrorText(err));
      continue;
    }
    delay(2);

    err = probe(AS5600_ADDRESS);
    if (err) {
      Serial.print(F("AS5600 not answering, "));
      Serial.println(i2cErrorText(err));
      continue;
    }

    uint8_t status, agc, buf[2];
    if ((err = readRegs(AS5600_ADDRESS, AS5600_STATUS, &status, 1)) ||
        (err = readRegs(AS5600_ADDRESS, AS5600_AGC, &agc, 1))) {
      Serial.print(F("register read failed, code "));
      Serial.println(err);
      continue;
    }
    readRegs(AS5600_ADDRESS, AS5600_MAGNITUDE, buf, 2);
    uint16_t magnitude = ((buf[0] & 0x0F) << 8) | buf[1];
    readRegs(AS5600_ADDRESS, AS5600_RAW_ANGLE, buf, 2);
    uint16_t raw = ((buf[0] & 0x0F) << 8) | buf[1];

    Serial.print(F("OK, angle "));
    Serial.print(raw * 360.0 / 4096.0, 2);
    Serial.print(F(" deg, AGC "));
    Serial.print(agc);
    Serial.print(F(", magnitude "));
    Serial.print(magnitude);
    Serial.print(F(", magnet: "));
    if (!(status & 0x20)) Serial.println(F("NOT DETECTED"));
    else if (status & 0x10) Serial.println(F("too weak (move it closer)"));
    else if (status & 0x08) Serial.println(F("too strong (move it away)"));
    else Serial.println(F("good"));
  }
  selectMuxChannel(0xFF);
}

void runDiagnosis() {
  Serial.println();
  Serial.println(F("=========== I2C DIAGNOSTIC ==========="));
  Serial.print(F("Motors released (ENA pins set "));
  Serial.print(MOTOR_RELEASE_LEVEL == HIGH ? "HIGH" : "LOW");
  Serial.println(F(")"));
  checkLines();
  findMux();
  scanMainBus();
  scanChannels();
  checkJoints();
  Serial.println(F("======================================"));
  Serial.println(F("Live raw angles (deg) follow. Move the joints by hand. Send 'r' to rerun."));
  Serial.println();
}

// ------------------------------------------------------------------

void setup() {
  releaseMotors();  // First, before waiting on Serial
  Serial.begin(115200);
  while (!Serial);
  sampleLines();
  Wire.begin();
  Wire.setClock(50000);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(25000, true);
#endif
  runDiagnosis();
}

void loop() {
  if (Serial.available()) {
    if (Serial.read() == 'r') runDiagnosis();
  }

  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    Serial.print('J');
    Serial.print(j + 1);
    Serial.print('=');
    uint8_t buf[2];
    uint8_t err = selectMuxChannel(jointChannels[j]);
    if (!err) {
      delay(2);
      err = readRegs(AS5600_ADDRESS, AS5600_RAW_ANGLE, buf, 2);
    }
    if (err) {
      Serial.print(F("ERR"));
      Serial.print(err);
    } else {
      uint16_t raw = ((buf[0] & 0x0F) << 8) | buf[1];
      Serial.print(raw * 360.0 / 4096.0, 1);
    }
    Serial.print(j < NUM_JOINTS - 1 ? "  " : "\n");
  }
  selectMuxChannel(0xFF);
  delay(200);
}
