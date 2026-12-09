// XL330-M288-T ID assignment and read-only bus scan, OpenRB-150.
// Serial Monitor: 115200, Newline or Both NL & CR.
// IMPORTANT: Physically connect exactly ONE actuator before using 'set'.
// A scan cannot reliably detect multiple devices sharing one ID.
#include <Dynamixel2Arduino.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

#define DEBUG_SERIAL Serial
#define DXL_SERIAL Serial1
constexpr int DXL_DIR_PIN = -1;
constexpr int DXL_POWER_PIN = 31;
constexpr unsigned long DXL_BAUDRATE = 57600;
constexpr uint16_t XL330_MODEL = 1200;
constexpr int MAX_ASSIGNED_ID = 18;
Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);

void printHelp() {
  DEBUG_SERIAL.println("Commands:");
  DEBUG_SERIAL.println("  scan       : read-only scan of IDs 0..252 at 57600 bps");
  DEBUG_SERIAL.println("  set N      : assign ID N (1..18) to ONE connected XL330");
  DEBUG_SERIAL.println("  help       : show commands");
  DEBUG_SERIAL.println("WARNING: physically connect only ONE actuator for set.");
}

// Use unicast pings, not a broadcast write. Return responding ID count.
// Multiple actuators with the same ID may appear as one (or none).
int scanBus(int &onlyId) {
  onlyId = -1;
  int count = 0;
  DEBUG_SERIAL.println("Scanning IDs 0..252 at 57600 bps...");
  for (int id = 0; id <= 252; ++id) {
    if (!dxl.ping((uint8_t)id)) continue;
    ++count;
    onlyId = id;
    uint16_t model = dxl.getModelNumber((uint8_t)id);
    DEBUG_SERIAL.print("ID: ");
    DEBUG_SERIAL.print(id);
    DEBUG_SERIAL.print(", Model: ");
    DEBUG_SERIAL.print(model);
    if (model == XL330_MODEL) {
      int32_t fw = dxl.readControlTableItem(
        ControlTableItem::FIRMWARE_VERSION, (uint8_t)id);
      DEBUG_SERIAL.print(", Firmware: ");
      DEBUG_SERIAL.print(fw);
    }
    DEBUG_SERIAL.println();
  }
  DEBUG_SERIAL.print("Responding IDs: ");
  DEBUG_SERIAL.println(count);
  if (count != 1) onlyId = -1;
  return count;
}

bool verifyId(uint8_t id) {
  if (!dxl.ping(id)) return false;
  if (dxl.getModelNumber(id) != XL330_MODEL) return false;
  return dxl.readControlTableItem(ControlTableItem::ID, id) == id;
}

void assignId(int requested) {
  if (requested < 1 || requested > MAX_ASSIGNED_ID) {
    DEBUG_SERIAL.println("ERROR: use an ID from 1 to 18.");
    return;
  }
  int oldId;
  if (scanBus(oldId) != 1) {
    DEBUG_SERIAL.println("ABORT: exactly one responding ID required.");
    return;
  }
  uint8_t from = (uint8_t)oldId;
  uint8_t to = (uint8_t)requested;
  if (!dxl.ping(from) || dxl.getModelNumber(from) != XL330_MODEL) {
    DEBUG_SERIAL.println("ABORT: XL330-M288-T model 1200 not verified.");
    return;
  }
  if (from == to) {
    DEBUG_SERIAL.println(verifyId(to) ? "PASS: ID already correct; no EEPROM write."
                                      : "FAIL: ID read-back failed.");
    return;
  }
  if (dxl.ping(to)) {
    DEBUG_SERIAL.println("ABORT: requested ID already responds.");
    return;
  }
  if (!dxl.torqueOff(from)) {
    DEBUG_SERIAL.println("ABORT: torque-off command not acknowledged.");
    return;
  }
  // EEPROM writes require torque disabled. The acknowledged write above
  // is required as a separate safeguard against a read error returning 0.
  if (dxl.readControlTableItem(ControlTableItem::TORQUE_ENABLE, from) != 0) {
    DEBUG_SERIAL.println("ABORT: torque is not disabled.");
    return;
  }
  DEBUG_SERIAL.print("Changing ID ");
  DEBUG_SERIAL.print(from);
  DEBUG_SERIAL.print(" -> ");
  DEBUG_SERIAL.println(to);
  bool acknowledged = dxl.setID(from, to);
  delay(150);
  DEBUG_SERIAL.println(acknowledged ? "Write acknowledged." :
                       "Write not acknowledged; checking actual device state.");
  // Depending on response timing, write acknowledgement alone is insufficient.
  bool newOK = verifyId(to);
  bool oldResponds = dxl.ping(from);
  if (newOK && !oldResponds) {
    DEBUG_SERIAL.print("PASS: verified new ID ");
    DEBUG_SERIAL.println(to);
    DEBUG_SERIAL.println("Old ID no longer responds. Torque left disabled.");
    DEBUG_SERIAL.println("Power-cycle actuator, then run scan to verify persistence.");
  } else {
    DEBUG_SERIAL.println("FAIL: ID change not conclusively verified.");
    DEBUG_SERIAL.println("Do not blindly retry. Run scan and inspect wiring/state.");
  }
}

void handleCommand(char *line) {
  while (isspace((unsigned char)*line)) ++line;
  size_t n = strlen(line);
  while (n && isspace((unsigned char)line[n-1])) line[--n] = '\0';
  if (!n) return;
  if (!strcmp(line, "help")) { printHelp(); return; }
  if (!strcmp(line, "scan")) { int id; scanBus(id); return; }
  if (!strncmp(line, "set", 3) && isspace((unsigned char)line[3])) {
    char *end;
    long requested = strtol(line + 3, &end, 10);
    if (end != line + 3 && *end == '\0' && requested >= 1 && requested <= MAX_ASSIGNED_ID) {
      assignId((int)requested);
      return;
    }
  }
  DEBUG_SERIAL.println("Invalid command. Use help, scan or set N (1..18).");
}

void setup() {
  DEBUG_SERIAL.begin(115200);
  unsigned long start = millis();
  while (!DEBUG_SERIAL && millis() - start < 10000UL) { delay(10); }
  pinMode(DXL_POWER_PIN, OUTPUT);
  digitalWrite(DXL_POWER_PIN, HIGH);
  delay(500);
  dxl.begin(DXL_BAUDRATE);
  dxl.setPortProtocolVersion(2.0);
  DEBUG_SERIAL.println("XL330 ID assignment utility");
  printHelp();
}

void loop() {
  static char line[48];
  static size_t length = 0;
  static bool overflow = false;
  while (DEBUG_SERIAL.available()) {
    char c = (char)DEBUG_SERIAL.read();
    if (c == '\r' || c == '\n') {
      if (overflow) DEBUG_SERIAL.println("ERROR: command too long.");
      else if (length) {
        line[length] = '\0';
        handleCommand(line);
      }
      length = 0;
      overflow = false;
    } else if (length < sizeof(line) - 1) {
      line[length++] = c;
    } else {
      overflow = true;
    }
  }
}
