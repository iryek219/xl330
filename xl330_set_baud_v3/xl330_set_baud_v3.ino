/* Micro Duck Lesson 3.3 - XL330 baud migration, OpenRB-150.
 * Revision 3: remove unbounded UART flush before baud change; add stage diagnostics.
 * Retains revision 2 USB reconnect handling, command echo, alive and USER LED heartbeat.
 * USB Serial Monitor: 115200, Newline or Both NL & CR.
 * 5.0 V, 1.0 A current limit, VIN(DXL), unloaded and torque disabled.
 * Physically connect EXACTLY ONE actuator for set/find. No broadcast writes.
 * Only EEPROM address 8 is written, once per explicit set command.
 * Power off actuator supply before changing wiring. Do not factory reset.
 */
#include <Arduino.h>
#include <Dynamixel2Arduino.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

constexpr uint32_t USB_BAUD = 115200;
constexpr uint32_t TIMEOUT_MS = 30;
constexpr uint32_t SCAN_TIMEOUT_MS = 30;
constexpr uint16_t XL330_MODEL = 1200;
constexpr uint16_t BAUD_ADDR = 8;
constexpr uint32_t RATES[] = {9600, 57600, 115200, 1000000};
Dynamixel2Arduino dxl(Serial1, -1);
uint32_t active_baud = 0;

struct Snapshot {
  uint16_t model;
  uint8_t config[8]; // addresses 6..13: FW, ID, baud, delay, drive, mode, secondary ID, protocol
  uint8_t torque;
  uint8_t hw_error;
};

// Explicit declarations keep Arduino sketch auto-prototyping from placing
// a Snapshot-dependent declaration before the type definition.
bool snapshot(uint8_t id, Snapshot &s);
void printSnapshot(const Snapshot &s);
bool matches(uint8_t id, uint32_t rate, const Snapshot &s);
bool check(uint8_t id, uint32_t rate, Snapshot &s);
bool unchangedExceptBaud(const Snapshot &before, const Snapshot &after);

int baudCode(uint32_t rate) {
  for (size_t i = 0; i < sizeof(RATES)/sizeof(RATES[0]); ++i)
    if (RATES[i] == rate) return int(i);
  return -1;
}
bool projectRate(uint32_t rate) { return rate == 57600 || rate == 1000000; }

void useRate(uint32_t rate) {
  if (active_baud != rate) {
    // All requests in this utility are synchronous. Allow a conservative
    // idle guard time before changing the UART. Do not call Serial1.flush():
    // the OpenRB core can wait indefinitely for TXC on an idle UART.
    if (active_baud) delay(30);
    Serial.print("[UART] begin "); Serial.println(rate);
    dxl.begin(rate); // switches host UART only; OpenRB power/dir handled by board/library
    Serial.println("[UART] begin returned");
    dxl.setPortProtocolVersion(2.0);
    active_baud = rate;
    delay(20);
  }
  while (Serial1.available()) Serial1.read(); // discard stale bytes before next request
}

// Low-level unicast PING avoids dependence on the high-level model cache.
bool responds(uint8_t id) {
  uint8_t received = 0xFF;
  auto &master = static_cast<DYNAMIXEL::Master&>(dxl);
  return master.ping(id, &received, 1, SCAN_TIMEOUT_MS) == 1 && received == id;
}

bool readExact(uint8_t id, uint16_t addr, uint8_t *buf, uint16_t len) {
  Serial.print("[READ] address="); Serial.println(addr);
  memset(buf, 0xFF, len);
  const int32_t n = dxl.read(id, addr, len, buf, len, TIMEOUT_MS);
  if (n == len && dxl.getLastStatusPacketError() == 0) return true;
  Serial.print("READ failed/alert: address="); Serial.print(addr);
  Serial.print(" bytes="); Serial.print(n);
  Serial.print(" lib="); Serial.print(int(dxl.getLastLibErrCode()));
  Serial.print(" packet_error="); Serial.println(dxl.getLastStatusPacketError());
  return false;
}

bool snapshot(uint8_t id, Snapshot &s) {
  uint8_t model[2];
  if (!readExact(id, 0, model, 2)) return false;
  s.model = uint16_t(model[0]) | (uint16_t(model[1]) << 8);
  if (s.model != XL330_MODEL) { Serial.println("Not XL330-M288-T (model 1200)."); return false; }
  return readExact(id, 6, s.config, sizeof(s.config)) &&
         readExact(id, 64, &s.torque, 1) && readExact(id, 70, &s.hw_error, 1);
}

void printSnapshot(const Snapshot &s) {
  Serial.print("ID="); Serial.print(s.config[1]);
  Serial.print(" model="); Serial.print(s.model);
  Serial.print(" firmware="); Serial.print(s.config[0]);
  Serial.print(" baud_code="); Serial.print(s.config[2]);
  Serial.print(" return_delay_us="); Serial.print(2u*s.config[3]);
  Serial.print(" drive_mode="); Serial.print(s.config[4]);
  Serial.print(" operating_mode="); Serial.print(s.config[5]);
  Serial.print(" secondary_id="); Serial.print(s.config[6]);
  Serial.print(" protocol="); Serial.print(s.config[7]);
  Serial.print(" torque="); Serial.print(s.torque);
  Serial.print(" hw_error="); Serial.println(s.hw_error);
}

bool matches(uint8_t id, uint32_t rate, const Snapshot &s) {
  return s.model == XL330_MODEL && s.config[1] == id &&
         s.config[2] == baudCode(rate) && s.config[5] == 3 &&
         s.config[7] == 2 && s.torque == 0 && s.hw_error == 0;
}

bool check(uint8_t id, uint32_t rate, Snapshot &s) {
  Serial.print("Check ID "); Serial.print(id); Serial.print(" at "); Serial.println(rate);
  useRate(rate);
  Serial.println("[PING] start");
  if (!responds(id)) { Serial.println("No accepted PING response."); return false; }
  Serial.println("[PING] OK; reading configuration");
  if (!snapshot(id, s)) return false;
  printSnapshot(s);
  if (!matches(id, rate, s)) { Serial.println("FAIL: configuration or safety mismatch."); return false; }
  return true;
}

// Scan all legal unicast IDs. A scan CANNOT prove there is only one physical device.
unsigned scan(uint32_t rate, int &only_id) {
  useRate(rate);
  Serial.print("Scanning IDs 0..252 at "); Serial.println(rate);
  unsigned count = 0;
  only_id = -1;
  for (unsigned id = 0; id <= 252; ++id) {
    if (responds(uint8_t(id))) {
      ++count; only_id = int(id);
      Serial.print("Responding ID: "); Serial.println(id);
    }
  }
  if (count != 1) only_id = -1;
  Serial.print("Responding IDs: "); Serial.println(count);
  return count;
}

bool unchangedExceptBaud(const Snapshot &before, const Snapshot &after) {
  if (before.model != after.model) return false;
  for (size_t i = 0; i < sizeof(before.config); ++i)
    if (i != 2 && before.config[i] != after.config[i]) return false;
  return before.torque == after.torque && before.hw_error == after.hw_error;
}

void migrate(uint8_t id, uint32_t from, uint32_t to) {
  if (from == to || baudCode(from) < 0 || !projectRate(to)) {
    Serial.println("ABORT: source and destination must differ; target 57600 or 1000000."); return;
  }
  // No writes unless operator explicitly confirmed physical isolation.
  int only = -1;
  if (scan(from, only) != 1 || only != id) {
    Serial.println("ABORT: source scan must show exactly the requested ID."); return;
  }
  if (scan(to, only) != 0) {
    Serial.println("ABORT: target-rate scan found a responder. Isolate one actuator."); return;
  }
  Snapshot before{}, after{};
  if (!check(id, from, before)) {
    Serial.println("ABORT: source verification failed; no write."); return;
  }
  const uint8_t code = uint8_t(baudCode(to));
  Serial.print("Writing EEPROM address 8 once, code="); Serial.println(code);
  const bool ack = dxl.write(id, BAUD_ADDR, &code, 1, TIMEOUT_MS);
  Serial.println(ack ? "Write API returned true; verifying actual state." :
                       "Write API returned false; baud may have switched before ACK.");
  delay(250); // allow EEPROM/baud transition; not a benchmark parameter
  const bool target_ok = check(id, to, after);
  useRate(from);
  const bool old_responds = responds(id);
  useRate(to);
  if (target_ok && !old_responds && unchangedExceptBaud(before, after)) {
    Serial.println("PASS: new baud verified; old rate silent; checked settings unchanged.");
    Serial.println("Power-cycle actuator, then run check ID NEW_RATE for persistence.");
  } else {
    Serial.println("UNVERIFIED: do not repeat the write blindly.");
    Serial.println(old_responds ? "Old rate responds." : "Old rate did not respond.");
    Serial.println("Power-cycle with one actuator connected, run find ID, then check.");
  }
}

void help() {
  Serial.println("XL330 baud utility - read-only until explicit set command");
  Serial.println("  scan RATE             : scan IDs 0..252 at one rate");
  Serial.println("  find ID               : locate known ID at 9600/57600/115200/1000000 (one actuator)");
  Serial.println("  check ID RATE         : verify model, ID, baud, delay, mode, torque and faults");
  Serial.println("  verify RATE           : check project IDs 1..18 at one rate (read-only)");
  Serial.println("  set ID FROM TO ONE    : write baud once; physically connect exactly ONE actuator");
  Serial.println("  help                  : show commands");
  Serial.println("  alive                 : USB/MCU diagnostic; no DYNAMIXEL traffic");
  Serial.println("Supported host rates: 9600, 57600, 115200, 1000000; targets: 57600 or 1000000.");
  Serial.println("Example: set 1 57600 1000000 ONE");
  Serial.println("No torque changes or motion commands. A scan cannot detect all duplicate IDs.");
}

bool parseNumber(const char *s, uint32_t &n) {
  if (!s || !*s) return false;
  n = 0;
  for (; *s; ++s) {
    if (*s < '0' || *s > '9' || n > 1000000u/10u) return false;
    n = n*10u + uint32_t(*s-'0');
    if (n > 1000000u) return false;
  }
  return true;
}

void command(char *line) {
  char *args[6]; size_t argc = 0;
  for (char *p = strtok(line, " \t"); p; p = strtok(nullptr, " \t")) {
    if (argc == 6) { Serial.println("Invalid command."); return; }
    args[argc++] = p;
  }
  if (!argc) return;
  if (argc == 1 && !strcmp(args[0], "help")) { help(); return; }
  if (argc == 1 && !strcmp(args[0], "alive")) {
    Serial.print("ALIVE uptime_ms="); Serial.print(millis());
    Serial.print(" host_dxl_baud="); Serial.println(active_baud); return;
  }
  uint32_t a=0,b=0,c=0;
  if (argc == 2 && parseNumber(args[1], a)) {
    if (!strcmp(args[0], "scan") && baudCode(a) >= 0) { int only; scan(a, only); return; }
    if (!strcmp(args[0], "find") && a <= 252) {
      unsigned count = 0;
      for (uint32_t rate : RATES) {
        useRate(rate);
        if (responds(uint8_t(a))) {
          ++count; Serial.print("Found ID "); Serial.print(a); Serial.print(" at "); Serial.println(rate);
        }
      }
      Serial.print("Rates responding: "); Serial.println(count);
      if (count != 1) Serial.println("Not uniquely located. Check power/wiring; use scan RATE or U2D2 for other rates.");
      return;
    }
    if (!strcmp(args[0], "verify") && baudCode(a) >= 0) {
      unsigned passed = 0;
      for (uint8_t id = 1; id <= 18; ++id) { Snapshot s{}; if (check(id, a, s)) ++passed; }
      Serial.print("Verified project IDs: "); Serial.print(passed); Serial.println("/18");
      return;
    }
  }
  if (argc == 3 && !strcmp(args[0], "check") && parseNumber(args[1],a) && a <= 252 &&
      parseNumber(args[2],b) && baudCode(b) >= 0) {
    Snapshot s{}; Serial.println(check(uint8_t(a), b, s) ? "PASS" : "FAIL"); return;
  }
  if (argc == 5 && !strcmp(args[0], "set") && parseNumber(args[1],a) && a >= 1 && a <= 18 &&
      parseNumber(args[2],b) && parseNumber(args[3],c) && !strcmp(args[4], "ONE")) {
    migrate(uint8_t(a), b, c); return;
  }
  Serial.println("Invalid command. Use help.");
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  Serial.begin(USB_BAUD);
  // No indefinite wait for the PC: initialize DXL independently of USB.
  useRate(57600);
  delay(500);
}

void loop() {
  static char line[80];
  static size_t len = 0;
  static bool overflow = false;
  static bool was_connected = false;
  static bool led_on = false;
  static uint32_t last_blink = 0;

  // Independent visible proof that setup completed and loop is running.
  const uint32_t now = millis();
  if (uint32_t(now - last_blink) >= 500) {
    last_blink = now;
    led_on = !led_on;
    digitalWrite(LED_BUILTIN, led_on ? HIGH : LOW);
  }

  // SAMD USB CDC connection state; not a guarantee of PC-side reception.
  const bool connected = bool(Serial);
  if (!connected) {
    // Never carry a partially entered command across a detected disconnect.
    len = 0;
    overflow = false;
    was_connected = false;
    return;
  }
  if (!was_connected) {
    was_connected = true;
    len = 0;
    overflow = false;
    Serial.println("XL330 baud utility v3 READY. Type alive or help.");
  }

  while (Serial.available()) {
    const int value = Serial.read();
    if (value < 0) break;
    const char ch = char(value);
    if (ch == '\n' || ch == '\r') {
      if (overflow) Serial.println("Command too long; discarded.");
      else if (len) {
        line[len] = '\0';
        Serial.print("> "); Serial.println(line);
        command(line);
      }
      len = 0;
      overflow = false;
    } else if (len < sizeof(line)-1) line[len++] = ch;
    else overflow = true;
  }
}
