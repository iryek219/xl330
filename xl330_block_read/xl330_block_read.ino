/* Micro Duck - Phase 3.1: sequential contiguous block reads.
 * OpenRB-150, XL330-M288-T, Protocol 2.0, 57600 bps.
 * READ ONLY: no torque, register, EEPROM or motion writes.
 * Set DXL_IDS to exactly the physically connected actuators.
 * Supply: 5.0 V, 1.0 A current limit, VIN(DXL) jumper.
 */
#include <Arduino.h>
#include <Dynamixel2Arduino.h>

constexpr uint8_t DXL_IDS[] = {1, 2};
constexpr size_t DXL_COUNT = sizeof(DXL_IDS) / sizeof(DXL_IDS[0]);
static_assert(DXL_COUNT >= 1 && DXL_COUNT <= 18, "Invalid actuator count");
constexpr uint32_t DXL_BAUD = 57600;
constexpr uint32_t USB_BAUD = 115200;
constexpr uint32_t TIMEOUT_MS = 30; // Match previous sketch if different.
constexpr uint32_t TARGET_PERIOD_US = 200000;
constexpr uint16_t TORQUE_ADDR = 64;
constexpr uint16_t HW_ERROR_ADDR = 70;
constexpr uint16_t BLOCK_ADDR = 126;
constexpr uint16_t BLOCK_LEN = 21;

Dynamixel2Arduino dxl(Serial1, -1); // OpenRB-150 automatic direction

struct Sample {
  uint8_t id;
  uint8_t torque;
  uint8_t hw_error;
  int16_t current_mA;
  int32_t velocity_raw;
  int32_t position_raw;
  uint16_t voltage_raw;
  uint8_t temp_C;
  uint32_t read_us;
  bool torque_ok;
  bool hw_ok;
  bool block_ok;
  bool alert;
  const char *failed_field;
  int32_t lib_error;
  int16_t packet_error;
};

Sample samples[DXL_COUNT];
uint32_t cycle = 0;
uint32_t previous_start_us = 0;
bool have_previous_start = false;
bool halted = false;

// Decode little-endian bytes without alignment or aliasing assumptions.
uint16_t u16le(const uint8_t *p) {
  return uint16_t(uint16_t(p[0]) | (uint16_t(p[1]) << 8));
}
uint32_t u32le(const uint8_t *p) {
  return uint32_t(p[0]) | (uint32_t(p[1]) << 8) |
         (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}
int16_t i16le(const uint8_t *p) {
  const uint16_t u = u16le(p);
  return static_cast<int16_t>(u <= INT16_MAX ? int32_t(u) : int32_t(u) - 65536L);
}
int32_t i32le(const uint8_t *p) {
  const uint32_t u = u32le(p);
  return static_cast<int32_t>(u <= INT32_MAX ? int64_t(u) : int64_t(u) - 4294967296LL);
}

// A valid zero is data, not an error. Check the actual returned byte count.
// Capture diagnostics before the next transaction overwrites them.
bool readExact(Sample &s, uint16_t address, uint8_t *buf,
               uint16_t len, const char *field) {
  const int32_t n = dxl.read(s.id, address, len, buf, len, TIMEOUT_MS);
  const int32_t lib = static_cast<int32_t>(dxl.getLastLibErrCode());
  const uint8_t packet = dxl.getLastStatusPacketError();
  // If a read failed, the last status error may belong to an earlier response.
  // Treat it as trustworthy only when the requested bytes were received.
  const bool full = (n == len);
  if (full && (packet & 0x80)) s.alert = true;
  const bool ok = full && (packet & 0x7F) == 0;
  if (!ok && s.failed_field == nullptr) {
    s.failed_field = field;
    s.lib_error = lib;
    s.packet_error = full ? packet : -1; // -1 = unknown, not a device error code
  } else if (ok && s.failed_field == nullptr) {
    s.lib_error = lib;
    s.packet_error = packet;
  }
  return ok;
}

void readActuator(uint8_t id, Sample &s) {
  s = Sample{};
  s.id = id;
  s.packet_error = -1;
  uint8_t block[BLOCK_LEN] = {};
  const uint32_t start = micros();

  // Exactly three READ transactions, without retries.
  s.torque_ok = readExact(s, TORQUE_ADDR, &s.torque, 1, "torque");
  s.hw_ok = readExact(s, HW_ERROR_ADDR, &s.hw_error, 1, "hw_error");
  s.block_ok = readExact(s, BLOCK_ADDR, block, BLOCK_LEN, "telemetry_block");

  if (s.block_ok) {
    s.current_mA = i16le(block + 0);   // 126-127; 1 mA/unit
    s.velocity_raw = i32le(block + 2); // 128-131; 0.229 rpm/unit
    s.position_raw = i32le(block + 6); // 132-135; 4096 counts/rev
    // 10..13: Velocity Trajectory; 14..17: Position Trajectory (unused)
    s.voltage_raw = u16le(block + 18); // 144-145; 0.1 V/unit
    s.temp_C = block[20];             // 146; 1 deg C/unit
  }
  s.read_us = micros() - start;
}

bool commOK(const Sample &s) {
  return s.torque_ok && s.hw_ok && s.block_ok;
}
bool unsafeState(const Sample &s) {
  return (s.torque_ok && s.torque != 0) ||
         (s.hw_ok && s.hw_error != 0) || s.alert;
}

// Blank fields denote missing values, never fake zero measurements.
void printSample(const Sample &s, uint32_t time_ms, uint32_t batch_us,
                 uint32_t period_us) {
  Serial.print(cycle); Serial.print(',');
  Serial.print(time_ms); Serial.print(',');
  Serial.print(s.id); Serial.print(',');
  if (s.block_ok) Serial.print(s.position_raw);
  Serial.print(',');
  if (s.block_ok) Serial.print(double(s.position_raw) * 360.0 / 4096.0, 3);
  Serial.print(',');
  if (s.block_ok) Serial.print(double(s.velocity_raw) * 0.229, 3);
  Serial.print(',');
  if (s.block_ok) Serial.print(s.current_mA);
  Serial.print(',');
  if (s.block_ok) Serial.print(double(s.voltage_raw) * 0.1, 1);
  Serial.print(',');
  if (s.block_ok) Serial.print(s.temp_C);
  Serial.print(',');
  if (s.hw_ok) Serial.print(s.hw_error);
  Serial.print(',');
  if (s.torque_ok) Serial.print(s.torque);
  Serial.print(',');
  Serial.print(s.read_us); Serial.print(',');
  Serial.print(batch_us); Serial.print(',');
  Serial.print(period_us); Serial.print(',');
  Serial.print(!commOK(s) ? "ERROR" : unsafeState(s) ? "FAULT" : "OK");
  Serial.print(',');
  if (s.failed_field) Serial.print(s.failed_field);
  Serial.print(',');
  Serial.print(s.lib_error); Serial.print(',');
  Serial.print(s.packet_error); Serial.print(',');
  Serial.println(s.alert ? 1 : 0);
}

void setup() {
  Serial.begin(USB_BAUD);
  while (!Serial) delay(10); // Start on opening the USB serial monitor.
  dxl.begin(DXL_BAUD);
  dxl.setPortProtocolVersion(2.0);
  delay(500);

  // Untimed read-only preflight. Do not silently change torque state.
  for (size_t i = 0; i < DXL_COUNT; ++i) {
    readActuator(DXL_IDS[i], samples[i]);
    if (!commOK(samples[i]) || unsafeState(samples[i])) {
      Serial.print("# Preflight failed for ID "); Serial.println(DXL_IDS[i]);
      Serial.print("# Failed field: ");
      Serial.println(samples[i].failed_field ? samples[i].failed_field : "unsafe state");
      Serial.print("# Library error: "); Serial.println(samples[i].lib_error);
      Serial.print("# Packet error (-1 unknown): "); Serial.println(samples[i].packet_error);
      Serial.println("# Check wiring, torque, hardware status and power; reset to retry.");
      halted = true;
      return;
    }
  }
  Serial.println("cycle,time_ms,id,position_raw,position_deg,velocity_rpm,current_mA,voltage_V,temp_C,hw_error,torque,read_us,batch_us,period_us,status,failed_field,lib_error,packet_error,alert");
}

void loop() {
  if (halted) { delay(100); return; }
  if (!Serial) { delay(10); have_previous_start = false; return; }

  if (have_previous_start) {
    while (uint32_t(micros() - previous_start_us) < TARGET_PERIOD_US) delay(1);
  }
  const uint32_t start_us = micros();
  const uint32_t time_ms = millis();
  const uint32_t period_us = have_previous_start ? start_us - previous_start_us : 0;
  previous_start_us = start_us;
  have_previous_start = true;
  ++cycle;

  // Timed acquisition only: no USB output in this section.
  bool fault = false;
  for (size_t i = 0; i < DXL_COUNT; ++i) {
    readActuator(DXL_IDS[i], samples[i]);
    if (unsafeState(samples[i])) fault = true;
  }
  const uint32_t batch_us = micros() - start_us;

  // Output occurs after all actuators have been acquired.
  for (size_t i = 0; i < DXL_COUNT; ++i) {
    printSample(samples[i], time_ms, batch_us, period_us);
  }
  // Communication failures are logged, not retried. Faults stop acquisition.
  if (fault) halted = true;
}
