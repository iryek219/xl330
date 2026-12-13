/* Micro Duck - Lesson 3.3: ordinary Sync Read (0x82), 1 Mbps.
 * OpenRB-150, XL330-M288-T, Protocol 2.0, 1000000 bps.
 * READ ONLY: no register writes, no torque changes, no motion commands.
 * Set DXL_IDS to exactly the connected actuators, with unique IDs.
 * Supply 5.0 V, 1.0 A limit, VIN(DXL) jumper. Torque must be disabled.
 * CSV matches Lesson 3.1; read_us is empty (grouped acquisition).
 * Incomplete group: log received prefix, skip later groups, halt until reset.
 */
#include <Arduino.h>
#include <Dynamixel2Arduino.h>
#include <string.h>

constexpr uint8_t DXL_IDS[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18};
constexpr size_t DXL_COUNT = sizeof(DXL_IDS) / sizeof(DXL_IDS[0]);
static_assert(DXL_COUNT >= 1 && DXL_COUNT <= 18, "Invalid actuator count");
constexpr uint32_t DXL_BAUD = 1000000;
constexpr uint32_t USB_BAUD = 115200;
constexpr uint32_t TIMEOUT_MS = 30; // Per expected status packet in the modern API.
constexpr size_t PACKET_CAPACITY = 64; // 32 bytes nominal for 18 IDs.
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

// Every group owns its instruction packet cache and per-ID receive buffers.
// Never share a cached TX buffer across groups with different addresses.
struct SyncGroup {
  DYNAMIXEL::InfoSyncReadInst_t info;
  DYNAMIXEL::XELInfoSyncRead_t xels[DXL_COUNT];
  uint8_t packet[PACKET_CAPACITY];
  uint8_t data[DXL_COUNT][BLOCK_LEN];
};
SyncGroup torque_group{}, hw_group{}, telemetry_group{};

enum Field { TORQUE, HW_ERROR, TELEMETRY };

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

// Initialize once; all buffers remain alive for the entire benchmark.
void initGroup(SyncGroup &g, uint16_t address, uint16_t len) {
  g.info.addr = address;
  g.info.addr_length = len;
  g.info.p_xels = g.xels;
  g.info.xel_count = static_cast<uint8_t>(DXL_COUNT);
  g.info.packet.p_buf = g.packet;
  g.info.packet.buf_capacity = sizeof(g.packet);
  g.info.packet.is_completed = false;
  g.info.is_info_changed = true;
  for (size_t i = 0; i < DXL_COUNT; ++i) {
    g.xels[i].id = DXL_IDS[i];
    g.xels[i].p_recv_buf = g.data[i];
  }
}

void markFailure(Sample &s, const char *field, int32_t lib, int16_t packet) {
  if (s.failed_field == nullptr) {
    s.failed_field = field;
    s.lib_error = lib;
    s.packet_error = packet;
  }
}

// A successful prefix is defined by the library's returned count: the
// implementation checks expected IDs in order and stops at the first failure.
// The API does not expose each response's actual payload length.
// Return true only if every expected status packet was accepted by the library.
bool readGroup(SyncGroup &g, Field field, const char *name) {
  // Poison one-byte safety fields so an unexpectedly empty response cannot
  // silently turn into a safe zero. Clear telemetry to avoid stale values.
  memset(g.data, field == TELEMETRY ? 0 : 0xFF, sizeof(g.data));
  for (size_t i = 0; i < DXL_COUNT; ++i) g.xels[i].error = 0xFF;

  const uint8_t count = dxl.syncRead(&g.info, TIMEOUT_MS);
  const int32_t lib = static_cast<int32_t>(dxl.getLastLibErrCode());
  for (size_t i = 0; i < DXL_COUNT; ++i) {
    Sample &s = samples[i];
    if (i >= count || count > DXL_COUNT) {
      markFailure(s, name, lib, -1); // missing/unknown packet error
      continue;
    }
    const uint8_t error = g.xels[i].error;
    if (error & 0x80) s.alert = true;
    if (error & 0x7F) {
      markFailure(s, name, lib, error);
      continue;
    }
    if (!s.failed_field) {
      s.lib_error = lib;
      s.packet_error = error;
    }
    const uint8_t *p = g.data[i];
    if (field == TORQUE) {
      s.torque = p[0]; s.torque_ok = true;
    } else if (field == HW_ERROR) {
      s.hw_error = p[0]; s.hw_ok = true;
    } else {
      s.current_mA = i16le(p + 0);
      s.velocity_raw = i32le(p + 2);
      s.position_raw = i32le(p + 6);
      s.voltage_raw = u16le(p + 18);
      s.temp_C = p[20];
      s.block_ok = true;
    }
  }
  return count == DXL_COUNT;
}

void markSkipped(const char *name) {
  for (size_t i = 0; i < DXL_COUNT; ++i)
    markFailure(samples[i], name, -1, -1);
}

void readBatch() {
  for (size_t i = 0; i < DXL_COUNT; ++i) {
    samples[i] = Sample{};
    samples[i].id = DXL_IDS[i];
    samples[i].packet_error = -1;
  }
  // Three broadcasts in the normal case. On incomplete response trains,
  // do not send another instruction: late packets could still be on the bus.
  if (!readGroup(torque_group, TORQUE, "torque")) {
    markSkipped("hw_error_skipped");
    return;
  }
  if (!readGroup(hw_group, HW_ERROR, "hw_error")) {
    markSkipped("telemetry_block_skipped");
    return;
  }
  readGroup(telemetry_group, TELEMETRY, "telemetry_block");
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
  // No independent per-actuator transaction exists in a Sync Read.
  Serial.print(','); // read_us intentionally blank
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

bool validIDs() {
  for (size_t i = 0; i < DXL_COUNT; ++i) {
    if (DXL_IDS[i] < 1 || DXL_IDS[i] > 18) return false;
    for (size_t j = 0; j < i; ++j)
      if (DXL_IDS[i] == DXL_IDS[j]) return false;
  }
  return true;
}

void setup() {
  Serial.begin(USB_BAUD);
  while (!Serial) delay(10);
  if (!validIDs()) {
    Serial.println("# Invalid or duplicate ID; correct DXL_IDS and upload again.");
    halted = true; return;
  }
  dxl.begin(DXL_BAUD);
  dxl.setPortProtocolVersion(2.0);
  delay(500);
  initGroup(torque_group, TORQUE_ADDR, 1);
  initGroup(hw_group, HW_ERROR_ADDR, 1);
  initGroup(telemetry_group, BLOCK_ADDR, BLOCK_LEN);

  // Untimed read-only preflight, also warms the three packet caches.
  readBatch();
  for (size_t i = 0; i < DXL_COUNT; ++i) {
    const Sample &s = samples[i];
    if (!commOK(s) || unsafeState(s)) {
      Serial.print("# Preflight failed for ID "); Serial.println(s.id);
      Serial.print("# Failed field: ");
      Serial.println(s.failed_field ? s.failed_field : "unsafe state");
      Serial.print("# Library error: "); Serial.println(s.lib_error);
      Serial.print("# Packet error (-1 unknown): "); Serial.println(s.packet_error);
      Serial.println("# Check wiring, torque, hardware status and power; reset to retry.");
      halted = true; return;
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

  readBatch();
  const uint32_t batch_us = micros() - start_us;
  // CSV output and fault evaluation outside acquisition timer.
  for (size_t i = 0; i < DXL_COUNT; ++i) {
    printSample(samples[i], time_ms, batch_us, period_us);
    if (!commOK(samples[i]) || unsafeState(samples[i])) halted = true;
  }
  // No retries; even a communication fault halts this benchmark until reset.
}
