/* Micro Duck Lesson 3.4 -- Profile Velocity Sync Write (v2), Protocol 2.0, 1 Mbps.
 * OpenRB-150 / XL330-M288-T. 5.0 V / 1.0 A / VIN(DXL).
 * Free unloaded shafts; no torque writes, no EEPROM writes. One bus master.
 * Edit DXL_IDS to exactly the physically attached actuators. Send 'r' once.
 * Four-byte non-goal RAM register (112); never write Goal Position.
 * Five warm-up + 100 measured cycles; verify every write; restore on success.
 * On any fault/disconnect: stop sending; power off before investigating.
 */
#include <Arduino.h>
#include <Dynamixel2Arduino.h>
#include <string.h>

constexpr uint8_t DXL_IDS[] = {1, 2}; // Start with TWO; edit for 8, 12, 18.
constexpr size_t N = sizeof(DXL_IDS) / sizeof(DXL_IDS[0]);
static_assert(N == 2 || N == 8 || N == 12 || N == 18, "Use a benchmark count");
constexpr uint32_t DXL_BAUD = 1000000, USB_BAUD = 115200;
constexpr uint32_t TIMEOUT_MS = 30, TARGET_PERIOD_US = 200000;
constexpr uint16_t WARMUP = 5, MEASURED = 100;
constexpr uint16_t PROFILE = 112, TORQUE = 64, HW_ERROR = 70, TELEMETRY = 126;
constexpr size_t READ_CAP = 64, WRITE_CAP = 160, TELEMETRY_LEN = 21;
Dynamixel2Arduino dxl(Serial1, -1);

struct ReadGroup {
  DYNAMIXEL::InfoSyncReadInst_t info;
  DYNAMIXEL::XELInfoSyncRead_t xels[N];
  uint8_t packet[READ_CAP];
  uint8_t data[N][TELEMETRY_LEN];
  bool valid[N];
};
struct WriteGroup {
  DYNAMIXEL::InfoSyncWriteInst_t info;
  DYNAMIXEL::XELInfoSyncWrite_t xels[N];
  uint8_t packet[WRITE_CAP];
  uint8_t data[N][4];
};
ReadGroup torque{}, hw{}, profiles{}, telemetry{};
WriteGroup writer{};
uint32_t original[N], targetA[N], targetB[N], expected[N], lowLimit[N], highLimit[N];
bool halted = false, started = false, dirty = false, havePrevious = false;
uint16_t cycle = 0;
uint32_t previousStart = 0;

struct Fault {
  const char *field;
  int16_t id;
  int32_t lib;
  int16_t packet;
};
Fault fault{};
struct Timings {
  int32_t pre, write, verify, post, batch;
  uint16_t bytes;
  bool txOK, verified, preOK, postOK;
};
// Explicit declarations for Arduino's sketch preprocessor and custom types.
void fail(const char *field, int16_t id = -1, int32_t lib = -1, int16_t packet = -1);
void initRead(ReadGroup &g, uint16_t address, uint16_t length);
void invalidate(ReadGroup &g);
bool readGroup(ReadGroup &g, const char *field);
Timings runTransaction(const uint32_t *targets, bool restoring);
void printRows(const char *phase, uint32_t time_ms, uint32_t period, const Timings &t);

void clearFault() { fault = Fault{nullptr, -1, -1, -1}; }
void fail(const char *field, int16_t id, int32_t lib, int16_t packet) {
  if (!fault.field) fault = Fault{field, id, lib, packet};
}
uint32_t u32le(const uint8_t *p) {
  return uint32_t(p[0]) | (uint32_t(p[1]) << 8) |
         (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}
uint16_t u16le(const uint8_t *p) { return uint16_t(p[0]) | (uint16_t(p[1]) << 8); }
int32_t i32le(const uint8_t *p) {
  const uint32_t u = u32le(p);
  return int32_t(u <= INT32_MAX ? int64_t(u) : int64_t(u) - 4294967296LL);
}
int16_t i16le(const uint8_t *p) {
  const uint16_t u = u16le(p);
  return int16_t(u <= INT16_MAX ? int32_t(u) : int32_t(u) - 65536L);
}
void putU32LE(uint8_t *p, uint32_t value) {
  for (uint8_t i = 0; i < 4; ++i) p[i] = uint8_t(value >> (8*i));
}
void initRead(ReadGroup &g, uint16_t address, uint16_t length) {
  g.info.addr = address; g.info.addr_length = length;
  g.info.p_xels = g.xels; g.info.xel_count = uint8_t(N);
  g.info.packet.p_buf = g.packet; g.info.packet.buf_capacity = sizeof(g.packet);
  g.info.packet.is_completed = false; g.info.is_info_changed = true;
  for (size_t i = 0; i < N; ++i) {
    g.xels[i].id = DXL_IDS[i]; g.xels[i].p_recv_buf = g.data[i];
  }
}
void initWrite() {
  writer.info.addr = PROFILE; writer.info.addr_length = 4;
  writer.info.p_xels = writer.xels; writer.info.xel_count = uint8_t(N);
  writer.info.packet.p_buf = writer.packet;
  writer.info.packet.buf_capacity = sizeof(writer.packet);
  writer.info.packet.is_completed = false; writer.info.is_info_changed = true;
  for (size_t i = 0; i < N; ++i) {
    writer.xels[i].id = DXL_IDS[i]; writer.xels[i].p_data = writer.data[i];
  }
}
void invalidate(ReadGroup &g) {
  memset(g.data, 0xFF, sizeof(g.data));
  memset(g.valid, 0, sizeof(g.valid));
  for (size_t i = 0; i < N; ++i) g.xels[i].error = 0xFF;
}
// As in Lesson 3.3, the group API exposes a received prefix, not exact
// payload lengths. Poisoned buffers and range/equality checks fail closed.
bool readGroup(ReadGroup &g, const char *field) {
  invalidate(g);
  const uint8_t count = dxl.syncRead(&g.info, TIMEOUT_MS);
  const int32_t lib = int32_t(dxl.getLastLibErrCode());
  if (count > N) { fail(field, -1, lib); return false; }
  for (size_t i = 0; i < N; ++i) {
    if (i >= count) { fail(field, DXL_IDS[i], lib); continue; }
    if (g.xels[i].error != 0) {
      fail(field, DXL_IDS[i], lib, g.xels[i].error); continue;
    }
    g.valid[i] = true;
  }
  return !fault.field;
}
// Unicast READ for configuration: require exact byte count and zero alert.
bool readExact(uint8_t id, uint16_t addr, uint8_t *buf, uint16_t len) {
  memset(buf, 0xFF, len);
  const int32_t got = dxl.read(id, addr, len, buf, len, TIMEOUT_MS);
  if (got == len && dxl.getLastStatusPacketError() == 0) return true;
  fail("config_read", id, int32_t(dxl.getLastLibErrCode()), dxl.getLastStatusPacketError());
  Serial.print("# config_read_address="); Serial.println(addr);
  return false;
}
bool validIDs() {
  for (size_t i = 0; i < N; ++i) {
    if (DXL_IDS[i] < 1 || DXL_IDS[i] > 18) return false;
    for (size_t j = 0; j < i; ++j) if (DXL_IDS[i] == DXL_IDS[j]) return false;
  }
  return true;
}
bool safetyCheck() {
  if (!readGroup(torque, "torque_read")) return false;
  for (size_t i = 0; i < N; ++i)
    if (torque.data[i][0] != 0) { fail("torque_not_off", DXL_IDS[i]); return false; }
  if (!readGroup(hw, "hw_read")) return false;
  for (size_t i = 0; i < N; ++i)
    if (hw.data[i][0] != 0) { fail("hardware_error", DXL_IDS[i]); return false; }
  return true;
}
bool readTelemetry() {
  if (!readGroup(telemetry, "telemetry_read")) return false;
  for (size_t i = 0; i < N; ++i) {
    const uint8_t *p = telemetry.data[i];
    const uint16_t v = u16le(p + 18);
    // Same voltage range as the qualification sketch; nominal supply is 5.0 V.
    if (v < 37 || v > 60 || p[20] == 0xFF) {
      fail("telemetry_range", DXL_IDS[i]); return false;
    }
  }
  return true;
}
bool preflight() {
  if (!validIDs()) { fail("invalid_ids"); return false; }
  for (size_t i = 0; i < N; ++i) {
    const uint8_t id = DXL_IDS[i];
    uint8_t model[2], cfg[6], startup[1], limits[8], watchdog[1];
    if (!readExact(id, 0, model, 2)) return false;
    if (u16le(model) != 1200) { fail("model", id); return false; }
    // 6 firmware, 7 ID, 8 baud, 9 return delay, 10 drive mode, 11 mode.
    if (!readExact(id, 6, cfg, 6)) return false;
    if (cfg[1] != id || cfg[2] != 3 || cfg[5] != 3 || (cfg[4] & 0x0C)) {
      fail("id_baud_mode_or_drive_mode", id); return false;
    }
    if (!readExact(id, 60, startup, 1)) return false;
    if (startup[0] & 0x01) { fail("startup_torque_on", id); return false; }
    if (!readExact(id, 98, watchdog, 1)) return false;
    if (watchdog[0] != 0) { fail("watchdog_not_zero", id); return false; }
    if (!readExact(id, 48, limits, 8)) return false;
    highLimit[i] = u32le(limits); lowLimit[i] = u32le(limits + 4);
    if (highLimit[i] > 4095 || lowLimit[i] >= highLimit[i]) {
      fail("position_limits", id); return false;
    }
    Serial.print("# config,id="); Serial.print(id);
    Serial.print(",fw="); Serial.print(cfg[0]);
    Serial.print(",return_delay_us="); Serial.print(2u*cfg[3]);
    Serial.print(",drive_mode="); Serial.print(cfg[4]);
    Serial.print(",min="); Serial.print(lowLimit[i]);
    Serial.print(",max="); Serial.println(highLimit[i]);
  }
  if (!safetyCheck() || !readGroup(profiles, "initial_profile_read") || !readTelemetry()) return false;
  for (size_t i = 0; i < N; ++i) {
    original[i] = u32le(profiles.data[i]);
    const int32_t pos = i32le(telemetry.data[i] + 6);
    // Velocity-based profile: documented raw range 0..32767.  Never
    // modify Goal Position, and keep the original profile for restoration.
    if (original[i] > 32767 || pos < 0 ||
        uint32_t(pos) < lowLimit[i] || uint32_t(pos) > highLimit[i]) {
      fail("initial_profile_or_position_out_of_limits", DXL_IDS[i]); return false;
    }
    // Distinct small nonzero settings, unique for each ID and each phase.
    uint32_t a = 16u + DXL_IDS[i], b = 48u + DXL_IDS[i];
    if (a == original[i]) { const uint32_t tmp = a; a = b; b = tmp; }
    targetA[i] = a; targetB[i] = b;
    Serial.print("# targets,id="); Serial.print(DXL_IDS[i]);
    Serial.print(",original_profile="); Serial.print(original[i]);
    Serial.print(",present="); Serial.print(pos);
    Serial.print(",A="); Serial.print(a); Serial.print(",B="); Serial.println(b);
  }
  return true;
}
void prepareTargets(const uint32_t *targets) {
  for (size_t i = 0; i < N; ++i) {
    expected[i] = targets[i]; putU32LE(writer.data[i], expected[i]);
  }
  // Critical: changed profile bytes invalidate the generated packet and CRC.
  writer.info.is_info_changed = true;
}
bool verifyProfiles() {
  if (!readGroup(profiles, "profile_read")) return false;
  for (size_t i = 0; i < N; ++i)
    if (u32le(profiles.data[i]) != expected[i]) { fail("profile_mismatch", DXL_IDS[i]); return false; }
  return true;
}
// No USB output inside timed acquisition or between write and verification.
Timings runTransaction(const uint32_t *targets, bool restoring) {
  Timings t{-1,-1,-1,-1,-1,0,false,false,false,false};
  invalidate(profiles); invalidate(telemetry); invalidate(torque); invalidate(hw);
  const uint32_t begin = micros();
  uint32_t mark = micros();
  t.preOK = safetyCheck(); t.pre = int32_t(micros() - mark);
  // After the precheck, torque/hw buffers are reserved for POST-check logging.
  invalidate(torque); invalidate(hw);
  if (t.preOK) {
    if (!Serial) fail("usb_disconnected");
    else {
      prepareTargets(targets); // included in batch, excluded from write_us
      dirty = true; // even a reported TX failure may have partially transmitted
      mark = micros();
      t.txOK = dxl.syncWrite(&writer.info);
      t.write = int32_t(micros() - mark);
      if (writer.info.packet.is_completed) t.bytes = writer.info.packet.gen_length;
      if (!t.txOK) fail("sync_write", -1, int32_t(dxl.getLastLibErrCode()));
      else {
        mark = micros(); t.verified = verifyProfiles(); t.verify = int32_t(micros() - mark);
        // No additional instructions after ANY read-back error: late replies may remain.
        if (t.verified) {
          mark = micros(); t.postOK = safetyCheck() && readTelemetry();
          t.post = int32_t(micros() - mark);
          if (t.postOK && restoring) dirty = false;
        }
      }
    }
  }
  t.batch = int32_t(micros() - begin);
  return t;
}
void fieldTiming(int32_t v) { if (v >= 0) Serial.print(v); Serial.print(','); }
void printRows(const char *phase, uint32_t time_ms, uint32_t period, const Timings &t) {
  for (size_t i = 0; i < N; ++i) {
    Serial.print(cycle); Serial.print(','); Serial.print(phase); Serial.print(',');
    Serial.print(time_ms); Serial.print(','); Serial.print(N); Serial.print(',');
    Serial.print(DXL_IDS[i]); Serial.print(','); Serial.print(original[i]); Serial.print(',');
    if (t.write >= 0) Serial.print(expected[i]);
    Serial.print(',');
    if (profiles.valid[i]) Serial.print(u32le(profiles.data[i]));
    Serial.print(',');
    if (profiles.valid[i] && t.write >= 0) Serial.print(u32le(profiles.data[i]) == expected[i] ? 1 : 0);
    Serial.print(',');
    if (telemetry.valid[i]) Serial.print(i32le(telemetry.data[i]+6));
    Serial.print(',');
    if (telemetry.valid[i]) Serial.print(double(i32le(telemetry.data[i]+6))*360.0/4096.0,3);
    Serial.print(',');
    if (telemetry.valid[i]) Serial.print(double(i32le(telemetry.data[i]+2))*0.229,3);
    Serial.print(',');
    if (telemetry.valid[i]) Serial.print(i16le(telemetry.data[i]));
    Serial.print(',');
    if (telemetry.valid[i]) Serial.print(double(u16le(telemetry.data[i]+18))*0.1,1);
    Serial.print(',');
    if (telemetry.valid[i]) Serial.print(telemetry.data[i][20]);
    Serial.print(',');
    if (hw.valid[i]) Serial.print(hw.data[i][0]);
    Serial.print(',');
    if (torque.valid[i]) Serial.print(torque.data[i][0]);
    Serial.print(',');
    fieldTiming(t.write); fieldTiming(t.verify); fieldTiming(t.pre); fieldTiming(t.post); fieldTiming(t.batch);
    if (period) Serial.print(period);
    Serial.print(',');
    if (t.bytes) Serial.print(t.bytes);
    Serial.print(',');
    Serial.print(t.txOK ? 1 : 0); Serial.print(','); Serial.print(t.verified ? 1 : 0); Serial.print(',');
    Serial.print(t.preOK ? 1 : 0); Serial.print(','); Serial.print(t.postOK ? 1 : 0); Serial.print(',');
    Serial.print(fault.field ? "FAIL" : "OK"); Serial.print(',');
    if (fault.field) Serial.print(fault.field);
    Serial.print(',');
    if (fault.id >= 0) Serial.print(fault.id);
    Serial.print(',');
    if (fault.lib >= 0) Serial.print(fault.lib);
    Serial.print(',');
    if (fault.packet >= 0) Serial.print(fault.packet);
    Serial.print(',');
    if (fault.packet >= 0) Serial.print((fault.packet & 0x80) ? 1 : 0);
    Serial.println();
  }
}
// Diagnostic only: inspect the actual serialized buffer, after all timing.
// This does not prove that those bytes appeared on the physical bus.
void printPacket(uint16_t bytes) {
  if (bytes == 0 || bytes > sizeof(writer.packet)) return;
  Serial.print("# first_tx_packet_hex=");
  for (uint16_t i = 0; i < bytes; ++i) {
    if (i) Serial.print(' ');
    if (writer.packet[i] < 16) Serial.print('0');
    Serial.print(writer.packet[i], HEX);
  }
  Serial.println();
}
void stopOnFault() {
  halted = true;
  Serial.print("# HALTED,field="); Serial.print(fault.field ? fault.field : "unknown");
  Serial.print(",id="); Serial.print(fault.id);
  Serial.print(",lib="); Serial.print(fault.lib); Serial.print(",packet="); Serial.println(fault.packet);
  if (dirty) Serial.println("# PROFILE VELOCITY MAY BE CHANGED. Restoration NOT verified. Do not enable torque until saved original profile values are restored and checked.");
  Serial.println("# No more bus traffic. Switch OFF actuator power; do not enable torque. Reset only after inspection.");
}
void setup() {
  Serial.begin(USB_BAUD); // No blocking wait for USB or explicit UART flush.
  dxl.begin(DXL_BAUD); dxl.setPortProtocolVersion(2.0);
  initRead(torque, TORQUE, 1); initRead(hw, HW_ERROR, 1);
  initRead(profiles, PROFILE, 4); initRead(telemetry, TELEMETRY, TELEMETRY_LEN); initWrite();
  delay(500);
}
void loop() {
  static bool announced = false;
  if (halted) { delay(100); return; }
  if (!Serial) {
    if (started) { fail("usb_disconnected"); stopOnFault(); }
    else announced = false;
    delay(10); return;
  }
  if (!started) {
    if (!announced) {
      Serial.println("# Lesson 3.4 v2: Profile Velocity(112), 4 bytes; 5.0 V, 1.0 A, unloaded, torque OFF. Confirm exact IDs. Send r to start once.");
      announced = true;
    }
    if (!Serial.available() || Serial.read() != 'r') { delay(5); return; }
    clearFault();
    if (!preflight()) { stopOnFault(); return; }
    started = true;
    Serial.println("cycle,phase,time_ms,n,id,original_profile,profile_cmd,profile_read,match,position_raw,position_deg,velocity_rpm,current_mA,voltage_V,temp_C,hw_error,torque,write_us,verify_us,safety_pre_us,safety_post_us,batch_us,period_us,packet_bytes,tx_ok,verified,pre_ok,post_ok,status,failed_field,failed_id,lib_error,packet_error,alert");
    return;
  }
  if (havePrevious && uint32_t(micros() - previousStart) < TARGET_PERIOD_US) { delay(1); return; }
  const uint32_t start = micros(), time_ms = millis();
  const uint32_t period = havePrevious ? start - previousStart : 0;
  previousStart = start; havePrevious = true;
  clearFault();
  ++cycle;
  const bool restoring = cycle == WARMUP + MEASURED + 1;
  const char *phase = restoring ? "RESTORE" : cycle <= WARMUP ? "WARMUP" : "MEASURE";
  const uint32_t *targets = restoring ? original : (cycle & 1) ? targetA : targetB;
  const Timings t = runTransaction(targets, restoring);
  printRows(phase, time_ms, period, t);
  if (cycle == 1) printPacket(t.bytes);
  if (fault.field) { stopOnFault(); return; }
  if (restoring) {
    halted = true;
    Serial.println("# COMPLETE: 5 warm-up + 100 measured cycles; original Profile Velocity values restored and verified; torque OFF.");
    Serial.println("# Goal Position was not written. Verify safe goal and profile settings before any future torque activation.");
    Serial.println("# Switch OFF actuator power before changing wiring.");
  }
}
