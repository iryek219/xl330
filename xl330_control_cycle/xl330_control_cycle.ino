/* Micro Duck Lesson 3.5 -- combined feedback and command cycle.
 * OpenRB-150, XL330-M288-T, 1 Mbps, Protocol 2.0, 5 V / 1 A, VIN(DXL).
 * Free unloaded shafts; single bus master; no torque or EEPROM writes.
 * Edit IDs to exactly the connected devices. Send r once; s to stop.
 * FULL_CHECKS=true: safety pre/post + read-back every cycle, outside core timer.
 * FULL_CHECKS=false: pre/post run checks only, final command read-back;
 *   no USB printing during run. ONLY for isolated torque-disabled bench.
 * On any bus error/disconnect: stop bus traffic; power off; no auto-retry.
 * No Goal Position writes. Restore original Profile Velocity on clean finish.
 */
#include <Arduino.h>
#include <Dynamixel2Arduino.h>
#include <string.h>

constexpr uint8_t DXL_IDS[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18}; // Start with TWO; edit for 8, 12, 18.
constexpr size_t N = sizeof(DXL_IDS) / sizeof(DXL_IDS[0]);
static_assert(N == 2 || N == 8 || N == 12 || N == 18, "Use a benchmark count");
constexpr uint32_t DXL_BAUD = 1000000, USB_BAUD = 115200;
constexpr uint32_t TIMEOUT_MS = 30, TARGET_PERIOD_US = 200000;
// Stage A: true, 200000, 100. Stage B: false, 200000, 100.
// Stage C: false, 20000, 500. Recompile and run each separately.
constexpr bool FULL_CHECKS = true;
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
ReadGroup torque{}, hw{}, profiles{}, telemetry{}, feedback{};
WriteGroup writer{};
uint32_t original[N], expected[N], lowLimit[N], highLimit[N];
bool halted = false, dirty = false;

struct Fault {
  const char *field;
  int16_t id;
  int32_t lib;
  int16_t packet;
};
Fault fault{};

int32_t referencePosition[N];
void fail(const char *field, int16_t id = -1, int32_t lib = -1, int16_t packet = -1);
void initRead(ReadGroup &g, uint16_t address, uint16_t length);
void invalidate(ReadGroup &g);
bool readGroup(ReadGroup &g, const char *field);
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
// payload lengths. Poison/range/equality checks detect some malformed payloads,
// not every possible truncated reply.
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
    if (cfg[1] != id || cfg[2] != 3 || cfg[3] != 250 || cfg[5] != 3 || cfg[4] != 0) {
      fail("id_baud_delay_mode_or_drive_mode", id); return false;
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
    // Reference position for the simulated control policy.
    referencePosition[i] = pos;
    Serial.print("# targets,id="); Serial.print(DXL_IDS[i]);
    Serial.print(",original_profile="); Serial.print(original[i]);
    Serial.print(",present="); Serial.println(pos);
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
// The bus returns raw actuator coordinates, not calibrated robot joint angles.
struct JointState {
  uint8_t id;
  int16_t current_mA;
  int32_t velocity_raw, position_raw;
  float q_rad, dq_rad_s;
  uint32_t feedback_end_us; // common host acquisition-end timestamp, not device sample time
  bool valid;
};
JointState joints[N]{};
uint32_t commands[N];
constexpr uint32_t NA = UINT32_MAX;
constexpr size_t TOTAL = WARMUP + MEASURED;
struct CycleRecord {
  uint32_t release, start, finish, pre, read, policy, write, post, log, skipped;
};
CycleRecord records[TOTAL];
void runCycle(CycleRecord &r, uint32_t index, uint32_t epoch, uint32_t release);
static_assert(sizeof(records) <= 21000, "Timing buffer too large for OpenRB SRAM");
static_assert(TARGET_PERIOD_US == 200000 || TARGET_PERIOD_US == 20000, "Use defined test periods");
static_assert(!FULL_CHECKS || TARGET_PERIOD_US == 200000, "Full safety suite does not fit 50 Hz");

bool usbHostReady() { return Serial.dtr() || Serial.rts(); }
bool hostOK() {
  if (!usbHostReady()) { fail("usb_disconnected"); return false; }
  // Bounded: inspect at most one received byte per call. Send s for stop.
  if (Serial.available() && Serial.read() == 's') { fail("operator_stop"); return false; }
  return true;
}
bool decodeFeedback(uint32_t end_us) {
  for (size_t i=0; i<N; ++i) {
    const uint8_t *p=feedback.data[i];
    const int32_t pos=i32le(p+6);
    if (pos < 0 || uint32_t(pos)<lowLimit[i] || uint32_t(pos)>highLimit[i]) {
      fail("feedback_position_range", DXL_IDS[i]); return false;
    }
    JointState &s=joints[i];
    s.id=DXL_IDS[i]; s.current_mA=i16le(p); s.velocity_raw=i32le(p+2);
    s.position_raw=pos; s.q_rad=float(pos)*(6.28318530718f/4096.0f);
    s.dq_rad_s=float(s.velocity_raw)*(0.229f*6.28318530718f/60.0f);
    s.feedback_end_us=end_us; s.valid=true;
  }
  return true;
}
// Deterministic simulated policy: alternate small reference offsets and
// compute a bounded profile-speed setting from the position error.
// Not a position/velocity controller of the motor; torque is OFF.
void computePolicy(uint32_t index) {
  for (size_t i=0;i<N;++i) {
    const int32_t ref=referencePosition[i]+((index&1) ? -64 : 64);
    const int32_t e=ref-joints[i].position_raw;
    const uint32_t magnitude=uint32_t(e<0 ? -e : e);
    uint32_t correction=magnitude/16u;
    if (correction>8) correction=8;
    commands[i]=16u+DXL_IDS[i]+((index&1) ? 32u : 0u)+correction;
  }
  prepareTargets(commands); // updates little-endian buffers and packet cache flag
}
void printJoints(uint32_t index, bool checked) {
  // Comment-prefixed raw joint rows keep cycle CSV one row per cycle.
  for (size_t i=0;i<N;++i) {
    const JointState &s=joints[i];
    if (!s.valid) continue;
    Serial.print("# joint,"); Serial.print(index+1); Serial.print(',');
    Serial.print(s.id); Serial.print(','); Serial.print(s.position_raw); Serial.print(',');
    Serial.print(s.velocity_raw); Serial.print(','); Serial.print(s.current_mA); Serial.print(',');
    Serial.print(s.q_rad,6); Serial.print(','); Serial.print(s.dq_rad_s,6); Serial.print(',');
    Serial.print(commands[i]); Serial.print(','); Serial.print(s.feedback_end_us);
    Serial.print(','); if (checked) Serial.print(u32le(profiles.data[i]));
    Serial.print(','); if (checked) Serial.print(torque.data[i][0]);
    Serial.print(','); if (checked) Serial.print(hw.data[i][0]);
    Serial.print(','); if (checked) Serial.print(float(u16le(telemetry.data[i]+18))*0.1f,1);
    Serial.print(','); if (checked) Serial.print(telemetry.data[i][20]);
    Serial.println();
  }
}
void runCycle(CycleRecord &r, uint32_t index, uint32_t epoch, uint32_t release) {
  r=CycleRecord{release-epoch,0,0,NA,NA,NA,NA,NA,0,0};
  r.start=micros()-epoch;
  for (size_t i=0;i<N;++i) joints[i].valid=false;
  if (hostOK()) {
    uint32_t mark=micros();
    if (FULL_CHECKS) { safetyCheck(); r.pre=micros()-mark; }
    if (!fault.field) {
      mark=micros();
      const bool ok=readGroup(feedback,"feedback_read");
      const uint32_t end=micros(); r.read=end-mark;
      if (ok) {
        mark=micros();
        if (decodeFeedback(end)) computePolicy(index);
        r.policy=micros()-mark;
        if (!fault.field && hostOK()) {
          dirty=true;
          mark=micros();
          const bool tx=dxl.syncWrite(&writer.info); r.write=micros()-mark;
          if (!tx) fail("sync_write",-1,int32_t(dxl.getLastLibErrCode()));
          if (!fault.field && FULL_CHECKS && hostOK()) {
            mark=micros();
            if (verifyProfiles() && safetyCheck()) readTelemetry();
            r.post=micros()-mark;
          }
        }
      }
    }
  }
  r.finish=micros()-epoch;
}
// Print after acquisition. NA denotes not attempted, not a zero duration.
void csvTime(uint32_t t) { if(t!=NA) Serial.print(t); Serial.print(','); }
void dumpRecords(size_t count) {
  Serial.println("cycle,phase,n,target_period_us,release_us,start_us,finish_us,pre_us,read_us,policy_us,write_us,post_us,log_us,skipped_after,period_us,comm_us,execution_us,lateness_us,response_us,deadline_miss");
  for (size_t i=0;i<count;++i) {
    const CycleRecord &r=records[i];
    Serial.print(i+1); Serial.print(','); Serial.print(i<WARMUP?"WARMUP":"MEASURE"); Serial.print(',');
    csvTime(N); csvTime(TARGET_PERIOD_US); csvTime(r.release); csvTime(r.start); csvTime(r.finish);
    csvTime(r.pre); csvTime(r.read); csvTime(r.policy); csvTime(r.write); csvTime(r.post);
    csvTime(r.log); csvTime(r.skipped); csvTime(i?r.start-records[i-1].start:NA);
    csvTime(r.read!=NA && r.write!=NA ? r.read+r.write : NA);
    csvTime(r.finish-r.start); csvTime(r.start-r.release); csvTime(r.finish-r.release);
    Serial.println((r.finish-r.release)>TARGET_PERIOD_US ? 1 : 0);
  }
}
void reportFault() {
  Serial.print("# HALTED,field="); Serial.print(fault.field?fault.field:"unknown");
  Serial.print(",id="); Serial.print(fault.id); Serial.print(",lib="); Serial.print(fault.lib);
  Serial.print(",packet="); Serial.println(fault.packet);
  if (dirty) Serial.println("# Original profile restoration NOT verified. Do not enable torque.");
  Serial.println("# No more bus traffic. Switch OFF actuator power before inspection/reset.");
}
void benchmark() {
  clearFault();
  if (!hostOK() || !preflight() || !hostOK()) { reportFault(); return; }
  Serial.print("# full_checks="); Serial.print(FULL_CHECKS);
  Serial.print(",period_us="); Serial.print(TARGET_PERIOD_US); Serial.print(",measured="); Serial.println(MEASURED);
  Serial.println("# joint,cycle,id,position_raw,velocity_raw,current_mA,q_rad,dq_rad_s,profile_cmd,feedback_end_micros,profile_read,torque_post,hw_post,voltage_post_V,temp_post_C");
  // Preflight prints may take time. Start the schedule only after setup output.
  const uint32_t epoch=micros();
  uint32_t next=epoch;
  size_t count=0;
  bool finalVerified=false;
  for (size_t i=0;i<TOTAL;++i) {
    // Absolute release times; no drift from delay(period) or start+period.
    while (int32_t(micros()-next)<0) {
      if (!hostOK()) break;
      // Sleep only while well away from the deadline; spin near release.
      if (int32_t(next-micros())>2000) delay(1);
    }
    if (fault.field || !hostOK()) break;
    // If scheduler itself was stalled, discard fully elapsed release slots.
    const uint32_t late=micros()-next;
    if (late>=TARGET_PERIOD_US) {
      const uint32_t missed=late/TARGET_PERIOD_US;
      if (count) records[count-1].skipped+=missed;
      next+=missed*TARGET_PERIOD_US;
    }
    CycleRecord &r=records[i];
    runCycle(r,i,epoch,next); ++count;
    if (fault.field) break;
    if (FULL_CHECKS) {
      const uint32_t t=micros(); printJoints(i,true); r.log=micros()-t;
    }
    next+=TARGET_PERIOD_US;
    // Skip expired releases, not an immediate catch-up burst. Do not count
    // slots after the final planned sample (there is no next cycle).
    if (i+1<TOTAL) {
      const uint32_t now=micros();
      if (int32_t(now-next)>0) {
        r.skipped=(now-next-1u)/TARGET_PERIOD_US+1u;
        next+=r.skipped*TARGET_PERIOD_US;
      }
    }
  }
  // No more scheduled cycles. On a communication fault, do NOT send cleanup
  // traffic (late replies may still be present). On healthy completion verify
  // the last command, check safety, restore, then verify the original values.
  if (!fault.field && count==TOTAL && hostOK()) {
    if (verifyProfiles() && safetyCheck() && readTelemetry() && hostOK()) {
      finalVerified=true;
      prepareTargets(original);
      if (!dxl.syncWrite(&writer.info)) fail("restore_write",-1,int32_t(dxl.getLastLibErrCode()));
      else if (verifyProfiles() && safetyCheck() && readTelemetry()) dirty=false;
    }
  }
  // Output may block, but no scheduled bus work remains.
  if (!FULL_CHECKS && count && !fault.field) printJoints(count-1,false);
  dumpRecords(count);
  Serial.print("# final_command_verified="); Serial.println(finalVerified);
  if (fault.field || dirty || count!=TOTAL) reportFault();
  else Serial.println("# COMPLETE: original Profile Velocity restored and verified, torque OFF. No Goal Position or EEPROM writes.");
  Serial.println("# Switch OFF actuator power before changing wiring; verify safe goals/profiles before any future torque activation.");
}
void setup() {
  Serial.begin(USB_BAUD); dxl.begin(DXL_BAUD); dxl.setPortProtocolVersion(2.0);
  initRead(torque,TORQUE,1); initRead(hw,HW_ERROR,1); initRead(profiles,PROFILE,4);
  initRead(telemetry,TELEMETRY,TELEMETRY_LEN); initRead(feedback,TELEMETRY,10); initWrite();
  delay(500);
}
void loop() {
  static bool announced=false;
  if (halted) { delay(100); return; }
  if (!usbHostReady()) { announced=false; delay(10); return; }
  if (!announced) {
    Serial.println("# Lesson 3.5: confirm exact IDs, 5 V / 1 A, unloaded, torque OFF, one master. Send r once; s aborts without restoration.");
    announced=true;
  }
  if (Serial.available() && Serial.read()=='r') { benchmark(); halted=true; }
  else delay(1);
}
