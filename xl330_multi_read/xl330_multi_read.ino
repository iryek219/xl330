// XL330-M288-T: sequential multi-actuator telemetry on OpenRB-150.
// Serial Monitor: 115200. Connect IDs 1 and 2, with power OFF when wiring.
// No goal commands, torque-on commands, or EEPROM writes are issued.
#include <Arduino.h>
#include <Dynamixel2Arduino.h>

#define DEBUG_SERIAL Serial
#define DXL_SERIAL Serial1
constexpr int DXL_DIR_PIN = -1;
constexpr int DXL_POWER_PIN = 31;
constexpr uint32_t DXL_BAUDRATE = 57600;
constexpr uint16_t XL330_MODEL = 1200;
constexpr uint8_t IDS[] = {1, 2};
constexpr size_t COUNT = sizeof(IDS) / sizeof(IDS[0]);
constexpr uint32_t PERIOD_MS = 200;
constexpr uint32_t READ_TIMEOUT_MS = 50;

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);

struct ActuatorState {
  int32_t position = 0;
  int32_t velocity = 0;
  int32_t current = 0;
  int32_t voltage = 0;
  int32_t temperature = 0;
  int32_t hardwareError = 0;
  int32_t torque = 0;
  uint32_t readUs = 0;
  bool valid = false;
  const char* failedField = "";
  uint8_t libError = 0;
  uint8_t packetError = 0;
  bool alert = false;
};

// Explicit declarations also keep Arduino's prototype generator happy.
bool readItem(uint8_t id, uint8_t item, const char* name,
              int32_t& value, ActuatorState& s);
ActuatorState readState(uint8_t id);
void printState(uint32_t cycle, uint32_t timestamp, uint8_t id,
                const ActuatorState& s, uint32_t batchUs, uint32_t periodUs);
bool prepareActuator(uint8_t id);

bool ready = false;
uint32_t cycleNumber = 0;
uint32_t previousStartUs = 0;

bool readItem(uint8_t id, uint8_t item, const char* name,
              int32_t& value, ActuatorState& s) {
  value = dxl.readControlTableItem(item, id, READ_TIMEOUT_MS);
  // Zero can be a valid register value. Check communication status separately.
  s.libError = static_cast<uint8_t>(dxl.getLastLibErrCode());
  // Do not use a potentially stale status packet after a transport failure.
  s.packetError = s.libError == 0 ? dxl.getLastStatusPacketError() : 0;
  s.alert = s.alert || ((s.packetError & 0x80) != 0);
  // Protocol 2.0: bit 7 is a hardware alert, bits 0..6 are instruction errors.
  if (s.libError != 0 || (s.packetError & 0x7F) != 0) {
    s.failedField = name;
    return false;
  }
  return true;
}

ActuatorState readState(uint8_t id) {
  ActuatorState s;
  uint32_t start = micros();
  s.valid =
    readItem(id, ControlTableItem::PRESENT_POSITION, "position", s.position, s) &&
    readItem(id, ControlTableItem::PRESENT_VELOCITY, "velocity", s.velocity, s) &&
    readItem(id, ControlTableItem::PRESENT_CURRENT, "current", s.current, s) &&
    readItem(id, ControlTableItem::PRESENT_INPUT_VOLTAGE, "voltage", s.voltage, s) &&
    readItem(id, ControlTableItem::PRESENT_TEMPERATURE, "temperature", s.temperature, s) &&
    readItem(id, ControlTableItem::HARDWARE_ERROR_STATUS, "hardware_error", s.hardwareError, s) &&
    readItem(id, ControlTableItem::TORQUE_ENABLE, "torque_enable", s.torque, s);
  s.readUs = micros() - start;
  return s;
}

void printState(uint32_t cycle, uint32_t timestamp, uint8_t id,
                const ActuatorState& s, uint32_t batchUs, uint32_t periodUs) {
  DEBUG_SERIAL.print(cycle); DEBUG_SERIAL.print(',');
  DEBUG_SERIAL.print(timestamp); DEBUG_SERIAL.print(',');
  DEBUG_SERIAL.print(id); DEBUG_SERIAL.print(',');
  if (s.valid) {
    DEBUG_SERIAL.print(s.position); DEBUG_SERIAL.print(',');
    DEBUG_SERIAL.print(s.position * (360.0f / 4096.0f), 3); DEBUG_SERIAL.print(',');
    DEBUG_SERIAL.print(s.velocity * 0.229f, 3); DEBUG_SERIAL.print(',');
    DEBUG_SERIAL.print(static_cast<int16_t>(s.current)); DEBUG_SERIAL.print(',');
    DEBUG_SERIAL.print(static_cast<uint16_t>(s.voltage) * 0.1f, 1); DEBUG_SERIAL.print(',');
    DEBUG_SERIAL.print(static_cast<uint8_t>(s.temperature)); DEBUG_SERIAL.print(',');
    DEBUG_SERIAL.print(static_cast<uint8_t>(s.hardwareError)); DEBUG_SERIAL.print(',');
    DEBUG_SERIAL.print(s.torque); DEBUG_SERIAL.print(',');
  } else {
    // Suppress the entire incomplete state; never publish fabricated zeros.
    for (int i = 0; i < 8; ++i) DEBUG_SERIAL.print(',');
  }
  DEBUG_SERIAL.print(s.readUs); DEBUG_SERIAL.print(',');
  DEBUG_SERIAL.print(batchUs); DEBUG_SERIAL.print(',');
  if (cycle != 0) DEBUG_SERIAL.print(periodUs);
  DEBUG_SERIAL.print(',');
  if (!s.valid) DEBUG_SERIAL.print("READ_ERROR");
  else if (s.torque != 0) DEBUG_SERIAL.print("TORQUE_ON");
  else if (s.hardwareError != 0 || s.alert) DEBUG_SERIAL.print("HW_ALERT");
  else DEBUG_SERIAL.print("OK");
  DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(s.failedField);
  DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(s.libError);
  DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(s.packetError);
  DEBUG_SERIAL.print(','); DEBUG_SERIAL.println(s.alert ? 1 : 0);
}

bool prepareActuator(uint8_t id) {
  if (!dxl.ping(id) || dxl.getModelNumber(id) != XL330_MODEL) {
    DEBUG_SERIAL.print("# Missing or unexpected model at ID ");
    DEBUG_SERIAL.println(id);
    return false;
  }
  ActuatorState s;
  int32_t torque;
  if (!readItem(id, ControlTableItem::TORQUE_ENABLE, "torque_enable", torque, s)) {
    DEBUG_SERIAL.print("# Cannot verify initial torque at ID ");
    DEBUG_SERIAL.println(id);
    return false;
  }
  if (torque != 0) {
    if (!dxl.torqueOff(id) ||
        !readItem(id, ControlTableItem::TORQUE_ENABLE, "torque_enable", torque, s) ||
        torque != 0) {
      DEBUG_SERIAL.print("# Cannot disable torque at ID ");
      DEBUG_SERIAL.println(id);
      return false;
    }
  }
  DEBUG_SERIAL.print("# ID "); DEBUG_SERIAL.print(id);
  DEBUG_SERIAL.println(": model 1200, torque disabled");
  return true;
}

void setup() {
  DEBUG_SERIAL.begin(115200);
  uint32_t start = millis();
  while (!DEBUG_SERIAL && millis() - start < 10000) {}
  pinMode(DXL_POWER_PIN, OUTPUT);
  digitalWrite(DXL_POWER_PIN, HIGH);
  delay(500);
  dxl.begin(DXL_BAUDRATE);
  dxl.setPortProtocolVersion(2.0);
  DEBUG_SERIAL.println("# XL330 sequential state monitor");
  bool ok = true;
  for (size_t i = 0; i < COUNT; ++i) {
    if (!prepareActuator(IDS[i])) ok = false;
  }
  if (!ok) {
    DEBUG_SERIAL.println("# ABORT: startup verification failed. Check wiring/power, then reset.");
    return;
  }
  DEBUG_SERIAL.println("cycle,time_ms,id,position_raw,position_deg,velocity_rpm,current_mA,voltage_V,temp_C,hw_error,torque,read_us,batch_us,period_us,status,failed_field,lib_error,packet_error,alert");
  ready = true;
}

void loop() {
  if (!ready) { delay(100); return; }
  uint32_t startUs = micros();
  uint32_t startMs = millis();
  uint32_t periodUs = startUs - previousStartUs;
  previousStartUs = startUs;
  ActuatorState states[COUNT];
  uint32_t timestamps[COUNT];
  // Acquire all states before printing; exclude USB output from batch timing.
  for (size_t i = 0; i < COUNT; ++i) {
    timestamps[i] = millis();
    states[i] = readState(IDS[i]);
  }
  uint32_t batchUs = micros() - startUs;
  bool unexpectedTorque = false;
  for (size_t i = 0; i < COUNT; ++i) {
    printState(cycleNumber, timestamps[i], IDS[i], states[i], batchUs, periodUs);
    if (states[i].valid && states[i].torque != 0) unexpectedTorque = true;
  }
  ++cycleNumber;
  if (unexpectedTorque) {
    for (size_t i = 0; i < COUNT; ++i) dxl.torqueOff(IDS[i]);
    DEBUG_SERIAL.println("# ABORT: unexpected torque enabled. Torque-off attempted; switch off supply and investigate.");
    ready = false;
    return;
  }
  uint32_t elapsedMs = millis() - startMs;
  if (elapsedMs < PERIOD_MS) delay(PERIOD_MS - elapsedMs);
}
