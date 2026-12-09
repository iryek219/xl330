// XL330-M288-T qualification on OpenRB-150.
// Connect one unloaded actuator at a time, using a 5 V bench supply.
// Serial Monitor: 115200 baud; newline or CR+LF line ending.
#include <Dynamixel2Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <ctype.h>
#include <string.h>

#define DXL_SERIAL Serial1
#define DEBUG_SERIAL Serial
#define DXL_DIR_PIN -1
#define DXL_POWER_PIN 31

const uint8_t DXL_ID = 1;
const uint32_t DXL_BAUDRATE = 57600;

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);

int32_t printItem(const char *name, uint8_t item)
{
  int32_t value = dxl.readControlTableItem(item, DXL_ID);

  DEBUG_SERIAL.print(name);
  DEBUG_SERIAL.print(": ");
  DEBUG_SERIAL.println(value);
  return value;
}

// Read current (A) and voltage (V) from the operator, not the actuator.
// Call only with torque disabled. "skip" leaves the readings missing in CSV.
void recordBenchReading(const char *label)
{
  DEBUG_SERIAL.print("Enter bench ");
  DEBUG_SERIAL.print(label);
  DEBUG_SERIAL.println(" as current(A) voltage(V), e.g. 0.04 5.0; or skip.");

  char line[64];
  size_t length = 0;
  bool overflow = false;
  while (true)
  {
    if (!DEBUG_SERIAL.available())
    {
      delay(10);
      continue;
    }
    char c = (char)DEBUG_SERIAL.read();
    if (c != '\n' && c != '\r')
    {
      if (length < sizeof(line) - 1)
        line[length++] = c;
      else
        overflow = true;
      continue;
    }
    if (length == 0 && !overflow) continue;
    line[length] = '\0';
    if (!overflow && strcmp(line, "skip") == 0)
    {
      DEBUG_SERIAL.println("Bench reading skipped.");
      return;
    }
    char *endCurrent;
    char *endVoltage;
    float current = strtof(line, &endCurrent);
    float voltage = strtof(endCurrent, &endVoltage);
    bool valid = !overflow && endCurrent != line &&
                 isspace((unsigned char)*endCurrent) &&
                 endVoltage != endCurrent &&
                 isfinite(current) && isfinite(voltage) &&
                 current >= 0.0f && voltage >= 0.0f;
    while (isspace((unsigned char)*endVoltage)) ++endVoltage;
    if (valid && *endVoltage == '\0')
    {
      DEBUG_SERIAL.print(label);
      DEBUG_SERIAL.print(": ");
      DEBUG_SERIAL.print(current, 3);
      DEBUG_SERIAL.print(" at ");
      DEBUG_SERIAL.print(voltage, 2);
      DEBUG_SERIAL.println("V");
      return;
    }
    DEBUG_SERIAL.println("Invalid reading. Enter two numbers or skip.");
    length = 0;
    overflow = false;
  }
}

bool disableTorque()
{
  if (dxl.torqueOff(DXL_ID)) return true;
  DEBUG_SERIAL.println("ERROR: Torque disable FAILED; switching off DXL power.");
  digitalWrite(DXL_POWER_PIN, LOW);
  return false;
}

bool configurePositionControl()
{
  if (!disableTorque()) return false;
  if (!dxl.setOperatingMode(DXL_ID, OP_POSITION) ||
      !dxl.writeControlTableItem(ControlTableItem::PROFILE_VELOCITY, DXL_ID, 5) ||
      !dxl.writeControlTableItem(ControlTableItem::PROFILE_ACCELERATION, DXL_ID, 5) ||
      !dxl.torqueOn(DXL_ID))
  {
    DEBUG_SERIAL.println("ERROR: Position control configuration FAILED.");
    disableTorque();
    return false;
  }
  delay(500);
  return true;
}

bool validInitialPosition(float initial)
{
  // Leave room for +/-10 degrees within the 0..4095 single-turn range.
  return isfinite(initial) && initial >= 10.0f && initial <= 349.9f;
}

bool runInspection()
{
  DEBUG_SERIAL.println("\nXL330 inspection");
  DEBUG_SERIAL.println("============");
  if (!dxl.ping(DXL_ID))
  {
    DEBUG_SERIAL.println("Communication: FAILED");
    DEBUG_SERIAL.println("ERROR: Actuator not found.");
    digitalWrite(DXL_POWER_PIN, LOW);
    return false;
  }
  DEBUG_SERIAL.println("Communication: OK");
  int32_t model = printItem("Model number", ControlTableItem::MODEL_NUMBER);
  printItem("Firmware version", ControlTableItem::FIRMWARE_VERSION);
  int32_t mode = printItem("Operating mode", ControlTableItem::OPERATING_MODE);
  int32_t torque = printItem("Torque enable", ControlTableItem::TORQUE_ENABLE);
  printItem("Present position", ControlTableItem::PRESENT_POSITION);
  printItem("Present velocity", ControlTableItem::PRESENT_VELOCITY);
  printItem("Present current", ControlTableItem::PRESENT_CURRENT);
  int32_t voltage = printItem("Input voltage", ControlTableItem::PRESENT_INPUT_VOLTAGE);
  printItem("Temperature", ControlTableItem::PRESENT_TEMPERATURE);
  int32_t error = printItem("Hardware error", ControlTableItem::HARDWARE_ERROR_STATUS);

  if (model != 1200 || mode != 3 || torque != 0 || error != 0 ||
      voltage < 37 || voltage > 60)
  {
    DEBUG_SERIAL.println("ERROR: Inspection FAILED; check model, mode, torque, voltage and hardware status.");
    if (model == 1200) disableTorque();
    digitalWrite(DXL_POWER_PIN, LOW);
    return false;
  }
  return true;
}

bool moveAndCheck(float target)
{
  DEBUG_SERIAL.print("\nTarget: ");
  DEBUG_SERIAL.print(target);
  DEBUG_SERIAL.println(" degrees");

  if (!dxl.setGoalPosition(DXL_ID, target, UNIT_DEGREE))
  {
    DEBUG_SERIAL.println("ERROR: Goal position command failed.");
    return false;
  }

  // Wait up to 5 seconds for the target.
  unsigned long start = millis();
  float actual = 0;

  while (millis() - start < 5000)
  {
    actual = dxl.getPresentPosition(DXL_ID, UNIT_DEGREE);

    DEBUG_SERIAL.print("Actual: ");
    DEBUG_SERIAL.println(actual);

    if (abs(target - actual) < 1.0)
    {
      DEBUG_SERIAL.println("Target reached.");
      return true;
    }

    delay(200);
  }

  DEBUG_SERIAL.println("WARNING: Target not reached within timeout.");
  return false;
}

bool runMovementTest()
{
  DEBUG_SERIAL.println("\nXL330 movement test");
  DEBUG_SERIAL.println("===================");
  if (!dxl.ping(DXL_ID))
  {
    DEBUG_SERIAL.println("ERROR: Movement test FAILED: actuator not found.");
    disableTorque();
    return false;
  }
  float initial = dxl.getPresentPosition(DXL_ID, UNIT_DEGREE);
  DEBUG_SERIAL.print("Initial position: ");
  DEBUG_SERIAL.println(initial);
  if (!validInitialPosition(initial))
  {
    DEBUG_SERIAL.println("ERROR: Movement test FAILED: initial position too close to limit or invalid.");
    disableTorque();
    return false;
  }
  if (!configurePositionControl()) return false;

  bool ok = moveAndCheck(initial + 10.0f);
  if (ok) ok = moveAndCheck(initial - 10.0f);
  if (ok) ok = moveAndCheck(initial);
  bool torqueOff = disableTorque();
  ok = ok && torqueOff;
  DEBUG_SERIAL.println(ok ? "\nMovement test completed." : "\nMovement test FAILED.");
  if (torqueOff) DEBUG_SERIAL.println("Torque disabled.");
  return ok;
}

bool moveAndMonitor(float target)
{
  DEBUG_SERIAL.print("\nTarget: ");
  DEBUG_SERIAL.println(target);

  if (!dxl.setGoalPosition(DXL_ID, target, UNIT_DEGREE))
  {
    DEBUG_SERIAL.println("ERROR: Goal command failed.");
    return false;
  }

  DEBUG_SERIAL.println(
      "Time(ms),Position(deg),Current(mA),Voltage(V),Temp(C),HW_Error");

  unsigned long start = millis();

  while (millis() - start < 5000)
  {
    float position = dxl.getPresentPosition(
        DXL_ID, UNIT_DEGREE);

    int32_t current = dxl.readControlTableItem(
        ControlTableItem::PRESENT_CURRENT, DXL_ID);

    int32_t voltage = dxl.readControlTableItem(
        ControlTableItem::PRESENT_INPUT_VOLTAGE, DXL_ID);

    int32_t temperature = dxl.readControlTableItem(
        ControlTableItem::PRESENT_TEMPERATURE, DXL_ID);

    int32_t error = dxl.readControlTableItem(
        ControlTableItem::HARDWARE_ERROR_STATUS, DXL_ID);

    DEBUG_SERIAL.print(millis() - start);
    DEBUG_SERIAL.print(",");
    DEBUG_SERIAL.print(position);
    DEBUG_SERIAL.print(",");
    DEBUG_SERIAL.print(current);
    DEBUG_SERIAL.print(",");
    DEBUG_SERIAL.print(voltage * 0.1f);
    DEBUG_SERIAL.print(",");
    DEBUG_SERIAL.print(temperature);
    DEBUG_SERIAL.print(",");
    DEBUG_SERIAL.println(error);

    if (error != 0)
    {
      DEBUG_SERIAL.println("ERROR: Hardware error detected!");
      return false;
    }

    if (fabs(target - position) < 1.0)
    {
      DEBUG_SERIAL.println("Target reached.");
      return true;
    }

    delay(200);
  }

  DEBUG_SERIAL.println("WARNING: Movement timeout.");
  return false;
}

bool runPowerTest()
{
  DEBUG_SERIAL.println("\nXL330 power test");
  DEBUG_SERIAL.println("=================");
  if (!dxl.ping(DXL_ID))
  {
    DEBUG_SERIAL.println("ERROR: Power test FAILED: actuator not found.");
    disableTorque();
    return false;
  }
  // The preceding movement test has already disabled torque.
  recordBenchReading("Idle Current");
  float initial = dxl.getPresentPosition(DXL_ID, UNIT_DEGREE);
  DEBUG_SERIAL.print("\nInitial position: ");
  DEBUG_SERIAL.println(initial);
  if (!validInitialPosition(initial))
  {
    DEBUG_SERIAL.println("ERROR: Initial position too close to limit or invalid.");
    disableTorque();
    DEBUG_SERIAL.println("POWER TEST FAILED.");
    return false;
  }
  if (!configurePositionControl())
  {
    DEBUG_SERIAL.println("POWER TEST FAILED.");
    return false;
  }
  bool ok = moveAndMonitor(initial + 10.0f);
  if (ok) ok = moveAndMonitor(initial - 10.0f);
  if (ok) ok = moveAndMonitor(initial);
  bool torqueOff = disableTorque();
  if (torqueOff)
  {
    DEBUG_SERIAL.println("\nTorque disabled.");
    recordBenchReading("Max Current");
  }
  ok = ok && torqueOff;
  DEBUG_SERIAL.println(ok ? "POWER TEST PASSED." : "POWER TEST FAILED.");
  return ok;
}

void setup()
{
  DEBUG_SERIAL.begin(115200);
  unsigned long t0 = millis();
  while (!DEBUG_SERIAL && millis() - t0 < 10000) { }

  pinMode(DXL_POWER_PIN, OUTPUT);
  digitalWrite(DXL_POWER_PIN, HIGH);
  delay(500);
  dxl.begin(DXL_BAUDRATE);
  dxl.setPortProtocolVersion(2.0);

  if (!runInspection()) return;
  if (!runMovementTest()) return;
  delay(500);
  runPowerTest();
}

void loop()
{
  // Run once per reset.
}
