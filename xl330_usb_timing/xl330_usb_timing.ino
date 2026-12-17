/* Lesson 3.5.1 -- USB-only diagnostic; no DYNAMIXEL access.
 * Leave actuator supply OFF. Open Serial Monitor 115200, send 'r'.
 * 5 warm-up + 100 measured observations, all output after sampling.
 */
#include <Arduino.h>
constexpr unsigned WARMUP=5, COUNT=100;
struct Trial { uint32_t bool_us, lines_us, avail_us; bool ready, lines; int avail; };
Trial trials[COUNT];
bool done=false;
void setup() { Serial.begin(115200); }
void loop() {
  if (done || millis()<500 || !(Serial.dtr() || Serial.rts())) { delay(10); return; }
  if (!Serial.available() || Serial.read()!='r') return;
  for (unsigned i=0;i<WARMUP+COUNT;++i) {
    Trial t{}; uint32_t a=micros();
    t.ready=static_cast<bool>(Serial); t.bool_us=micros()-a;
    a=micros(); t.lines=Serial.dtr() || Serial.rts(); t.lines_us=micros()-a;
    a=micros(); t.avail=Serial.available(); t.avail_us=micros()-a;
    if (i>=WARMUP) trials[i-WARMUP]=t;
    delay(5);
  }
  Serial.println("sample,bool_us,lines_us,available_us,bool_ready,lines_ready,available");
  for (unsigned i=0;i<COUNT;++i) {
    const Trial &t=trials[i];
    Serial.print(i+1); Serial.print(','); Serial.print(t.bool_us); Serial.print(',');
    Serial.print(t.lines_us); Serial.print(','); Serial.print(t.avail_us); Serial.print(',');
    Serial.print(t.ready); Serial.print(','); Serial.print(t.lines); Serial.print(','); Serial.println(t.avail);
  }
  done=true;
}
