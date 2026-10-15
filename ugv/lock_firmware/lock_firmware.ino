// Lock bar drive: two TR8x2 axes, ESP32 + 2x TMC2209. The same words over USB serial and over WiFi (UDP):
//   home | close | open | stop | a <mm> | b <mm> | v <mm/s> | acc <mm/s2> | ?
// Libraries: FastAccelStepper (+ TMCStepper if the drivers are configured over UART).
// At boot the board prints its WiFi address on the serial monitor; the carrier's lock node sends to it.

#include <FastAccelStepper.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "wifi_secrets.h"                   // WIFI_SSID and WIFI_PASS: your copy of wifi_secrets.example.h, never committed

// ---------------- configuration ----------------
const int   UDP_PORT  = 4210;

const int PIN_STEP[2] = {16, 18}, PIN_DIR[2] = {17, 19}, PIN_END[2] = {22, 23};
const int PIN_EN = 21;                         // shared, active low
const bool INVERT[2] = {false, true};          // flip if a bar runs the wrong way
const bool ENDSTOPS_PRESENT = false;           // without them, home only zeroes the counters

const float STEPS_PER_MM = 1600.0;             // 200 steps * 16 microsteps / 2 mm lead
const float SPEED_MM_S   = 12.0;
const float ACCEL_MM_S2  = 300.0;
const float HOME_MM_S    = 4.0;
const float STROKE_MM    = 150.0;              // open -> closed travel per bar, set after measuring
// ------------------------------------------------

FastAccelStepperEngine engine;
FastAccelStepper *axis[2];
WiFiUDP udp;

static void enable(bool on)       { digitalWrite(PIN_EN, on ? LOW : HIGH); }
static void setSpeed(float mm_s)  { for (auto s : axis) s->setSpeedInHz((uint32_t)(mm_s * STEPS_PER_MM)); }
static void setAccel(float mm_s2) { for (auto s : axis) s->setAcceleration((int32_t)(mm_s2 * STEPS_PER_MM)); }
static void moveTo(int i, float mm) { enable(true); axis[i]->moveTo((int32_t)(mm * STEPS_PER_MM)); }

static void home() {
  enable(true);
  if (!ENDSTOPS_PRESENT) { for (auto s : axis) s->setCurrentPosition(0); return; }
  setSpeed(HOME_MM_S);
  for (auto s : axis) s->runBackward();
  for (bool done = false; !done; delay(1)) {
    done = true;
    for (int i = 0; i < 2; i++)
      if (digitalRead(PIN_END[i]) == LOW) axis[i]->forceStopAndNewPosition(0); else done = false;
  }
  setSpeed(SPEED_MM_S);
}

// one parser for both links; every command answers with one line
static String handle(String line) {
  line.trim();
  int sp = line.indexOf(' ');
  String cmd = sp < 0 ? line : line.substring(0, sp);
  float val  = sp < 0 ? 0 : line.substring(sp + 1).toFloat();
  if      (cmd == "home")  { home(); return "homed"; }
  else if (cmd == "close") { moveTo(0, STROKE_MM); moveTo(1, STROKE_MM); return "closing"; }
  else if (cmd == "open")  { moveTo(0, 0); moveTo(1, 0); return "opening"; }
  else if (cmd == "stop")  { for (auto s : axis) s->forceStop(); enable(false); return "stopped"; }
  else if (cmd == "a")     { moveTo(0, val); return "moving"; }
  else if (cmd == "b")     { moveTo(1, val); return "moving"; }
  else if (cmd == "v")     { setSpeed(val); return "speed " + String(val, 1) + " mm/s"; }
  else if (cmd == "acc")   { setAccel(val); return "accel " + String(val, 0) + " mm/s2"; }
  else if (cmd == "?")     return "A " + String(axis[0]->getCurrentPosition() / STEPS_PER_MM, 1) + " mm  B "
                                + String(axis[1]->getCurrentPosition() / STEPS_PER_MM, 1) + " mm  "
                                + ((axis[0]->isRunning() || axis[1]->isRunning()) ? "moving" : "idle");
  return "unknown command";
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_EN, OUTPUT); enable(false);
  engine.init();
  for (int i = 0; i < 2; i++) {
    pinMode(PIN_END[i], INPUT_PULLUP);
    axis[i] = engine.stepperConnectToPin(PIN_STEP[i]);
    axis[i]->setDirectionPin(PIN_DIR[i], !INVERT[i]);
  }
  setSpeed(SPEED_MM_S); setAccel(ACCEL_MM_S2);
  // ---- TMC2209 over UART: your SpreadCycle / current / microstep lines go here ----
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  for (int i = 0; i < 100 && WiFi.status() != WL_CONNECTED; i++) delay(100);
  if (WiFi.status() == WL_CONNECTED) { udp.begin(UDP_PORT); Serial.printf("wifi %s, udp port %d\n", WiFi.localIP().toString().c_str(), UDP_PORT); }
  else Serial.println("wifi not connected, serial only");
  Serial.println("ready: home | close | open | stop | a <mm> | b <mm> | v <mm/s> | acc <mm/s2> | ?");
}

void loop() {
  if (Serial.available()) Serial.println(handle(Serial.readStringUntil('\n')));
  if (udp.parsePacket()) {
    char buf[64]; int n = udp.read(buf, sizeof(buf) - 1); buf[n > 0 ? n : 0] = 0;
    String reply = handle(String(buf));
    udp.beginPacket(udp.remoteIP(), udp.remotePort()); udp.print(reply); udp.endPacket();
  }
}
