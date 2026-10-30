// Lock bar drive: two TR8x2 axes, ESP32 + 2x TMC2209, STEP/DIR for motion, UART for the driver settings.
// The same words over USB serial and over WiFi (UDP):
//   home | close | open | stop | a <mm> | b <mm> | v <mm/s> | acc <mm/s2> | i <mA> | scan | diag | ?
// Libraries: FastAccelStepper, TMCStepper. At boot the board prints its WiFi address on the serial monitor.
// The BOOT button is the override: a press opens the bars, a press while they are open closes them.

#include <FastAccelStepper.h>
#include <TMCStepper.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Preferences.h>                    // the bars' position survives a reset or an upload
#include "wifi_secrets.h"                   // WIFI_SSID and WIFI_PASS: your copy of wifi_secrets.example.h, never committed

// ---------------- configuration ----------------
const int   UDP_PORT = 4210;
const int   PIN_STEP[2] = {16, 18}, PIN_DIR[2] = {17, 19};
const int   PIN_EN = 21;                                   // shared, active low
const int   PIN_BUTTON = 0;                                // the BOOT button: override by hand, open (or close when open)
const int   PIN_UART_RX = 23, PIN_UART_TX = 22;            // D23 to the bus directly, D22 through 1 kOhm
const uint8_t ADDR[2] = {3, 1};                            // MS1/MS2: A both on 3.3 V, B MS1 on 3.3 V and MS2 on GND
const bool  INVERT[2] = {false, true};                     // flip if a bar runs the wrong way

const float R_SENSE     = 0.11f;                           // BTT TMC2209 V1.3 sense resistor
const int   CURRENT_MA  = 900;                             // RMS motor current, set in software (the pot is ignored)
const int   MICROSTEPS  = 16;
const bool  SPREADCYCLE = true;                            // torque at speed; false = StealthChop, quiet

const float STEPS_PER_MM = 200.0f * MICROSTEPS / 2.0f;     // 2 mm lead
const float SPEED_MM_S   = 12.0;
const float ACCEL_MM_S2  = 200.0;
const float STROKE_MM    = 95.0;                           // open -> closed travel per bar, measured on the carrier 2026-10-27
// ------------------------------------------------

FastAccelStepperEngine engine;
FastAccelStepper *axis[2];
HardwareSerial TMCSerial(1);
TMC2209Stepper drvA(&TMCSerial, R_SENSE, ADDR[0]), drvB(&TMCSerial, R_SENSE, ADDR[1]);
TMC2209Stepper *drv[2] = {&drvA, &drvB};
WiFiUDP udp;
Preferences prefs;

static void enable(bool on)       { digitalWrite(PIN_EN, on ? LOW : HIGH); }
static void setSpeed(float mm_s)  { for (auto s : axis) s->setSpeedInHz((uint32_t)(mm_s * STEPS_PER_MM)); }
static void setAccel(float mm_s2) { for (auto s : axis) s->setAcceleration((int32_t)(mm_s2 * STEPS_PER_MM)); }
static void setCurrent(int mA)    { for (auto d : drv) d->rms_current(mA); }
static void moveTo(int i, float mm) { enable(true); axis[i]->moveTo((int32_t)(mm * STEPS_PER_MM)); }
static void save()                { prefs.putInt("a", axis[0]->getCurrentPosition()); prefs.putInt("b", axis[1]->getCurrentPosition()); }

static String scanAddresses() {
  String out = "address scan:";
  for (uint8_t a = 0; a < 4; a++) {
    TMC2209Stepper t(&TMCSerial, R_SENSE, a); t.begin();
    out += " " + String(a) + "=" + (t.test_connection() == 0 ? "answers" : "-");
  }
  return out;
}

static String setupDriver(int i) {
  TMC2209Stepper& d = *drv[i];
  d.begin();
  if (d.test_connection() != 0) return String("driver ") + char('A' + i) + ": SILENT (check the UART wire and the address)";
  d.I_scale_analog(false);                                 // ignore the potentiometer
  d.rms_current(CURRENT_MA); d.microsteps(MICROSTEPS); d.en_spreadCycle(SPREADCYCLE);
  d.pdn_disable(true);                                     // keep UART active
  return String("driver ") + char('A' + i) + ": " + CURRENT_MA + " mA, 1/" + MICROSTEPS + (SPREADCYCLE ? ", SpreadCycle" : ", StealthChop");
}

// one parser for both links; every command answers with one line
static String handle(String line) {
  line.trim();
  int sp = line.indexOf(' ');
  String cmd = sp < 0 ? line : line.substring(0, sp);
  float val  = sp < 0 ? 0 : line.substring(sp + 1).toFloat();
  if      (cmd == "home")  { for (auto s : axis) s->setCurrentPosition(0); save(); return "homed"; }
  else if (cmd == "close") { moveTo(0, STROKE_MM); moveTo(1, STROKE_MM); return "closing"; }
  else if (cmd == "open")  { moveTo(0, 0); moveTo(1, 0); return "opening"; }
  else if (cmd == "stop")  { for (auto s : axis) s->forceStop(); enable(false); return "stopped"; }
  else if (cmd == "a")     { moveTo(0, val); return "moving"; }
  else if (cmd == "b")     { moveTo(1, val); return "moving"; }
  else if (cmd == "v")     { setSpeed(val); return "speed " + String(val, 1) + " mm/s"; }
  else if (cmd == "acc")   { setAccel(val); return "accel " + String(val, 0) + " mm/s2"; }
  else if (cmd == "i")     { setCurrent((int)val); return "current " + String((int)val) + " mA"; }
  else if (cmd == "scan")  return scanAddresses();
  else if (cmd == "diag") {                                 // what each driver reports: readback, open or shorted coils, heat
    String o;
    for (int i = 0; i < 2; i++) { TMC2209Stepper& d = *drv[i];
      o += String(char('A' + i)) + ": " + d.rms_current() + " mA 1/" + d.microsteps() + " open " + d.ola() + d.olb()
         + " short " + d.s2ga() + d.s2gb() + " hot " + d.otpw() + d.ot() + " cs " + d.cs_actual() + "   "; }
    return o; }
  else if (cmd == "?")     return "A " + String(axis[0]->getCurrentPosition() / STEPS_PER_MM, 1) + " mm  B "
                                + String(axis[1]->getCurrentPosition() / STEPS_PER_MM, 1) + " mm  "
                                + ((axis[0]->isRunning() || axis[1]->isRunning()) ? "moving" : "idle");
  return "unknown command";
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_EN, OUTPUT); enable(false); pinMode(PIN_BUTTON, INPUT_PULLUP);
  TMCSerial.begin(115200, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX); delay(100);
  Serial.println(scanAddresses());
  for (int i = 0; i < 2; i++) Serial.println(setupDriver(i));
  engine.init();
  for (int i = 0; i < 2; i++) {
    axis[i] = engine.stepperConnectToPin(PIN_STEP[i]);
    axis[i]->setDirectionPin(PIN_DIR[i], !INVERT[i]);
  }
  setSpeed(SPEED_MM_S); setAccel(ACCEL_MM_S2);
  prefs.begin("lock", false);
  axis[0]->setCurrentPosition(prefs.getInt("a", 0)); axis[1]->setCurrentPosition(prefs.getInt("b", 0));   // where the bars were left
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  for (int i = 0; i < 100 && WiFi.status() != WL_CONNECTED; i++) delay(100);
  udp.begin(UDP_PORT);                                     // the port is open whenever the WiFi comes up, also after this wait
  if (WiFi.status() == WL_CONNECTED) Serial.printf("wifi %s, udp port %d\n", WiFi.localIP().toString().c_str(), UDP_PORT);
  else Serial.println("wifi not connected yet, serial only until it is");
  Serial.println("ready: home | close | open | stop | a <mm> | b <mm> | v <mm/s> | acc <mm/s2> | i <mA> | scan | diag | ?");
}

void loop() {
  static bool moving = false, pressed = false;
  bool down = digitalRead(PIN_BUTTON) == LOW;              // the override: a press opens the bars; a press while open closes them
  if (down && !pressed) { bool open = axis[0]->getCurrentPosition() < STEPS_PER_MM && axis[1]->getCurrentPosition() < STEPS_PER_MM;
                          Serial.println(String("button: ") + handle(open ? "close" : "open")); }
  pressed = down;
  bool now = axis[0]->isRunning() || axis[1]->isRunning();
  if (moving && !now) save();                              // a move ended: remember where the bars are
  moving = now;
  if (Serial.available()) Serial.println(handle(Serial.readStringUntil('\n')));
  if (udp.parsePacket()) {
    char buf[64]; int n = udp.read(buf, sizeof(buf) - 1); buf[n > 0 ? n : 0] = 0;
    String reply = handle(String(buf));
    udp.beginPacket(udp.remoteIP(), udp.remotePort()); udp.print(reply); udp.endPacket();
  }
}
