// BTS7960 / throttle body bench test for the ESP32 (Arduino core 3.x)
// Interactive: open Serial Monitor at 115200, line ending "Newline", type "help".
//
// Built for poking the H-bridge with a multimeter / scope:
//   - R_EN / L_EN stay HIGH as long as you want (they don't time out).
//   - RPWM / LPWM can be held at solid DC HIGH, any PWM duty, or a slow 1 Hz blink.
//   - "walk" steps through every pin state one at a time and waits for Enter,
//     telling you what the meter should read at each step.
//
// Pins: ESP32-C6 uses the PID_controller.ino / wiring.yaml pins, original ESP32 uses throttle/throttle.ino's.

#include <Arduino.h>
#include "driver/gpio.h"

// ---------- Pins: picked by the chip you compile for ----------
// The ESP32-C6 has no GPIO 32/33, and its GPIO 24-30 are wired to the SPI flash chip. Driving
// 25/26/27 on a C6 cuts off the flash and the board crashes and reboots over and over.
#if CONFIG_IDF_TARGET_ESP32C6
// ESP32-C6-DevKitC-1: same pins as PID_controller.ino and data/wiring.yaml
const int RPWM_PIN = 10, LPWM_PIN = 11;
const int R_EN_PIN = 22, L_EN_PIN = 23;
const int TPS1_PIN = 2,  TPS2_PIN = 3;
#elif CONFIG_IDF_TARGET_ESP32
// Original ESP32 (the bench board): same pins as throttle/throttle.ino
const int RPWM_PIN = 25, LPWM_PIN = 26;
const int R_EN_PIN = 27, L_EN_PIN = 13;
const int TPS1_PIN = 32, TPS2_PIN = 33;
#else
#error "No pin map for this chip. Add one above (ESP32 and ESP32-C6 are set up)."
#endif

// ---------- Safety ----------
// true  = throttle motor is plugged into M+/M-: duty is capped and drive auto-stops
//         after DRIVE_TIMEOUT_MS so the motor isn't stalled against the stop forever.
//         (Enables still stay on; only the PWM drops to 0.)
// false = motor UNPLUGGED, signal testing only: full duty, solid HIGH, no timeout.
const bool          MOTOR_CONNECTED   = true;
const float         MOTOR_MAX_DUTY    = 0.35f;
const unsigned long DRIVE_TIMEOUT_MS  = 3000;

// ---------- PWM / measurement settings ----------
const int   PWM_BITS   = 12;
const int   PWM_MAX    = (1 << PWM_BITS) - 1;
int         pwmFreq    = 15000;       // change live with "freq <hz>"
const float LOGIC_V    = 3.3f;        // ESP32 output HIGH level
const float TPS_DIV    = 15.0f / (10.0f + 15.0f);   // 10k/15k divider -> pin = 0.6 * sensor

// ---------- State ----------
enum OutMode { OFF, PWM, DC_HIGH, BLINK };
struct Out {
  const char *name;
  int pin;
  OutMode mode;
  float duty;          // 0..1, PWM mode
  bool attached;       // LEDC attached?
  bool blinkLevel;
};
Out outR = {"RPWM", RPWM_PIN, OFF, 0, false, false};
Out outL = {"LPWM", LPWM_PIN, OFF, 0, false, false};

bool rEn = false, lEn = false;
bool tpsStream = false;
unsigned long driveStartMs = 0;    // when any PWM output last became non-zero
unsigned long lastBlinkMs = 0, lastTpsMs = 0;
float sweepHoldS = 3.0f;

int walkStep = -1;                 // -1 = not walking

// ============ Low-level output helpers ============
bool attachPwm(Out &o) {
  if (o.attached) return true;
  if (!ledcAttach(o.pin, pwmFreq, PWM_BITS)) {
    Serial.printf("!! ledcAttach(GPIO %d, %d Hz, %d bit) FAILED - pin/freq not usable\n",
                  o.pin, pwmFreq, PWM_BITS);
    return false;
  }
  o.attached = true;
  return true;
}

void detachPwm(Out &o) {
  if (o.attached) { ledcDetach(o.pin); o.attached = false; }
  pinMode(o.pin, OUTPUT);
}

bool anyDrive() {
  return (outR.mode != OFF && !(outR.mode == PWM && outR.duty == 0)) ||
         (outL.mode != OFF && !(outL.mode == PWM && outL.duty == 0));
}

void noteDriveStart(bool wasDriving) {
  if (!wasDriving && anyDrive()) driveStartMs = millis();
}

void setOff(Out &o) {
  if (o.attached) ledcWrite(o.pin, 0);
  detachPwm(o);
  digitalWrite(o.pin, LOW);
  o.mode = OFF;
  o.duty = 0;
}

void setPwm(Out &o, float duty) {
  bool was = anyDrive();
  duty = constrain(duty, 0.0f, 1.0f);
  if (MOTOR_CONNECTED && duty > MOTOR_MAX_DUTY) {
    Serial.printf("   (MOTOR_CONNECTED: capping %.0f%% -> %.0f%%)\n", duty * 100, MOTOR_MAX_DUTY * 100);
    duty = MOTOR_MAX_DUTY;
  }
  if (!attachPwm(o)) { setOff(o); return; }
  ledcWrite(o.pin, (int)(duty * PWM_MAX + 0.5f));
  o.mode = PWM;
  o.duty = duty;
  noteDriveStart(was);
}

void setHigh(Out &o) {
  if (MOTOR_CONNECTED) {
    Serial.println("   Solid HIGH = 100% drive. Refused while MOTOR_CONNECTED = true.");
    Serial.printf("   Using PWM at %.0f%% instead. Unplug the motor and set MOTOR_CONNECTED = false for solid HIGH.\n",
                  MOTOR_MAX_DUTY * 100);
    setPwm(o, MOTOR_MAX_DUTY);
    return;
  }
  bool was = anyDrive();
  detachPwm(o);
  digitalWrite(o.pin, HIGH);
  o.mode = DC_HIGH;
  o.duty = 1;
  noteDriveStart(was);
}

void setBlink(Out &o) {
  if (MOTOR_CONNECTED) {
    Serial.println("   Blink refused while MOTOR_CONNECTED = true (it is 100% drive half the time).");
    return;
  }
  bool was = anyDrive();
  detachPwm(o);
  o.mode = BLINK;
  o.blinkLevel = true;
  digitalWrite(o.pin, HIGH);
  noteDriveStart(was);
}

void setEnables(bool r, bool l) {
  rEn = r; lEn = l;
  digitalWrite(R_EN_PIN, r ? HIGH : LOW);
  digitalWrite(L_EN_PIN, l ? HIGH : LOW);
}

void allOff() {
  setOff(outR);
  setOff(outL);
  setEnables(false, false);
  walkStep = -1;
}

// ============ Reporting ============
const char *modeName(const Out &o) {
  switch (o.mode) {
    case OFF:     return "OFF (LOW)";
    case PWM:     return "PWM";
    case DC_HIGH: return "solid HIGH";
    case BLINK:   return "1 Hz blink";
  }
  return "?";
}

void printOut(const Out &o) {
  Serial.printf("  %-4s GPIO %-2d  %-11s", o.name, o.pin, modeName(o));
  if (o.mode == PWM) {
    Serial.printf(" %5.1f%% @ %d Hz  -> meter (DC avg) ~%.2f V", o.duty * 100, pwmFreq, o.duty * LOGIC_V);
  } else if (o.mode == DC_HIGH) {
    Serial.printf("                -> meter ~%.2f V", LOGIC_V);
  } else if (o.mode == BLINK) {
    Serial.printf("                -> meter flips 0 / %.1f V each second", LOGIC_V);
  } else {
    Serial.print("                -> meter ~0.00 V");
  }
  Serial.println();
}

void readTps(float &aPinV, float &bPinV) {
  uint32_t a = 0, b = 0;
  for (int i = 0; i < 16; i++) { a += analogReadMilliVolts(TPS1_PIN); b += analogReadMilliVolts(TPS2_PIN); }
  aPinV = a / 16.0f / 1000.0f;
  bPinV = b / 16.0f / 1000.0f;
}

void printTps() {
  float a, b;
  readTps(a, b);
  Serial.printf("  TPS1 pin %.3f V (sensor %.2f V)   TPS2 pin %.3f V (sensor %.2f V)   sensor sum %.2f V\n",
                a, a / TPS_DIV, b, b / TPS_DIV, (a + b) / TPS_DIV);
}

void printBridgeExpectation() {
  // What the BTS7960 outputs should do (meter M+ and M- to B-/GND, motor unplugged
  // or plugged; with motor plugged the plate should move instead).
  bool rHi = outR.mode != OFF && !(outR.mode == PWM && outR.duty == 0);
  bool lHi = outL.mode != OFF && !(outL.mode == PWM && outL.duty == 0);
  Serial.print("  Bridge: ");
  if (!rEn && !lEn)       Serial.println("both halves disabled -> M+ and M- float (meter reads junk/~0), motor free");
  else if (!rEn || !lEn)  Serial.println("only ONE enable on -> that half works, the other floats. Motor won't drive properly.");
  else if (rHi && !lHi)   Serial.printf("forward: M+ ~ B+ x %.0f%%, M- ~ 0 V  (motor should OPEN the plate)\n", outR.duty * 100);
  else if (lHi && !rHi)   Serial.printf("reverse: M- ~ B+ x %.0f%%, M+ ~ 0 V  (motor should CLOSE the plate)\n", outL.duty * 100);
  else if (rHi && lHi)    Serial.println("both PWM high -> both outputs high = brake, no net drive");
  else                    Serial.println("enabled, both PWM low -> M+ = M- = 0 V (brake). Plate sits at limp-home.");
}

void status() {
  Serial.println("---- status ----");
  Serial.printf("  R_EN GPIO %-2d  %s   L_EN GPIO %-2d  %s   (HIGH -> meter ~%.1f V)\n",
                R_EN_PIN, rEn ? "HIGH" : "LOW ", L_EN_PIN, lEn ? "HIGH" : "LOW ", LOGIC_V);
  printOut(outR);
  printOut(outL);
  printBridgeExpectation();
  printTps();
  if (MOTOR_CONNECTED) Serial.printf("  MOTOR_CONNECTED = true: drive capped at %.0f%%, auto-stops after %lu ms\n",
                                     MOTOR_MAX_DUTY * 100, DRIVE_TIMEOUT_MS);
  else                 Serial.println("  MOTOR_CONNECTED = false: no duty cap, no timeout (signal testing)");
}

void help() {
  Serial.println(
    "\nCommands (type then Enter):\n"
    "  en            R_EN + L_EN HIGH (stay on until you turn them off)\n"
    "  en 0          both enables LOW\n"
    "  ren 1|0       R_EN only        len 1|0   L_EN only\n"
    "  r <pct>       RPWM PWM duty, e.g. 'r 50'   (LPWM untouched)\n"
    "  l <pct>       LPWM PWM duty\n"
    "  rh / lh       RPWM / LPWM solid DC HIGH (motor unplugged only)\n"
    "  rb / lb       RPWM / LPWM slow 1 Hz blink - easy to see on a meter\n"
    "  r0 / l0       that output LOW\n"
    "  sweep r|l     step that output 0,10..100% (capped if motor), hold 'hold' s each\n"
    "  hold <s>      seconds per sweep step (now 3)\n"
    "  freq <hz>     PWM frequency (default 15000). Try 1000 for a scope.\n"
    "  walk          guided pin-by-pin check, Enter = next step\n"
    "  tps           toggle TPS readout every 0.5 s\n"
    "  s             status          x  EVERYTHING off\n"
    "  help          this list\n");
}

// ============ Sweep (blocking, Enter or 'x' aborts) ============
bool waitOrAbort(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (Serial.available()) { while (Serial.available()) Serial.read(); return false; }
    delay(5);
  }
  return true;
}

void sweep(Out &o) {
  if (!rEn || !lEn) { Serial.println("  Turning both enables ON for the sweep."); setEnables(true, true); }
  Out &other = (&o == &outR) ? outL : outR;
  setOff(other);
  Serial.printf("Sweeping %s, %.1f s per step. Press Enter to abort.\n", o.name, sweepHoldS);
  for (int pct = 0; pct <= 100; pct += 10) {
    float d = pct / 100.0f;
    if (MOTOR_CONNECTED && d > MOTOR_MAX_DUTY) break;
    setPwm(o, d);
    driveStartMs = millis();          // each step gets its own timeout window
    Serial.printf("  %s %3d%%  -> meter on %s ~%.2f V   (B+ side ~%.0f%% of supply)\n",
                  o.name, pct, o.name, d * LOGIC_V, d * 100);
    if (!waitOrAbort((unsigned long)(sweepHoldS * 1000))) { Serial.println("  aborted"); break; }
    printTps();
  }
  setOff(o);
  Serial.println("Sweep done, output LOW, enables still ON.");
}

// ============ Guided walk ============
struct WalkStep { const char *what; const char *expect; };
const WalkStep WALK[] = {
  {"Everything LOW, enables OFF",
   "R_EN, L_EN, RPWM, LPWM all ~0 V. If any reads 3.3 V, that wire is on the wrong pin."},
  {"R_EN HIGH only",
   "R_EN ~3.3 V at the BTS7960 header, L_EN still 0. Nothing else changes."},
  {"L_EN HIGH too (both enables on)",
   "L_EN ~3.3 V. Both enables held from here on."},
  {"RPWM solid HIGH (or capped PWM if motor connected)",
   "RPWM ~3.3 V (or ~duty x 3.3 V). M+ ~ B+ (12 V), M- ~ 0 V. Motor: plate OPENS."},
  {"RPWM 50% PWM",
   "RPWM ~1.65 V on a DC meter (true-RMS meters show ~2.3 V). M+ ~6 V avg. (capped if motor)"},
  {"RPWM LOW, LPWM solid HIGH (or capped PWM)",
   "LPWM ~3.3 V, RPWM 0. M- ~ B+, M+ ~ 0 V. Motor: plate CLOSES."},
  {"LPWM 50% PWM",
   "LPWM ~1.65 V on a DC meter. M- ~6 V avg. (capped if motor)"},
  {"Both PWM LOW, enables still ON",
   "M+ = M- = 0 V (brake). Plate back at limp-home."},
};
const int WALK_LEN = sizeof(WALK) / sizeof(WALK[0]);

void applyWalkStep(int s) {
  switch (s) {
    case 0: setOff(outR); setOff(outL); setEnables(false, false); break;
    case 1: setEnables(true, false); break;
    case 2: setEnables(true, true); break;
    case 3: setOff(outL); setHigh(outR); break;
    case 4: setPwm(outR, 0.5f); break;
    case 5: setOff(outR); setHigh(outL); break;
    case 6: setPwm(outL, 0.5f); break;
    case 7: setOff(outR); setOff(outL); break;
  }
  driveStartMs = millis();
  Serial.printf("\n[walk %d/%d] %s\n  EXPECT: %s\n", s + 1, WALK_LEN, WALK[s].what, WALK[s].expect);
  status();
  Serial.println("  Enter = next step, x = stop");
}

// ============ Command parsing ============
void handle(String line) {
  line.trim();
  String lc = line;
  lc.toLowerCase();

  if (walkStep >= 0) {
    if (lc == "x") { allOff(); Serial.println("Walk stopped. Everything off."); return; }
    walkStep++;
    if (walkStep >= WALK_LEN) { allOff(); Serial.println("\nWalk finished. Everything off."); return; }
    applyWalkStep(walkStep);
    return;
  }
  if (lc.length() == 0) return;

  int sp = lc.indexOf(' ');
  String cmd = sp < 0 ? lc : lc.substring(0, sp);
  String arg = sp < 0 ? ""  : lc.substring(sp + 1);
  arg.trim();

  if      (cmd == "help" || cmd == "?") help();
  else if (cmd == "s")    status();
  else if (cmd == "x")    { allOff(); Serial.println("Everything off."); }
  else if (cmd == "en")   { bool on = arg != "0"; setEnables(on, on); status(); }
  else if (cmd == "ren")  { setEnables(arg != "0", lEn); status(); }
  else if (cmd == "len")  { setEnables(rEn, arg != "0"); status(); }
  else if (cmd == "r")    { setPwm(outR, arg.toFloat() / 100.0f); status(); }
  else if (cmd == "l")    { setPwm(outL, arg.toFloat() / 100.0f); status(); }
  else if (cmd == "r0")   { setOff(outR); status(); }
  else if (cmd == "l0")   { setOff(outL); status(); }
  else if (cmd == "rh")   { setHigh(outR); status(); }
  else if (cmd == "lh")   { setHigh(outL); status(); }
  else if (cmd == "rb")   { setBlink(outR); status(); }
  else if (cmd == "lb")   { setBlink(outL); status(); }
  else if (cmd == "sweep"){ if (arg == "l") sweep(outL); else sweep(outR); }
  else if (cmd == "hold") { sweepHoldS = max(0.5f, arg.toFloat()); Serial.printf("hold = %.1f s\n", sweepHoldS); }
  else if (cmd == "tps")  { tpsStream = !tpsStream; Serial.printf("TPS stream %s\n", tpsStream ? "on" : "off"); }
  else if (cmd == "freq") {
    int f = arg.toInt();
    if (f < 100 || f > 40000) { Serial.println("freq must be 100..40000"); return; }
    pwmFreq = f;
    // re-attach any PWM outputs at the new frequency
    Out *outs[2] = {&outR, &outL};
    for (Out *o : outs) {
      if (o->attached) { float d = o->duty; OutMode m = o->mode; detachPwm(*o); if (m == PWM) setPwm(*o, d); }
    }
    Serial.printf("PWM freq = %d Hz\n", pwmFreq);
  }
  else if (cmd == "walk") { walkStep = 0; applyWalkStep(0); }
  else Serial.printf("Unknown '%s'. Type help.\n", line.c_str());
}

// ============ Setup / loop ============
void checkPin(const char *name, int pin, bool output) {
  bool ok = output ? GPIO_IS_VALID_OUTPUT_GPIO(pin) : GPIO_IS_VALID_GPIO(pin);
  Serial.printf("  %-5s GPIO %-2d %s\n", name, pin, ok ? "ok" : "!! NOT A VALID PIN ON THIS CHIP");
}

void setup() {
  // Drive everything LOW first, before anything else can glitch the bridge.
  pinMode(R_EN_PIN, OUTPUT); digitalWrite(R_EN_PIN, LOW);
  pinMode(L_EN_PIN, OUTPUT); digitalWrite(L_EN_PIN, LOW);
  pinMode(RPWM_PIN, OUTPUT); digitalWrite(RPWM_PIN, LOW);
  pinMode(LPWM_PIN, OUTPUT); digitalWrite(LPWM_PIN, LOW);

  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(TPS1_PIN, ADC_11db);
  analogSetPinAttenuation(TPS2_PIN, ADC_11db);

  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);   // give the monitor time to connect
  delay(500);

  Serial.printf("\n=== BTS7960 bench test ===  chip: %s rev %d, %d MHz\n",
                ESP.getChipModel(), ESP.getChipRevision(), ESP.getCpuFreqMHz());
  checkPin("RPWM", RPWM_PIN, true);
  checkPin("LPWM", LPWM_PIN, true);
  checkPin("R_EN", R_EN_PIN, true);
  checkPin("L_EN", L_EN_PIN, true);
  checkPin("TPS1", TPS1_PIN, false);
  checkPin("TPS2", TPS2_PIN, false);

  // Prove LEDC can run on both PWM pins at the chosen freq, then park them LOW.
  attachPwm(outR); attachPwm(outL);
  setOff(outR); setOff(outL);

  status();
  help();
}

void loop() {
  static String buf;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { handle(buf); buf = ""; }
    else buf += c;
  }

  unsigned long now = millis();

  // Slow blink outputs
  if (now - lastBlinkMs >= 1000) {
    lastBlinkMs = now;
    Out *outs[2] = {&outR, &outL};
    for (Out *o : outs) {
      if (o->mode == BLINK) {
        o->blinkLevel = !o->blinkLevel;
        digitalWrite(o->pin, o->blinkLevel ? HIGH : LOW);
        Serial.printf("  %s %s\n", o->name, o->blinkLevel ? "HIGH" : "LOW");
      }
    }
  }

  // Motor safety timeout: drop PWM, keep enables
  if (MOTOR_CONNECTED && anyDrive() && now - driveStartMs > DRIVE_TIMEOUT_MS) {
    setOff(outR);
    setOff(outL);
    Serial.printf("  drive auto-stopped after %lu ms (MOTOR_CONNECTED). Enables still %s.\n",
                  DRIVE_TIMEOUT_MS, (rEn || lEn) ? "ON" : "off");
  }

  if (tpsStream && now - lastTpsMs >= 500) {
    lastTpsMs = now;
    printTps();
  }
}
