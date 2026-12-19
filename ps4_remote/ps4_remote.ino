// ============================================================
// ps4_remote - PS4 DualShock 4 -> mecanum robot over Bluetooth
// ============================================================
// Standalone sketch: the controller talks DIRECTLY to the ESP32
// through Bluepad32. No PC, no WiFi, no UDP involved.
//
// SET UP (once) - Bluepad32 for ESP32 is a BOARD PACKAGE (installed via
// Boards Manager), NOT a Library Manager library:
//   1. File -> Preferences -> "Additional Boards Manager URLs" - add:
//      https://raw.githubusercontent.com/ricardoquesada/esp32-arduino-lib-builder/master/bluepad32_files/package_esp32_bluepad32_index.json
//   2. Tools -> Board -> Boards Manager -> search "bluepad32" ->
//      install the "esp32_bluepad32" platform (latest, e.g. 4.1.0)
//   3. IMPORTANT: Sketch -> Include Library -> Manage Libraries ->
//      search "Bluepad32" and UNINSTALL "Bluepad32 for NINA-W10 boards"
//      if it is present - it is a different, incompatible library and
//      its header can shadow the real one
//   4. Open THIS file (the folder name must match: ps4_remote/)
//   5. Tools -> Board -> "ESP32 + Bluepad32 Arduino" -> "ESP32 Dev Module"
//      (test2.ino keeps using your normal "ESP32" board entry)
//   6. Select your port -> Upload
//
// PAIR THE CONTROLLER (first time):
//   - Power the robot, then hold SHARE + PS on the controller
//     together for ~5 seconds until the light bar flashes.
//   - Serial Monitor (115200) shows "Controller connected".
//   - It reconnects automatically on later boots.
//   - If it was previously paired to your PC and will not connect:
//     add  BP32.forgetBluetoothKeys();  right after BP32.setup(...),
//     upload once, then remove the line and upload again.
//
// DRIVE:
//   Left stick   up/down      = forward / back
//   Left stick   left/right   = strafe left / right
//   Right stick  left/right   = spin in place (analog)
//   Circle (O)   hold         = STOP all motors (emergency)
//   L1           hold         = slow / precision mode
//
// SWITCHING BACK to the WiFi grid app: open test2.ino and upload it
// again (each sketch replaces the other on the ESP32).
//
// MOTOR PINS are copied unchanged from test2.ino - same wiring.
// ============================================================

#include <Bluepad32.h>

// ---------------- Motor pins (identical to test2.ino) -------------
const int PWM_FL = 25;
const int FL_1   = 26;
const int FL_2   = 27;

const int FR_1   = 14;
const int FR_2   = 12;
const int PWM_FR = 13;

const int PWM_RL = 32;
const int RL_1   = 19;
const int RL_2   = 33;

const int RR_1   = 5;
const int RR_2   = 18;
const int PWM_RR = 17;

const int STBY_DRIVER_1 = -1;   // -1 = not used (same as test2.ino)
const int STBY_DRIVER_2 = -1;

// ---------------- Tuning ------------------------------------------
const int DEADZONE = 60;        // stick deadzone (axes are -511..512)
const int PWM_MIN  = 150;       // stick just past deadzone -> this PWM.
                                // Wheels not starting? raise toward 210
                                // (the WiFi firmware floors at 210).
const int PWM_MAX  = 255;
const int SLOW_CAP = 170;       // L1 held: max PWM (keep >= PWM_MIN).
                                // If you raised PWM_MIN to 210, set
                                // this to ~230 so slow mode still moves.
const unsigned long WATCHDOG_MS = 1000;  // stop if controller silent >1 s

// ---------------- Controller state ---------------------------------
ControllerPtr myControllers[BP32_MAX_GAMEPADS] = {};
unsigned long lastDataMs = 0;

// ---------------- Motor helpers (from test2.ino) -------------------
void setMotor(int pwmPin, int in1, int in2, int speedValue) {
  speedValue = constrain(speedValue, -255, 255);
  if (speedValue > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  } else if (speedValue < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }
  analogWrite(pwmPin, abs(speedValue));
}

void driveWheels(int fl, int fr, int rl, int rr) {
  setMotor(PWM_FL, FL_1, FL_2, fl);
  setMotor(PWM_FR, FR_1, FR_2, fr);
  setMotor(PWM_RL, RL_1, RL_2, rl);
  setMotor(PWM_RR, RR_1, RR_2, rr);
}

void stopRobot() {
  driveWheels(0, 0, 0, 0);
}

// ---------------- Stick -> PWM -------------------------------------
// Returns signed PWM for one stick axis: 0 inside the deadzone,
// otherwise magnitude mapped from [DEADZONE..512] to [PWM_MIN..PWM_MAX].
int axisToEffort(int32_t raw) {
  int m = abs((int)raw);
  if (m < DEADZONE) return 0;
  if (m > 512) m = 512;
  int pwm = PWM_MIN + (int)((long)(m - DEADZONE) * (PWM_MAX - PWM_MIN) /
                            (512 - DEADZONE));
  if (pwm > PWM_MAX) pwm = PWM_MAX;
  return (raw < 0) ? -pwm : pwm;
}

int maxAbs4(int a, int b, int c, int d) {
  int m = abs(a); if (abs(b) > m) m = abs(b);
  if (abs(c) > m) m = abs(c);
  if (abs(d) > m) m = abs(d);
  return m;
}

// ---------------- Bluepad32 callbacks ------------------------------
void onConnectedController(ControllerPtr ctl) {
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    if (myControllers[i] == nullptr) {
      myControllers[i] = ctl;
      Serial.print("Controller connected, index=");
      Serial.println(ctl->index());
      return;
    }
  }
}

void onDisconnectedController(ControllerPtr ctl) {
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    if (myControllers[i] == ctl) {
      myControllers[i] = nullptr;
      break;
    }
  }
  stopRobot();                       // never keep driving after a drop
  Serial.println("Controller disconnected - motors stopped");
}

ControllerPtr findPad() {
  for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
    if (myControllers[i] != nullptr && myControllers[i]->isConnected() &&
        myControllers[i]->isGamepad()) {
      return myControllers[i];
    }
  }
  return nullptr;
}

// ---------------- Arduino entry points -----------------------------
void setup() {
  Serial.begin(115200);
  delay(200);

  int pins[] = {PWM_FL, FL_1, FL_2, PWM_FR, FR_1, FR_2,
                PWM_RL, RL_1, RL_2, PWM_RR, RR_1, RR_2};
  for (unsigned i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
    pinMode(pins[i], OUTPUT);
  }
  if (STBY_DRIVER_1 >= 0) {
    pinMode(STBY_DRIVER_1, OUTPUT);
    digitalWrite(STBY_DRIVER_1, HIGH);
  }
  if (STBY_DRIVER_2 >= 0) {
    pinMode(STBY_DRIVER_2, OUTPUT);
    digitalWrite(STBY_DRIVER_2, HIGH);
  }
  stopRobot();

  BP32.setup(&onConnectedController, &onDisconnectedController);
  BP32.enableVirtualDevice(false);    // keep the DS4 touchpad out of the slots

  Serial.println("PS4 remote ready - hold SHARE + PS on the controller to pair");
}

void loop() {
  BP32.update();                      // runs the connect/disconnect callbacks

  ControllerPtr ctl = findPad();
  if (!ctl) {
    stopRobot();
    delay(10);
    return;
  }

  if (ctl->hasData()) lastDataMs = millis();

  // Safety watchdog: no fresh input for a second -> stop (covers a
  // controller that stays "connected" but stops sending reports).
  if (millis() - lastDataMs > WATCHDOG_MS) {
    stopRobot();
    delay(10);
    return;
  }

  // Circle held = emergency stop (sticks ignored while held)
  if (ctl->b()) {
    stopRobot();
    delay(10);
    return;
  }

  // Sticks: up on the pad is negative Y, so forward = -axisY().
  int f = axisToEffort(-ctl->axisY());    // forward  (+ = fwd)
  int s = axisToEffort(ctl->axisX());     // strafe   (+ = right)
  int t = axisToEffort(ctl->axisRX());    // spin     (+ = clockwise)

  // Mecanum mix using the SAME wheel-sign convention as test2.ino:
  //   forward  = (-,-,-,-)   strafe right = (+,-,-,+)
  //   spin right = (-,+,-,+)
  int fl = -f + s - t;
  int fr = -f - s + t;
  int rl = -f - s - t;
  int rr = -f + s + t;

  // Keep the mix inside [-255, 255] without changing its direction
  int m = maxAbs4(fl, fr, rl, rr);
  if (m > 255) {
    fl = (int)((long)fl * 255 / m);
    fr = (int)((long)fr * 255 / m);
    rl = (int)((long)rl * 255 / m);
    rr = (int)((long)rr * 255 / m);
  }

  // L1 = slow / precision mode (ratio-preserving cap)
  if (ctl->l1()) {
    m = maxAbs4(fl, fr, rl, rr);
    if (m > SLOW_CAP) {
      fl = (int)((long)fl * SLOW_CAP / m);
      fr = (int)((long)fr * SLOW_CAP / m);
      rl = (int)((long)rl * SLOW_CAP / m);
      rr = (int)((long)rr * SLOW_CAP / m);
    }
  }

  driveWheels(fl, fr, rl, rr);
  delay(10);                          // ~100 Hz control loop
}
