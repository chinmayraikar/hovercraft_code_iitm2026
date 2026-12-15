/*
  Hovercraft RC controller (ESP32, Arduino framework) - FlySky FS-iA10B over i-BUS

  Signal path:  FlySky transmitter -> FS-iA10B receiver (i-BUS, 1 wire) -> ESP32
  Outputs:      2 rear propeller ESCs (left / right)   - used on land AND in water
                1 lift fan ESC (centre propeller)      - ON in water mode only
                1 arm servo + 1 gripper servo

  Why i-BUS: one signal wire carries all channels (serial, 115200 baud, 8N1), so no
  timing interrupts are needed and wiring is simple.

  Receiver wiring:
    - Use the receiver's i-BUS OUTPUT port (the servo-style port that sends channel data),
      not the SENS (telemetry sensor) port. Check the labels on your receiver.
    - Receiver signal -> ESP32 GPIO 26 (IBUS_RX_PIN). Receiver GND -> ESP32 GND (common ground).
    - Receiver power: 4.0 - 6.5 V (use a 5 V rail, e.g. the ESC BEC).
    - ESP32 pins are 3.3 V only: measure the i-BUS signal level with a multimeter. If it is
      about 5 V, use a level shifter / divider before the ESP32.

  Transmitter setup:
    - Set the transmitter's receiver output mode to i-BUS and enable at least the channels you use.
    - Set FAILSAFE values on the transmitter (throttle minimum, mode switch = land, etc.).
      The receiver may keep sending data after the link drops, so the code cannot always
      detect a lost link by itself. Test by switching the transmitter off.

  Channels (change the numbers below to match your transmitter; the serial monitor prints
  CH1..CH10 so you can see which stick or switch moves which channel):
    CH_STEER     stick           -> differential thrust between left and right propeller
    CH_THROTTLE  stick (no spring-return) -> forward thrust
    CH_MODE      2-position switch -> LOW = land mode (lift fan off), HIGH = water mode (lift fan on)
    CH_ARM       stick or knob   -> arm servo position
    CH_GRIPPER   switch or knob  -> gripper servo position

  Safety:
    - ESCs are armed at 1000 us for 3 s at start-up.
    - Motors stay disabled until the throttle is at minimum (after boot and after every signal loss).
    - Signal loss: propellers stop at once, lift fan ramps down, servos hold their last position.

  Library: "ESP32Servo" (Kevin Harrington), install from the Arduino Library Manager.
  Board:   ESP32 Dev Module.
*/

#include <Arduino.h>
#include <ESP32Servo.h>

// ============================== PINS ==================================
const uint8_t IBUS_RX_PIN     = 26;   // receiver i-BUS signal -> here (any free GPIO works)

const uint8_t PIN_ESC_LEFT    = 18;   // rear left propeller ESC
const uint8_t PIN_ESC_RIGHT   = 19;   // rear right propeller ESC
const uint8_t PIN_ESC_LIFT    = 21;   // centre lift fan ESC
const uint8_t PIN_SERVO_ARM   = 22;
const uint8_t PIN_SERVO_GRIP  = 23;

// ============================== CHANNEL MAP ===========================
// Channel numbers as on the receiver (1..10)
const uint8_t CH_STEER    = 1;
const uint8_t CH_THROTTLE = 3;
const uint8_t CH_MODE     = 5;
const uint8_t CH_ARM      = 2;
const uint8_t CH_GRIPPER  = 6;

// ============================== SETTINGS ==============================
// Receiver
const uint32_t SIGNAL_TIMEOUT_MS = 200;    // no valid i-BUS packet for this long = signal lost
const uint16_t DEADBAND_US       = 30;     // stick centre / low-end deadband
const uint16_t MODE_THRESHOLD_US = 1500;   // mode switch: above = water mode
const uint16_t ARM_THROTTLE_US   = 1100;   // throttle must be below this to enable the motors

// ESCs (one-direction brushless ESCs, 1000 us = stop, 2000 us = full)
const uint16_t ESC_MIN_US = 1000;
const uint16_t ESC_MAX_US = 2000;

// Propeller mixing
const float STEER_MIX     = 0.6f;    // how strongly steering changes left/right thrust (0..1)
const float MAX_THRUST    = 1.0f;    // overall limit for the rear propellers (0..1)
const float PROP_RAMP_UP  = 2.0f;    // thrust change allowed per second (1.0 = full range)

// Lift fan (water mode)
const uint16_t LIFT_FAN_WATER_US = 1600;   // lift fan setpoint in water mode - tune on the bench
const float LIFT_RAMP_PER_S      = 0.5f;   // lift fan change allowed per second (1.0 = full range)

// Servos (microseconds)
const uint16_t SERVO_ATTACH_MIN_US = 500;
const uint16_t SERVO_ATTACH_MAX_US = 2400;
const uint16_t ARM_MIN_US   = 1000;   // arm position when the arm channel is at 1000 us
const uint16_t ARM_MAX_US   = 2000;   // arm position when the arm channel is at 2000 us
const uint16_t ARM_HOME_US  = 1000;   // arm position at start-up
const uint16_t GRIP_OPEN_US   = 1000; // gripper open  (channel at 1000 us)
const uint16_t GRIP_CLOSED_US = 2000; // gripper closed (channel at 2000 us)
const uint16_t GRIP_HOME_US   = 1000; // gripper position at start-up
const float SERVO_SPEED_US_PER_S = 600.0f;   // max servo speed (smooth, slower picking)

// Loop / debug
const uint32_t LOOP_MS = 20;          // 50 Hz control loop
const bool     DEBUG   = true;
const bool     PRINT_RAW_CHANNELS = true;   // also print CH1..CH10 to find your channel numbers
const uint32_t DEBUG_MS = 250;

// ============================== i-BUS INPUT ===========================
#define IBUS_SERIAL Serial2

const uint8_t  IBUS_PACKET_LEN = 32;
const uint8_t  IBUS_CHANNELS   = 14;

uint8_t  ibBuf[IBUS_PACKET_LEN];
uint8_t  ibIdx = 0;
uint16_t ibCh[IBUS_CHANNELS] = {0};
uint32_t lastPacketMs = 0;
bool     gotPacket = false;

// Reads all waiting bytes and decodes complete, checksum-valid packets.
void pollIbus() {
  while (IBUS_SERIAL.available()) {
    uint8_t b = IBUS_SERIAL.read();

    if (ibIdx == 0) {                       // wait for header byte 1
      if (b == 0x20) ibBuf[ibIdx++] = b;
      continue;
    }
    if (ibIdx == 1) {                       // header byte 2
      if (b == 0x40)      ibBuf[ibIdx++] = b;
      else if (b == 0x20) ibBuf[0] = b;     // stay in sync
      else                ibIdx = 0;
      continue;
    }

    ibBuf[ibIdx++] = b;
    if (ibIdx < IBUS_PACKET_LEN) continue;

    ibIdx = 0;                              // full packet received
    uint16_t sum = 0xFFFF;
    for (uint8_t i = 0; i < IBUS_PACKET_LEN - 2; i++) sum -= ibBuf[i];
    uint16_t rx = ibBuf[30] | ((uint16_t)ibBuf[31] << 8);
    if (sum != rx) continue;                // bad checksum, drop packet

    for (uint8_t i = 0; i < IBUS_CHANNELS; i++) {
      ibCh[i] = ibBuf[2 + 2 * i] | ((uint16_t)ibBuf[3 + 2 * i] << 8);
    }
    lastPacketMs = millis();
    gotPacket = true;
  }
}

// Channel value in us (1..10), or 0 if there is no fresh, sane data.
uint16_t rc(uint8_t ch) {
  if (!gotPacket) return 0;
  if (millis() - lastPacketMs > SIGNAL_TIMEOUT_MS) return 0;
  if (ch < 1 || ch > IBUS_CHANNELS) return 0;
  uint16_t v = ibCh[ch - 1];
  if (v < 900 || v > 2100) return 0;
  return v;
}

// ============================== OUTPUTS ===============================
Servo escLeft, escRight, escLift, servoArm, servoGrip;

float curLeft = 0.0f, curRight = 0.0f, curLift = 0.0f;   // 0..1
float curArmUs = ARM_HOME_US, curGripUs = GRIP_HOME_US;
bool  armed = false;

float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

float approach(float cur, float target, float maxStep) {
  if (target > cur + maxStep) return cur + maxStep;
  if (target < cur - maxStep) return cur - maxStep;
  return target;
}

uint16_t thrustToUs(float t) {
  return (uint16_t)(ESC_MIN_US + clampf(t, 0.0f, 1.0f) * (ESC_MAX_US - ESC_MIN_US));
}

void writeEscs() {
  escLeft.writeMicroseconds(thrustToUs(curLeft));
  escRight.writeMicroseconds(thrustToUs(curRight));
  escLift.writeMicroseconds(thrustToUs(curLift));
}

// Stick position -> -1..1 with a centre deadband
float centeredStick(uint32_t us) {
  float d = (float)us - 1500.0f;
  if (fabsf(d) < DEADBAND_US) return 0.0f;
  float s = (fabsf(d) - DEADBAND_US) / (500.0f - DEADBAND_US);
  return clampf(d < 0 ? -s : s, -1.0f, 1.0f);
}

// Throttle -> 0..1 with a low-end deadband
float throttleStick(uint32_t us) {
  if (us < 1000 + DEADBAND_US) return 0.0f;
  return clampf(((float)us - 1000.0f - DEADBAND_US) / (1000.0f - DEADBAND_US), 0.0f, 1.0f);
}

// Channel 1000..2000 us -> servo microseconds between two end points
float channelToServoUs(uint32_t chUs, uint16_t atLow, uint16_t atHigh) {
  float f = clampf(((float)chUs - 1000.0f) / 1000.0f, 0.0f, 1.0f);
  return atLow + f * ((float)atHigh - (float)atLow);
}

// ============================== SETUP =================================
void setup() {
  Serial.begin(115200);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  escLeft.setPeriodHertz(50);
  escRight.setPeriodHertz(50);
  escLift.setPeriodHertz(50);
  servoArm.setPeriodHertz(50);
  servoGrip.setPeriodHertz(50);

  escLeft.attach(PIN_ESC_LEFT,   ESC_MIN_US, ESC_MAX_US);
  escRight.attach(PIN_ESC_RIGHT, ESC_MIN_US, ESC_MAX_US);
  escLift.attach(PIN_ESC_LIFT,   ESC_MIN_US, ESC_MAX_US);
  servoArm.attach(PIN_SERVO_ARM,   SERVO_ATTACH_MIN_US, SERVO_ATTACH_MAX_US);
  servoGrip.attach(PIN_SERVO_GRIP, SERVO_ATTACH_MIN_US, SERVO_ATTACH_MAX_US);

  // ESC arming: hold minimum throttle
  writeEscs();
  servoArm.writeMicroseconds((uint16_t)curArmUs);
  servoGrip.writeMicroseconds((uint16_t)curGripUs);

  // i-BUS receiver input (RX only, no TX pin)
  IBUS_SERIAL.begin(115200, SERIAL_8N1, IBUS_RX_PIN, -1);

  Serial.println("Arming ESCs (3 s)...");
  uint32_t t0 = millis();
  while (millis() - t0 < 3000) {      // keep reading i-BUS while the ESCs arm
    pollIbus();
    delay(1);
  }

  Serial.println("Ready. Set throttle to minimum to enable the motors.");
}

// ============================== LOOP ==================================
void loop() {
  pollIbus();                          // always drain the receiver serial buffer

  static uint32_t lastLoopMs = 0, lastDebugMs = 0;
  uint32_t nowMs = millis();
  if (nowMs - lastLoopMs < LOOP_MS) return;
  float dt = (nowMs - lastLoopMs) / 1000.0f;
  lastLoopMs = nowMs;

  uint16_t steerUs = rc(CH_STEER);
  uint16_t thrUs   = rc(CH_THROTTLE);
  uint16_t modeUs  = rc(CH_MODE);
  uint16_t armUs   = rc(CH_ARM);
  uint16_t gripUs  = rc(CH_GRIPPER);

  bool linkOk = steerUs && thrUs && modeUs && armUs && gripUs;

  // -------- failsafe: no valid signal --------
  if (!linkOk) {
    armed = false;
    curLeft = 0.0f;                                  // propellers stop at once
    curRight = 0.0f;
    curLift = approach(curLift, 0.0f, LIFT_RAMP_PER_S * dt);   // lift fan ramps down
    writeEscs();                                     // servos hold their last position
    if (DEBUG && nowMs - lastDebugMs >= DEBUG_MS) {
      lastDebugMs = nowMs;
      Serial.println("FAILSAFE: no valid i-BUS signal");
    }
    return;
  }

  // -------- arming: throttle must be at minimum first --------
  if (!armed && thrUs <= ARM_THROTTLE_US) {
    armed = true;
    Serial.println("Motors enabled.");
  }

  bool waterMode = modeUs > MODE_THRESHOLD_US;

  // -------- rear propeller mixing (used in both modes) --------
  float thr   = throttleStick(thrUs) * MAX_THRUST;
  float steer = centeredStick(steerUs);              // + = turn right (left prop faster)
  float left  = thr + steer * STEER_MIX;
  float right = thr - steer * STEER_MIX;
  float over  = fmaxf(left, right) - 1.0f;           // keep the left/right difference at full throttle
  if (over > 0) { left -= over; right -= over; }
  left  = clampf(left,  0.0f, 1.0f);
  right = clampf(right, 0.0f, 1.0f);

  float liftTarget = 0.0f;
  if (waterMode) {
    liftTarget = (float)(LIFT_FAN_WATER_US - ESC_MIN_US) / (float)(ESC_MAX_US - ESC_MIN_US);
  }

  if (!armed) { left = 0.0f; right = 0.0f; liftTarget = 0.0f; }

  // -------- smooth outputs --------
  curLeft  = approach(curLeft,  left,       PROP_RAMP_UP * dt);
  curRight = approach(curRight, right,      PROP_RAMP_UP * dt);
  curLift  = approach(curLift,  liftTarget, LIFT_RAMP_PER_S * dt);
  writeEscs();

  // -------- arm and gripper servos (smooth) --------
  float armTarget  = channelToServoUs(armUs,  ARM_MIN_US,    ARM_MAX_US);
  float gripTarget = channelToServoUs(gripUs, GRIP_OPEN_US,  GRIP_CLOSED_US);
  curArmUs  = approach(curArmUs,  armTarget,  SERVO_SPEED_US_PER_S * dt);
  curGripUs = approach(curGripUs, gripTarget, SERVO_SPEED_US_PER_S * dt);
  servoArm.writeMicroseconds((uint16_t)curArmUs);
  servoGrip.writeMicroseconds((uint16_t)curGripUs);

  // -------- debug --------
  if (DEBUG && nowMs - lastDebugMs >= DEBUG_MS) {
    lastDebugMs = nowMs;
    if (PRINT_RAW_CHANNELS) {
      Serial.printf("RAW CH1-10: %u %u %u %u %u %u %u %u %u %u\n",
                    ibCh[0], ibCh[1], ibCh[2], ibCh[3], ibCh[4],
                    ibCh[5], ibCh[6], ibCh[7], ibCh[8], ibCh[9]);
    }
    Serial.printf("%s armed=%d | thr=%u str=%u | L=%.2f R=%.2f lift=%.2f | arm=%.0f grip=%.0f\n",
                  waterMode ? "WATER" : "LAND ", armed ? 1 : 0,
                  thrUs, steerUs,
                  curLeft, curRight, curLift, curArmUs, curGripUs);
  }
}