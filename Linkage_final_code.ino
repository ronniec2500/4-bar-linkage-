                          // Machine Design: Working State Machine + Playing Field + Solenoid (D6)
// Field sensors:
//   Blue=A0, Red=A1, Yellow=A2, Green=A3 (GREEN IGNORED COMPLETELY)
// Solenoid MOSFET gate:
//   D6
//
// Behavior (UNCHANGED core):
//  - Reads ONLY blue/red/yellow -> commands Pos1/Pos2/Pos3
//  - Uses your tuned soft-stops + Pos1 brake pulse
//  - LIMIT SWITCH AT LEFT HARDSTOP (Pos1):
//      * when switch hits at Pos1, snap encoder to Pos1 (kills drift)
//      * if BLUE is lit, fire solenoid immediately and HOLD briefly so it hits the button
//      * then back off slightly to clear the switch
//  - Pos3 is protected by soft-stop + hard guard (no switch there)
//  - Fires solenoid whenever the target position is lit AND we are in-band
//    (rate-limited by cooldown to protect solenoid)
//
// CHANGE (Pos2 accuracy only):
//  - Add a Pos2 soft-stop (slow zone + PWM cap) like Pos1/Pos3
//  - This prevents flying past Pos2 and makes it land consistently
//
// ADD (Pos2 anti-stall only):
//  - If aiming for Pos2 and we're NOT in-band, but encoder isn't moving for a while,
//    apply a short "kick" PWM in the correct direction to force motion.
//  - Kick bypasses POS2_MAX_PWM ONLY during the kick (so it can break stiction).

#include <Arduino.h>

// ---------------- STATES ----------------
const int CALIBRATE     = 1;
const int FIRST_BUTTON  = 2;
const int SECOND_BUTTON = 3;
const int THIRD_BUTTON  = 4;
const int WAIT          = 5;

int state = FIRST_BUTTON;

// ---------------- ENCODER / VELOCITY ----------------
const int  MIN_VEL_COMP_COUNT = 2;
const long MIN_VEL_COMP_TIME  = 10000L;

volatile long motorPosition = 0;
volatile int  encoderStatus = 0;

float motorVelocity = 0;
long previousMotorPosition = 0;
unsigned long previousVelCompTime = 0;
const float VEL_EPS = 1.0; // counts/s considered "stopped" (NOT USED for firing)

// ---------------- POSITIONS ----------------
const long FIRST_BUTTON_POSITION  = 0;
const long SECOND_BUTTON_POSITION = 540;  // tune
const long THIRD_BUTTON_POSITION  = 1000;

const int TARGET_BAND = 120;

// ---------------- PID ----------------
const float KP = 0.04f;
const float KD = 0.0003f;
const float KI = 0.0f;
const float SUPPLY_VOLTAGE = 12.0f;
const float BASE_CMD = 2.0f;

long  targetPosition = FIRST_BUTTON_POSITION;
float positionError  = 0;
float integralError  = 0;
float velocityError  = 0;
float desiredVoltage = 0;
int   motorCommand   = 0;

unsigned long executionDuration = 0;
unsigned long lastExecutionTime = 0;

// ---------------- PINS ----------------
const int PIN_NR_ENCODER_A = 2;
const int PIN_NR_ENCODER_B = 3;

// LIMIT SWITCH AT POS1 (LEFT HARD STOP)
const int PIN_NRL_LIMIT_SWITCH = 8;

// Motor driver pins
const int PIN_NR_PWM_OUTPUT      = 11;
const int PIN_NR_PWM_DIRECTION_1 = 12;
const int PIN_NR_PWM_DIRECTION_2 = 13;

// ---------------- PLAYING FIELD SENSOR PINS ----------------
const int PIN_SENSE_BLUE   = A0;
const int PIN_SENSE_RED    = A1;
const int PIN_SENSE_YELLOW = A2;
const int PIN_SENSE_GREEN  = A3; // physically connected, IGNORED in code

// ---------------- SOLENOID ----------------
const int PIN_SOLENOID_PWM = 6;

// ---------------- LIMIT SWITCH SETTINGS ----------------
// NOTE: with INPUT_PULLUP, many limit switches read LOW when pressed.
// If yours reads HIGH when pressed, set this false.
const bool LIMIT_ACTIVE_LOW = false;

// Back off right a bit after Pos1 capture
const int POS1_RELEASE_COUNTS = 12;
bool pos1Releasing = false;

// HOLD at Pos1 briefly after firing
bool pos1HoldForPunch = false;
unsigned long pos1HoldStartUs = 0;
const unsigned long POS1_HOLD_US = 90000UL;

// Gentle backoff PWM used during release
const int LIMIT_BACKOFF_PWM = 160;

// ---------------- POS3 (soft stop) ----------------
const int POS3_SLOW_ZONE  = 320;
const int POS3_MAX_PWM    = 45;
const int POS3_HARD_GUARD = 5;

// ---------------- POS1 soft stop + guard ----------------
const int POS1_SLOW_ZONE  = 300;
const int POS1_MAX_PWM    = 60;
const int POS1_HARD_GUARD = 15;

// ---------------- POS2 soft stop ----------------
const int POS2_SLOW_ZONE  = 200;
const int POS2_MAX_PWM    = 85;

// ---------------- POS2 ANTI-STALL (NEW, FIXED) ----------------
// Detect “stuck” based on encoder motion (not velocity math)
// If we are targeting Pos2 and not in-band, and we haven’t moved enough,
// apply a short kick in the correct direction.
//
// Tune knobs (safe):
// - POS2_STALL_WINDOW_US : how long to wait before declaring stall
// - POS2_STALL_MIN_MOVE  : how many counts counts as “movement”
// - POS2_KICK_PWM        : how hard the kick is
// - POS2_KICK_US         : how long the kick lasts
const unsigned long POS2_STALL_WINDOW_US = 250000UL; // 250 ms
const long          POS2_STALL_MIN_MOVE  = 6;        // counts
const int           POS2_KICK_PWM        = 140;      // stronger than your cap; only during kick
const unsigned long POS2_KICK_US         = 60000UL;  // 60 ms
const unsigned long POS2_KICK_COOLDOWN_US= 120000UL; // 120 ms between kicks (prevents buzzing)

long pos2StallRefPos = 0;
unsigned long pos2StallRefUs = 0;

bool pos2Kicking = false;
unsigned long pos2KickStartUs = 0;
unsigned long pos2LastKickUs = 0;

// ---------------- POS1 BRAKE PULSE ----------------
bool pos1Braking = false;
unsigned long pos1BrakeStartUs = 0;

const long  POS1_BRAKE_ZONE_COUNTS = 430;
const float POS1_BRAKE_VEL_THRESH  = 140.0f;
const unsigned long POS1_BRAKE_TIME_US = 60000UL;

const float POS1_BRAKE_DV = 2.0f;
const int   POS1_BRAKE_MAX_PWM = 90;

// ---------------- PLAYING FIELD LOGIC ----------------
int SENSOR_THRESH = 350;
unsigned long lastSensorPickUs = 0;
const unsigned long SENSOR_HOLD_US = 100000UL;

int desiredStateFromField = FIRST_BUTTON;

// ---------------- SOLENOID FIRE CONTROL ----------------
bool solenoidPulsing = false;
unsigned long solenoidPulseStartUs = 0;
unsigned long solenoidLastFireUs = 0;

const unsigned long SOLENOID_PULSE_US     = 70000UL;
const unsigned long SOLENOID_COOLDOWN_US  = 250000UL;

// ---------------- Helpers ----------------
static inline void setMotorDirectionFromDV(float dv) {
  if (dv >= 0) {
    digitalWrite(PIN_NR_PWM_DIRECTION_2, HIGH);
    digitalWrite(PIN_NR_PWM_DIRECTION_1, LOW);
  } else {
    digitalWrite(PIN_NR_PWM_DIRECTION_2, LOW);
    digitalWrite(PIN_NR_PWM_DIRECTION_1, HIGH);
  }
}

static inline long readMotorPositionAtomic() {
  noInterrupts();
  long mp = motorPosition;
  interrupts();
  return mp;
}

static inline bool readLimitPressed() {
  bool raw = digitalRead(PIN_NRL_LIMIT_SWITCH);
  return LIMIT_ACTIVE_LOW ? (raw == LOW) : (raw == HIGH);
}

// ---------------- Encoder ISR ----------------
void updateMotorPosition() {
  encoderStatus <<= 1;
  encoderStatus |= digitalRead(2);
  encoderStatus <<= 1;
  encoderStatus |= digitalRead(3);
  encoderStatus &= 15;

  if (encoderStatus == 2 || encoderStatus == 4 ||
      encoderStatus == 11 || encoderStatus == 13) {
    motorPosition++;
  } else {
    motorPosition--;
  }
}

// ---------------- Solenoid ----------------
void solenoidUpdate(unsigned long now) {
  if (!solenoidPulsing) return;

  if ((now - solenoidPulseStartUs) < SOLENOID_PULSE_US) {
    analogWrite(PIN_SOLENOID_PWM, 255);
  } else {
    analogWrite(PIN_SOLENOID_PWM, 0);
    solenoidPulsing = false;
    solenoidLastFireUs = now;
  }
}

void solenoidFire(unsigned long now) {
  if (solenoidPulsing) return;
  if ((now - solenoidLastFireUs) < SOLENOID_COOLDOWN_US) return;

  solenoidPulsing = true;
  solenoidPulseStartUs = now;
}

// ---------------- Field sensor selection ----------------
void updateDesiredStateFromField(unsigned long now) {
  if ((now - lastSensorPickUs) < SENSOR_HOLD_US) return;

  int b = analogRead(PIN_SENSE_BLUE);
  int r = analogRead(PIN_SENSE_RED);
  int y = analogRead(PIN_SENSE_YELLOW);

  Serial.print("SENS b/r/y: ");
  Serial.print(b); Serial.print(" ");
  Serial.print(r); Serial.print(" ");
  Serial.println(y);

  int vmax = b;
  int which = 0;
  if (r > vmax) { vmax = r; which = 1; }
  if (y > vmax) { vmax = y; which = 2; }

  if (vmax < SENSOR_THRESH) return;

  if      (which == 0) desiredStateFromField = FIRST_BUTTON;
  else if (which == 1) desiredStateFromField = SECOND_BUTTON;
  else if (which == 2) desiredStateFromField = THIRD_BUTTON;

  lastSensorPickUs = now;
}

// ---------------- Debug print ----------------
void printStateToSerial(long mp) {
  Serial.print("State# "); Serial.print(state);
  Serial.print(" MP ");    Serial.print(mp);
  Serial.print(" TP ");    Serial.print(targetPosition);
  Serial.print(" VEL ");   Serial.print(motorVelocity);
  Serial.print(" DV ");    Serial.print(desiredVoltage);
  Serial.print(" CMD ");   Serial.print(motorCommand);
  Serial.print(" LIM ");   Serial.print(readLimitPressed() ? 1 : 0);
  Serial.print(" P1H ");   Serial.print(pos1HoldForPunch ? 1 : 0);
  Serial.print(" P1REL "); Serial.print(pos1Releasing ? 1 : 0);
  Serial.print(" P1BRK "); Serial.print(pos1Braking ? 1 : 0);
  Serial.print(" DES ");   Serial.print(desiredStateFromField);
  Serial.print(" SOL ");   Serial.print(solenoidPulsing ? 1 : 0);
  Serial.print(" P2K ");   Serial.print(pos2Kicking ? 1 : 0);
  Serial.println();
}

void setup() {
  pinMode(PIN_NR_ENCODER_A, INPUT);
  pinMode(PIN_NR_ENCODER_B, INPUT);

  pinMode(PIN_NRL_LIMIT_SWITCH, INPUT_PULLUP);

  pinMode(PIN_NR_PWM_OUTPUT, OUTPUT);
  pinMode(PIN_NR_PWM_DIRECTION_1, OUTPUT);
  pinMode(PIN_NR_PWM_DIRECTION_2, OUTPUT);

  pinMode(PIN_SOLENOID_PWM, OUTPUT);
  analogWrite(PIN_SOLENOID_PWM, 0);

  digitalWrite(PIN_NR_ENCODER_A, HIGH);
  digitalWrite(PIN_NR_ENCODER_B, HIGH);

  attachInterrupt(0, updateMotorPosition, CHANGE);
  attachInterrupt(1, updateMotorPosition, CHANGE);

  Serial.begin(115200);
  Serial.println("State-machine + field (GREEN IGNORED) + solenoid running. LIMIT=POS1");

  noInterrupts();
  motorPosition = FIRST_BUTTON_POSITION;
  interrupts();

  state = FIRST_BUTTON;

  analogWrite(PIN_NR_PWM_OUTPUT, 0);

  previousMotorPosition = readMotorPositionAtomic();
  previousVelCompTime = micros();
  lastExecutionTime = micros();

  // Pos2 anti-stall init
  pos2StallRefPos = readMotorPositionAtomic();
  pos2StallRefUs = micros();
  pos2Kicking = false;
  pos2KickStartUs = 0;
  pos2LastKickUs = 0;
}

void loop() {
  unsigned long now = micros();

  solenoidUpdate(now);

  executionDuration = now - lastExecutionTime;
  lastExecutionTime = now;

  long mp = readMotorPositionAtomic();

  updateDesiredStateFromField(now);

  if      (desiredStateFromField == FIRST_BUTTON)  state = FIRST_BUTTON;
  else if (desiredStateFromField == SECOND_BUTTON) state = SECOND_BUTTON;
  else if (desiredStateFromField == THIRD_BUTTON)  state = THIRD_BUTTON;

  // target assignment
  if      (state == FIRST_BUTTON)  targetPosition = FIRST_BUTTON_POSITION;
  else if (state == SECOND_BUTTON) targetPosition = SECOND_BUTTON_POSITION;
  else if (state == THIRD_BUTTON)  targetPosition = THIRD_BUTTON_POSITION;

  // Velocity estimate
  if ((labs(mp - previousMotorPosition) > MIN_VEL_COMP_COUNT) ||
      ((now - previousVelCompTime) > (unsigned long)MIN_VEL_COMP_TIME)) {

    unsigned long dt = now - previousVelCompTime;
    if (dt > 0) motorVelocity = (float)(mp - previousMotorPosition) * 1000000.0f / (float)dt;
    else motorVelocity = 0.0f;

    previousMotorPosition = mp;
    previousVelCompTime = now;
  }

  bool limitPressed = readLimitPressed();

  bool litThisPosition =
      (state == FIRST_BUTTON  && desiredStateFromField == FIRST_BUTTON) ||
      (state == SECOND_BUTTON && desiredStateFromField == SECOND_BUTTON) ||
      (state == THIRD_BUTTON  && desiredStateFromField == THIRD_BUTTON);

  // -------------------- POS1 LIMIT CAPTURE (with punch hold) --------------------
  if (limitPressed && state == FIRST_BUTTON) {
    noInterrupts();
    motorPosition = FIRST_BUTTON_POSITION;
    interrupts();

    integralError = 0;
    analogWrite(PIN_NR_PWM_OUTPUT, 0);

    if (litThisPosition) {
      solenoidFire(now);
      pos1HoldForPunch = true;
      pos1HoldStartUs = now;
    } else {
      pos1HoldForPunch = false;
    }

    pos1Releasing = true;

    printStateToSerial(readMotorPositionAtomic());
    return;
  }

  if (pos1HoldForPunch) {
    analogWrite(PIN_NR_PWM_OUTPUT, 0);
    if ((now - pos1HoldStartUs) >= POS1_HOLD_US) {
      pos1HoldForPunch = false;
    }
    printStateToSerial(mp);
    return;
  }

  if (pos1Releasing) {
    long releaseTarget = FIRST_BUTTON_POSITION + POS1_RELEASE_COUNTS;

    setMotorDirectionFromDV(+1.0f);
    analogWrite(PIN_NR_PWM_OUTPUT, LIMIT_BACKOFF_PWM);

    if (mp >= releaseTarget) {
      analogWrite(PIN_NR_PWM_OUTPUT, 0);
      pos1Releasing = false;
      integralError = 0;
      pos1Braking = false;
    }

    printStateToSerial(mp);
    return;
  }

  // -------------------- Controller --------------------
  positionError = (float)(targetPosition - mp);
  integralError += positionError * (float)(executionDuration) / 1000000.0f;
  velocityError = -motorVelocity;

  desiredVoltage = KP * positionError + KI * integralError + KD * velocityError;

  if (positionError < -5) desiredVoltage -= BASE_CMD;
  if (positionError > +5) desiredVoltage += BASE_CMD;

  if (fabs(desiredVoltage) > SUPPLY_VOLTAGE) {
    integralError -= positionError * (float)(executionDuration) / 1000000.0f;
  }

  if (mp >= (THIRD_BUTTON_POSITION + POS3_HARD_GUARD) && desiredVoltage > 0) desiredVoltage = 0.0f;
  if (mp <= (FIRST_BUTTON_POSITION - POS1_HARD_GUARD)  && desiredVoltage < 0) desiredVoltage = 0.0f;

  motorCommand = (int)(fabs(desiredVoltage) * 255.0f / SUPPLY_VOLTAGE);
  if (motorCommand > 255) motorCommand = 255;

  // Soft-stops (Pos3 / Pos1 existing)
  if (desiredVoltage > 0 && mp > (THIRD_BUTTON_POSITION - POS3_SLOW_ZONE)) {
    if (motorCommand > POS3_MAX_PWM) motorCommand = POS3_MAX_PWM;
  }
  if (desiredVoltage < 0 && mp < (FIRST_BUTTON_POSITION + POS1_SLOW_ZONE)) {
    if (motorCommand > POS1_MAX_PWM) motorCommand = POS1_MAX_PWM;
  }

  // ---------------- POS2 soft stop (DIRECTIONAL) ----------------
  // Only cap PWM when approaching Pos2 from the RIGHT side (mp > Pos2) moving LEFT.
  // This avoids "always from left" behavior caused by choking motion on both sides.
  if (state == SECOND_BUTTON) {
    long e2 = labs(mp - SECOND_BUTTON_POSITION);

    bool approachingFromRight = (mp > SECOND_BUTTON_POSITION) && (desiredVoltage < 0);
    // If you instead want to cap only when approaching from LEFT, flip the condition:
    // bool approachingFromLeft = (mp < SECOND_BUTTON_POSITION) && (desiredVoltage > 0);
    if (approachingFromRight && e2 < POS2_SLOW_ZONE) {
      if (motorCommand > POS2_MAX_PWM) motorCommand = POS2_MAX_PWM;
    }
  }


  // Pos1 brake pulse
  bool nearPos1 = (mp < (FIRST_BUTTON_POSITION + POS1_BRAKE_ZONE_COUNTS));
  if (!pos1Braking && nearPos1 && desiredVoltage < 0 && (motorVelocity < -POS1_BRAKE_VEL_THRESH)) {
    pos1Braking = true;
    pos1BrakeStartUs = now;
  }

  if (pos1Braking) {
    if ((now - pos1BrakeStartUs) < POS1_BRAKE_TIME_US) {
      int cmdBrake = (int)(fabs(POS1_BRAKE_DV) * 255.0f / SUPPLY_VOLTAGE);
      if (cmdBrake > POS1_BRAKE_MAX_PWM) cmdBrake = POS1_BRAKE_MAX_PWM;

      setMotorDirectionFromDV(POS1_BRAKE_DV);
      analogWrite(PIN_NR_PWM_OUTPUT, cmdBrake);
      printStateToSerial(mp);
      return;
    } else {
      pos1Braking = false;
    }
  }

  // ---------------- POS2 ANTI-STALL (NEW, ACTUALLY FIXES "SITTING THERE") ----------------
  bool inBand = (labs(mp - targetPosition) <= TARGET_BAND);

  // Reset stall reference if we leave Pos2
  if (state != SECOND_BUTTON) {
    pos2StallRefPos = mp;
    pos2StallRefUs = now;
    pos2Kicking = false;
  }

  // Update stall reference if we moved enough
  if (state == SECOND_BUTTON) {
    if (labs(mp - pos2StallRefPos) >= POS2_STALL_MIN_MOVE) {
      pos2StallRefPos = mp;
      pos2StallRefUs = now;
    }
  }

  // Start a kick if we're trying for Pos2, not in band, and motion hasn't happened recently
  if (state == SECOND_BUTTON && !inBand) {
    bool stalled = (now - pos2StallRefUs) > POS2_STALL_WINDOW_US;

    if (!pos2Kicking && stalled && (now - pos2LastKickUs) > POS2_KICK_COOLDOWN_US) {
      pos2Kicking = true;
      pos2KickStartUs = now;
      pos2LastKickUs = now;

      // dump integrator so it doesn't “fight” right after the kick
      integralError = 0;
    }
  }

  // If we're in the middle of a kick, override motor output and RETURN
  if (pos2Kicking) {
    if ((now - pos2KickStartUs) < POS2_KICK_US) {
      // kick direction = toward target
      float dir = (targetPosition - mp) >= 0 ? +1.0f : -1.0f;
      setMotorDirectionFromDV(dir);
      analogWrite(PIN_NR_PWM_OUTPUT, POS2_KICK_PWM);

      printStateToSerial(mp);
      return;
    } else {
      pos2Kicking = false;
      // refresh stall timer after kick
      pos2StallRefPos = mp;
      pos2StallRefUs = now;
    }
  }

  // -------------------- Motor output --------------------
  setMotorDirectionFromDV(desiredVoltage);
  analogWrite(PIN_NR_PWM_OUTPUT, motorCommand);

  // -------------------- Solenoid fire (original behavior) --------------------
  if (inBand && litThisPosition) {
    solenoidFire(now);
  }

  printStateToSerial(mp);
}