#include <Arduino.h>
#include <esp_arduino_version.h>
#include <Preferences.h>
#include <ctype.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

// Arduino-ESP32 2.x / 3.x. Serial: 115200 baud, newline enabled.
// Commands: 1 F 100 | 1 R 100 | 1 S | STOP
// POT: median of 5 samples, then two matching medians (within 20 counts). r4: the confirmed value moves at
// most 10 counts per 5 ms (motor-current bursts while the steering motor runs).
// Limits require at least 4 fresh confirmations spanning at least 30 ms.
// Potentiometer: outer terminals to 3.3V/GND, wiper to GPIO6.
// POT = read once, POT ON / POT OFF = enable/disable 200 ms reporting.
// Motors: 1=steering, 2=left wheel, 3=right wheel. PWM: 0..255.
// Steering stops after 1000 ms. A new command after stopping can restart it.
// GPIO3 and GPIO46 are strapping pins; external wiring can affect boot.
// Angle commands: LEFT 10 / RIGHT 15 / CENTER (0..20 degrees).
// Angle targets remain active until STOP, manual steering, or a safety fault.
// Confirmed direction: F=RIGHT, R=LEFT (optional override: DIR F LEFT).
// Quiet-sample operating limits, inside observed rebound/loss-of-progress onset.
// Command scale: RIGHT 20=CAL RIGHT, CENTER=CAL CENTER, LEFT 20=CAL LEFT (defaults 1681 / 1900 / 2180).
// +/-20 is a command scale; physical wheel degrees need external measurement.
// Absolute angles: ANGLE +10 = right 10, ANGLE -10 = left 10.
// Repeating a target never adds an angle to the current position.
// Runtime calibration (CAL_RUNTIME=1, proposal 2026-11-16):
// The CAL marks are variables, loaded at boot from NVS (Preferences "steer_cal");
// the compile-time values are the defaults. Hard guards: RIGHT >= 1300, LEFT <= 2600,
// CENTER 1850..2150 (r2; 1800..2000 before), at least 150 counts on each side of CENTER.
// POT readings outside 1200..2700 (hard guards +/- POT_LIMIT_MARGIN) are invalid.
// CAL commands run only with every motor stopped (no hold, no test, motors 2/3 off >= 1 s):
//   CAL | CAL CENTER | CAL SET RIGHT n | CAL SET LEFT n | CAL SET CENTER n | CAL SAVE | CAL DEFAULT
//   CAL FIND LEFT | CAL FIND RIGHT: outward scan of motor 1 only, PWM 100, 100 ms pulses,
//   650 ms unpowered settle. Stops at a >=20-count rebound, <=3 counts retained progress,
//   a hard guard, the pulse/time budget, an invalid POT or any serial input (STOP).
//   Reports each settled sample and 'CAL FOUND <side> POT=...'; never changes CAL by itself.
//   CAL FIND LEFT 60: the same scan with 60 ms pulses (40..100) for a finer end.
// Smooth hold (SMOOTH=1, proposal 2026-11-16 evening; SM OFF returns to the pulse hold above):
// The ANGLE hold drives the steering motor continuously and reads the POT while powered (a capacitor on the wiper,
// 2026-11-16). PWM = floor + (PWM_MAX - floor) * min(1, (|error| - STOP_TOL) / SLOW), rising at most RAMP per 10 ms.
// The driver is switched off (coast) within STOP_TOL counts or when the target is passed; after SETTLE_MS unpowered
// the settled error decides on a correction run (error > RESTART_TOL). No 4-count progress for STALL_MS raises the
// floor by BOOST; still none at PWM_MAX cancels the hold (no force retry). One continuous run at most MAX_RUN_MS;
// four runs without reaching the target cancel the hold. A new target in the running direction is taken over
// without stopping; a reversal waits until the driver has been off 60 ms. Parameters: SM / SM SET name n / SM SAVE / SM DEFAULT / SM ON|OFF.
// TRACE ON [ms] prints DATA,ms,raw,filtered,steer_on,age_ms,steer_pwm,target every 10 ms (100..30000 ms, TRACE OFF).
// r2: BRAKE_MS (default 40) brakes the motor at the end of each run (EN high, both PWM 0); centre guard 1850..2150.
// r5: QUIET_MS (default 15) / QUIET_US (default 1500): while a smooth run drives, the driver is off for QUIET_US every
// QUIET_MS and the run uses the POT read then (no motor current). QUIET_MS 0 turns it off.

struct Motor {
  uint8_t ren, rpwm, len, lpwm;
  int direction;
};

Motor motors[] = {
  {16, 17, 18, 8, 0},
  {46, 3, 9, 10, 0},
  {12, 11, 13, 14, 0}
};

constexpr uint32_t PWM_FREQ = 20000;
constexpr uint8_t PWM_BITS = 8;
constexpr uint32_t STEER_MAX_MS = 1000;
// Drive watchdog (proposal 2026-11-16): motors 2 and 3 stop when no drive command ('2 F 100', '3 R 80', '2 S')
// and no 'HB' line came for this long. The host sends HB about every 100 ms while it wants the drive.
constexpr uint32_t DRIVE_WATCHDOG_MS = 300;
uint32_t driveCommandMs = 0;
// Last time motor 2 or 3 stopped after running (calibration needs them off for CAL_DRIVE_QUIET_MS).
uint32_t driveActiveMs = 0;
bool driveEverActive = false;
constexpr uint8_t POT_PIN = 6;
// Compile-time defaults of the CAL marks (rebound-aware operating references, REBOUND_CALIBRATION.md).
constexpr int DEFAULT_RIGHT_LIMIT = 1681;
constexpr int DEFAULT_CENTER = 1900;
constexpr int DEFAULT_LEFT_LIMIT = 2180;
// Hard guards: no CAL mark, calibration scan or valid POT reading goes beyond these.
constexpr int CAL_HARD_RIGHT_MIN = 1300;
constexpr int CAL_HARD_LEFT_MAX = 2600;
constexpr int CAL_CENTER_MIN = 1850;
constexpr int CAL_CENTER_MAX = 2150;
constexpr int CAL_MIN_SPAN = 150;
// Runtime CAL marks: RIGHT 20 = steerRightLimit, CENTER = steerCenter, LEFT 20 = steerLeftLimit.
int steerRightLimit = DEFAULT_RIGHT_LIMIT;
int steerCenter = DEFAULT_CENTER;
int steerLeftLimit = DEFAULT_LEFT_LIMIT;
// 0 = compile-time defaults (nothing stored), 1 = the values stored in NVS, 2 = changed since the last CAL SAVE.
uint8_t calStore = 0;
Preferences calPrefs;
// Calibration scan types (declared here, before the prototypes the Arduino builder adds).
enum CalWait : uint8_t { CAL_OK, CAL_INPUT, CAL_INVALID, CAL_UNSETTLED };
struct CalPeak {
  bool right;
  int first;
  int second;
};
// 1 = F turns right, -1 = R turns right, 0 = direction unconfirmed.
// User confirmed F turns right. Sensor values decrease toward the right.
int steerRightDirection = 1;
constexpr int STEER_TARGET_TOLERANCE = 10;
constexpr int STEER_RESTART_TOLERANCE = 16;
constexpr int STEER_POSITION_PWM = 100;
bool steerTargetActive = false;
bool steerTestActive = false;
int steerTestStartValue = 0;
int steerTarget = DEFAULT_CENTER;
// Closed-loop steering uses quiet samples after each short output pulse.
uint8_t steerPhase = 0;  // 0=idle, 1=pulse, 2=release/settle
uint32_t steerPulseMs = 0;
uint32_t steerSettleMs = 0;
uint32_t steerCorrectionDriveMs = 0;
int steerPulseBefore = DEFAULT_CENTER;
int steerPulsePeak = DEFAULT_CENTER;
int steerPulseDirection = 0;
uint8_t steerNoProgress = 0;
bool steerPulsePending = false;
constexpr uint32_t STEER_SETTLE_MS = 300;
constexpr int STEER_REBOUND_MAX = 20;
// ---- Smooth hold (SMOOTH=1) ----
struct SmoothParams {
  int pwmMin, pwmMax, slow, stopTol, restartTol, ramp, settleMs, stallMs, boost, maxRunMs, brakeMs, quietMs, quietUs;
};
constexpr SmoothParams SM_DEFAULTS = {60, 100, 120, 6, 16, 12, 120, 200, 15, 5000, 40, 15, 1500};
struct SmoothLimit {
  const char *name;
  int lo, hi;
};
constexpr int SM_PARAM_COUNT = 13;
const SmoothLimit SM_LIMITS[SM_PARAM_COUNT] = {
    {"PWM_MIN", 20, 150},    {"PWM_MAX", 40, 160}, {"SLOW", 20, 400},      {"STOP_TOL", 3, 30},
    {"RESTART_TOL", 5, 60},  {"RAMP", 1, 100},     {"SETTLE_MS", 40, 1000}, {"STALL_MS", 80, 1000},
    {"BOOST", 1, 60},        {"MAX_RUN_MS", 300, 8000}, {"BRAKE_MS", 0, 200}, {"QUIET_MS", 0, 50},
    {"QUIET_US", 200, 3000}};
constexpr uint8_t SM_NVS_VERSION = 1;
const char *const SM_NVS_NAMESPACE = "steer_sm";
constexpr int SM_PROGRESS_COUNTS = 4;
constexpr uint8_t SM_MAX_RUNS = 4;
constexpr uint32_t SM_REVERSE_PAUSE_MS = 60;
constexpr uint32_t SM_TICK_MS = 10;
SmoothParams sm = SM_DEFAULTS;
bool smoothMode = true;
uint8_t smStore = 0;   // 0 = defaults, 1 = NVS, 2 = changed since SM SAVE
uint8_t smPhase = 0;   // 0 = idle/monitor, 1 = driving, 2 = settling after a run
uint32_t steerOffMs = 0;  // when the steering driver last went off after running (reversal pause)
int smDir = 0;
int smPwm = 0;
int smFloor = 0;
uint32_t smRunStart = 0, smLimitStart = 0, smTickMs = 0, smProgressMs = 0, smSettleStart = 0, smDriveMs = 0;
int smProgressRef = 0, smRunStartPot = 0, smPeak = 0;
uint8_t smRuns = 0;
bool smFresh = false;  // a new target not reached yet: any error above STOP_TOL starts a run
bool smBraking = false;  // EN high, both PWM 0 after a run (dynamic brake) until BRAKE_MS
int smQuietPot = -1;      // r5: last POT median read with the steering driver off during a run
uint32_t smQuietMs = 0;
int steerPwmNow = 0;   // PWM on the steering driver (0 = off), for TRACE
bool traceOn = false;
uint32_t traceUntil = 0, traceLastMs = 0;
bool potStreaming = false;
uint32_t potReportMs = 0;
uint32_t steerStartMs = 0;
uint32_t steerStoppedMs = 0;
char buffer[64];
size_t used = 0;
bool overflow = false;
bool ready = false;

// Core 2.x writes by channel; core 3.x writes by GPIO pin.
uint8_t pwmChannel(uint8_t pin) {
  const uint8_t pins[] = {17, 8, 3, 10, 11, 14};
  for (uint8_t i = 0; i < 6; ++i) {
    if (pins[i] == pin) return i;
  }
  return 255;
}

bool attachPwm(uint8_t pin) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return ledcAttach(pin, PWM_FREQ, PWM_BITS);
#else
  const uint8_t channel = pwmChannel(pin);
  if (channel == 255) return false;
  if (ledcSetup(channel, PWM_FREQ, PWM_BITS) == 0) return false;
  ledcWrite(channel, 0);
  ledcAttachPin(pin, channel);
  return true;
#endif
}

void writePwm(uint8_t pin, uint32_t duty) {
  if (duty && (pin == motors[0].rpwm || pin == motors[0].lpwm)) steerPwmNow = (int)duty;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  const uint8_t channel = pwmChannel(pin);
  if (channel != 255) ledcWrite(channel, duty);
#endif
}

void deenergizeMotor(int index) {
  Motor &m = motors[index];
  if (index != 0 && m.direction != 0) {
    driveActiveMs = millis();
    driveEverActive = true;
  }
  digitalWrite(m.ren, LOW);
  digitalWrite(m.len, LOW);
  writePwm(m.rpwm, 0);
  writePwm(m.lpwm, 0);
  if (index == 0) {
    if (m.direction != 0) steerOffMs = millis();
    steerPwmNow = 0;
  }
  m.direction = 0;
}

void stopMotor(int index) {
  deenergizeMotor(index);
  if (index == 0) {
    steerStoppedMs = millis();
    steerTargetActive = false;
    steerTestActive = false;
    steerPhase = 0;
    steerPulsePending = false;
    steerCorrectionDriveMs = 0;
    steerNoProgress = 0;
    smPhase = 0;
    smRuns = 0;
    smFresh = false;
    smBraking = false;
  }
}

void stopAll() {
  for (int i = 0; i < 3; ++i) stopMotor(i);
}

// Median filter rejects impulses before checking consecutive-value agreement.
constexpr uint32_t POT_SAMPLE_MS = 5;
constexpr uint32_t POT_STALE_MS = 100;
constexpr int POT_PAIR_TOLERANCE = 20;
constexpr int POT_LIMIT_MARGIN = 100;
constexpr int POT_MAX_STEP = 10;  // r4: slew limit 2 counts/ms since the last confirmation, at least 10
int potConfirmed = -1;
int lastRawPot = -1;
int potCandidate = -1;
uint32_t potSampleMs = 0;
uint32_t potConfirmedMs = 0;
bool potSampleStarted = false;
int potWindow[5];
uint8_t potWindowCount = 0;
uint8_t potWindowIndex = 0;
uint16_t rightLimitSamples = 0;
uint16_t leftLimitSamples = 0;
uint32_t rightLimitSince = 0;
uint32_t leftLimitSince = 0;
constexpr uint32_t LIMIT_CONFIRM_MS = 30;
constexpr uint16_t LIMIT_CONFIRM_SAMPLES = 4;

void resetLimitConfirmation() {
  rightLimitSamples = 0;
  leftLimitSamples = 0;
}

void updateLimitConfirmation(int value, uint32_t now) {
  if (value <= steerRightLimit) {
    if (rightLimitSamples == 0) rightLimitSince = now;
    if (rightLimitSamples < 1000) ++rightLimitSamples;
  } else rightLimitSamples = 0;
  if (value >= steerLeftLimit) {
    if (leftLimitSamples == 0) leftLimitSince = now;
    if (leftLimitSamples < 1000) ++leftLimitSamples;
  } else leftLimitSamples = 0;
}

bool confirmedLimit(bool right) {
  const uint16_t count = right ? rightLimitSamples : leftLimitSamples;
  const uint32_t since = right ? rightLimitSince : leftLimitSince;
  return count >= LIMIT_CONFIRM_SAMPLES &&
         (uint32_t)(potConfirmedMs - since) >= LIMIT_CONFIRM_MS;
}

bool plausiblePotValue(int value) {
  // The validity window follows the hard guards, not the CAL marks, so a wider calibration stays readable.
  return value > 100 && value < 4000 &&
         value > CAL_HARD_RIGHT_MIN - POT_LIMIT_MARGIN &&
         value < CAL_HARD_LEFT_MAX + POT_LIMIT_MARGIN;
}

int readPotValue() {
  const uint32_t now = millis();
  if (!potSampleStarted || (uint32_t)(now - potSampleMs) >= POT_SAMPLE_MS) {
    potSampleStarted = true;
    potSampleMs = now;
    const int raw = analogRead(POT_PIN);
    lastRawPot = raw;
    if (!plausiblePotValue(raw)) {
      potCandidate = -1;
      potWindowCount = 0;
      potWindowIndex = 0;
      resetLimitConfirmation();
    } else {
      potWindow[potWindowIndex] = raw;
      potWindowIndex = (potWindowIndex + 1) % 5;
      if (potWindowCount < 5) ++potWindowCount;
      if (potWindowCount == 5) {
        int sorted[5];
        memcpy(sorted, potWindow, sizeof(sorted));
        for (int i = 1; i < 5; ++i) {
          const int item = sorted[i];
          int j = i - 1;
          while (j >= 0 && sorted[j] > item) {
            sorted[j + 1] = sorted[j];
            --j;
          }
          sorted[j + 1] = item;
        }
        const int median = sorted[2];
        if (potCandidate >= 0 && abs(median - potCandidate) <= POT_PAIR_TOLERANCE) {
          int next = (median + potCandidate) / 2;
          // r4: motor-current bursts move the median for 10..20 ms; never follow faster than 2 counts/ms.
          if (potConfirmed >= 0 && (uint32_t)(now - potConfirmedMs) <= POT_STALE_MS) {
            const int limit = max(POT_MAX_STEP, (int)(2u * (uint32_t)(now - potConfirmedMs)));  // 2 counts/ms
            if (next > potConfirmed + limit) next = potConfirmed + limit;
            else if (next < potConfirmed - limit) next = potConfirmed - limit;
          }
          potConfirmed = next;
          potConfirmedMs = now;
          // Count fresh ADC confirmations, never repeated reads of cached data.
          updateLimitConfirmation(potConfirmed, now);
        } else resetLimitConfirmation();
        potCandidate = median;
      }
    }
  }
  // Brief spikes retain the last confirmed value. Prolonged loss is a fault.
  if (potConfirmed < 0 || (uint32_t)(now - potConfirmedMs) > POT_STALE_MS) {
    return -1;
  }
  return potConfirmed;
}

bool validPotValue(int value) {
  return plausiblePotValue(value);
}

float potToAngle(int value) {
  if (value <= steerCenter) {
    return 20.0f * (steerCenter - value) / (steerCenter - steerRightLimit);
  }
  return -20.0f * (value - steerCenter) / (steerLeftLimit - steerCenter);
}

const char *calStoreName() {
  return calStore == 1 ? "NVS" : calStore == 2 ? "UNSAVED" : "DEFAULT";
}

void printCal() {
  Serial.printf("CAL: RIGHT=%d CENTER=%d LEFT=%d MAX_COMMAND=20 STORE=%s GUARD=%d..%d (physical degrees unverified)\n",
                steerRightLimit, steerCenter, steerLeftLimit, calStoreName(), CAL_HARD_RIGHT_MIN, CAL_HARD_LEFT_MAX);
}

void printSteeringStatus() {
  const int value = readPotValue();
  Serial.printf("FW: ABS-HOLD-8-REBOUND-LIMITS F=RIGHT POT_DECREASES DRIVE_WD=300 CAL_RUNTIME=1 SMOOTH=%d\n",
                smoothMode ? 1 : 0);
  printCal();
  if (validPotValue(value)) {
    Serial.printf("STATUS: POT=%d COMMAND_EQUIV=%+.2f HOLD=%s TARGET_POT=%d TARGET_COMMAND=%+.2f\n",
                  value, potToAngle(value), steerTargetActive ? "ON" : "OFF",
                  steerTarget, potToAngle(steerTarget));
  } else Serial.printf("STATUS: INVALID POT=%d\n", value);
}

void printPot() {
  const int value = readPotValue();
  if (validPotValue(value)) {
    Serial.printf("POT: %d CENTER_OFFSET: %+d\n", value, value - steerCenter);
  }
  else Serial.println("POT: INVALID (IGNORED)");
}

bool steeringAllowed(int direction) {
  const int value = readPotValue();
  if (!validPotValue(value)) {
    stopMotor(0);
    Serial.println("STEER STOP: INVALID POT");
    return false;
  }
  if (steerRightDirection == 0) {
    stopMotor(0);
    Serial.println("STEER STOP: CONFIRM F/R DIRECTION FIRST");
    return false;
  }
  const bool right = direction == steerRightDirection;
  if (confirmedLimit(right)) {
    stopMotor(0);
    Serial.printf("STEER STOP: %s LIMIT POT=%d LIMIT=%d\n",
                  right ? "RIGHT" : "LEFT", value,
                  right ? steerRightLimit : steerLeftLimit);
    return false;
  }
  return true;
}

void updateSteeringHold();
void updateSmoothHold();
void traceTick();

void checkSteerTimeout() {
  if (steerTestActive) {
    const int value = readPotValue();
    if (!validPotValue(value) || confirmedLimit(true) || confirmedLimit(false)) {
      stopMotor(0);
      Serial.println("TEST STOP: POT INVALID OR LIMIT");
    } else if ((uint32_t)(millis() - steerStartMs) >= 150) {
      const int change = value - steerTestStartValue;
      stopMotor(0);
      Serial.printf("TEST STOP: POT CHANGE %+d\n", change);
      if (change <= -5) Serial.println("F appears RIGHT: confirm, then DIR F RIGHT");
      else if (change >= 5) Serial.println("F appears LEFT: confirm, then DIR F LEFT");
      else Serial.println("Direction unclear: movement too small");
    }
    return;
  }
  // The smooth hold limits its own runs (MAX_RUN_MS, stall check); manual steering and the pulse hold keep 1000 ms.
  if (motors[0].direction != 0 && !(steerTargetActive && smoothMode) &&
      (uint32_t)(millis() - steerStartMs) >= STEER_MAX_MS) {
    stopMotor(0);
    Serial.printf("STEER STOP: TIMEOUT 1000ms POT=%d TARGET=%d HOLD=OFF\n",
                  readPotValue(), steerTarget);
  }
  if (steerTargetActive) {
    if (smoothMode) updateSmoothHold();
    else updateSteeringHold();
  }
  else if (motors[0].direction != 0) steeringAllowed(motors[0].direction);
}

void checkDriveWatchdog() {
  if ((motors[1].direction != 0 || motors[2].direction != 0) &&
      (uint32_t)(millis() - driveCommandMs) >= DRIVE_WATCHDOG_MS) {
    stopMotor(1);
    stopMotor(2);
    Serial.printf("DRIVE STOP: WATCHDOG %lums\n", (unsigned long)DRIVE_WATCHDOG_MS);
  }
}

void driveMotor(int index, int direction, int pwm) {
  Motor &m = motors[index];
  if (index == 0 && steerTestActive) stopMotor(0);
  if (pwm == 0) {
    stopMotor(index);
    return;
  }

  const bool wasRunning = m.direction != 0;
  if (wasRunning && m.direction != direction) {
    stopMotor(index);
    // Keep checking steering while another motor changes direction.
    const uint32_t pauseStart = millis();
    while ((uint32_t)(millis() - pauseStart) < 20) {
      checkSteerTimeout();
      checkDriveWatchdog();
      delay(1);
    }
  }

  digitalWrite(m.ren, LOW);
  digitalWrite(m.len, LOW);
  // Never drive RPWM and LPWM simultaneously.
  writePwm(m.rpwm, 0);
  writePwm(m.lpwm, 0);

  if (index == 0 && wasRunning &&
      (uint32_t)(millis() - steerStartMs) >= STEER_MAX_MS) {
    stopMotor(index);
    Serial.printf("STEER STOP: TIMEOUT 1000ms POT=%d TARGET=%d HOLD=OFF\n",
                  readPotValue(), steerTarget);
    return;
  }

  if (index == 0 && !steeringAllowed(direction)) return;

  if (direction == 1) writePwm(m.rpwm, pwm);
  else writePwm(m.lpwm, pwm);

  if (index == 0 && !wasRunning) steerStartMs = millis();
  digitalWrite(m.ren, HIGH);
  digitalWrite(m.len, HIGH);
  m.direction = direction;
}

void finishSteeringPulse() {
  steerCorrectionDriveMs += (uint32_t)(millis() - steerStartMs);
  deenergizeMotor(0);
  steerPhase = 2;
  steerSettleMs = millis();
  steerPulsePending = true;
}

void updateSteeringHold() {
  const uint32_t now = millis();
  const int value = readPotValue();
  if (!validPotValue(value)) {
    stopMotor(0);
    Serial.println("STEER HOLD CANCELLED: ADC STALE/INVALID");
    return;
  }
  if (steerPhase == 1) {
    const bool right = steerPulseDirection == steerRightDirection;
    steerPulsePeak = right ? min(steerPulsePeak, value) : max(steerPulsePeak, value);
    // Never chase a loaded reading. Release after <=80 ms, or sooner at a guard.
    if ((uint32_t)(now - steerStartMs) >= steerPulseMs ||
        (right && value <= steerRightLimit - 15) ||
        (!right && value >= steerLeftLimit + 15)) finishSteeringPulse();
    return;
  }
  if (steerPhase == 2) {
    // Include early unpowered travel and ADC-filter latency in the rebound peak.
    if (steerPulsePending && (uint32_t)(now - steerSettleMs) < 100) {
      const bool right = steerPulseDirection == steerRightDirection;
      steerPulsePeak = right ? min(steerPulsePeak, value) : max(steerPulsePeak, value);
    }
    if ((uint32_t)(now - steerSettleMs) < STEER_SETTLE_MS) return;
    steerPhase = 0;
  }
  const int error = steerTarget - value;
  if (steerPulsePending) {
    const bool right = steerPulseDirection == steerRightDirection;
    const int progress = right ? steerPulseBefore - value : value - steerPulseBefore;
    const int rebound = right ? value - steerPulsePeak : steerPulsePeak - value;
    steerPulsePending = false;
    Serial.printf("QUIET: POT=%d TARGET=%d PROGRESS=%d REBOUND=%d DRIVE_MS=%lu\n",
                  value, steerTarget, progress, rebound, steerCorrectionDriveMs);
    if (abs(error) > STEER_TARGET_TOLERANCE) {
      if (rebound >= STEER_REBOUND_MAX) {
        stopMotor(0);
        Serial.println("STEER HOLD CANCELLED: REBOUND (no force retry)");
        return;
      }
      steerNoProgress = progress < 3 ? steerNoProgress + 1 : 0;
      if (steerNoProgress >= 3) {
        stopMotor(0);
        Serial.println("STEER HOLD CANCELLED: NO QUIET PROGRESS");
        return;
      }
    }
  }
  if (abs(error) <= STEER_TARGET_TOLERANCE) {
    steerCorrectionDriveMs = 0;
    steerNoProgress = 0;
    return;  // Target reached: keep monitoring, with no powered preload.
  }
  // Ignore modest drift; a new target can be approached down to the stop tolerance.
  if (abs(error) <= STEER_RESTART_TOLERANCE && steerCorrectionDriveMs == 0) return;
  if (steerCorrectionDriveMs >= STEER_MAX_MS - 20) {
    stopMotor(0);
    Serial.println("STEER HOLD CANCELLED: 1000ms CORRECTION DRIVE BUDGET");
    return;
  }
  const bool right = error < 0;
  if ((right && value <= steerRightLimit) || (!right && value >= steerLeftLimit)) {
    stopMotor(0);
    Serial.println("STEER HOLD CANCELLED: QUIET OPERATING LIMIT");
    return;
  }
  steerPulseDirection = right ? steerRightDirection : -steerRightDirection;
  steerPulseBefore = value;
  steerPulsePeak = value;
  // Very short pulses failed to overcome static friction near the ends in testing.
  steerPulseMs = abs(error) > 30 ? 80 : 50;
  steerPulseMs = min(steerPulseMs, STEER_MAX_MS - steerCorrectionDriveMs);
  Motor &m = motors[0];
  digitalWrite(m.ren, LOW);digitalWrite(m.len, LOW);
  writePwm(m.rpwm, 0);writePwm(m.lpwm, 0);
  writePwm(steerPulseDirection == 1 ? m.rpwm : m.lpwm, STEER_POSITION_PWM);
  steerStartMs = millis();m.direction = steerPulseDirection;steerPhase = 1;
  digitalWrite(m.ren, HIGH);digitalWrite(m.len, HIGH);
}

// ---- Smooth hold (SMOOTH=1) ----
void smStartRun(int direction, int value, uint32_t now) {
  Motor &m = motors[0];
  digitalWrite(m.ren, LOW);
  digitalWrite(m.len, LOW);
  writePwm(m.rpwm, 0);
  writePwm(m.lpwm, 0);
  smBraking = false;
  smQuietPot = value;
  smQuietMs = now;
  smDir = direction;
  smFloor = sm.pwmMin;
  smPwm = sm.pwmMin;
  writePwm(direction == 1 ? m.rpwm : m.lpwm, smPwm);
  steerStartMs = now;
  m.direction = direction;
  digitalWrite(m.ren, HIGH);
  digitalWrite(m.len, HIGH);
  smRunStart = now;
  smLimitStart = now;
  smTickMs = now;
  smProgressMs = now;
  smProgressRef = value;
  smRunStartPot = value;
  smPeak = value;
  ++smRuns;
  smPhase = 1;
}

// r5: switch the steering driver off for QUIET_US (the motor coasts, no motor current), read the POT five times
// and keep the median (slew-limited as the confirmed value), then switch the driver on again with the same PWM.
void smQuietSample() {
  Motor &m = motors[0];
  digitalWrite(m.ren, LOW);
  digitalWrite(m.len, LOW);
  delayMicroseconds((uint32_t)sm.quietUs);
  int s[5];
  for (int i = 0; i < 5; ++i) s[i] = analogRead(POT_PIN);
  digitalWrite(m.ren, HIGH);
  digitalWrite(m.len, HIGH);
  for (int i = 1; i < 5; ++i) {
    const int item = s[i];
    int j = i - 1;
    while (j >= 0 && s[j] > item) {
      s[j + 1] = s[j];
      --j;
    }
    s[j + 1] = item;
  }
  const uint32_t now = millis();
  int v = s[2];
  if (plausiblePotValue(v)) {
    if (smQuietPot >= 0) {
      const int limit = max(POT_MAX_STEP, (int)(2u * (uint32_t)(now - smQuietMs)));
      if (v > smQuietPot + limit) v = smQuietPot + limit;
      else if (v < smQuietPot - limit) v = smQuietPot - limit;
    }
    smQuietPot = v;
  }
  smQuietMs = now;
}

void smEndRun(uint32_t now, int value) {
  smDriveMs += (uint32_t)(now - smRunStart);
  if (sm.brakeMs > 0) {
    // Dynamic brake: both inputs low with EN high = both low-side switches on (never a high side). Ends after
    // BRAKE_MS in updateSmoothHold, or at once by any stop (deenergizeMotor sets EN low).
    Motor &m = motors[0];
    writePwm(m.rpwm, 0);
    writePwm(m.lpwm, 0);
    steerPwmNow = 0;
    steerOffMs = now;
    m.direction = 0;
    smBraking = true;
  } else deenergizeMotor(0);
  smPhase = 2;
  smSettleStart = now;
  smPeak = value;
}

void smCancel(const char *why) {
  stopMotor(0);
  Serial.printf("STEER HOLD CANCELLED: %s\n", why);
}

void updateSmoothHold() {
  const uint32_t now = millis();
  const int value = readPotValue();
  if (!validPotValue(value)) {
    stopMotor(0);
    Serial.println("STEER HOLD CANCELLED: ADC STALE/INVALID");
    return;
  }
  const int error = steerTarget - value;               // > 0: the target is to the LEFT (POT increases)
  const bool runRight = smDir == steerRightDirection;  // the last/current run turns right (POT decreases)
  if (smPhase == 1) {
    // r5: the position of a run is the quiet read (driver off for QUIET_US every QUIET_MS); QUIET_MS 0 = the
    // filtered reading taken while powered (r4).
    if (sm.quietMs > 0 && (uint32_t)(now - smQuietMs) >= (uint32_t)sm.quietMs) smQuietSample();
    const int pos = (sm.quietMs > 0 && smQuietPot >= 0) ? smQuietPot : value;
    const int runError = steerTarget - pos;
    smPeak = runRight ? min(smPeak, pos) : max(smPeak, pos);
    // Never chase a reading past a CAL mark (as the pulse hold's guard).
    if ((runRight && pos <= steerRightLimit - 15) || (!runRight && pos >= steerLeftLimit + 15)) {
      smEndRun(now, pos);
      return;
    }
    const int along = runRight ? -runError : runError;  // remaining distance in the running direction
    if (along <= sm.stopTol) {                          // reached, or passed: brake, settle
      smEndRun(now, pos);
      return;
    }
    const int progress = runRight ? smProgressRef - pos : pos - smProgressRef;
    if (progress >= SM_PROGRESS_COUNTS) {
      smProgressRef = pos;
      smProgressMs = now;
    } else if ((uint32_t)(now - smProgressMs) >= (uint32_t)sm.stallMs) {
      if (smPwm >= sm.pwmMax) {
        smDriveMs += (uint32_t)(now - smRunStart);
        smCancel("STALL (no force retry)");
        return;
      }
      smFloor = min(sm.pwmMax, smFloor + sm.boost);  // battery voltage and load change the PWM that moves it
      smProgressMs = now;
      smProgressRef = pos;
    }
    if ((uint32_t)(now - smLimitStart) >= (uint32_t)sm.maxRunMs) {
      smDriveMs += (uint32_t)(now - smRunStart);
      smCancel("RUN TIME LIMIT");
      return;
    }
    if ((uint32_t)(now - smTickMs) >= SM_TICK_MS) {
      smTickMs = now;
      const float scale = min(1.0f, max(0.0f, (float)(along - sm.stopTol) / (float)sm.slow));
      const int want = smFloor + (int)lroundf((float)(sm.pwmMax - smFloor) * scale);
      smPwm = want > smPwm ? min(want, smPwm + sm.ramp) : want;
      Motor &m = motors[0];
      writePwm(smDir == 1 ? m.rpwm : m.lpwm, (uint32_t)smPwm);
    }
    return;
  }
  if (smPhase == 2) {
    if (smBraking && (uint32_t)(now - smSettleStart) >= (uint32_t)sm.brakeMs) {
      digitalWrite(motors[0].ren, LOW);
      digitalWrite(motors[0].len, LOW);
      smBraking = false;
    }
    // Include early unpowered travel and ADC-filter latency in the rebound peak.
    if ((uint32_t)(now - smSettleStart) < 100) smPeak = runRight ? min(smPeak, value) : max(smPeak, value);
    if ((uint32_t)(now - smSettleStart) < (uint32_t)sm.settleMs) return;
    smPhase = 0;
    smFresh = false;  // after a settled run only drift above RESTART_TOL starts another one
    const int progress = runRight ? smRunStartPot - value : value - smRunStartPot;
    const int rebound = runRight ? value - smPeak : smPeak - value;
    Serial.printf("QUIET: POT=%d TARGET=%d PROGRESS=%d REBOUND=%d DRIVE_MS=%lu\n", value, steerTarget, progress,
                  rebound, (unsigned long)smDriveMs);
    if (abs(error) > sm.restartTol && rebound >= STEER_REBOUND_MAX) {
      smCancel("REBOUND (no force retry)");
      return;
    }
  }
  if (abs(error) <= sm.stopTol || (!smFresh && abs(error) <= sm.restartTol)) {
    smFresh = false;
    smRuns = 0;
    return;  // target reached: keep monitoring, with no powered preload
  }
  if (smRuns >= SM_MAX_RUNS) {
    smCancel("NO CONVERGENCE (no force retry)");
    return;
  }
  const bool right = error < 0;
  if ((right && value <= steerRightLimit) || (!right && value >= steerLeftLimit)) {
    smCancel("QUIET OPERATING LIMIT");
    return;
  }
  const int direction = right ? steerRightDirection : -steerRightDirection;
  // A reversal waits until the driver has been off for SM_REVERSE_PAUSE_MS (the motor coasts down first).
  if (direction != smDir && (uint32_t)(now - steerOffMs) < SM_REVERSE_PAUSE_MS) return;
  smStartRun(direction, value, now);
}

void moveSteeringToAngle(bool left, float degrees) {
  if (!isfinite(degrees) || degrees < 0 || degrees > 20) {
    Serial.println("ERROR: angle must be 0..20 degrees");
    return;
  }
  if (steerRightDirection == 0) {
    stopMotor(0);
    Serial.println("ERROR: set confirmed direction: DIR F RIGHT / DIR F LEFT");
    return;
  }
  const int value = readPotValue();
  if (!validPotValue(value)) {
    stopMotor(0);
    Serial.println("STEER STOP: INVALID POT");
    return;
  }
  const int span = left ? steerLeftLimit - steerCenter
                        : steerRightLimit - steerCenter;
  // Absolute calibration from fixed center. Never accumulate from current POT.
  const int target = steerCenter + (int)lroundf(span * degrees / 20.0f);
  Serial.printf("ABS TARGET: %s COMMAND=%.1f POT=%d CURRENT=%d\n",
                left ? "LEFT" : "RIGHT", degrees, target, value);
  if (steerTargetActive && steerTarget == target) {
    Serial.println("OK: SAME ABSOLUTE TARGET (budget unchanged)");
    return;
  }
  if (smoothMode) {
    const int want = target < value ? steerRightDirection : -steerRightDirection;
    if (steerTargetActive && smPhase == 1 && motors[0].direction == smDir && want == smDir &&
        abs(target - value) > sm.stopTol) {
      // Same direction while driving: take the new target over without stopping.
      steerTarget = target;
      smRuns = 1;
      smFresh = true;
      smLimitStart = millis();
      Serial.printf("QUIET HOLD TARGET: %s %.1f POT=%d PWM=%d\n", left ? "LEFT" : "RIGHT", degrees, target, sm.pwmMax);
      return;
    }
    stopMotor(0);  // a reversal then waits SM_REVERSE_PAUSE_MS unpowered (updateSmoothHold)
    steerTarget = target;
    steerTargetActive = true;
    smFresh = true;
    smDriveMs = 0;
    Serial.printf("QUIET HOLD TARGET: %s %.1f POT=%d PWM=%d\n", left ? "LEFT" : "RIGHT", degrees, target, sm.pwmMax);
    return;
  }
  stopMotor(0);
  steerTarget = target;
  steerTargetActive = true;
  steerPhase = 2;
  steerSettleMs = millis();
  Serial.printf("QUIET HOLD TARGET: %s %.1f POT=%d PWM=%d\n",
                left ? "LEFT" : "RIGHT", degrees, target, STEER_POSITION_PWM);
}

void testSteeringForward() {
  stopMotor(0);
  const int value = readPotValue();
  if (!validPotValue(value) || value <= steerRightLimit + 10 ||
      value >= steerLeftLimit - 10) {
    Serial.println("ERROR: TEST requires steering away from both limits");
    return;
  }
  steerTestStartValue = value;
  steerStartMs = millis();
  steerTestActive = true;
  writePwm(motors[0].rpwm, 100);
  // LPWM was cleared by stopMotor; only RPWM is active.
  digitalWrite(motors[0].ren, HIGH);
  digitalWrite(motors[0].len, HIGH);
  motors[0].direction = 1;
  Serial.println("TEST F: PWM 100, MAX 150 MS");
}

// ---- Runtime calibration (CAL_RUNTIME=1) ----
// Scan method of REBOUND_CALIBRATION.md / rebound_measure.py: PWM 100 for 100 ms, driver off for 650 ms, settled =
// median of the fresh unpowered samples of the last 150 ms; stop at the first >=20-count rebound, <=3-count retained
// progress or a guard. The scan reports; only CAL SET / CAL CENTER / CAL DEFAULT change the marks.
constexpr int CAL_FIND_PWM = 100;
static_assert(CAL_FIND_PWM <= STEER_POSITION_PWM, "calibration never pushes harder than position control");
constexpr uint32_t CAL_FIND_PULSE_MS = 100;       // one outward pulse, at most (CAL FIND LEFT n: n = 40..100)
constexpr uint32_t CAL_FIND_PULSE_MIN_MS = 40;
constexpr uint32_t CAL_FIND_QUIET_MS = 650;       // driver fully off after each pulse
constexpr uint32_t CAL_SETTLE_WINDOW_MS = 150;    // settled = median of the fresh samples of the last 150 ms
constexpr uint32_t CAL_PEAK_TAIL_MS = 50;         // early release samples still count for the excursion peak
constexpr int CAL_SETTLE_MIN_SAMPLES = 8;
constexpr int CAL_SETTLE_SPREAD_MAX = 18;
constexpr int CAL_REBOUND_STOP = 20;              // >= 20 counts of springback: stop
constexpr int CAL_PROGRESS_STOP = 3;              // <= 3 counts of retained progress: stop
constexpr int CAL_GUARD_APPROACH = 15;            // no new pulse this close to a hard guard
constexpr uint8_t CAL_FIND_MAX_PULSES = 60;
constexpr uint32_t CAL_FIND_MAX_DRIVE_MS = 4000;  // powered time of one scan
constexpr uint32_t CAL_FIND_MAX_MS = 50000;       // whole scan
constexpr uint32_t CAL_DRIVE_QUIET_MS = 1000;     // motors 2/3 off at least this long before any CAL command
constexpr uint8_t CAL_NVS_VERSION = 1;
const char *const CAL_NVS_NAMESPACE = "steer_cal";
const char *const CAL_HELP =
    "Calibration: CAL / CAL CENTER / CAL SET RIGHT|LEFT|CENTER n / CAL SAVE / CAL DEFAULT / CAL FIND LEFT|RIGHT [ms]";
const char *const SM_HELP =
    "Smooth: SM / SM ON / SM OFF / SM SET name n / SM SAVE / SM DEFAULT; TRACE ON [ms] / TRACE OFF";

// nullptr when the three marks satisfy every hard guard, else the reason.
const char *calProblem(int right, int center, int left) {
  if (right < CAL_HARD_RIGHT_MIN) return "RIGHT BELOW HARD GUARD 1300";
  if (left > CAL_HARD_LEFT_MAX) return "LEFT ABOVE HARD GUARD 2600";
  if (center < CAL_CENTER_MIN || center > CAL_CENTER_MAX) return "CENTER OUTSIDE 1850..2150";
  if (center - right < CAL_MIN_SPAN) return "RIGHT SPAN BELOW 150";
  if (left - center < CAL_MIN_SPAN) return "LEFT SPAN BELOW 150";
  return nullptr;
}

void loadCalibration() {
  steerRightLimit = DEFAULT_RIGHT_LIMIT;
  steerCenter = DEFAULT_CENTER;
  steerLeftLimit = DEFAULT_LEFT_LIMIT;
  calStore = 0;
  if (!calPrefs.begin(CAL_NVS_NAMESPACE, true)) return;  // nothing stored yet
  const int version = calPrefs.getUChar("ver", 0);
  const int right = calPrefs.getInt("right", -1);
  const int center = calPrefs.getInt("center", -1);
  const int left = calPrefs.getInt("left", -1);
  calPrefs.end();
  if (version == 0 && right < 0 && center < 0 && left < 0) return;
  const char *problem = version != CAL_NVS_VERSION ? "VERSION OR INCOMPLETE SAVE" : calProblem(right, center, left);
  if (problem) {
    Serial.printf("CAL WARNING: STORED VALUES IGNORED (%s) RIGHT=%d CENTER=%d LEFT=%d\n", problem, right, center, left);
    return;
  }
  steerRightLimit = right;
  steerCenter = center;
  steerLeftLimit = left;
  calStore = 1;
}

bool saveCalibration() {
  if (!calPrefs.begin(CAL_NVS_NAMESPACE, false)) return false;
  // The version key goes last: an interrupted save is ignored at the next boot.
  calPrefs.remove("ver");
  const bool ok = calPrefs.putInt("right", steerRightLimit) == 4 && calPrefs.putInt("center", steerCenter) == 4 &&
                  calPrefs.putInt("left", steerLeftLimit) == 4 && calPrefs.putUChar("ver", CAL_NVS_VERSION) == 1;
  calPrefs.end();
  return ok;
}

bool clearCalibration() {
  if (!calPrefs.begin(CAL_NVS_NAMESPACE, false)) return false;
  const bool ok = calPrefs.clear();
  calPrefs.end();
  return ok;
}

// Every CAL command except the plain CAL print: all motors stopped, no hold or test, motors 2/3 off >= 1 s.
bool calIdle(const char *what) {
  const char *why = nullptr;
  if (motors[1].direction != 0 || motors[2].direction != 0) why = "DRIVE MOTOR 2/3 RUNNING";
  else if (driveEverActive && (uint32_t)(millis() - driveActiveMs) < CAL_DRIVE_QUIET_MS) why = "DRIVE STOPPED < 1000 MS";
  else if (steerTargetActive || steerTestActive || steerPhase != 0 || motors[0].direction != 0) why = "STEERING ACTIVE";
  else if (steerRightDirection == 0) why = "DIRECTION UNCONFIRMED";
  else if (!validPotValue(readPotValue())) why = "INVALID POT";
  if (why) {
    Serial.printf("CAL ERROR: %s REFUSED: %s (STOP first)\n", what, why);
    return false;
  }
  return true;
}

bool calApply(int right, int center, int left, const char *what) {
  const char *problem = calProblem(right, center, left);
  if (problem) {
    Serial.printf("CAL ERROR: %s REFUSED: %s (RIGHT=%d CENTER=%d LEFT=%d)\n", what, problem, right, center, left);
    return false;
  }
  steerRightLimit = right;
  steerCenter = center;
  steerLeftLimit = left;
  steerTarget = center;  // hold is off here; the target is only shown
  resetLimitConfirmation();
  calStore = 2;
  Serial.printf("OK: CAL %s RIGHT=%d CENTER=%d LEFT=%d (CAL SAVE keeps it)\n", what, right, center, left);
  printCal();
  return true;
}

const char *calWaitReason(CalWait w) {
  return w == CAL_INPUT ? "ABORTED_INPUT" : w == CAL_INVALID ? "INVALID_POT" : w == CAL_UNSETTLED ? "UNSETTLED" : "OK";
}

void calPeakReset(CalPeak &p, bool right, int value) {
  p.right = right;
  p.first = value;
  p.second = value;
}

// The second most outward fresh value rejects one outlier (rebound_measure.py: ordered[1] / ordered[-2]).
void calPeakAdd(CalPeak &p, int value) {
  if (p.right ? value < p.first : value > p.first) {
    p.second = p.first;
    p.first = value;
  } else if (p.right ? value < p.second : value > p.second) p.second = value;
}

int calSettleBuffer[64];

// Driver off for quietMs. Tracks the excursion peak over the first CAL_PEAK_TAIL_MS (when peak is given) and returns
// the median of the fresh unpowered samples of the last CAL_SETTLE_WINDOW_MS. Any serial input ends it at once.
CalWait calQuiet(uint32_t quietMs, CalPeak *peak, int &settled) {
  const uint32_t start = millis();
  uint32_t seen = potConfirmedMs;
  int count = 0;
  while ((uint32_t)(millis() - start) < quietMs) {
    if (Serial.available()) return CAL_INPUT;
    checkDriveWatchdog();
    const int value = readPotValue();
    traceTick();
    if (!validPotValue(value)) return CAL_INVALID;
    if (potConfirmedMs != seen) {
      seen = potConfirmedMs;
      const uint32_t at = (uint32_t)(millis() - start);
      if (peak && at <= CAL_PEAK_TAIL_MS) calPeakAdd(*peak, value);
      if (at + CAL_SETTLE_WINDOW_MS >= quietMs && count < 64) calSettleBuffer[count++] = value;
    }
    delay(1);
  }
  if (count < CAL_SETTLE_MIN_SAMPLES) return CAL_UNSETTLED;
  for (int i = 1; i < count; ++i) {
    const int item = calSettleBuffer[i];
    int j = i - 1;
    while (j >= 0 && calSettleBuffer[j] > item) {
      calSettleBuffer[j + 1] = calSettleBuffer[j];
      --j;
    }
    calSettleBuffer[j + 1] = item;
  }
  if (calSettleBuffer[count - 1] - calSettleBuffer[0] > CAL_SETTLE_SPREAD_MAX) return CAL_UNSETTLED;
  settled = calSettleBuffer[count / 2];
  return CAL_OK;
}

// One outward pulse of the steering motor only: CAL_FIND_PWM for at most CAL_FIND_PULSE_MS, cut short at a hard
// guard, an invalid POT or any serial input. The steering driver is off when it returns. Motors 2/3 are never touched.
CalWait calPulse(int direction, CalPeak &peak, uint32_t &driveMs, bool &guard, uint32_t pulseMs) {
  Motor &m = motors[0];
  digitalWrite(m.ren, LOW);
  digitalWrite(m.len, LOW);
  writePwm(m.rpwm, 0);
  writePwm(m.lpwm, 0);
  writePwm(direction == 1 ? m.rpwm : m.lpwm, CAL_FIND_PWM);
  const uint32_t start = millis();
  steerStartMs = start;
  m.direction = direction;
  digitalWrite(m.ren, HIGH);
  digitalWrite(m.len, HIGH);
  CalWait result = CAL_OK;
  uint32_t seen = potConfirmedMs;
  while ((uint32_t)(millis() - start) < pulseMs) {
    if (Serial.available()) {
      result = CAL_INPUT;
      break;
    }
    const int value = readPotValue();
    traceTick();
    if (!validPotValue(value)) {
      result = CAL_INVALID;
      break;
    }
    if (potConfirmedMs != seen) {
      seen = potConfirmedMs;
      calPeakAdd(peak, value);
    }
    if (peak.right ? value <= CAL_HARD_RIGHT_MIN : value >= CAL_HARD_LEFT_MAX) {
      guard = true;
      break;
    }
    delay(1);
  }
  deenergizeMotor(0);
  driveMs += (uint32_t)(millis() - start);
  return result;
}

void calFind(bool left, uint32_t pulseMs) {
  if (!calIdle(left ? "FIND LEFT" : "FIND RIGHT")) return;
  const bool right = !left;
  const char *side = left ? "LEFT" : "RIGHT";
  const int direction = right ? steerRightDirection : -steerRightDirection;
  const uint32_t startMs = millis();
  uint32_t driveMs = 0;
  uint8_t pulses = 0;
  int before = readPotValue();
  Serial.printf("CAL FIND START: SIDE=%s POT=%d PWM=%d PULSE_MS=%lu QUIET_MS=%lu MAX_PULSES=%u GUARD=%d\n", side, before,
                CAL_FIND_PWM, (unsigned long)pulseMs, (unsigned long)CAL_FIND_QUIET_MS,
                (unsigned)CAL_FIND_MAX_PULSES, right ? CAL_HARD_RIGHT_MIN : CAL_HARD_LEFT_MAX);
  const char *reason = nullptr;
  CalWait w = calQuiet(CAL_FIND_QUIET_MS, nullptr, before);
  if (w != CAL_OK) reason = calWaitReason(w);
  const int start = before;
  int lastGood = before;
  while (!reason) {
    if (pulses >= CAL_FIND_MAX_PULSES || driveMs + pulseMs > CAL_FIND_MAX_DRIVE_MS) {
      reason = "BUDGET";
      break;
    }
    if ((uint32_t)(millis() - startMs) + pulseMs + CAL_FIND_QUIET_MS > CAL_FIND_MAX_MS) {
      reason = "TIME";
      break;
    }
    if (right ? before <= CAL_HARD_RIGHT_MIN + CAL_GUARD_APPROACH : before >= CAL_HARD_LEFT_MAX - CAL_GUARD_APPROACH) {
      reason = "GUARD";
      break;
    }
    CalPeak peak;
    calPeakReset(peak, right, before);
    bool guard = false;
    ++pulses;
    w = calPulse(direction, peak, driveMs, guard, pulseMs);
    if (w != CAL_OK) {
      reason = calWaitReason(w);
      break;
    }
    int settled = before;
    w = calQuiet(CAL_FIND_QUIET_MS, &peak, settled);
    if (w != CAL_OK) {
      reason = calWaitReason(w);
      break;
    }
    const int progress = right ? before - settled : settled - before;
    const int rebound = right ? settled - peak.second : peak.second - settled;
    Serial.printf("CAL SAMPLE: SIDE=%s N=%u BEFORE=%d PEAK=%d SETTLED=%d PROGRESS=%d REBOUND=%d DRIVE_MS=%lu\n", side,
                  (unsigned)pulses, before, peak.second, settled, progress, rebound, (unsigned long)driveMs);
    if (rebound >= CAL_REBOUND_STOP) reason = "REBOUND";
    else if (progress <= CAL_PROGRESS_STOP) reason = "NO_PROGRESS";
    else if (guard) reason = "GUARD";
    else {
      lastGood = settled;
      before = settled;
    }
  }
  stopMotor(0);
  Serial.printf("CAL FOUND %s POT=%d REASON=%s START=%d PULSES=%u DRIVE_MS=%lu TIME_MS=%lu\n", side, lastGood, reason,
                start, (unsigned)pulses, (unsigned long)driveMs, (unsigned long)(millis() - startMs));
}

void calCenterHere() {
  if (!calIdle("CENTER")) return;
  int settled = -1;
  const CalWait w = calQuiet(CAL_FIND_QUIET_MS, nullptr, settled);
  if (w != CAL_OK) {
    Serial.printf("CAL ERROR: CENTER NOT MEASURED: %s\n", calWaitReason(w));
    return;
  }
  calApply(steerRightLimit, settled, steerLeftLimit, "CENTER");
}

// true when the line was a CAL command (handled here).
bool processCalCommand(const char *line) {
  char word[64], option[8], side[8], extra;
  int value;
  if (sscanf(line, " %63s", word) != 1 || strcmp(word, "CAL") != 0) return false;
  if (sscanf(line, " %63s %7s %7s %d %c", word, option, side, &value, &extra) == 4 && strcmp(option, "FIND") == 0 &&
      (strcmp(side, "LEFT") == 0 || strcmp(side, "RIGHT") == 0)) {
    if (value < (int)CAL_FIND_PULSE_MIN_MS || value > (int)CAL_FIND_PULSE_MS) {
      Serial.printf("CAL ERROR: FIND PULSE %d MS OUTSIDE %lu..%lu\n", value, (unsigned long)CAL_FIND_PULSE_MIN_MS,
                    (unsigned long)CAL_FIND_PULSE_MS);
      return true;
    }
    calFind(strcmp(side, "LEFT") == 0, (uint32_t)value);
    return true;
  }
  if (sscanf(line, " %63s %7s %7s %d %c", word, option, side, &value, &extra) == 4 && strcmp(option, "SET") == 0) {
    if (!calIdle("SET")) return true;
    if (strcmp(side, "RIGHT") == 0) calApply(value, steerCenter, steerLeftLimit, "SET RIGHT");
    else if (strcmp(side, "LEFT") == 0) calApply(steerRightLimit, steerCenter, value, "SET LEFT");
    else if (strcmp(side, "CENTER") == 0) calApply(steerRightLimit, value, steerLeftLimit, "SET CENTER");
    else Serial.println("CAL ERROR: use CAL SET RIGHT n / CAL SET LEFT n / CAL SET CENTER n");
    return true;
  }
  if (sscanf(line, " %63s %7s %7s %c", word, option, side, &extra) == 3 && strcmp(option, "FIND") == 0 &&
      (strcmp(side, "LEFT") == 0 || strcmp(side, "RIGHT") == 0)) {
    calFind(strcmp(side, "LEFT") == 0, CAL_FIND_PULSE_MS);
    return true;
  }
  const int fields = sscanf(line, " %63s %7s %c", word, option, &extra);
  if (fields == 1) {
    printCal();
  } else if (fields == 2 && strcmp(option, "CENTER") == 0) {
    calCenterHere();
  } else if (fields == 2 && strcmp(option, "SAVE") == 0) {
    if (!calIdle("SAVE")) return true;
    if (!saveCalibration()) {
      Serial.println("CAL ERROR: SAVE FAILED (NVS)");
      return true;
    }
    calStore = 1;
    Serial.println("OK: CAL SAVED (NVS)");
    printCal();
  } else if (fields == 2 && strcmp(option, "DEFAULT") == 0) {
    if (!calIdle("DEFAULT")) return true;
    if (!clearCalibration()) {
      Serial.println("CAL ERROR: DEFAULT FAILED (NVS)");
      return true;
    }
    steerRightLimit = DEFAULT_RIGHT_LIMIT;
    steerCenter = DEFAULT_CENTER;
    steerLeftLimit = DEFAULT_LEFT_LIMIT;
    steerTarget = steerCenter;
    resetLimitConfirmation();
    calStore = 0;
    Serial.println("OK: CAL DEFAULT (NVS cleared)");
    printCal();
  } else {
    Serial.printf("CAL ERROR: unknown CAL command; %s\n", CAL_HELP);
  }
  return true;
}

// ---- SM parameters (NVS "steer_sm") and TRACE ----
int *smField(SmoothParams &p, int i) {
  int *f[SM_PARAM_COUNT] = {&p.pwmMin,   &p.pwmMax,  &p.slow,  &p.stopTol,  &p.restartTol, &p.ramp,  &p.settleMs,
                            &p.stallMs, &p.boost, &p.maxRunMs, &p.brakeMs, &p.quietMs, &p.quietUs};
  return f[i];
}

// nullptr when every parameter is inside its range and the pairs are ordered, else the reason.
const char *smProblem(SmoothParams &p) {
  for (int i = 0; i < SM_PARAM_COUNT; ++i) {
    const int v = *smField(p, i);
    if (v < SM_LIMITS[i].lo || v > SM_LIMITS[i].hi) return SM_LIMITS[i].name;
  }
  if (p.pwmMin > p.pwmMax) return "PWM_MIN ABOVE PWM_MAX";
  if (p.restartTol <= p.stopTol) return "RESTART_TOL NOT ABOVE STOP_TOL";
  return nullptr;
}

const char *smStoreName() {
  return smStore == 1 ? "NVS" : smStore == 2 ? "UNSAVED" : "DEFAULT";
}

void printSmooth() {
  Serial.printf("SM: MODE=%s", smoothMode ? "SMOOTH" : "PULSE");
  for (int i = 0; i < SM_PARAM_COUNT; ++i) Serial.printf(" %s=%d", SM_LIMITS[i].name, *smField(sm, i));
  Serial.printf(" STORE=%s\n", smStoreName());
}

void loadSmooth() {
  sm = SM_DEFAULTS;
  smoothMode = true;
  smStore = 0;
  if (!calPrefs.begin(SM_NVS_NAMESPACE, true)) return;
  const int version = calPrefs.getUChar("ver", 0);
  SmoothParams p = SM_DEFAULTS;
  SmoothParams d = SM_DEFAULTS;
  // A key missing from an older save (QUIET_MS, QUIET_US were added in r5) takes its default.
  for (int i = 0; i < SM_PARAM_COUNT; ++i) *smField(p, i) = calPrefs.getInt(SM_LIMITS[i].name, *smField(d, i));
  const int mode = calPrefs.getUChar("mode", 1);
  calPrefs.end();
  if (version == 0) return;
  const char *problem = version != SM_NVS_VERSION ? "VERSION" : smProblem(p);
  if (problem) {
    Serial.printf("SM WARNING: STORED VALUES IGNORED (%s)\n", problem);
    return;
  }
  sm = p;
  smoothMode = mode != 0;
  smStore = 1;
}

bool saveSmooth() {
  if (!calPrefs.begin(SM_NVS_NAMESPACE, false)) return false;
  calPrefs.remove("ver");
  bool ok = calPrefs.putUChar("mode", smoothMode ? 1 : 0) == 1;
  for (int i = 0; i < SM_PARAM_COUNT; ++i) ok = ok && calPrefs.putInt(SM_LIMITS[i].name, *smField(sm, i)) == 4;
  ok = ok && calPrefs.putUChar("ver", SM_NVS_VERSION) == 1;
  calPrefs.end();
  return ok;
}

bool clearSmooth() {
  if (!calPrefs.begin(SM_NVS_NAMESPACE, false)) return false;
  const bool ok = calPrefs.clear();
  calPrefs.end();
  return ok;
}

// true when the line was an SM command (handled here).
bool processSmCommand(const char *line) {
  char word[64], option[16], name[16], extra;
  int value;
  if (sscanf(line, " %63s", word) != 1 || strcmp(word, "SM") != 0) return false;
  if (sscanf(line, " %63s %15s %15s %d %c", word, option, name, &value, &extra) == 4 && strcmp(option, "SET") == 0) {
    int index = -1;
    for (int i = 0; i < SM_PARAM_COUNT; ++i)
      if (strcmp(name, SM_LIMITS[i].name) == 0) index = i;
    if (index < 0) {
      Serial.printf("SM ERROR: unknown parameter %s\n", name);
      return true;
    }
    SmoothParams p = sm;
    *smField(p, index) = value;
    const char *problem = smProblem(p);
    if (problem) {
      Serial.printf("SM ERROR: SET %s %d REFUSED: %s\n", name, value, problem);
      return true;
    }
    sm = p;
    smStore = 2;
    Serial.printf("OK: SM SET %s=%d (SM SAVE keeps it)\n", name, value);
    printSmooth();
    return true;
  }
  const int fields = sscanf(line, " %63s %15s %c", word, option, &extra);
  if (fields == 1) {
    printSmooth();
  } else if (fields == 2 && (strcmp(option, "ON") == 0 || strcmp(option, "OFF") == 0)) {
    stopMotor(0);  // never switch the hold method under a running target
    smoothMode = strcmp(option, "ON") == 0;
    smStore = 2;
    Serial.printf("OK: SM %s (steering stopped; SM SAVE keeps it)\n", option);
    printSmooth();
  } else if (fields == 2 && strcmp(option, "SAVE") == 0) {
    if (!saveSmooth()) {
      Serial.println("SM ERROR: SAVE FAILED (NVS)");
      return true;
    }
    smStore = 1;
    Serial.println("OK: SM SAVED (NVS)");
    printSmooth();
  } else if (fields == 2 && strcmp(option, "DEFAULT") == 0) {
    if (!clearSmooth()) {
      Serial.println("SM ERROR: DEFAULT FAILED (NVS)");
      return true;
    }
    stopMotor(0);
    sm = SM_DEFAULTS;
    smoothMode = true;
    smStore = 0;
    Serial.println("OK: SM DEFAULT (NVS cleared, steering stopped)");
    printSmooth();
  } else {
    Serial.printf("SM ERROR: unknown SM command; %s\n", SM_HELP);
  }
  return true;
}

void traceTick() {
  if (!traceOn) return;
  readPotValue();  // idle: nothing else samples the ADC (r2; r1 printed stale samples at rest)
  const uint32_t now = millis();
  if ((uint32_t)(now - traceLastMs) < 10) return;
  traceLastMs = now;
  Serial.printf("DATA,%lu,%d,%d,%d,%lu,%d,%d,%d\n", (unsigned long)now, lastRawPot, potConfirmed,
                motors[0].direction != 0 ? 1 : 0, (unsigned long)(now - potConfirmedMs), steerPwmNow, steerTarget,
                smQuietPot);
  if ((int32_t)(now - traceUntil) >= 0) {
    traceOn = false;
    Serial.println("OK: TRACE END");
  }
}

// true when the line was a TRACE command.
bool processTraceCommand(const char *line) {
  char word[64], option[8], extra;
  int value;
  if (sscanf(line, " %63s", word) != 1 || strcmp(word, "TRACE") != 0) return false;
  const int fields = sscanf(line, " %63s %7s %d %c", word, option, &value, &extra);
  if (fields >= 2 && strcmp(option, "OFF") == 0 && fields == 2) {
    traceOn = false;
    Serial.println("OK: TRACE OFF");
  } else if (fields >= 2 && strcmp(option, "ON") == 0 && fields <= 3) {
    const int ms = fields == 3 ? value : 5000;
    if (ms < 100 || ms > 30000) {
      Serial.println("ERROR: TRACE ON 100..30000");
      return true;
    }
    traceOn = true;
    traceLastMs = millis() - 10;
    traceUntil = millis() + (uint32_t)ms;
    Serial.printf("OK: TRACE ON %d MS (DATA,ms,raw,filtered,steer_on,age_ms,steer_pwm,target,quiet)\n", ms);
  } else {
    Serial.println("ERROR: TRACE ON [ms] / TRACE OFF");
  }
  return true;
}

void processCommand(char *line) {
  for (char *p = line; *p; ++p) *p = toupper((unsigned char)*p);

  if (processCalCommand(line)) return;
  if (processSmCommand(line)) return;
  if (processTraceCommand(line)) return;

  int id, pwm;
  char direction, extra;
  char word[64];
  char option[8];
  char side[8];
  float degrees;

  if (sscanf(line, " %63s %c", word, &extra) == 1 &&
      strcmp(word, "HB") == 0) {
    driveCommandMs = millis();
    return;
  }

  if (sscanf(line, " %63s %c", word, &extra) == 1 &&
      strcmp(word, "STATUS") == 0) {
    printSteeringStatus();
    return;
  }

  if (sscanf(line, " %63s %f %c", word, &degrees, &extra) == 2 &&
      strcmp(word, "ANGLE") == 0) {
    moveSteeringToAngle(degrees < 0, fabsf(degrees));
    return;
  }

  if (sscanf(line, " %63s %7s %c", word, option, &extra) == 2 &&
      strcmp(word, "TEST") == 0 && strcmp(option, "F") == 0) {
    testSteeringForward();
    return;
  }

  if (sscanf(line, " %63s %7s %7s %c", word, option, side, &extra) == 3 &&
      strcmp(word, "DIR") == 0 && strcmp(option, "F") == 0 &&
      (strcmp(side, "RIGHT") == 0 || strcmp(side, "LEFT") == 0)) {
    stopMotor(0);
    steerRightDirection = strcmp(side, "RIGHT") == 0 ? 1 : -1;
    Serial.printf("OK: F TURNS %s (reset clears setting)\n", side);
    return;
  }

  if (sscanf(line, " %63s %c", word, &extra) == 1 &&
      strcmp(word, "CENTER") == 0) {
    moveSteeringToAngle(true, 0);
    return;
  }

  if (sscanf(line, " %63s %f %c", word, &degrees, &extra) == 2 &&
      (strcmp(word, "LEFT") == 0 || strcmp(word, "RIGHT") == 0)) {
    moveSteeringToAngle(strcmp(word, "LEFT") == 0, degrees);
    return;
  }

  if (sscanf(line, " %63s %c", word, &extra) == 1 &&
      strcmp(word, "POT") == 0) {
    printPot();
    return;
  }

  if (sscanf(line, " %63s %7s %c", word, option, &extra) == 2 &&
      strcmp(word, "POT") == 0 &&
      (strcmp(option, "ON") == 0 || strcmp(option, "OFF") == 0)) {
    potStreaming = strcmp(option, "ON") == 0;
    potReportMs = millis();
    Serial.println(potStreaming ? "OK: POT ON" : "OK: POT OFF");
    return;
  }

  if (sscanf(line, " %63s %c", word, &extra) == 1 &&
      strcmp(word, "STOP") == 0) {
    stopAll();
    Serial.println("OK: ALL STOP");
    return;
  }

  if (sscanf(line, " %d %c %c", &id, &direction, &extra) == 2 &&
      id >= 1 && id <= 3 && direction == 'S') {
    if (id != 1) driveCommandMs = millis();
    stopMotor(id - 1);
    Serial.printf("OK: MOTOR %d STOP\n", id);
    return;
  }

  if (sscanf(line, " %d %c %d %c", &id, &direction, &pwm, &extra) == 3 &&
      id >= 1 && id <= 3 && (direction == 'F' || direction == 'R') &&
      pwm >= 0 && pwm <= 255) {
    if (id == 1) steerTargetActive = false;
    else driveCommandMs = millis();
    driveMotor(id - 1, direction == 'F' ? 1 : -1, pwm);
    if (motors[id - 1].direction == 0) {
      Serial.printf("OK: MOTOR %d STOP\n", id);
    } else {
      Serial.printf("OK: MOTOR %d %c PWM %d\n", id, direction, pwm);
    }
    return;
  }

  Serial.println("ERROR: use 1 F 100 / 1 R 100 / 1 S / STOP / POT / POT ON / POT OFF");
  Serial.println("Angles: LEFT 10 / RIGHT 15 / CENTER; direction: DIR F RIGHT / DIR F LEFT");
  Serial.println("Absolute: ANGLE -10=LEFT, ANGLE +10=RIGHT, ANGLE 0=CENTER; STATUS");
  Serial.println("Drive watchdog: motors 2/3 stop 300 ms after the last drive command or HB");
  Serial.println(CAL_HELP);
  Serial.println(SM_HELP);
}

void setup() {
  for (Motor &m : motors) {
    digitalWrite(m.ren, LOW);
    digitalWrite(m.len, LOW);
    pinMode(m.ren, OUTPUT);
    pinMode(m.len, OUTPUT);
    digitalWrite(m.rpwm, LOW);
    digitalWrite(m.lpwm, LOW);
    pinMode(m.rpwm, OUTPUT);
    pinMode(m.lpwm, OUTPUT);
  }

  Serial.begin(115200);
  pinMode(POT_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(POT_PIN, ADC_11db);
  bool success = true;
  for (Motor &m : motors) {
    if (!attachPwm(m.rpwm)) success = false;
    if (!attachPwm(m.lpwm)) success = false;
  }
  if (!success) {
    Serial.println("ERROR: PWM initialization failed");
    return;
  }

  stopAll();
  loadCalibration();
  loadSmooth();
  steerTarget = steerCenter;
  for (int i = 0; i < 6; ++i) {
    readPotValue();
    delay(POT_SAMPLE_MS);
  }
  ready = true;
  printSteeringStatus();
  Serial.println("READY: 1=STEER, 2=LEFT, 3=RIGHT");
  Serial.println("Commands: 1 F 100 / 1 R 100 / 1 S / STOP / POT / POT ON / POT OFF");
  Serial.println("Angles: LEFT 10 / RIGHT 15 / CENTER; direction: DIR F RIGHT / DIR F LEFT");
  Serial.println("Absolute: ANGLE -10=LEFT, ANGLE +10=RIGHT, ANGLE 0=CENTER; STATUS");
  Serial.println(CAL_HELP);
  Serial.println(SM_HELP);
  printSmooth();
}

void loop() {
  if (!ready) {
    delay(100);
    return;
  }
  checkSteerTimeout();
  checkDriveWatchdog();
  traceTick();
  if (potStreaming && (uint32_t)(millis() - potReportMs) >= 200) {
    potReportMs = millis();
    printPot();
    checkSteerTimeout();
  }
  while (Serial.available()) {
    checkSteerTimeout();
    checkDriveWatchdog();
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (overflow) Serial.println("ERROR: command too long");
      else if (used > 0) {
        buffer[used] = '\0';
        processCommand(buffer);
      }
      used = 0;
      overflow = false;
    } else if (!overflow) {
      if (used < sizeof(buffer) - 1) buffer[used++] = c;
      else overflow = true;
    }
  }
}
