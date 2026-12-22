#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <ctype.h>

// Classic ESP32 Dev Module, Arduino-ESP32 3.x.
constexpr uint8_t SIGNAL_1 = 34;  // Motor-driven generator
constexpr uint8_t SIGNAL_2 = 35;  // Reference
constexpr uint8_t PWM_PIN = 25;   // Logic input of motor driver
constexpr uint32_t PWM_HZ = 20000;
constexpr uint8_t PWM_BITS = 11;
constexpr float START_DUTY = 1.0f;
constexpr float MAX_DUTY = 100.0f;
constexpr double MANUAL_RATE_LIMIT = 1.0;
constexpr double AUTO_RATE_LIMIT = 0.5;
constexpr uint32_t STARTUP_VALID_US = 1000000;
constexpr uint32_t SIGNAL_LOSS_US = 500000;
constexpr uint8_t AUTO_HANDOFF_UPDATES = 5;
constexpr float COARSE_STEP = 2.0f;
constexpr float FINE_STEP = 0.1f;
// Preserve the closed-loop sketch's bench phase convention.
constexpr float PHASE_SIGN = -1.0f;
constexpr float PHASE_OFFSET_DEG = 0.0f;

constexpr uint32_t SAMPLE_US = 250;
constexpr uint32_t MIN_PERIOD_US = 10000;   // 100 Hz
constexpr uint32_t MAX_PERIOD_US = 1000000; // 1 Hz
constexpr uint32_t CONFIRM_US = 30000;
constexpr float ARM_MV = 2550;
constexpr float CONFIRM_MV = 2450;

struct EdgeTracker {
  float mv = NAN;
  uint32_t sampleTime = 0;
  uint32_t upperCrossing = 0;
  uint32_t lastEdge = 0;
  float period = NAN;
  uint8_t goodPeriods = 0;
  bool armed = false;
  bool pending = false;
  bool seenEdge = false;

  void sample(uint8_t pin) {
    const uint32_t before = micros();
    const float raw = analogReadMilliVolts(pin);
    const uint32_t elapsed = micros() - before;
    const uint32_t now = before + elapsed / 2;
    const float previous = mv;
    mv = isnan(previous) ? raw : previous + 0.5f * (raw - previous);

    if (mv >= ARM_MV) {
      armed = true;
      pending = false;
    }
    if (pending && now - upperCrossing > CONFIRM_US) pending = false;
    if (armed && previous >= ARM_MV && mv < ARM_MV) {
      const float fraction = (previous - ARM_MV) / (previous - mv);
      upperCrossing = sampleTime + uint32_t(fraction * (now - sampleTime));
      pending = true;
    }

    if (!pending || mv > CONFIRM_MV) {
      sampleTime = now;
      return;
    }

    const float fraction = (previous - CONFIRM_MV) / (previous - mv);
    const uint32_t lowerCrossing = sampleTime + uint32_t(fraction * (now - sampleTime));
    const uint32_t candidate = upperCrossing + (lowerCrossing - upperCrossing) / 2;
    sampleTime = now;
    pending = false;
    armed = false;
    if (seenEdge) {
      const uint32_t interval = candidate - lastEdge;
      if (interval < MIN_PERIOD_US) return;
      if (interval > MAX_PERIOD_US ||
          (goodPeriods && fabsf(interval - period) > 0.25f * period)) {
        goodPeriods = 0;
        period = NAN;
      } else {
        period = goodPeriods ? period + 0.10f * (interval - period) : interval;
        if (goodPeriods < 3) ++goodPeriods;
      }
    }
    seenEdge = true;
    lastEdge = candidate;
  }

  bool ready(uint32_t now) const {
    return goodPeriods >= 3 && now - lastEdge < 2.5f * period;
  }

  float hz(uint32_t now) const {
    return ready(now) ? 1.0e6f / period : NAN;
  }
};

EdgeTracker motor, reference;
enum class AutoState { Startup, Frequency, Phase, Synced };

bool automatic = false;
AutoState autoState = AutoState::Startup;
uint8_t handoffUpdates = 0;
bool qualifying = false;
uint32_t validSince = 0;
uint32_t lastBothValid = 0;
const char *status = "MANUAL";
double duty = START_DUTY;
double manualTarget = START_DUTY;
uint32_t lastSample, lastControl, lastReport;

void applyDuty(double percent) {
  duty = constrain(percent, 0.0, double(MAX_DUTY));
  ledcWrite(PWM_PIN, lround(duty * (1UL << PWM_BITS) / 100.0));
}

float phaseLag() {
  const int32_t delta = int32_t(motor.lastEdge - reference.lastEdge);
  return remainderf(PHASE_SIGN * 360.0f * delta / reference.period - PHASE_OFFSET_DEG, 360.0f);
}

void toggleMode() {
  automatic = !automatic;
  if (!automatic) {
    manualTarget = duty;
    status = "MANUAL";
    return;
  }
  autoState = AutoState::Startup;
  handoffUpdates = AUTO_HANDOFF_UPDATES;
  status = "HANDOFF";
}

double automaticRate(uint32_t now, float f1, float f2, bool bothValid) {
  const bool qualified = qualifying && now - validSince >= STARTUP_VALID_US;
  if (handoffUpdates > 0) {
    --handoffUpdates;
    if (qualified) autoState = AutoState::Frequency;
    status = "HANDOFF";
    return 0;
  }

  if (autoState == AutoState::Startup) {
    if (qualified) autoState = AutoState::Frequency;
    if (autoState == AutoState::Startup) {
      status = !isfinite(f2) ? "WAIT_REF" : (qualifying ? "QUALIFY" : "STARTUP");
      return isfinite(f2) ? AUTO_RATE_LIMIT : 0.0;
    }
  }

  if (!bothValid) {
    status = now - lastBothValid >= SIGNAL_LOSS_US ? "HOLD_PWM" : "SIGNAL_GAP";
    return 0;
  }
  const float error = f2 - f1;
  const float phase = phaseLag();
  const float offset = constrain(0.01f * phase, -0.5f, 0.5f);

  if (autoState == AutoState::Frequency && fabsf(error) < 0.10f) {
    autoState = AutoState::Phase;
  }
  if (autoState == AutoState::Synced &&
      (fabsf(phase) >= 1.5f || fabsf(error) > 1.0f)) {
    autoState = AutoState::Phase;
  }
  if (autoState == AutoState::Phase) {
    if (fabsf(error) > 1.0f + fabsf(offset)) {
      autoState = AutoState::Frequency;
    } else if (fabsf(phase) < 0.5f && fabsf(error) <= 1.0f) {
      autoState = AutoState::Synced;
    }
  }

  const bool frequencyOnly = autoState == AutoState::Frequency;
  status = frequencyOnly ? "FREQ" : (autoState == AutoState::Synced ? "SYNCED" : "PHASE");
  return constrain(0.4 * (error + (frequencyOnly ? 0.0f : offset)),
                   -AUTO_RATE_LIMIT, AUTO_RATE_LIMIT);
}

void updateDuty(uint32_t now, double dt) {
  const float f1 = motor.hz(now);
  const float f2 = reference.hz(now);
  const bool bothValid = isfinite(f1) && isfinite(f2);
  // Accumulate signal history in either mode for a clean manual-to-auto handoff.
  if (bothValid) {
    lastBothValid = now;
    if (!qualifying) validSince = now;
  }
  qualifying = bothValid;

  double step = 0;
  if (automatic) {
    step = automaticRate(now, f1, f2, bothValid) * dt;
  } else {
    const double error = manualTarget - duty;
    if (error != 0.0) {
      const double rate = constrain(0.125 * (error + copysign(2.0, error)),
                                    -MANUAL_RATE_LIMIT, MANUAL_RATE_LIMIT);
      step = copysign(min(fabs(rate * dt), fabs(error)), error);
    }
  }
  if (step != 0.0) applyDuty(duty + step);
}

void handleCommand(char *command) {
  while (isspace(static_cast<unsigned char>(*command))) ++command;
  char *end = command;
  while (*end) ++end;
  while (end > command && isspace(static_cast<unsigned char>(end[-1]))) --end;
  *end = '\0';
  if (end == command) return;
  if (end == command + 1 && *command == 'm') {
    toggleMode();
    return;
  }
  if (automatic) return;

  if (end == command + 1) {
    float step = 0.0f;
    switch (*command) {
      case 'w': step = COARSE_STEP; break;
      case 's': step = -COARSE_STEP; break;
      case 'e': step = FINE_STEP; break;
      case 'd': step = -FINE_STEP; break;
    }
    if (step != 0.0f) {
      manualTarget = constrain(manualTarget + step, 0.0, double(MAX_DUTY));
      return;
    }
  }

  char *numberEnd;
  const float target = strtof(command, &numberEnd);
  if (numberEnd == end && isfinite(target) && target >= 0.0f && target <= MAX_DUTY) {
    manualTarget = target;
  }
}

void readCommands() {
  static char command[32];
  static size_t length = 0;
  static bool overflow = false;

  // Bound the work per loop so serial input does not starve ADC sampling.
  for (uint8_t i = 0; i < 8 && Serial.available(); ++i) {
    const char input = static_cast<char>(Serial.read());
    if (input == '\n' || input == '\r') {
      if (!overflow) {
        command[length] = '\0';
        handleCommand(command);
      }
      length = 0;
      overflow = false;
    } else if (length < sizeof(command) - 1 && input != '\0' && !overflow) {
      command[length++] = input;
    } else {
      overflow = true;
    }
  }
}

void report(uint32_t now) {
  static char line[320];
  static size_t sent = 0;
  static size_t length = 0;
  if (sent == length && now - lastReport >= 200000) {
    lastReport = now;
    const float f1 = motor.hz(now);
    const float f2 = reference.hz(now);
    float phase = NAN;
    if (isfinite(f1) && isfinite(f2)) {
      phase = phaseLag();
    }
    const int count = snprintf(line, sizeof(line),
        "mode=%s status=%s f1=%.3fHz f2=%.3fHz df=%+.3fHz phase=%.2fdeg "
        "pwm=%.3f%% target=%.3f%% v1=%.0fmV v2=%.0fmV good1=%u good2=%u\n",
        automatic ? "AUTO" : "MANUAL", status, f1, f2, f2 - f1, phase, duty,
        automatic ? NAN : manualTarget, motor.mv, reference.mv,
        unsigned(motor.goodPeriods), unsigned(reference.goodPeriods));
    sent = 0;
    length = count > 0 ? min(size_t(count), sizeof(line) - 1) : 0;
  }
  const int available = Serial.availableForWrite();
  if (available > 0 && sent < length) {
    sent += Serial.write(reinterpret_cast<const uint8_t *>(line + sent),
                         min(length - sent, size_t(available)));
  }
}

void setup() {
  Serial.begin(115200);
  analogSetPinAttenuation(SIGNAL_1, ADC_11db);
  analogSetPinAttenuation(SIGNAL_2, ADC_11db);
  if (!ledcAttach(PWM_PIN, PWM_HZ, PWM_BITS)) {
    Serial.println("PWM setup failed");
    while (true) delay(1000);
  }
  applyDuty(START_DUTY);
  lastSample = lastControl = lastReport = micros();
}

void loop() {
  uint32_t now = micros();
  if (now - lastSample >= SAMPLE_US) {
    lastSample = now;
    motor.sample(SIGNAL_1);
    reference.sample(SIGNAL_2);
  }
  readCommands();
  now = micros();
  const uint32_t elapsed = now - lastControl;
  if (elapsed >= 20000) {
    lastControl = now;
    updateDuty(now, elapsed / 1.0e6);
  }
  report(now);
}
