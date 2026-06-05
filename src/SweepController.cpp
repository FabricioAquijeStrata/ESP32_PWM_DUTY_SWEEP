// SweepController.cpp
#include "SweepController.h"

// Allowed output-capable GPIOs on the ESP32-WROOM-32E. We deliberately exclude:
//   - input-only pins 34/35/36/39 (no output drivers),
//   - flash pins 6-11 (connected to on-module SPI flash; using them bricks boot).
// This list keeps `set pin` from steering the user onto a pin that cannot drive
// a PWM output at all.
static bool isOutputCapableGpio(int pin) {
  switch (pin) {
    case 2:  case 4:  case 5:
    case 12: case 13: case 14: case 15:
    case 16: case 17: case 18: case 19:
    case 21: case 22: case 23:
    case 25: case 26: case 27:
    case 32: case 33:
      return true;
    default:
      return false; // input-only (34/35/36/39), flash (6-11), or out of range
  }
}

SweepController::SweepController(uint8_t gpioPin, float dutyMin, float dutyMax,
                                 float dutyStep, uint32_t periodMs, uint32_t freqHz)
    : gpioPin_(gpioPin),
      dutyMin_(dutyMin),
      dutyMax_(dutyMax),
      dutyStep_(dutyStep),
      freqHz_(freqHz),
      // Frequency-sweep defaults: a 200..2000 Hz ramp in 50 Hz steps at 50% duty.
      freqMin_(200),
      freqMax_(2000),
      freqStep_(50),
      dutyFixed_(50.0f),
      periodMs_(periodMs),
      mode_(Mode::DUTY),
      state_(State::STOPPED),
      resBits_(computeResolution(freqHz)),
      currentDutyPct_(dutyMin),
      currentFreq_(freqHz),
      direction_(+1),
      lastStepMs_(0),
      attached_(false) {}

// Frequency the LEDC hardware actually emits for (freqHz, bits). The timer
// divider is Q10.8: divider = N/256 with the integer part in [1, 1023], so the
// register value N lives in [256, 2^18 - 1]. N is the requested divider rounded
// to the nearest 1/256 (round-half-up, matching the IDF), then clamped: too-low
// N (resolution too high for this frequency) saturates at 256 (divider 1.0),
// which reads back as a large error and is rejected by computeResolution().
double SweepController::achievableFreq(uint32_t freqHz, uint8_t bits) {
  if (freqHz == 0) freqHz = 1;
  double ideal = (double)LEDC_CLK_HZ * 256.0 / ((double)freqHz * (double)(1UL << bits));
  long n = (long)(ideal + 0.5);                  // round half up (positive only)
  if (n < 256)             n = 256;              // divider >= 1.0
  if (n > (long)((1UL << 18) - 1)) n = (1UL << 18) - 1; // 10-bit integer part cap
  return (double)LEDC_CLK_HZ * 256.0 / ((double)n * (double)(1UL << bits));
}

// Pick the resolution (bits) for a carrier. Maximizing bits alone misses the
// requested frequency when the Q10.8 divider can't represent it (see header);
// instead we find the smallest frequency error any resolution can achieve, then
// take the HIGHEST resolution within RES_FREQ_TOL_HZ of it. This keeps full duty
// resolution where the carrier is already exact (e.g. 440 Hz stays 17-bit) and
// drops one bit only where it buys an on-target frequency (500 Hz -> 16-bit).
uint8_t SweepController::computeResolution(uint32_t freqHz) {
  if (freqHz == 0) freqHz = 1;

  double bestErr = 1e30;
  for (uint8_t b = RES_BITS_MIN; b <= RES_BITS_MAX; ++b) {
    double e = fabs(achievableFreq(freqHz, b) - (double)freqHz);
    if (e < bestErr) bestErr = e;
  }

  uint8_t chosen = RES_BITS_MIN;
  for (uint8_t b = RES_BITS_MIN; b <= RES_BITS_MAX; ++b) {
    if (fabs(achievableFreq(freqHz, b) - (double)freqHz) <= bestErr + RES_FREQ_TOL_HZ) {
      chosen = b;
    }
  }
  return chosen;
}

void SweepController::begin() {
  // Configure the LEDC channel/timer for the starting carrier and attach the
  // pin. reconfigureCarrier() handles resolution selection + ledcSetup.
  reconfigureCarrier(freqHz_);

  // Start STOPPED: output at 0% until the user issues `start`.
  state_ = State::STOPPED;
  applyDutyPercent(0.0f);
}

// ---- Hardware chokepoints -------------------------------------------------

// Map duty percent -> raw LEDC counts and write the duty register.
//   counts = round( pct/100 * maxDutyCounts() )    (maxDutyCounts depends on res)
void SweepController::applyDutyPercent(float pct) {
  if (pct < 0.0f)   pct = 0.0f;
  if (pct > 100.0f) pct = 100.0f;

  uint32_t counts = (uint32_t)lroundf(pct / 100.0f * (float)maxDutyCounts());
  ledcWrite(LEDC_CHANNEL, counts);
  currentDutyPct_ = pct;
}

// Reconfigure the carrier frequency. Re-picks the best resolution for the new
// frequency and reprograms the LEDC timer. Used both for the fixed carrier in
// duty mode and for every step of a frequency sweep.
void SweepController::reconfigureCarrier(uint32_t hz) {
  if (hz < MIN_FREQ_HZ) hz = MIN_FREQ_HZ;
  if (hz > MAX_FREQ_HZ) hz = MAX_FREQ_HZ;

  resBits_     = computeResolution(hz);
  currentFreq_ = hz;

  // ledcSetup(channel, freqHz, resolutionBits): (re)program LEDC channel 0's
  // timer. resBits_ is the highest resolution that holds this frequency.
  ledcSetup(LEDC_CHANNEL, hz, resBits_);
  if (!attached_) {
    ledcAttachPin(gpioPin_, LEDC_CHANNEL);
    attached_ = true;
  }
}

// Per-step dwell: one full up+down sweep must take `periodMs_`. There are
// `stepsPerLeg` steps up and the same number down, hence the 2x. The span/step
// depend on the active mode.
uint32_t SweepController::dwellMs() const {
  long stepsPerLeg;
  if (mode_ == Mode::DUTY) {
    stepsPerLeg = lroundf((dutyMax_ - dutyMin_) / dutyStep_);
  } else {
    stepsPerLeg = (freqStep_ > 0)
                      ? (long)((freqMax_ - freqMin_) / freqStep_)
                      : 1;
  }
  if (stepsPerLeg < 1) stepsPerLeg = 1;            // guard tiny spans / huge steps
  uint32_t dwell = periodMs_ / (uint32_t)(2 * stepsPerLeg);
  return dwell == 0 ? 1 : dwell;                   // never 0 (would step every loop)
}

void SweepController::update(uint32_t nowMs) {
  if (state_ != State::RUNNING) return;
  if (nowMs - lastStepMs_ < dwellMs()) return;     // dwell not elapsed yet
  lastStepMs_ = nowMs;

  if (mode_ == Mode::DUTY) {
    // Step the duty in the current direction, bounce at the rails. Never < min,
    // so the duty never reaches 0% at the loop boundary.
    float next = currentDutyPct_ + direction_ * dutyStep_;
    if (next >= dutyMax_)      { next = dutyMax_; direction_ = -1; }
    else if (next <= dutyMin_) { next = dutyMin_; direction_ = +1; }
    applyDutyPercent(next);
  } else {
    // Step the carrier frequency, bounce at the rails. reconfigureCarrier()
    // reprograms the LEDC timer (and may re-pick resolution at thresholds), then
    // we re-assert the held duty so the duty % is preserved across the change.
    long next = (long)currentFreq_ + direction_ * (long)freqStep_;
    if (next >= (long)freqMax_)      { next = (long)freqMax_; direction_ = -1; }
    else if (next <= (long)freqMin_) { next = (long)freqMin_; direction_ = +1; }
    reconfigureCarrier((uint32_t)next);
    applyDutyPercent(dutyFixed_);
  }
}

// ---- Sweep control --------------------------------------------------------
void SweepController::start() {
  direction_ = +1;                 // ramp up first
  lastStepMs_ = millis();
  if (mode_ == Mode::DUTY) {
    reconfigureCarrier(freqHz_);   // fixed carrier for duty mode
    currentDutyPct_ = dutyMin_;    // seed at the low rail
    applyDutyPercent(currentDutyPct_);
  } else {
    reconfigureCarrier(freqMin_);  // seed carrier at the low rail
    applyDutyPercent(dutyFixed_);  // hold the fixed duty
  }
  state_ = State::RUNNING;
}

void SweepController::stop() {
  state_ = State::STOPPED;
  applyDutyPercent(0.0f);          // output off
}

void SweepController::pause() {
  if (state_ == State::RUNNING) state_ = State::PAUSED;
}

void SweepController::resume() {
  if (state_ == State::PAUSED) {
    lastStepMs_ = millis();        // restart the dwell clock so we don't jump
    state_ = State::RUNNING;
  }
}

void SweepController::hold(float pct) {
  state_ = State::HOLD;
  applyDutyPercent(pct);           // applyDutyPercent clamps to [0,100]
}

void SweepController::setMode(Mode m) {
  if (m == mode_) return;
  mode_ = m;
  // Switching the swept quantity mid-run would be ambiguous; stop cleanly so the
  // user (or the GUI's RUN) starts the new mode fresh.
  state_ = State::STOPPED;
  applyDutyPercent(0.0f);
}

// ---- Validated setters: duty-mode -----------------------------------------
bool SweepController::setMin(float pct, String& err) {
  if (pct < 0.0f || pct > 100.0f) { err = "min must be 0-100"; return false; }
  if (pct >= dutyMax_)            { err = "min must be < max";  return false; }
  dutyMin_ = pct;
  return true;
}

bool SweepController::setMax(float pct, String& err) {
  if (pct < 0.0f || pct > 100.0f) { err = "max must be 0-100"; return false; }
  if (pct <= dutyMin_)            { err = "max must be > min";  return false; }
  dutyMax_ = pct;
  return true;
}

bool SweepController::setStep(float pct, String& err) {
  if (pct <= 0.0f)                 { err = "step must be > 0";          return false; }
  if (pct > (dutyMax_ - dutyMin_)) { err = "step must be <= (max-min)"; return false; }
  dutyStep_ = pct;
  return true;
}

bool SweepController::setFreq(uint32_t hz, String& err) {
  if (hz < MIN_FREQ_HZ || hz > MAX_FREQ_HZ) {
    err = "freq must be " + String(MIN_FREQ_HZ) + "-" + String(MAX_FREQ_HZ) + " Hz";
    return false;
  }
  freqHz_ = hz;
  // If we're in duty mode the fixed carrier changes live; re-assert the duty.
  if (mode_ == Mode::DUTY) {
    reconfigureCarrier(freqHz_);
    applyDutyPercent(currentDutyPct_);
  }
  return true;
}

// ---- Validated setters: frequency-mode ------------------------------------
bool SweepController::setFMin(uint32_t hz, String& err) {
  if (hz < MIN_FREQ_HZ || hz > MAX_FREQ_HZ) {
    err = "fmin must be " + String(MIN_FREQ_HZ) + "-" + String(MAX_FREQ_HZ) + " Hz";
    return false;
  }
  if (hz >= freqMax_) { err = "fmin must be < fmax"; return false; }
  freqMin_ = hz;
  return true;
}

bool SweepController::setFMax(uint32_t hz, String& err) {
  if (hz < MIN_FREQ_HZ || hz > MAX_FREQ_HZ) {
    err = "fmax must be " + String(MIN_FREQ_HZ) + "-" + String(MAX_FREQ_HZ) + " Hz";
    return false;
  }
  if (hz <= freqMin_) { err = "fmax must be > fmin"; return false; }
  freqMax_ = hz;
  return true;
}

bool SweepController::setFStep(uint32_t hz, String& err) {
  if (hz == 0)                       { err = "fstep must be > 0";          return false; }
  if (hz > (freqMax_ - freqMin_))    { err = "fstep must be <= (fmax-fmin)"; return false; }
  freqStep_ = hz;
  return true;
}

bool SweepController::setDutyFixed(float pct, String& err) {
  if (pct < 0.0f || pct > 100.0f) { err = "duty must be 0-100"; return false; }
  dutyFixed_ = pct;
  // If sweeping frequency right now, apply the new held duty immediately.
  if (mode_ == Mode::FREQ && state_ == State::RUNNING) applyDutyPercent(dutyFixed_);
  return true;
}

// ---- Validated setters: shared --------------------------------------------
bool SweepController::setPeriod(uint32_t ms, String& err) {
  if (ms == 0) { err = "period must be > 0 ms"; return false; }
  periodMs_ = ms;
  return true;
}

bool SweepController::setPin(int pin, String& err) {
  if (!isOutputCapableGpio(pin)) {
    err = "not an output-capable GPIO (avoid 6-11/34/35/36/39)";
    return false;
  }
  if ((uint8_t)pin == gpioPin_) return true;  // no-op

  // Move the LEDC output to the new pin: detach the old, attach the new.
  if (attached_) ledcDetachPin(gpioPin_);
  gpioPin_ = (uint8_t)pin;
  ledcAttachPin(gpioPin_, LEDC_CHANNEL);
  attached_ = true;
  applyDutyPercent(currentDutyPct_);          // re-assert current duty on new pin
  return true;
}

const char* SweepController::stateName(State s) {
  switch (s) {
    case State::STOPPED: return "STOPPED";
    case State::RUNNING: return "RUNNING";
    case State::PAUSED:  return "PAUSED";
    case State::HOLD:    return "HOLD";
  }
  return "?";
}

const char* SweepController::modeName(Mode m) {
  return (m == Mode::DUTY) ? "DUTY" : "FREQ";
}

void SweepController::printStatus(Stream& out) const {
  uint32_t counts = (uint32_t)lroundf(currentDutyPct_ / 100.0f * (float)maxDutyCounts());
  out.println(F("---- Duty Sweep status ----"));
  out.printf("  mode       : %s sweep\r\n", modeName(mode_));
  out.printf("  state      : %s\r\n", stateName(state_));
  out.printf("  carrier    : %lu Hz set, %.2f Hz actual (live)\r\n",
             (unsigned long)currentFreq_, achievableFreq(currentFreq_, resBits_));
  out.printf("  resolution : %u-bit (%lu max counts)\r\n",
             resBits_, (unsigned long)maxDutyCounts());
  out.printf("  gpioPin    : %u\r\n", gpioPin_);
  out.println(F("  [duty mode] sweep duty, fixed carrier:"));
  out.printf("    dutyMin  : %.2f %%\r\n", dutyMin_);
  out.printf("    dutyMax  : %.2f %%\r\n", dutyMax_);
  out.printf("    dutyStep : %.2f %%\r\n", dutyStep_);
  out.printf("    freq     : %lu Hz\r\n", (unsigned long)freqHz_);
  out.println(F("  [freq mode] sweep carrier, fixed duty:"));
  out.printf("    freqMin  : %lu Hz\r\n", (unsigned long)freqMin_);
  out.printf("    freqMax  : %lu Hz\r\n", (unsigned long)freqMax_);
  out.printf("    freqStep : %lu Hz\r\n", (unsigned long)freqStep_);
  out.printf("    duty     : %.2f %%\r\n", dutyFixed_);
  out.println(F("  [shared]"));
  out.printf("    period   : %lu ms (one full up+down)\r\n", (unsigned long)periodMs_);
  out.printf("    dwell    : %lu ms/step\r\n", (unsigned long)dwellMs());
  out.printf("    curDuty  : %.2f %%  (%lu / %lu counts)\r\n",
             currentDutyPct_, (unsigned long)counts, (unsigned long)maxDutyCounts());
  out.println(F("---------------------------"));
}
