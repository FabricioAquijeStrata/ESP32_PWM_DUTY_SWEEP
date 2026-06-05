// SweepController.h
//
// Owns the PWM carrier (ESP32 LEDC peripheral) and a triangle-sweep state
// machine that can sweep EITHER the duty cycle or the carrier frequency:
//
//   MODE_DUTY : duty ramps dutyMin->dutyMax->dutyMin (triangle, bounces, never
//               0%), carrier held fixed at freqHz_.
//   MODE_FREQ : carrier frequency ramps freqMin->freqMax->freqMin (triangle,
//               bounces), duty held fixed at dutyFixed_.
//
// The carrier is generated entirely in hardware by LEDC. In duty mode we only
// touch the duty register, so the frequency is rock-steady. In frequency mode
// each step reconfigures the LEDC timer (and re-picks the best resolution for
// the new frequency) and re-asserts the held duty.
//
// All timing is non-blocking: update() is polled from loop() with millis(),
// there is no delay() and no ISR.

#pragma once

#include <Arduino.h>

class SweepController {
public:
  // Sweep/state machine states.
  //   STOPPED : output forced to 0% (off), sweep halted.
  //   RUNNING : the active quantity (duty or freq) ramps as a triangle.
  //   PAUSED  : sweep frozen wherever it was.
  //   HOLD    : duty frozen at an explicit value (set via hold()).
  enum class State : uint8_t { STOPPED, RUNNING, PAUSED, HOLD };

  // Which quantity the sweep ramps.
  enum class Mode : uint8_t { DUTY, FREQ };

  // ---- LEDC hardware constants --------------------------------------------
  // The LEDC timer derives the carrier from an 80 MHz source clock through a
  // Q10.8 *fractional* divider (8 fractional bits) and a 2^bits counter:
  //   freq = LEDC_CLK_HZ / (divider * 2^bits),  divider = N/256, N in [256, 2^18).
  // Because the divider granularity is only 1/256, not every (freq, bits) pair
  // lands on the requested frequency. At the top of the [10,17] window the miss
  // can be ~1 Hz: 500 Hz at 17-bit wants divider 312.5, rounds to 313, and emits
  // 499 Hz. computeResolution() therefore picks the HIGHEST resolution whose
  // achievable carrier is within RES_FREQ_TOL_HZ of the best the window allows,
  // trading at most one duty bit for an on-target frequency.
  //
  //   e.g. at  500 Hz: divider exact at 16-bit (625/256) -> 16-bit  ~655 cnt/%
  //        at 5000 Hz: 80e6/5000 = 16,000 counts          -> 13-bit  ~82 cnt/%
  // Both leave far more than 100 counts per 1%, so 1% steps resolve cleanly.
  static constexpr uint32_t LEDC_CLK_HZ     = 80000000UL; // LEDC source clock (APB)
  static constexpr uint8_t  RES_BITS_MAX    = 17;         // highest we allow
  static constexpr uint8_t  RES_BITS_MIN    = 10;         // spec floor (clean 1% steps)
  static constexpr uint8_t  LEDC_CHANNEL    = 0;          // LEDC channel 0 (timer 0)
  static constexpr double   RES_FREQ_TOL_HZ = 0.5;        // accept a lower res if it
                                                          // gets this much closer in Hz

  // Allowed carrier frequency range (Hz). Across this band the accuracy-aware
  // selection stays >= RES_BITS_MIN (10-bit) -- it may trade duty bits for
  // frequency accuracy near the top of the band -- so 1% duty steps stay clean.
  static constexpr uint32_t MIN_FREQ_HZ = 100;
  static constexpr uint32_t MAX_FREQ_HZ = 5000;

  // Construct with the firmware defaults. All are runtime-overridable.
  SweepController(uint8_t  gpioPin  = 18,
                  float    dutyMin  = 60.0f,
                  float    dutyMax  = 90.0f,
                  float    dutyStep = 1.0f,
                  uint32_t periodMs = 30000,
                  uint32_t freqHz   = 500);

  // Configure the LEDC peripheral and apply the initial duty. Call once in setup().
  void begin();

  // Poll from loop(); advances the sweep when the per-step dwell has elapsed.
  void update(uint32_t nowMs);

  // ---- Sweep control ------------------------------------------------------
  void start();             // begin sweeping the active quantity from its low rail
  void stop();              // halt and drive output to 0%
  void pause();             // freeze where we are
  void resume();            // continue sweeping after a pause
  void hold(float pct);     // freeze duty at an explicit value (validated)

  // ---- Validated setters. Return true on success; on failure return false
  //      and write a human-readable reason into `err`. ------------------------
  // Duty-mode sweep rails + fixed carrier:
  bool setMin(float pct, String& err);
  bool setMax(float pct, String& err);
  bool setStep(float pct, String& err);
  bool setFreq(uint32_t hz, String& err);     // fixed carrier used in DUTY mode
  // Frequency-mode sweep rails + fixed duty:
  bool setFMin(uint32_t hz, String& err);
  bool setFMax(uint32_t hz, String& err);
  bool setFStep(uint32_t hz, String& err);
  bool setDutyFixed(float pct, String& err);  // fixed duty used in FREQ mode
  // Shared:
  bool setPeriod(uint32_t ms, String& err);
  bool setPin(int pin, String& err);
  void setMode(Mode m);                       // stops the sweep; takes effect on start

  // Print all parameters + live state to the given stream.
  void printStatus(Stream& out) const;

  // Computed per-step dwell time (ms) for the active mode.
  uint32_t dwellMs() const;

  // LEDC resolution (bits) chosen for the given frequency: the highest bit count
  // in [RES_BITS_MIN, RES_BITS_MAX] whose achievable carrier is within
  // RES_FREQ_TOL_HZ of the closest the window can reach. Static so a host tool's
  // math can mirror it.
  static uint8_t computeResolution(uint32_t freqHz);

  // Frequency (Hz) the LEDC hardware will actually emit at the given resolution,
  // modeling the Q10.8 divider's rounding. Exposed for the same mirroring.
  static double  achievableFreq(uint32_t freqHz, uint8_t bits);

private:
  // Chokepoint for duty: clamp percent to [0,100], map to counts at the current
  // resolution, write the duty register, update currentDutyPct_.
  void applyDutyPercent(float pct);

  // Chokepoint for frequency: clamp to [MIN,MAX], re-pick resolution, reconfigure
  // the LEDC timer, (re)attach the pin, update currentFreq_/resBits_.
  void reconfigureCarrier(uint32_t hz);

  uint32_t maxDutyCounts() const { return (1UL << resBits_) - 1UL; }

  static const char* stateName(State s);
  static const char* modeName(Mode m);

  // ---- Parameters ---------------------------------------------------------
  uint8_t  gpioPin_;
  // Duty-sweep params + fixed carrier (DUTY mode):
  float    dutyMin_;
  float    dutyMax_;
  float    dutyStep_;
  uint32_t freqHz_;
  // Frequency-sweep params + fixed duty (FREQ mode):
  uint32_t freqMin_;
  uint32_t freqMax_;
  uint32_t freqStep_;
  float    dutyFixed_;
  // Shared:
  uint32_t periodMs_;
  Mode     mode_;

  // ---- Runtime state ------------------------------------------------------
  State    state_;
  uint8_t  resBits_;        // LEDC resolution currently programmed
  float    currentDutyPct_; // duty currently on the output
  uint32_t currentFreq_;    // carrier frequency currently on the output
  int8_t   direction_;      // +1 ramping up, -1 ramping down
  uint32_t lastStepMs_;
  bool     attached_;       // whether LEDC is currently attached to gpioPin_
};
