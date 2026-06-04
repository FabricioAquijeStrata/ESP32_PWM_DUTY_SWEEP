// CommandParser.cpp
#include "CommandParser.h"
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

CommandParser::CommandParser(SweepController& sweep, Stream& io)
    : sweep_(sweep), io_(io), len_(0), overflow_(false) {}

void CommandParser::printBanner() const {
  io_.println();
  io_.println(F("=== ESP32 Duty-Sweep PWM Builder ==="));
  io_.println(F("500 Hz carrier, looping triangle duty sweep."));
  io_.println(F("Type 'help' for commands, 'status' for current state."));
  io_.println();
}

void CommandParser::printHelp() const {
  io_.println(F("Commands (case-insensitive verb):"));
  io_.println(F("  mode duty|freq    choose what to sweep (stops the sweep)"));
  io_.println(F("  -- DUTY mode (sweep duty, fixed carrier) --"));
  io_.println(F("  set min <pct>     duty low rail, 0-100, must be < max"));
  io_.println(F("  set max <pct>     duty high rail, 0-100, must be > min"));
  io_.println(F("  set step <pct>    duty increment per step, > 0 and <= (max-min)"));
  io_.println(F("  set freq <hz>     fixed carrier frequency, 100-5000 Hz"));
  io_.println(F("  -- FREQ mode (sweep carrier, fixed duty) --"));
  io_.println(F("  set fmin <hz>     freq low rail, 100-5000, must be < fmax"));
  io_.println(F("  set fmax <hz>     freq high rail, 100-5000, must be > fmin"));
  io_.println(F("  set fstep <hz>    freq increment per step, > 0 and <= (fmax-fmin)"));
  io_.println(F("  set duty <pct>    fixed duty held during freq sweep, 0-100"));
  io_.println(F("  -- shared --"));
  io_.println(F("  set period <ms>   time for one full up+down sweep, > 0"));
  io_.println(F("  set pin <gpio>    output GPIO (avoid 6-11/34/35/36/39)"));
  io_.println(F("  start             begin sweeping the active quantity"));
  io_.println(F("  stop              halt sweep, drive output to 0%"));
  io_.println(F("  pause             freeze where we are"));
  io_.println(F("  resume            continue after pause"));
  io_.println(F("  hold <pct>        freeze output at a fixed duty"));
  io_.println(F("  status            print all params + current state"));
  io_.println(F("  help              this list"));
}

void CommandParser::poll() {
  while (io_.available() > 0) {
    char c = (char)io_.read();

    if (c == '\n' || c == '\r') {
      if (overflow_) {
        // The line we were building was too long; report and reset.
        io_.println(F("ERR: line too long, ignored"));
        overflow_ = false;
        len_ = 0;
        continue;
      }
      if (len_ == 0) continue;          // blank line: ignore
      buf_[len_] = '\0';
      dispatch(buf_);
      len_ = 0;
      continue;
    }

    if (overflow_) continue;            // still discarding an over-long line

    if (len_ + 1 >= BUF_SIZE) {         // leave room for the NUL terminator
      overflow_ = true;                 // mark and keep draining until newline
      continue;
    }
    buf_[len_++] = c;
  }
}

// strtod with end-pointer check: rejects "abc", "12x", empty, etc.
bool CommandParser::parseFloatArg(const char* tok, float& out, const char* what) {
  if (tok == nullptr || *tok == '\0') {
    io_.printf("ERR: missing value for %s\r\n", what);
    return false;
  }
  char* end = nullptr;
  double v = strtod(tok, &end);
  if (end == tok || *end != '\0') {
    io_.printf("ERR: '%s' is not a valid number for %s\r\n", tok, what);
    return false;
  }
  out = (float)v;
  return true;
}

// strtol (base 10) with end-pointer check.
bool CommandParser::parseLongArg(const char* tok, long& out, const char* what) {
  if (tok == nullptr || *tok == '\0') {
    io_.printf("ERR: missing value for %s\r\n", what);
    return false;
  }
  char* end = nullptr;
  long v = strtol(tok, &end, 10);
  if (end == tok || *end != '\0') {
    io_.printf("ERR: '%s' is not a valid integer for %s\r\n", tok, what);
    return false;
  }
  out = v;
  return true;
}

void CommandParser::dispatch(char* line) {
  // Tokenize on whitespace. strtok mutates `line`, which is fine (it's buf_).
  char* verb = strtok(line, " \t");
  if (verb == nullptr) return;

  // Lowercase the verb in place for case-insensitive matching.
  for (char* p = verb; *p; ++p) *p = (char)tolower((unsigned char)*p);

  String err;

  if (strcmp(verb, "set") == 0) {
    char* what = strtok(nullptr, " \t");
    char* val  = strtok(nullptr, " \t");
    if (what == nullptr) { io_.println(F("ERR: 'set' needs a field (min/max/step/period/pin/freq)")); return; }
    for (char* p = what; *p; ++p) *p = (char)tolower((unsigned char)*p);

    if (strcmp(what, "min") == 0) {
      float v; if (!parseFloatArg(val, v, "min")) return;
      if (sweep_.setMin(v, err)) io_.printf("OK: dutyMin = %.2f %%\r\n", v);
      else                       io_.printf("ERR: %s\r\n", err.c_str());

    } else if (strcmp(what, "max") == 0) {
      float v; if (!parseFloatArg(val, v, "max")) return;
      if (sweep_.setMax(v, err)) io_.printf("OK: dutyMax = %.2f %%\r\n", v);
      else                       io_.printf("ERR: %s\r\n", err.c_str());

    } else if (strcmp(what, "step") == 0) {
      float v; if (!parseFloatArg(val, v, "step")) return;
      if (sweep_.setStep(v, err)) io_.printf("OK: dutyStep = %.2f %%\r\n", v);
      else                        io_.printf("ERR: %s\r\n", err.c_str());

    } else if (strcmp(what, "period") == 0) {
      long v; if (!parseLongArg(val, v, "period")) return;
      if (v < 0) { io_.println(F("ERR: period must be > 0 ms")); return; }
      if (sweep_.setPeriod((uint32_t)v, err)) io_.printf("OK: sweepPeriod = %ld ms\r\n", v);
      else                                    io_.printf("ERR: %s\r\n", err.c_str());

    } else if (strcmp(what, "pin") == 0) {
      long v; if (!parseLongArg(val, v, "pin")) return;
      if (sweep_.setPin((int)v, err)) io_.printf("OK: gpioPin = %ld\r\n", v);
      else                            io_.printf("ERR: %s\r\n", err.c_str());

    } else if (strcmp(what, "freq") == 0) {
      long v; if (!parseLongArg(val, v, "freq")) return;
      if (v < 0) { io_.println(F("ERR: freq must be positive")); return; }
      if (sweep_.setFreq((uint32_t)v, err)) io_.printf("OK: freq = %ld Hz\r\n", v);
      else                                  io_.printf("ERR: %s\r\n", err.c_str());

    } else if (strcmp(what, "fmin") == 0) {
      long v; if (!parseLongArg(val, v, "fmin")) return;
      if (v < 0) { io_.println(F("ERR: fmin must be positive")); return; }
      if (sweep_.setFMin((uint32_t)v, err)) io_.printf("OK: freqMin = %ld Hz\r\n", v);
      else                                  io_.printf("ERR: %s\r\n", err.c_str());

    } else if (strcmp(what, "fmax") == 0) {
      long v; if (!parseLongArg(val, v, "fmax")) return;
      if (v < 0) { io_.println(F("ERR: fmax must be positive")); return; }
      if (sweep_.setFMax((uint32_t)v, err)) io_.printf("OK: freqMax = %ld Hz\r\n", v);
      else                                  io_.printf("ERR: %s\r\n", err.c_str());

    } else if (strcmp(what, "fstep") == 0) {
      long v; if (!parseLongArg(val, v, "fstep")) return;
      if (v < 0) { io_.println(F("ERR: fstep must be positive")); return; }
      if (sweep_.setFStep((uint32_t)v, err)) io_.printf("OK: freqStep = %ld Hz\r\n", v);
      else                                   io_.printf("ERR: %s\r\n", err.c_str());

    } else if (strcmp(what, "duty") == 0) {
      float v; if (!parseFloatArg(val, v, "duty")) return;
      if (sweep_.setDutyFixed(v, err)) io_.printf("OK: fixed duty = %.2f %%\r\n", v);
      else                             io_.printf("ERR: %s\r\n", err.c_str());

    } else {
      io_.printf("ERR: unknown field '%s' (min/max/step/freq/fmin/fmax/fstep/duty/period/pin)\r\n", what);
    }

  } else if (strcmp(verb, "mode") == 0) {
    char* m = strtok(nullptr, " \t");
    if (m == nullptr) { io_.println(F("ERR: 'mode' needs duty|freq")); return; }
    for (char* p = m; *p; ++p) *p = (char)tolower((unsigned char)*p);
    if (strcmp(m, "duty") == 0) {
      sweep_.setMode(SweepController::Mode::DUTY);
      io_.println(F("OK: mode = DUTY (sweeping duty; stopped, issue 'start')"));
    } else if (strcmp(m, "freq") == 0) {
      sweep_.setMode(SweepController::Mode::FREQ);
      io_.println(F("OK: mode = FREQ (sweeping frequency; stopped, issue 'start')"));
    } else {
      io_.printf("ERR: unknown mode '%s' (duty|freq)\r\n", m);
    }

  } else if (strcmp(verb, "start") == 0) {
    sweep_.start();
    io_.println(F("OK: sweep started"));

  } else if (strcmp(verb, "stop") == 0) {
    sweep_.stop();
    io_.println(F("OK: sweep stopped, output 0%"));

  } else if (strcmp(verb, "pause") == 0) {
    sweep_.pause();
    io_.println(F("OK: sweep paused"));

  } else if (strcmp(verb, "resume") == 0) {
    sweep_.resume();
    io_.println(F("OK: sweep resumed"));

  } else if (strcmp(verb, "hold") == 0) {
    char* val = strtok(nullptr, " \t");
    float v; if (!parseFloatArg(val, v, "hold")) return;
    if (v < 0.0f || v > 100.0f) { io_.println(F("ERR: hold value must be 0-100")); return; }
    sweep_.hold(v);
    io_.printf("OK: holding at %.2f %%\r\n", v);

  } else if (strcmp(verb, "status") == 0) {
    sweep_.printStatus(io_);

  } else if (strcmp(verb, "help") == 0) {
    printHelp();

  } else {
    io_.printf("ERR: unknown command '%s' (type 'help')\r\n", verb);
  }
}
