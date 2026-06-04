// CommandParser.h
//
// Non-blocking, line-based serial command parser for the duty sweep. It
// accumulates incoming characters into a bounded buffer until a newline, then
// dispatches one command. Malformed input never crashes the firmware: it prints
// an "ERR: ..." line and keeps running.

#pragma once

#include <Arduino.h>
#include "SweepController.h"

class CommandParser {
public:
  CommandParser(SweepController& sweep, Stream& io);

  // Print the full command reference (mirrored in README.md).
  void printHelp() const;

  // Print the startup banner + hint.
  void printBanner() const;

  // Call every loop(): drains available serial bytes, dispatches on newline.
  void poll();

private:
  // Parse + execute one complete command line.
  void dispatch(char* line);

  // Helpers: parse a numeric argument with full validation. Return true on
  // success, else print an ERR and return false.
  bool parseFloatArg(const char* tok, float& out, const char* what);
  bool parseLongArg(const char* tok, long& out, const char* what);

  SweepController& sweep_;
  Stream&          io_;

  static constexpr size_t BUF_SIZE = 64;
  char   buf_[BUF_SIZE];
  size_t len_;
  bool   overflow_;   // current line exceeded the buffer; discard to next newline
};
