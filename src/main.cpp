// main.cpp
//
// ESP32 Duty-Sweep PWM Builder entry point.
//
// Generates a fixed 500 Hz PWM carrier on a GPIO using the ESP32 LEDC hardware
// peripheral, and continuously sweeps the duty cycle in a triangle pattern
// between a configurable min and max. Everything is controllable over serial at
// 115200 baud (see CommandParser / README for the protocol).
//
// The design is fully non-blocking: loop() drains serial and steps the sweep
// via millis(), with no delay(). The 500 Hz carrier is produced in hardware by
// LEDC and is never disturbed by the duty updates.

#include <Arduino.h>
#include "SweepController.h"
#include "CommandParser.h"

// Firmware defaults (all overridable at runtime over serial):
//   pin=18, min=60%, max=90%, step=1%, period=30000 ms (-> 500 ms/step).
static SweepController sweep(/*gpioPin*/ 18,
                             /*dutyMin*/ 60.0f,
                             /*dutyMax*/ 90.0f,
                             /*dutyStep*/ 1.0f,
                             /*periodMs*/ 30000);

static CommandParser parser(sweep, Serial);

void setup() {
  Serial.begin(115200);
  // Brief settle so the first banner isn't lost on some hosts opening the port.
  delay(50);

  sweep.begin();           // configure LEDC, attach pin, output starts at 0% (STOPPED)

  parser.printBanner();
  sweep.printStatus(Serial);
}

void loop() {
  parser.poll();           // handle any pending serial commands (non-blocking)
  sweep.update(millis());  // step the duty sweep if its dwell has elapsed
}
