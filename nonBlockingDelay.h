/*
 * Non-Blocking Delay Class
 * 
 * Provides a way to create delays without blocking the main loop.
 * Useful for Arduino projects that need to maintain responsiveness
 * while waiting for time intervals to elapse.
 */

#ifndef NON_BLOCKING_DELAY_H
#define NON_BLOCKING_DELAY_H

#include <Arduino.h>

class nblock_delay {
public:
  /*
   * Constructor
   * @param interval  Duration in milliseconds before the delay "triggers"
   */
  nblock_delay(const unsigned long interval)
    : interval_(interval),
      last_seen_(millis()) {}

  bool trigger() {
    if (millis() - last_seen_ > interval_) {
      last_seen_ = millis();
      return false;  // Interval elapsed - "triggered"
    }
    return true;     // Still waiting
  }

  ~nblock_delay() {}

private:
  const unsigned long interval_;
  unsigned long last_seen_;
};

#endif // NON_BLOCKING_DELAY_H