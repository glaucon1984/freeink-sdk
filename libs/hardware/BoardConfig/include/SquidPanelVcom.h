#pragma once

// The VCOM a consumer asks SquidDriver for, and the one the driver would use by
// itself. Two shared numbers and no SQUID headers, so a board library or a
// consumer's HAL can include this alone.
//
// SquidDriver calibrates the panel's VCOM once and stores it. A consumer that
// knows better (the value on the panel's label, or a user's choice) asks for
// its own here; the driver applies it before the next frame, where the board's
// SquidPanel can set VCOM after creation (SquidPanel::setVcomMillivolts).

#include <atomic>

namespace freeink {

struct SquidPanelVcom {
  // Asked for in place of the driver's own value, in mV below ground (1200
  // means -1.2 V); 0: none. Safe to write from any task.
  std::atomic<int> requestedMillivolts{0};
  // The driver's own value: its stored calibration, or the board's default
  // until there is one. 0 before the driver has started. Written by the driver.
  std::atomic<int> ownMillivolts{0};
};

inline SquidPanelVcom& squidPanelVcom() {
  static SquidPanelVcom vcom;
  return vcom;
}

}  // namespace freeink
