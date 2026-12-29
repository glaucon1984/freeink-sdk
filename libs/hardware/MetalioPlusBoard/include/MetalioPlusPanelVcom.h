#pragma once

// Panel VCOM on the Metalio E-Ink4-Plus, and the factory's record of it.
// No EPDiy headers here, so a consumer's HAL can include this alone.
//
// The vendor's factory tool scans the label of the installed panel and stores
// its VCOM in the Bluetooth audio chip: slot 470, "V1|-1380|<panel id>". The
// vendor firmware reads it at boot from v2.0.80 on and needs Bluetooth chip
// firmware 1.08 or later for it (tools/vcom/README.md in
// CloudZao/Metalio-E-INK4-Plus). The record is outside the ESP flash, so
// flashing another firmware leaves it in place. A unit made before the factory
// began writing it has none.

#include <stddef.h>
#include <stdint.h>

namespace freeink {
namespace metalioplus {

// VCOM magnitude in millivolts (1200 means -1.2 V), written to the TPS65185 at
// each panel power-on, so a change takes effect with the next frame once the
// rails have dropped. The right value is printed on each panel's label; the
// vendor firmware accepts 1000..3000 in steps of 10 and uses 1200 without one.
constexpr int DEFAULT_VCOM_MV = 1200;
constexpr int MIN_VCOM_MV = 1000;
constexpr int MAX_VCOM_MV = 3000;
// False, and no change, if mv is out of range or not a multiple of 10.
//
// With the SQUID driver the value is taken before the next frame, and 0 is
// accepted too: it gives the choice back to the driver, which calibrates the
// panel's VCOM once and stores it (SquidDriver.h). With EPDiy there is no such
// value and 0 is out of range.
bool setPanelVcomMv(int mv);
// The value in use: the one set here, or else the driver's own.
int panelVcomMv();
// What the driver uses when none is set here: SQUID's stored calibration
// (DEFAULT_VCOM_MV until there is one, or before the display has started), and
// DEFAULT_VCOM_MV with EPDiy.
int panelOwnVcomMv();

enum class PanelRecordResult : uint8_t {
  Found,     // a valid record: vcomMv and panelId are filled in
  NoRecord,  // the chip answered, but not with a valid record
  NoAnswer,  // nothing came back on the UART
};

struct PanelRecord {
  int vcomMv = 0;             // magnitude: 1380 for a label of -1.38 V
  char panelId[80] = {};      // the panel label's identifier
  char chipVersion[32] = {};  // the chip's AT+GVER reply; empty if it gave none
  char transcript[200] = {};  // every line the chip sent, " | " between them, for logs
};

// Asks the Bluetooth audio chip for the record. Read only: it sends AT+GVER and
// AT+RDATA, and the vendor's two audio-mode commands if the chip answers the
// first but not the second. Nothing is stored on the chip. Blocks for up to
// about 5 s, so call it from a task that may wait. Takes UART1 on GPIO39 (TX)
// and GPIO38 (RX) for the call and releases it afterwards.
PanelRecordResult readPanelRecord(PanelRecord& out);

}  // namespace metalioplus
}  // namespace freeink
