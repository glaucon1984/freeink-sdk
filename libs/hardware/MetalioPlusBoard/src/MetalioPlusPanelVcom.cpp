#include "MetalioPlusPanelVcom.h"

#include <Arduino.h>
#include <BoardConfig.h>
#include <HardwareSerial.h>
#include <MetalioEInk4PlusBoard.h>
#if FREEINK_DRIVER_SQUID
#include <MetalioPlusPanelIdle.h>
#include <SquidPanelVcom.h>
#endif

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace freeink {
namespace metalioplus {
namespace {

// Vendor config.h: BT_AUDIO_TX_PIN / BT_AUDIO_RX_PIN, 115200 8N1.
constexpr int PIN_BT_TX = 39;
constexpr int PIN_BT_RX = 38;
constexpr uint32_t BT_BAUD = 115200;
constexpr int RECORD_SLOT = 470;
// The chip needs 700 ms after its rail comes up (vendor kBootSettleUs).
constexpr uint32_t CHIP_SETTLE_MS = 1500;

struct Link {
  HardwareSerial uart{1};
  PanelRecord* record = nullptr;
  bool anyLine = false;

  void note(const char* line) {
    anyLine = true;
    char* t = record->transcript;
    const size_t cap = sizeof(record->transcript);
    const size_t used = strlen(t);
    if (used + 4 >= cap) return;
    snprintf(t + used, cap - used, "%s%s", used ? " | " : "", line);
  }

  // Waits for a line that starts with `prefix` and copies it to `line`. A line
  // of ERROR or FAIL ends the wait too, and is copied. False on timeout.
  bool waitFor(const char* prefix, uint32_t timeoutMs, char* line, size_t cap) {
    const uint32_t start = millis();
    size_t length = 0;
    bool overflow = false;
    while (millis() - start < timeoutMs) {
      if (!uart.available()) {
        delay(5);
        continue;
      }
      const int c = uart.read();
      if (c == '\r' || c == '\n') {
        line[length] = '\0';
        const bool usable = length > 0 && !overflow;
        length = 0;
        overflow = false;
        if (!usable) continue;
        note(line);
        if (strstr(line, prefix) || strcmp(line, "ERROR") == 0 || strcmp(line, "FAIL") == 0) return true;
      } else if (c >= 32 && c < 127) {
        if (length + 1 < cap) {
          line[length++] = static_cast<char>(c);
        } else {
          overflow = true;
        }
      }
    }
    line[0] = '\0';
    return false;
  }

  void send(const char* command) {
    while (uart.available()) uart.read();
    uart.print(command);
    uart.flush();
  }
};

bool validPanelId(const char* id) {
  if (!id[0] || strlen(id) >= sizeof(PanelRecord::panelId)) return false;
  for (const char* p = id; *p; ++p) {
    const bool ok =
        (*p >= 'A' && *p <= 'Z') || (*p >= 'a' && *p <= 'z') || (*p >= '0' && *p <= '9') || *p == '-' || *p == '_';
    if (!ok) return false;
  }
  return true;
}

// "AT+RDATA=470,V1|-1380|E0470A14-AF_TEST" -> 1380 and the identifier.
bool parseRecord(const char* line, PanelRecord& out) {
  char prefix[24];
  snprintf(prefix, sizeof(prefix), "AT+RDATA=%d,V1|", RECORD_SLOT);
  const char* payload = strstr(line, prefix);
  if (!payload) return false;
  payload += strlen(prefix);
  char* end = nullptr;
  const long mv = strtol(payload, &end, 10);
  if (end == payload || *end != '|') return false;
  // Stored negative, with the limits and 10 mV step of the vendor's tool.
  if (mv > -MIN_VCOM_MV || mv < -MAX_VCOM_MV || mv % 10 != 0) return false;
  if (!validPanelId(end + 1)) return false;
  out.vcomMv = static_cast<int>(-mv);
  snprintf(out.panelId, sizeof(out.panelId), "%s", end + 1);
  return true;
}

}  // namespace

PanelRecordResult readPanelRecord(PanelRecord& out) {
  out = PanelRecord{};
  // The chip is on the radio rail, which ensureBooted() switches on.
  if (!ensureBooted()) return PanelRecordResult::NoAnswer;
  const uint32_t up = millis();
  if (up < CHIP_SETTLE_MS) delay(CHIP_SETTLE_MS - up);

  Link link;
  link.record = &out;
  link.uart.begin(BT_BAUD, SERIAL_8N1, PIN_BT_RX, PIN_BT_TX);
  delay(20);

  char line[128];
  char command[24];
  snprintf(command, sizeof(command), "AT+RDATA=%d\r\n", RECORD_SLOT);
  // With the comma, so an echo of the command is not taken for the answer.
  char answer[24];
  snprintf(answer, sizeof(answer), "AT+RDATA=%d,", RECORD_SLOT);

  link.send("AT+GVER=1\r\n");
  if (link.waitFor("AT+GVER=", 600, line, sizeof(line))) {
    const char* version = strstr(line, "AT+GVER=");
    if (version) snprintf(out.chipVersion, sizeof(out.chipVersion), "%s", version + 8);
  }

  link.send(command);
  bool replied = link.waitFor(answer, 1800, line, sizeof(line));
  if (!replied && link.anyLine) {
    // The chip is there but did not answer the read. The vendor firmware only
    // reads after its audio-mode setup, so run that (as it does at every boot)
    // and ask once more.
    link.send("AT+RX=2\r\n");
    delay(700);
    link.send("AT+MODE=1\r\n");
    char ack[128];
    link.waitFor("SET MODE 1", 1000, ack, sizeof(ack));
    link.send(command);
    replied = link.waitFor(answer, 1800, line, sizeof(line));
  }
  link.uart.end();

  if (replied && parseRecord(line, out)) return PanelRecordResult::Found;
  return link.anyLine ? PanelRecordResult::NoRecord : PanelRecordResult::NoAnswer;
}

#if FREEINK_DRIVER_SQUID
// With EPDiy these are in MetalioPlusEpdBoard.cpp, next to the power sequence
// that uses the value. SQUID owns that sequence; SquidDriver reads the request.

bool setPanelVcomMv(int mv) {
  if (mv != 0 && (mv < MIN_VCOM_MV || mv > MAX_VCOM_MV || mv % 10 != 0)) return false;
  squidPanelVcom().requestedMillivolts.store(mv, std::memory_order_relaxed);
  return true;
}

int panelOwnVcomMv() {
  const int own = squidPanelVcom().ownMillivolts.load(std::memory_order_relaxed);
  return own > 0 ? own : DEFAULT_VCOM_MV;
}

int panelVcomMv() {
  const int requested = squidPanelVcom().requestedMillivolts.load(std::memory_order_relaxed);
  return requested > 0 ? requested : panelOwnVcomMv();
}

// SQUID parks the scan lines itself; there is nothing to hold for the radio.
void setRadioActive(bool active) { (void)active; }
#endif

}  // namespace metalioplus
}  // namespace freeink
