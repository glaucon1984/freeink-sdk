#include <BoardConfig.h>

// The EPDiy glue. A build that drives the panel with SQUID still lists this
// library for the factory record reader (MetalioPlusPanelVcom.cpp) and has no
// EPDiy headers.
#if FREEINK_DRIVER_EPDIY

#include "MetalioPlusEpdBoard.h"

#include <MetalioPlusPanelIdle.h>

#include <atomic>

#include <Arduino.h>
#include <I2cBusLock.h>
#include <Wire.h>
#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_log.h>
#include <esp_rom_sys.h>

extern "C" {
#include <epd_display.h>
#include <epdiy.h>
#include <output_lcd/lcd_driver.h>
}

namespace freeink {
namespace metalioplus {
namespace {

constexpr const char* TAG = "metalioplus";

// TPS65185 registers.
constexpr uint8_t TPS_ENABLE = 0x01;
constexpr uint8_t TPS_VCOM1 = 0x03;
constexpr uint8_t TPS_VCOM2 = 0x04;
constexpr uint8_t TPS_UPSEQ0 = 0x09;
constexpr uint8_t TPS_UPSEQ1 = 0x0A;
constexpr uint8_t TPS_PG = 0x0F;
constexpr uint8_t TPS_REVID = 0x10;
constexpr uint8_t TPS_ENABLE_ALL_RAILS = 0x3F;
constexpr uint8_t TPS_PG_ALL_GOOD = 0xFA;
// Power-up order and delays used by the vendor firmware.
constexpr uint8_t TPS_UPSEQ0_VALUE = 0xE4;
constexpr uint8_t TPS_UPSEQ1_VALUE = 0x55;
// From WAKEUP high to the first I2C access. The TPS65185 needs 1.8 ms; the
// vendor firmware waits 4 ms (EPD_TPS_WAKEUP_DELAY_US; 50 ms in its v2.0.71).
#ifndef FREEINK_TPS65185_WAKEUP_DELAY_MS
#define FREEINK_TPS65185_WAKEUP_DELAY_MS 4
#endif
constexpr uint32_t TPS_WAKEUP_DELAY_MS = FREEINK_TPS65185_WAKEUP_DELAY_MS;
constexpr uint32_t TPS_WAKEUP_LIMIT_MS = 50;  // the fixed wait this replaced

constexpr uint16_t TPS_LINES = (1u << PIN_TPS_VCOM_CTRL) | (1u << PIN_TPS_PWRUP) | (1u << PIN_TPS_WAKEUP);

// Parallel bus, board rev 1.3/1.4.
constexpr gpio_num_t PIN_DATA[8] = {GPIO_NUM_8,  GPIO_NUM_9,  GPIO_NUM_10, GPIO_NUM_11,
                                    GPIO_NUM_12, GPIO_NUM_13, GPIO_NUM_14, GPIO_NUM_15};
constexpr gpio_num_t PIN_XCL = GPIO_NUM_16;
constexpr gpio_num_t PIN_XLE = GPIO_NUM_17;
constexpr gpio_num_t PIN_XOE = GPIO_NUM_18;
constexpr gpio_num_t PIN_XSTL = GPIO_NUM_4;
constexpr gpio_num_t PIN_MODE = GPIO_NUM_19;
constexpr gpio_num_t PIN_SPV = GPIO_NUM_35;
constexpr gpio_num_t PIN_BORDER = GPIO_NUM_37;
constexpr gpio_num_t PIN_CKV = GPIO_NUM_40;

constexpr gpio_num_t BUS_PINS[] = {PIN_DATA[0], PIN_DATA[1], PIN_DATA[2], PIN_DATA[3], PIN_DATA[4], PIN_DATA[5],
                                   PIN_DATA[6], PIN_DATA[7], PIN_XCL,     PIN_XLE,     PIN_XOE,     PIN_XSTL,
                                   PIN_SPV,     PIN_CKV,     PIN_MODE,    PIN_BORDER};

bool expanderOk = false;
bool tpsOk = false;
int vcomMv = DEFAULT_VCOM_MV;
// Requested TPS65185 control lines; written by boardSetCtrl().
bool tpsWakeup = false;
bool tpsPwrup = false;
bool tpsVcomCtrl = false;

bool tpsWrite(uint8_t reg, uint8_t value) {
  const I2cBusLock lock;
  Wire.beginTransmission(TPS65185_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool tpsRead(uint8_t reg, uint8_t& value) {
  const I2cBusLock lock;
  Wire.beginTransmission(TPS65185_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(TPS65185_ADDR, static_cast<uint8_t>(1)) != 1) return false;
  value = Wire.read();
  return true;
}

// EPDiy calls set_ctrl around every frame; setOutputs() skips unchanged lines.
// Retried because a lost write while powering down would leave VCOM on the glass.
void writeTpsLines() {
  if (!expanderOk) return;
  const uint16_t value = (tpsWakeup ? 1u << PIN_TPS_WAKEUP : 0) | (tpsPwrup ? 1u << PIN_TPS_PWRUP : 0) |
                         (tpsVcomCtrl ? 1u << PIN_TPS_VCOM_CTRL : 0);
  for (int attempt = 0; attempt < 3; ++attempt) {
    if (setOutputs(TPS_LINES, value)) return;
    delay(2);
  }
  ESP_LOGE(TAG, "TPS65185 control lines not written");
}

bool waitPowerGoodPin(uint32_t timeoutMs) {
  const uint32_t start = millis();
  do {
    uint16_t inputs = 0;
    if (readInputs(inputs) && (inputs & (1u << PIN_TPS_PWR_GOOD))) return true;
    delay(1);
  } while (millis() - start < timeoutMs);
  return false;
}

bool waitRailsGood(uint32_t timeoutMs) {
  const uint32_t start = millis();
  do {
    uint8_t pg = 0;
    if (tpsRead(TPS_PG, pg) && (pg & TPS_PG_ALL_GOOD) == TPS_PG_ALL_GOOD) return true;
    delay(1);
  } while (millis() - start < timeoutMs);
  return false;
}

void driveLow(gpio_num_t pin) {
  gpio_reset_pin(pin);
  gpio_set_direction(pin, GPIO_MODE_OUTPUT);
  gpio_set_level(pin, 0);
}

// 1: XSTL is held low while the panel is off with the radio on, and the first
// frame after the radio is drawn over every pixel (eink4plus.17). 0: the radio
// changes nothing; XSTL is always parked high, the level LCD DE idles at.
#ifndef FREEINK_METALIOPLUS_XSTL_LOW_WITH_RADIO
#define FREEINK_METALIOPLUS_XSTL_LOW_WITH_RADIO 1
#endif

// Set by setRadioActive(): hold XSTL low, not high, while the panel is off.
std::atomic<bool> radioOn{false};
// The level XSTL was last parked at was low; boardInit() sets it from
// radioMarker for the first power-up after a restart.
std::atomic<bool> parkedLow{false};

// Set while the radio has been on and its traces not yet cleared
// (radioTracesCleared()). Kept through a restart: a Wi-Fi screen that restarts
// the reader on its way out (silentRestart) would otherwise leave them on the
// first frame after it.
constexpr uint32_t RADIO_MARKER = 0x58535431;  // "XST1"
RTC_NOINIT_ATTR uint32_t radioMarker;

// Whether epd_lcd_init() has run (and epd_lcd_deinit() not since), so the
// XSTL park and reattach below know which pin is XSTL.
bool lcdBusStarted = false;

void startLcdBus() {
  const EpdDisplay_t* display = epd_get_display();
  lcd_bus_config_t bus = {};
  // 8-bit panel: the unused upper lanes repeat D7, as in the vendor firmware.
  for (int i = 0; i < 16; ++i) bus.data[i] = PIN_DATA[i < 8 ? i : 7];
  bus.clock = PIN_XCL;
  bus.ckv = PIN_CKV;
  bus.start_pulse = PIN_XSTL;
  bus.leh = PIN_XLE;
  bus.stv = PIN_SPV;
  // Timing from the vendor firmware; dummy clocks per E0470A14-AF section 6.3.1.
  const LcdEpdConfig_t config = {
      .pixel_clock = static_cast<size_t>(display->bus_speed) * 1000 * 1000,
      .ckv_high_time = 60,
      .line_front_porch = 4,
      .le_high_time = 9,
      .bus_width = display->bus_width,
      .bus = bus,
      .dummy_clocks_after_data = 10,
      .white_border_pixels = 0,
  };
  epd_lcd_init(&config, display->width, display->height);
  lcdBusStarted = true;
}

void boardInit(uint32_t rowWidth) {
  (void)rowWidth;
  // The radio was on before a restart (radioMarker): its traces are still on
  // the glass, and EPDiy's driver clears them as after radioTracesCleared().
  parkedLow.store(FREEINK_METALIOPLUS_XSTL_LOW_WITH_RADIO && radioMarker == RADIO_MARKER, std::memory_order_relaxed);
  // Holds latched for deep sleep survive a CPU reset and would pin the bus low.
  for (gpio_num_t pin : BUS_PINS) gpio_hold_dis(pin);

  // Normally already done by BoardConfig::holdPowerRails() early in setup().
  expanderOk = ensureBooted(2000);
  if (!expanderOk) ESP_LOGE(TAG, "TCA9555 not found at 0x%02X; panel power unavailable", EXPANDER_ADDR);

  driveLow(PIN_XOE);
  driveLow(PIN_MODE);
  driveLow(PIN_BORDER);
  startLcdBus();
}

void boardSetCtrl(epd_ctrl_state_t* state, const epd_ctrl_state_t* const mask) {
  if (mask->ep_output_enable) gpio_set_level(PIN_XOE, state->ep_output_enable ? 1 : 0);
  if (mask->ep_mode) gpio_set_level(PIN_MODE, state->ep_mode ? 1 : 0);
  // SPV (gate start) follows the request, so it is low while the panel is
  // off, as in the vendor firmware (v2.0.86); EPDiy only raises it.
  if (mask->ep_stv) gpio_set_level(PIN_SPV, state->ep_stv ? 1 : 0);
  if (mask->ep_output_enable || mask->ep_mode || mask->ep_stv) writeTpsLines();
}

void boardPowerOff(epd_ctrl_state_t* state) {
  const epd_ctrl_state_t mask = {.ep_output_enable = true, .ep_mode = true, .ep_stv = true};
  state->ep_stv = false;
  state->ep_output_enable = false;
  state->ep_mode = false;
  boardSetCtrl(state, &mask);
  esp_rom_delay_us(12);  // E0470A14-AF 6.1: XOE low at least 12 us before the rails drop
  tpsVcomCtrl = false;
  tpsPwrup = false;
  boardSetCtrl(state, &mask);
  delay(1);
  tpsWakeup = false;
  boardSetCtrl(state, &mask);
  // XSTL (source start) taken off LCD DE while the panel is off: low while the
  // radio is on, which stops the picture darkening, otherwise high, the level
  // DE idles at, so page-turn wipes stay clean (MetalioPlusPanelIdle.h). Only
  // once the TPS65185 is asleep; powerOnOnce() gives it back before the rails
  // come up.
  if (lcdBusStarted) {
    const bool low = radioOn.load(std::memory_order_relaxed);
    epd_lcd_park_start_pulse(low ? 0 : 1);
    parkedLow.store(low, std::memory_order_relaxed);
  }
  tpsOk = false;
}

bool powerOnOnce(epd_ctrl_state_t* state) {
  const epd_ctrl_state_t mask = {.ep_output_enable = true, .ep_mode = true, .ep_stv = true};
  gpio_set_level(PIN_BORDER, 0);
  state->ep_output_enable = false;
  state->ep_stv = true;
  state->ep_mode = false;
  // XSTL back on LCD DE (boardPowerOff parked it), before any rail comes up.
  if (lcdBusStarted) epd_lcd_attach_start_pulse();

  // WAKEUP high with PWRUP low puts the TPS65185 in standby, where I2C works.
  tpsWakeup = true;
  tpsPwrup = false;
  tpsVcomCtrl = false;
  boardSetCtrl(state, &mask);
  delay(TPS_WAKEUP_DELAY_MS);

  // Woken while it is still running the power-down of the frame before (a
  // frame that starts within a few milliseconds of the last), the chip takes
  // longer to answer. Keep asking for as long as the old fixed wait took,
  // rather than going through a whole power cycle.
  uint8_t revision = 0;
  bool answered = tpsRead(TPS_REVID, revision);
  for (uint32_t waited = TPS_WAKEUP_DELAY_MS; !answered && waited < TPS_WAKEUP_LIMIT_MS; waited += 2) {
    delay(2);
    answered = tpsRead(TPS_REVID, revision);
  }
  if (!answered) {
    ESP_LOGE(TAG, "TPS65185 does not answer at 0x%02X", TPS65185_ADDR);
    return false;
  }
  if (!tpsWrite(TPS_UPSEQ0, TPS_UPSEQ0_VALUE) || !tpsWrite(TPS_UPSEQ1, TPS_UPSEQ1_VALUE)) {
    ESP_LOGE(TAG, "TPS65185 power-up sequence write failed");
    return false;
  }

  // The rising edge of PWRUP starts the boost converters.
  tpsPwrup = true;
  tpsVcomCtrl = true;
  boardSetCtrl(state, &mask);
  if (!waitPowerGoodPin(200)) {
    ESP_LOGE(TAG, "TPS65185 PWR_GOOD did not rise (REVID 0x%02X)", revision);
    return false;
  }

  const unsigned vcomCode = static_cast<unsigned>(vcomMv) / 10;  // 10 mV steps
  if (!tpsWrite(TPS_ENABLE, TPS_ENABLE_ALL_RAILS) || !tpsWrite(TPS_VCOM2, (vcomCode >> 8) & 0x01) ||
      !tpsWrite(TPS_VCOM1, vcomCode & 0xFF)) {
    ESP_LOGE(TAG, "TPS65185 enable/VCOM write failed");
    return false;
  }

  state->ep_sth = true;
  const epd_ctrl_state_t sthMask = {.ep_sth = true};
  boardSetCtrl(state, &sthMask);
  if (!waitRailsGood(200)) {
    ESP_LOGE(TAG, "TPS65185 rails not good");
    return false;
  }

  state->ep_output_enable = true;
  const epd_ctrl_state_t oeMask = {.ep_output_enable = true};
  boardSetCtrl(state, &oeMask);
  return true;
}

void boardPowerOn(epd_ctrl_state_t* state) {
  tpsOk = false;
  if (!expanderOk) expanderOk = ensureBooted();  // it may have answered since boot
  if (!expanderOk) return;
  // One attempt plus three full power-cycle retries, as in the vendor firmware.
  for (int attempt = 0; attempt <= 3; ++attempt) {
    if (powerOnOnce(state)) {
      tpsOk = true;
      return;
    }
    boardPowerOff(state);
    delay(100);
  }
  ESP_LOGE(TAG, "panel power-on failed after retries");
}

void boardDeinit() {
  gpio_set_level(PIN_XOE, 0);
  gpio_set_level(PIN_MODE, 0);
  epd_lcd_deinit();
  lcdBusStarted = false;
  tpsVcomCtrl = false;
  tpsPwrup = false;
  tpsWakeup = false;
  writeTpsLines();
  tpsOk = false;
}

void boardMeasureVcom(epd_ctrl_state_t* state) { (void)state; }

float boardTemperature() { return 25.0f; }  // the vendor firmware also assumes 25 C

void boardSetVcom(int value) { vcomMv = value; }

const EpdBoardDefinition BOARD = {
    .init = boardInit,
    .deinit = boardDeinit,
    .set_ctrl = boardSetCtrl,
    .poweron = boardPowerOn,
    .measure_vcom = boardMeasureVcom,
    .poweroff = boardPowerOff,
    .set_vcom = boardSetVcom,
    .get_temperature = boardTemperature,
    .gpio_set_direction = nullptr,
    .gpio_read = nullptr,
    .gpio_write = nullptr,
};

}  // namespace

const EpdBoardDefinition& epdBoard() { return BOARD; }

namespace {
constexpr uint8_t TPS_INT1 = 0x07;
constexpr uint8_t TPS_INT1_ACQC = 0x02;
constexpr uint8_t TPS_VCOM2_ACQ = 0x80;
constexpr uint8_t TPS_VCOM2_HIZ = 0x20;
constexpr uint8_t TPS_VCOM2_AVG8 = 0x18;  // average eight acquisitions
}  // namespace

bool vcomKickbackStart() {
  uint8_t int1 = 0;
  if (!tpsOk || !tpsWrite(TPS_VCOM2, TPS_VCOM2_HIZ | TPS_VCOM2_AVG8)) return false;
  tpsRead(TPS_INT1, int1);  // reading clears a stale ACQC
  return tpsWrite(TPS_VCOM2, TPS_VCOM2_ACQ | TPS_VCOM2_HIZ | TPS_VCOM2_AVG8);
}

int vcomKickbackRead() {
  uint8_t int1 = 0, v1 = 0, v2 = 0;
  if (!tpsRead(TPS_INT1, int1) || !(int1 & TPS_INT1_ACQC)) return 0;
  if (!tpsRead(TPS_VCOM1, v1) || !tpsRead(TPS_VCOM2, v2)) return 0;
  return static_cast<int>(((v2 & 0x01u) << 8) | v1) * 10;
}

void vcomKickbackStop() {
  const unsigned code = static_cast<unsigned>(vcomMv) / 10;
  tpsWrite(TPS_VCOM2, (code >> 8) & 0x01);
  tpsWrite(TPS_VCOM1, code & 0xFF);
}

bool panelPowerGood() { return tpsOk; }

bool setPanelVcomMv(int mv) {
  if (mv < MIN_VCOM_MV || mv > MAX_VCOM_MV || mv % 10 != 0) return false;
  vcomMv = mv;
  return true;
}

int panelVcomMv() { return vcomMv; }

int panelOwnVcomMv() { return DEFAULT_VCOM_MV; }

void setRadioActive(bool active) {
  if (!FREEINK_METALIOPLUS_XSTL_LOW_WITH_RADIO) return;
  radioOn.store(active, std::memory_order_relaxed);
  if (active) radioMarker = RADIO_MARKER;
}

void radioTracesCleared() { radioMarker = 0; }

bool radioActive() { return radioOn.load(std::memory_order_relaxed); }

bool xstlHeldLowAtPowerUp() { return parkedLow.load(std::memory_order_relaxed); }

}  // namespace metalioplus
}  // namespace freeink

#endif  // FREEINK_DRIVER_EPDIY
