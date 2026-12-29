#include "EpdiyDriver.h"

#include <BoardConfig.h>

#if FREEINK_DRIVER_EPDIY
#include <MetalioPlusEpdBoard.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

// Use the firmware serial logger when available; IDF logs may use another console.
#if __has_include(<Logging.h>)
#include <Logging.h>
#else
#define LOG_INF ESP_LOGI
#define LOG_ERR ESP_LOGE
#endif

#include <cstring>

extern "C" {
#include <epd_display.h>
#include <epd_highlevel.h>
#include <epdiy.h>
#include <waveforms/my_waveform.h>
// Start-to-start time of the last draw's phases, in microseconds (EPDiy's LCD
// renderer; it has no header for this).
void epd_lcd_get_timing(int* average, int* minimum, int* maximum);
// What turning one row into panel data cost the slower line producer in the
// last draw, in tenths of a microsecond.
void epd_lcd_get_feed_cost(int* tenth_us_per_row);
// Phases the last draw ran and how long they took together, in microseconds.
void epd_lcd_get_cycle(int* phases, int* cycle_us);
// EPDiy's built-in waveform that drives no pixel (epd_internals.h).
extern const EpdWaveform epdiy_NULL;
}
#endif

// A second log line per frame with where the frame's time went, for test
// builds: -DFREEINK_EPDIY_FRAME_PARTS_LOG=1.
#ifndef FREEINK_EPDIY_FRAME_PARTS_LOG
#define FREEINK_EPDIY_FRAME_PARTS_LOG 0
#endif

namespace freeink {

#if FREEINK_DRIVER_EPDIY
namespace {

constexpr const char* TAG = "epdiy_drv";

EpdiyHighlevelState g_hl;
bool g_started = false;
bool g_resyncPending = false;
// The glass still holds whatever was on it before begin() (the sleep cover, or
// the last frame before a restart), and a differential frame never drives the
// pixels that stay white. So the first frame after begin() drives every pixel
// whatever the wake reason; skipInitialResync() does not cancel it.
bool g_firstFrameAllPixels = false;
// settleAfterRadio() asked for a full GC16 pass: it wins over the first
// frame's own choice, which from a calibrated table leaves white alone.
bool g_radioClearPending = false;
// True from begin() until a frame succeeds: the glass holds a frame this boot
// did not draw.
bool g_glassFromBeforeBoot = false;
// False after a failed draw: the glass then differs from the front buffer, so
// an unchanged next frame must still be drawn.
bool g_glassMatchesFront = false;
// True while the glass holds a Du frame's snapped black/white approximation
// of grey targets (the short DU table has no intermediate levels). The next
// 16-level request must then converge instead of skipping as "already shown";
// any successful whole-panel pass clears it, and with it the strict
// g_glassMatchesFront mismatch below.
bool g_grayApprox = false;
// A grayscale base staged by displayGrayscaleBase() and not drawn yet, and the
// refresh mode it asked for.
bool g_basePending = false;
RefreshMode g_baseMode = RefreshMode::Fast;

// The TPS65185 rails stay up this long after a frame, so frames in quick
// succession (typing, list scrolling) skip the ~85 ms power-up. EPDiy advises
// against holding VCOM on the glass, so the hold is kept short.
// FREEINK_EPDIY_POWER_HOLD_MS=0 drops them right after every frame instead.
#ifndef FREEINK_EPDIY_POWER_HOLD_MS
#define FREEINK_EPDIY_POWER_HOLD_MS 1000
#endif
constexpr uint64_t kPowerHoldUs = FREEINK_EPDIY_POWER_HOLD_MS * 1000ULL;

// The calibration table tops up white that stays white and black that stays
// black at every frame. A screen redrawn about twice a second for minutes (a
// download's progress) then gets seconds of drive in one direction with
// nothing the other way, which leaves charge in the panel. With this set, a
// fast calibrated frame tops up only when the last top-up ended at least this
// long ago; in between it uses the table without the top-up. 0 tops up at
// every frame.
#ifndef FREEINK_EPDIY_TUNED_TOPUP_GAP_MS
#define FREEINK_EPDIY_TUNED_TOPUP_GAP_MS 0
#endif
constexpr int64_t kTopUpGapUs = FREEINK_EPDIY_TUNED_TOPUP_GAP_MS * 1000LL;
// When the last frame that topped up unchanged pixels ended, or 0.
int64_t g_lastTopUpUs = 0;
bool g_powered = false;
// When the rails came up ahead of a frame (prePowerTask), or 0.
int64_t g_prePoweredUs = 0;
esp_timer_handle_t g_powerOffTimer = nullptr;
SemaphoreHandle_t g_powerLock = nullptr;

void powerOffLocked() {
  if (g_powerOffTimer) esp_timer_stop(g_powerOffTimer);
  if (g_powered) epd_poweroff();
  g_powered = false;
  g_prePoweredUs = 0;
}

void powerOffTimerFired(void*) {
  // A frame in progress holds the lock and re-arms the timer when it ends.
  if (xSemaphoreTake(g_powerLock, 0) != pdTRUE) return;
  powerOffLocked();
  xSemaphoreGive(g_powerLock);
}

// displayGrayscaleBase() only stages a frame: the host then draws the gray
// planes and displayGray() drives the panel. The rails come up during that
// drawing, on a task of their own, so the frame does not wait about 40 ms for
// them. If no frame follows they drop after kPrePowerLimitUs.
constexpr uint64_t kPrePowerLimitUs = 500 * 1000ULL;
TaskHandle_t g_prePowerTask = nullptr;
// Set by deepSleep(): nothing powers the panel after it.
bool g_asleep = false;

// While Wi-Fi runs the board holds XSTL low with the panel off, and frames
// drawn after such a power-up leave traces (MetalioPlusPanelIdle.h). The first
// frame once the radio is off (also after a restart from a Wi-Fi screen)
// therefore follows a power cycle with nothing drawn, which parks XSTL high,
// and is a full GC16 pass over every pixel to clear the traces.
void settleAfterRadio() {
  if (!metalioplus::xstlHeldLowAtPowerUp() || metalioplus::radioActive()) return;
  xSemaphoreTake(g_powerLock, portMAX_DELAY);
  if (metalioplus::xstlHeldLowAtPowerUp() && !metalioplus::radioActive() && !g_asleep) {
    if (g_powered) {
      powerOffLocked();
    } else {
      epd_poweron();
      epd_poweroff();
    }
    g_resyncPending = true;
    g_radioClearPending = true;
    metalioplus::radioTracesCleared();
    LOG_INF(TAG, "panel power cycled after Wi-Fi; next frame drives every pixel");
  }
  xSemaphoreGive(g_powerLock);
}
// For the frame parts line: when the early power-up was asked for, how long
// the task took to start on it, and how long the power-up itself took.
int64_t g_prePowerAskedUs = 0;
int64_t g_prePowerWaitUs = 0;
int64_t g_prePowerTookUs = 0;
// Preparing the frame before drawFront(): the 1-bpp frame expanded into the
// front buffer, and the gray planes painted over it.
int64_t g_expandUs = 0;
int64_t g_overlayUs = 0;

// The host said a frame is about to be asked for (expectFrame).
volatile bool g_frameExpected = false;

void prePowerTask(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    xSemaphoreTake(g_powerLock, portMAX_DELAY);
    const bool wanted = g_basePending || g_frameExpected;
    g_frameExpected = false;
    if (!g_powered && !g_asleep && wanted) {
      const int64_t beganUs = esp_timer_get_time();
      g_prePowerWaitUs = beganUs - g_prePowerAskedUs;
      epd_poweron();
      g_prePowerTookUs = esp_timer_get_time() - beganUs;
      g_powered = true;
      if (metalioplus::panelPowerGood()) {
        g_prePoweredUs = esp_timer_get_time();
        esp_timer_stop(g_powerOffTimer);
        esp_timer_start_once(g_powerOffTimer, kPrePowerLimitUs);
      } else {
        // The frame powers up itself and reports a failure.
        powerOffLocked();
      }
    }
    xSemaphoreGive(g_powerLock);
  }
}

// One 1-bpp byte (MSB = leftmost pixel, set = white) as four 4-bpp bytes.
// EPDiy stores the even pixel in the low nibble.
uint32_t g_expand[256];

void buildExpandTable() {
  for (int b = 0; b < 256; ++b) {
    uint32_t out = 0;
    for (int pair = 0; pair < 4; ++pair) {
      const uint8_t even = (b & (0x80 >> (2 * pair))) ? 0x0F : 0x00;
      const uint8_t odd = (b & (0x40 >> (2 * pair))) ? 0xF0 : 0x00;
      out |= static_cast<uint32_t>(even | odd) << (8 * pair);
    }
    g_expand[b] = out;
  }
}

// Returns how many 8-pixel groups differ from the frame EPDiy last drew. The
// front buffer still holds that frame until it is overwritten here.
uint32_t expandFrame(const uint8_t* fb, bool inverted = false) {
  const PanelGeometry geom = epdiyDriver().geometry();
  auto* front = reinterpret_cast<uint32_t*>(epd_hl_get_framebuffer(&g_hl));
  const uint32_t total = geom.bufferSize;
  uint32_t changed = 0;
  for (uint32_t i = 0; i < total; ++i) {
    const uint32_t next = g_expand[fb[i] ^ (inverted ? 0xFF : 0)];
    changed += front[i] != next;
    front[i] = next;
  }
  return changed;
}

// Overlay grey levels on EPDiy's 0 (black) .. 15 (white) scale, and the two
// 1-bpp selector planes the facade sends (PSRAM, allocated on first use).
// A flatbed scan of a 16-level ramp drawn with MY_WAVEFORM's GC16 put level 3
// at about 22% of the way from black to the paper, 5 at 40%, 7 at 62% and 10 at
// 86%. With 0x5/0xA the light grey nearly matched the paper and text looked
// aliased. 3 and 5 are slightly bold; 4 and 7 would split the range evenly, but
// the difference needs a magnifier.
constexpr uint8_t kGrayDark = 0x3;
constexpr uint8_t kGrayLight = 0x5;
// Pictures (setOverlayFullTone): their two grays are dithered for a third and
// two thirds of the way from black to the paper, which the scan puts at levels
// 4 and 8. Text's 3 and 5 leave a picture dark, with nothing between 40% and
// the paper.
constexpr uint8_t kPictureDark = 0x4;
constexpr uint8_t kPictureLight = 0x8;
bool g_pictureTones = false;
uint8_t* g_lsb = nullptr;
uint8_t* g_msb = nullptr;

uint8_t* planeBuffer(GrayPlane plane) {
  uint8_t*& buf = plane == GrayPlane::Lsb ? g_lsb : g_msb;
  if (!buf) {
    buf = static_cast<uint8_t*>(heap_caps_calloc(epdiyDriver().geometry().bufferSize, 1, MALLOC_CAP_SPIRAM));
    if (!buf) LOG_ERR(TAG, "grey plane allocation failed");
  }
  return buf;
}

// Paint the planes' grey pixels over the B/W base the last display() left in
// the front buffer. The facade's framebuffer holds the last plane by now, not
// the page (see LgfxEpdDriver's overlayCanvasGray), so it is not used.
// Returns false when the planes select no pixel.
bool overlayGray() {
  if (!g_lsb || !g_msb) return false;
  bool any = false;
  uint8_t* front = epd_hl_get_framebuffer(&g_hl);
  const uint32_t total = epdiyDriver().geometry().bufferSize;
  const uint8_t dark = g_pictureTones ? kPictureDark : kGrayDark;
  const uint8_t light = g_pictureTones ? kPictureLight : kGrayLight;
  for (uint32_t i = 0; i < total; ++i) {
    const uint8_t l = g_lsb[i];
    const uint8_t m = g_msb[i];
    if ((l | m) == 0) continue;
    any = true;
    uint8_t* px = front + i * 4;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      const uint8_t mask = 0x80 >> bit;
      if (((l | m) & mask) == 0) continue;
      const uint8_t level = (m & mask) && !(l & mask) ? light : dark;
      uint8_t& pair = px[bit / 2];
      pair = (bit & 1) ? static_cast<uint8_t>((pair & 0x0F) | (level << 4)) : static_cast<uint8_t>((pair & 0xF0) | level);
    }
  }
  return any;
}

// The 4-bpp bytes of eight pixels as expandFrame() and overlayGray() leave
// them: the 1-bpp byte expanded, with the planes' gray pixels over it.
inline uint32_t composeGroup(uint8_t bw, uint8_t l, uint8_t m, uint8_t dark, uint8_t light) {
  uint32_t out = g_expand[bw];
  const uint8_t any = l | m;
  if (any == 0) return out;
  for (uint8_t bit = 0; bit < 8; ++bit) {
    const uint8_t mask = 0x80 >> bit;
    if ((any & mask) == 0) continue;
    const uint32_t level = (m & mask) && !(l & mask) ? light : dark;
    const uint8_t shift = static_cast<uint8_t>(8 * (bit / 2) + ((bit & 1) ? 4 : 0));
    out = (out & ~(0xFu << shift)) | (level << shift);
  }
  return out;
}

// A frame prepared ahead (prepareNextFrame). EPDiy holds its 4-bpp frame, its
// difference image and its packed page; the planes are in g_lsb and g_msb, and
// this is the 1-bpp frame it was made from, to find at the turn what the host
// changed since (the status bar). Any other frame, staged or drawn, drops it.
bool g_aheadReady = false;
uint8_t* g_aheadBw = nullptr;
uint8_t* g_aheadFront = nullptr;
// displayPreparedFrame() made the prepared frame the front buffer; the next
// drawFront() draws it without building the difference image.
bool g_aheadAdopted = false;
// For the frame parts line: comparing and redoing at the turn, and how many
// 8-pixel groups were redone.
int64_t g_aheadPatchUs = 0;
uint32_t g_aheadPatched = 0;

void dropAhead() {
  if (g_aheadReady) epd_hl_prepared_discard();
  g_aheadReady = false;
}

// What the prepared frame is for: a Fast frame of text, changed pixels only,
// on a glass that shows what EPDiy recorded.
bool aheadAllowed() {
  return g_started && !g_asleep && !g_firstFrameAllPixels && !g_resyncPending && !g_basePending &&
         g_glassMatchesFront && !g_pictureTones && my_waveform_fast() != nullptr;
}

// A 16-level image's ink (0 white .. 15 darkest, even steps) to the waveform
// level that shows it, interpolated from the ramp scan above (levels 3/5/7/10
// at 22/40/62/86% of the way from black to the paper).
constexpr uint8_t kInkLevel[16] = {15, 13, 10, 9, 8, 8, 7, 6, 6, 5, 4, 4, 3, 2, 1, 0};

// 16-level images are drawn with the calibration table (setGray16Levels),
// built from these numbers.
bool g_tuned = false;
uint8_t g_tunedPaths[16][3] = {};
// The glass holds ink from an every-pixel pass of the built-in table. It is
// driven deeper than the calibration table's clearing reaches, so the next
// calibrated frame starts from a clear.
bool g_deepInk = false;
// The glass holds a frame of a built-in table (every pixel or changed pixels);
// its ink is deeper than the calibration table's clearing reaches.
bool g_builtinInk = false;
// The host draws white on black (setBackgroundHint).
bool g_darkBackground = false;
// The last frame drawn was a Fast one from a built-in table: a page turned in
// a reader, say (see kChangeBeforeClean).
bool g_lastWasFastPage = false;

// The wipe asked for the next frame (setNextFrameWipe) as EPDiy mode bits, or
// 0. One display call takes it, whether or not that call sweeps.
uint32_t g_wipeMode = 0;
// Swept frames that failed and were redrawn plain. The band lookup costs more
// per row than the plain one, so a line feed that cannot keep up shows here.
uint8_t g_wipeFaults = 0;
constexpr uint8_t kWipeFaultLimit = 3;

uint32_t takeWipe() {
  const uint32_t mode = g_wipeMode;
  g_wipeMode = 0;
  return mode;
}

// A Fast black-and-white frame that changes at most this share of the panel's
// 8-pixel groups is driven with the short black/white table on the changed
// pixels alone (FreeInk 1415afb): a move in a list or a key press then takes
// about half the time of a pass over the whole panel. Larger changes keep the
// whole-panel passes, where this drive left ghosts. 0 switches it off, which
// is the default: a build asks for it with FREEINK_EPDIY_SMALL_CHANGE_DIVISOR=4.
// 16-level images (displayGray16Image) never take it here: the short table
// knows black and white only, and those images hold flat grays.
#ifndef FREEINK_EPDIY_SMALL_CHANGE_DIVISOR
#define FREEINK_EPDIY_SMALL_CHANGE_DIVISOR 0
#endif
constexpr uint32_t kSmallChangeDivisor = FREEINK_EPDIY_SMALL_CHANGE_DIVISOR;

// 1: a Half frame that also changes the picture, straight after a Fast frame
// (a reader's cleaning refresh every few pages, which arrives with the next
// page), and a Full frame that changes it after any frame (a refresh asked for
// by name, such as a book page drawn again as another screen closes), are
// drawn in two passes: the change as a Fast frame, then the every-pixel pass
// over a picture that no longer changes. In one pass a pixel
// that changes takes the table's direct transition and a pixel that stays is
// driven through the other color and back, and the two do not end at the same
// black or white: the text of the page just left showed darker than the black
// around it after such a refresh, and not after one of an unchanged page
// (measured by eye on the Metalio E-Ink4-Plus, white text on black, 12/2026).
// Costs one Fast frame on those refreshes. 0, the default: one pass.
#ifndef FREEINK_EPDIY_CHANGE_BEFORE_CLEAN
#define FREEINK_EPDIY_CHANGE_BEFORE_CLEAN 0
#endif
constexpr bool kChangeBeforeClean = FREEINK_EPDIY_CHANGE_BEFORE_CLEAN != 0;

// 16-level images take the short drive too, their grays landing on the nearest
// of black and white until a pass over the whole panel redraws them (FreeInk
// 1415afb). Off by default: flat gray fills would not survive it.
#ifndef FREEINK_EPDIY_GRAY16_SMALL_CHANGE_DU
#define FREEINK_EPDIY_GRAY16_SMALL_CHANGE_DU 0
#endif
constexpr bool kGray16SmallChangeDu = FREEINK_EPDIY_GRAY16_SMALL_CHANGE_DU != 0;

// The first frame after begin() drives every pixel to white with the full
// table and then draws from white (FreeInk ae4a997, 54e6408), which is two
// passes. Off by default: the first frame is then one pass over every pixel.
#ifndef FREEINK_EPDIY_CLEAN_FIRST_FRAME
#define FREEINK_EPDIY_CLEAN_FIRST_FRAME 0
#endif
constexpr bool kCleanFirstFrame = FREEINK_EPDIY_CLEAN_FIRST_FRAME != 0;

// Passes handed to a worker task, so the host's loop runs while the panel
// scans (FreeInk 577c47a). Off by default: every display call returns when its
// frame is on the glass, which is what the wipe and the frame prepared ahead
// were measured with.
#ifndef FREEINK_EPDIY_DEFERRED_PASSES
#define FREEINK_EPDIY_DEFERRED_PASSES 0
#endif

// The panel's VCOM measured by the TPS65185 at every begin() and applied
// (FreeInk 63b438f). Off by default: the consumer's value stands.
#ifndef FREEINK_EPDIY_MEASURE_VCOM
#define FREEINK_EPDIY_MEASURE_VCOM 0
#endif

// Map a 16-level image into EPDiy's front buffer (see displayGray16Image),
// counting changed 2-pixel bytes and whether any changed pixel holds a
// non-endpoint level, which a Du pass would snap to black or white.
uint32_t mapGray16Image(const uint8_t* levels, bool& approx, bool inverted = false) {
  uint8_t* front = epd_hl_get_framebuffer(&g_hl);
  const uint32_t total = epdiyDriver().geometry().bufferSize * 4;
  uint32_t changed = 0;
  approx = false;
  if (g_tuned) {
    // Level 15 - ink with the nibbles swapped is ~byte with the nibbles
    // swapped, four bytes at a time (upstream's bulk path).
    uint32_t* frontWords = reinterpret_cast<uint32_t*>(front);
    for (uint32_t i = 0; i < total / 4; ++i) {
      uint32_t word;
      memcpy(&word, levels + i * 4, 4);
      if (!inverted) word = ~word;
      const uint32_t next = ((word >> 4) & 0x0F0F0F0Fu) | ((word << 4) & 0xF0F0F0F0u);
      const uint32_t diff = frontWords[i] ^ next;
      if (diff) {
        for (uint32_t b = 0; b < 4; ++b) {
          if (!((diff >> (b * 8)) & 0xFF)) continue;
          ++changed;  // a changed byte is one pixel pair the DU pass would drive
          const uint8_t n = static_cast<uint8_t>(next >> (b * 8));
          approx = approx || ((n & 0x0F) > 0 && (n & 0x0F) < 15) || ((n >> 4) > 0 && (n >> 4) < 15);
        }
      }
      frontWords[i] = next;
    }
    return changed;
  }
  for (uint32_t i = 0; i < total; ++i) {
    const uint8_t ink = levels[i] ^ (inverted ? 0xFF : 0);
    const uint8_t left = ink >> 4, right = ink & 0x0F;
    const uint8_t next = static_cast<uint8_t>(kInkLevel[left] | (kInkLevel[right] << 4));
    if (front[i] != next) {
      changed++;
      approx = approx || (left > 0 && left < 15) || (right > 0 && right < 15);
    }
    front[i] = next;
  }
  return changed;
}

// How a frame reaches the glass.
enum class Draw : uint8_t {
  Gc16Reinforced,  // trimmed transitions with gentle black/white same-color reinforcement
  Gc16All,      // every pixel, unchanged ones included: each is driven through black and back
  Gc16Clean,    // every pixel to white with the full table, then every pixel from white
  Tuned,        // calibration table: changed pixels cleared to white, then driven to their level
  TunedClean,   // one black/white clear cycle, then every pixel from white with the calibration table
  TunedCleanFromFront,  // one black/white clear cycle, then every pixel from white, except that a pixel
                        // turning white is cleared from its recorded level
  Du,           // changed pixels driven straight to black or white with the short table, unchanged black
                // and white topped up; a gray target lands as its nearest tone
};

// True when a Half or Full request is to be drawn as its change first and the
// every-pixel pass after (kChangeBeforeClean). Ask before planDraw(), which
// clears the pending resync: a frame that has to resync is drawn in one pass,
// since the glass is not known to show the last frame.
bool changeBeforeClean(const RefreshMode mode, const uint32_t changed) {
  return kChangeBeforeClean && mode != RefreshMode::Fast && changed > 0 &&
         (g_lastWasFastPage || mode == RefreshMode::Full) && g_glassMatchesFront && !g_firstFrameAllPixels &&
         !g_resyncPending;
}

// Which pass a B/W request wants. `changed` counts 8-pixel groups of `total`;
// false when the glass already shows the frame and nothing needs driving.
// Full and Half drive every pixel (driving only the changed ones left traces
// of earlier frames); a small Fast change takes the short drive where the
// build asks for it (kSmallChangeDivisor).
bool planDraw(const RefreshMode mode, const uint32_t changed, const uint32_t total, Draw& how) {
  how = mode == RefreshMode::Fast ? Draw::Gc16Reinforced : Draw::Gc16All;
  g_radioClearPending = false;  // an every-pixel pass below, as for any resync
  if (g_firstFrameAllPixels || g_resyncPending) {
    how = g_firstFrameAllPixels && kCleanFirstFrame ? Draw::Gc16Clean : Draw::Gc16All;
    g_resyncPending = false;
    g_firstFrameAllPixels = false;
    return true;
  }
  if (mode != RefreshMode::Fast) return true;
  if (changed == 0 && g_glassMatchesFront) {
    takeWipe();
    return false;  // nothing to drive; skip the TPS65185 power-up
  }
  if (kSmallChangeDivisor != 0 && g_wipeMode == 0 && changed <= total / kSmallChangeDivisor) {
    // A move in a list or a key press changes a sliver of the screen: the
    // short table drives those pixels in a few phases instead of a pass over
    // the whole panel. A frame that asked for the page-turn sweep keeps it.
    how = Draw::Du;
  }
  return true;
}

// Which pass a 16-level image wants. `changed` counts 2-pixel bytes of
// `total`; false when the glass already shows the image. An approximated Du
// frame does not count: a zero-change request over one falls through to the
// initial whole-panel pass, which redraws the snapped grey edges exactly.
bool planGray16(const bool fast, const uint32_t changed, const uint32_t total, Draw& how) {
  // With the calibration table a clean (not fast) image is drawn from a
  // cleared screen, so its levels are the table's own.
  how = g_tuned ? (fast ? Draw::Tuned : Draw::TunedClean) : (fast ? Draw::Gc16Reinforced : Draw::Gc16All);
  if (g_radioClearPending) {
    how = Draw::Gc16All;
    g_radioClearPending = false;
    g_resyncPending = false;
    g_firstFrameAllPixels = false;
  } else if (g_firstFrameAllPixels) {
    how = g_tuned ? Draw::TunedClean : kCleanFirstFrame ? Draw::Gc16Clean : Draw::Gc16All;
    g_resyncPending = false;
    g_firstFrameAllPixels = false;
  } else if (g_resyncPending) {
    how = Draw::Gc16All;
    g_resyncPending = false;
  } else if (g_tuned && g_builtinInk) {
    // The glass holds a frame of a built-in table (boot splash, book page,
    // sleep image), exactly as recorded. Its ink is deeper than the
    // calibration table's clearing reaches, so this frame, fast or clean, runs
    // one clear cycle and then clears the old ink from its recorded level (a
    // plain redraw from white left a book page's text behind; the calibrated
    // change without the cycle left it darker still).
    how = g_glassMatchesFront ? Draw::TunedCleanFromFront : Draw::TunedClean;
  } else if (g_tuned && !fast && g_grayApprox) {
    // DU left the previous UI on the glass. Give its ink the calibrated
    // white-going frames when the new screen clears those pixels.
    how = Draw::TunedCleanFromFront;
  } else if (fast && changed == 0 && g_glassMatchesFront && !g_grayApprox) {
    takeWipe();
    return false;  // already on the glass
  } else if (kGray16SmallChangeDu && kSmallChangeDivisor != 0 && fast && changed > 0 &&
             changed <= total / kSmallChangeDivisor) {
    // Same small-change rule as planDraw(): interactive edits take DU on the
    // changed pixels, and grey targets snap to their nearest tone until a
    // whole-panel pass redraws them.
    how = Draw::Du;
  }
  return true;
}

// Deferred refresh (see the member displayStart/displayFinish): wait out a
// pass in flight; queuePass (below) stages the next one for the worker task.
void waitPass();

bool drawFront(Draw how, const bool grayApprox = false) {
  const uint32_t wipeAsked = takeWipe();
  // The stock DU mode sweeps 20 phases; the short table drives the same black
  // and white endpoints in 8. Without it the frame is drawn as before.
  const EpdWaveform* shortDu = my_waveform_short_du();
  if (how == Draw::Du && !shortDu) how = Draw::Gc16Reinforced;
  const bool clean = how == Draw::Gc16Clean || how == Draw::TunedClean || how == Draw::TunedCleanFromFront;
  // The frame in the front buffer came with its difference image
  // (displayPreparedFrame); only the first run below may use that.
  bool adopted = g_aheadAdopted;
  g_aheadAdopted = false;
  [[maybe_unused]] const bool wasAdopted = adopted;
  dropAhead();
  g_frameExpected = false;
  // Taken before the lock, so a wait for rails that are still coming up early
  // (prePowerTask) counts as this frame's power-on time.
  const int64_t startUs = esp_timer_get_time();
  if (g_powerLock) xSemaphoreTake(g_powerLock, portMAX_DELAY);
  if (g_powerOffTimer) esp_timer_stop(g_powerOffTimer);
  g_asleep = false;
  // How long the rails had been up for this frame when it arrived, or 0.
  const int64_t earlyUs = g_powered && g_prePoweredUs ? esp_timer_get_time() - g_prePoweredUs : 0;
  g_prePoweredUs = 0;
  [[maybe_unused]] const int64_t prePowerWaitUs = g_prePowerWaitUs;
  [[maybe_unused]] const int64_t prePowerTookUs = g_prePowerTookUs;
  g_prePowerWaitUs = g_prePowerTookUs = 0;
  if (!g_powered) {
    epd_poweron();
    g_powered = true;
  }
  const int64_t poweredUs = esp_timer_get_time();
  if (!metalioplus::panelPowerGood()) {
    LOG_ERR(TAG, "panel power failed; frame not drawn");
    powerOffLocked();
    g_resyncPending = true;
    if (clean) g_firstFrameAllPixels = true;
    g_glassMatchesFront = false;
    if (g_powerLock) xSemaphoreGive(g_powerLock);
    return false;
  }
  const int temperature = static_cast<int>(epd_ambient_temperature());
  // The trimmed table reinforces same-color endpoints; cleanup keeps the full erase/redraw table.
  const EpdWaveform* fast = my_waveform_fast();
  const EpdWaveform* fastStart = my_waveform_fast_start();
  // White on black: the pair made for a black page, when both were built.
  if (g_darkBackground && my_waveform_fast_dark() && my_waveform_fast_start_dark()) {
    fast = my_waveform_fast_dark();
    fastStart = my_waveform_fast_start_dark();
  }
  const EpdWaveform* waveform = how == Draw::Gc16Reinforced && fast ? fast : &MY_WAVEFORM;
  // A page of text gets the trimmed table with every transition starting in
  // the frame's first phase: black and white change at once instead of waiting
  // for the gray edges, which take longest. A page with pictures keeps the
  // trimmed table, whose grays all arrive together.
  const bool startAligned = how == Draw::Gc16Reinforced && fast && fastStart && !g_pictureTones;
  if (startAligned) waveform = fastStart;
  if (how == Draw::Du) waveform = shortDu;
#ifdef MY_WAVEFORM_HAS_TUNED
  // The calibration table, and whether this frame leaves out its top-up of
  // unchanged white and black (kTopUpGapUs). The clean draws keep it: they
  // drive every pixel from a cleared screen.
  bool tunedTable = false;
  bool withoutTopUp = false;
  if ((how == Draw::Tuned || how == Draw::TunedClean || how == Draw::TunedCleanFromFront) && my_waveform_tuned()) {
    waveform = my_waveform_tuned();
    tunedTable = true;
    if (how == Draw::Tuned && kTopUpGapUs > 0 && g_lastTopUpUs != 0 && startUs - g_lastTopUpUs < kTopUpGapUs &&
        my_waveform_tuned_plain()) {
      waveform = my_waveform_tuned_plain();
      withoutTopUp = true;
    }
  }
#else
  const bool tunedTable = false;
  const bool withoutTopUp = false;
#endif
  epd_hl_waveform(&g_hl, waveform);
  // Only the trimmed table's Fast frame is swept.
  uint32_t wipe = how == Draw::Gc16Reinforced && fast && g_wipeFaults < kWipeFaultLimit ? wipeAsked : 0;
  const bool swept = wipe != 0;
  // Drive every pixel to white with the full GC16 table, keeping the frame.
  const auto whitePass = [&]() -> enum EpdDrawError {
    const uint32_t n = static_cast<uint32_t>(epd_width()) * epd_height() / 2;
    uint8_t* frame = static_cast<uint8_t*>(heap_caps_malloc(n, MALLOC_CAP_SPIRAM));
    if (!frame) return EPD_DRAW_FAILED_ALLOC;
    memcpy(frame, g_hl.front_fb, n);
    memset(g_hl.front_fb, 0xFF, n);
    epd_hl_waveform(&g_hl, &MY_WAVEFORM);
    const enum EpdDrawError err = epd_hl_update_screen_from_white(&g_hl, MODE_GC16, temperature);
    epd_hl_waveform(&g_hl, waveform);
    memcpy(g_hl.front_fb, frame, n);
    heap_caps_free(frame);
    return err;
  };
  const auto run = [&]() -> enum EpdDrawError {
    switch (how) {
      case Draw::Tuned:
        return epd_hl_update_screen_full(&g_hl, MODE_GC16, temperature);
      case Draw::TunedClean: {
        // The frame from before the boot (the sleep cover) showed through a
        // clear cycle alone (Metalio E-Ink4-Plus, 12/2026), so it gets the
        // full table's white pass first, as a boot through the splash does.
        if (kCleanFirstFrame && g_glassFromBeforeBoot) {
          const enum EpdDrawError whiteErr = whitePass();
          if (whiteErr != EPD_DRAW_SUCCESS) return whiteErr;
        }
        const enum EpdDrawError cleared = epd_clear_once_checked();
        return cleared == EPD_DRAW_SUCCESS ? epd_hl_update_screen_from_white(&g_hl, MODE_GC16, temperature) : cleared;
      }
      case Draw::TunedCleanFromFront: {
        const enum EpdDrawError cleared = epd_clear_once_checked();
        if (cleared != EPD_DRAW_SUCCESS) return cleared;
        // The clear cycle left the glass near white, so a pixel with ink to
        // show is drawn from white; one turning white keeps its recorded level
        // as the start, so old ink gets the table's clearing frames as well.
        const uint8_t* fr = g_hl.front_fb;
        uint8_t* bk = g_hl.back_fb;
        const uint32_t n = static_cast<uint32_t>(epd_width()) * epd_height() / 2;
        for (uint32_t i = 0; i < n; ++i) {
          const uint8_t keepLow = (fr[i] & 0x0F) == 0x0F ? (bk[i] & 0x0F) : 0x0F;
          const uint8_t keepHigh = (fr[i] & 0xF0) == 0xF0 ? (bk[i] & 0xF0) : 0xF0;
          bk[i] = keepHigh | keepLow;
        }
        return epd_hl_update_screen_full(&g_hl, MODE_GC16, temperature);
      }
      case Draw::Du:
        // Every pixel, so the short table's same-color top-ups reach the ones
        // that did not change: each scanned frame darkens undriven white a
        // little, most along the panel's edges, and the changed-pixels update
        // left that to build up (measured on the Metalio E-Ink4-Plus, 12/2026).
        return epd_hl_update_screen_full(&g_hl, MODE_DU, temperature);
      case Draw::Gc16Reinforced: {
        // Only the trimmed table has gentle diagonals; retain differential fallback on allocation failure.
        if (!fast) return epd_hl_update_screen(&g_hl, MODE_GC16, temperature);
        const auto mode = static_cast<EpdDrawMode>(MODE_GC16 | wipe);
        return adopted ? epd_hl_update_screen_adopted(&g_hl, mode, temperature)
                       : epd_hl_update_screen_full(&g_hl, mode, temperature);
      }
      case Draw::Gc16All:
        return epd_hl_update_screen_full(&g_hl, MODE_GC16, temperature);
      case Draw::Gc16Clean: {
        // Drive every pixel to white with the full GC16 table first, as the
        // boot splash does, then draw the frame from white.
        const enum EpdDrawError whiteErr = whitePass();
        if (whiteErr != EPD_DRAW_SUCCESS) return whiteErr;
        return epd_hl_update_screen_from_white(&g_hl, MODE_GC16, temperature);
      }
    }
    return EPD_DRAW_SUCCESS;
  };
  enum EpdDrawError err = run();
  bool sweepRefused = false;
  if (wipe && err != EPD_DRAW_SUCCESS) {
    if (err & EPD_DRAW_EMPTY_LINE_QUEUE) {
      // EPDiy records a frame as drawn only when it succeeds, so the plain run
      // drives every pixel from its recorded level, as the redraw below does.
      ++g_wipeFaults;
      adopted = false;
      int sweptRowCost = 0;
      epd_lcd_get_feed_cost(&sweptRowCost);
      LOG_ERR(TAG, "swept frame failed (0x%x, %u of %u, row=%d.%d); redrawing it plain", static_cast<unsigned>(err),
              static_cast<unsigned>(g_wipeFaults), static_cast<unsigned>(kWipeFaultLimit), sweptRowCost / 10,
              sweptRowCost % 10);
    } else {
      // Refused before anything was driven: EPDiy sweeps only a frame with at
      // most 16 different old/new level pairs, which a page after a picture or
      // a gray screen can exceed. A difference image that came with the frame
      // still stands.
      sweepRefused = true;
    }
    wipe = 0;
    err = run();
  }
  adopted = false;
  int64_t drawnUs = esp_timer_get_time();
  if (err & EPD_DRAW_EMPTY_LINE_QUEUE) {
    // A line-stream fault aborts the waveform partway, leaving pixels half
    // driven. EPDiy only records a frame as drawn when it succeeds, so running
    // it again drives the same pixels from their recorded level to the target.
    LOG_ERR(TAG, "line stream fault; redrawing frame");
    err = run();
    // Still failing: drive every pixel on the next frame.
    if (err != EPD_DRAW_SUCCESS) {
      g_resyncPending = true;
      if (clean) g_firstFrameAllPixels = true;
    }
    drawnUs = esp_timer_get_time();
  }
  // No memory for the white pass: nothing was drawn, so the next frame still
  // owes the clean pass.
  if (err == EPD_DRAW_FAILED_ALLOC && clean) g_firstFrameAllPixels = true;
  if (tunedTable && !withoutTopUp && err == EPD_DRAW_SUCCESS) g_lastTopUpUs = drawnUs;
  // The rails drop kPowerHoldUs after the last frame (see kPowerHoldUs).
  if (kPowerHoldUs == 0 || !g_powerOffTimer || esp_timer_start_once(g_powerOffTimer, kPowerHoldUs) != ESP_OK) {
    powerOffLocked();
  }
  static const char* const kDrawNames[] = {"GC16 reinforced", "GC16 all", "GC16 clean", "tuned", "tuned clean",
                                           "tuned clean from front", "DU"};
  const int64_t endUs = esp_timer_get_time();
  // early: how long the rails had been up when the frame arrived (prePowerTask);
  // power on is then 0, or what was left of the power-up.
  // wipe: 0 plain, 1 swept, 2 a swept frame that failed and was redrawn plain,
  // 3 a sweep EPDiy refused, drawn plain.
  // phase: average (shortest-longest) start-to-start time of the phases, in us.
  // row: what one row cost the slower line producer, in us (it has about 32).
  int phaseAvg = 0, phaseMin = 0, phaseMax = 0, rowCost = 0;
  epd_lcd_get_timing(&phaseAvg, &phaseMin, &phaseMax);
  epd_lcd_get_feed_cost(&rowCost);
  LOG_INF(TAG,
          "%s frame: %lld ms (power on %lld, early %lld, waveform %lld) waveform=%s skipped=%d+%d wipe=%d "
          "phase=%d(%d-%d) row=%d.%d result=0x%x",
          withoutTopUp ? "tuned no top-up" : kDrawNames[static_cast<uint8_t>(how)],
          static_cast<long long>((endUs - startUs) / 1000),
          static_cast<long long>((poweredUs - startUs) / 1000), static_cast<long long>(earlyUs / 1000),
          static_cast<long long>((drawnUs - poweredUs) / 1000),
          how == Draw::Du ? "short" : startAligned ? "start" : how == Draw::Gc16Reinforced && fast ? "trimmed" : "full",
          epd_last_leading_skip(),
          epd_last_trailing_skip(), swept ? (wipe ? 1 : sweepRefused ? 3 : 2) : 0, phaseAvg, phaseMin, phaseMax,
          rowCost / 10, rowCost % 10, static_cast<unsigned>(err));
#if FREEINK_EPDIY_FRAME_PARTS_LOG
  {
    // expand, overlay: preparing the front buffer before this function.
    // diff: the difference image. setup: the rest of the draw before its
    // first phase and after its last. scan: the phases. copy: front to back.
    // prepower: how long the early power-up waited to start, and took.
    // ahead: 1 for a frame prepared ahead (prepareNextFrame); patch is then
    // the time to compare it with the frame given at the turn and redo what
    // differed, in tenths of a millisecond, and groups the 8-pixel groups redone.
    int diffUs = 0, drawUs = 0, copyUs = 0, phases = 0, cycleUs = 0;
    epd_hl_last_timing(&diffUs, &drawUs, &copyUs);
    epd_lcd_get_cycle(&phases, &cycleUs);
    LOG_INF(TAG,
            "frame parts ms: expand=%lld overlay=%lld diff=%d setup=%d scan=%d phases=%d copy=%d prepower=%lld+%lld "
            "ahead=%d patch=%lld.%lld groups=%u",
            static_cast<long long>(g_expandUs / 1000), static_cast<long long>(g_overlayUs / 1000), diffUs / 1000,
            (drawUs - cycleUs) / 1000, cycleUs / 1000, phases, copyUs / 1000,
            static_cast<long long>(prePowerWaitUs / 1000), static_cast<long long>(prePowerTookUs / 1000),
            wasAdopted ? 1 : 0, static_cast<long long>(g_aheadPatchUs / 1000),
            static_cast<long long>(g_aheadPatchUs / 100 % 10), static_cast<unsigned>(g_aheadPatched));
  }
#endif
  g_expandUs = 0;
  g_overlayUs = 0;
  g_aheadPatchUs = 0;
  g_aheadPatched = 0;
  g_glassMatchesFront = err == EPD_DRAW_SUCCESS;
  // A Du frame that snapped grey targets to their nearest tone left the
  // glass approximating the front buffer; record that (a later unchanged
  // request then converges instead of skipping) and keep the match false.
  if (err == EPD_DRAW_SUCCESS) g_grayApprox = how == Draw::Du && grayApprox;
  if (g_grayApprox) g_glassMatchesFront = false;
  if (err == EPD_DRAW_SUCCESS) {
    g_glassFromBeforeBoot = false;
    // A short-drive frame of a black-and-white screen is a built-in table's
    // too, on the pixels it changed; the rest of the glass keeps the ink it
    // had. Where 16-level images take the short drive as well, that ink is
    // followed by g_grayApprox instead.
    g_deepInk = how == Draw::Gc16All || how == Draw::Gc16Clean;
    g_builtinInk = how == Draw::Gc16All || how == Draw::Gc16Clean || how == Draw::Gc16Reinforced ||
                   (how == Draw::Du && !kGray16SmallChangeDu);
  }
  g_lastWasFastPage = err == EPD_DRAW_SUCCESS && (how == Draw::Gc16Reinforced || how == Draw::Du) && !grayApprox;
  if (err != EPD_DRAW_SUCCESS) LOG_ERR(TAG, "EPDiy update failed: 0x%x", static_cast<unsigned>(err));
  if (g_powerLock) xSemaphoreGive(g_powerLock);
  return err == EPD_DRAW_SUCCESS;
}

// One pass in flight at a time: the displayStart()/displayGray16ImageStart()
// entries stage the frame into EPDiy's front buffer inline and hand the
// waveform to this pinned worker, so the UI loop keeps polling input while the
// panel scans; displayFinish() drains the flight. The facade serializes
// display calls, so this task's queue has a single producer.
// The rails' hold/drop is the driver's power-off timer's job (see kPowerHoldUs).
constexpr int kPassStackSize = 4096;
constexpr int kPassTimeoutMs = 10000;
TaskHandle_t g_passTask = nullptr;
SemaphoreHandle_t g_passDone = nullptr;
bool g_passInFlight = false;
Draw g_queuedDraw = Draw::Gc16All;
bool g_queuedGrayApprox = false;
void epdiyPassTask(void*) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    drawFront(g_queuedDraw, g_queuedGrayApprox);
    xSemaphoreGive(g_passDone);
  }
}

[[maybe_unused]] bool ensurePassTask() {
  if (g_passTask) return true;
  g_passDone = xSemaphoreCreateBinary();
  if (!g_passDone) return false;
  if (xTaskCreatePinnedToCore(epdiyPassTask, "epdiy_pass", kPassStackSize, nullptr, 2, &g_passTask, 0) != pdPASS) {
    vSemaphoreDelete(g_passDone);
    g_passDone = nullptr;
    return false;
  }
  return true;
}

// Only the display caller owns this flag. Consume one completion for each queued pass
// before reusing its waveform or framebuffer, even when the worker finished early.
void waitPass() {
  if (!g_passInFlight) return;
  while (xSemaphoreTake(g_passDone, pdMS_TO_TICKS(kPassTimeoutMs)) != pdTRUE) {
    LOG_ERR(TAG, "waiting for deferred pass");
  }
  g_passInFlight = false;
}

// Hand a planned pass to the worker. False (and nothing drawn) when the task
// could not be created; callers then fall back to the blocking path.
bool queuePass(Draw how, bool grayApprox) {
#if !FREEINK_EPDIY_DEFERRED_PASSES
  (void)how;
  (void)grayApprox;
  return false;
#else
  if (!ensurePassTask()) return false;
  g_queuedDraw = how;
  g_queuedGrayApprox = grayApprox;
  g_passInFlight = true;
  xTaskNotifyGive(g_passTask);
  return true;
#endif
}

}  // namespace

PanelGeometry EpdiyDriver::geometry() const {
  const uint16_t w = BoardConfig::ACTIVE.displayWidth;
  const uint16_t h = BoardConfig::ACTIVE.displayHeight;
  const uint16_t wb = w / 8;
  return {w, h, wb, static_cast<uint32_t>(wb) * h};
}

#if FREEINK_EPDIY_MEASURE_VCOM
// TPS65185 kick-back measurement: frames with EPDiy's NULL waveform scan the
// gates without driving any pixel while the chip samples the VCOM pin. Readings
// outside the range count as failures (0).
static int measureVcomMv() {
  constexpr int kMinMv = 500;
  constexpr int kMaxMv = 3500;
  constexpr int kMaxFrames = 60;
  int mv = 0;
  epd_hl_waveform(&g_hl, &epdiy_NULL);
  epd_poweron();
  if (metalioplus::panelPowerGood() && metalioplus::vcomKickbackStart()) {
    uint8_t* fb = epd_hl_get_framebuffer(&g_hl);
    const size_t n = static_cast<size_t>(epd_width()) * epd_height() / 2;
    for (int i = 0; i < kMaxFrames && mv == 0; ++i) {
      memset(fb, (i & 1) ? 0xFF : 0x00, n);
      epd_hl_update_screen(&g_hl, MODE_DU, 25);
      mv = metalioplus::vcomKickbackRead();
    }
    metalioplus::vcomKickbackStop();
  }
  epd_poweroff();
  epd_hl_waveform(&g_hl, &MY_WAVEFORM);
  LOG_INF(TAG, "VCOM kick-back read %d mV", mv);
  return mv >= kMinMv && mv <= kMaxMv ? mv : 0;
}
#endif

void EpdiyDriver::begin(EpdBus& bus) {
  (void)bus;
  if (g_started) return;
  g_started = true;
  buildExpandTable();
  g_powerLock = xSemaphoreCreateMutex();
  const esp_timer_create_args_t timerArgs = {.callback = powerOffTimerFired, .name = "epd_power_off"};
  if (g_powerLock) esp_timer_create(&timerArgs, &g_powerOffTimer);
  // Above the host's render task, so its short bus transfers are not held up
  // by the drawing they run beside; it sleeps through the rails' rise.
  if (!g_powerLock || xTaskCreate(prePowerTask, "epd_prepower", 4096, nullptr, 2, &g_prePowerTask) != pdPASS) {
    g_prePowerTask = nullptr;
  }
  // EPD_LUT_64K selects the S31 pixel-pair lookup; the 1K lookup underruns the
  // LCD stream on this panel (see libs/display/Epdiy/NOTICE.md).
  epd_init(&metalioplus::epdBoard(), &E0470A14_AF, EPD_LUT_64K);
  epd_set_vcom(metalioplus::panelVcomMv());  // the default, unless the consumer set one before begin()
  epd_set_rotation(EPD_ROT_LANDSCAPE);
  my_waveform_init();
  g_hl = epd_hl_init(&MY_WAVEFORM);
#if FREEINK_EPDIY_MEASURE_VCOM
  // Measured on every boot, before phase skipping is on: the
  // measurement needs every (empty) phase clocked through the panel.
  const int vcomMv = measureVcomMv();
  if (vcomMv > 0) epd_set_vcom(vcomMv);
  LOG_INF(TAG, "VCOM -%d mV%s", vcomMv > 0 ? vcomMv : metalioplus::panelVcomMv(), vcomMv > 0 ? " (measured)" : "");
#endif
  // Skip leading phases only when none of the selected transitions drive a pixel.
  epd_set_leading_skip(true);
  // The glass is not cleared here: the first frame starts with a clear cycle
  // (see g_firstFrameAllPixels), since the glass may still show the image
  // from before the boot.
  epd_hl_set_all_white(&g_hl);
#if FREEINK_EPDIY_DEFERRED_PASSES
  if (!ensurePassTask()) LOG_ERR(TAG, "pass task unavailable; refreshes stay blocking");
#endif
  g_firstFrameAllPixels = true;
  g_glassFromBeforeBoot = true;
}

void EpdiyDriver::requestResync(uint8_t settlePasses) {
  // One full GC16 pass already drives every pixel to its target here.
  (void)settlePasses;
  waitPass();
  g_resyncPending = true;
}

void EpdiyDriver::skipInitialResync() {
  waitPass();
  g_resyncPending = false;
}

void EpdiyDriver::setGlassFrame(EpdBus& bus, const uint8_t* bw, bool inverted) {
  (void)bus;
  waitPass();
  if (!g_started || !bw) return;
  expandFrame(bw, inverted);
  memcpy(g_hl.back_fb, epd_hl_get_framebuffer(&g_hl), static_cast<size_t>(geometry().bufferSize) * 4);
  g_firstFrameAllPixels = false;
  g_resyncPending = true;
  g_glassMatchesFront = true;
}

void EpdiyDriver::deepSleep(EpdBus& bus) {
  (void)bus;
  // Redraw the completed sleep image on every pixel, unless it already was.
  waitPass();
  if (g_started && g_glassMatchesFront && !g_deepInk) drawFront(Draw::Gc16All);
  if (!g_started) return;
  dropAhead();
  if (g_powerLock) xSemaphoreTake(g_powerLock, portMAX_DELAY);
  g_asleep = true;
  powerOffLocked();
  if (g_powerLock) xSemaphoreGive(g_powerLock);
}

void EpdiyDriver::display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  (void)bus;
  (void)prev;
  (void)turnOff;  // the timer drops the rails after the hold window
  waitPass();
  if (!g_started || !fb) return;
  settleAfterRadio();
  dropAhead();
  const int64_t expandStartUs = esp_timer_get_time();
  const uint32_t changed = expandFrame(fb);
  g_expandUs = esp_timer_get_time() - expandStartUs;
  g_basePending = false;  // a plain frame replaces any staged grayscale base
  const bool changeFirst = changeBeforeClean(mode, changed);
  Draw how;
  if (!planDraw(mode, changed, geometry().bufferSize, how)) return;
  // The change as a Fast frame; if it fails, the every-pixel pass still follows.
  if (changeFirst && how == Draw::Gc16All) drawFront(Draw::Gc16Reinforced);
  drawFront(how);
}

bool EpdiyDriver::supportsAsyncDisplay() const {
#if FREEINK_EPDIY_DEFERRED_PASSES
  return g_passTask != nullptr;
#else
  return false;
#endif
}

bool EpdiyDriver::displayStart(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  (void)prev;
  // A turnOff caller expects the frame complete when the call returns, so it
  // stays on the blocking path.
  if (turnOff) {
    display(bus, fb, prev, mode, turnOff);
    return false;
  }
  waitPass();
  if (!g_started || !fb) return false;
  settleAfterRadio();
  dropAhead();
  const int64_t expandStartUs = esp_timer_get_time();
  const uint32_t changed = expandFrame(fb);
  g_expandUs = esp_timer_get_time() - expandStartUs;
  g_basePending = false;  // a plain frame replaces any staged grayscale base
  const bool changeFirst = changeBeforeClean(mode, changed);
  Draw how;
  if (!planDraw(mode, changed, geometry().bufferSize, how)) return false;
  // The change inline, as a Fast frame; the every-pixel pass is the one deferred.
  if (changeFirst && how == Draw::Gc16All) drawFront(Draw::Gc16Reinforced);
  if (queuePass(how, /*grayApprox=*/false)) return true;
  drawFront(how);  // no worker: complete inline, as a false return promises
  return false;
}

void EpdiyDriver::displayFinish(EpdBus& bus, const uint8_t* fb) {
  (void)bus;
  (void)fb;  // EPDiy keeps its own front buffer; the host frame is not re-read
  waitPass();
}

void EpdiyDriver::copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) {
  (void)bus;
  dropAhead();
  uint8_t* dst = planeBuffer(GrayPlane::Lsb);
  if (dst && lsb) memcpy(dst, lsb, geometry().bufferSize);
}

void EpdiyDriver::copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) {
  (void)bus;
  dropAhead();
  uint8_t* dst = planeBuffer(GrayPlane::Msb);
  if (dst && msb) memcpy(dst, msb, geometry().bufferSize);
}

void EpdiyDriver::writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                           uint16_t numRows) {
  (void)bus;
  dropAhead();
  uint8_t* dst = planeBuffer(plane);
  if (!dst || !rows) return;
  const PanelGeometry geom = geometry();
  memcpy(dst + static_cast<uint32_t>(yStart) * geom.widthBytes, rows, static_cast<size_t>(numRows) * geom.widthBytes);
}

void EpdiyDriver::displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut,
                              bool factoryMode) {
  (void)bus;
  (void)fb;
  (void)turnOff;
  (void)lut;
  (void)factoryMode;
  waitPass();
  if (!g_started) return;
  const int64_t overlayStartUs = esp_timer_get_time();
  const bool grey = overlayGray();
  g_overlayUs = esp_timer_get_time() - overlayStartUs;
  if (!grey && !g_basePending) {
    takeWipe();
    return;
  }
  // One waveform for the staged base and grey pixels, using the base refresh mode.
  Draw how = Draw::Gc16Reinforced;
  if (g_basePending) {
    if (g_baseMode != RefreshMode::Fast || g_firstFrameAllPixels || g_resyncPending) how = Draw::Gc16All;
    if (g_firstFrameAllPixels && kCleanFirstFrame) how = Draw::Gc16Clean;
    g_radioClearPending = false;
    g_resyncPending = false;
    g_firstFrameAllPixels = false;
    g_basePending = false;
  }
  drawFront(how);
}

void EpdiyDriver::setOverlayFullTone(bool fullTone) { g_pictureTones = fullTone; }

void EpdiyDriver::setBackgroundHint(bool darkBackground) { g_darkBackground = darkBackground; }

void EpdiyDriver::setNextFrameWipe(WipeDirection direction) {
  // EPDiy's two orientation bits: 0 and 3 put the bands along the rows, 1 and
  // 2 along the columns; 0 and 2 start the sweep at the far end.
  uint32_t orient = 0;
  switch (direction) {
    case WipeDirection::None:
      g_wipeMode = 0;
      return;
    case WipeDirection::TowardTop:
      orient = 0;
      break;
    case WipeDirection::TowardRight:
      orient = 1;
      break;
    case WipeDirection::TowardLeft:
      orient = 2;
      break;
    case WipeDirection::TowardBottom:
      orient = 3;
      break;
  }
  // MODE_SPATIAL_DRIVE_WHITE keeps the trimmed table's top-up of white that
  // stays white, as a plain Fast frame has it.
  g_wipeMode = MODE_SPATIAL_WIPE_GL | MODE_SPATIAL_DRIVE_WHITE | (orient << 13);
}

bool EpdiyDriver::prepareNextFrame(const uint8_t* bw, const uint8_t* lsb, const uint8_t* msb, bool forWipe,
                                   bool (*stop)(void* context), void* context) {
  waitPass();
  dropAhead();
  if (!bw || !lsb || !msb || !aheadAllowed()) return false;
  const PanelGeometry geom = geometry();
  const uint32_t total = geom.bufferSize;
  if (!g_aheadBw) g_aheadBw = static_cast<uint8_t*>(heap_caps_malloc(total, MALLOC_CAP_SPIRAM));
  uint8_t* ownLsb = planeBuffer(GrayPlane::Lsb);
  uint8_t* ownMsb = planeBuffer(GrayPlane::Msb);
  g_aheadFront = epd_hl_prepare_begin(&g_hl);
  if (!g_aheadBw || !ownLsb || !ownMsb || !g_aheadFront) return false;
  [[maybe_unused]] const int64_t startUs = esp_timer_get_time();
  // The frame as displayGrayscaleBase() and displayGray() would leave it in
  // the front buffer, 16 rows at a time so that `stop` is asked often. The
  // three buffers are kept: the planes where a gray pass has them, the frame
  // for displayPreparedFrame() to compare with.
  auto* front = reinterpret_cast<uint32_t*>(g_aheadFront);
  const uint32_t chunk = 16u * geom.widthBytes;
  for (uint32_t begin = 0; begin < total; begin += chunk) {
    if (stop && stop(context)) return false;
    const uint32_t end = begin + chunk < total ? begin + chunk : total;
    for (uint32_t i = begin; i < end; ++i) front[i] = composeGroup(bw[i], lsb[i], msb[i], kGrayDark, kGrayLight);
    memcpy(g_aheadBw + begin, bw + begin, end - begin);
    memcpy(ownLsb + begin, lsb + begin, end - begin);
    memcpy(ownMsb + begin, msb + begin, end - begin);
  }
  [[maybe_unused]] const int64_t composedUs = esp_timer_get_time();
  if (!epd_hl_prepare_finish(&g_hl, forWipe, stop, context)) return false;
  g_aheadReady = true;
#if FREEINK_EPDIY_FRAME_PARTS_LOG
  {
    // compose: the 4-bpp frame from the three buffers. diff: its difference
    // image. pack: its packed page for the wipe (0 when not packed).
    int diffUs = 0, packUs = 0;
    epd_hl_prepare_timing(&diffUs, &packUs);
    LOG_INF(TAG, "frame ahead ms: compose=%lld diff=%d pack=%d total=%lld",
            static_cast<long long>((composedUs - startUs) / 1000), diffUs / 1000, packUs / 1000,
            static_cast<long long>((esp_timer_get_time() - startUs) / 1000));
  }
#endif
  return true;
}

bool EpdiyDriver::displayPreparedFrame(EpdBus& bus, const uint8_t* fb) {
  (void)bus;
  waitPass();
  if (g_started) settleAfterRadio();
  // Left as it is when it cannot be used: the staging that follows drops it.
  if (!fb || !g_aheadReady || !epd_hl_prepared_ready() || !aheadAllowed()) return false;
  const int64_t startUs = esp_timer_get_time();
  const uint32_t total = geometry().bufferSize;
  // What the host changed in the frame since it was prepared: those 8-pixel
  // groups are composed again, and EPDiy redoes their part of the difference
  // image and of the packed page.
  auto* front = reinterpret_cast<uint32_t*>(g_aheadFront);
  uint32_t patched = 0;
  uint32_t i = 0;
  while (i < total) {
    if (i + 8 <= total) {
      uint64_t now, then;
      memcpy(&now, fb + i, 8);
      memcpy(&then, g_aheadBw + i, 8);
      if (now == then) {
        i += 8;
        continue;
      }
    }
    if (fb[i] == g_aheadBw[i]) {
      ++i;
      continue;
    }
    const uint32_t first = i;
    while (i < total && fb[i] != g_aheadBw[i]) {
      g_aheadBw[i] = fb[i];
      front[i] = composeGroup(fb[i], g_lsb[i], g_msb[i], kGrayDark, kGrayLight);
      ++i;
    }
    epd_hl_prepared_touch(&g_hl, static_cast<size_t>(first) * 4, static_cast<size_t>(i - first) * 4);
    patched += i - first;
  }
  g_aheadReady = false;
  if (!epd_hl_prepared_adopt(&g_hl)) return false;
  g_aheadPatchUs = esp_timer_get_time() - startUs;
  g_aheadPatched = patched;
  g_aheadAdopted = true;
  // As displayGray() draws a base staged with a Fast fallback.
  drawFront(Draw::Gc16Reinforced);
  return true;
}

void EpdiyDriver::expectFrame() {
  if (!g_started || !g_prePowerTask) return;
  g_frameExpected = true;
  g_prePowerAskedUs = esp_timer_get_time();
  xTaskNotifyGive(g_prePowerTask);
}

void EpdiyDriver::displayGrayscaleBase(EpdBus& bus, const uint8_t* fb, RefreshMode fallback, bool turnOff) {
  (void)bus;
  (void)turnOff;
  waitPass();
  if (!g_started || !fb) return;
  settleAfterRadio();
  dropAhead();
  const int64_t expandStartUs = esp_timer_get_time();
  expandFrame(fb);
  g_expandUs = esp_timer_get_time() - expandStartUs;
  g_basePending = true;
  g_baseMode = fallback;
  // Until displayGray() draws it, the glass no longer matches the front buffer.
  g_glassMatchesFront = false;
  // Bring the rails up while the host draws the gray planes (prePowerTask).
  g_prePowerAskedUs = esp_timer_get_time();
  if (g_prePowerTask) xTaskNotifyGive(g_prePowerTask);
}

bool EpdiyDriver::setGray16Levels(EpdBus& bus, const uint8_t (*paths)[3]) {
  (void)bus;
#ifdef MY_WAVEFORM_HAS_TUNED
  if (!g_started) return false;
  waitPass();  // never rebuild a table a queued pass may read
  if (!paths) {
    g_tuned = false;
    return true;
  }
  // The image's level l is EPDiy level 15 - l.
  my_tuned_level_t levels[16];
  for (int ink = 0; ink < 16; ++ink) levels[15 - ink] = {paths[ink][0], paths[ink][1], paths[ink][2]};
  if (my_waveform_tuned_set(levels) == 0) return false;
  memcpy(g_tunedPaths, paths, sizeof(g_tunedPaths));
  g_tuned = true;
  return true;
#else
  (void)paths;
  return false;
#endif
}

bool EpdiyDriver::getGray16Levels(uint8_t (*paths)[3]) const {
#ifdef MY_WAVEFORM_HAS_TUNED
  if (!g_started || !paths) return false;
  if (!g_tuned) {
    my_tuned_level_t levels[16];
    my_waveform_tuned_defaults(levels);
    for (int ink = 0; ink < 16; ++ink) {
      paths[ink][0] = levels[15 - ink].black;
      paths[ink][1] = levels[15 - ink].pull;
      paths[ink][2] = levels[15 - ink].clear;
    }
    return true;
  }
  memcpy(paths, g_tunedPaths, sizeof(g_tunedPaths));
  return true;
#else
  (void)paths;
  return false;
#endif
}

bool EpdiyDriver::displayGray16Image(EpdBus& bus, const uint8_t* levels, bool turnOff, bool fast, bool inverted) {
  (void)bus;
  (void)turnOff;  // the rails are always dropped after a frame
  waitPass();
  if (!g_started || !levels) return false;
  settleAfterRadio();
  dropAhead();
  bool approx = false;
  const uint32_t changed = mapGray16Image(levels, approx, inverted);
  g_basePending = false;  // the image replaces any staged grayscale base
  Draw how;
  if (!planGray16(fast, changed, geometry().bufferSize * 4, how)) return true;
  const bool duApprox = how == Draw::Du && approx;
  // The renderer falls back to its B/W frame on false, which would draw over a
  // gray image the glass already shows exactly or as an accepted approximation.
  const bool shown = drawFront(how, duApprox);
  return shown && (g_glassMatchesFront || duApprox);
}

bool EpdiyDriver::displayGray16ImageStart(EpdBus& bus, const uint8_t* levels, bool turnOff, bool fast, bool* consumed) {
  (void)bus;
  // The power-off timer drops the rails after every frame (see the blocking
  // variant), so turnOff needs no caller-side sequencing and never blocks
  // deferral.
  (void)turnOff;
  waitPass();
  if (!g_started || !levels) {
    if (consumed) *consumed = false;
    return false;
  }
  settleAfterRadio();
  dropAhead();
  bool approx = false;
  const uint32_t changed = mapGray16Image(levels, approx);
  g_basePending = false;  // the image replaces any staged grayscale base
  Draw how;
  if (!planGray16(fast, changed, geometry().bufferSize * 4, how)) {
    if (consumed) *consumed = true;  // the glass already shows it
    return false;
  }
  const bool duApprox = how == Draw::Du && approx;
  if (queuePass(how, duApprox)) {
    if (consumed) *consumed = true;
    return true;
  }
  const bool shown = drawFront(how, duApprox);  // no worker: complete inline, as a false return promises
  if (consumed) *consumed = shown && (g_glassMatchesFront || duApprox);
  return false;
}

PanelDriver& epdiyDriver() {
  static EpdiyDriver instance;
  return instance;
}

#endif  // FREEINK_DRIVER_EPDIY

}  // namespace freeink
