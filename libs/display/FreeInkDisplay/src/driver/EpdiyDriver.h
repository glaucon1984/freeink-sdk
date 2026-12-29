#pragma once

// Raw-parallel EPD driver via the EPDiy core (libs/display/Epdiy, LGPL-3.0).
//
// For panels with no on-glass controller: the S31 LCD peripheral clocks every
// row from a 4-bpp framebuffer and the board's PMIC makes the rails. EPDiy owns
// that bus, so usesExternalBus() == true and EpdBus is never brought up.
//
// The facade's 1-bpp frame (bit set = white) is expanded into EPDiy's 4-bpp
// front buffer. EPDiy keeps the previous frame itself, so `prev` is unused.
// Full clears the glass and draws every pixel from white; Half drives every
// pixel with GC16 (unchanged ones included, which cleans DU residue); Fast uses
// DU on changed pixels unless it changes over a quarter of the screen, which
// then runs GC16 on the changed pixels because DU leaves a ghost of the old screen. Grayscale overlays
// (text anti-aliasing, images) are painted into the same front buffer as two
// extra grey levels and drawn with GC16 over the B/W base. A 16-level image
// (displayGray16Image) is mapped into the front buffer and drawn with GC16.
//
// Selection: linked only when FREEINK_DRIVER_EPDIY (derived from
// FREEINK_DEVICE_METALIO_EINK4_PLUS), which also needs the Epdiy and
// MetalioPlusBoard libraries in lib_deps. The board glue, panel definition and
// VCOM are currently fixed to the Metalio E-Ink4-Plus; a second EPDiy board
// would inject them as a config, as LgfxEpdDriver does with LgfxEpdConfig.

#include "PanelDriver.h"

#if FREEINK_DEVICE_METALIO_EINK4_PLUS

namespace freeink {

class EpdiyDriver : public PanelDriver {
 public:
  uint32_t spiHz() const override { return 0; }  // EPDiy owns the bus
  BusyPolarity busyPolarity() const override { return BusyPolarity::ActiveLow; }
  bool usesExternalBus() const override { return true; }
  const char* controllerName() const override { return "EPDiy"; }
  PanelGeometry geometry() const override;

  void begin(EpdBus& bus) override;
  void deepSleep(EpdBus& bus) override;
  void display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) override;
  // Deferred split: the frame is expanded into EPDiy's own front buffer inline
  // and the waveform pass runs on a pinned worker task, so the caller stays
  // responsive; displayFinish() drains it. True when a pass is in flight.
  bool supportsAsyncDisplay() const override;
  bool displayStart(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) override;
  void displayFinish(EpdBus& bus, const uint8_t* fb) override;

  GrayscaleCapabilities grayscaleCapabilities(GrayscaleMode mode = GrayscaleMode::Overlay) const override {
    if (mode != GrayscaleMode::Overlay) return {};
    return {GrayscaleEncoding::OverlayMasks, GrayscaleBase::Combined, true, false, false};
  }
  // Stages the base in the front buffer without drawing; displayGray() then
  // draws the base and the grey planes in one waveform.
  void displayGrayscaleBase(EpdBus& bus, const uint8_t* fb, RefreshMode fallback, bool turnOff) override;
  void copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) override;
  void copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) override;
  void writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                uint16_t numRows) override;
  void displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut, bool factoryMode) override;
  // True (a page with pictures): overlay grays at a third and two thirds of
  // the way to the paper instead of text's darker edge levels.
  void setOverlayFullTone(bool fullTone) override;
  // True while the host draws white on black (inverted output). Fast frames
  // then use the trimmed table made for a black page, which drives a pixel to
  // black for longer than to white; the usual one does the opposite, and on a
  // black page leaves the text it erased lighter than the black around it.
  void setBackgroundHint(bool darkBackground) override;
  // The next Fast frame is drawn as ten bands, each starting its waveform one
  // phase (about 12 ms) after the one before, so the page appears as a sweep
  // of about a tenth of a second and the frame ends that much later. The
  // table and what each pixel gets are those of a plain Fast frame. Frames
  // that drive every pixel and 16-level images are drawn plain, and so is a
  // frame with more than 16 different old/new level pairs (the page after a
  // picture, say): text pages, with or without edge grays, have at most 16.
  // Costs half a frame buffer of PSRAM (416 KB) from the first swept frame on.
  // A swept frame whose line feed fails is redrawn plain; after three such
  // frames the wipe stays off until restart.
  void setNextFrameWipe(WipeDirection direction) override;
  // The next page turn's frame worked out while the host idles: the 4-bpp
  // frame (base and grays), its difference image against the frame on the
  // glass and its packed page for the wipe, which together take about 145 ms
  // of the wait before a page starts to change. displayPreparedFrame() then
  // compares the frame it is given with the one prepared, redoes the bytes
  // that differ, and draws. Only for a Fast frame of text (not the picture
  // tones) on a glass that matches the last frame; anything else returns
  // false. Costs four frame buffers and one panel buffer of PSRAM (1.77 MB)
  // from the first prepared frame on.
  bool prepareNextFrame(const uint8_t* bw, const uint8_t* lsb, const uint8_t* msb, bool forWipe,
                        bool (*stop)(void* context), void* context) override;
  bool displayPreparedFrame(EpdBus& bus, const uint8_t* fb) override;
  // Brings the panel's supply up now, on the task that does so for a staged
  // gray base; it drops again after half a second without a frame.
  void expectFrame() override;

  // fast drives the changed pixels; otherwise every pixel (as Half).
  bool supportsGray16Image() const override { return true; }
  bool displayGray16Image(EpdBus& bus, const uint8_t* levels, bool turnOff, bool fast = false, bool inverted = false) override;
  bool displayGray16ImageStart(EpdBus& bus, const uint8_t* levels, bool turnOff, bool fast, bool* consumed) override;
  // Calibration. paths[l] = {frames toward black from white, frames back
  // toward white after them, frames toward white that clear the level};
  // paths[0] (white) holds the top-up for unchanged pixels instead: its first
  // number is the black frames a pixel that stays black gets, its second the
  // white frames one that stays white gets, and its third chooses the timing
  // (0: a level is drawn only after the clearing has ended; nonzero: a pixel
  // that was white is drawn while the others clear). While set, 16-level images are
  // drawn with a table built from these: a changed pixel is cleared to white,
  // then driven to its level. A clean (not fast) image, and the first one after
  // an every-pixel frame of the built-in table (the boot image, a Half or Full
  // B/W frame), is drawn from a cleared white screen.
  bool setGray16Levels(EpdBus& bus, const uint8_t (*paths)[3]) override;
  bool getGray16Levels(uint8_t (*paths)[3]) const override;

  // The next frame drives every pixel with GC16 (as Half).
  void requestResync(uint8_t settlePasses) override;
  void skipInitialResync() override;
  // The next frame drives every pixel with GC16 from this frame's levels.
  void setGlassFrame(EpdBus& bus, const uint8_t* bw, bool inverted) override;
};

PanelDriver& epdiyDriver();

}  // namespace freeink
#endif
