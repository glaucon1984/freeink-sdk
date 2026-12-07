#pragma once

// How the Metalio E-Ink4-Plus panel's XSTL (source start) line is held while
// the panel is powered off. No EPDiy headers here, so a consumer can include
// this alone.
//
// The display controller leaves XSTL high between frames. With the radio busy
// a still picture then darkened within seconds; held low while the panel is
// off, as the vendor firmware does from v2.0.86, it does not. Held low, though,
// the first frame after the next power-up comes out wrong, and a page-turn
// wipe (which drives only the pixels it believes changed) keeps the damage
// until a full refresh. So it is held low only while the radio is on, and the
// first frame once it is off (EpdiyDriver's settleAfterRadio) follows a power
// cycle that parks it high and is drawn over every pixel.
//
// Known limit (eink4plus.17): after a long radio session, such as a font
// download, a faint image of the Wi-Fi screens stays for about 20 s whatever
// is drawn; four black/white flashes did not clear it any sooner. It looks like
// charge left in the panel, so the cause is likely the radio itself (modem
// sleep is off on this board, see src/main.cpp).

namespace freeink {
namespace metalioplus {

// Call when Wi-Fi starts and stops (station or access point). Takes effect at
// the next panel power-off. Safe from any task.
void setRadioActive(bool active);

}  // namespace metalioplus
}  // namespace freeink
