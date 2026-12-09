#pragma once

// How the Metalio E-Ink4-Plus panel's XSTL (source start) line is held while
// the panel is powered off. No EPDiy headers here, so a consumer can include
// this alone.
//
// The display controller leaves XSTL high between frames. On a consumer whose
// Wi-Fi screens redrew about twice a second for minutes, the picture darkened
// during a radio session; held low while the panel is off, as the vendor
// firmware did in v2.0.86 only, it did not. Held low, though, the first frame
// after the next power-up comes out wrong, and a page-turn wipe (which drives
// only the pixels it believes changed) keeps the damage until a full refresh.
// So it is held low only while the radio is on, and the first frame once it is
// off (EpdiyDriver's settleAfterRadio) follows a power cycle that parks it high
// and is drawn over every pixel. A faint image of the radio's screens still
// showed for about 20 s after a long session.
//
// The darkening turned out to come from the redraws, not the radio: every fast
// frame of the calibration table topped up the pixels that did not change
// (FREEINK_EPDIY_TUNED_TOPUP_GAP_MS in EpdiyDriver.cpp limits that). With the
// top-up limited, nothing darkens with XSTL left high, and the vendor dropped
// the step again in v2.0.89. A consumer that limits the top-up can build with
// FREEINK_METALIOPLUS_XSTL_LOW_WITH_RADIO=0: XSTL is then always parked high
// and setRadioActive() does nothing. The default, 1, keeps the behaviour
// described above.

namespace freeink {
namespace metalioplus {

// Call when Wi-Fi starts and stops (station or access point). Takes effect at
// the next panel power-off. Safe from any task.
void setRadioActive(bool active);

}  // namespace metalioplus
}  // namespace freeink
