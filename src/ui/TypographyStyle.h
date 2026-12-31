#pragma once

#include "ui/FontSansAA.h"

#include <cstdint>

namespace ruido {

// Canonical 240x240 HUD semantic typography system (single source of truth across all `src/ui/`
// views, mirroring `GraphStyle.h` for curves/filaments; 0 B SRAM, 0 runtime overhead).
//
// Six semantic roles map onto four baked Helvetica Neue ROM fonts and a 5-tier luminance scale:
//   1. ScreenTitle    (H1): 13.0 pt Bold   @ 100% (255) [qualifier suffix @ 46% (118)]
//   2. SectionHeading (H2): 11.5 pt Medium @  80% (204)
//   3. DataAndRow         : 13.0 pt Medium @ 100% (255) active | 80% (204) knob | 68% (174) row
//   4. Label              : 10.0 pt Medium @ 100% (255) active | 68% (174) rest
//   5. Subtitle           : 10.0 pt Medium @  55% (140)
//   6. FooterHint         : 10.0 pt Medium @  55% (140) primary (2-line) | 46% (118) single/sub

inline constexpr const SansFont& kTypoScreenTitleFont = kFontSansBold;
inline constexpr const SansFont& kTypoSectionHeadingFont = kFontSansSub;
inline constexpr const SansFont& kTypoDataFont = kFontSansMedium;
inline constexpr const SansFont& kTypoLabelFont = kFontSansSmall;
inline constexpr const SansFont& kTypoSubtitleFont = kFontSansSmall;
inline constexpr const SansFont& kTypoFooterFont = kFontSansSmall;

// Locked 5-tier foreground luminance ladder (0..255 pre-ST7789 6-bit neutral gray)
inline constexpr uint8_t kTypoActiveLum = 255u;         // 100% — ScreenTitle (H1) & active focus
inline constexpr uint8_t kTypoSectionHeadingLum = 204u; //  80% — SectionHeading (H2) & live value
inline constexpr uint8_t kTypoRestLum = 174u;           //  68% — Resting DataAndRow & Label
inline constexpr uint8_t kTypoSubtitleLum = 140u;       //  55% — Descriptive Subtitle & line-1 hint
inline constexpr uint8_t kTypoFooterLum = 118u;         //  46% — FooterHint, suffix & minor chrome

// Muted / disabled control floors (inaudible voices, unmapped MIDI columns, non-targetable slots)
inline constexpr uint8_t kTypoDisabledValueLum = 96u; //  38% — Muted/disabled data readout floor
inline constexpr uint8_t kTypoMutedFloorLum = 72u;    //  28% — Muted/disabled label & empty slot

// Shared vertical typography baselines & line-box top Y coordinates across `240x240` HUD views
inline constexpr int kTypoHeaderY = 6;
inline constexpr int kTypoHeaderSmallY = 7;
inline constexpr int kTypoTopSubtitleY = 35;
inline constexpr int kTypoFooterSingleY = 206;
inline constexpr int kTypoFooterLine1Y = 202;
inline constexpr int kTypoFooterLine2Y = 217;

// Canonical `GLOBAL CONFIG -> ABOUT` editorial plaque layout (`leftX = 16`)
inline constexpr int kTypoAboutLeftX = 16;
inline constexpr int kTypoAboutTaglineY = 46;
inline constexpr int kTypoAboutAuthorY = 76;
inline constexpr int kTypoAboutLicenseY = 95;
inline constexpr int kTypoAboutGuideY = 123;
inline constexpr int kTypoAboutRepoY = 142;

} // namespace ruido
