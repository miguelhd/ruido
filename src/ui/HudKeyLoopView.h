#pragma once

#include "core/ControlSurface.h"

#include <array>
#include <cstdint>

namespace ruido {

// Scanline-composited `REC KEY LOOP` screen (`0 B` framebuffer RAM, `40 B` per-frame spline cache)
// built strictly from Ruido's canonical `GraphStyle.h` primitives:
//  1. Second-line `y = 35` pure guidance text when a loop is loaded (`TURN SELECT TO CHANGE
//     DIRECTION`, `PRESS KEYS TO PUNCH IN`, `HOLD SHIFT + REC TO CLEAR`), matching `SAVE SCENE`.
//  2. Canonical edge-to-edge `y = 183` `GraphStyle.h` viewport (`drawGraphBaseline`,
//     `drawGraphRefHorizon`, `drawGraphGuideSlit` at `START`/`END`, `shadeUnipolarGraphColumn`,
//     `splatUnipolarGraphSegment`, and single `LFO`-style curve phase beacon).
//  3. Standard `y = 202 / 217` 2-line footer during `Empty` / `Recording`, transitioning seamlessly
//     into `HudChrome`'s canonical 4-column `START · SPEED · DEPTH · END` strip once loaded.
class HudKeyLoopView {
  public:
    static bool isActive(const HudState& hud) noexcept;

    void reset() noexcept {
        phase_ = 0.0f;
        gridStepPx_ = 0.0f;
        gridDrawBeats_ = 0.25f;
        nodeQ8_.fill(0u);
        minCurveY_ = 183u;
        anyNonZero_ = false;
    }
    void clearImmediate() noexcept { reset(); }

    bool hasResidualPhase() const noexcept { return phase_ > 0.002f; }
    float phase() const noexcept { return phase_; }

    void update(float dtClamped, const HudState& effectiveHud) noexcept;

    void compositeStrip(int y0, int y1, uint16_t stripHeight, uint8_t* lumBuf, uint16_t* linScratch,
                        uint8_t uiAlpha8, uint8_t vizAlpha8, const EngineControlState& control,
                        const HudState& frameHud,
                        void (*coProcYield)() noexcept = nullptr) const noexcept;

  private:
    float phase_ = 0.0f;
    float gridStepPx_ = 0.0f;
    float gridDrawBeats_ = 0.25f;
    // Pre-wrapped/clamped 20-bin knot values for bin indices [-2 .. +21] (eliminates `% 20` per
    // slice)
    std::array<uint8_t, 24> nodeQ8_{};
    uint8_t minCurveY_ = 183u;
    bool anyNonZero_ = false;
};

} // namespace ruido
