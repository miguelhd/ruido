#pragma once

#include "core/ControlSurface.h"

#include <cstdint>

namespace ruido {

// Scanline-composited `REC KEY LOOP` screen (`0 B` framebuffer RAM, `4 B` instance state) built
// strictly from Ruido's canonical `GraphStyle.h` primitives:
//  1. Second-line `y = 35` pure guidance text when a loop is loaded (`TURN SELECT TO CHANGE
//     DIRECTION`, `PRESS KEYS TO PUNCH IN`, `HOLD SHIFT + REC TO CLEAR`), matching `SAVE SCENE`.
//  2. Canonical edge-to-edge `y = 186` `GraphStyle.h` viewport (`drawGraphBaseline`,
//     `drawGraphRefHorizon`, `drawGraphGuideSlit` at `START`/`END`, `shadeUnipolarGraphColumn`,
//     `splatUnipolarGraphSegment`, and single `LFO`-style curve phase beacon).
//  3. Standard `y = 202 / 217` 2-line footer during `Empty` / `Recording`, transitioning seamlessly
//     into `HudChrome`'s canonical 4-column `START · SPEED · DEPTH · END` strip once loaded.
class HudKeyLoopView {
  public:
    static bool isActive(const HudState& hud) noexcept;

    void reset() noexcept { phase_ = 0.0f; }
    void clearImmediate() noexcept { phase_ = 0.0f; }

    bool hasResidualPhase() const noexcept { return phase_ > 0.002f; }
    float phase() const noexcept { return phase_; }

    void update(float dtClamped, const HudState& effectiveHud) noexcept;

    void compositeStrip(int y0, int y1, uint16_t stripHeight, uint8_t* lumBuf, uint16_t* linScratch,
                        uint8_t uiAlpha8, uint8_t vizAlpha8, const EngineControlState& control,
                        const HudState& frameHud,
                        void (*coProcYield)() noexcept = nullptr) const noexcept;

  private:
    float phase_ = 0.0f;
};

} // namespace ruido
