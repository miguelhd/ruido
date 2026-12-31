#pragma once

#include "core/ControlSurface.h"
#include "core/Parameters.h"
#include "ui/GraphStyle.h"
#include "ui/HudDriftView.h"
#include "ui/HudGlobalViews.h"
#include "ui/MonoCanvas.h"
#include "ui/ScopeTraceMath.h"

#include <array>
#include <cstdint>

namespace ruido {

// Full-screen (x = 0..239, y = 26..183) 4-channel oscillator visualizations:
//  - LEVEL: Clean optical VCA stems (0-70%) & 3A narrow triangular overdrive cap (> 70%)
//           shared across EDIT -> LEVEL and momentary MUTE / SOLO / DRIVE punch-ins.
//  - DUTY:  4-lane (y = 42..181) open 1-cycle bipolar pulse traces + LFO-style zero-decay fill
//  - DRIFT: 4-lane Tuner (sqrt-cents) 2.10 s vertical pitch-drift strip chart (HudDriftView.h)
class HudAmpGraph {
  public:
    static constexpr float kColYTop = 36.0f;
    static constexpr float kColYBot = kGraphBaselineY;                    // 183.0f
    static constexpr float kColYSpan = kColYBot - kColYTop;               // 147.0f
    static constexpr float kKneeY = kColYBot - kCleanAmpKnee * kColYSpan; // 80.1f

    void reset() noexcept;
    void clearImmediate() noexcept;
    void stepFadeOut(float dtClamped) noexcept;

    static constexpr bool isLevelViewActive(const HudState& rawHud) noexcept {
        return rawHud.opacity > 0.001f && rawHud.mode != HudMode::None && !rawHud.shiftHeld &&
               !HudGlobalViews::isRailCouplingActive(rawHud) &&
               ((rawHud.editPageOpen && rawHud.knobBank == KnobBankMode::Amplitude) ||
                (!hasPinnedPageOpen(rawHud) &&
                 (rawHud.mode == HudMode::KeyboardPlay || rawHud.mode == HudMode::Amplitude) &&
                 rawHud.knobBank == KnobBankMode::Amplitude));
    }

    static constexpr bool isWidthViewActive(const HudState& rawHud) noexcept {
        return rawHud.opacity > 0.001f && rawHud.mode != HudMode::None && !rawHud.shiftHeld &&
               !HudGlobalViews::isRailCouplingActive(rawHud) &&
               ((rawHud.freqPageOpen && rawHud.knobBank == KnobBankMode::PulseWidth) ||
                (!hasPinnedPageOpen(rawHud) &&
                 (rawHud.mode == HudMode::KeyboardPlay || rawHud.mode == HudMode::PulseWidth) &&
                 rawHud.knobBank == KnobBankMode::PulseWidth));
    }

    static constexpr bool isDriftViewActive(const HudState& rawHud) noexcept {
        return rawHud.opacity > 0.001f && rawHud.mode != HudMode::None && !rawHud.shiftHeld &&
               !HudGlobalViews::isRailCouplingActive(rawHud) &&
               ((rawHud.freqPageOpen && rawHud.knobBank == KnobBankMode::VoiceDrift) ||
                (!hasPinnedPageOpen(rawHud) && rawHud.mode == HudMode::VoiceDrift &&
                 rawHud.knobBank == KnobBankMode::VoiceDrift));
    }

    bool hasResidualPhase() const noexcept {
        return phase_ > 0.002f || widthPhase_ > 0.002f || driftPhase_ > 0.002f;
    }

    float levelPhase() const noexcept { return phase_; }

    float maxPhase() const noexcept {
        const float hi = (phase_ > widthPhase_) ? phase_ : widthPhase_;
        return (hi > driftPhase_) ? hi : driftPhase_;
    }

    void recordDriftStep(float dtClamped, const EngineControlState& control, bool scopeFrozen,
                         const std::array<float, kNumOscillators>& voiceDriftNorm) noexcept {
        driftHist_.recordSampleStep(dtClamped, control, scopeFrozen, voiceDriftNorm);
    }

    void update(float dtClamped, const EngineControlState& control, const HudState& rawHud,
                const LfoSignalArray& lfoOutput, uint8_t stutterGateMask) noexcept;
    void prepareOverdriveHair(const OverdriveHairTable& overdriveHair) noexcept;

    void compositeStrip(int y0, int y1, uint16_t stripHeight, uint8_t* lumBuf, uint16_t* linScratch,
                        float hudAlpha01, float vizGain01, const HudState& hud,
                        const OverdriveHairTable& overdriveHair,
                        CoProcYieldFn coProcYield = nullptr) const noexcept;

  private:
    void compositeLevelStrip(int y0, int y1, uint16_t stripHeight, uint8_t* lumBuf,
                             uint16_t* linScratch, float effAlpha01, uint8_t alpha8,
                             uint8_t uiAlpha8, const HudState& hud,
                             const OverdriveHairTable& overdriveHair,
                             CoProcYieldFn coProcYield) const noexcept;
    void compositeWidthStrip(int y0, int y1, uint16_t stripHeight, uint8_t* lumBuf,
                             uint16_t* linScratch, float effAlpha01, uint8_t alpha8,
                             uint8_t uiAlpha8, const HudState& hud,
                             CoProcYieldFn coProcYield) const noexcept;

    using PackedHairArray = std::array<int16_t, kOverdriveHairPoints>;
    using PackedHairTable = std::array<PackedHairArray, kNumOscillators>;

    PackedHairTable hairLayer1Q14_{};
    PackedHairTable hairLayer2Q14_{};
    HudDriftHistory driftHist_{};
    std::array<float, kNumOscillators> faderY_{kColYBot, kColYBot, kColYBot, kColYBot};
    std::array<float, kNumOscillators> driveNorm_{0.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, kNumOscillators> pulseWidth_{0.50f, 0.50f, 0.50f, 0.50f};
    std::array<float, kNumOscillators> driftAmt_{0.10f, 0.10f, 0.10f, 0.10f};
    std::array<float, kNumOscillators> muteDim_{0.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, kNumOscillators> driftMuteDim_{0.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, kNumOscillators> laneFocus_{0.0f, 0.0f, 0.0f, 0.0f};
    std::array<uint8_t, kNumOscillators> adjustVisQ8_{};
    float phase_ = 0.0f;
    float widthPhase_ = 0.0f;
    float driftPhase_ = 0.0f;
    bool primed_ = false;
};

} // namespace ruido
