#pragma once

#include "core/ControlSurface.h"
#include "core/DspMath.h"
#include "core/HudEnvelope.h"
#include "core/Parameters.h"
#include "ui/MonoCanvas.h"

#include <array>
#include <cstdint>

namespace ruido {

struct PreparedHudHeader {
    char leftMain[20]{};
    char leftSuffix[16]{};
    char rightText[20]{};
    char fineRateVal[14]{};
    char coarseRateVal[14]{};
    std::array<float, kNumSnapshots> sceneDotWeights{0.0f, 0.0f, 0.0f, 0.0f};
    float sceneDialPhase = 0.0f;
    int16_t mainX = 10;
    int16_t suffixX = 10;
    int16_t leftEndX = 73;
    int16_t rightTxtW = 0;
    int16_t minBarSlotW = 0;
    int16_t fineValW = 0;
    int16_t coarseValW = 0;
    int16_t fineBadgeW = 0;
    int16_t coarseBadgeW = 0;
    int8_t fineBadgeTrk = 0;
    int8_t coarseBadgeTrk = 0;
    uint8_t subFocusAlpha8 = 255u;
    bool showHeaderBar = false;
    bool showSceneDots = false;
    bool isRuidoAbout = false;
    bool isStepBadgeText = false;
};

inline constexpr bool isSteppedKnobFocusHeader(const EngineControlState& control,
                                               const HudState& hud) noexcept {
    return (hud.freqPageOpen &&
            (hud.mode == HudMode::VoiceFrequency || hud.mode == HudMode::PulseWidth ||
             hud.mode == HudMode::VoiceDrift)) ||
           (hud.editPageOpen && hud.mode == HudMode::Amplitude) ||
           (hud.panPageOpen && !control.global.monoCollapse && hud.mode == HudMode::Panning);
}

void compositeIdlePeakMeters(const MonoStripCanvas& idleCv, float smoothedPeakL,
                             float smoothedPeakR) noexcept;

void prepareHudHeader(PreparedHudHeader& out, const EngineControlState& control,
                      const HudState& hud, const LfoSignalArray& lfoOutput, uint8_t stutterGateMask,
                      float finePhase, float coarsePhase) noexcept;

// Smooth 150 ms (75 ms fade-out + 75 ms bloom-in) transition between latched-page step badge
// (`1 / 3`, `1 / 2`, ...) and focused knob readout (`" OSC N"` + detailed value) while keeping
// the left screen title (`FREQUENCY`, `DUTY`, `DRIFT`, `EDIT LEVELS`, `EDIT PAN`) steady at 100%.
struct HudHeaderFocusTransition {
    uint8_t phaseQ8_ = 0u;
    uint8_t latchedKnob_ = 0u;
    HudMode prevMode_ = HudMode::None;

    void reset() noexcept {
        phaseQ8_ = 0u;
        latchedKnob_ = 0u;
        prevMode_ = HudMode::None;
    }

    HudState resolveHud(float ph, const EngineControlState& control, const HudState& hud,
                        uint8_t& outSubAlpha8) const noexcept {
        if (!isSteppedKnobFocusHeader(control, hud)) {
            outSubAlpha8 = 255u;
            return hud;
        }
        HudState eff = hud;
        if (ph >= 0.5f) {
            eff.focusedKnob = latchedKnob_;
            const float a01 = smoothstep01(clampf((ph - 0.5f) * 2.0f, 0.0f, 1.0f));
            outSubAlpha8 = static_cast<uint8_t>(a01 * 255.0f + 0.5f);
        } else {
            eff.focusedKnob = kNoFocusedKnob;
            const float a01 = smoothstep01(clampf((0.5f - ph) * 2.0f, 0.0f, 1.0f));
            outSubAlpha8 = static_cast<uint8_t>(a01 * 255.0f + 0.5f);
        }
        return eff;
    }

    void prepare(PreparedHudHeader& out, float dtSec, float dtClamped, bool snapImmediate,
                 const EngineControlState& control, const HudState& hud,
                 const LfoSignalArray& lfoOutput, uint8_t stutterGateMask, float finePhase,
                 float coarsePhase) noexcept {
        if (!isSteppedKnobFocusHeader(control, hud)) {
            phaseQ8_ = 0u;
            prevMode_ = hud.mode;
            prepareHudHeader(out, control, hud, lfoOutput, stutterGateMask, finePhase, coarsePhase);
            return;
        }
        const bool wantFocus = (hud.focusedKnob < kNumOscillators);
        if (wantFocus) {
            latchedKnob_ = static_cast<uint8_t>(hud.focusedKnob & 3u);
        }
        const bool snap = snapImmediate || (dtSec <= 0.0f) || (prevMode_ != hud.mode);
        prevMode_ = hud.mode;
        // Immediate readout on physical knob touch (`wantFocus`), smooth 150 ms (`75 ms` out +
        // `75 ms` in) return to the step indicator when the 1.5 s (`kHudToastHoldSec`) hold
        // expires.
        float ph = static_cast<float>(phaseQ8_) * (1.0f / 255.0f);
        ph = (snap || wantFocus) ? (wantFocus ? 1.0f : 0.0f)
                                 : stepHudFadeLinear(ph, false, dtClamped);
        phaseQ8_ = static_cast<uint8_t>(ph * 255.0f + 0.5f);

        uint8_t subAlpha8 = 255u;
        const HudState eff = resolveHud(ph, control, hud, subAlpha8);
        prepareHudHeader(out, control, eff, lfoOutput, stutterGateMask, finePhase, coarsePhase);
        out.subFocusAlpha8 = subAlpha8;
    }

    void prepareHold(PreparedHudHeader& out, const EngineControlState& control, const HudState& hud,
                     const LfoSignalArray& lfoOutput, uint8_t stutterGateMask, float finePhase,
                     float coarsePhase) const noexcept {
        uint8_t subAlpha8 = 255u;
        const float ph = static_cast<float>(phaseQ8_) * (1.0f / 255.0f);
        const HudState eff = resolveHud(ph, control, hud, subAlpha8);
        prepareHudHeader(out, control, eff, lfoOutput, stutterGateMask, finePhase, coarsePhase);
        out.subFocusAlpha8 = subAlpha8;
    }
};

void compositeTopHeaderStrip(const MonoStripCanvas& cv, const PreparedHudHeader& prep,
                             const HudState& hud, float headerBarSmooth, float finePhase,
                             float coarsePhase) noexcept;

} // namespace ruido
