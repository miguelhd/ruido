#pragma once

#include "core/ControlSurface.h"
#include "core/DspMath.h"
#include "core/HudEnvelope.h"
#include "core/Parameters.h"
#include "ui/HudAmpGraph.h"
#include "ui/HudGlobalViews.h"
#include "ui/HudKeybedInspector.h"

#include <cstdint>

namespace ruido {

// Canonical visual screen identity for centralized 150 ms S-curve screen-to-screen transitions.
// Edits or sub-navigation within the same VisualScreenKey update live at 100% opacity, whereas
// switching between distinct screens fades the outgoing screen (header + center + bottom deck +
// scrim) cleanly to 0 before blooming the incoming screen within kHudFadeSec (150 ms total).
enum class VisualScreenKey : uint8_t {
    None = 0,
    ShiftMap,
    SaveArmed,
    GlobalConfig,
    KeyboardModel,
    MidiSeq,
    AutoPatch,
    KeyLoop,
    RailCoupling,
    SnapshotScene,
    Filter,
    VoiceLfo,
    Amplitude,
    PulseWidth,
    VoiceDrift,
    Panning,
    Frequency,
    AudioOutput,
    MasterLevel,
    MasterTempo,
    ScopeTimebase,
    KeyHold,
    WaveformPunch,
};

inline VisualScreenKey classifyVisualScreen(const HudState& hud) noexcept {
    if (hud.mode == HudMode::None || hud.opacity <= 0.001f) {
        return VisualScreenKey::None;
    }
    if (hud.shiftHeld && !isRecLoopStayingOnShift(hud) &&
        !(hud.arpPageOpen && hud.shiftFocus == ShiftFocus::Undo)) {
        return VisualScreenKey::ShiftMap;
    }
    if (hud.saveArmed || hud.mode == HudMode::SaveArmed) {
        return VisualScreenKey::SaveArmed;
    }
    if (hud.configPageOpen || hud.mode == HudMode::GlobalConfig) {
        return VisualScreenKey::GlobalConfig;
    }
    if (hud.selPageOpen || hud.mode == HudMode::KeyboardModel) {
        return VisualScreenKey::KeyboardModel;
    }
    if (hud.seqPageOpen || hud.mode == HudMode::MidiSeq) {
        return VisualScreenKey::MidiSeq;
    }
    if (hud.arpPageOpen || hud.mode == HudMode::AutoPatch) {
        return VisualScreenKey::AutoPatch;
    }
    if (hud.recPageOpen || hud.mode == HudMode::KeyLoop) {
        return VisualScreenKey::KeyLoop;
    }
    if (HudGlobalViews::isRailCouplingActive(hud)) {
        return VisualScreenKey::RailCoupling;
    }
    if (!hasPinnedPageOpen(hud) &&
        (hud.mode == HudMode::SnapshotSlot ||
         (hud.mode == HudMode::KeyboardPlay && hud.activePunch == KeyPunchKind::SnapshotRecall))) {
        return VisualScreenKey::SnapshotScene;
    }
    if (hud.fxPageOpen || hud.knobBank == KnobBankMode::VoiceFilter ||
        hud.knobBank == KnobBankMode::GlobalFilter) {
        return VisualScreenKey::Filter;
    }
    if (hud.lfoPageOpen || hud.knobBank == KnobBankMode::Lfo || hud.mode == HudMode::VoiceLfo) {
        return VisualScreenKey::VoiceLfo;
    }
    if (HudAmpGraph::isLevelViewActive(hud)) {
        return VisualScreenKey::Amplitude;
    }
    if (hud.knobBank == KnobBankMode::PulseWidth) {
        return VisualScreenKey::PulseWidth;
    }
    if (hud.knobBank == KnobBankMode::VoiceDrift) {
        return VisualScreenKey::VoiceDrift;
    }
    if (HudGlobalViews::isPanStageActive(hud)) {
        return VisualScreenKey::Panning;
    }
    if (hud.knobBank == KnobBankMode::Frequency &&
        (hud.freqPageOpen || hud.mode == HudMode::VoiceFrequency ||
         hud.mode == HudMode::KeyboardPlay)) {
        return VisualScreenKey::Frequency;
    }
    switch (hud.mode) {
    case HudMode::AudioOutput:
        return VisualScreenKey::AudioOutput;
    case HudMode::MasterLevel:
        return VisualScreenKey::MasterLevel;
    case HudMode::MasterTempo:
        return VisualScreenKey::MasterTempo;
    case HudMode::ScopeTimebase:
        return VisualScreenKey::ScopeTimebase;
    case HudMode::KeyHold:
        return VisualScreenKey::KeyHold;
    default:
        return VisualScreenKey::WaveformPunch;
    }
}

inline void copyLiveOverlayFields(const HudState& live, HudState& latched,
                                  bool preserveRateMode) noexcept {
    latched.scopeFrozen = live.scopeFrozen;
    latched.savePulseQ8 = live.savePulseQ8;
    latched.shiftBlinkQ8 = live.shiftBlinkQ8;
    latched.modeWipeQ8 = live.modeWipeQ8;
    latched.phantomPinSeq = live.phantomPinSeq;
    latched.phantomPinIndex = live.phantomPinIndex;
    latched.capsuleToast = live.capsuleToast;
    latched.capsuleAlphaQ8 = live.capsuleAlphaQ8;
    latched.pickupPos7 = live.pickupPos7;
    latched.pickupAlphaQ8 = live.pickupAlphaQ8;
    latched.pickupTightQ8 = live.pickupTightQ8;
    latched.activeAdjustMask = live.activeAdjustMask;
    latched.arpUndoCount = live.arpUndoCount;
    latched.arpPulseQ8 = live.arpPulseQ8;
    latched.keyLoopState = live.keyLoopState;
    latched.keyLoopDir = live.keyLoopDir;
    latched.keyLoopPhaseQ8 = live.keyLoopPhaseQ8;
    latched.keyLoopPulseQ8 = live.keyLoopPulseQ8;
    latched.keyLoopCycleMs = live.keyLoopCycleMs;
    latched.keyLoopTakeMs = live.keyLoopTakeMs;
    latched.keyLoopStartMs = live.keyLoopStartMs;
    latched.keyLoopEndMs = live.keyLoopEndMs;
    latched.keyLoopQuantPct = live.keyLoopQuantPct;
    latched.keyLoopSpeedU8 = live.keyLoopSpeedU8;
    latched.loopBlackMask = live.loopBlackMask;
    latched.loopWhiteMask = live.loopWhiteMask;
    if (!preserveRateMode) {
        latched.rateHoldActive = live.rateHoldActive;
        latched.knobRate = live.knobRate;
        latched.modifierHeld = live.modifierHeld;
    }
}

// Compact 4-byte centralized screen-to-screen transition director (reuses ScopeHudRenderer's
// existing `sharedLatchHud` buffer so zero extra bytes are added to `sizeof(ScopeHudRenderer)`).
struct HudScreenTransition {
    static constexpr float kHalfSwitchSec = 0.5f * kHudFadeSec; // 75 ms out + 75 ms in = 150 ms

    uint8_t levelQ8_ = 0u;
    uint8_t capQ8_ = 255u;
    VisualScreenKey activeKey_ = VisualScreenKey::None;
    bool switchFadingOut_ = false;

    void reset() noexcept {
        levelQ8_ = 0u;
        capQ8_ = 255u;
        activeKey_ = VisualScreenKey::None;
        switchFadingOut_ = false;
    }

    float level01() const noexcept { return static_cast<float>(levelQ8_) * (1.0f / 255.0f); }

    bool isSwitchingOut() const noexcept { return switchFadingOut_; }

    void setLevel01(float v) noexcept {
        levelQ8_ = static_cast<uint8_t>(clampf(v, 0.0f, 1.0f) * 255.0f + 0.5f);
    }

    static float stepHalfFade(float lvl, bool up, float dt) noexcept {
        const float d = dt * (1.0f / kHalfSwitchSec);
        return up ? clampf(lvl + d, 0.0f, 1.0f) : clampf(lvl - d, 0.0f, 1.0f);
    }

    HudState step(float dtSec, float dtClamped, const HudState& rawHud, bool releaseLatchActive,
                  HudState& sharedLatchHud, bool& outSwitchedAtZero, float& outSubViewDt) noexcept {
        outSwitchedAtZero = false;
        outSubViewDt = dtClamped;
        const VisualScreenKey targetKey = classifyVisualScreen(rawHud);
        if (targetKey == VisualScreenKey::None) {
            reset();
            return rawHud;
        }

        // 1. Waking from clean idle oscilloscope: controller HudEnvelopeTracker owns 0 -> 1 fade
        if (activeKey_ == VisualScreenKey::None) {
            activeKey_ = targetKey;
            if (!releaseLatchActive) {
                sharedLatchHud = rawHud;
            }
            capQ8_ = 255u;
            levelQ8_ = 255u;
            switchFadingOut_ = false;
            return rawHud;
        }

        // If a brief switch reverted back to the still-visible screen before crossing 0, resume!
        if (targetKey == activeKey_ && switchFadingOut_) {
            switchFadingOut_ = false;
        }

        // 2. Switching between two distinct active screens: fade outgoing screen to 0, then bloom
        float lvl = level01();
        if (targetKey != activeKey_) {
            if (dtSec <= 0.0f) {
                activeKey_ = targetKey;
                sharedLatchHud = rawHud;
                capQ8_ = 255u;
                levelQ8_ = 255u;
                switchFadingOut_ = false;
                outSwitchedAtZero = true;
                return rawHud;
            }
            if (!switchFadingOut_) {
                switchFadingOut_ = true;
                const float cap = clampf(sharedLatchHud.opacity, 0.0f, 1.0f);
                capQ8_ = (cap > 0.004f) ? static_cast<uint8_t>(cap * 255.0f + 0.5f) : 255u;
            }
            const float needOutDt = lvl * kHalfSwitchSec;
            if (dtClamped + 1.0e-5f < needOutDt && lvl > 0.004f) {
                lvl = stepHalfFade(lvl, false, dtClamped);
                setLevel01(lvl);
                HudState out = sharedLatchHud;
                copyLiveOverlayFields(rawHud, out, sharedLatchHud.mode == HudMode::KnobRate);
                const float cap01 = static_cast<float>(capQ8_) * (1.0f / 255.0f);
                out.opacity = clampf(cap01 * smoothstep01(lvl), 0.0f, 1.0f);
                return out;
            }

            // Reached zero opacity: switch cleanly to incoming screen and bloom with remaining dt
            const float remInDt = (dtClamped > needOutDt) ? (dtClamped - needOutDt) : 0.0f;
            activeKey_ = targetKey;
            sharedLatchHud = rawHud;
            capQ8_ = 255u;
            switchFadingOut_ = false;
            lvl = stepHalfFade(0.0f, true, remInDt);
            if (lvl < 0.042f) {
                lvl = 0.042f; // opacity ~0.005 (> 0.004 sub-view gate, 0/63 RGB565 on zero frame)
            }
            setLevel01(lvl);
            outSwitchedAtZero = true;
            outSubViewDt = 2.0f * ((remInDt > 0.001f) ? remInDt : 0.001f);
        } else if (lvl < 1.0f) {
            lvl = (dtSec <= 0.0f) ? 1.0f : stepHalfFade(lvl, true, dtClamped);
            setLevel01(lvl);
            outSubViewDt = 2.0f * dtClamped;
        }

        // 3. Same visual screen (either steady 1.0 or blooming 0 -> 1 after a screen switch)
        HudState out = rawHud;
        if (releaseLatchActive) {
            out = sharedLatchHud;
            copyLiveOverlayFields(rawHud, out, sharedLatchHud.mode == HudMode::KnobRate);
            out.opacity = rawHud.opacity;
        }
        out.opacity = clampf(out.opacity * smoothstep01(lvl), 0.0f, 1.0f);
        if (!releaseLatchActive) {
            sharedLatchHud = out;
        }
        return out;
    }
};

} // namespace ruido
