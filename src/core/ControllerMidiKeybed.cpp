#include "core/DspMath.h"
#include "core/FilterModMath.h"
#include "core/KeyPunchSpec.h"
#include "core/KeyboardModel.h"
#include "core/RuidoController.h"
#include "core/VoiceCircuit.h"

namespace ruido {

namespace {

constexpr float kFxResetMorphSec = 0.65f;

inline float evalKeybedSubDropOct(float p) noexcept {
    const float x = clampf(p, 0.0f, 1.0f);
    if (x <= 0.001f) {
        return 0.0f;
    }
    const float t = 2.0f * x - 1.0f;
    return -1.0f - 0.65f * t - 0.35f * t * t * t;
}

inline float morphPunchValueToRest(KeyPunchKind kind, float startVal, float w01) noexcept {
    if (w01 <= 1.0e-5f) {
        return (kind == KeyPunchKind::DubLpfDrop)    ? 28000.0f
               : (kind == KeyPunchKind::HighPass)    ? kFilterCutoffMinHz
               : (kind == KeyPunchKind::RatioMagnet) ? 8.0f
                                                     : 0.0f;
    }
    if (kind == KeyPunchKind::DubLpfDrop) {
        const float clamped = clampf(startVal, kFilterCutoffMinHz, 28000.0f);
        return clampf(28000.0f * fastExp2(w01 * fastLog2(clamped * (1.0f / 28000.0f))),
                      kFilterCutoffMinHz, 28000.0f);
    }
    if (kind == KeyPunchKind::HighPass) {
        const float clamped = clampf(startVal, kFilterCutoffMinHz, 28000.0f);
        return clampf(kFilterCutoffMinHz *
                          fastExp2(w01 * fastLog2(clamped * (1.0f / kFilterCutoffMinHz))),
                      kFilterCutoffMinHz, 28000.0f);
    }
    if (kind == KeyPunchKind::RatioMagnet) {
        return (w01 > 0.15f) ? startVal : 8.0f;
    }
    return startVal * w01;
}

bool evaluateDepartingCcMacros(const MidiKeybedEngine& mk, const GlobalConfigState& config,
                               const EngineControlState& baseState, KeyboardModState& outMod,
                               std::array<float, kNumOscillators>& outPress) noexcept {
    outMod = {};
    outPress = {0.0f, 0.0f, 0.0f, 0.0f};
    const uint64_t ccMask = mk.ccActiveGridMask();
    if (ccMask == 0u) {
        return false;
    }
    GlobalConfigState cleanCfg = config;
    cleanCfg.muteMode = KeySwitchMode::Momentary;
    const KeyboardLatchState emptyLatch{};
    for (uint8_t mIdx = 0u; mIdx < static_cast<uint8_t>(KeyboardModel::Count); ++mIdx) {
        const auto m = static_cast<KeyboardModel>(mIdx);
        std::array<bool, kNumBlackKeys> bHeld{};
        std::array<bool, kNumWhiteKeys> wHeld{};
        std::array<float, kNumBlackKeys> bPress{};
        std::array<float, kNumWhiteKeys> wPress{};
        std::array<uint16_t, kNumBlackKeys> bSeq{};
        std::array<uint16_t, kNumWhiteKeys> wSeq{};
        uint16_t bMask = 0u;
        uint16_t wMask = 0u;
        for (size_t idx = 0u; idx < MidiKeybedEngine::kNumGridPads; ++idx) {
            const MidiPadSpec spec = kMidiGridSpecs[idx];
            if (spec.model != m || spec.role == MidiPadRole::SceneSlot ||
                ((ccMask >> idx) & 1ULL) == 0u) {
                continue;
            }
            const uint16_t subBit = static_cast<uint16_t>(1u << spec.subIdx);
            const float p = clampf(
                static_cast<float>(mk.ccMacroPressureQ16(idx)) * (1.0f / 65535.0f), 0.0f, 1.0f);
            if (spec.role == MidiPadRole::BlackMacro) {
                bHeld[spec.subIdx] = true;
                bMask |= subBit;
                bPress[spec.subIdx] = p;
                bSeq[spec.subIdx] = 1u;
            } else {
                wHeld[spec.subIdx] = true;
                wMask |= subBit;
                wPress[spec.subIdx] = p;
                wSeq[spec.subIdx] = 1u;
            }
        }
        if ((bMask | wMask) == 0u) {
            continue;
        }
        EngineControlState tmpState{};
        tmpState.voices = baseState.voices;
        tmpState.global = baseState.global;
        HudState tmpHud{};
        const KeyboardInputView view{bHeld, wHeld, bPress, wPress, bSeq,       wSeq,
                                     bMask, wMask, 0u,     0u,     emptyLatch, cleanCfg};
        keyboardModelOps(m).evaluate(view, tmpState, tmpHud);
        blendWeightedKeyMod(outMod, outPress, tmpState.keyMod, tmpState.voicePressure, 1.0f, true);
    }
    return true;
}

} // namespace

void RuidoController::effectiveSnapKeys(std::array<bool, kNumSnapshots>& outHeld,
                                        std::array<float, kNumSnapshots>& outPress) const noexcept {
    const auto kbHeld = keyboard_.snapKeysHeld();
    const auto kbPress = keyboard_.snapKeysPressure();
    const auto mkHeld = midiKeybed_.snapKeysHeld();
    const auto mkPress = midiKeybed_.snapKeysPressure();
    for (size_t s = 0u; s < kNumSnapshots; ++s) {
        outHeld[s] = kbHeld[s] || mkHeld[s];
        outPress[s] = (mkPress[s] > kbPress[s]) ? mkPress[s] : kbPress[s];
    }
}

void RuidoController::evaluateCombinedKeybed() noexcept {
    midiKeybed_.syncActiveModelToKeyboard(keyboard_);
    keyboard_.evaluate(state_, hud_);
    midiKeybed_.applyCrossModelOverlays(keyboard_.model(), hud_.config,
                                        keyboard_.latestActiveLiveSeq(), state_, hud_);
    applyFxMorphResetToKeyMod();
}

float RuidoController::fxMorphResetWeight01() const noexcept {
    if (fxReset_.remSec <= 0.0f) {
        return 0.0f;
    }
    return smoothstep01(clampf(fxReset_.remSec * (1.0f / kFxResetMorphSec), 0.0f, 1.0f));
}

uint8_t RuidoController::fxMorphResetWeightQ8() const noexcept {
    return static_cast<uint8_t>(fxMorphResetWeight01() * 255.0f + 0.5f);
}

uint8_t RuidoController::effectiveKeybedMacroCc7(size_t gridIdx) const noexcept {
    if (gridIdx >= MidiKeybedEngine::kNumGridPads) {
        return 0u;
    }
    const uint8_t live7 = midiKeybed_.ccMacroValue7(gridIdx);
    if (fxReset_.remSec <= 0.0f || fxReset_.kbCcVal7[gridIdx] == 0u) {
        return live7;
    }
    const uint8_t m7 = static_cast<uint8_t>(
        clampf(static_cast<float>(fxReset_.kbCcVal7[gridIdx]) * fxMorphResetWeight01() + 0.5f, 0.0f,
               127.0f));
    return (live7 > m7) ? live7 : m7;
}

uint8_t RuidoController::effectivePerfOverlayCc7(uint8_t cc) const noexcept {
    const uint8_t live7 = (cc == 71u)   ? midiNotes_.ccFilterScream7()
                          : (cc == 73u) ? midiNotes_.ccHighPassSweep7()
                          : (cc == 74u) ? midiNotes_.ccLowPassDrop7()
                                        : 0u;
    if (fxReset_.remSec <= 0.0f) {
        return live7;
    }
    const uint8_t snap7 = (cc == 71u)   ? fxReset_.ccScream7
                          : (cc == 73u) ? fxReset_.ccHpf7
                          : (cc == 74u) ? fxReset_.ccLpf7
                                        : 0u;
    const uint8_t m7 = static_cast<uint8_t>(
        clampf(static_cast<float>(snap7) * fxMorphResetWeight01() + 0.5f, 0.0f, 127.0f));
    return (live7 > m7) ? live7 : m7;
}

void RuidoController::clearPerfOverlayMorphSlot(uint8_t cc) noexcept {
    if (cc == 71u) {
        fxReset_.ccScream7 = 0u;
        fxReset_.ccFilterScream = 0.0f;
    } else if (cc == 73u) {
        fxReset_.ccHpf7 = 0u;
        fxReset_.ccHighPassSweep = 0.0f;
    } else if (cc == 74u) {
        fxReset_.ccLpf7 = 0u;
        fxReset_.ccLowPassDrop = 0.0f;
    }
}

void RuidoController::applyFxMorphResetToKeyMod() noexcept {
    if (fxReset_.remSec <= 0.0f) {
        return;
    }
    const float w = fxMorphResetWeight01();
    blendWeightedKeyMod(state_.keyMod, state_.voicePressure, fxReset_.mod, fxReset_.voicePressure,
                        w);
    if (!keyboard_.anyKeyHeld() && !midiKeybed_.anyNoteHeld() &&
        !anyMidiConsoleHudHoldActive(true) && midiPunchToastHold_ &&
        fxReset_.punchKind != KeyPunchKind::None && savedMidiPunchKind_ == fxReset_.punchKind) {
        savedMidiPunchVal_ = morphPunchValueToRest(fxReset_.punchKind, fxReset_.punchStartVal, w);
        hud_.activePunch = fxReset_.punchKind;
        hud_.activePunchVoice = fxReset_.punchVoice;
        hud_.activePunchValue = savedMidiPunchVal_;
    }
}

void RuidoController::applyFxMorphResetToMidi() noexcept {
    if (fxReset_.remSec <= 0.0f) {
        return;
    }
    const float w = fxMorphResetWeight01();
    state_.midi.ccFilterScream = maxF(state_.midi.ccFilterScream, w * fxReset_.ccFilterScream);
    state_.midi.ccHighPassSweep = maxF(state_.midi.ccHighPassSweep, w * fxReset_.ccHighPassSweep);
    state_.midi.ccLowPassDrop = maxF(state_.midi.ccLowPassDrop, w * fxReset_.ccLowPassDrop);
    for (size_t v = 0u; v < kNumOscillators; ++v) {
        state_.midi.voiceFilterMod[v] =
            maxF(state_.midi.voiceFilterMod[v], w * fxReset_.voiceFilterMod[v]);
    }
}

bool RuidoController::stepFxMorphReset(float dtSec) noexcept {
    if (fxReset_.remSec <= 0.0f) {
        return false;
    }
    if (dtSec >= fxReset_.remSec) {
        if (midiPunchToastHold_ && fxReset_.punchKind != KeyPunchKind::None &&
            savedMidiPunchKind_ == fxReset_.punchKind) {
            savedMidiPunchVal_ =
                morphPunchValueToRest(fxReset_.punchKind, fxReset_.punchStartVal, 0.0f);
            hud_.activePunchValue = savedMidiPunchVal_;
        }
        fxReset_ = {};
    } else {
        fxReset_.remSec -= dtSec;
    }
    evaluateCombinedKeybed();
    return true;
}

void RuidoController::triggerFxMorphReset() noexcept {
    KeyboardModState nextMod{};
    std::array<float, kNumOscillators> nextPress{0.0f, 0.0f, 0.0f, 0.0f};
    const bool hadMacros =
        evaluateDepartingCcMacros(midiKeybed_, hud_.config, state_, nextMod, nextPress);
    const auto& mod7 = midiNotes_.voiceMod7();
    const uint8_t scream7 = midiNotes_.ccFilterScream7();
    const uint8_t hpf7 = midiNotes_.ccHighPassSweep7();
    const uint8_t lpf7 = midiNotes_.ccLowPassDrop7();
    const bool hadPerfCcs = (scream7 > 0u) || (hpf7 > 0u) || (lpf7 > 0u) || (mod7[0] > 0u) ||
                            (mod7[1] > 0u) || (mod7[2] > 0u) || (mod7[3] > 0u);

    if (hadMacros || hadPerfCcs) {
        if (fxReset_.remSec > 0.0f) {
            blendWeightedKeyMod(nextMod, nextPress, fxReset_.mod, fxReset_.voicePressure,
                                fxMorphResetWeight01());
        }
        constexpr float kInv127 = 1.0f / 127.0f;
        const uint8_t prevScream7 = effectivePerfOverlayCc7(71u);
        const uint8_t prevHpf7 = effectivePerfOverlayCc7(73u);
        const uint8_t prevLpf7 = effectivePerfOverlayCc7(74u);
        const uint8_t effScream7 = (scream7 > prevScream7) ? scream7 : prevScream7;
        const uint8_t effHpf7 = (hpf7 > prevHpf7) ? hpf7 : prevHpf7;
        const uint8_t effLpf7 = (lpf7 > prevLpf7) ? lpf7 : prevLpf7;
        std::array<uint8_t, MidiKeybedEngine::kNumGridPads> nextKbVals7{};
        for (size_t g = 0u; g < MidiKeybedEngine::kNumGridPads; ++g) {
            nextKbVals7[g] = effectiveKeybedMacroCc7(g);
        }
        const float wPrev = fxMorphResetWeight01();
        std::array<float, kNumOscillators> nextFilterMod{};
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            nextFilterMod[v] =
                maxF(static_cast<float>(mod7[v]) * kInv127, wPrev * fxReset_.voiceFilterMod[v]);
        }

        fxReset_.mod = nextMod;
        fxReset_.voicePressure = nextPress;
        fxReset_.voiceFilterMod = nextFilterMod;
        fxReset_.ccScream7 = effScream7;
        fxReset_.ccHpf7 = effHpf7;
        fxReset_.ccLpf7 = effLpf7;
        fxReset_.ccFilterScream = static_cast<float>(effScream7) * kInv127;
        fxReset_.ccHighPassSweep = static_cast<float>(effHpf7) * kInv127;
        fxReset_.ccLowPassDrop = static_cast<float>(effLpf7) * kInv127;
        fxReset_.kbCcVal7 = nextKbVals7;
        if (midiPunchToastHold_ && savedMidiPunchKind_ != KeyPunchKind::None &&
            savedMidiPunchKind_ != KeyPunchKind::VoiceCut &&
            savedMidiPunchKind_ != KeyPunchKind::SpotlightSolo &&
            savedMidiPunchKind_ != KeyPunchKind::SnapshotRecall) {
            fxReset_.punchKind = savedMidiPunchKind_;
            fxReset_.punchVoice = savedMidiPunchVoice_;
            fxReset_.punchStartVal = savedMidiPunchVal_;
        } else {
            fxReset_.punchKind = KeyPunchKind::None;
            fxReset_.punchStartVal = 0.0f;
        }
        fxReset_.remSec = kFxResetMorphSec;
    }

    (void)midiKeybed_.clearAllCcMacros();
    (void)midiNotes_.resetPerformanceControllers();
    uncatchOverlayMidiCcs();
    uncatchKeybedMacroCcs();
    evaluateCombinedKeybed();
    triggerCapsuleToast(CapsuleToastKind::MacrosCleared);
    publishState();
}

void RuidoController::uncatchKeybedMacroCcs(uint64_t mask) noexcept {
    if (mask == 0u) {
        return;
    }
    keybedCcCaughtMask_ &= ~mask;
    for (size_t g = 0u; g < MidiKeybedEngine::kNumGridPads; ++g) {
        if (((mask >> g) & 1ULL) != 0u) {
            keybedCcLastWiper_[g] = 0xFFu;
            keybedCcGhostHoldQ8_[g] = 0u;
            keybedCcCatchCondenseQ8_[g] = 0u;
            keybedCcIdle10ms_[g] = 0u;
            if (activeKeybedPickupIdx_ == g) {
                activeKeybedPickupIdx_ = 0xFFu;
            }
        }
    }
}

bool RuidoController::tryPickupKeybedCc(size_t gridIdx, uint8_t incoming7,
                                        uint8_t target7) noexcept {
    if (gridIdx >= MidiKeybedEngine::kNumGridPads) {
        return false;
    }
    const uint8_t in7 = static_cast<uint8_t>(incoming7 & 0x7Fu);
    const uint8_t tgt7 = static_cast<uint8_t>(target7 & 0x7Fu);
    uint8_t prev = keybedCcLastWiper_[gridIdx];
    const bool wasIdle = (keybedCcIdle10ms_[gridIdx] >= kIdleRecatch10msThresh);
    keybedCcIdle10ms_[gridIdx] = 0u;
    keybedCcLastWiper_[gridIdx] = in7;
    activeKeybedPickupIdx_ = static_cast<uint8_t>(gridIdx);

    const uint64_t bit = 1ULL << gridIdx;
    if (hud_.config.midiCcMode == MidiCcMode::Jump) {
        keybedCcCaughtMask_ |= bit;
        keybedCcGhostHoldQ8_[gridIdx] = 0u;
        return true;
    }
    if ((keybedCcCaughtMask_ & bit) != 0u) {
        const int32_t gap = (prev != 0xFFu) ? ((in7 >= prev) ? static_cast<int32_t>(in7 - prev)
                                                             : static_cast<int32_t>(prev - in7))
                                            : 0;
        if (prev != 0xFFu && wasIdle && gap > kIdleRecatchWiperGap) {
            keybedCcCaughtMask_ &= ~bit;
            prev = 0xFFu;
        } else {
            keybedCcGhostHoldQ8_[gridIdx] = 0u;
            return true;
        }
    }

    const int32_t diff = static_cast<int32_t>(in7) - static_cast<int32_t>(tgt7);
    const bool nearMatch = (diff >= -2 && diff <= 2);
    const bool crossed =
        (prev != 0xFFu) && ((prev <= tgt7 && in7 >= tgt7) || (prev >= tgt7 && in7 <= tgt7));
    if (nearMatch || crossed) {
        keybedCcCaughtMask_ |= bit;
        keybedCcGhostHoldQ8_[gridIdx] = 0u;
        if (prev != 0xFFu) {
            keybedCcCatchCondenseQ8_[gridIdx] = 255u;
        }
        return true;
    }
    keybedCcGhostHoldQ8_[gridIdx] = 255u;
    keybedCcCatchCondenseQ8_[gridIdx] = 0u;
    return false;
}

void RuidoController::wakeKeybedMacroCcHud(size_t gridIdx) noexcept {
    if (gridIdx >= MidiKeybedEngine::kNumGridPads || isMidiHudWakeBlocked()) {
        return;
    }
    const MidiPadSpec spec = kMidiGridSpecs[gridIdx];
    if (spec.role == MidiPadRole::SceneSlot) {
        return;
    }
    uint16_t effQ16 = midiKeybed_.ccMacroPressureQ16(gridIdx);
    if (((midiKeybed_.heldGridMask() >> gridIdx) & 1ULL) != 0u &&
        midiKeybed_.padPressureQ16(gridIdx) > effQ16) {
        effQ16 = midiKeybed_.padPressureQ16(gridIdx);
    }
    if (keyboard_.isKeyHoldLatched() && ((midiKeybed_.latchedGridMask() >> gridIdx) & 1ULL) != 0u) {
        const float curP = clampf(hud_.activePunchValue, 0.0f, 1.0f);
        const uint16_t curQ = static_cast<uint16_t>(curP * 65535.0f + 0.5f);
        if (hud_.activePunch == spec.punch && curQ > effQ16) {
            effQ16 = curQ;
        }
    }

    const float p = static_cast<float>(effQ16) * (1.0f / 65535.0f);
    const KeyPunchSpec& ps = keyPunchSpec(spec.punch);
    uint8_t voiceIdx =
        (spec.role == MidiPadRole::WhiteExpr) ? static_cast<uint8_t>(spec.subIdx & 3u) : 0u;
    uint8_t knobCol =
        (spec.role == MidiPadRole::WhiteExpr &&
         (ps.knobBank == KnobBankMode::Frequency || ps.knobBank == KnobBankMode::PulseWidth))
            ? voiceIdx
            : kNoFocusedKnob;
    float punchVal = p;
    if (spec.punch == KeyPunchKind::SubDrop) {
        punchVal = evalKeybedSubDropOct(p);
    } else if (spec.punch == KeyPunchKind::VoiceSiren) {
        punchVal = -evalKeybedSubDropOct(p);
    } else if (spec.punch == KeyPunchKind::DubLpfDrop) {
        punchVal = 28000.0f * fastExp2(-9.8f * p);
    } else if (spec.punch == KeyPunchKind::HighPass) {
        punchVal = evalMasterHpfFloorHz(p);
    } else if (spec.punch == KeyPunchKind::RatioMagnet) {
        voiceIdx = (p > 0.001f && hud_.activePunch == KeyPunchKind::RatioMagnet)
                       ? hud_.activePunchVoice
                       : 8u;
    } else if (spec.punch == KeyPunchKind::VoiceFormant) {
        hud_.fxVoiceFocus = voiceIdx;
    }

    wakeMidiPunchHud(spec.punch, ps.knobBank, voiceIdx, punchVal, knobCol);
    macroAdjustHoldQ8_ = 255u;
    recordMidiCcAdjust(ps.knobBank, knobCol);
    syncActiveAdjustMask();
}

bool RuidoController::handleMidiKeybedMacroCc(uint8_t cc, uint8_t value) noexcept {
    if (cc < MidiKeybedEngine::kGridNoteBase || cc > MidiKeybedEngine::kGridNoteEnd) {
        return false;
    }
    const size_t idx = static_cast<size_t>(cc - MidiKeybedEngine::kGridNoteBase);
    if (kMidiGridSpecs[idx].role == MidiPadRole::SceneSlot) {
        return false;
    }

    const uint8_t val7 = static_cast<uint8_t>(value & 0x7Fu);
    const uint8_t curEff7 = effectiveKeybedMacroCc7(idx);
    if (curEff7 == 0u && val7 <= 2u && ((midiKeybed_.ccActiveGridMask() >> idx) & 1ULL) == 0u) {
        keybedCcCaughtMask_ |= (1ULL << idx);
        keybedCcLastWiper_[idx] = val7;
        keybedCcIdle10ms_[idx] = 0u;
        keybedCcGhostHoldQ8_[idx] = 0u;
        return false;
    }
    if (!tryPickupKeybedCc(idx, val7, curEff7)) {
        wakeKeybedMacroCcHud(idx);
        return false;
    }
    fxReset_.kbCcVal7[idx] = 0u;

    uint64_t clearedSiblings = 0u;
    const bool changed = midiKeybed_.setCcMacro7(idx, val7, keyboard_, clearedSiblings);
    if (clearedSiblings != 0u) {
        uncatchKeybedMacroCcs(clearedSiblings);
    }
    if (changed) {
        if (val7 > 0u && !state_.global.masterRun) {
            midiPressPlayQuietSec_ = 0.0f;
            if (midiPressPlayArmed_ && !keyboard_.isShiftHeld() && !hud_.saveArmed) {
                midiPressPlayArmed_ = false;
                triggerCapsuleToast(CapsuleToastKind::PressPlay);
            }
        }
        evaluateCombinedKeybed();
    }
    wakeKeybedMacroCcHud(idx);
    return changed;
}

} // namespace ruido
