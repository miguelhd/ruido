#include "core/HudEnvelope.h"
#include "core/RuidoController.h"
#include "core/VoiceCircuit.h"

namespace ruido {

bool RuidoController::anyMidiConsoleHudHoldActive(bool includeLatchSwitch) const noexcept {
    // Bits 12..19 = Mute 1..4 & Solo 1..4, bit 20 = Latch
    const uint32_t mask = includeLatchSwitch ? 0x001FF000u : 0x000FF000u;
    return ((midiSwitchCcMask_ | midiSwitchNoteMask_) & mask) != 0u;
}

void RuidoController::releaseAllMidiConsoleSwitches() noexcept {
    if ((midiSwitchCcMask_ | midiSwitchNoteMask_) == 0u && midiShiftedMuteSoloMask_ == 0u &&
        !hud_.midiShiftHeld) {
        return;
    }
    midiSwitchCcMask_ = 0u;
    midiSwitchNoteMask_ = 0u;
    midiShiftedMuteSoloMask_ = 0u;
    midiShiftRecArmed_ = false;
    shiftRecHoldTenthsMs_ = 0u;
    keyboard_.setMidiShiftHeld(false);
    hud_.midiShiftHeld = false;
    for (uint8_t v = 0u; v < kNumOscillators; ++v) {
        keyboard_.setMidiMuteGate(v, false);
        keyboard_.setMidiSoloGate(v, false);
    }
}

bool RuidoController::handleMidiConsoleSwitch(uint8_t swIdx, bool fromCc, bool high) noexcept {
    if (swIdx >= kNumMidiConsoleSwitches) {
        return false;
    }
    const uint32_t bit = 1u << swIdx;
    const uint32_t prevUnion = midiSwitchCcMask_ | midiSwitchNoteMask_;
    if (fromCc) {
        if (high) {
            midiSwitchCcMask_ |= bit;
        } else {
            midiSwitchCcMask_ &= ~bit;
        }
    } else {
        if (high) {
            midiSwitchNoteMask_ |= bit;
        } else {
            midiSwitchNoteMask_ &= ~bit;
        }
    }
    const uint32_t nextUnion = midiSwitchCcMask_ | midiSwitchNoteMask_;
    const bool wasHeld = ((prevUnion & bit) != 0u);
    const bool nowHeld = ((nextUnion & bit) != 0u);
    if (wasHeld == nowHeld) {
        return false;
    }

    if (!nowHeld) {
        if (swIdx == 6u && midiShiftRecArmed_) {
            midiShiftRecArmed_ = false;
            if (shiftRecHoldTenthsMs_ > 0u) {
                shiftRecHoldTenthsMs_ = 0u;
                toggleKeyLoopPauseFromShift();
            }
            return true;
        }
        if (swIdx == 7u) {
            midiShiftRecArmed_ = false;
            shiftRecHoldTenthsMs_ = 0u;
            keyboard_.setMidiShiftHeld(false);
            hud_.midiShiftHeld = false;
            applyKeyboardPerformanceChange();
            return true;
        }
        if (swIdx >= 12u && swIdx <= 15u) {
            const uint8_t v = static_cast<uint8_t>(swIdx - 12u);
            const uint8_t vBit = static_cast<uint8_t>(1u << v);
            const uint8_t prevMute = state_.keyMod.muteMask;
            const uint8_t prevSolo = keyboard_.activeSoloLedMask();
            const bool asSolo = ((midiShiftedMuteSoloMask_ & vBit) != 0u);
            midiShiftedMuteSoloMask_ &= static_cast<uint8_t>(~vBit);
            if (asSolo) {
                keyboard_.setMidiSoloGate(v, false);
            } else {
                keyboard_.setMidiMuteGate(v, false);
            }
            applyKeyboardPerformanceChange();
            if (asSolo && keyboard_.activeSoloLedMask() != prevSolo) {
                const bool soloed = (((keyboard_.activeSoloLedMask() >> v) & 1u) != 0u);
                wakeMidiPunchHud(KeyPunchKind::SpotlightSolo, KnobBankMode::Amplitude, v,
                                 soloed ? 1.0f : 0.0f, v);
            } else if (!asSolo && state_.keyMod.muteMask != prevMute) {
                const bool muted = (((keyboard_.activeMuteSwitchMask() >> v) & 1u) != 0u);
                wakeMidiPunchHud(KeyPunchKind::VoiceCut, KnobBankMode::Amplitude, v,
                                 muted ? 1.0f : 0.0f, v);
            }
            return true;
        }
        if (swIdx >= 16u && swIdx <= 19u) {
            const uint8_t v = static_cast<uint8_t>(swIdx - 16u);
            const uint8_t prevSolo = keyboard_.activeSoloLedMask();
            keyboard_.setMidiSoloGate(v, false);
            applyKeyboardPerformanceChange();
            if (keyboard_.activeSoloLedMask() != prevSolo) {
                const bool soloed = (((keyboard_.activeSoloLedMask() >> v) & 1u) != 0u);
                wakeMidiPunchHud(KeyPunchKind::SpotlightSolo, KnobBankMode::Amplitude, v,
                                 soloed ? 1.0f : 0.0f, v);
            }
            return true;
        }
        if (swIdx == 20u) {
            applyKeyboardPerformanceChange();
        }
        return true;
    }

    // Press actions (`nowHeld == true`)
    if (swIdx <= 3u) {
        if (hud_.saveArmed) {
            const auto wIdx = static_cast<uint8_t>(kSceneWhiteKeyBase + swIdx);
            (void)tryInterceptSnapSaveKey(wIdx, true);
            (void)tryInterceptSnapSaveKey(wIdx, false);
            return true;
        }
        if (handleSynthProgramChange(swIdx)) {
            publishState();
        }
        return true;
    }
    if (swIdx == 4u) {
        const bool nowAllMuted = keyboard_.clearOrToggleAllMutes();
        if (!nowAllMuted) {
            for (VoiceParams& vp : state_.voices) {
                if (vp.amplitude > kSilentAmpThreshold) {
                    vp.muted = false;
                }
            }
        }
        evaluateCombinedKeybed();
        wakeMidiPunchHud(KeyPunchKind::VoiceCut, KnobBankMode::Amplitude, hud_.focusedVoice,
                         nowAllMuted ? 1.0f : 0.0f, kNoFocusedKnob);
        publishState();
        return true;
    }
    if (swIdx == 5u) {
        const uint8_t focusV = hud_.fxPageOpen    ? static_cast<uint8_t>(hud_.fxVoiceFocus & 3u)
                               : hud_.lfoPageOpen ? lfoFocusVoice(hud_.lfoVoiceFocus)
                                                  : static_cast<uint8_t>(hud_.focusedVoice & 3u);
        const bool nowSoloed = keyboard_.clearOrToggleAllSolos(focusV);
        evaluateCombinedKeybed();
        wakeMidiPunchHud(KeyPunchKind::SpotlightSolo, KnobBankMode::Amplitude, focusV,
                         nowSoloed ? 1.0f : 0.0f, nowSoloed ? focusV : kNoFocusedKnob);
        publishState();
        return true;
    }
    if (swIdx == 6u) {
        if (midiPeekActive_) {
            endMidiPeekAndRestore();
        }
        if (keyboard_.isShiftHeld()) {
            midiShiftRecArmed_ = true;
            beginShiftRecHold();
            return true;
        }
        triggerKeyLoopButton();
        return true;
    }
    if (swIdx == 7u) {
        keyboard_.setMidiShiftHeld(true);
        hud_.midiShiftHeld = true;
        triggerCapsuleToast(CapsuleToastKind::Shift);
        applyKeyboardPerformanceChange();
        return true;
    }
    if (swIdx == 8u || swIdx == 9u) {
        if (isMidiHudWakeBlocked()) {
            return true;
        }
        if (midiPeekActive_) {
            endMidiPeekAndRestore();
        }
        const int curStop = hud_.lfoPageOpen                          ? 4
                            : hud_.fxPageOpen                         ? 3
                            : (hud_.editPageOpen || hud_.panPageOpen) ? 2
                            : hud_.freqPageOpen                       ? 1
                                                                      : 0;
        const int nextStop = (swIdx == 8u) ? ((curStop > 0) ? (curStop - 1) : 0)
                                           : ((curStop < 4) ? (curStop + 1) : 4);
        if (nextStop == curStop && curStop != 0) {
            return true;
        }
        resetPageNav();
        if (nextStop == 0) {
            setLatchedPage(HudMode::None, ButtonId::Count);
            if (env_.beginFadeOut()) {
                hud_.mode = HudMode::None;
                hud_.knobBank = KnobBankMode::Frequency;
                hud_.opacity = 0.0f;
            }
        } else if (nextStop == 1) {
            hud_.freqPageOpen = true;
            hud_.homeTarget = HomeTarget::Frequency;
            hud_.knobBank = KnobBankMode::Frequency;
            latchSwitchHud(HudMode::VoiceFrequency, ButtonId::Home);
        } else if (nextStop == 2) {
            hud_.editPageOpen = true;
            hud_.knobBank = KnobBankMode::Amplitude;
            latchSwitchHud(HudMode::Amplitude, ButtonId::Edit);
        } else if (nextStop == 3) {
            hud_.fxPageOpen = true;
            hud_.focusedVoice = static_cast<uint8_t>(hud_.fxVoiceFocus & 3u);
            hud_.knobBank = KnobBankMode::VoiceFilter;
            latchSwitchHud(HudMode::VoiceFilter, ButtonId::Fx);
        } else {
            hud_.lfoPageOpen = true;
            hud_.focusedVoice = lfoFocusVoice(hud_.lfoVoiceFocus);
            hud_.knobBank = KnobBankMode::Lfo;
            latchSwitchHud(HudMode::VoiceLfo, ButtonId::Lfo);
        }
        return true;
    }
    if (swIdx == 10u || swIdx == 11u) {
        const int32_t step = (swIdx == 10u) ? -1 : 1;
        if (keyboard_.isMidiShiftHeld() && !keyboard_.isPhysicalShiftHeld()) {
            const int curM = static_cast<int>(keyboard_.model());
            const int maxM = static_cast<int>(KeyboardModel::Count) - 1;
            const int nextM = (curM + step < 0) ? 0 : ((curM + step > maxM) ? maxM : (curM + step));
            applyKeyboardModel(static_cast<KeyboardModel>(nextM));
            triggerCapsuleToast(CapsuleToastKind::Shift);
            return true;
        }
        if (keyboard_.isShiftHeld()) {
            onEncoderDelta(EncoderId::Select, step * 4);
            return true;
        }
        if (isMidiHudWakeBlocked()) {
            return true;
        }
        if (midiPeekActive_) {
            if (hud_.mode == HudMode::VoiceFilter) {
                const int nxt = static_cast<int>(hud_.fxVoiceFocus & 3u) + step;
                hud_.fxVoiceFocus = static_cast<uint8_t>((nxt < 0) ? 0 : ((nxt > 3) ? 3 : nxt));
                wakeSynthCcHud(HudMode::VoiceFilter, KnobBankMode::VoiceFilter, hud_.fxVoiceFocus,
                               kNoFocusedKnob);
                return true;
            }
            if (hud_.mode == HudMode::VoiceLfo) {
                const int nxt = static_cast<int>(hud_.lfoVoiceFocus & 7u) + step;
                hud_.lfoVoiceFocus = static_cast<uint8_t>((nxt < 0) ? 0 : ((nxt > 7) ? 7 : nxt));
                wakeSynthCcHud(HudMode::VoiceLfo, KnobBankMode::Lfo,
                               lfoFocusVoice(hud_.lfoVoiceFocus), kNoFocusedKnob);
                return true;
            }
            endMidiPeekAndRestore();
        }
        if (anyPageOpen()) {
            onEncoderDelta(EncoderId::Select, step * 4);
            return true;
        }
        resetPageNav();
        hud_.fxPageOpen = true;
        hud_.focusedVoice = static_cast<uint8_t>(hud_.fxVoiceFocus & 3u);
        hud_.knobBank = KnobBankMode::VoiceFilter;
        latchSwitchHud(HudMode::VoiceFilter, ButtonId::Fx);
        return true;
    }
    if (swIdx >= 12u && swIdx <= 19u) {
        const uint8_t prevFxFocus = hud_.fxVoiceFocus;
        const uint8_t prevLfoFocus = hud_.lfoVoiceFocus;
        if (!isMidiHudWakeBlocked() && !(hud_.selPageOpen && keyboard_.anyKeyHeld())) {
            beginMidiPeekIfOpen();
            hud_.fxVoiceFocus = prevFxFocus;
            hud_.lfoVoiceFocus = prevLfoFocus;
        }
        if (swIdx <= 15u) {
            const uint8_t v = static_cast<uint8_t>(swIdx - 12u);
            const uint8_t vBit = static_cast<uint8_t>(1u << v);
            const bool asSolo = keyboard_.isShiftHeld();
            if (asSolo) {
                midiShiftedMuteSoloMask_ |= vBit;
                keyboard_.setMidiSoloGate(v, true);
            } else {
                midiShiftedMuteSoloMask_ &= static_cast<uint8_t>(~vBit);
                keyboard_.setMidiMuteGate(v, true);
            }
            applyKeyboardPerformanceChange();
            if (!isMidiHudWakeBlocked()) {
                if (asSolo) {
                    const bool soloed = (((keyboard_.activeSoloLedMask() >> v) & 1u) != 0u);
                    wakeMidiPunchHud(KeyPunchKind::SpotlightSolo, KnobBankMode::Amplitude, v,
                                     soloed ? 1.0f : 0.0f, v);
                } else {
                    const bool muted = (((keyboard_.activeMuteSwitchMask() >> v) & 1u) != 0u);
                    wakeMidiPunchHud(KeyPunchKind::VoiceCut, KnobBankMode::Amplitude, v,
                                     muted ? 1.0f : 0.0f, v);
                }
            }
        } else {
            const uint8_t v = static_cast<uint8_t>(swIdx - 16u);
            keyboard_.setMidiSoloGate(v, true);
            applyKeyboardPerformanceChange();
            if (!isMidiHudWakeBlocked()) {
                const bool soloed = (((keyboard_.activeSoloLedMask() >> v) & 1u) != 0u);
                wakeMidiPunchHud(KeyPunchKind::SpotlightSolo, KnobBankMode::Amplitude, v,
                                 soloed ? 1.0f : 0.0f, v);
            }
        }
        return true;
    }
    if (swIdx == 20u) {
        const uint8_t prevFxFocus = hud_.fxVoiceFocus;
        const uint8_t prevLfoFocus = hud_.lfoVoiceFocus;
        if (!isMidiHudWakeBlocked() && !(hud_.selPageOpen && keyboard_.anyKeyHeld())) {
            beginMidiPeekIfOpen();
            hud_.fxVoiceFocus = prevFxFocus;
            hud_.lfoVoiceFocus = prevLfoFocus;
        }
        keyboard_.toggleKeyHoldFromMidi();
        applyKeyboardPerformanceChange();
        if (!isMidiHudWakeBlocked()) {
            wakeSynthCcHud(HudMode::KeyHold, KnobBankMode::None, hud_.focusedVoice, kNoFocusedKnob);
        }
        return true;
    }
    if (swIdx == 21u) {
        keyboard_.triggerTapTempoFromMidi();
        applyKeyboardPerformanceChange();
        return true;
    }
    if (swIdx == 22u) {
        state_.global.masterRun = !state_.global.masterRun;
        midiPressPlayQuietSec_ = 0.0f;
        midiPressPlayArmed_ = false;
        if (hud_.capsuleToast == CapsuleToastKind::PressPlay) {
            triggerCapsuleToast(CapsuleToastKind::None);
        }
        wakeSynthCcHud(HudMode::AudioOutput, KnobBankMode::Frequency, hud_.focusedVoice,
                       kNoFocusedKnob);
        publishState();
        return true;
    }
    triggerFxMorphReset();
    return true;
}

void RuidoController::wakeSynthCcHud(HudMode mode, KnobBankMode bank, uint8_t voiceIdx,
                                     uint8_t knobCol) noexcept {
    if (isMidiHudWakeBlocked()) {
        return;
    }
    if (mode != HudMode::KeyboardPlay) {
        midiPunchToastHold_ = false;
        savedMidiPunchKind_ = KeyPunchKind::None;
    }
    const auto matchesEditor = [](bool freqOpen, HomeTarget homeTgt, bool editOpen, bool panOpen,
                                  bool fxOpen, bool lfoOpen, bool seqOpen, KnobBankMode b,
                                  HudMode m) noexcept {
        return (freqOpen && knobBankForHomeTarget(homeTgt) == b &&
                hudModeForHomeTarget(homeTgt) == m) ||
               (editOpen && b == KnobBankMode::Amplitude && m == HudMode::Amplitude) ||
               (panOpen && b == KnobBankMode::Panning && m == HudMode::Panning) ||
               (fxOpen && b == KnobBankMode::VoiceFilter && m == HudMode::VoiceFilter) ||
               (lfoOpen && b == KnobBankMode::Lfo && m == HudMode::VoiceLfo) ||
               (seqOpen && b == KnobBankMode::MidiSeq && m == HudMode::MidiSeq);
    };
    if (!midiPeekActive_ &&
        matchesEditor(hud_.freqPageOpen, hud_.homeTarget, hud_.editPageOpen, hud_.panPageOpen,
                      hud_.fxPageOpen, hud_.lfoPageOpen, hud_.seqPageOpen, bank, mode)) {
        latchKnobEdit(bank, mode, knobCol, voiceIdx);
        return;
    }
    if (midiPeekActive_ && matchesEditor(midiPeekSave_.freqPageOpen, midiPeekSave_.homeTarget,
                                         midiPeekSave_.editPageOpen, midiPeekSave_.panPageOpen,
                                         midiPeekSave_.fxPageOpen, midiPeekSave_.lfoPageOpen,
                                         midiPeekSave_.seqPageOpen, bank, mode)) {
        const uint8_t nextFxFocus = hud_.fxVoiceFocus;
        const uint8_t nextLfoFocus = hud_.lfoVoiceFocus;
        endMidiPeekAndRestore();
        if (bank == KnobBankMode::VoiceFilter) {
            hud_.fxVoiceFocus = nextFxFocus;
        } else if (bank == KnobBankMode::Lfo) {
            hud_.lfoVoiceFocus = nextLfoFocus;
        }
        latchKnobEdit(bank, mode, knobCol, voiceIdx);
        return;
    }
    const uint8_t keepFxFocus = hud_.fxVoiceFocus;
    const uint8_t keepLfoFocus = hud_.lfoVoiceFocus;
    beginMidiPeekIfOpen();
    hud_.fxVoiceFocus = keepFxFocus;
    hud_.lfoVoiceFocus = keepLfoFocus;
    if (hud_.knobBank != bank || hud_.mode != mode) {
        knobTurnHoldQ8_.fill(0u);
        midiCcAdjustHoldQ8_.fill(0u);
    }
    hud_.knobBank = bank;
    dismissedByHome_ = false;
    hud_.mode = mode;
    hud_.focusedVoice = static_cast<uint8_t>(voiceIdx & 3u);
    recordKnobFocus(knobCol);
    env_.triggerToast((mode == HudMode::RailCoupling && !midiPeekActive_) ? kHudCouplingHoldSec
                                                                          : kHudMidiPeekHoldSec);
}

bool RuidoController::handleSynthProgramChange(uint8_t program) noexcept {
    if (program >= kNumSnapshots || !snapshots_.isSlotOccupied(program)) {
        return false;
    }
    const uint8_t prevSlot = snapshots_.activeSlot();
    snapshots_.selectActiveSlotImmediate(program, state_);
    midiOut_.suppressNextDiff();
    uncatchPatchMidiCcs();
    clearAutoPatchHistory();
    if (snapshots_.activeSlot() != prevSlot) {
        settingsDirty_ = true;
    }
    livePatchDirty_ = true;
    hud_.snapshotToast = SnapshotToastKind::None;
    hud_.snapshotToastSlot = snapshots_.activeSlot();
    snapshots_.syncHud(hud_);
    evaluateCombinedKeybed();
    wakeSynthCcHud(HudMode::SnapshotSlot, KnobBankMode::None, snapshots_.activeSlot(),
                   kNoFocusedKnob);
    return true;
}

void RuidoController::wakeMidiPunchHud(KeyPunchKind punch, KnobBankMode bank, uint8_t voiceIdx,
                                       float punchVal, uint8_t knobCol) noexcept {
    if (isMidiHudWakeBlocked()) {
        return;
    }
    hud_.activePunch = punch;
    hud_.activePunchVoice = static_cast<uint8_t>(voiceIdx & 3u);
    hud_.activePunchValue = punchVal;
    savedMidiPunchKind_ = punch;
    savedMidiPunchVoice_ = hud_.activePunchVoice;
    savedMidiPunchVal_ = punchVal;
    midiPunchToastHold_ = true;
    wakeSynthCcHud(HudMode::KeyboardPlay, bank, voiceIdx, knobCol);
    midiPunchToastHold_ = true;
}

void RuidoController::wakeMidiNoteEngineCcHud(uint8_t statusByte, uint8_t cc,
                                              uint8_t val7) noexcept {
    const uint8_t ch = static_cast<uint8_t>(statusByte & 0x0Fu);
    constexpr float kInv127 = 1.0f / 127.0f;
    if (cc == 73u) {
        const float sweep01 = static_cast<float>(val7 & 0x7Fu) * kInv127;
        wakeMidiPunchHud(KeyPunchKind::HighPass, KnobBankMode::GlobalFilter, 0u,
                         evalGlobalFilterEdgeHz(true, sweep01), 0u);
        macroAdjustHoldQ8_ = 255u;
        recordMidiCcAdjust(KnobBankMode::GlobalFilter, 0u);
        syncActiveAdjustMask();
    } else if (cc == 74u) {
        const float drop01 = static_cast<float>(127u - (val7 & 0x7Fu)) * kInv127;
        wakeMidiPunchHud(KeyPunchKind::DubLpfDrop, KnobBankMode::GlobalFilter, 0u,
                         evalGlobalFilterEdgeHz(false, drop01), 2u);
        macroAdjustHoldQ8_ = 255u;
        recordMidiCcAdjust(KnobBankMode::GlobalFilter, 2u);
        syncActiveAdjustMask();
    } else if (cc == 71u) {
        wakeMidiPunchHud(KeyPunchKind::FilterScream, KnobBankMode::GlobalFilter, 0u,
                         static_cast<float>(val7) * kInv127, kNoFocusedKnob);
        macroAdjustHoldQ8_ = 255u;
        syncActiveAdjustMask();
    } else if (cc == 72u && hud_.config.midiNoteMode != MidiNoteMode::ClockOnly) {
        wakeSynthCcHud(HudMode::MidiSeq, KnobBankMode::MidiSeq, hud_.focusedVoice, 0u);
    } else if (cc == 1u && hud_.config.midiNoteMode != MidiNoteMode::ClockOnly) {
        if (!hud_.fxPageOpen) {
            uint8_t v = hud_.focusedVoice;
            if (hud_.config.midiNoteMode == MidiNoteMode::FourChGate) {
                const uint8_t baseCh =
                    (hud_.config.midiChannel >= 1u && hud_.config.midiChannel <= 16u)
                        ? static_cast<uint8_t>(hud_.config.midiChannel - 1u)
                        : 0u;
                v = static_cast<uint8_t>((ch + 16u - baseCh) & 3u);
            }
            wakeMidiPunchHud(KeyPunchKind::VoiceFormant, KnobBankMode::VoiceFilter, v,
                             static_cast<float>(val7) * kInv127, kNoFocusedKnob);
            macroAdjustHoldQ8_ = 255u;
            syncActiveAdjustMask();
        }
    }
}

void RuidoController::recordMidiCcAdjust(KnobBankMode bank, uint8_t knobCol) noexcept {
    if (knobCol >= kNumOscillators) {
        return;
    }
    if (bank == KnobBankMode::VoiceFilter || bank == KnobBankMode::GlobalFilter) {
        const size_t opp = (knobCol < 2u) ? 2u : 0u;
        midiCcAdjustHoldQ8_[opp] = midiCcAdjustHoldQ8_[opp + 1u] = 0u;
    }
    midiCcAdjustHoldQ8_[knobCol] = 255u;
    syncActiveAdjustMask();
}

void RuidoController::syncActiveAdjustMask() noexcept {
    uint8_t mask = 0u;
    if (hud_.mode != HudMode::None && !hud_.shiftHeld && !hud_.saveArmed) {
        for (uint8_t k = 0u; k < kNumOscillators; ++k) {
            if (midiCcAdjustHoldQ8_[k] > 0u || hud_.pickupAlphaQ8[k] > 0u) {
                mask |= static_cast<uint8_t>(1u << k);
            }
        }
        if (hud_.mode == HudMode::KeyboardPlay &&
            (macroAdjustHoldQ8_ > 0u || hud_.pickupAlphaQ8[4] > 0u)) {
            switch (hud_.activePunch) {
            case KeyPunchKind::OverloadSurge:
            case KeyPunchKind::PolySpread:
            case KeyPunchKind::RhythmPingPong:
                mask |= 0x0Fu;
                break;
            case KeyPunchKind::VoiceDuty:
                mask |= static_cast<uint8_t>(1u << (hud_.activePunchVoice & 3u));
                break;
            case KeyPunchKind::HighPass:
                mask |= 0x01u;
                break;
            case KeyPunchKind::DubLpfDrop:
            case KeyPunchKind::RhythmPluck:
                mask |= 0x04u;
                break;
            case KeyPunchKind::VoiceFormant:
            case KeyPunchKind::FilterScream:
            case KeyPunchKind::FeedbackRoar:
                mask |= 0x05u;
                break;
            default:
                break;
            }
        }
    }
    hud_.activeAdjustMask = static_cast<uint8_t>(mask & 0x0Fu);
}

} // namespace ruido
