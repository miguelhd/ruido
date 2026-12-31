#include "core/DspMath.h"
#include "core/EncoderMath.h"
#include "core/HudEnvelope.h"
#include "core/RuidoController.h"
#include "core/VoiceCircuit.h"

namespace ruido {

namespace {

inline float midiCcFilterCutoffHz(uint8_t val7) noexcept {
    if (val7 == 0u) {
        return kFilterCutoffMinHz;
    }
    if (val7 >= 127u) {
        return kFilterCutoffMaxHz;
    }
    constexpr float kSpanOct = cxLog2Pos(kFilterCutoffMaxHz / kFilterCutoffMinHz);
    const float u = static_cast<float>(val7) * (1.0f / 127.0f);
    return clampf(kFilterCutoffMinHz * fastExp2(u * kSpanOct), kFilterCutoffMinHz,
                  kFilterCutoffMaxHz);
}

inline float midiCcLfoRateHz(uint8_t val7) noexcept {
    if (val7 == 0u) {
        return kLfoFreqMinHz;
    }
    if (val7 >= 127u) {
        return kLfoFreqMaxHz;
    }
    constexpr float kSpanOct = cxLog2Pos(kLfoFreqMaxHz / kLfoFreqMinHz);
    const float u = static_cast<float>(val7) * (1.0f / 127.0f);
    return clampf(kLfoFreqMinHz * fastExp2(u * kSpanOct), kLfoFreqMinHz, kLfoFreqMaxHz);
}

inline float midiCcBipolar64(uint8_t val7) noexcept {
    if (val7 == 64u) {
        return 0.0f;
    }
    const int32_t d = static_cast<int32_t>(val7 & 0x7Fu) - 64;
    const float scale = (d < 0) ? (1.0f / 64.0f) : (1.0f / 63.0f);
    return clampf(static_cast<float>(d) * scale, -1.0f, 1.0f);
}

} // namespace

bool RuidoController::handleSynthMidiCc(uint8_t cc, uint8_t value) noexcept {
    const uint8_t val = static_cast<uint8_t>(value & 0x7Fu);
    constexpr float kInv127 = 1.0f / 127.0f;

    // 1. Continuous circular Scene Morph (`CC 87`)
    if (cc == 87u) {
        if (!tryPickupMidiCc(87u, val, encodeDisplayedSynthCcTarget7(87u, val))) {
            wakeUncaughtSynthCcHud(87u);
            return false;
        }
        const uint8_t prevSlot = snapshots_.activeSlot();
        const bool changed =
            snapshots_.morphToNormalized01(static_cast<float>(val) * kInv127, state_);
        if (changed) {
            midiOut_.suppressNextDiff();
            uncatchPatchMidiCcs(87);
            clearAutoPatchHistory();
            if (snapshots_.activeSlot() != prevSlot) {
                settingsDirty_ = true;
            }
            livePatchDirty_ = true;
            hud_.snapshotToast = SnapshotToastKind::None;
            hud_.snapshotToastSlot = snapshots_.activeSlot();
            snapshots_.syncHud(hud_);
            evaluateCombinedKeybed();
        }
        wakeSynthCcHud(HudMode::SnapshotSlot, KnobBankMode::None, snapshots_.activeSlot(),
                       kNoFocusedKnob);
        return changed;
    }

    // 2. Direct stored Synthesis Patch Parameters (collision-safe MIDI 1.0 map; saveable to Scenes)
    if (cc >= 28u && cc <= 31u && state_.global.monoCollapse) {
        const uint8_t v = static_cast<uint8_t>(cc - 28u);
        wakeSynthCcHud(HudMode::Panning, KnobBankMode::Panning, v, v);
        return false;
    }
    const bool isPatchCc = (cc >= 12u && cc <= 31u) || (cc >= 33u && cc <= 36u) ||
                           (cc >= 39u && cc <= 58u) || cc == 70u || (cc >= 102u && cc <= 117u);
    if (!isPatchCc) {
        return false;
    }
    if (!tryPickupMidiCc(cc, val, encodeDisplayedSynthCcTarget7(cc, val))) {
        wakeUncaughtSynthCcHud(cc);
        return false;
    }

    HudMode wakeMode = HudMode::None;
    KnobBankMode wakeBank = KnobBankMode::None;
    uint8_t wakeVoice = hud_.focusedVoice;
    uint8_t wakeCol = kNoFocusedKnob;
    bool reevalKeyboard = false;

    if (cc >= 12u && cc <= 15u) {
        const uint8_t v = static_cast<uint8_t>(cc - 12u);
        VoiceParams& vp = state_.voices[v];
        checkpointAutoPatchBeforeManualEdit();
        if (val == 0u) {
            vp.amplitude = 0.0f;
            const bool lfoAmp = (vp.lfoTarget == LfoTarget::Amplitude && vp.lfoDepth > 1.0e-4f) ||
                                (vp.lfoBTarget == LfoTarget::Amplitude && vp.lfoBDepth > 1.0e-4f);
            if (!lfoAmp) {
                vp.muted = true;
            }
        } else {
            if (keyboard_.unmuteLatchedVoice(v)) {
                reevalKeyboard = true;
            }
            vp.muted = false;
            vp.amplitude = static_cast<float>(val) * kInv127;
        }
        wakeMode = HudMode::Amplitude;
        wakeBank = KnobBankMode::Amplitude;
        wakeVoice = v;
        wakeCol = v;
    } else if (cc >= 16u && cc <= 19u) {
        const uint8_t v = static_cast<uint8_t>(cc - 16u);
        VoiceParams& vp = state_.voices[v];
        checkpointAutoPatchBeforeManualEdit();
        if (absf(vp.frequencyHz - midiLastSetHz_[v]) > 1.0e-3f) {
            midiFineSemis_[v] = 0.0f;
        }
        const float coarseSemi = static_cast<float>(static_cast<int32_t>(val) - 69);
        midiPitchAnchorHz_[v] = clampf(440.0f * fastExp2(coarseSemi * (1.0f / 12.0f)),
                                       kAudioFreqMinHz, kAudioFreqMaxHz);
        const float hz =
            clampf(midiPitchAnchorHz_[v] * fastExp2(midiFineSemis_[v] * (1.0f / 12.0f)),
                   kAudioFreqMinHz, kAudioFreqMaxHz);
        vp.frequencyHz = hz;
        midiLastSetHz_[v] = hz;
        const size_t octSlot = static_cast<size_t>(55u + v);
        midiCcCaughtMask_[octSlot >> 5u] &= ~(1u << (octSlot & 31u));
        midiCcLastWiper_[octSlot] = 0xFFu;
        midiCcGhostHoldQ8_[octSlot] = 0u;
        midiCcCatchCondenseQ8_[octSlot] = 0u;
        midiCcIdle10ms_[octSlot] = 0u;
        freqTickAccum_[v] = 0;
        wakeMode = HudMode::VoiceFrequency;
        wakeBank = KnobBankMode::Frequency;
        wakeVoice = v;
        wakeCol = v;
    } else if (cc >= 20u && cc <= 23u) {
        const uint8_t v = static_cast<uint8_t>(cc - 20u);
        VoiceParams& vp = state_.voices[v];
        checkpointAutoPatchBeforeManualEdit();
        if (midiPitchAnchorHz_[v] <= 0.0f || absf(vp.frequencyHz - midiLastSetHz_[v]) > 1.0e-3f) {
            midiPitchAnchorHz_[v] = clampf(vp.frequencyHz, kAudioFreqMinHz, kAudioFreqMaxHz);
        }
        midiFineSemis_[v] = midiCcBipolar64(val);
        const float hz =
            clampf(midiPitchAnchorHz_[v] * fastExp2(midiFineSemis_[v] * (1.0f / 12.0f)),
                   kAudioFreqMinHz, kAudioFreqMaxHz);
        vp.frequencyHz = hz;
        midiLastSetHz_[v] = hz;
        freqTickAccum_[v] = 0;
        wakeMode = HudMode::VoiceFrequency;
        wakeBank = KnobBankMode::Frequency;
        wakeVoice = v;
        wakeCol = v;
    } else if (cc >= 24u && cc <= 27u) {
        const uint8_t v = static_cast<uint8_t>(cc - 24u);
        checkpointAutoPatchBeforeManualEdit();
        state_.voices[v].pulseWidth =
            (val == 64u) ? 0.50f
                         : clampf(kPulseWidthMin + (kPulseWidthMax - kPulseWidthMin) *
                                                       (static_cast<float>(val) * kInv127),
                                  kPulseWidthMin, kPulseWidthMax);
        wakeMode = HudMode::PulseWidth;
        wakeBank = KnobBankMode::PulseWidth;
        wakeVoice = v;
        wakeCol = v;
    } else if (cc >= 28u && cc <= 31u) {
        const uint8_t v = static_cast<uint8_t>(cc - 28u);
        checkpointAutoPatchBeforeManualEdit();
        state_.voices[v].pan = midiCcBipolar64(val);
        wakeMode = HudMode::Panning;
        wakeBank = KnobBankMode::Panning;
        wakeVoice = v;
        wakeCol = v;
    } else if (cc >= 33u && cc <= 36u) {
        const uint8_t v = static_cast<uint8_t>(cc - 33u);
        checkpointAutoPatchBeforeManualEdit();
        state_.voices[v].drift = static_cast<float>(val) * kInv127;
        wakeMode = HudMode::VoiceDrift;
        wakeBank = KnobBankMode::VoiceDrift;
        wakeVoice = v;
        wakeCol = v;
    } else if (cc >= 39u && cc <= 54u) {
        const uint8_t rel = static_cast<uint8_t>(cc - 39u);
        const uint8_t v = static_cast<uint8_t>(rel & 3u);
        const uint8_t paramCol =
            static_cast<uint8_t>(rel >> 2u); // 0=HPF, 1=HP RES, 2=LPF, 3=LP RES
        VoiceParams& vp = state_.voices[v];
        checkpointAutoPatchBeforeManualEdit();
        if (paramCol == 0u) {
            vp.hpCutoffHz = midiCcFilterCutoffHz(val);
        } else if (paramCol == 1u) {
            vp.hpResonance = static_cast<float>(val) * kInv127;
        } else if (paramCol == 2u) {
            vp.lpCutoffHz = midiCcFilterCutoffHz(val);
        } else {
            vp.lpResonance = static_cast<float>(val) * kInv127;
        }
        hud_.fxVoiceFocus = v;
        wakeMode = HudMode::VoiceFilter;
        wakeBank = KnobBankMode::VoiceFilter;
        wakeVoice = v;
        wakeCol = paramCol;
    } else if (cc >= 55u && cc <= 58u) {
        const uint8_t v = static_cast<uint8_t>(cc - 55u);
        VoiceParams& vp = state_.voices[v];
        float mantHz = kMidiOctCenterMidHz;
        (void)extractMidiFixedOctave9(vp.frequencyHz, mantHz);
        const int8_t nextOct = decodeMidiOctaveShift9(val);
        const float nextHz = clampf(mantHz * fastExp2(static_cast<float>(nextOct)), kAudioFreqMinHz,
                                    kAudioFreqMaxHz);
        if (absf(nextHz - vp.frequencyHz) > 1.0e-3f) {
            checkpointAutoPatchBeforeManualEdit();
            if (midiPitchAnchorHz_[v] > 0.0f &&
                absf(vp.frequencyHz - midiLastSetHz_[v]) <= 1.0e-3f && vp.frequencyHz > 0.0f) {
                midiPitchAnchorHz_[v] = clampf(midiPitchAnchorHz_[v] * (nextHz / vp.frequencyHz),
                                               kAudioFreqMinHz, kAudioFreqMaxHz);
            } else {
                midiPitchAnchorHz_[v] = 0.0f;
                midiFineSemis_[v] = 0.0f;
            }
            vp.frequencyHz = nextHz;
            midiLastSetHz_[v] = nextHz;
            freqTickAccum_[v] = 0;
        }
        wakeMode = HudMode::VoiceFrequency;
        wakeBank = KnobBankMode::Frequency;
        wakeVoice = v;
        wakeCol = v;
    } else if (cc == 70u) {
        checkpointAutoPatchBeforeManualEdit();
        state_.global.circuitCoupling = static_cast<float>(val) * kInv127;
        wakeMode = HudMode::RailCoupling;
        wakeBank = KnobBankMode::None;
        wakeVoice = hud_.focusedVoice;
        wakeCol = kNoFocusedKnob;
    } else if (cc >= 102u && cc <= 117u) {
        const uint8_t rel = static_cast<uint8_t>(cc - 102u);
        const uint8_t v = static_cast<uint8_t>(rel & 3u);
        const uint8_t grp = static_cast<uint8_t>(rel >> 2u); // 0=Rate, 1=Depth, 2=Shape, 3=Target
        VoiceParams& vp = state_.voices[v];
        uint8_t hudCol = 2u;
        if (grp == 0u) {
            checkpointAutoPatchBeforeManualEdit();
            lfoSlotRateHzRef(vp, 0u) = midiCcLfoRateHz(val);
            lfoRateTickAccum_ = 0;
            hudCol = 2u;
        } else if (grp == 1u) {
            checkpointAutoPatchBeforeManualEdit();
            lfoSlotDepthRef(vp, 0u) = static_cast<float>(val) * kInv127;
            hudCol = 3u;
        } else if (grp == 2u) {
            checkpointAutoPatchBeforeManualEdit();
            lfoSlotShapeRef(vp, 0u) = static_cast<float>(val) * kInv127;
            hudCol = 1u;
        } else {
            const LfoTarget nextTgt = decodeMidiLfoTarget(val, false);
            if (lfoSlotTarget(vp, 0u) != nextTgt) {
                checkpointAutoPatchBeforeManualEdit();
                lfoSlotTargetRef(vp, 0u) = nextTgt;
            }
            hudCol = 0u;
        }
        hud_.lfoVoiceFocus = static_cast<uint8_t>(v * 2u);
        wakeMode = HudMode::VoiceLfo;
        wakeBank = KnobBankMode::Lfo;
        wakeVoice = v;
        wakeCol = hudCol;
    } else {
        return false;
    }

    snapshots_.notifyManualEdit(state_);
    livePatchDirty_ = true;
    snapshots_.syncHud(hud_);
    if (reevalKeyboard || keyboard_.anyKeyHeld() || midiKeybed_.anyNoteHeld() ||
        looper_.hasLoop()) {
        evaluateCombinedKeybed();
    }
    wakeSynthCcHud(wakeMode, wakeBank, wakeVoice, wakeCol);
    recordMidiCcAdjust(wakeBank, wakeCol);
    return true;
}

bool RuidoController::handleMidiLfoBCc(uint8_t cc, uint8_t value) noexcept {
    if (cc < MidiKeybedEngine::kLfoBCcBase || cc > MidiKeybedEngine::kLfoBCcEnd) {
        return false;
    }
    const uint8_t val = static_cast<uint8_t>(value & 0x7Fu);
    constexpr float kInv127 = 1.0f / 127.0f;
    const size_t slot = 128u + static_cast<size_t>(cc - MidiKeybedEngine::kLfoBCcBase);
    if (!tryPickupMidiCc(slot, val, encodeDisplayedSynthCcTarget7(slot, val))) {
        wakeUncaughtSynthCcHud(slot);
        return false;
    }

    const uint8_t rel = static_cast<uint8_t>(cc - MidiKeybedEngine::kLfoBCcBase);
    const uint8_t v = static_cast<uint8_t>(rel & 3u);
    const uint8_t grp = static_cast<uint8_t>(rel >> 2u); // 0=Rate, 1=Depth, 2=Shape, 3=Target
    VoiceParams& vp = state_.voices[v];
    uint8_t hudCol = 2u;
    if (grp == 0u) {
        checkpointAutoPatchBeforeManualEdit();
        lfoSlotRateHzRef(vp, 1u) = midiCcLfoRateHz(val);
        lfoRateTickAccum_ = 0;
        hudCol = 2u;
    } else if (grp == 1u) {
        checkpointAutoPatchBeforeManualEdit();
        lfoSlotDepthRef(vp, 1u) = static_cast<float>(val) * kInv127;
        hudCol = 3u;
    } else if (grp == 2u) {
        checkpointAutoPatchBeforeManualEdit();
        lfoSlotShapeRef(vp, 1u) = static_cast<float>(val) * kInv127;
        hudCol = 1u;
    } else {
        const LfoTarget nextTgt = decodeMidiLfoTarget(val, true);
        if (lfoSlotTarget(vp, 1u) != nextTgt) {
            checkpointAutoPatchBeforeManualEdit();
            lfoSlotTargetRef(vp, 1u) = nextTgt;
        }
        hudCol = 0u;
    }
    hud_.lfoVoiceFocus = static_cast<uint8_t>(v * 2u + 1u);
    snapshots_.notifyManualEdit(state_);
    livePatchDirty_ = true;
    snapshots_.syncHud(hud_);
    if (keyboard_.anyKeyHeld() || midiKeybed_.anyNoteHeld() || looper_.hasLoop()) {
        evaluateCombinedKeybed();
    }
    wakeSynthCcHud(HudMode::VoiceLfo, KnobBankMode::Lfo, v, hudCol);
    return true;
}

void RuidoController::onMidiRealtime(uint8_t statusByte, float msgTimestampSec) noexcept {
    if (statusByte == 0xF8u || statusByte == 0xFAu || statusByte == 0xFBu || statusByte == 0xFCu) {
        hud_.midiActivitySeen = true;
        midiSilenceSec_ = 0.0f;
    }
    if ((statusByte == 0xFAu || statusByte == 0xFBu || statusByte == 0xFCu) &&
        hud_.config.midiTransport == MidiTransportMode::Off) {
        return;
    }
    (void)midiClock_.onMidiRealtime(statusByte, hud_.config.clockSync, msgTimestampSec);
    if (statusByte == 0xFAu && hud_.config.midiTransport != MidiTransportMode::Off &&
        looper_.isClockSynced()) {
        looper_.realignPhase();
    }
    if (statusByte == 0xFAu || (statusByte == 0xF8u && midiClock_.clockPhase01() < 0.005f)) {
        hud_.midiPulseQ8 = 255u;
    }
    bool dirty = syncClockState();
    if (hud_.config.clockSync == ClockSyncMode::Auto &&
        hud_.config.midiTransport == MidiTransportMode::RunStop) {
        if ((statusByte == 0xFAu || statusByte == 0xFBu) && !state_.global.masterRun) {
            state_.global.masterRun = true;
            if (hud_.capsuleToast == CapsuleToastKind::PressPlay) {
                triggerCapsuleToast(CapsuleToastKind::None);
            }
            triggerHud(HudMode::AudioOutput, hud_.focusedVoice, kNoFocusedKnob);
            dirty = true;
        } else if (statusByte == 0xFCu && state_.global.masterRun) {
            state_.global.masterRun = false;
            midiPressPlayQuietSec_ = 0.0f;
            midiPressPlayArmed_ = false;
            triggerHud(HudMode::AudioOutput, hud_.focusedVoice, kNoFocusedKnob);
            dirty = true;
        }
    }
    if (dirty) {
        publishState();
    }
}

void RuidoController::onMidiMessage(uint8_t statusByte, uint8_t data1, uint8_t data2) noexcept {
    if (statusByte < 0x80u || statusByte >= 0xF0u) {
        return;
    }
    const uint8_t type = static_cast<uint8_t>(statusByte & 0xF0u);
    const uint8_t d1 = static_cast<uint8_t>(data1 & 0x7Fu);
    const uint8_t d2 = static_cast<uint8_t>(data2 & 0x7Fu);

    hud_.midiActivitySeen = true;
    midiSilenceSec_ = 0.0f;
    hud_.midiPulseQ8 = 255u;

    // 1. Dedicated Performance Macro Channel (`Macro Channel`, default CH 16):
    //    Handles pad console Notes 12..35, 8x8 Grid A Notes 36..99 + Aftertouch, macro CCs 36..99,
    //    and LFO B CCs 102..117 without colliding with `OMNI` melodic notes.
    const bool onKeybedCh = isMidiKeybedChannel(hud_.config.midiKeybedChannel, statusByte);
    const bool exclusiveKeybedCc =
        onKeybedCh && (hud_.config.midiChannel != hud_.config.midiKeybedChannel);
    if (onKeybedCh &&
        (type == 0x80u || type == 0x90u || type == 0xA0u || type == 0xD0u ||
         (type == 0xB0u &&
          (exclusiveKeybedCc ||
           (d1 >= MidiKeybedEngine::kGridNoteBase && d1 <= MidiKeybedEngine::kGridNoteEnd) ||
           (d1 >= MidiKeybedEngine::kLfoBCcBase && d1 <= MidiKeybedEngine::kLfoBCcEnd) ||
           d1 == 120u || d1 == 121u || d1 == 123u)))) {
        if (type == 0xB0u) {
            if (d1 == 121u) {
                triggerFxMorphReset();
                return;
            }
            if (d1 >= MidiKeybedEngine::kGridNoteBase && d1 <= MidiKeybedEngine::kGridNoteEnd) {
                midiOut_.notifyIncomingKeybedCc(d1, d2);
                if (handleMidiKeybedMacroCc(d1, d2)) {
                    publishState();
                }
                return;
            }
            if (d1 >= MidiKeybedEngine::kLfoBCcBase && d1 <= MidiKeybedEngine::kLfoBCcEnd) {
                midiOut_.notifyIncomingKeybedCc(d1, d2);
                if (handleMidiLfoBCc(d1, d2)) {
                    publishState();
                }
                return;
            }
            if (d1 != 120u && d1 != 123u) {
                return;
            }
            releaseAllMidiConsoleSwitches();
        } else if ((type == 0x80u || type == 0x90u) && d1 >= MidiKeybedEngine::kFirstConsoleNote &&
                   d1 <= MidiKeybedEngine::kLastConsoleNote) {
            const bool noteHigh = (type == 0x90u && d2 > 0u);
            (void)handleMidiConsoleSwitch(
                static_cast<uint8_t>(d1 - MidiKeybedEngine::kFirstConsoleNote), false, noteHigh);
            return;
        }

        int8_t saveSlot = -1;
        bool newExprPress = false;
        const uint8_t prevFxFocus = hud_.fxVoiceFocus;
        const uint8_t prevLfoFocus = hud_.lfoVoiceFocus;
        const bool kbChanged = midiKeybed_.onMidiMessage(statusByte, d1, d2, hud_.saveArmed,
                                                         keyboard_, saveSlot, newExprPress);
        if (saveSlot >= 0) {
            const auto wIdx = static_cast<uint8_t>(kSceneWhiteKeyBase + saveSlot);
            (void)tryInterceptSnapSaveKey(wIdx, true);
            (void)tryInterceptSnapSaveKey(wIdx, false);
            return;
        }
        if (kbChanged) {
            const bool isNoteOn = (type == 0x90u && d2 > 0u);
            if (isNoteOn && !isMidiHudWakeBlocked() &&
                !(hud_.selPageOpen && keyboard_.anyKeyHeld())) {
                beginMidiPeekIfOpen();
                hud_.fxVoiceFocus = prevFxFocus;
                hud_.lfoVoiceFocus = prevLfoFocus;
            }
            if (newExprPress && !state_.global.masterRun) {
                midiPressPlayQuietSec_ = 0.0f;
                if (midiPressPlayArmed_ && !keyboard_.isShiftHeld() && !hud_.saveArmed) {
                    midiPressPlayArmed_ = false;
                    triggerCapsuleToast(CapsuleToastKind::PressPlay);
                }
            }
            applyKeyboardPerformanceChange();
            if (isNoteOn && !isMidiHudWakeBlocked() && d1 >= MidiKeybedEngine::kSceneNoteBase &&
                d1 < MidiKeybedEngine::kSceneNoteBase + kNumSnapshots) {
                wakeSynthCcHud(HudMode::SnapshotSlot, KnobBankMode::None,
                               static_cast<uint8_t>(d1 - MidiKeybedEngine::kSceneNoteBase),
                               kNoFocusedKnob);
            }
        }
        if (type != 0xB0u || exclusiveKeybedCc) {
            return;
        }
    }

    // 2. Main Synth Channel (`Main Channel`: `OMNI` or exact `CH 1..16`):
    //    Program Change 0..3, collision-safe Switch CCs, and Patch CCs across all SEQ modes.
    bool needsPublish = false;
    if (ruido::acceptsMidiChannel(hud_.config.midiChannel, statusByte)) {
        if (type == 0xC0u) {
            if (handleSynthProgramChange(d1)) {
                publishState();
            }
            return;
        }
        if (type == 0xB0u) {
            if (d1 == 121u) {
                triggerFxMorphReset();
                return;
            }
            if (d1 == 120u || d1 == 123u) {
                releaseAllMidiConsoleSwitches();
            } else {
                const int8_t swIdx = findMidiConsoleSwitchByCc(d1);
                midiOut_.notifyIncomingCc(d1, d2);
                if (swIdx >= 0) {
                    (void)handleMidiConsoleSwitch(static_cast<uint8_t>(swIdx), true, d2 >= 64u);
                    return;
                }
                if (handleSynthMidiCc(d1, d2)) {
                    needsPublish = true;
                }
            }
        }
    }

    // 3. Melodic MIDI Notes, Aftertouch, Pitch Bend, and standard CC 1 / 64 / 71-74 overlays
    if (type == 0xB0u && d1 >= 71u && d1 <= 74u &&
        ruido::acceptsMidiChannel(hud_.config.midiChannel, statusByte) &&
        !checkOverlayMidiCcPickup(statusByte, d1, d2)) {
        if (needsPublish) {
            publishState();
        }
        return;
    }
    if (midiNotes_.onMidiMessage(statusByte, d1, d2)) {
        if (type == 0x90u && d2 > 0u && !state_.global.masterRun) {
            midiPressPlayQuietSec_ = 0.0f;
            if (midiPressPlayArmed_ && !keyboard_.isShiftHeld() && !hud_.saveArmed) {
                midiPressPlayArmed_ = false;
                triggerCapsuleToast(CapsuleToastKind::PressPlay);
            }
        } else if (type == 0xB0u) {
            wakeMidiNoteEngineCcHud(statusByte, d1, d2);
        }
        needsPublish = true;
    }
    if (needsPublish) {
        publishState();
    }
}

} // namespace ruido
