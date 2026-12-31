#include "core/DspMath.h"
#include "core/EncoderMath.h"
#include "core/FilterModMath.h"
#include "core/HudEnvelope.h"
#include "core/MidiOutEngine.h"
#include "core/RuidoController.h"
#include "core/VoiceCircuit.h"

namespace ruido {

namespace {

inline uint8_t inverseMasterHpfWiper7(float hz) noexcept {
    if (hz <= kFilterCutoffMinHz + 0.05f) {
        return 0u;
    }
    constexpr float kFeatherEnd = 0.06f;
    constexpr float kFeatherSpanOct = cxLog2Pos(10.0f) + 7.32f * kFeatherEnd;
    const float featherHz = kFilterCutoffMinHz * fastExp2(kFeatherSpanOct);
    float s = 0.0f;
    if (hz < featherHz) {
        s = kFeatherEnd *
            clampf((fastLog2(hz) - cxLog2Pos(kFilterCutoffMinHz)) * (1.0f / kFeatherSpanOct), 0.0f,
                   1.0f);
    } else {
        s = clampf((fastLog2(hz) - cxLog2Pos(20.0f)) * (1.0f / 7.32f), kFeatherEnd, 1.0f);
    }
    return encodeMidiUnit7(s);
}

inline uint8_t inverseDubLpfWiper7(float hz) noexcept {
    if (hz >= kFilterCutoffMaxHz - 25.0f) {
        return 127u;
    }
    const float drop01 = clampf(
        (cxLog2Pos(28000.0f) - fastLog2(clampf(hz, 31.38f, 28000.0f))) * (1.0f / 9.8f), 0.0f, 1.0f);
    return encodeMidiUnit7(1.0f - drop01);
}

} // namespace

void RuidoController::resetMidiControlState() noexcept {
    midiKeybed_.reset();
    midiOut_.reset();
    clearMidiPeekState();
    fxReset_ = {};
    midiPitchAnchorHz_.fill(0.0f);
    midiFineSemis_.fill(0.0f);
    midiLastSetHz_.fill(0.0f);
    midiCcLastWiper_.fill(0xFFu);
    midiCcGhostHoldQ8_.fill(0u);
    midiCcCatchCondenseQ8_.fill(0u);
    midiCcIdle10ms_.fill(0u);
    midiCcCaughtMask_.fill(0u);
    keybedCcLastWiper_.fill(0xFFu);
    keybedCcGhostHoldQ8_.fill(0u);
    keybedCcCatchCondenseQ8_.fill(0u);
    keybedCcIdle10ms_.fill(0u);
    keybedCcCaughtMask_ = 0u;
    pickupIdleCarrySec_ = 0.0f;
    activeKeybedPickupIdx_ = 0xFFu;
    midiSwitchCcMask_ = 0u;
    midiSwitchNoteMask_ = 0u;
    midiShiftedMuteSoloMask_ = 0u;
    midiShiftRecArmed_ = false;
    hud_.pickupPos7.fill(0u);
    hud_.pickupAlphaQ8.fill(0u);
    hud_.pickupTightQ8.fill(0u);
    hud_.activeAdjustMask = 0u;
    clearMidiAdjustHolds();
}

void RuidoController::uncatchPatchMidiCcs(int16_t keepSlot) noexcept {
    const auto clearRange = [&](size_t lo, size_t hi) noexcept {
        for (size_t s = lo; s <= hi; ++s) {
            if (static_cast<int16_t>(s) != keepSlot) {
                midiCcCaughtMask_[s >> 5u] &= ~(1u << (s & 31u));
                midiCcLastWiper_[s] = 0xFFu;
                midiCcGhostHoldQ8_[s] = 0u;
                midiCcCatchCondenseQ8_[s] = 0u;
                midiCcIdle10ms_[s] = 0u;
            }
        }
    };
    clearRange(12u, 31u);
    clearRange(33u, 36u);
    clearRange(39u, 58u);
    clearRange(70u, 70u);
    clearRange(87u, 87u);
    clearRange(102u, 117u);
    clearRange(128u, 143u);
    for (size_t v = 0u; v < kNumOscillators; ++v) {
        if (absf(state_.voices[v].frequencyHz - midiLastSetHz_[v]) > 1.0e-3f) {
            midiPitchAnchorHz_[v] = 0.0f;
            midiFineSemis_[v] = 0.0f;
        }
    }
}

void RuidoController::uncatchOverlayMidiCcs() noexcept {
    for (size_t c = 71u; c <= 74u; ++c) {
        midiCcCaughtMask_[c >> 5u] &= ~(1u << (c & 31u));
        midiCcLastWiper_[c] = 0xFFu;
        midiCcGhostHoldQ8_[c] = 0u;
        midiCcCatchCondenseQ8_[c] = 0u;
        midiCcIdle10ms_[c] = 0u;
    }
}

bool RuidoController::tryPickupMidiCc(size_t slot, uint8_t incoming7, uint8_t target7) noexcept {
    if (slot >= kNumMidiPickupSlots) {
        return false;
    }
    const uint8_t in7 = static_cast<uint8_t>(incoming7 & 0x7Fu);
    const uint8_t tgt7 = static_cast<uint8_t>(target7 & 0x7Fu);
    uint8_t prev = midiCcLastWiper_[slot];
    const bool wasIdle = (midiCcIdle10ms_[slot] >= kIdleRecatch10msThresh);
    midiCcIdle10ms_[slot] = 0u;
    midiCcLastWiper_[slot] = in7;

    // On dual-pole filter graphs, touching one pole (`HPF/HP RES` vs `LPF/LP RES`) smoothly
    // releases any lingering idle ghost hold on the opposite pole.
    if (slot >= 39u && slot <= 54u) {
        const size_t v = (slot - 39u) & 3u;
        const size_t oppBase = (slot >= 47u) ? (39u + v) : (47u + v);
        if (midiCcGhostHoldQ8_[oppBase] > 45u) {
            midiCcGhostHoldQ8_[oppBase] = 45u;
        }
        if (midiCcGhostHoldQ8_[oppBase + 4u] > 45u) {
            midiCcGhostHoldQ8_[oppBase + 4u] = 45u;
        }
    } else if (slot == 73u && midiCcGhostHoldQ8_[74u] > 45u) {
        midiCcGhostHoldQ8_[74u] = 45u;
    } else if (slot == 74u && midiCcGhostHoldQ8_[73u] > 45u) {
        midiCcGhostHoldQ8_[73u] = 45u;
    }

    const uint32_t bit = (1u << (slot & 31u));
    if (hud_.config.midiCcMode == MidiCcMode::Jump) {
        midiCcCaughtMask_[slot >> 5u] |= bit;
        midiCcGhostHoldQ8_[slot] = 0u;
        return true;
    }
    const int32_t gap = (prev != 0xFFu) ? ((in7 >= prev) ? static_cast<int32_t>(in7 - prev)
                                                         : static_cast<int32_t>(prev - in7))
                                        : 0;
    if (prev != 0xFFu && wasIdle && gap > kIdleRecatchWiperGap) {
        midiCcCaughtMask_[slot >> 5u] &= ~bit;
        prev = 0xFFu;
    } else if ((midiCcCaughtMask_[slot >> 5u] & bit) != 0u) {
        midiCcGhostHoldQ8_[slot] = 0u;
        return true;
    }

    const int32_t diff = static_cast<int32_t>(in7) - static_cast<int32_t>(tgt7);
    const bool nearMatch = (diff >= -2 && diff <= 2);
    const bool crossed =
        (prev != 0xFFu) && ((prev <= tgt7 && in7 >= tgt7) || (prev >= tgt7 && in7 <= tgt7));
    const bool octZoneMatch = (slot >= 55u && slot <= 58u) &&
                              (decodeMidiOctaveShift9(in7) ==
                               encodeMidiFixedOctaveIndex9(state_.voices[slot - 55u].frequencyHz));
    if (nearMatch || crossed || octZoneMatch) {
        midiCcCaughtMask_[slot >> 5u] |= bit;
        midiCcGhostHoldQ8_[slot] = 0u;
        if (prev != 0xFFu) {
            midiCcCatchCondenseQ8_[slot] = 255u;
        }
        return true;
    }
    midiCcGhostHoldQ8_[slot] = 255u;
    midiCcCatchCondenseQ8_[slot] = 0u;
    return false;
}

uint8_t RuidoController::encodeLiveSynthCcTarget7(size_t slot) const noexcept {
    if (slot >= 12u && slot <= 15u) {
        const size_t v = slot - 12u;
        const VoiceParams& vp = state_.voices[v];
        const uint8_t vBit = static_cast<uint8_t>(1u << v);
        const bool cut = vp.muted || ((state_.keyMod.muteMask & vBit) != 0u) ||
                         (state_.keyMod.soloMask != 0u && ((state_.keyMod.soloMask & vBit) == 0u));
        return cut ? 0u : encodeMidiUnit7(vp.amplitude);
    }
    if (slot >= 16u && slot <= 23u) {
        const size_t v = (slot - 16u) & 3u;
        uint8_t coarse7 = 60u;
        uint8_t fine7 = 64u;
        encodeMidiPitchCoarseFine7(state_.voices[v].frequencyHz, midiPitchAnchorHz_[v],
                                   midiFineSemis_[v], coarse7, fine7);
        return (slot < 20u) ? coarse7 : fine7;
    }
    if (slot >= 24u && slot <= 27u) {
        return encodeMidiDuty7(state_.voices[slot - 24u].pulseWidth);
    }
    if (slot >= 28u && slot <= 31u) {
        return encodeMidiBipolar7(state_.voices[slot - 28u].pan);
    }
    if (slot >= 33u && slot <= 36u) {
        return encodeMidiUnit7(state_.voices[slot - 33u].drift);
    }
    if (slot >= 39u && slot <= 54u) {
        const size_t rel = slot - 39u;
        const VoiceParams& vp = state_.voices[rel & 3u];
        const size_t col = rel >> 2u;
        return (col == 0u)   ? encodeMidiCutoff7(vp.hpCutoffHz)
               : (col == 1u) ? encodeMidiUnit7(vp.hpResonance)
               : (col == 2u) ? encodeMidiCutoff7(vp.lpCutoffHz)
                             : encodeMidiUnit7(vp.lpResonance);
    }
    if (slot >= 55u && slot <= 58u) {
        return encodeMidiOctaveShift7(
            encodeMidiFixedOctaveIndex9(state_.voices[slot - 55u].frequencyHz));
    }
    if (slot == 70u) {
        return encodeMidiUnit7(state_.global.circuitCoupling);
    }
    if (slot == 87u) {
        return encodeMidiUnit7(hud_.snapshotLoopPhase * 0.25f);
    }
    if ((slot >= 102u && slot <= 117u) || (slot >= 128u && slot <= 143u)) {
        const bool isSubB = (slot >= 128u);
        const size_t rel = slot - (isSubB ? 128u : 102u);
        const VoiceParams& vp = state_.voices[rel & 3u];
        const size_t grp = rel >> 2u;
        if (grp == 0u) {
            return encodeMidiLfoRate7(isSubB ? vp.lfoBRateHz : vp.lfoRateHz);
        }
        if (grp == 1u) {
            return encodeMidiUnit7(isSubB ? vp.lfoBDepth : vp.lfoDepth);
        }
        if (grp == 2u) {
            return encodeMidiUnit7(isSubB ? vp.lfoBShape : vp.lfoShape);
        }
        return encodeMidiLfoTarget7(isSubB ? vp.lfoBTarget : vp.lfoTarget, isSubB);
    }
    return 0u;
}

float RuidoController::evalGlobalFilterEdgeHz(bool isHpf, float overlay01) const noexcept {
    const auto liveLfo = [&](size_t bankIdx) noexcept {
        return static_cast<float>(liveLfoQ7_[bankIdx & 7u]) * (1.0f / 127.0f);
    };
    FilterMacroContext macros = FilterMacroContext::fromControl(state_);
    if (overlay01 >= 0.0f) {
        const float ov = clampf(overlay01, 0.0f, 1.0f);
        if (isHpf) {
            macros.masterHpfSweep =
                (state_.keyMod.masterHpfSweep > ov) ? state_.keyMod.masterHpfSweep : ov;
        } else {
            macros.dubLpfDrop = (state_.keyMod.dubLpfDrop > ov) ? state_.keyMod.dubLpfDrop : ov;
        }
    }
    float bestHz = isHpf ? kFilterCutoffMaxHz : kFilterCutoffMinHz;
    for (size_t i = 0u; i < kNumOscillators; ++i) {
        const float midiMod = clampf(state_.midi.voiceFilterMod[i], 0.0f, 1.0f);
        const float effPress =
            (state_.voicePressure[i] > midiMod) ? state_.voicePressure[i] : midiMod;
        const ModulatedFilterParams mod =
            computeLiveVoiceFilter(state_.voices[i], effPress, liveLfo(lfoBankIndex(i, 0u)),
                                   liveLfo(lfoBankIndex(i, 1u)), macros);
        if (isHpf ? (mod.hpCutoffHz < bestHz) : (mod.lpCutoffHz > bestHz)) {
            bestHz = isHpf ? mod.hpCutoffHz : mod.lpCutoffHz;
        }
    }
    return clampf(bestHz, kFilterCutoffMinHz, kFilterCutoffMaxHz);
}

uint8_t RuidoController::encodeDisplayedSynthCcTarget7(size_t slot,
                                                       uint8_t incoming7) const noexcept {
    const auto liveLfo = [&](size_t bankIdx) noexcept {
        return static_cast<float>(liveLfoQ7_[bankIdx & 7u]) * (1.0f / 127.0f);
    };
    if (slot >= 12u && slot <= 15u) {
        const size_t v = slot - 12u;
        return encodeMidiUnit7(evaluateLiveOscAmplitude(state_, v, liveLfo(lfoBankIndex(v, 0u)),
                                                        liveLfo(lfoBankIndex(v, 1u)),
                                                        liveStutterMask_));
    }
    if (slot >= 24u && slot <= 27u) {
        const size_t v = slot - 24u;
        return encodeMidiDuty7(computeLiveVoicePulseWidth(
            state_.voices[v], liveLfo(lfoBankIndex(v, 0u)), liveLfo(lfoBankIndex(v, 1u)),
            state_.keyMod.voicePwDelta[v]));
    }
    if (slot >= 28u && slot <= 31u) {
        const size_t v = slot - 28u;
        return encodeMidiBipolar7(
            applySpatialFocusPan(computeLiveVoicePan(state_.voices[v], liveLfo(lfoBankIndex(v, 0u)),
                                                     liveLfo(lfoBankIndex(v, 1u))),
                                 v, state_.global.monoCollapse, state_.keyMod.spatialFocus));
    }
    if (slot >= 39u && slot <= 54u) {
        const size_t rel = slot - 39u;
        const size_t v = rel & 3u;
        const float midiMod = clampf(state_.midi.voiceFilterMod[v], 0.0f, 1.0f);
        const float effPress =
            (state_.voicePressure[v] > midiMod) ? state_.voicePressure[v] : midiMod;
        const ModulatedFilterParams mod = computeLiveVoiceFilter(
            state_.voices[v], effPress, liveLfo(lfoBankIndex(v, 0u)), liveLfo(lfoBankIndex(v, 1u)),
            FilterMacroContext::fromControl(state_));
        const size_t col = rel >> 2u;
        return (col == 0u)   ? encodeMidiCutoff7(mod.hpCutoffHz)
               : (col == 1u) ? encodeMidiUnit7(mod.hpResonance)
               : (col == 2u) ? encodeMidiCutoff7(mod.lpCutoffHz)
                             : encodeMidiUnit7(mod.lpResonance);
    }
    if (slot == 87u) {
        const uint8_t base7 = encodeMidiUnit7(hud_.snapshotLoopPhase * 0.25f);
        if ((base7 <= 3u || base7 >= 124u) && (incoming7 & 0x7Fu) >= 96u) {
            return 127u;
        }
        return (base7 >= 124u) ? 0u : base7;
    }
    return encodeLiveSynthCcTarget7(slot);
}

void RuidoController::wakeUncaughtSynthCcHud(size_t slot) noexcept {
    if (slot >= 12u && slot <= 15u) {
        const auto v = static_cast<uint8_t>(slot - 12u);
        wakeSynthCcHud(HudMode::Amplitude, KnobBankMode::Amplitude, v, v);
        recordMidiCcAdjust(KnobBankMode::Amplitude, v);
    } else if (slot >= 16u && slot <= 23u) {
        const auto v = static_cast<uint8_t>((slot - 16u) & 3u);
        wakeSynthCcHud(HudMode::VoiceFrequency, KnobBankMode::Frequency, v, v);
    } else if (slot >= 24u && slot <= 27u) {
        const auto v = static_cast<uint8_t>(slot - 24u);
        wakeSynthCcHud(HudMode::PulseWidth, KnobBankMode::PulseWidth, v, v);
        recordMidiCcAdjust(KnobBankMode::PulseWidth, v);
    } else if (slot >= 28u && slot <= 31u) {
        const auto v = static_cast<uint8_t>(slot - 28u);
        wakeSynthCcHud(HudMode::Panning, KnobBankMode::Panning, v, v);
        recordMidiCcAdjust(KnobBankMode::Panning, v);
    } else if (slot >= 33u && slot <= 36u) {
        const auto v = static_cast<uint8_t>(slot - 33u);
        wakeSynthCcHud(HudMode::VoiceDrift, KnobBankMode::VoiceDrift, v, v);
    } else if (slot >= 39u && slot <= 54u) {
        const auto rel = static_cast<uint8_t>(slot - 39u);
        const auto v = static_cast<uint8_t>(rel & 3u);
        const auto col = static_cast<uint8_t>(rel >> 2u);
        hud_.fxVoiceFocus = v;
        wakeSynthCcHud(HudMode::VoiceFilter, KnobBankMode::VoiceFilter, v, col);
        recordMidiCcAdjust(KnobBankMode::VoiceFilter, col);
    } else if (slot >= 55u && slot <= 58u) {
        const auto v = static_cast<uint8_t>(slot - 55u);
        wakeSynthCcHud(HudMode::VoiceFrequency, KnobBankMode::Frequency, v, v);
    } else if (slot == 70u) {
        wakeSynthCcHud(HudMode::RailCoupling, KnobBankMode::None, hud_.focusedVoice,
                       kNoFocusedKnob);
    } else if (slot == 87u) {
        wakeSynthCcHud(HudMode::SnapshotSlot, KnobBankMode::None, snapshots_.activeSlot(),
                       kNoFocusedKnob);
    } else if ((slot >= 102u && slot <= 117u) || (slot >= 128u && slot <= 143u)) {
        const bool isSubB = (slot >= 128u);
        const auto rel = static_cast<uint8_t>(slot - (isSubB ? 128u : 102u));
        const auto v = static_cast<uint8_t>(rel & 3u);
        const auto grp = static_cast<uint8_t>(rel >> 2u);
        const uint8_t hudCol = (grp == 0u) ? 2u : ((grp == 1u) ? 3u : ((grp == 2u) ? 1u : 0u));
        hud_.lfoVoiceFocus = static_cast<uint8_t>(v * 2u + (isSubB ? 1u : 0u));
        wakeSynthCcHud(HudMode::VoiceLfo, KnobBankMode::Lfo, v, hudCol);
    }
}

bool RuidoController::checkOverlayMidiCcPickup(uint8_t statusByte, uint8_t cc,
                                               uint8_t val7) noexcept {
    if (cc < 71u || cc > 74u) {
        return true;
    }
    const uint8_t tgt7 =
        (cc == 71u)   ? effectivePerfOverlayCc7(71u)
        : (cc == 72u) ? midiNotes_.baseDecayCc72()
        : (cc == 73u)
            ? inverseMasterHpfWiper7(evalGlobalFilterEdgeHz(
                  true, static_cast<float>(effectivePerfOverlayCc7(73u)) * (1.0f / 127.0f)))
            : inverseDubLpfWiper7(evalGlobalFilterEdgeHz(
                  false, static_cast<float>(effectivePerfOverlayCc7(74u)) * (1.0f / 127.0f)));
    if (tryPickupMidiCc(cc, val7, tgt7)) {
        clearPerfOverlayMorphSlot(cc);
        return true;
    }
    wakeMidiNoteEngineCcHud(statusByte, cc, tgt7);
    return false;
}

void RuidoController::stepMidiPickupHud(float dtSec) noexcept {
    hud_.pickupPos7.fill(0u);
    hud_.pickupAlphaQ8.fill(0u);
    hud_.pickupTightQ8.fill(0u);
    if (dtSec > 0.0f) {
        const uint32_t decG =
            static_cast<uint32_t>(clampf(dtSec * (1.0f / 1.22f), 0.0f, 1.0f) * 255.0f + 0.99f);
        const uint32_t decC =
            static_cast<uint32_t>(clampf(dtSec * (1.0f / 0.110f), 0.0f, 1.0f) * 255.0f + 0.99f);
        pickupIdleCarrySec_ += clampf(dtSec, 0.0f, 2.5f);
        const uint32_t addIdle10ms = static_cast<uint32_t>(pickupIdleCarrySec_ * 100.0f);
        if (addIdle10ms > 0u) {
            pickupIdleCarrySec_ -= static_cast<float>(addIdle10ms) * 0.01f;
            if (pickupIdleCarrySec_ < 0.0f) {
                pickupIdleCarrySec_ = 0.0f;
            }
        }
        for (size_t s = 0u; s < kNumMidiPickupSlots; ++s) {
            midiCcGhostHoldQ8_[s] = (midiCcGhostHoldQ8_[s] > decG)
                                        ? static_cast<uint8_t>(midiCcGhostHoldQ8_[s] - decG)
                                        : 0u;
            midiCcCatchCondenseQ8_[s] = (midiCcCatchCondenseQ8_[s] > decC)
                                            ? static_cast<uint8_t>(midiCcCatchCondenseQ8_[s] - decC)
                                            : 0u;
            if (addIdle10ms > 0u) {
                const uint32_t nxt = static_cast<uint32_t>(midiCcIdle10ms_[s]) + addIdle10ms;
                midiCcIdle10ms_[s] = static_cast<uint8_t>((nxt > 250u) ? 250u : nxt);
            }
        }
        for (size_t g = 0u; g < MidiKeybedEngine::kNumGridPads; ++g) {
            keybedCcGhostHoldQ8_[g] = (keybedCcGhostHoldQ8_[g] > decG)
                                          ? static_cast<uint8_t>(keybedCcGhostHoldQ8_[g] - decG)
                                          : 0u;
            keybedCcCatchCondenseQ8_[g] =
                (keybedCcCatchCondenseQ8_[g] > decC)
                    ? static_cast<uint8_t>(keybedCcCatchCondenseQ8_[g] - decC)
                    : 0u;
            if (addIdle10ms > 0u) {
                const uint32_t nxt = static_cast<uint32_t>(keybedCcIdle10ms_[g]) + addIdle10ms;
                keybedCcIdle10ms_[g] = static_cast<uint8_t>((nxt > 250u) ? 250u : nxt);
            }
        }
    }
    if (hud_.config.midiCcMode != MidiCcMode::Pickup || hud_.mode == HudMode::None) {
        return;
    }

    const auto visualCoordForSlot = [&](size_t slot, uint8_t rawVal7,
                                        uint8_t rawTgt7) noexcept -> uint8_t {
        if (slot >= 16u && slot <= 19u) {
            const float hz =
                clampf(440.0f * fastExp2((static_cast<float>(rawVal7) - 69.0f) * (1.0f / 12.0f)),
                       kAudioFreqMinHz, kAudioFreqMaxHz);
            return encodeMidiUnit7(normalizeOscFreqIndicator01(hz));
        }
        if (slot >= 20u && slot <= 23u) {
            const float liveNorm =
                normalizeOscFreqIndicator01(state_.voices[(slot - 20u) & 3u].frequencyHz);
            const float d01 =
                static_cast<float>(static_cast<int>(rawVal7) - static_cast<int>(rawTgt7)) *
                (0.45f / 127.0f);
            return encodeMidiUnit7(clampf(liveNorm + d01, 0.0f, 1.0f));
        }
        if (slot >= 55u && slot <= 58u) {
            float mantHz = kMidiOctCenterMidHz;
            (void)extractMidiFixedOctave9(state_.voices[(slot - 55u) & 3u].frequencyHz, mantHz);
            const int8_t previewOct = decodeMidiOctaveShift9(rawVal7);
            const float previewHz = clampf(mantHz * fastExp2(static_cast<float>(previewOct)),
                                           kAudioFreqMinHz, kAudioFreqMaxHz);
            return encodeMidiUnit7(normalizeOscFreqIndicator01(previewHz));
        }
        if (slot == 73u) {
            return encodeMidiCutoff7(
                evalMasterHpfFloorHz(static_cast<float>(rawVal7 & 0x7Fu) * (1.0f / 127.0f)));
        }
        if (slot == 74u) {
            return encodeMidiCutoff7(
                28000.0f *
                fastExp2(-9.8f * (static_cast<float>(127u - (rawVal7 & 0x7Fu)) * (1.0f / 127.0f))));
        }
        return static_cast<uint8_t>(rawVal7 & 0x7Fu);
    };

    const auto projectSlot = [&](size_t hudSlot, size_t pickupSlot) noexcept {
        if (pickupSlot >= kNumMidiPickupSlots || hudSlot >= kNumHudPickupSlots) {
            return;
        }
        const uint8_t holdQ8 = midiCcGhostHoldQ8_[pickupSlot];
        const uint8_t condQ8 = midiCcCatchCondenseQ8_[pickupSlot];
        if (holdQ8 == 0u && condQ8 == 0u) {
            return;
        }
        const uint8_t rawWiper7 = midiCcLastWiper_[pickupSlot];
        const uint8_t rawTgt7 =
            (pickupSlot == 71u)   ? effectivePerfOverlayCc7(71u)
            : (pickupSlot == 72u) ? midiNotes_.baseDecayCc72()
            : (pickupSlot == 73u)
                ? inverseMasterHpfWiper7(evalGlobalFilterEdgeHz(
                      true, static_cast<float>(effectivePerfOverlayCc7(73u)) * (1.0f / 127.0f)))
            : (pickupSlot == 74u)
                ? inverseDubLpfWiper7(evalGlobalFilterEdgeHz(
                      false, static_cast<float>(effectivePerfOverlayCc7(74u)) * (1.0f / 127.0f)))
                : encodeDisplayedSynthCcTarget7(pickupSlot, (rawWiper7 < 128u) ? rawWiper7 : 0u);
        uint8_t alphaQ8 = condQ8;
        uint8_t tightQ8 = 0u;
        uint8_t pos7 = 0u;
        if (condQ8 > 0u) {
            tightQ8 =
                static_cast<uint8_t>(148u + ((static_cast<uint32_t>(255u - condQ8) * 107u) >> 8u));
            pos7 = visualCoordForSlot(pickupSlot, rawTgt7, rawTgt7);
        } else {
            if (rawWiper7 >= 128u) {
                return;
            }
            alphaQ8 = (holdQ8 >= 46u)
                          ? 255u
                          : static_cast<uint8_t>((static_cast<uint32_t>(holdQ8) * 255u) / 46u);
            pos7 = visualCoordForSlot(pickupSlot, rawWiper7, rawTgt7);
            const uint8_t tgtVis7 = visualCoordForSlot(pickupSlot, rawTgt7, rawTgt7);
            const int dist = (pos7 >= tgtVis7) ? static_cast<int>(pos7 - tgtVis7)
                                               : static_cast<int>(tgtVis7 - pos7);
            if (dist <= 5) {
                tightQ8 = static_cast<uint8_t>(
                    smoothstep01(static_cast<float>(6 - dist) * 0.25f) * 148.0f + 0.5f);
            }
        }
        if (alphaQ8 >= hud_.pickupAlphaQ8[hudSlot]) {
            hud_.pickupPos7[hudSlot] = pos7;
            hud_.pickupAlphaQ8[hudSlot] = alphaQ8;
            hud_.pickupTightQ8[hudSlot] = tightQ8;
        }
    };

    const auto projectPerOscBank = [&](size_t baseSlot) noexcept {
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            projectSlot(v, baseSlot + v);
        }
    };
    if (hud_.knobBank == KnobBankMode::Frequency) {
        projectPerOscBank(16u);
        projectPerOscBank(20u);
        projectPerOscBank(55u);
    } else if (hud_.knobBank == KnobBankMode::Amplitude) {
        projectPerOscBank(12u);
    } else if (hud_.knobBank == KnobBankMode::PulseWidth) {
        projectPerOscBank(24u);
    } else if (hud_.knobBank == KnobBankMode::Panning) {
        projectPerOscBank(28u);
    } else if (hud_.knobBank == KnobBankMode::VoiceDrift) {
        projectPerOscBank(33u);
    } else if (hud_.knobBank == KnobBankMode::VoiceFilter) {
        const size_t v = resolveFilterViewVoice(hud_);
        for (size_t k = 0u; k < 4u; ++k) {
            projectSlot(k, 39u + k * 4u + v);
        }
    } else if (hud_.knobBank == KnobBankMode::GlobalFilter) {
        projectSlot(0u, 73u);
        projectSlot(2u, 74u);
    } else if (hud_.knobBank == KnobBankMode::Lfo) {
        const uint8_t lfoSlot = hud_.lfoVoiceFocus & 7u;
        const bool subB = (lfoFocusSub(lfoSlot) != 0u);
        const size_t v = lfoFocusVoice(lfoSlot);
        const size_t base = (subB ? 128u : 102u) + v;
        projectSlot(0u, base + 12u); // Target
        projectSlot(1u, base + 8u);  // Shape
        projectSlot(2u, base + 0u);  // Rate
        projectSlot(3u, base + 4u);  // Depth
    } else if (hud_.knobBank == KnobBankMode::MidiSeq) {
        projectSlot(0u, 72u);
    }

    if (hud_.mode == HudMode::RailCoupling) {
        projectSlot(4u, 70u);
    } else if (hud_.mode == HudMode::KeyboardPlay) {
        if (hud_.activePunch == KeyPunchKind::FilterScream) {
            projectSlot(4u, 71u);
        }
        if (activeKeybedPickupIdx_ < MidiKeybedEngine::kNumGridPads &&
            hud_.activePunch == kMidiGridSpecs[activeKeybedPickupIdx_].punch) {
            const size_t g = activeKeybedPickupIdx_;
            const uint8_t holdQ8 = keybedCcGhostHoldQ8_[g];
            const uint8_t condQ8 = keybedCcCatchCondenseQ8_[g];
            if (holdQ8 > 0u || condQ8 > 0u) {
                const uint8_t rawTgt7 = effectiveKeybedMacroCc7(g);
                const uint8_t rawWiper7 = keybedCcLastWiper_[g];
                uint8_t alphaQ8 = condQ8;
                uint8_t tightQ8 = 0u;
                uint8_t pos7 = rawTgt7;
                if (condQ8 > 0u) {
                    tightQ8 = static_cast<uint8_t>(
                        148u + ((static_cast<uint32_t>(255u - condQ8) * 107u) >> 8u));
                } else if (rawWiper7 < 128u) {
                    alphaQ8 =
                        (holdQ8 >= 46u)
                            ? 255u
                            : static_cast<uint8_t>((static_cast<uint32_t>(holdQ8) * 255u) / 46u);
                    const int dist = (rawWiper7 >= rawTgt7) ? static_cast<int>(rawWiper7 - rawTgt7)
                                                            : static_cast<int>(rawTgt7 - rawWiper7);
                    if (dist <= 5) {
                        tightQ8 = static_cast<uint8_t>(
                            smoothstep01(static_cast<float>(6 - dist) * 0.25f) * 148.0f + 0.5f);
                    }
                    pos7 = rawWiper7;
                } else {
                    alphaQ8 = 0u;
                }
                if (alphaQ8 > 0u) {
                    size_t dstSlot = 4u;
                    if (hud_.activePunch == KeyPunchKind::DubLpfDrop) {
                        dstSlot = 2u;
                        pos7 = encodeMidiCutoff7(
                            28000.0f *
                            fastExp2(-9.8f * (static_cast<float>(pos7) * (1.0f / 127.0f))));
                    } else if (hud_.activePunch == KeyPunchKind::HighPass) {
                        dstSlot = 0u;
                        pos7 = encodeMidiCutoff7(evalMasterHpfFloorHz(
                            static_cast<float>(pos7 & 0x7Fu) * (1.0f / 127.0f)));
                    }
                    if (alphaQ8 >= hud_.pickupAlphaQ8[dstSlot]) {
                        hud_.pickupPos7[dstSlot] = pos7;
                        hud_.pickupAlphaQ8[dstSlot] = alphaQ8;
                        hud_.pickupTightQ8[dstSlot] = tightQ8;
                    }
                }
            }
        }
    } else if (hud_.mode == HudMode::SnapshotSlot) {
        projectSlot(4u, 87u);
    }
}

} // namespace ruido
