#include "core/MidiOutEngine.h"

namespace ruido {

void MidiOutEngine::reset() noexcept {
    desired_.fill(0xFFu);
    sent_.fill(0xFFu);
    rxSuppressTicks_.fill(0u);
    scanCursor_ = 0u;
    mainCcStatus_ = 0xB0u;
    keybedCcStatus_ = 0u;
    lastCcOutCh_ = 0xFFu;
    lastKeybedCh_ = 0xFFu;
    outEnabled_ = false;
    primed_ = false;
}

void MidiOutEngine::notifyIncomingCc(uint8_t cc, uint8_t val7) noexcept {
    if (findMidiConsoleSwitchByCc(cc) >= 0) {
        return;
    }
    if (cc < kNumMainCcSlots) {
        const uint8_t v = static_cast<uint8_t>(val7 & 0x7Fu);
        desired_[cc] = v;
        sent_[cc] = v;
        rxSuppressTicks_[cc] = 14u;
        // Incoming Coarse (16..19), Fine (20..23), and Stepped Octave (55..58) all mutate the
        // same voice's `frequencyHz`, so suppress cross-representation echo across all 3 pitch CCs.
        if ((cc >= 16u && cc <= 23u) || (cc >= 55u && cc <= 58u)) {
            const uint8_t voice = (cc >= 55u) ? static_cast<uint8_t>(cc - 55u)
                                              : static_cast<uint8_t>((cc - 16u) & 3u);
            rxSuppressTicks_[16u + voice] = 14u;
            rxSuppressTicks_[20u + voice] = 14u;
            rxSuppressTicks_[55u + voice] = 14u;
        }
    }
}

void MidiOutEngine::notifyIncomingKeybedCc(uint8_t cc, uint8_t val7) noexcept {
    if (cc >= 102u && cc <= 117u) {
        const size_t slot = kNumMainCcSlots + static_cast<size_t>(cc - 102u);
        const uint8_t v = static_cast<uint8_t>(val7 & 0x7Fu);
        desired_[slot] = v;
        sent_[slot] = v;
        rxSuppressTicks_[slot] = 14u;
    }
}

void MidiOutEngine::writeSlot(size_t slot, uint8_t val7, bool primeOnly) noexcept {
    const uint8_t v = static_cast<uint8_t>(val7 & 0x7Fu);
    desired_[slot] = v;
    if (primeOnly || rxSuppressTicks_[slot] > 0u) {
        sent_[slot] = v;
    }
}

void MidiOutEngine::step(float dtSec, const MidiOutSyncInput& in) noexcept {
    (void)dtSec;
    for (uint8_t& sup : rxSuppressTicks_) {
        if (sup > 0u) {
            --sup;
        }
    }

    const HudState& hud = in.hud;
    if (!hud.config.midiOutEnabled) {
        outEnabled_ = false;
        primed_ = false;
        return;
    }

    const uint8_t ccCh0 = (hud.config.midiChannel >= 1u && hud.config.midiChannel <= 16u)
                              ? static_cast<uint8_t>(hud.config.midiChannel - 1u)
                              : 0u;
    const uint8_t kbCh = hud.config.midiKeybedChannel;
    const bool kbEnabled = (kbCh >= 1u && kbCh <= 16u);
    if (!outEnabled_ || ccCh0 != lastCcOutCh_ || kbCh != lastKeybedCh_) {
        outEnabled_ = true;
        lastCcOutCh_ = ccCh0;
        lastKeybedCh_ = kbCh;
        primed_ = false;
    }
    mainCcStatus_ = static_cast<uint8_t>(0xB0u | (ccCh0 & 0x0Fu));
    keybedCcStatus_ = kbEnabled ? static_cast<uint8_t>(0xB0u | ((kbCh - 1u) & 0x0Fu)) : 0u;

    const bool primeOnly = !primed_ || in.externalSceneHold;
    const EngineControlState& st = in.state;

    for (size_t v = 0u; v < kNumOscillators; ++v) {
        const VoiceParams& vp = st.voices[v];
        uint8_t coarse7 = 60u;
        uint8_t fine7 = 64u;
        encodeMidiPitchCoarseFine7(vp.frequencyHz, in.midiPitchAnchorHz[v], in.midiFineSemis[v],
                                   coarse7, fine7);
        writeSlot(12u + v, vp.muted ? 0u : encodeMidiUnit7(vp.amplitude), primeOnly);
        writeSlot(16u + v, coarse7, primeOnly);
        writeSlot(20u + v, fine7, primeOnly);
        writeSlot(24u + v, encodeMidiDuty7(vp.pulseWidth), primeOnly);
        writeSlot(28u + v, encodeMidiBipolar7(vp.pan), primeOnly);
        writeSlot(33u + v, encodeMidiUnit7(vp.drift), primeOnly);
        writeSlot(39u + v, encodeMidiCutoff7(vp.hpCutoffHz), primeOnly);
        writeSlot(43u + v, encodeMidiUnit7(vp.hpResonance), primeOnly);
        writeSlot(47u + v, encodeMidiCutoff7(vp.lpCutoffHz), primeOnly);
        writeSlot(51u + v, encodeMidiUnit7(vp.lpResonance), primeOnly);
        writeSlot(55u + v, encodeMidiOctaveShift7(encodeMidiFixedOctaveIndex9(vp.frequencyHz)),
                  primeOnly);
        writeSlot(102u + v, encodeMidiLfoRate7(vp.lfoRateHz), primeOnly);
        writeSlot(106u + v, encodeMidiUnit7(vp.lfoDepth), primeOnly);
        writeSlot(110u + v, encodeMidiUnit7(vp.lfoShape), primeOnly);
        writeSlot(114u + v, encodeMidiLfoTarget7(vp.lfoTarget, false), primeOnly);

        const size_t lfoBBase = kNumMainCcSlots + v;
        if (kbEnabled) {
            writeSlot(lfoBBase + 0u, encodeMidiLfoRate7(vp.lfoBRateHz), primeOnly);
            writeSlot(lfoBBase + 4u, encodeMidiUnit7(vp.lfoBDepth), primeOnly);
            writeSlot(lfoBBase + 8u, encodeMidiUnit7(vp.lfoBShape), primeOnly);
            writeSlot(lfoBBase + 12u, encodeMidiLfoTarget7(vp.lfoBTarget, true), primeOnly);
        } else {
            desired_[lfoBBase + 0u] = sent_[lfoBBase + 0u] = 0xFFu;
            desired_[lfoBBase + 4u] = sent_[lfoBBase + 4u] = 0xFFu;
            desired_[lfoBBase + 8u] = sent_[lfoBBase + 8u] = 0xFFu;
            desired_[lfoBBase + 12u] = sent_[lfoBBase + 12u] = 0xFFu;
        }
    }
    writeSlot(70u, encodeMidiUnit7(st.global.circuitCoupling), primeOnly);
    writeSlot(72u, in.baseDecayCc72, primeOnly);
    writeSlot(87u, encodeMidiUnit7(hud.snapshotLoopPhase * 0.25f), primeOnly);
    primed_ = true;
}

bool MidiOutEngine::pop(MidiShortMsg& out) noexcept {
    if (!outEnabled_ || !primed_) {
        return false;
    }
    for (size_t k = 0u; k < kTotalSlots; ++k) {
        const size_t idx = (static_cast<size_t>(scanCursor_) + k) % kTotalSlots;
        const uint8_t d = desired_[idx];
        if (d < 128u && sent_[idx] != d) {
            sent_[idx] = d; // Commit strictly on pop so no update can ever be lost!
            scanCursor_ = static_cast<uint8_t>((idx + 1u) % kTotalSlots);
            if (idx < kNumMainCcSlots) {
                out = {mainCcStatus_, static_cast<uint8_t>(idx), d};
            } else {
                if (keybedCcStatus_ == 0u) {
                    continue;
                }
                out = {keybedCcStatus_, static_cast<uint8_t>(102u + (idx - kNumMainCcSlots)), d};
            }
            return true;
        }
    }
    return false;
}

uint32_t MidiOutEngine::popPacked() noexcept {
    MidiShortMsg msg{};
    return pop(msg) ? ((static_cast<uint32_t>(msg.status) << 16u) |
                       (static_cast<uint32_t>(msg.data1) << 8u) | static_cast<uint32_t>(msg.data2))
                    : 0u;
}

} // namespace ruido
