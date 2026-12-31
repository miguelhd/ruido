#include "core/MidiNoteEngine.h"

#include "core/DspMath.h"

namespace ruido {

void MidiNoteEngine::clearNotesAndGates() noexcept {
    for (auto& st : monoStacks_) {
        st.clear();
    }
    voiceNote_.fill(-1);
    voiceVel7_.fill(0u);
    voicePolyAt7_.fill(0u);
    heldMask_ = 0u;
    sustainedMask_ = 0u;
    pedalMask_ = 0u;
    voiceAge_.fill(0u);
    ageCounter_ = 0u;
    rrCursor_ = 0u;
    chordHasNote_ = 0u;
    chordRootNote_ = 60;
}

void MidiNoteEngine::clearControllers() noexcept {
    voiceBendS14_.fill(0);
    voiceMod7_.fill(0u);
    voiceChAt7_.fill(0u);
    voicePolyAt7_.fill(0u);
    voiceDecayCc72_.fill(baseDecayCc72_);
    ccFilterScream7_ = 0u;
    ccHighPassSweep7_ = 0u;
    ccLowPassDrop7_ = 0u;
}

void MidiNoteEngine::reset() noexcept {
    mode_ = MidiNoteMode::ChordGate;
    midiChannel_ = 0u;
    baseDecayCc72_ = kDefaultDecayCc72;
    noteSessionActive_ = 0u;
    voiceStrikeSeq_.fill(0u);
    clearNotesAndGates();
    clearControllers();
}

void MidiNoteEngine::clearSession() noexcept {
    noteSessionActive_ = 0u;
    clearNotesAndGates();
    clearControllers();
}

bool MidiNoteEngine::resetPerformanceControllers() noexcept {
    pedalMask_ = 0u;
    sustainedMask_ = 0u;
    clearControllers();
    return true;
}

void MidiNoteEngine::syncConfig(const GlobalConfigState& config) noexcept {
    const bool modeChanged = (mode_ != config.midiNoteMode);
    const bool channelChanged = (midiChannel_ != config.midiChannel);
    const uint8_t nextDecay = static_cast<uint8_t>(config.midiLpgDecayCc72 & 0x7Fu);
    const bool decayChanged = (baseDecayCc72_ != nextDecay);
    mode_ = config.midiNoteMode;
    midiChannel_ = config.midiChannel;
    baseDecayCc72_ = nextDecay;
    if (decayChanged) {
        voiceDecayCc72_.fill(baseDecayCc72_);
    }
    if (modeChanged || channelChanged) {
        clearNotesAndGates();
        if (mode_ == MidiNoteMode::ClockOnly) {
            clearControllers();
        }
    }
}

uint16_t MidiNoteEngine::nextAgeSeq() noexcept {
    if (ageCounter_ >= 0xFFF0u) {
        ageCounter_ = 1u;
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            if (voiceAge_[v] != 0u) {
                voiceAge_[v] = ++ageCounter_;
            }
        }
    }
    return ++ageCounter_;
}

bool MidiNoteEngine::resolveFourChVoice(uint8_t ch, size_t& outVoice) const noexcept {
    const uint8_t baseCh =
        (midiChannel_ >= 1u && midiChannel_ <= 16u) ? static_cast<uint8_t>(midiChannel_ - 1u) : 0u;
    const uint8_t delta = static_cast<uint8_t>((ch + 16u - baseCh) & 0x0Fu);
    if (delta < kNumOscillators) {
        outVoice = delta;
        return true;
    }
    return false;
}

bool MidiNoteEngine::channelMatchesSingle(uint8_t ch) const noexcept {
    if (midiChannel_ == 0u || midiChannel_ > 16u) {
        return true;
    }
    return static_cast<uint8_t>(ch + 1u) == midiChannel_;
}

float MidiNoteEngine::midiNoteToHz(int8_t note) noexcept {
    const float semi = static_cast<float>(static_cast<int>(note) - 69);
    return clampf(440.0f * fastExp2(semi * (1.0f / 12.0f)), kAudioFreqMinHz, kAudioFreqMaxHz);
}

float MidiNoteEngine::bendS14ToRatio(int16_t bendS14) noexcept {
    if (bendS14 == 0) {
        return 1.0f;
    }
    const float norm = clampf(static_cast<float>(bendS14) * (1.0f / 8192.0f), -1.0f, 1.0f);
    return fastExp2(norm * (kPitchBendRangeSemitones / 12.0f));
}

float MidiNoteEngine::cc72ToDecaySec(uint8_t value) noexcept {
    return midiLpgDecayCc72ToSec(value);
}

bool MidiNoteEngine::onMidiMessage(uint8_t statusByte, uint8_t data1, uint8_t data2) noexcept {
    if (statusByte < 0x80u || statusByte >= 0xF0u) {
        return false;
    }
    const uint8_t type = static_cast<uint8_t>(statusByte & 0xF0u);
    if (mode_ == MidiNoteMode::ClockOnly && type != 0xB0u) {
        return false;
    }
    const uint8_t ch = static_cast<uint8_t>(statusByte & 0x0Fu);
    const uint8_t d1 = static_cast<uint8_t>(data1 & 0x7Fu);
    const uint8_t d2 = static_cast<uint8_t>(data2 & 0x7Fu);

    switch (type) {
    case 0x80u:
        return handleNoteOff(ch, d1);
    case 0x90u:
        return (d2 == 0u) ? handleNoteOff(ch, d1) : handleNoteOn(ch, d1, d2);
    case 0xA0u:
        return handlePolyAftertouch(ch, d1, d2);
    case 0xB0u:
        return handleControlChange(ch, d1, d2);
    case 0xD0u:
        return handleChannelAftertouch(ch, d1);
    case 0xE0u:
        return handlePitchBend(ch, d1, d2);
    default:
        return false;
    }
}

bool MidiNoteEngine::handleNoteOn(uint8_t ch, uint8_t note, uint8_t velocity) noexcept {
    const uint8_t vel7 = (velocity > 0u) ? static_cast<uint8_t>(velocity & 0x7Fu) : 1u;
    const auto noteI8 = static_cast<int8_t>(note);

    switch (mode_) {
    case MidiNoteMode::FourChGate: {
        size_t v = 0u;
        if (!resolveFourChVoice(ch, v)) {
            return false;
        }
        noteSessionActive_ = 1u;
        const uint8_t vBit = static_cast<uint8_t>(1u << v);
        monoStacks_[v].push(noteI8);
        voiceNote_[v] = noteI8;
        voiceVel7_[v] = vel7;
        heldMask_ |= vBit;
        sustainedMask_ &= static_cast<uint8_t>(~vBit);
        ++voiceStrikeSeq_[v];
        return true;
    }
    case MidiNoteMode::ChordDrone:
    case MidiNoteMode::ChordGate: {
        if (!channelMatchesSingle(ch)) {
            return false;
        }
        noteSessionActive_ = 1u;
        monoStacks_[0].push(noteI8);
        chordRootNote_ = noteI8;
        chordHasNote_ = 1u;
        const bool isGate = (mode_ == MidiNoteMode::ChordGate);
        heldMask_ = isGate ? 0x0Fu : 0x00u;
        sustainedMask_ = 0x00u;
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            voiceVel7_[v] = vel7;
            ++voiceStrikeSeq_[v];
        }
        return true;
    }
    case MidiNoteMode::PolyHocket: {
        if (!channelMatchesSingle(ch)) {
            return false;
        }
        noteSessionActive_ = 1u;
        const uint8_t activeMask = static_cast<uint8_t>(heldMask_ | sustainedMask_);
        size_t chosen = kNumOscillators;
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            if (voiceNote_[v] == noteI8 && ((activeMask >> v) & 1u) != 0u) {
                chosen = v;
                break;
            }
        }
        if (chosen >= kNumOscillators) {
            for (size_t k = 0u; k < kNumOscillators; ++k) {
                const size_t cand = static_cast<size_t>((rrCursor_ + k) & 3u);
                if (((activeMask >> cand) & 1u) == 0u) {
                    chosen = cand;
                    rrCursor_ = static_cast<uint8_t>((cand + 1u) & 3u);
                    break;
                }
            }
        }
        if (chosen >= kNumOscillators) {
            chosen = 0u;
            uint16_t oldestAge = voiceAge_[0];
            for (size_t v = 1u; v < kNumOscillators; ++v) {
                if (voiceAge_[v] < oldestAge) {
                    oldestAge = voiceAge_[v];
                    chosen = v;
                }
            }
            rrCursor_ = static_cast<uint8_t>((chosen + 1u) & 3u);
        }
        const uint8_t cBit = static_cast<uint8_t>(1u << chosen);
        voiceNote_[chosen] = noteI8;
        voiceVel7_[chosen] = vel7;
        heldMask_ |= cBit;
        sustainedMask_ &= static_cast<uint8_t>(~cBit);
        voiceAge_[chosen] = nextAgeSeq();
        ++voiceStrikeSeq_[chosen];
        return true;
    }
    case MidiNoteMode::PingVoices: {
        if (!channelMatchesSingle(ch)) {
            return false;
        }
        noteSessionActive_ = 1u;
        const size_t v = static_cast<size_t>(note & 3u);
        const uint8_t vBit = static_cast<uint8_t>(1u << v);
        voiceNote_[v] = noteI8;
        voiceVel7_[v] = vel7;
        heldMask_ &= static_cast<uint8_t>(~vBit);
        sustainedMask_ &= static_cast<uint8_t>(~vBit);
        ++voiceStrikeSeq_[v];
        return true;
    }
    case MidiNoteMode::ClockOnly:
    case MidiNoteMode::Count:
        break;
    }
    return false;
}

bool MidiNoteEngine::handleNoteOff(uint8_t ch, uint8_t note) noexcept {
    const auto noteI8 = static_cast<int8_t>(note);
    switch (mode_) {
    case MidiNoteMode::FourChGate: {
        size_t v = 0u;
        if (!resolveFourChVoice(ch, v) || !monoStacks_[v].remove(noteI8)) {
            return false;
        }
        const uint8_t vBit = static_cast<uint8_t>(1u << v);
        if (!monoStacks_[v].empty()) {
            voiceNote_[v] = monoStacks_[v].top();
            heldMask_ |= vBit;
            sustainedMask_ &= static_cast<uint8_t>(~vBit);
        } else {
            heldMask_ &= static_cast<uint8_t>(~vBit);
            if ((pedalMask_ & vBit) != 0u) {
                sustainedMask_ |= vBit;
            } else {
                sustainedMask_ &= static_cast<uint8_t>(~vBit);
            }
        }
        return true;
    }
    case MidiNoteMode::ChordDrone:
    case MidiNoteMode::ChordGate: {
        if (!monoStacks_[0].remove(noteI8)) {
            return false;
        }
        const bool isGate = (mode_ == MidiNoteMode::ChordGate);
        if (!monoStacks_[0].empty()) {
            chordRootNote_ = monoStacks_[0].top();
            heldMask_ = isGate ? 0x0Fu : 0x00u;
            sustainedMask_ = 0x00u;
        } else {
            heldMask_ = 0x00u;
            sustainedMask_ = (isGate && (pedalMask_ & 0x01u) != 0u) ? 0x0Fu : 0x00u;
        }
        return true;
    }
    case MidiNoteMode::PolyHocket: {
        bool changed = false;
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            const uint8_t vBit = static_cast<uint8_t>(1u << v);
            if (voiceNote_[v] == noteI8 && (heldMask_ & vBit) != 0u) {
                heldMask_ &= static_cast<uint8_t>(~vBit);
                if ((pedalMask_ & 0x01u) != 0u) {
                    sustainedMask_ |= vBit;
                }
                changed = true;
            }
        }
        return changed;
    }
    case MidiNoteMode::PingVoices:
    case MidiNoteMode::ClockOnly:
    case MidiNoteMode::Count:
        return false;
    }
    return false;
}

bool MidiNoteEngine::handlePolyAftertouch(uint8_t ch, uint8_t note, uint8_t pressure) noexcept {
    if (mode_ == MidiNoteMode::FourChGate) {
        size_t v = 0u;
        if (!resolveFourChVoice(ch, v)) {
            return false;
        }
        voicePolyAt7_[v] = pressure;
        return true;
    }
    if (!channelMatchesSingle(ch)) {
        return false;
    }
    if (mode_ == MidiNoteMode::PolyHocket) {
        const auto noteI8 = static_cast<int8_t>(note);
        bool changed = false;
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            if (voiceNote_[v] == noteI8) {
                voicePolyAt7_[v] = pressure;
                changed = true;
            }
        }
        return changed;
    }
    if (mode_ == MidiNoteMode::PingVoices) {
        voicePolyAt7_[note & 3u] = pressure;
        return true;
    }
    voicePolyAt7_.fill(pressure);
    return true;
}

bool MidiNoteEngine::handleChannelAftertouch(uint8_t ch, uint8_t pressure) noexcept {
    if (mode_ == MidiNoteMode::FourChGate) {
        size_t v = 0u;
        if (!resolveFourChVoice(ch, v)) {
            return false;
        }
        voiceChAt7_[v] = pressure;
        return true;
    }
    if (!channelMatchesSingle(ch)) {
        return false;
    }
    voiceChAt7_.fill(pressure);
    return true;
}

bool MidiNoteEngine::handlePitchBend(uint8_t ch, uint8_t lsb, uint8_t msb) noexcept {
    const int32_t raw14 = (static_cast<int32_t>(msb) << 7) | static_cast<int32_t>(lsb);
    const auto s14 = static_cast<int16_t>(raw14 - 8192);
    if (mode_ == MidiNoteMode::FourChGate) {
        size_t v = 0u;
        if (!resolveFourChVoice(ch, v)) {
            return false;
        }
        voiceBendS14_[v] = s14;
        return true;
    }
    if (!channelMatchesSingle(ch)) {
        return false;
    }
    voiceBendS14_.fill(s14);
    return true;
}

bool MidiNoteEngine::handleControlChange(uint8_t ch, uint8_t cc, uint8_t value) noexcept {
    if (mode_ == MidiNoteMode::ClockOnly) {
        if (!channelMatchesSingle(ch) && cc != 121u) {
            return false;
        }
        switch (cc) {
        case 71u:
            ccFilterScream7_ = value;
            return true;
        case 73u:
            ccHighPassSweep7_ = static_cast<uint8_t>(value & 0x7Fu);
            return true;
        case 74u:
            ccLowPassDrop7_ = static_cast<uint8_t>(127u - (value & 0x7Fu));
            return true;
        case 121u:
            clearControllers();
            return true;
        default:
            return false;
        }
    }

    const bool isFourCh = (mode_ == MidiNoteMode::FourChGate);
    size_t targetV = 0u;
    if (isFourCh) {
        if (!resolveFourChVoice(ch, targetV)) {
            return false;
        }
    } else if (!channelMatchesSingle(ch) && cc != 120u && cc != 123u) {
        return false;
    }

    switch (cc) {
    case 1u:
        if (isFourCh) {
            voiceMod7_[targetV] = value;
        } else {
            voiceMod7_.fill(value);
        }
        return true;
    case 64u: {
        const bool down = (value >= 64u);
        if (isFourCh) {
            const uint8_t vBit = static_cast<uint8_t>(1u << targetV);
            if (down) {
                pedalMask_ |= vBit;
            } else {
                pedalMask_ &= static_cast<uint8_t>(~vBit);
                sustainedMask_ &= static_cast<uint8_t>(~vBit);
            }
        } else {
            pedalMask_ = down ? 0x0Fu : 0x00u;
            if (!down) {
                sustainedMask_ = 0x00u;
            }
        }
        return true;
    }
    case 71u:
        ccFilterScream7_ = value;
        return true;
    case 72u:
        if (isFourCh) {
            voiceDecayCc72_[targetV] = value;
        } else {
            voiceDecayCc72_.fill(value);
        }
        return true;
    case 73u:
        ccHighPassSweep7_ = static_cast<uint8_t>(value & 0x7Fu);
        return true;
    case 74u:
        ccLowPassDrop7_ = static_cast<uint8_t>(127u - (value & 0x7Fu));
        return true;
    case 120u:
    case 123u:
        if (isFourCh) {
            const uint8_t vBit = static_cast<uint8_t>(1u << targetV);
            monoStacks_[targetV].clear();
            heldMask_ &= static_cast<uint8_t>(~vBit);
            sustainedMask_ &= static_cast<uint8_t>(~vBit);
            pedalMask_ &= static_cast<uint8_t>(~vBit);
        } else {
            clearNotesAndGates();
        }
        return true;
    case 121u:
        clearControllers();
        return true;
    default:
        return false;
    }
}

void MidiNoteEngine::apply(EngineControlState& state) const noexcept {
    MidiControlState out{};
    constexpr float kInv127 = 1.0f / 127.0f;
    out.ccFilterScream = static_cast<float>(ccFilterScream7_) * kInv127;
    out.ccHighPassSweep = static_cast<float>(ccHighPassSweep7_) * kInv127;
    out.ccLowPassDrop = static_cast<float>(ccLowPassDrop7_) * kInv127;
    if (mode_ == MidiNoteMode::ClockOnly) {
        state.midi = out;
        return;
    }

    out.voiceStrikeSeq = voiceStrikeSeq_;

    for (size_t v = 0u; v < kNumOscillators; ++v) {
        out.voiceVelocity[v] = static_cast<float>(voiceVel7_[v]) * kInv127;
        out.voiceDecaySec[v] = cc72ToDecaySec(voiceDecayCc72_[v]);
        const uint8_t at7 = (voiceChAt7_[v] > voicePolyAt7_[v]) ? voiceChAt7_[v] : voicePolyAt7_[v];
        const uint8_t fm7 = (voiceMod7_[v] > at7) ? voiceMod7_[v] : at7;
        out.voiceFilterMod[v] = static_cast<float>(fm7) * kInv127;
    }

    const bool gateArmed = (noteSessionActive_ != 0u);
    switch (mode_) {
    case MidiNoteMode::FourChGate:
    case MidiNoteMode::PolyHocket: {
        out.gatedVoiceMask = gateArmed ? 0x0Fu : 0x00u;
        out.pingVoiceMask = 0x00u;
        out.voiceGainQ7 = (mode_ == MidiNoteMode::PolyHocket) ? 205u : 192u;
        out.gateHeldMask = static_cast<uint8_t>((heldMask_ | sustainedMask_) & 0x0Fu);
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            if (voiceNote_[v] >= 0) {
                const float bendMul = bendS14ToRatio(voiceBendS14_[v]);
                out.voiceFreqHz[v] =
                    clampf(midiNoteToHz(voiceNote_[v]) * bendMul, kAudioFreqMinHz, kAudioFreqMaxHz);
            }
        }
        break;
    }
    case MidiNoteMode::ChordDrone:
    case MidiNoteMode::ChordGate: {
        const bool isGate = (mode_ == MidiNoteMode::ChordGate);
        out.gatedVoiceMask = (isGate && gateArmed) ? 0x0Fu : 0x00u;
        out.pingVoiceMask = 0x00u;
        out.voiceGainQ7 = 128u;
        if (chordHasNote_ != 0u) {
            const float rootHz = midiNoteToHz(chordRootNote_) * bendS14ToRatio(voiceBendS14_[0]);
            const float panelRefHz =
                (state.voices[0].frequencyHz > 0.05f) ? state.voices[0].frequencyHz : 0.05f;
            const float invRef = fastRecipPos(panelRefHz);
            for (size_t v = 0u; v < kNumOscillators; ++v) {
                const float ratio = clampf(state.voices[v].frequencyHz * invRef, 0.0625f, 16.0f);
                out.voiceFreqHz[v] = clampf(rootHz * ratio, kAudioFreqMinHz, kAudioFreqMaxHz);
            }
        }
        if (isGate && ((heldMask_ | sustainedMask_) & 0x0Fu) != 0u) {
            out.gateHeldMask = 0x0Fu;
        }
        break;
    }
    case MidiNoteMode::PingVoices: {
        out.gatedVoiceMask = gateArmed ? 0x0Fu : 0x00u;
        out.pingVoiceMask = gateArmed ? 0x0Fu : 0x00u;
        out.voiceGainQ7 = 230u;
        out.gateHeldMask = 0x00u;
        break;
    }
    case MidiNoteMode::ClockOnly:
    case MidiNoteMode::Count:
        break;
    }

    state.midi = out;
}

void MidiNoteEngine::fillHudNotes(
    const EngineControlState& state, std::array<int8_t, kNumOscillators>& outNotes,
    std::array<uint8_t, kNumOscillators>& outVel7, uint8_t& outHeldMask,
    std::array<uint8_t, kNumOscillators>& outStrikeSeq) const noexcept {
    outNotes.fill(-1);
    outVel7 = voiceVel7_;
    outStrikeSeq = voiceStrikeSeq_;
    outHeldMask = 0u;
    if (mode_ == MidiNoteMode::ClockOnly) {
        return;
    }
    if (mode_ == MidiNoteMode::ChordDrone || mode_ == MidiNoteMode::ChordGate) {
        if (chordHasNote_ != 0u) {
            constexpr float kInv440 = 1.0f / 440.0f;
            for (size_t v = 0u; v < kNumOscillators; ++v) {
                const float hz = (state.midi.voiceFreqHz[v] > 0.0f) ? state.midi.voiceFreqHz[v]
                                                                    : state.voices[v].frequencyHz;
                const float exact = 69.0f + 12.0f * fastLog2(clampf(hz * kInv440, 1.0e-4f, 64.0f));
                const int32_t rounded =
                    static_cast<int32_t>(exact + ((exact >= 0.0f) ? 0.5f : -0.5f));
                outNotes[v] =
                    static_cast<int8_t>((rounded < 0) ? 0 : ((rounded > 127) ? 127 : rounded));
            }
            outHeldMask = static_cast<uint8_t>((heldMask_ | sustainedMask_) & 0x0Fu);
        }
        return;
    }
    outNotes = voiceNote_;
    outHeldMask = static_cast<uint8_t>((heldMask_ | sustainedMask_) & 0x0Fu);
}

} // namespace ruido
