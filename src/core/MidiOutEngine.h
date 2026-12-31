#pragma once

#include "core/Config.h"
#include "core/ControlSurface.h"
#include "core/DspMath.h"
#include "core/Parameters.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace ruido {

struct MidiShortMsg {
    uint8_t status = 0u;
    uint8_t data1 = 0u;
    uint8_t data2 = 0u;
};

// Canonical 24-switch table mapping `Macro Channel` Notes 12..35 1-to-1 with collision-free
// `Main Channel` switch CCs (`>= 64` press, `< 64` release; Momentary trigger input).
inline constexpr size_t kNumMidiConsoleSwitches = 24u;
inline constexpr std::array<uint8_t, kNumMidiConsoleSwitches> kMidiConsoleSwitchCcs = {{
    83u,  84u, 85u, 86u,  // 0..3   (Notes 12..15): Scene 1..4 Immediate Switch
    59u,                  // 4      (Note 16):      Clear / Toggle All Mutes
    60u,                  // 5      (Note 17):      Clear / Toggle All Solos
    89u,                  // 6      (Note 18):      Rec Key Loop
    90u,                  // 7      (Note 19):      Shift Hold Modifier
    3u,   9u,  37u, 118u, // 8..11  (Notes 20..23): View Up/Down, Track/Select Left/Right
    75u,  76u, 77u, 78u,  // 12..15 (Notes 24..27): Mute 1..4 (Shift = Solo 1..4)
    79u,  80u, 81u, 82u,  // 16..19 (Notes 28..31): Solo 1..4
    61u,                  // 20     (Note 32):      Latch Toggle
    62u,                  // 21     (Note 33):      Tap Tempo
    63u,                  // 22     (Note 34):      Play / Stop Toggle
    119u,                 // 23     (Note 35):      Clear Macros (+ inbound standard CC 121)
}};

inline constexpr int8_t findMidiConsoleSwitchByCc(uint8_t cc) noexcept {
    for (size_t i = 0u; i < kNumMidiConsoleSwitches; ++i) {
        if (kMidiConsoleSwitchCcs[i] == cc) {
            return static_cast<int8_t>(i);
        }
    }
    return -1;
}

struct MidiOutSyncInput {
    const EngineControlState& state;
    const HudState& hud;
    const std::array<float, kNumOscillators>& midiFineSemis;
    const std::array<float, kNumOscillators>& midiPitchAnchorHz;
    uint8_t baseDecayCc72 = 57u;
    bool externalSceneHold = false;
};

// Shared 7-bit inverse parameter encoders used by both `MidiOutEngine` and Soft-Takeover `PICKUP`.
inline uint8_t encodeMidiUnit7(float v01) noexcept {
    return static_cast<uint8_t>(clampf(v01, 0.0f, 1.0f) * 127.0f + 0.5f);
}

inline uint8_t encodeMidiCutoff7(float hz) noexcept {
    if (hz <= kFilterCutoffMinHz + 1.0e-3f) {
        return 0u;
    }
    if (hz >= kFilterCutoffMaxHz - 1.0f) {
        return 127u;
    }
    constexpr float kMinLog = cxLog2Pos(kFilterCutoffMinHz);
    constexpr float kInvSpan = 1.0f / cxLog2Pos(kFilterCutoffMaxHz / kFilterCutoffMinHz);
    return encodeMidiUnit7(
        (fastLog2(clampf(hz, kFilterCutoffMinHz, kFilterCutoffMaxHz)) - kMinLog) * kInvSpan);
}

inline uint8_t encodeMidiLfoRate7(float hz) noexcept {
    if (hz <= kLfoFreqMinHz + 1.0e-4f) {
        return 0u;
    }
    if (hz >= kLfoFreqMaxHz - 1.0e-2f) {
        return 127u;
    }
    constexpr float kMinLog = cxLog2Pos(kLfoFreqMinHz);
    constexpr float kInvSpan = 1.0f / cxLog2Pos(kLfoFreqMaxHz / kLfoFreqMinHz);
    return encodeMidiUnit7((fastLog2(clampf(hz, kLfoFreqMinHz, kLfoFreqMaxHz)) - kMinLog) *
                           kInvSpan);
}

inline uint8_t encodeMidiDuty7(float pw) noexcept {
    if (absf(pw - 0.50f) < 0.0025f) {
        return 64u;
    }
    return encodeMidiUnit7((clampf(pw, kPulseWidthMin, kPulseWidthMax) - kPulseWidthMin) *
                           (1.0f / (kPulseWidthMax - kPulseWidthMin)));
}

inline uint8_t encodeMidiBipolar7(float bi) noexcept {
    const float c = clampf(bi, -1.0f, 1.0f);
    if (absf(c) < 0.004f) {
        return 64u;
    }
    const float scaled = (c < 0.0f) ? (64.0f + c * 64.0f) : (64.0f + c * 63.0f);
    return static_cast<uint8_t>(clampf(scaled, 0.0f, 127.0f) + 0.5f);
}

inline void encodeMidiPitchCoarseFine7(float hz, float anchorHz, float fineSemis,
                                       uint8_t& outCoarse7, uint8_t& outFine7) noexcept {
    const float clampedHz = clampf(hz, kAudioFreqMinHz, kAudioFreqMaxHz);
    const float exactSemi =
        69.0f + 12.0f * fastLog2(clampf(clampedHz * (1.0f / 440.0f), 1.0e-4f, 64.0f));
    if (anchorHz > 0.0f) {
        const float anchSemi =
            69.0f + 12.0f * fastLog2(clampf(anchorHz * (1.0f / 440.0f), 1.0e-4f, 64.0f));
        const int32_t cNote = static_cast<int32_t>(anchSemi + ((anchSemi >= 0.0f) ? 0.5f : -0.5f));
        outCoarse7 = static_cast<uint8_t>((cNote < 0) ? 0 : ((cNote > 127) ? 127 : cNote));
        outFine7 = encodeMidiBipolar7(fineSemis);
        return;
    }
    const int32_t nearest = static_cast<int32_t>(exactSemi + ((exactSemi >= 0.0f) ? 0.5f : -0.5f));
    outCoarse7 = static_cast<uint8_t>((nearest < 0) ? 0 : ((nearest > 127) ? 127 : nearest));
    const float frac = clampf(exactSemi - static_cast<float>(nearest), -0.5f, 0.5f) * 2.0f;
    outFine7 = encodeMidiBipolar7(frac);
}

// Fixed 9-octave register ladder (`-4 .. 0 .. +4`) centered at `[231.63 .. 463.27 Hz)`
// (`327.58 Hz` geometric midpoint = exact `50.0%` visual center of `normalizeOscFreqIndicator01`),
// so Center Detent (`CC 64`) is ALWAYS in the center of the range while preserving each voice's
// exact musical note pitch-class, harmonic ratio, and fine detune cents.
inline constexpr float kMidiOctCenterMidHz = 327.5802f;
inline constexpr float kMidiOctCenterLoHz = 231.6342f;
inline constexpr float kMidiOctCenterHiHz = 463.2684f;

inline int8_t extractMidiFixedOctave9(float hz, float& outCenterMantissaHz) noexcept {
    const float cHz = clampf(hz, kAudioFreqMinHz, kAudioFreqMaxHz);
    const float relOct = fastLog2(cHz * (1.0f / kMidiOctCenterLoHz));
    int32_t trueOct = static_cast<int32_t>(relOct);
    if (static_cast<float>(trueOct) > relOct) {
        --trueOct;
    }
    float mantHz = cHz * fastExp2(static_cast<float>(-trueOct));
    if (mantHz >= kMidiOctCenterHiHz) {
        mantHz *= 0.5f;
        ++trueOct;
    } else if (mantHz < kMidiOctCenterLoHz) {
        mantHz *= 2.0f;
        --trueOct;
    }
    outCenterMantissaHz = clampf(mantHz, kMidiOctCenterLoHz, kMidiOctCenterHiHz);
    const int32_t clampedOct = (trueOct < -4) ? -4 : ((trueOct > 4) ? 4 : trueOct);
    return static_cast<int8_t>(clampedOct);
}

inline int8_t encodeMidiFixedOctaveIndex9(float hz) noexcept {
    float dummyMantHz = kMidiOctCenterMidHz;
    return extractMidiFixedOctave9(hz, dummyMantHz);
}

inline constexpr int8_t decodeMidiOctaveShift9(uint8_t val7) noexcept {
    const uint8_t v = static_cast<uint8_t>(val7 & 0x7Fu);
    return (v <= 14u)    ? -4
           : (v <= 28u)  ? -3
           : (v <= 42u)  ? -2
           : (v <= 56u)  ? -1
           : (v <= 71u)  ? 0
           : (v <= 85u)  ? 1
           : (v <= 99u)  ? 2
           : (v <= 113u) ? 3
                         : 4;
}

inline constexpr uint8_t encodeMidiOctaveShift7(int8_t octShift) noexcept {
    return (octShift <= -4)   ? 0u
           : (octShift == -3) ? 21u
           : (octShift == -2) ? 36u
           : (octShift == -1) ? 50u
           : (octShift == 0)  ? 64u
           : (octShift == 1)  ? 78u
           : (octShift == 2)  ? 92u
           : (octShift == 3)  ? 106u
                              : 127u;
}

inline uint8_t encodeMidiLfoTarget7(LfoTarget tgt, bool isSubB) noexcept {
    const size_t cnt = isSubB ? kNumLfoBTargets : kNumLfoATargets;
    const size_t idx = (static_cast<size_t>(tgt) < cnt) ? static_cast<size_t>(tgt) : 0u;
    return encodeMidiUnit7(static_cast<float>(idx) / static_cast<float>(cnt - 1u));
}

inline constexpr LfoTarget decodeMidiLfoTarget(uint8_t val7, bool isSubB) noexcept {
    const uint32_t maxIdx =
        static_cast<uint32_t>((isSubB ? kNumLfoBTargets : kNumLfoATargets) - 1u);
    const uint32_t idx = (static_cast<uint32_t>(val7 & 0x7Fu) * maxIdx + 63u) / 127u;
    return static_cast<LfoTarget>((idx <= maxIdx) ? idx : maxIdx);
}

// Industry-standard hardware synth MIDI CC transmitter (`[GLO] -> MIDI Out = OFF / ON`):
//   - Emits zero bytes when `OFF`, zero Soft-Thru echo of incoming MIDI, and zero external
//     controller button/pad LED traffic.
//   - When `ON`, primes silently to the current patch and transmits lossless, coalesced `0..127`
//     continuous CCs strictly when synthesis parameters change locally on the FM-1.
class MidiOutEngine {
  public:
    static constexpr size_t kNumMainCcSlots = 128u;
    static constexpr size_t kNumLfoBCcSlots = 16u; // Keybed-Ch CC 102..117
    static constexpr size_t kTotalSlots = kNumMainCcSlots + kNumLfoBCcSlots;

    void reset() noexcept;
    void notifyIncomingCc(uint8_t cc, uint8_t val7) noexcept;
    void notifyIncomingKeybedCc(uint8_t cc, uint8_t val7) noexcept;
    void clearIncomingSuppression() noexcept { rxSuppressTicks_.fill(0u); }
    void suppressNextDiff() noexcept { primed_ = false; }
    void step(float dtSec, const MidiOutSyncInput& in) noexcept;

    bool pop(MidiShortMsg& out) noexcept;
    uint32_t popPacked() noexcept;

  private:
    void writeSlot(size_t slot, uint8_t val7, bool primeOnly) noexcept;

    std::array<uint8_t, kTotalSlots> desired_{};
    std::array<uint8_t, kTotalSlots> sent_{};
    std::array<uint8_t, kTotalSlots> rxSuppressTicks_{};
    uint8_t scanCursor_ = 0u;
    uint8_t mainCcStatus_ = 0xB0u;
    uint8_t keybedCcStatus_ = 0u;
    uint8_t lastCcOutCh_ = 0xFFu;
    uint8_t lastKeybedCh_ = 0xFFu;
    bool outEnabled_ = false;
    bool primed_ = false;
};

} // namespace ruido
