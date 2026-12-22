#pragma once

#include "core/ControlSurface.h"
#include "core/Parameters.h"

#include <array>
#include <cstdint>

namespace ruido {

// 4-Track Oscillator MIDI Note Monitor rendered on the SEQ page (`HudMode::MidiSeq`).
// Displays which oscillator (`OSC 1..4`) plays each incoming MIDI note, exact Note On -> Off
// gate bars with auto-centered per-lane pitch contour on a 1-bar beat grid synced to incoming
// MIDI clock, and live per-voice note readouts on the right edge.
class HudMidiSeqView {
  public:
    using CoProcYieldFn = void (*)() noexcept;

    void reset() noexcept;
    void clearImmediate() noexcept;

    static constexpr bool isActive(const HudState& hud) noexcept {
        return hud.opacity > 0.004f && !hud.shiftHeld &&
               (hud.seqPageOpen || (hud.mode == HudMode::MidiSeq && hud.opacity >= 0.99f));
    }

    void update(float dtClamped, const EngineControlState& control, const HudState& hud,
                float rhythmPhase01) noexcept;

    void compositeStrip(int y0, int y1, uint8_t* lumBuf, uint8_t uiAlpha8, uint8_t vizAlpha8,
                        const EngineControlState& control, const HudState& hud,
                        CoProcYieldFn coProcYield = nullptr) const noexcept;

    float phase() const noexcept { return phase_; }
    bool hasResidualPhase() const noexcept { return phase_ > 0.002f; }

  private:
    static constexpr size_t kBarsPerLane = 10u;
    static constexpr uint8_t kBarActive = 1u << 0u;
    static constexpr uint8_t kBarHeld = 1u << 1u;

    struct NoteBar {
        uint16_t ageStartMs = 0u; // Age of Note On in ms relative to current frame (0 = playhead)
        uint16_t ageEndMs = 0u;   // Age of Note Off in ms relative to current frame (0 while held)
        int8_t note = -1;
        uint8_t vel7 = 0u;
        uint8_t flags = 0u;
        uint8_t pad = 0u;
    };

    void closeHeldBars(size_t v) noexcept;
    void pushBar(size_t v, int8_t note, uint8_t vel7, bool held) noexcept;

    std::array<std::array<NoteBar, kBarsPerLane>, kNumOscillators> lanes_{};
    std::array<uint8_t, kNumOscillators> writeIdx_{0u, 0u, 0u, 0u};
    std::array<uint8_t, kNumOscillators> lastStrikeSeq_{0u, 0u, 0u, 0u};
    std::array<float, kNumOscillators> voiceGlow_{0.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, kNumOscillators> laneMidPitch_{52.0f, 52.0f, 52.0f, 52.0f};
    MidiNoteMode lastNoteMode_ = MidiNoteMode::ChordGate;
    float barPhase01_ = 0.0f;
    float barSec_ = 2.0f;
    float dtMsRem_ = 0.0f;
    float phase_ = 0.0f;
};

} // namespace ruido
