#pragma once

#include "core/Config.h"
#include "core/GlobalConfig.h"
#include "core/Parameters.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace ruido {

// Transport-agnostic modular MIDI Note, Trigger & Expression engine (Core 0).
// Feeds non-destructive `MidiControlState` overlays across TRS MIDI In, USB-C MIDI, and BLE-MIDI
// without mutating stored `VoiceParams::frequencyHz` or dirtying `Scenes 1-4`.
class MidiNoteEngine {
  public:
    static constexpr uint8_t kDefaultDecayCc72 = 57u; // ~120 ms organic vactrol tail
    static constexpr float kPitchBendRangeSemitones = 2.0f;

    void reset() noexcept;

    // Synchronize `GLOBAL CONFIG` MIDI Note Mode & MIDI Channel; clears stuck gates on mode switch.
    void syncConfig(const GlobalConfigState& config) noexcept;

    // Process one MIDI 1.0 Channel Voice message (`0x80..0xEF`). Returns true if state changed.
    bool onMidiMessage(uint8_t statusByte, uint8_t data1, uint8_t data2) noexcept;

    // Write current non-destructive MIDI pitch, LPG gate/strike, and CC overlays into `state`.
    void apply(EngineControlState& state) const noexcept;

    // Populate live per-oscillator MIDI note, velocity, gate & strike telemetry for the SEQ screen.
    void fillHudNotes(const EngineControlState& state,
                      std::array<int8_t, kNumOscillators>& outNotes,
                      std::array<uint8_t, kNumOscillators>& outVel7, uint8_t& outHeldMask,
                      std::array<uint8_t, kNumOscillators>& outStrikeSeq) const noexcept;

    // Arm gated silence immediately when the user explicitly selects a MIDI Note Mode via SELECT.
    void armGateSession() noexcept { noteSessionActive_ = 1u; }

    // Clear transient MIDI note/gate/CC session when external MIDI cable goes silent.
    void clearSession() noexcept;

    // Reset non-destructive CC / Mod / Bend / Sustain performance overlays (CC 121 / CH 16 Note
    // 35).
    bool resetPerformanceControllers() noexcept;

    uint8_t baseDecayCc72() const noexcept { return baseDecayCc72_; }
    uint8_t ccFilterScream7() const noexcept { return ccFilterScream7_; }
    uint8_t ccHighPassSweep7() const noexcept { return ccHighPassSweep7_; }
    uint8_t ccLowPassDrop7() const noexcept { return ccLowPassDrop7_; }
    const std::array<uint8_t, kNumOscillators>& voiceMod7() const noexcept { return voiceMod7_; }

    bool isActive() const noexcept { return mode_ != MidiNoteMode::ClockOnly; }
    bool isGatedMode() const noexcept {
        return mode_ == MidiNoteMode::FourChGate || mode_ == MidiNoteMode::ChordGate ||
               mode_ == MidiNoteMode::PolyHocket || mode_ == MidiNoteMode::PingVoices;
    }

  private:
    struct MonoNoteStack {
        static constexpr size_t kCap = 6u;
        std::array<int8_t, kCap> notes{-1, -1, -1, -1, -1, -1};
        uint8_t count = 0u;

        void clear() noexcept {
            notes.fill(-1);
            count = 0u;
        }
        bool empty() const noexcept { return count == 0u; }
        int8_t top() const noexcept { return (count > 0u) ? notes[count - 1u] : -1; }
        void push(int8_t note) noexcept {
            remove(note);
            if (count >= kCap) {
                for (size_t i = 1u; i < kCap; ++i) {
                    notes[i - 1u] = notes[i];
                }
                count = static_cast<uint8_t>(kCap - 1u);
            }
            notes[count++] = note;
        }
        bool remove(int8_t note) noexcept {
            for (size_t i = 0u; i < count; ++i) {
                if (notes[i] == note) {
                    for (size_t j = i + 1u; j < count; ++j) {
                        notes[j - 1u] = notes[j];
                    }
                    --count;
                    notes[count] = -1;
                    return true;
                }
            }
            return false;
        }
    };

    void clearNotesAndGates() noexcept;
    void clearControllers() noexcept;
    uint16_t nextAgeSeq() noexcept;
    bool handleNoteOn(uint8_t ch, uint8_t note, uint8_t velocity) noexcept;
    bool handleNoteOff(uint8_t ch, uint8_t note) noexcept;
    bool handlePolyAftertouch(uint8_t ch, uint8_t note, uint8_t pressure) noexcept;
    bool handleChannelAftertouch(uint8_t ch, uint8_t pressure) noexcept;
    bool handlePitchBend(uint8_t ch, uint8_t lsb, uint8_t msb) noexcept;
    bool handleControlChange(uint8_t ch, uint8_t cc, uint8_t value) noexcept;
    bool resolveFourChVoice(uint8_t ch, size_t& outVoice) const noexcept;
    bool channelMatchesSingle(uint8_t ch) const noexcept;
    static float midiNoteToHz(int8_t note) noexcept;
    static float bendS14ToRatio(int16_t bendS14) noexcept;
    static float cc72ToDecaySec(uint8_t value) noexcept;

    std::array<MonoNoteStack, kNumOscillators> monoStacks_{};
    std::array<int16_t, kNumOscillators> voiceBendS14_{0, 0, 0, 0};
    std::array<uint16_t, kNumOscillators> voiceAge_{0u, 0u, 0u, 0u};
    std::array<int8_t, kNumOscillators> voiceNote_{-1, -1, -1, -1};
    std::array<uint8_t, kNumOscillators> voiceVel7_{0u, 0u, 0u, 0u};
    std::array<uint8_t, kNumOscillators> voiceMod7_{0u, 0u, 0u, 0u};
    std::array<uint8_t, kNumOscillators> voiceChAt7_{0u, 0u, 0u, 0u};
    std::array<uint8_t, kNumOscillators> voicePolyAt7_{0u, 0u, 0u, 0u};
    std::array<uint8_t, kNumOscillators> voiceDecayCc72_{kDefaultDecayCc72, kDefaultDecayCc72,
                                                         kDefaultDecayCc72, kDefaultDecayCc72};
    std::array<uint8_t, kNumOscillators> voiceStrikeSeq_{0u, 0u, 0u, 0u};
    uint16_t ageCounter_ = 0u;
    MidiNoteMode mode_ = MidiNoteMode::ChordGate;
    uint8_t midiChannel_ = 0u;
    uint8_t baseDecayCc72_ = kDefaultDecayCc72;
    uint8_t heldMask_ = 0u;
    uint8_t sustainedMask_ = 0u;
    uint8_t pedalMask_ = 0u;
    uint8_t rrCursor_ = 0u;
    int8_t chordRootNote_ = 60;
    uint8_t chordHasNote_ = 0u;
    uint8_t noteSessionActive_ = 0u;
    uint8_t ccFilterScream7_ = 0u;
    uint8_t ccHighPassSweep7_ = 0u;
    uint8_t ccLowPassDrop7_ = 0u;
};

} // namespace ruido
