#pragma once

#include "core/Parameters.h"
#include "core/SnapshotBank.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace ruido {

// Curated Automatic Ruido Patch (ARP) generator archetypes tailored to Ruido's 4-voice CMOS,
// dual Sallen-Key ZDF, 8-LFO, and shared-rail architecture.
// Internal synthesis archetypes for Automatic Ruido Patch (never surfaced by name in UI).
enum class ArpArchetype : uint8_t {
    Drone = 0,
    Chord = 1,
    Sub = 2,
    Starved = 3,
    Acid = 4,
    Choir = 5,
    Pulse = 6,
    Bent = 7,
    Count = 8,
};

// Compact 132-byte POD undo entry stored in AutoPatchEngine's fixed-capacity SRAM ring buffer.
struct ArpUndoEntry {
    PatchSnapshot snapshot{};
    uint8_t activeSlot = 0u;
    uint8_t wasDirty = 0u;
    uint8_t prevArchetype = 0xFFu;
    uint8_t prevRollNum = 0u;
};
static_assert(sizeof(ArpUndoEntry) == 132u, "ArpUndoEntry must be 132 bytes");
static_assert(__is_trivially_copyable(ArpUndoEntry), "ArpUndoEntry must remain trivially copyable");

// Curated musical patch generator and multi-step undo ring buffer for the ARP / SHIFT+ARP workflow.
class AutoPatchEngine {
  public:
    static constexpr size_t kUndoCapacity = 12u;

    AutoPatchEngine() noexcept { reset(); }

    void reset(uint32_t seed = 0x52554944u) noexcept;
    void clearUndo() noexcept;

    // Mix live timing/signal entropy into PRNG state without allowing zero lockup.
    void stirEntropy(uint32_t bits) noexcept;

    // Push a patch snapshot onto the undo ring (overwrites oldest entry when full).
    void pushUndo(const PatchSnapshot& snap, uint8_t activeSlot, bool wasDirty,
                  uint8_t prevRollNum = 0u) noexcept;

    // Pop the most recent undo snapshot; returns false if the undo stack is empty.
    bool popUndo(ArpUndoEntry& outEntry) noexcept;

    uint8_t undoCount() const noexcept { return undoCount_; }
    bool canUndo() const noexcept { return undoCount_ > 0u; }

    // Generate the next curated 4-oscillator patch, avoiding back-to-back archetype repeats.
    ArpArchetype generateNext(PatchFrame& outPatch) noexcept;

  private:
    uint32_t nextU32() noexcept;
    float rand01() noexcept;
    float randRange(float lo, float hi) noexcept;
    float randLog(float lo, float hi) noexcept;
    size_t randIndex(size_t count) noexcept;

    void fillDrone(PatchFrame& out) noexcept;
    void fillChord(PatchFrame& out) noexcept;
    void fillSub(PatchFrame& out) noexcept;
    void fillStarved(PatchFrame& out) noexcept;
    void fillAcid(PatchFrame& out) noexcept;
    void fillChoir(PatchFrame& out) noexcept;
    void fillPulse(PatchFrame& out) noexcept;
    void fillBent(PatchFrame& out) noexcept;
    static void sanitizePatch(PatchFrame& patch) noexcept;

    std::array<ArpUndoEntry, kUndoCapacity> undoRing_{};
    uint32_t rngState_ = 0x52554944u;
    uint8_t undoHead_ = 0u;
    uint8_t undoCount_ = 0u;
    uint8_t lastArchetype_ = 0xFFu;
};

} // namespace ruido
