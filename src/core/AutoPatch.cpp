#include "core/AutoPatch.h"

#include "core/DspMath.h"

namespace ruido {

namespace {

// 16 musical root frequencies spanning C1 (32.70 Hz) through F3 (174.61 Hz) across dark minor
// and open modal tonalities.
inline constexpr std::array<float, 16> kMusicalRootHz = {
    32.70f, 36.71f, 41.20f, 43.65f, 49.00f,  55.00f,  61.74f,  65.41f,
    73.42f, 82.41f, 87.31f, 98.00f, 110.00f, 130.81f, 146.83f, 174.61f,
};

inline constexpr std::array<std::array<float, 4>, 4> kDroneIntervals = {{
    {1.0f, 2.0f, 3.0f, 5.0f},
    {1.0f, 1.5f, 2.0f, 3.0f},
    {1.0f, 2.0f, 3.0f, 4.0f},
    {1.0f, 1.5f, 2.5f, 4.0f},
}};

// Just/equal hybrid 4-note chord voicings: maj9, min9, sus2/add9, min7, maj7, open 5th+9th.
inline constexpr std::array<std::array<float, 4>, 6> kChordVoicings = {{
    {1.0f, 1.500f, 2.500f, 2.250f}, // maj9
    {1.0f, 1.500f, 2.400f, 2.250f}, // min9
    {1.0f, 1.500f, 2.000f, 2.250f}, // sus2 / add9
    {1.0f, 1.200f, 1.500f, 1.800f}, // min7
    {1.0f, 1.250f, 1.500f, 1.875f}, // maj7
    {1.0f, 1.500f, 2.250f, 3.000f}, // open 5th+9th
}};

inline constexpr std::array<std::array<float, 4>, 4> kStarvedIntervals = {{
    {1.0f, 1.0f, 1.5f, 1.067f},   // thick unison/fifth + tense m2 rub
    {1.0f, 2.0f, 1.5f, 1.414f},   // octave/fifth + tritone
    {1.0f, 0.5f, 1.5f, 2.12f},    // sub + fifth + gritty upper clash
    {1.0f, 1.498f, 2.0f, 2.828f}, // power stack + tritone octave
}};

inline constexpr std::array<std::array<float, 4>, 4> kAcidIntervals = {{
    {1.0f, 2.0f, 1.5f, 4.0f},
    {1.0f, 0.5f, 2.0f, 3.0f},
    {1.0f, 1.5f, 2.0f, 2.4f},
    {1.0f, 2.0f, 3.0f, 1.25f},
}};

inline constexpr std::array<std::array<float, 4>, 3> kChoirIntervals = {{
    {1.0f, 1.0f, 1.5f, 2.0f},
    {1.0f, 2.0f, 2.0f, 1.5f},
    {1.0f, 1.25f, 1.5f, 2.0f},
}};

inline constexpr std::array<float, 5> kPulseRateMults = {
    1.0f, 1.5f, 2.0f, 3.0f, 4.0f,
};

inline uint32_t splitmix32(uint32_t x) noexcept {
    x += 0x9E3779B9u;
    x = (x ^ (x >> 16u)) * 0x85EBCA6Bu;
    x = (x ^ (x >> 13u)) * 0xC2B2AE35u;
    return x ^ (x >> 16u);
}

inline void initVoiceNeutral(VoiceParams& vp) noexcept {
    vp = VoiceParams{};
    vp.hpCutoffHz = kFilterCutoffMinHz;
    vp.lpCutoffHz = kFilterCutoffMaxHz;
    vp.hpResonance = 0.0f;
    vp.lpResonance = 0.0f;
    vp.muted = false;
}

} // namespace

void AutoPatchEngine::reset(uint32_t seed) noexcept {
    rngState_ = (seed != 0u) ? splitmix32(seed) : 0x52554944u;
    if (rngState_ == 0u) {
        rngState_ = 0x52554944u;
    }
    clearUndo();
    lastArchetype_ = 0xFFu;
}

void AutoPatchEngine::clearUndo() noexcept {
    undoHead_ = 0u;
    undoCount_ = 0u;
}

void AutoPatchEngine::stirEntropy(uint32_t bits) noexcept {
    const uint32_t mixed = splitmix32(rngState_ ^ bits);
    rngState_ = (mixed != 0u) ? mixed : 0x52554944u;
}

void AutoPatchEngine::pushUndo(const PatchSnapshot& snap, uint8_t activeSlot, bool wasDirty,
                               uint8_t prevRollNum) noexcept {
    undoRing_[undoHead_] = {
        snap,
        static_cast<uint8_t>(activeSlot & 3u),
        static_cast<uint8_t>(wasDirty ? 1u : 0u),
        lastArchetype_,
        prevRollNum,
    };
    undoHead_ = static_cast<uint8_t>((undoHead_ + 1u) % kUndoCapacity);
    if (undoCount_ < kUndoCapacity) {
        ++undoCount_;
    }
}

bool AutoPatchEngine::popUndo(ArpUndoEntry& outEntry) noexcept {
    if (undoCount_ == 0u) {
        return false;
    }
    undoHead_ = static_cast<uint8_t>((undoHead_ + kUndoCapacity - 1u) % kUndoCapacity);
    outEntry = undoRing_[undoHead_];
    --undoCount_;
    lastArchetype_ = outEntry.prevArchetype;
    return true;
}

uint32_t AutoPatchEngine::nextU32() noexcept {
    uint32_t x = rngState_;
    if (x == 0u) {
        x = 0x52554944u;
    }
    x ^= x << 13u;
    x ^= x >> 17u;
    x ^= x << 5u;
    rngState_ = x;
    return splitmix32(x);
}

float AutoPatchEngine::rand01() noexcept {
    return static_cast<float>(nextU32() >> 8u) * (1.0f / 16777216.0f);
}

float AutoPatchEngine::randRange(float lo, float hi) noexcept {
    return lo + rand01() * (hi - lo);
}

float AutoPatchEngine::randLog(float lo, float hi) noexcept {
    const float la = fastLog2((lo > 1.0e-4f) ? lo : 1.0e-4f);
    const float lb = fastLog2((hi > 1.0e-4f) ? hi : 1.0e-4f);
    return fastExp2(la + rand01() * (lb - la));
}

size_t AutoPatchEngine::randIndex(size_t count) noexcept {
    if (count <= 1u) {
        return 0u;
    }
    return static_cast<size_t>(nextU32() % static_cast<uint32_t>(count));
}

ArpArchetype AutoPatchEngine::generateNext(PatchFrame& outPatch) noexcept {
    outPatch = PatchFrame{};
    for (VoiceParams& vp : outPatch.voices) {
        initVoiceNeutral(vp);
    }

    constexpr size_t kNumArch = static_cast<size_t>(ArpArchetype::Count);
    uint8_t nextIdx = 0u;
    if (lastArchetype_ < kNumArch) {
        const size_t pick = randIndex(kNumArch - 1u);
        nextIdx = static_cast<uint8_t>((pick >= lastArchetype_) ? (pick + 1u) : pick);
    } else {
        nextIdx = static_cast<uint8_t>(randIndex(kNumArch));
    }

    const auto arch = static_cast<ArpArchetype>(nextIdx);
    switch (arch) {
    case ArpArchetype::Drone:
        fillDrone(outPatch);
        break;
    case ArpArchetype::Chord:
        fillChord(outPatch);
        break;
    case ArpArchetype::Sub:
        fillSub(outPatch);
        break;
    case ArpArchetype::Starved:
        fillStarved(outPatch);
        break;
    case ArpArchetype::Acid:
        fillAcid(outPatch);
        break;
    case ArpArchetype::Choir:
        fillChoir(outPatch);
        break;
    case ArpArchetype::Pulse:
        fillPulse(outPatch);
        break;
    case ArpArchetype::Bent:
        fillBent(outPatch);
        break;
    case ArpArchetype::Count:
        fillDrone(outPatch);
        break;
    }

    sanitizePatch(outPatch);
    lastArchetype_ = nextIdx;
    return arch;
}

void AutoPatchEngine::fillDrone(PatchFrame& out) noexcept {
    const float rootHz = kMusicalRootHz[2u + randIndex(10u)]; // 41.2 .. 98.0 Hz
    const auto& ivs = kDroneIntervals[randIndex(kDroneIntervals.size())];
    out.circuitCoupling = randRange(0.14f, 0.32f);

    static constexpr std::array<LfoTarget, 4> kTargetsA = {
        LfoTarget::LpCutoff,
        LfoTarget::LpCutoff,
        LfoTarget::PulseWidth,
        LfoTarget::PulseWidth,
    };
    static constexpr std::array<LfoTarget, 4> kTargetsB = {
        LfoTarget::PulseWidth,
        LfoTarget::Pan,
        LfoTarget::Amplitude,
        LfoTarget::Pan,
    };
    const float panSign = (rand01() < 0.5f) ? 1.0f : -1.0f;

    for (size_t v = 0u; v < kNumOscillators; ++v) {
        VoiceParams& vp = out.voices[v];
        const float detune = 1.0f + randRange(-0.007f, 0.007f);
        vp.frequencyHz = rootHz * ivs[v] * detune;
        vp.pulseWidth = randRange(0.32f, 0.68f);
        vp.drift = randRange(0.08f, 0.24f);
        vp.amplitude = (v < 2u) ? randRange(0.56f, 0.70f) : randRange(0.34f, 0.54f);
        vp.pan = (v == 0u) ? randRange(-0.18f, 0.18f)
                           : panSign * ((v & 1u) != 0u ? 1.0f : -1.0f) * randRange(0.35f, 0.78f);

        if (v < 2u) {
            vp.lpCutoffHz = randLog(520.0f, 2200.0f);
            vp.lpResonance = randRange(0.28f, 0.48f);
        } else {
            vp.hpCutoffHz = (rand01() < 0.65f) ? randLog(80.0f, 420.0f) : kFilterCutoffMinHz;
            vp.hpResonance = (vp.hpCutoffHz > 10.0f) ? randRange(0.12f, 0.34f) : 0.0f;
            vp.lpCutoffHz = (rand01() < 0.5f) ? randLog(2400.0f, 9500.0f) : kFilterCutoffMaxHz;
            vp.lpResonance = (vp.lpCutoffHz < 16000.0f) ? randRange(0.16f, 0.36f) : 0.0f;
        }

        vp.lfoTarget = kTargetsA[v];
        vp.lfoShape = randRange(0.0f, 0.35f);
        vp.lfoRateHz = randLog(0.12f, 1.35f);
        vp.lfoDepth = randRange(0.20f, 0.48f);

        vp.lfoBTarget = kTargetsB[v];
        vp.lfoBShape = randRange(0.0f, 0.30f);
        vp.lfoBRateHz = randLog(0.16f, 1.60f);
        vp.lfoBDepth = randRange(0.18f, 0.40f);
    }
}

void AutoPatchEngine::fillChord(PatchFrame& out) noexcept {
    const float rootHz = kMusicalRootHz[5u + randIndex(9u)]; // 55.0 .. 146.83 Hz
    const auto& ivs = kChordVoicings[randIndex(kChordVoicings.size())];
    out.circuitCoupling = randRange(0.12f, 0.28f);
    const float basePan = (rand01() < 0.5f) ? -1.0f : 1.0f;

    for (size_t v = 0u; v < kNumOscillators; ++v) {
        VoiceParams& vp = out.voices[v];
        vp.frequencyHz = rootHz * ivs[v] * (1.0f + randRange(-0.004f, 0.004f));
        vp.pulseWidth = randRange(0.34f, 0.66f);
        vp.drift = randRange(0.14f, 0.34f);
        vp.amplitude = (v == 0u) ? randRange(0.58f, 0.70f) : randRange(0.46f, 0.64f);
        vp.pan = (v == 0u) ? randRange(-0.15f, 0.15f)
                           : basePan * ((v & 1u) != 0u ? 1.0f : -1.0f) *
                                 randRange(0.35f + 0.12f * static_cast<float>(v), 0.80f);

        vp.lpCutoffHz = randLog(620.0f, 2800.0f);
        vp.lpResonance = randRange(0.24f, 0.46f);
        if (v >= 2u && rand01() < 0.45f) {
            vp.hpCutoffHz = randLog(60.0f, 220.0f);
            vp.hpResonance = randRange(0.10f, 0.28f);
        }

        vp.lfoTarget = (v < 3u) ? LfoTarget::LpCutoff : LfoTarget::PulseWidth;
        vp.lfoShape = randRange(0.0f, 0.28f);
        vp.lfoRateHz = randLog(0.15f, 0.95f);
        vp.lfoDepth = randRange(0.22f, 0.44f);

        const bool swellLfo = ((v & 1u) != 0u && rand01() < 0.55f);
        vp.lfoBTarget =
            swellLfo ? LfoTarget::LfoADepth : ((v < 2u) ? LfoTarget::PulseWidth : LfoTarget::Pan);
        vp.lfoBShape = randRange(0.0f, 0.25f);
        vp.lfoBRateHz = randLog(0.12f, 1.10f);
        vp.lfoBDepth = randRange(0.20f, 0.40f);
    }
}

void AutoPatchEngine::fillSub(PatchFrame& out) noexcept {
    const float rootHz = kMusicalRootHz[randIndex(8u)]; // 32.70 .. 65.41 Hz
    out.circuitCoupling = randRange(0.18f, 0.40f);

    // OSC 1: Deep centered sub anchor
    VoiceParams& sub = out.voices[0];
    sub.frequencyHz = rootHz;
    sub.pulseWidth = randRange(0.42f, 0.58f);
    sub.drift = randRange(0.04f, 0.12f);
    sub.lpCutoffHz = randLog(180.0f, 520.0f);
    sub.lpResonance = randRange(0.20f, 0.45f);
    sub.amplitude = randRange(0.66f, 0.76f);
    sub.pan = randRange(-0.10f, 0.10f);
    sub.lfoTarget = LfoTarget::LpCutoff;
    sub.lfoShape = randRange(0.0f, 0.25f);
    sub.lfoRateHz = randLog(0.15f, 0.85f);
    sub.lfoDepth = randRange(0.16f, 0.34f);
    sub.lfoBTarget = LfoTarget::PulseWidth;
    sub.lfoBRateHz = randLog(0.20f, 1.10f);
    sub.lfoBDepth = randRange(0.12f, 0.26f);

    // OSC 2: Octave or fifth weight
    VoiceParams& mid = out.voices[1];
    mid.frequencyHz =
        rootHz * ((rand01() < 0.55f) ? 2.0f : 1.5f) * (1.0f + randRange(-0.004f, 0.004f));
    mid.pulseWidth = randRange(0.28f, 0.62f);
    mid.drift = randRange(0.08f, 0.20f);
    mid.lpCutoffHz = randLog(420.0f, 1450.0f);
    mid.lpResonance = randRange(0.22f, 0.46f);
    mid.amplitude = randRange(0.48f, 0.64f);
    mid.pan = randRange(-0.28f, 0.28f);
    mid.lfoTarget = LfoTarget::LpCutoff;
    mid.lfoShape = randRange(0.0f, 0.30f);
    mid.lfoRateHz = randLog(0.25f, 1.40f);
    mid.lfoDepth = randRange(0.20f, 0.42f);
    mid.lfoBTarget = LfoTarget::PulseWidth;
    mid.lfoBRateHz = randLog(0.30f, 1.80f);
    mid.lfoBDepth = randRange(0.18f, 0.35f);

    // OSC 3 & 4: High crystalline shimmer harmonics
    static constexpr std::array<float, 5> kShimmerMults = {4.0f, 5.0f, 6.0f, 7.5f, 9.0f};
    const float panSide = (rand01() < 0.5f) ? -1.0f : 1.0f;
    for (size_t v = 2u; v < kNumOscillators; ++v) {
        VoiceParams& vp = out.voices[v];
        const float mult = kShimmerMults[randIndex(kShimmerMults.size())];
        vp.frequencyHz = rootHz * mult * (1.0f + randRange(-0.008f, 0.008f));
        vp.pulseWidth = randRange(0.15f, 0.38f);
        vp.drift = randRange(0.14f, 0.32f);
        vp.hpCutoffHz = randLog(360.0f, 1750.0f);
        vp.hpResonance = randRange(0.18f, 0.42f);
        vp.lpCutoffHz = randLog(3200.0f, 12000.0f);
        vp.lpResonance = randRange(0.14f, 0.34f);
        vp.amplitude = randRange(0.32f, 0.48f);
        vp.pan = panSide * (v == 2u ? 1.0f : -1.0f) * randRange(0.55f, 0.88f);
        vp.lfoTarget = (v == 2u) ? LfoTarget::Pan : LfoTarget::Amplitude;
        vp.lfoShape = randRange(0.0f, 0.35f);
        vp.lfoRateHz = randLog(0.28f, 2.10f);
        vp.lfoDepth = randRange(0.28f, 0.52f);
        vp.lfoBTarget = (v == 2u) ? LfoTarget::PulseWidth : LfoTarget::Pan;
        vp.lfoBShape = randRange(0.0f, 0.30f);
        vp.lfoBRateHz = randLog(0.22f, 1.65f);
        vp.lfoBDepth = randRange(0.22f, 0.44f);
    }
}

void AutoPatchEngine::fillStarved(PatchFrame& out) noexcept {
    const float rootHz = kMusicalRootHz[1u + randIndex(9u)]; // 36.71 .. 82.41 Hz
    const auto& ivs = kStarvedIntervals[randIndex(kStarvedIntervals.size())];
    out.circuitCoupling = randRange(0.44f, 0.70f);

    for (size_t v = 0u; v < kNumOscillators; ++v) {
        VoiceParams& vp = out.voices[v];
        vp.frequencyHz = rootHz * ivs[v] * (1.0f + randRange(-0.015f, 0.015f));
        vp.pulseWidth = (rand01() < 0.5f) ? randRange(0.14f, 0.34f) : randRange(0.66f, 0.86f);
        vp.drift = randRange(0.16f, 0.42f);
        vp.amplitude = (v < 2u) ? randRange(0.64f, 0.80f) : randRange(0.48f, 0.68f);
        vp.pan = (v == 0u) ? randRange(-0.22f, 0.22f)
                           : ((v & 1u) != 0u ? -1.0f : 1.0f) * randRange(0.32f, 0.76f);

        if (v < 2u) {
            vp.lpCutoffHz = randLog(420.0f, 2400.0f);
            vp.lpResonance = randRange(0.30f, 0.52f);
        } else {
            vp.hpCutoffHz = randLog(90.0f, 650.0f);
            vp.hpResonance = randRange(0.28f, 0.50f);
            vp.lpCutoffHz = randLog(1600.0f, 7500.0f);
            vp.lpResonance = randRange(0.26f, 0.48f);
        }

        vp.lfoTarget = (v == 3u) ? LfoTarget::Pitch
                                 : ((v == 1u) ? LfoTarget::PulseWidth : LfoTarget::LpCutoff);
        const bool isFilterLfo = (vp.lfoTarget == LfoTarget::LpCutoff);
        vp.lfoShape = isFilterLfo ? randRange(0.18f, 0.58f) : randRange(0.35f, 0.92f);
        vp.lfoRateHz = isFilterLfo ? randLog(0.30f, 3.60f) : randLog(0.40f, 6.20f);
        vp.lfoDepth = (v == 3u) ? randRange(0.14f, 0.34f) : randRange(0.22f, 0.50f);

        vp.lfoBTarget = (v == 0u) ? LfoTarget::Amplitude : LfoTarget::LfoARate;
        vp.lfoBShape = randRange(0.20f, 0.85f);
        vp.lfoBRateHz = randLog(0.22f, 2.80f);
        vp.lfoBDepth = randRange(0.18f, 0.40f);
    }
}

void AutoPatchEngine::fillAcid(PatchFrame& out) noexcept {
    const float rootHz = kMusicalRootHz[4u + randIndex(9u)]; // 49.0 .. 110.0 Hz
    const auto& ivs = kAcidIntervals[randIndex(kAcidIntervals.size())];
    out.circuitCoupling = randRange(0.15f, 0.38f);

    for (size_t v = 0u; v < kNumOscillators; ++v) {
        VoiceParams& vp = out.voices[v];
        vp.frequencyHz = rootHz * ivs[v] * (1.0f + randRange(-0.005f, 0.005f));
        vp.pulseWidth = randRange(0.14f, 0.46f);
        vp.drift = randRange(0.04f, 0.16f);
        vp.amplitude = (v == 0u) ? randRange(0.62f, 0.78f) : randRange(0.42f, 0.64f);
        vp.pan = (v == 0u) ? randRange(-0.14f, 0.14f)
                           : ((v & 1u) != 0u ? 1.0f : -1.0f) * randRange(0.28f, 0.72f);

        vp.lpCutoffHz = randLog(260.0f, 1600.0f);
        vp.lpResonance = randRange(0.48f, 0.66f);
        if (v == 1u || v == 2u) {
            vp.hpCutoffHz = randLog(65.0f, 340.0f);
            vp.hpResonance = randRange(0.25f, 0.48f);
        }

        static constexpr std::array<LfoTarget, 4> kAcidTargets = {
            LfoTarget::LpCutoff,
            LfoTarget::LpCutoff,
            LfoTarget::HpCutoff,
            LfoTarget::LpResonance,
        };
        vp.lfoTarget = kAcidTargets[v];
        vp.lfoShape = randRange(0.25f, 0.78f);
        vp.lfoRateHz = randLog(0.85f, 6.20f);
        vp.lfoDepth = randRange(0.36f, 0.68f);

        vp.lfoBTarget = (v < 2u) ? LfoTarget::LfoARate : LfoTarget::LfoADepth;
        vp.lfoBShape = randRange(0.0f, 0.50f);
        vp.lfoBRateHz = randLog(0.18f, 1.40f);
        vp.lfoBDepth = randRange(0.24f, 0.52f);
    }
}

void AutoPatchEngine::fillChoir(PatchFrame& out) noexcept {
    const float rootHz = kMusicalRootHz[7u + randIndex(9u)]; // 65.41 .. 174.61 Hz
    const auto& ivs = kChoirIntervals[randIndex(kChoirIntervals.size())];
    out.circuitCoupling = randRange(0.10f, 0.26f);

    static constexpr std::array<float, 4> kFormantHpLo = {160.0f, 340.0f, 620.0f, 950.0f};
    static constexpr std::array<float, 4> kFormantHpHi = {320.0f, 620.0f, 1100.0f, 1600.0f};
    static constexpr std::array<float, 4> kSpreadPans = {-0.72f, -0.24f, 0.24f, 0.72f};

    for (size_t v = 0u; v < kNumOscillators; ++v) {
        VoiceParams& vp = out.voices[v];
        vp.frequencyHz = rootHz * ivs[v] * (1.0f + randRange(-0.015f, 0.015f));
        vp.pulseWidth = randRange(0.36f, 0.64f);
        vp.drift = randRange(0.12f, 0.30f);
        vp.hpCutoffHz = randLog(kFormantHpLo[v], kFormantHpHi[v]);
        vp.hpResonance = randRange(0.42f, 0.58f);
        vp.lpCutoffHz = vp.hpCutoffHz * randRange(1.85f, 3.80f);
        vp.lpResonance = randRange(0.42f, 0.60f);
        vp.amplitude = randRange(0.48f, 0.66f);
        vp.pan = kSpreadPans[v] + randRange(-0.12f, 0.12f);

        vp.lfoTarget = ((v & 1u) == 0u) ? LfoTarget::LpCutoff : LfoTarget::HpCutoff;
        vp.lfoShape = (rand01() < 0.5f) ? randRange(0.0f, 0.22f) : randRange(0.75f, 1.0f);
        vp.lfoRateHz = randLog(0.08f, 0.75f);
        vp.lfoDepth = randRange(0.24f, 0.48f);

        vp.lfoBTarget = ((v & 1u) == 0u) ? LfoTarget::HpCutoff : LfoTarget::Pan;
        vp.lfoBShape = randRange(0.0f, 0.30f);
        vp.lfoBRateHz = randLog(0.12f, 0.90f);
        vp.lfoBDepth = randRange(0.20f, 0.42f);
    }
}

void AutoPatchEngine::fillPulse(PatchFrame& out) noexcept {
    const float rootHz = kMusicalRootHz[5u + randIndex(8u)]; // 55.0 .. 130.81 Hz
    const auto& ivs = kChordVoicings[randIndex(kChordVoicings.size())];
    const float baseLfoHz = randLog(0.75f, 2.10f);
    out.circuitCoupling = randRange(0.12f, 0.32f);

    for (size_t v = 0u; v < kNumOscillators; ++v) {
        VoiceParams& vp = out.voices[v];
        vp.frequencyHz = rootHz * ivs[v] * (1.0f + randRange(-0.005f, 0.005f));
        vp.pulseWidth = randRange(0.18f, 0.52f);
        vp.drift = randRange(0.06f, 0.20f);
        vp.amplitude = (v == 0u) ? randRange(0.56f, 0.70f) : randRange(0.44f, 0.62f);
        vp.pan = (v == 0u) ? randRange(-0.20f, 0.20f)
                           : ((v & 1u) != 0u ? -1.0f : 1.0f) * randRange(0.40f, 0.85f);

        vp.lpCutoffHz = (v < 2u) ? randLog(750.0f, 3400.0f) : randLog(1800.0f, 8200.0f);
        vp.lpResonance = randRange(0.26f, 0.48f);
        if (v >= 2u) {
            vp.hpCutoffHz = randLog(90.0f, 360.0f);
            vp.hpResonance = randRange(0.12f, 0.32f);
        }

        const float mult = kPulseRateMults[randIndex(kPulseRateMults.size())];
        vp.lfoTarget = (v == 0u) ? LfoTarget::LpCutoff : LfoTarget::Amplitude;
        vp.lfoShape = randRange(0.35f, 0.82f);
        vp.lfoRateHz = clampf(baseLfoHz * mult, 0.75f, 8.0f);
        vp.lfoDepth = randRange(0.38f, 0.68f);

        vp.lfoBTarget = (v < 2u) ? LfoTarget::LfoADepth : LfoTarget::Pan;
        vp.lfoBShape = randRange(0.0f, 0.35f);
        vp.lfoBRateHz = randLog(0.16f, 1.25f);
        vp.lfoBDepth = randRange(0.22f, 0.46f);
    }
}

void AutoPatchEngine::fillBent(PatchFrame& out) noexcept {
    const float rootHz = kMusicalRootHz[3u + randIndex(9u)]; // 43.65 .. 98.0 Hz
    out.circuitCoupling = randRange(0.28f, 0.64f);

    // OSC 1 stays grounded as a low harmonic anchor so Bent patches remain musical.
    VoiceParams& anchor = out.voices[0];
    anchor.frequencyHz = rootHz;
    anchor.pulseWidth = randRange(0.36f, 0.58f);
    anchor.drift = randRange(0.06f, 0.18f);
    anchor.lpCutoffHz = randLog(160.0f, 620.0f);
    anchor.lpResonance = randRange(0.28f, 0.50f);
    anchor.amplitude = randRange(0.64f, 0.76f);
    anchor.pan = randRange(-0.14f, 0.14f);
    anchor.lfoTarget = LfoTarget::PulseWidth;
    anchor.lfoShape = randRange(0.0f, 0.40f);
    anchor.lfoRateHz = randLog(0.25f, 2.20f);
    anchor.lfoDepth = randRange(0.18f, 0.40f);
    anchor.lfoBTarget = LfoTarget::LpCutoff;
    anchor.lfoBRateHz = randLog(0.15f, 1.20f);
    anchor.lfoBDepth = randRange(0.16f, 0.36f);

    static constexpr std::array<LfoTarget, 3> kAudioTargets = {
        LfoTarget::Pitch,
        LfoTarget::PulseWidth,
        LfoTarget::LpCutoff,
    };
    for (size_t v = 1u; v < kNumOscillators; ++v) {
        VoiceParams& vp = out.voices[v];
        vp.frequencyHz = rootHz * randRange(1.5f, 6.0f);
        vp.pulseWidth = randRange(0.16f, 0.78f);
        vp.drift = randRange(0.10f, 0.34f);
        if (v >= 2u) {
            vp.hpCutoffHz = randLog(120.0f, 900.0f);
            vp.hpResonance = randRange(0.18f, 0.46f);
        }
        vp.lpCutoffHz = randLog(1400.0f, 9500.0f);
        vp.lpResonance = randRange(0.24f, 0.50f);
        vp.amplitude = randRange(0.34f, 0.64f);
        vp.pan = ((v & 1u) != 0u ? -1.0f : 1.0f) * randRange(0.34f, 0.84f);

        vp.lfoTarget = kAudioTargets[(v - 1u) % kAudioTargets.size()];
        const bool isFilterLfo = (vp.lfoTarget == LfoTarget::LpCutoff);
        vp.lfoShape = randRange(0.0f, 0.42f);
        vp.lfoRateHz = isFilterLfo ? randLog(4.5f, 18.0f) : randLog(10.0f, 26.0f);
        vp.lfoDepth = randRange(0.22f, 0.52f);

        vp.lfoBTarget = isFilterLfo ? LfoTarget::LfoADepth : LfoTarget::LfoARate;
        vp.lfoBShape = randRange(0.0f, 0.55f);
        vp.lfoBRateHz = randLog(0.20f, 3.20f);
        vp.lfoBDepth = isFilterLfo ? randRange(0.24f, 0.58f) : randRange(0.18f, 0.42f);
    }
}

void AutoPatchEngine::sanitizePatch(PatchFrame& patch) noexcept {
    patch.circuitCoupling = clampf(patch.circuitCoupling, 0.0f, 1.0f);

    uint8_t audibleCount = 0u;
    float maxAmp = 0.0f;
    size_t maxVoiceIdx = 0u;

    for (size_t v = 0u; v < kNumOscillators; ++v) {
        VoiceParams& vp = patch.voices[v];
        vp.muted = false;
        vp.frequencyHz = clampf(vp.frequencyHz, kAudioFreqMinHz, kAudioFreqMaxHz);
        vp.pulseWidth = clampf(vp.pulseWidth, kPulseWidthMin, kPulseWidthMax);
        vp.drift = clampf(vp.drift, 0.0f, 1.0f);
        vp.hpCutoffHz = clampf(vp.hpCutoffHz, kFilterCutoffMinHz, kFilterCutoffMaxHz);
        vp.lpCutoffHz = clampf(vp.lpCutoffHz, kFilterCutoffMinHz, kFilterCutoffMaxHz);
        if (vp.hpCutoffHz > 10.0f && vp.lpCutoffHz < 20000.0f) {
            const float minLp =
                clampf(vp.hpCutoffHz * 1.55f, kFilterCutoffMinHz, kFilterCutoffMaxHz);
            if (vp.lpCutoffHz < minLp) {
                vp.lpCutoffHz = minLp;
            }
            if (vp.hpCutoffHz > vp.lpCutoffHz * (1.0f / 1.55f)) {
                vp.hpCutoffHz =
                    clampf(vp.lpCutoffHz * (1.0f / 1.55f), kFilterCutoffMinHz, kFilterCutoffMaxHz);
            }
        }
        vp.hpResonance = clampf(vp.hpResonance, 0.0f, (vp.hpCutoffHz > 3000.0f) ? 0.52f : 0.90f);
        vp.lpResonance = clampf(vp.lpResonance, 0.0f, (vp.lpCutoffHz > 4000.0f) ? 0.55f : 0.90f);
        vp.amplitude = clampf(vp.amplitude, 0.0f, 1.0f);
        vp.pan = clampf(vp.pan, -1.0f, 1.0f);
        vp.lfoRateHz = clampf(vp.lfoRateHz, kLfoFreqMinHz, kLfoFreqMaxHz);
        vp.lfoShape = clampf(vp.lfoShape, 0.0f, 1.0f);
        vp.lfoDepth = clampf(vp.lfoDepth, 0.0f, 1.0f);
        vp.lfoBRateHz = clampf(vp.lfoBRateHz, kLfoFreqMinHz, kLfoFreqMaxHz);
        vp.lfoBShape = clampf(vp.lfoBShape, 0.0f, 1.0f);
        vp.lfoBDepth = clampf(vp.lfoBDepth, 0.0f, 1.0f);

        if (static_cast<size_t>(vp.lfoTarget) >= kNumLfoATargets) {
            vp.lfoTarget = LfoTarget::LpCutoff;
        }
        if (static_cast<size_t>(vp.lfoBTarget) >= kNumLfoBTargets) {
            vp.lfoBTarget = LfoTarget::LpCutoff;
        }

        if (vp.amplitude >= 0.30f) {
            ++audibleCount;
        }
        if (vp.amplitude > maxAmp) {
            maxAmp = vp.amplitude;
            maxVoiceIdx = v;
        }
    }

    if (audibleCount < 3u) {
        for (size_t v = 0u; v < kNumOscillators && audibleCount < 3u; ++v) {
            if (patch.voices[v].amplitude < 0.32f) {
                patch.voices[v].amplitude = 0.36f;
                ++audibleCount;
                if (patch.voices[v].amplitude > maxAmp) {
                    maxAmp = patch.voices[v].amplitude;
                    maxVoiceIdx = v;
                }
            }
        }
    }
    if (maxAmp < 0.55f) {
        patch.voices[maxVoiceIdx].amplitude = 0.62f;
    }
}

} // namespace ruido
