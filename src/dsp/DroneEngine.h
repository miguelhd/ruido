#pragma once

#include "core/Config.h"
#include "core/ParameterSmoother.h"
#include "core/Parameters.h"
#include "dsp/CircuitPatchMatrix.h"
#include "dsp/HalfBandDecimator.h"
#include "dsp/RhythmGateMatrix.h"
#include "dsp/SallenKeyFilter.h"
#include "dsp/SchmittOscillatorBank.h"
#include "dsp/VoiceFilterCoProcessor.h"
#include "dsp/VoiceLfoBank.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace ruido {

// Calibrated analog AR/AD VCA + upward velocity MS-20 filter accent helper for Core 1 MIDI voices.
RUIDO_ALWAYS_INLINE void stepMidiVoiceEnvelope(float subDtSec, bool stoppedSilent, uint8_t vBit,
                                               uint8_t gateHeldMask, uint8_t pingMask,
                                               float peakLevel, float decaySec,
                                               uint8_t& ioAttackMask, float& ioVcaEnv,
                                               float& ioAccentEnv) noexcept {
    if (stoppedSilent) {
        return;
    }
    if ((ioAttackMask & vBit) != 0u) {
        if (ioVcaEnv >= peakLevel) {
            ioAttackMask &= static_cast<uint8_t>(~vBit);
        } else {
            const float atk = 1.0f - fastExpNeg(subDtSec * (1.0f / 0.0014f));
            ioVcaEnv += (peakLevel * 1.28f - ioVcaEnv) * atk;
            if (ioVcaEnv >= peakLevel) {
                ioVcaEnv = peakLevel;
                ioAttackMask &= static_cast<uint8_t>(~vBit);
            }
        }
    } else if ((gateHeldMask & vBit) != 0u && (pingMask & vBit) == 0u) {
        const float trk = 1.0f - fastExpNeg(subDtSec * (1.0f / 0.008f));
        ioVcaEnv += (peakLevel - ioVcaEnv) * trk;
    } else if (ioVcaEnv > 0.0f) {
        const float effDecay = (peakLevel <= 1.0e-3f) ? 0.018f : decaySec;
        const float relTau = clampf(effDecay * 0.28f, 0.0042f, 0.45f);
        ioVcaEnv *= fastExpNeg(subDtSec * fastRecipPos(relTau));
        if (ioVcaEnv < 1.0e-4f) {
            ioVcaEnv = 0.0f;
        }
    }
    if (ioAccentEnv > 0.0f) {
        const float accTau = clampf(0.016f + 0.14f * decaySec, 0.016f, 0.075f);
        ioAccentEnv *= fastExpNeg(subDtSec * fastRecipPos(accTau));
        if (ioAccentEnv < 1.0e-4f) {
            ioAccentEnv = 0.0f;
        }
    }
}

RUIDO_ALWAYS_INLINE float applyMidiFilterAccent(bool releasing, float vcaEnv, float peakLevel,
                                                float accentEnv, float& ioLpCutoffHz,
                                                float& ioLpResonance) noexcept {
    float octShift = 2.2f * accentEnv;
    if (releasing && peakLevel > 1.0e-3f) {
        const float rel01 = clampf(vcaEnv * fastRecipPos(peakLevel), 0.0f, 1.0f);
        octShift -= 1.15f * (1.0f - rel01);
    }
    if (absf(octShift) > 1.0e-3f) {
        ioLpCutoffHz =
            clampf(ioLpCutoffHz * fastExp2(octShift), kFilterCutoffMinHz, kFilterCutoffMaxHz);
    }
    if (accentEnv > 0.40f) {
        const float hardBite = accentEnv - 0.40f;
        ioLpResonance = clampf(ioLpResonance + 0.14f * hardBite, 0.0f, 0.95f);
        return hardBite;
    }
    return 0.0f;
}

// Hot L1-cacheable Core 1 synthesis & filtering state (~5.9 KB), decoupled from the 42.9 KB
// shared Core 0 <-> Core 1 IPC buses (`EngineSharedBuses`) so dual-core FM-1 (`fm1_cpu1`) can
// allocate `EngineSharedBuses` in uncached SRAM while keeping `DroneEngineCore` in Core 1 L1.
class DroneEngineCore {
  public:
    DroneEngineCore() noexcept {}

    void init(EngineSharedBuses& buses, float baseSampleRate = kBaseSampleRate) noexcept;
    void reset(EngineSharedBuses& buses) noexcept;

    void setAnalogCharacterEnabled(bool enableDrift, bool enableRcTilt) noexcept {
        oscBank_.setAnalogCharacterEnabled(enableDrift, enableRcTilt);
        lfoBank_.setAnalogCharacterEnabled(enableDrift);
    }

    // Optional lock-free dual-core `3+1` voice filter work-stealing co-processor (nullptr = solo).
    void attachFilterCoProcessor(VoiceFilterCoProcessor* coProc) noexcept { coProc_ = coProc; }

    void snapParametersToLatest(EngineSharedBuses& buses) noexcept;
    void drainInFlightSpan() noexcept;

    void processBlock(EngineSharedBuses& buses, float* outLeft, float* outRight, size_t numFrames,
                      bool keepTailInFlight = false) noexcept;

  private:
    struct VoiceSmoothers {
        LogFreqSmootherBank<4> logSmoothers; // [0]=freqHz, [1]=hpHz, [2]=lpHz, [3]=pitchMul
        CriticallyDampedSmootherBank<6> potSmoothers; // [0..5] pw, drift, hpRes, lpRes, amp, pan
        VactrolSmoother pressure;
        OnePoleSmoother stutterGate;
        OnePoleSmootherBank<3> vactrolMods;   // [0]=vactrolGate, [1]=keyGainMul, [2]=stutterDepth
        OnePoleSmootherBank<3> circuitDepths; // [0]=xmodDepth, [1]=foldDepth, [2]=crushDepth
    };

    struct VoiceCoeffCache {
        float hpHz = -1.0f;
        float hpRes = -1.0f;
        float lpHz = -1.0f;
        float lpRes = -1.0f;
        float preDrive = -1.0f;
        float panEff = -99.0f;
        float panL = 0.70710678f;
        float panR = 0.70710678f;
    };

    struct InFlightFilterSpan {
        std::array<float, kNumOscillators> startGainL{};
        std::array<float, kNumOscillators> endGainL{};
        std::array<float, kNumOscillators> startGainR{};
        std::array<float, kNumOscillators> endGainR{};
        std::array<float, kNumOscillators> startScope{};
        std::array<float, kNumOscillators> endScope{};
        std::array<float, kNumOscillators> vcaGates{};
        std::array<float, kNumOscillators> crushDepths{};
        std::array<uint8_t, kMaxFilterSpanFrames> rising{};
        size_t bufIdx = 0u;
        size_t baseFrame = 0u;
        size_t chunk = 0u;
        float invChunk = 1.0f;
        float startRun = 0.0f;
        float endRun = 0.0f;
        float startTrim = 0.0f;
        float endTrim = 0.0f;
        bool chunkExactMono = false;
        bool anyCrush = false;
        bool coProcHandled = false;
        bool valid = false;
    };

    void updateTargetsFromState(const EngineControlState& state, bool snapImmediate) noexcept;
    void finishInFlightFilterStage(InFlightFilterSpan& span) noexcept;
    void launchSpanFilters(size_t bufIdx, size_t chunk,
                           const std::array<float, kNumOscillators>& startGainL,
                           const std::array<float, kNumOscillators>& endGainL,
                           const std::array<float, kNumOscillators>& startGainR,
                           const std::array<float, kNumOscillators>& endGainR,
                           const std::array<float, kNumOscillators>& startScope,
                           const std::array<float, kNumOscillators>& endScope, uint8_t c1LoadTier,
                           bool& outCoProcHandled) noexcept;
    void mixAndFlushCompletedSpan(const InFlightFilterSpan& span, EngineSharedBuses& buses,
                                  float* outLeft, float* outRight,
                                  std::array<float, kNumOscillators>& blockVoicePeak,
                                  float& blockPeakL, float& blockPeakR) noexcept;

    StereoHalfBandDecimator4x decimator_{};
    float baseSampleRate_ = kBaseSampleRate;
    float invBaseSampleRate_ = 1.0f / kBaseSampleRate;
    float oversampledRate_ = kOversampledRate;
    float invOversampledRate_ = kInvOversampledRate;
    float hzToBasePhaseU32_ = 4294967296.0f / kBaseSampleRate;
    float hzToOversampledPhaseU32_ = 4294967296.0f / kOversampledRate;

    SchmittOscillatorBank oscBank_{};
    VoiceLfoBank lfoBank_{};
    std::array<VoiceLfoFrame, kNumVoiceLfos> lfoFrames_{};
    alignas(kHwCacheLineBytes) std::array<Ms20DualFilter, kNumOscillators> filters_{};
    std::array<Ms20DualFilter::Coeffs, kNumOscillators> filterCoeffs_{};
    alignas(kHwCacheLineBytes)
        std::array<std::array<Ms20DualFilter::Coeffs, kNumOscillators>, 2> spanCoeffs_{};
    VoiceFilterCoProcessor* coProc_ = nullptr;

    std::array<VoiceSmoothers, kNumOscillators> voiceSmoothers_{};
    std::array<VoiceCoeffCache, kNumOscillators> coeffCache_{};
    std::array<VoiceCrushState, kNumOscillators> crushStates_{};
    RhythmClockState rhythmState_{};
    std::array<uint32_t, kNumOscillators> stutterPhases_{0x80000000u, 0x80000000u, 0x80000000u,
                                                         0x80000000u};
    std::array<float, kNumOscillators> stutterRatesHz_{6.0f, 6.0f, 6.0f, 6.0f};
    std::array<float, kNumOscillators> prevOscFreqHz_{55.0f, 82.41f, 110.15f, 164.81f};
    std::array<float, kNumOscillators> prevPulseWidth_{0.5f, 0.5f, 0.5f, 0.5f};
    std::array<float, kNumOscillators> prevGainL_{0.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, kNumOscillators> prevGainR_{0.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, kNumOscillators> prevScopeScale_{0.0f, 0.0f, 0.0f, 0.0f};
    float prevRunScale_ = 1.0f;
    float prevMasterTrim_ = 0.85f;
    bool prevExactMono_ = false;
    bool prevStatesValid_ = false;
    CriticallyDampedSmoother couplingSmoother_{};
    CriticallyDampedSmoother masterTrimSmoother_{};
    OnePoleSmoother monoMixSmoother_{};   // 0.0 = Stereo (POLY), 1.0 = Dual-Mono (MONO)
    OnePoleSmoother masterRunSmoother_{}; // 0.0 = Muted (STOP), 1.0 = Active (PLAY)
    OnePoleSmootherBank<7>
        punchBusSmoothers_{}; // [0..6] surge, dubLpf, spatial, ring, sync, scrm, hpf
    const EngineControlState* lastControlPtr_ = nullptr;
    uint32_t lastControlSeq_ = 0u;
    float prevStutterEdgeSec_ = -1.0f;
    std::array<float, kNumOscillators> midiLpgEnv_{0.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, kNumOscillators> midiLpgPeak_{0.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, kNumOscillators> midiAccentEnv_{0.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, kNumOscillators> midiLpgDecaySec_{0.12f, 0.12f, 0.12f, 0.12f};
    float midiVoiceGain_ = 1.0f;
    std::array<uint8_t, kNumOscillators> lastMidiStrikeSeq_{0u, 0u, 0u, 0u};
    uint8_t midiLpgAttackMask_ = 0u;
    uint8_t midiGatedMask_ = 0u;
    uint8_t midiGateHeldMask_ = 0u;
    uint8_t midiPingMask_ = 0u;
    uint8_t silentFilterMask_ = 0u;
    bool stasisFreeze_ = false;

    // 36-frame delay aligning 4-voice rising edges & scope taps with PolyBLEP + FIR delay
    static constexpr uint32_t kScopeAlignDelaySlots = 37u;
    std::array<uint8_t, kScopeAlignDelaySlots> voiceRisingMaskDelay_{};
    std::array<std::array<int16_t, kNumOscillators>, kScopeAlignDelaySlots> voiceScopeDelay_{};
    uint32_t voiceScopeDelayWrite_ = 0u;

    // Ping-pong 16-frame 4x-oversampled voice spans so Core 0 filters `spanSub_[prev]` in parallel
    // while Core 1 mixes/decimates `prev-1` AND synthesizes oscillators into `spanSub_[cur]`!
    alignas(kHwCacheLineBytes) std::array<VoiceFilterCoProcessor::VoiceSpanBuffer, 2> spanSub_{};
    alignas(kHwCacheLineBytes) std::array<std::array<StereoFrame, kOversampleFactor>,
                                          kMaxFilterSpanFrames> osStereoSpan_{};
    std::array<SchmittOscillatorBank::CapRampSpan, kNumOscillators> capRampScratch_{};
    std::array<uint16_t, kMaxFilterSpanFrames> spanSubRisingScratch_{};
    std::array<InFlightFilterSpan, 2> spanMeta_{};
    size_t inFlightMetaIdx_ = 0u;
    size_t streamSpanSlot_ = 0u;
    bool hasInFlightSpan_ = false;
};

// Complete Core 1 portable synthesis & filtering engine composing `EngineSharedBuses` +
// `DroneEngineCore` for single-object use in unit tests, macOS/Wasm simulators, and single-core
// `dinghy` targets.
class DroneEngine {
  public:
    DroneEngine() noexcept { core_.init(buses_, kBaseSampleRate); }

    void init(float baseSampleRate = kBaseSampleRate) noexcept {
        core_.init(buses_, baseSampleRate);
    }

    void reset() noexcept { core_.reset(buses_); }

    EngineSharedBuses& sharedBuses() noexcept { return buses_; }
    const EngineSharedBuses& sharedBuses() const noexcept { return buses_; }

    DroneEngineCore& core() noexcept { return core_; }
    const DroneEngineCore& core() const noexcept { return core_; }

    // Control bus (Core 0 calls controlBus().publish(state))
    LockFreeControlBus& controlBus() noexcept { return buses_.controlBus; }

    // Scope SPSC ring buffer (Core 0 calls scopeBuffer().popBatch(...))
    ScopeRingBuffer& scopeBuffer() noexcept { return buses_.scopeBuffer; }

    // Atomic LED & peak telemetry (Core 0 reads without locking)
    const EngineTelemetry& telemetry() const noexcept { return buses_.telemetry; }

    // Toggle internal analog drift / RC roof tilt (default: both enabled).
    void setAnalogCharacterEnabled(bool enableDrift, bool enableRcTilt) noexcept {
        core_.setAnalogCharacterEnabled(enableDrift, enableRcTilt);
    }

    // Snap all parameter smoothers immediately to the latest published control state.
    void snapParametersToLatest() noexcept { core_.snapParametersToLatest(buses_); }

    // Render `numFrames` stereo samples at baseSampleRate (64 frames per block on FM-1).
    void processBlock(float* outLeft, float* outRight, size_t numFrames) noexcept {
        core_.processBlock(buses_, outLeft, outRight, numFrames);
    }

  private:
    EngineSharedBuses buses_{};
    DroneEngineCore core_{};
};

} // namespace ruido
