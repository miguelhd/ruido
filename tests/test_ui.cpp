#include "TestFm1PanelIo.h"
#include "TestGlobalAndInteraction.h"
#include "core/EncoderMath.h"
#include "core/Parameters.h"
#include "core/RuidoController.h"
#include "dsp/DroneEngine.h"
#include "ui/ScopeHudRenderer.h"

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace {

int gFailures = 0;

void check(bool cond, const char* expr, int line) {
    if (!cond) {
        std::fprintf(stderr, "  [FAIL] test_ui.cpp:%d: %s\n", line, expr);
        ++gFailures;
    }
}

bool near(float a, float b, float eps = 1.0e-4f) {
    return std::fabs(a - b) <= eps;
}

#define CHECK(expr) check((expr), #expr, __LINE__)

void testMemoryFootprint() {
    std::printf("[Test 1] Static RAM Footprint & Zero-Framebuffer Guarantee...\n");
    std::printf("  sizeof(RuidoController)  = %zu bytes\n", sizeof(ruido::RuidoController));
    std::printf("  sizeof(ScopeHudRenderer) = %zu bytes\n", sizeof(ruido::ScopeHudRenderer));
    // RuidoController includes the 12-entry (1,584 B) ARP undo ring and 1,200-frame (24,000 B)
    // 20-pad `REC KEY LOOP` gesture buffer, and lives in static `.pool` SRAM on FM-1
    // (`g_ctrl_arena`).
    CHECK(sizeof(ruido::RuidoController) < 32768u);
    // Full 240x240 RGB565 framebuffer would be 115,200 B on top of history/persistence state;
    // 4096-sample super-period history + continuous phosphor persistence + 60x60 bloom + 20.2 KB
    // per-column segment cache + arena trace/strip scratch stays < 124 KB without allocating a
    // full-screen framebuffer (and keeps all MCU stack frames < 2 KB).
    CHECK(sizeof(ruido::ScopeHudRenderer) < 126976u);
}

void testTwoHandErgonomicsAndLinearGears() {
    std::printf("[Test 2] Stateless Two-Hand Modifiers & 3-Gear Linear Quadrature Encoders...\n");
    ruido::LockFreeControlBus bus;
    ruido::RuidoController ctrl;
    ctrl.attachControlBus(&bus);

    // 1. Strictly linear 3-gear X4 quadrature rates (96 steps/turn, ZERO velocity acceleration)
    const float f0 = ctrl.state().voices[0].frequencyHz;
    CHECK(ctrl.hud().knobRate == ruido::KnobRate::Standard);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 16);
    const float fFirst = ctrl.state().voices[0].frequencyHz;
    CHECK(near(fFirst, 85.0f)); // 65.41 Hz + 4 Standard detents: 70 -> 75 -> 80 -> 85 Hz
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceFrequency);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::Frequency);
    CHECK(ctrl.hud().focusedVoice == 0u);

    ctrl.reset();
    ctrl.attachControlBus(&bus);
    for (int i = 0; i < 16; ++i) {
        ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 1); // 16 x 1-tick == 1 x 16-tick linear!
    }
    const float fAccum = ctrl.state().voices[0].frequencyHz;
    CHECK(near(fAccum, fFirst, 0.02f));

    // Momentary OCT- Fine hold: surgical ~0.66-cent steps while held, Standard on release
    ctrl.reset();
    ctrl.attachControlBus(&bus);
    ctrl.onButtonEvent(ruido::ButtonId::OctMinus, true);
    CHECK(ctrl.hud().knobRate == ruido::KnobRate::Fine);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 16);
    const float fineRatio = ctrl.state().voices[0].frequencyHz / f0;
    CHECK(fineRatio > 1.005f && fineRatio < 1.008f);
    ctrl.onButtonEvent(ruido::ButtonId::OctMinus, false);
    CHECK(ctrl.hud().knobRate == ruido::KnobRate::Standard);

    // Momentary OCT+ Coarse hold: full end-to-end sweep in ~1.33 turns (<= 132 X4 steps @ 96/turn),
    // including simultaneous OP1 + OCT+ chording, returning immediately to Standard on release
    ctrl.onButtonEvent(ruido::ButtonId::OctPlus, true);
    CHECK(ctrl.hud().knobRate == ruido::KnobRate::Coarse);

    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, -132);
    CHECK(near(ctrl.state().voices[0].frequencyHz, ruido::kAudioFreqMinHz));
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 132);
    CHECK(near(ctrl.state().voices[0].frequencyHz, ruido::kAudioFreqMaxHz));

    // Subsonic boundary (20 Hz) sits at 16% (< 1/4) of the horizontal oscillator frequency bar
    CHECK(near(ruido::normalizeOscFreqIndicator01(ruido::kAudioFreqMinHz), 0.0f, 1.0e-3f));
    CHECK(near(ruido::normalizeOscFreqIndicator01(20.0f), 0.16f, 1.0e-2f));
    CHECK(ruido::normalizeOscFreqIndicator01(20.0f) < 0.25f);
    CHECK(near(ruido::normalizeOscFreqIndicator01(ruido::kAudioFreqMaxHz), 1.0f, 1.0e-3f));

    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    CHECK(ctrl.hud().fxPageOpen);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 132);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob2, 132);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob4, 132);
    CHECK(near(ctrl.state().voices[0].hpCutoffHz, ruido::kFilterCutoffMaxHz));
    CHECK(near(ctrl.state().voices[0].hpResonance, 1.0f));
    CHECK(near(ctrl.state().voices[0].lpResonance, 1.0f));
    CHECK(ctrl.hud().knobRate == ruido::KnobRate::Coarse);
    ctrl.onButtonEvent(ruido::ButtonId::OctPlus, false);
    CHECK(ctrl.hud().knobRate == ruido::KnobRate::Standard);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    CHECK(!ctrl.hud().fxPageOpen);

    // Standard gear without FINE/COARSE held strictly lands on reversible whole-Hz detents
    // (1 Hz .. 20,000 Hz), prevents sub-1 Hz access without OCT-/OCT+, and snaps fractional
    // values (from presets or FINE detuning) onto whole-Hz ladder stops.
    ctrl.reset();
    ctrl.attachControlBus(&bus);
    // Scene 1 Osc 2 starts at fractional 131.06 Hz -> Standard detents snap to 140 Hz CW / 130 Hz
    ctrl.onEncoderDelta(ruido::EncoderId::Knob2, 4);
    CHECK(near(ctrl.state().voices[1].frequencyHz, 140.0f));
    ctrl.onEncoderDelta(ruido::EncoderId::Knob2, -4);
    CHECK(near(ctrl.state().voices[1].frequencyHz, 130.0f));

    // Drop Osc 1 to sub-1 Hz via Coarse (0.05 Hz), release OCT+, then verify Standard behavior
    ctrl.onButtonEvent(ruido::ButtonId::OctPlus, true);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, -132);
    ctrl.onButtonEvent(ruido::ButtonId::OctPlus, false);
    CHECK(near(ctrl.state().voices[0].frequencyHz, ruido::kAudioFreqMinHz));
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, -8); // Stays at sub-1 Hz floor, never jumps up
    CHECK(near(ctrl.state().voices[0].frequencyHz, ruido::kAudioFreqMinHz));
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 4); // First CW Standard detent enters 1 Hz
    CHECK(near(ctrl.state().voices[0].frequencyHz, 1.0f));
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, -8); // CCW in Standard clamps at 1 Hz floor
    CHECK(near(ctrl.state().voices[0].frequencyHz, 1.0f));

    // Sweep CW 1 Hz -> 20,000 Hz 1 detent at a time, then back CCW to 1 Hz: exact integers,
    // exact reverse symmetry, and exact musical landmarks.
    std::array<float, 160> ladderStops{};
    size_t ladderCount = 0u;
    ladderStops[ladderCount++] = ctrl.state().voices[0].frequencyHz;
    bool hit20 = false, hit50 = false, hit55 = false, hit100 = false, hit110 = false;
    bool hit200 = false, hit220 = false, hit440 = false, hit500 = false, hit1k = false;
    bool hit2k = false, hit5k = false, hit10k = false, allWholeHz = true;
    while (ctrl.state().voices[0].frequencyHz < ruido::kAudioFreqMaxHz &&
           ladderCount < ladderStops.size()) {
        ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 4);
        const float hz = ctrl.state().voices[0].frequencyHz;
        if (std::floor(hz) != hz) {
            allWholeHz = false;
        }
        hit20 |= near(hz, 20.0f);
        hit50 |= near(hz, 50.0f);
        hit55 |= near(hz, 55.0f);
        hit100 |= near(hz, 100.0f);
        hit110 |= near(hz, 110.0f);
        hit200 |= near(hz, 200.0f);
        hit220 |= near(hz, 220.0f);
        hit440 |= near(hz, 440.0f);
        hit500 |= near(hz, 500.0f);
        hit1k |= near(hz, 1000.0f);
        hit2k |= near(hz, 2000.0f);
        hit5k |= near(hz, 5000.0f);
        hit10k |= near(hz, 10000.0f);
        ladderStops[ladderCount++] = hz;
    }
    CHECK(allWholeHz);
    CHECK(near(ctrl.state().voices[0].frequencyHz, ruido::kAudioFreqMaxHz));
    CHECK(ladderCount == 125u); // 124 detents across 1 Hz .. 20,000 Hz
    CHECK(hit20 && hit50 && hit55 && hit100 && hit110 && hit200 && hit220 && hit440 && hit500 &&
          hit1k && hit2k && hit5k && hit10k);

    bool exactReverse = true;
    for (size_t i = ladderCount - 1u; i > 0u; --i) {
        ctrl.onEncoderDelta(ruido::EncoderId::Knob1, -4);
        const float hz = ctrl.state().voices[0].frequencyHz;
        if (std::floor(hz) != hz || !near(hz, ladderStops[i - 1u])) {
            exactReverse = false;
            break;
        }
    }
    CHECK(exactReverse);
    CHECK(near(ctrl.state().voices[0].frequencyHz, 1.0f));

    // Fractional FINE detune clears leftover Standard ticks and Standard snaps cleanly back
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 2); // 2 leftover Standard sub-detent ticks
    ctrl.onButtonEvent(ruido::ButtonId::OctMinus, true);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 16); // FINE adjusts off 1.00 Hz continuously
    const float fineFracHz = ctrl.state().voices[0].frequencyHz;
    CHECK(std::floor(fineFracHz) != fineFracHz);
    ctrl.onButtonEvent(ruido::ButtonId::OctMinus, false);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 2); // Only 2 ticks after FINE -> still < 4 ticks
    CHECK(near(ctrl.state().voices[0].frequencyHz, fineFracHz));
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 2); // Completes 1st Standard detent -> 2 Hz
    CHECK(near(ctrl.state().voices[0].frequencyHz, 2.0f));

    ctrl.reset();
    ctrl.attachControlBus(&bus);

    // 2. Latching FX Filter Page + SELECT per-voice focus (OSC 1..4) + LIFO OP6/GLO chording
    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    CHECK(ctrl.hud().fxPageOpen);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceFilter);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::VoiceFilter);
    CHECK(ctrl.hud().fxVoiceFocus == 0u);
    CHECK(ctrl.hud().focusedVoice == 0u);

    // Step SELECT +2 detents -> OSC 3 (voice 2); clamp at OSC 4 (voice 3) with zero windup
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 12);
    CHECK(ctrl.hud().fxVoiceFocus == 3u);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 120);
    CHECK(ctrl.hud().fxVoiceFocus == 3u);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, -4);
    CHECK(ctrl.hud().fxVoiceFocus == 2u);
    CHECK(ctrl.hud().focusedVoice == 2u);

    // Turn KNOB1..4 while FX focuses OSC 3 -> updates Voice 2 HPF, HP RES, LPF, LP RES only
    const ruido::VoiceParams v0BeforeFx = ctrl.state().voices[0];
    const ruido::VoiceParams v2BeforeFx = ctrl.state().voices[2];
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 20);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob2, 30);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob3, -20);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob4, 30);
    CHECK(ctrl.state().voices[2].hpCutoffHz > v2BeforeFx.hpCutoffHz);
    CHECK(ctrl.state().voices[2].hpResonance > v2BeforeFx.hpResonance);
    CHECK(ctrl.state().voices[2].lpCutoffHz < v2BeforeFx.lpCutoffHz);
    CHECK(ctrl.state().voices[2].lpResonance > v2BeforeFx.lpResonance);
    CHECK(near(ctrl.state().voices[0].hpCutoffHz, v0BeforeFx.hpCutoffHz));

    // Repeated FX taps cycle OSC focus with continuous wrap (2 -> 3 -> 0 -> 1); HOME closes &
    // reopening FX remembers last focused voice
    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    CHECK(ctrl.hud().fxPageOpen && ctrl.hud().fxVoiceFocus == 3u && ctrl.hud().focusedVoice == 3u);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    CHECK(ctrl.hud().fxPageOpen && ctrl.hud().fxVoiceFocus == 0u && ctrl.hud().focusedVoice == 0u);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    CHECK(ctrl.hud().fxPageOpen && ctrl.hud().fxVoiceFocus == 1u && ctrl.hud().focusedVoice == 1u);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    CHECK(!ctrl.hud().fxPageOpen);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::Frequency);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    CHECK(ctrl.hud().fxPageOpen && ctrl.hud().fxVoiceFocus == 1u);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    CHECK(!ctrl.hud().fxPageOpen);

    // 3. EDIT 2-Step Console Mixer Cycle (LEVEL <-> PAN), remembered PAN sub-page on HOME close,
    //    HOME 4-Step Oscillator Core Cycle (Clean -> FREQUENCY -> DUTY -> DRIFT -> Clean),
    //    multi-press SEL model cycle, and Mode 1 LIVE MIXER punch-ins:
    ctrl.onButtonEvent(ruido::ButtonId::Edit, true);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, false);
    CHECK(ctrl.hud().editPageOpen && !ctrl.hud().panPageOpen);
    CHECK(ctrl.hud().mode == ruido::HudMode::Amplitude);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::Amplitude);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob2, -30);
    CHECK(ctrl.state().voices[1].amplitude < 0.65f);

    // 2nd EDIT tap -> Spatial PAN
    ctrl.onButtonEvent(ruido::ButtonId::Edit, true);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, false);
    CHECK(!ctrl.hud().editPageOpen && ctrl.hud().panPageOpen);
    CHECK(ctrl.hud().mode == ruido::HudMode::Panning);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::Panning);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob4, -30);
    CHECK(ctrl.state().voices[3].pan < 0.65f);

    // 3rd EDIT tap from PAN closes cleanly to Scope; re-opening EDIT always opens 1/2 EDIT LEVELS!
    ctrl.onButtonEvent(ruido::ButtonId::Edit, true);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, false);
    CHECK(!ctrl.hud().editPageOpen && !ctrl.hud().panPageOpen);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, true);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, false);
    CHECK(ctrl.hud().editPageOpen && !ctrl.hud().panPageOpen &&
          ctrl.hud().mode == ruido::HudMode::Amplitude);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 4);
    CHECK(!ctrl.hud().editPageOpen && ctrl.hud().panPageOpen &&
          ctrl.hud().mode == ruido::HudMode::Panning);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    CHECK(!ctrl.hud().editPageOpen && !ctrl.hud().panPageOpen);

    // Persistent SEL guidance screen: 1st tap shows active model; subsequent taps wrap 1/3 -> 2/3
    // -> 3/3 -> 1/3 alongside SELECT knob; HOME dismisses!
    ctrl.onButtonEvent(ruido::ButtonId::Sel, true);
    ctrl.onButtonEvent(ruido::ButtonId::Sel, false);
    CHECK(ctrl.hud().selPageOpen);
    CHECK(ctrl.hud().mode == ruido::HudMode::KeyboardModel);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::None);
    CHECK(ctrl.hud().keyboardModel == ruido::KeyboardModel::LiveMixer);
    ctrl.onButtonEvent(ruido::ButtonId::Sel, true);
    ctrl.onButtonEvent(ruido::ButtonId::Sel, false);
    CHECK(ctrl.hud().selPageOpen && ctrl.hud().keyboardModel == ruido::KeyboardModel::CircuitLab);
    ctrl.onButtonEvent(ruido::ButtonId::Sel, true);
    ctrl.onButtonEvent(ruido::ButtonId::Sel, false);
    CHECK(ctrl.hud().selPageOpen && ctrl.hud().keyboardModel == ruido::KeyboardModel::RhythmLab);
    ctrl.onButtonEvent(ruido::ButtonId::Sel, true);
    ctrl.onButtonEvent(ruido::ButtonId::Sel, false);
    CHECK(ctrl.hud().selPageOpen && ctrl.hud().keyboardModel == ruido::KeyboardModel::LiveMixer);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 4);
    CHECK(ctrl.hud().keyboardModel == ruido::KeyboardModel::CircuitLab);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, -4);
    CHECK(ctrl.hud().keyboardModel == ruido::KeyboardModel::LiveMixer);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    CHECK(!ctrl.hud().selPageOpen);

    // OP1..GLO (top 8 analog pressure keys) trigger momentary KeyboardPlay punch-ins mapped 1-to-1
    // to native Ruido views
    const float savedAmp1 = ctrl.state().voices[1].amplitude;
    for (uint8_t op = 0u; op <= static_cast<uint8_t>(ruido::BlackKeyId::Glo); ++op) {
        const auto key = static_cast<ruido::BlackKeyId>(op);
        ctrl.onBlackKeyEvent(key, true);
        CHECK(ctrl.hud().mode == ruido::HudMode::KeyboardPlay);
        CHECK(ctrl.hud().lastBlackKey == key);
        const auto expectedBank = (key == ruido::BlackKeyId::Op1) ? ruido::KnobBankMode::Amplitude
                                  : (key == ruido::BlackKeyId::Op4 || key == ruido::BlackKeyId::Op5)
                                      ? ruido::KnobBankMode::GlobalFilter
                                  : (key == ruido::BlackKeyId::Glo)
                                      ? ruido::KnobBankMode::Panning
                                      : ruido::KnobBankMode::Frequency;
        CHECK(ctrl.hud().knobBank == expectedBank);
        ctrl.onBlackKeyEvent(key, false);
    }
    CHECK(near(ctrl.state().voices[1].amplitude, savedAmp1));

    // EDIT Level 0% auto-mute & CW fade-in unmute:
    ctrl.onButtonEvent(ruido::ButtonId::Edit, true);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, false);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, -240);
    CHECK(ctrl.state().voices[0].muted);
    CHECK(near(ctrl.state().voices[0].amplitude, 0.0f));
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 4);
    CHECK(!ctrl.state().voices[0].muted);
    CHECK(ctrl.state().voices[0].amplitude > 0.005f && ctrl.state().voices[0].amplitude < 0.05f);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);

    // Verify lock-free bus received latest published state
    const ruido::EngineControlState& snapped = bus.consumeLatest();
    CHECK(near(snapped.voices[2].hpCutoffHz, ctrl.state().voices[2].hpCutoffHz));
}

void testAllControlsDisplayOnScreen() {
    std::printf("[Test 3] All 27 Keys, 14 Panel Switches & 8 Knobs Display HUD Feedback...\n");
    ruido::RuidoController ctrl;

    const auto clearHudIfActive = [&]() {
        if (ctrl.hud().freqPageOpen) {
            for (int step = 0; step < 3 && ctrl.hud().freqPageOpen; ++step) {
                ctrl.onButtonEvent(ruido::ButtonId::Home, true);
                ctrl.onButtonEvent(ruido::ButtonId::Home, false);
            }
        } else if (ctrl.hud().mode != ruido::HudMode::None) {
            ctrl.onButtonEvent(ruido::ButtonId::Home, true);
            ctrl.onButtonEvent(ruido::ButtonId::Home, false);
        }
        CHECK(ctrl.hud().mode == ruido::HudMode::None);
    };

    // 1. Every single Black Key (OP1..6, PIT, GLO, MONO=HOLD, 11th=SHIFT in LiveMixer; POLY=TAP
    //    is strictly 0% inert in LiveMixer & wakes MasterTempo in RhythmLab!)
    for (uint8_t b = 0u; b < static_cast<uint8_t>(ruido::BlackKeyId::Count); ++b) {
        clearHudIfActive();

        const auto key = static_cast<ruido::BlackKeyId>(b);
        ctrl.onBlackKeyEvent(key, true);
        if (key == ruido::BlackKeyId::Poly) {
            CHECK(ctrl.hud().mode == ruido::HudMode::None);
        } else if (key == ruido::BlackKeyId::Mono) {
            CHECK(ctrl.hud().mode == ruido::HudMode::None &&
                  ctrl.hud().capsuleToast != ruido::CapsuleToastKind::None &&
                  ctrl.hud().capsuleAlphaQ8 > 0u);
        } else {
            CHECK(ctrl.hud().mode != ruido::HudMode::None);
        }
        ctrl.onBlackKeyEvent(key, false);
    }
    if (ctrl.hud().keyHoldLatched) {
        ctrl.onBlackKeyEvent(ruido::BlackKeyId::Mono, true);
        ctrl.onBlackKeyEvent(ruido::BlackKeyId::Mono, false);
    }

    // 2. Every single White Key (all 16: Gates 1..4, Pressure Pads 5..8, Snapshots 9..16)
    for (uint8_t w = 0u; w < ruido::kNumWhiteKeys; ++w) {
        clearHudIfActive();

        ctrl.onWhiteKeyGate(w, true);
        CHECK(ctrl.hud().mode != ruido::HudMode::None);
        ctrl.onWhiteKeyGate(w, false);
    }

    // 3. All 14 Panel Switches: functional switches wake HUD, 1 phantom-pin switch (ENV)
    //    leaves HUD silent while pulsing phantomPinSeq, and OCT-/+ raise center capsule toasts
    for (uint8_t btn = 0u; btn < static_cast<uint8_t>(ruido::ButtonId::Count); ++btn) {
        const auto button = static_cast<ruido::ButtonId>(btn);
        clearHudIfActive();
        const uint8_t prevSeq = ctrl.hud().phantomPinSeq;
        ctrl.onButtonEvent(button, true);
        const bool isPhantom = (button == ruido::ButtonId::Env);
        const bool isRateMod =
            (button == ruido::ButtonId::OctMinus || button == ruido::ButtonId::OctPlus);
        if (isPhantom) {
            CHECK(ctrl.hud().mode == ruido::HudMode::None);
            CHECK(ctrl.hud().phantomPinSeq == static_cast<uint8_t>(prevSeq + 1u));
        } else if (isRateMod) {
            CHECK(ctrl.hud().mode == ruido::HudMode::None);
            CHECK(ctrl.hud().capsuleToast != ruido::CapsuleToastKind::None &&
                  ctrl.hud().capsuleAlphaQ8 > 0u);
        } else {
            CHECK(ctrl.hud().mode != ruido::HudMode::None);
        }
        ctrl.onButtonEvent(button, false);
    }

    // 4. All 7 Encoders + MASTER Potentiometer
    for (uint8_t e = 0u; e < static_cast<uint8_t>(ruido::EncoderId::Count); ++e) {
        clearHudIfActive();
        ctrl.onEncoderDelta(static_cast<ruido::EncoderId>(e), 2);
        CHECK(ctrl.hud().mode != ruido::HudMode::None);
    }
    clearHudIfActive();
    ctrl.onMasterPot(0.42f);
    CHECK(ctrl.hud().mode == ruido::HudMode::MasterLevel);
}

void testButtonsOctavesKeybedAndPressure() {
    std::printf("[Test 4] Global Knobs, Octaves, Single-Taps & Keybed Pressure...\n");
    ruido::RuidoController ctrl;

    // Global encoders & idle SELECT CRT Timebase selector
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 40);
    CHECK(ctrl.state().global.circuitCoupling > 0.30f);

    CHECK(ctrl.hud().scopeTimebase == ruido::ScopeTimebase::Auto);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, -4);
    CHECK(ctrl.hud().mode == ruido::HudMode::ScopeTimebase);
    CHECK(ctrl.hud().scopeTimebase == ruido::ScopeTimebase::Zoom2x);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::None);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, -40);
    CHECK(ctrl.hud().scopeTimebase == ruido::ScopeTimebase::Zoom4x);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 8);
    CHECK(ctrl.hud().scopeTimebase == ruido::ScopeTimebase::Auto);

    // Momentary OCT- / OCT+ Knob Rate holds, LIFO chording, LEDs & immediate release dissolve
    ruido::EngineTelemetry tel{};
    for (int i = 0; i < 20; ++i) {
        ctrl.tick(0.100f, tel);
    }
    CHECK(ctrl.hud().mode == ruido::HudMode::None);
    CHECK(ctrl.hud().knobRate == ruido::KnobRate::Standard);
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::OctMinus)], 0.15f));
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::OctPlus)], 0.15f));

    ctrl.onButtonEvent(ruido::ButtonId::OctMinus, true);
    ctrl.tick(0.250f, tel);
    CHECK(ctrl.hud().knobRate == ruido::KnobRate::Fine);
    CHECK(ctrl.hud().mode == ruido::HudMode::None);
    CHECK(near(ctrl.hud().opacity, 0.0f));
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::Fine &&
          ctrl.hud().capsuleAlphaQ8 == 255u);
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::OctMinus)], 1.0f));
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::OctPlus)], 0.15f));

    // LIFO chording: pressing OCT+ while OCT- is held promotes to Coarse; releasing OCT+ restores
    // Fine
    ctrl.onButtonEvent(ruido::ButtonId::OctPlus, true);
    ctrl.tick(0.016f, tel);
    CHECK(ctrl.hud().knobRate == ruido::KnobRate::Coarse);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::Coarse);
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::OctPlus)], 1.0f));
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::OctMinus)], 0.15f));

    ctrl.onButtonEvent(ruido::ButtonId::OctPlus, false);
    ctrl.tick(0.016f, tel);
    CHECK(ctrl.hud().knobRate == ruido::KnobRate::Fine);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::Fine);
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::OctMinus)], 1.0f));
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::OctPlus)], 0.15f));

    // Releasing OCT- immediately returns to Standard, clears capsule indicator, and dims LED to 15%
    ctrl.onButtonEvent(ruido::ButtonId::OctMinus, false);
    CHECK(ctrl.hud().knobRate == ruido::KnobRate::Standard);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::None &&
          ctrl.hud().capsuleAlphaQ8 == 0u);
    ctrl.tick(0.075f, tel);
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::OctMinus)], 0.15f));
    CHECK(near(ctrl.hud().opacity, 0.0f));

    // LFO and FX buttons open their latching pages without altering base voice frequency;
    // unconnected switches (ENV, ARP, SEQ, REC) leave HUD mode untouched and spark a dim LED glint:
    const float v1BeforeLfo = ctrl.state().voices[1].frequencyHz;
    ctrl.onButtonEvent(ruido::ButtonId::Lfo, true);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceLfo);
    CHECK(ctrl.hud().lfoPageOpen && ctrl.hud().lfoVoiceFocus == 0u);
    ctrl.onButtonEvent(ruido::ButtonId::Lfo, false);
    CHECK(near(ctrl.state().voices[1].frequencyHz, v1BeforeLfo));
    for (uint8_t step = 1u; step <= 8u; ++step) {
        ctrl.onButtonEvent(ruido::ButtonId::Lfo, true);
        ctrl.onButtonEvent(ruido::ButtonId::Lfo, false);
        CHECK(ctrl.hud().lfoPageOpen && ctrl.hud().lfoVoiceFocus == (step & 7u));
    }
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    CHECK(!ctrl.hud().lfoPageOpen);

    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    CHECK(ctrl.hud().fxPageOpen);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceFilter);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::VoiceFilter);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    CHECK(!ctrl.hud().fxPageOpen);

    const uint8_t prevPhantomSeq = ctrl.hud().phantomPinSeq;
    ctrl.onButtonEvent(ruido::ButtonId::Env, true);
    ctrl.onButtonEvent(ruido::ButtonId::Env, false);
    CHECK(ctrl.hud().phantomPinSeq == static_cast<uint8_t>(prevPhantomSeq + 1u));
    CHECK(ctrl.hud().phantomPinIndex == 0u);
    ctrl.tick(0.016f, tel);
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Env)], 0.15f));
    ctrl.tick(0.060f, tel);
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Env)], 0.075f, 0.005f));
    ctrl.tick(0.065f, tel);
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Env)], 0.0f));

    // OP3 Ratio Magnet, stateless SEL Model Toast, momentary OP5/OP6 spatial focus, PLAY/STOP
    const float v0BeforePit = ctrl.state().voices[0].frequencyHz;
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op3, true);
    CHECK(ctrl.hud().mode == ruido::HudMode::KeyboardPlay);
    CHECK(ctrl.hud().activePunch == ruido::KeyPunchKind::RatioMagnet);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op3, false);

    ctrl.onButtonEvent(ruido::ButtonId::Sel, true);
    ctrl.onButtonEvent(ruido::ButtonId::Sel, false);
    CHECK(!ctrl.hud().panPageOpen);
    CHECK(ctrl.hud().mode == ruido::HudMode::KeyboardModel);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);

    ctrl.onBlackKeyPressure(ruido::BlackKeyId::Op6, 1.0f);
    CHECK(near(ctrl.state().keyMod.spatialFocus, -1.0f));
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op6, false);
    CHECK(near(ctrl.state().keyMod.spatialFocus, 0.0f));

    ctrl.onBlackKeyPressure(ruido::BlackKeyId::Glo, 1.0f);
    CHECK(near(ctrl.state().keyMod.spatialFocus, 1.0f));
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Glo, false);
    CHECK(near(ctrl.state().keyMod.spatialFocus, 0.0f));

    CHECK(!ctrl.state().global.masterRun);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    CHECK(ctrl.state().global.masterRun);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    CHECK(!ctrl.state().global.masterRun);

    // White Keys 12..15 latched Mute (default) & White Keys 0..3 continuous Formant (0 pitch mod)
    CHECK(!ctrl.state().voices[0].muted);
    ctrl.onWhiteKeyPressure(12u, 0.90f);
    CHECK(ctrl.state().keyMod.voiceGainMul[0] < 0.02f);
    ctrl.onWhiteKeyGate(12u, false);
    CHECK(ctrl.state().keyMod.voiceGainMul[0] < 0.02f);
    ctrl.onWhiteKeyGate(12u, true);
    ctrl.onWhiteKeyGate(12u, false);
    CHECK(near(ctrl.state().keyMod.voiceGainMul[0], 1.0f));

    ctrl.onWhiteKeyGate(1u, true);
    CHECK(ctrl.state().voicePressure[1] > 0.0f);
    ctrl.onWhiteKeyPressure(1u, 0.82f);
    CHECK(near(ctrl.state().voicePressure[1], 0.82f));
    CHECK(near(ctrl.state().voices[0].frequencyHz, v0BeforePit));
    ctrl.onWhiteKeyGate(1u, false);
    CHECK(near(ctrl.state().voicePressure[1], 0.0f));
}

void testHudEnvelopeAndVaribrightLeds() {
    std::printf("[Test 5] Soft S-Curve HUD Envelope & 42-Channel Hardware LED Engine...\n");
    ruido::RuidoController ctrl;
    ruido::EngineTelemetry tel{};

    // Cold boot starts quiet (`masterRun = false`, PLAY Green = 1.0, STOP Red = 0.0, MUTE = 0.0)
    CHECK(!ctrl.state().global.masterRun);
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::PlayStop)], 1.0f));
    CHECK(near(ctrl.leds().stopLed, 0.0f));
    CHECK(near(ctrl.leds().whiteKeyLeds[12], 0.0f));
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    for (int i = 0; i < 20; ++i) {
        ctrl.tick(0.050f, tel);
    }

    // Hold OP4 (LOW PASS): unified 150 ms S-curve fade-in (smoothstep01), pinned while held
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op4, true);
    ctrl.tick(0.030f, tel); // 20% of 150 ms -> smoothstep01(0.2) = 0.104 (eased start!)
    CHECK(ctrl.hud().opacity > 0.08f && ctrl.hud().opacity < 0.14f);
    ctrl.tick(0.045f, tel); // 50% of 150 ms (75 ms total) -> smoothstep01(0.5) = 0.500
    CHECK(near(ctrl.hud().opacity, 0.50f, 0.03f));
    for (int i = 0; i < 10; ++i) {
        ctrl.tick(0.050f, tel);
    }
    CHECK(near(ctrl.hud().opacity, 1.0f));

    // Release OP4: momentary hold dissolves smoothly in 150 ms without 1.5 s freeze
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op4, false);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::Frequency);
    ctrl.tick(0.075f, tel); // 50% of 150 ms fade-out -> 0.50
    CHECK(near(ctrl.hud().opacity, 0.50f, 0.03f));
    ctrl.tick(0.100f, tel);
    CHECK(near(ctrl.hud().opacity, 0.0f));
    CHECK(ctrl.hud().mode == ruido::HudMode::None);

    // Instantaneous encoder turn: blooms in 150 ms, holds readable for 1.5 s, dissolves in 150 ms
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 2);
    for (int i = 0; i < 16; ++i) {
        ctrl.tick(0.100f, tel); // 0.15 s bloom + 1.45 s hold -> still 1.0!
    }
    CHECK(near(ctrl.hud().opacity, 1.0f));
    ctrl.tick(0.125f, tel); // 0.05 s remaining hold + 0.075 s fade -> halfway dissolved (0.50)
    CHECK(near(ctrl.hud().opacity, 0.50f, 0.03f));
    ctrl.tick(0.100f, tel);
    CHECK(near(ctrl.hud().opacity, 0.0f));

    // HOME button fades active HUD out smoothly in 150 ms while HOME LED stays 100% on Home screen
    ctrl.onEncoderDelta(ruido::EncoderId::Knob3, 3);
    ctrl.tick(0.200f, tel);
    CHECK(ctrl.hud().opacity > 0.99f);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    ctrl.tick(0.075f, tel);
    CHECK(near(ctrl.hud().opacity, 0.50f, 0.03f));
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Home)], 1.0f));
    ctrl.tick(0.100f, tel);
    CHECK(near(ctrl.hud().opacity, 0.0f));
    CHECK(ctrl.hud().mode == ruido::HudMode::None);
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Home)], 1.0f));

    // Pressing HOME when no HUD is active latches FREQUENCY HUD open; pressing again hides it
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    CHECK(ctrl.hud().freqPageOpen);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceFrequency);
    CHECK(ctrl.hud().focusedKnob == ruido::kNoFocusedKnob);
    ctrl.tick(0.075f, tel);
    CHECK(near(ctrl.hud().opacity, 0.50f, 0.03f));
    for (int i = 0; i < 30; ++i) {
        ctrl.tick(0.200f, tel); // 6.0 s elapsed -> stays latched open!
    }
    CHECK(ctrl.hud().freqPageOpen);
    CHECK(near(ctrl.hud().opacity, 1.0f));
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Home)], 1.0f));

    // Turning KNOB 1-4 while FREQUENCY HUD is open keeps it latched (does not auto-hide in 1.5 s)
    ctrl.onEncoderDelta(ruido::EncoderId::Knob2, 2);
    CHECK(ctrl.hud().freqPageOpen);
    CHECK(ctrl.hud().focusedKnob == 1u);
    for (int i = 0; i < 20; ++i) {
        ctrl.tick(0.200f, tel); // 4.0 s elapsed -> still latched open!
    }
    CHECK(ctrl.hud().freqPageOpen);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceFrequency);
    CHECK(near(ctrl.hud().opacity, 1.0f));
    ctrl.onEncoderDelta(ruido::EncoderId::Knob2, -2); // restore default Osc 2 pitch

    // 2nd & 3rd HOME taps step FREQUENCY -> DUTY -> DRIFT; 4th HOME tap hides smoothly over 150 ms
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    CHECK(ctrl.hud().freqPageOpen && ctrl.hud().homeTarget == ruido::HomeTarget::Width);
    CHECK(ctrl.hud().mode == ruido::HudMode::PulseWidth &&
          ctrl.hud().knobBank == ruido::KnobBankMode::PulseWidth);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    CHECK(ctrl.hud().freqPageOpen && ctrl.hud().homeTarget == ruido::HomeTarget::Drift);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceDrift &&
          ctrl.hud().knobBank == ruido::KnobBankMode::VoiceDrift);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    CHECK(!ctrl.hud().freqPageOpen);
    ctrl.tick(0.075f, tel);
    CHECK(near(ctrl.hud().opacity, 0.50f, 0.03f));
    ctrl.tick(0.100f, tel);
    CHECK(near(ctrl.hud().opacity, 0.0f));
    CHECK(ctrl.hud().mode == ruido::HudMode::None);
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Home)], 1.0f));

    // Right 2x6 pages & switches (FX, LFO, EDIT, GLO, SAVE, unassigned SEL/ENV) stay latched until
    // closed or HOME, and opening FX dims HOME LED cleanly to 15%:
    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    for (int i = 0; i < 60; ++i) {
        ctrl.tick(0.200f, tel); // 12.0 s elapsed -> FX Filter page stays latched at 1.0f!
    }
    CHECK(ctrl.hud().fxPageOpen);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceFilter);
    CHECK(near(ctrl.hud().opacity, 1.0f));
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Fx)], 1.0f));
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Home)], 0.15f));

    // Holding & releasing a momentary keybed punch-in (OP4 / Pad 1) returns to latched FX page:
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op4, true);
    ctrl.tick(0.050f, tel);
    CHECK(ctrl.hud().mode == ruido::HudMode::KeyboardPlay);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op4, false);
    ctrl.tick(0.050f, tel);
    CHECK(ctrl.hud().fxPageOpen);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceFilter);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::VoiceFilter);
    CHECK(near(ctrl.hud().opacity, 1.0f));

    ctrl.onWhiteKeyGate(0u, true);
    ctrl.tick(0.050f, tel);
    CHECK(ctrl.hud().mode == ruido::HudMode::KeyboardPlay);
    ctrl.onWhiteKeyGate(0u, false);
    ctrl.tick(0.050f, tel);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceFilter);
    CHECK(near(ctrl.hud().opacity, 1.0f));

    // Tap ENV/ARP/SEQ/REC (phantom pins) -> NEVER closes open FX page or alters HUD mode:
    ctrl.onButtonEvent(ruido::ButtonId::Env, true);
    ctrl.onButtonEvent(ruido::ButtonId::Env, false);
    CHECK(ctrl.hud().fxPageOpen);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceFilter);

    // Close FX via HOME, latch PLAY/STOP AudioOutput switch, and verify knob tweak returns to it:
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    CHECK(ctrl.hud().mode == ruido::HudMode::AudioOutput);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 2);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceFrequency);
    for (int i = 0; i < 16; ++i) {
        ctrl.tick(0.100f, tel);
    }
    CHECK(ctrl.hud().mode == ruido::HudMode::AudioOutput);
    CHECK(near(ctrl.hud().opacity, 1.0f));
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);

    // LFO and SAVE stay latched across 6.0 s even if ENV/REC are brushed:
    ctrl.onButtonEvent(ruido::ButtonId::Lfo, true);
    ctrl.onButtonEvent(ruido::ButtonId::Lfo, false);
    ctrl.onButtonEvent(ruido::ButtonId::Env, true);
    ctrl.onButtonEvent(ruido::ButtonId::Env, false);
    for (int i = 0; i < 30; ++i) {
        ctrl.tick(0.200f, tel); // 6.0 s elapsed -> LFO page stays latched!
    }
    CHECK(ctrl.hud().lfoPageOpen);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceLfo);
    CHECK(near(ctrl.hud().opacity, 1.0f));

    ctrl.onButtonEvent(ruido::ButtonId::Save, true);
    ctrl.onButtonEvent(ruido::ButtonId::Save, false);
    ctrl.onButtonEvent(ruido::ButtonId::Env, true);
    ctrl.onButtonEvent(ruido::ButtonId::Env, false);
    CHECK(ctrl.hud().saveArmed);
    for (int i = 0; i < 30; ++i) {
        ctrl.tick(0.200f, tel); // 6.0 s elapsed -> SAVE stays armed & latched!
    }
    CHECK(ctrl.hud().saveArmed);
    CHECK(ctrl.hud().mode == ruido::HudMode::SaveArmed);
    CHECK(near(ctrl.hud().opacity, 1.0f));

    // 2nd tap on SAVE advances to DELETE SCENE, 3rd tap advances to INIT SCENE, and 4th tap
    // (or HOME) exits cleanly in 150 ms; SELECT steps clamped across Store <-> Delete <-> Init.
    ctrl.onButtonEvent(ruido::ButtonId::Save, true);
    ctrl.onButtonEvent(ruido::ButtonId::Save, false);
    CHECK(ctrl.hud().saveArmed && ctrl.hud().savePageMode == ruido::SavePageMode::Delete);
    CHECK(ctrl.hud().mode == ruido::HudMode::SaveArmed);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, -4);
    CHECK(ctrl.hud().saveArmed && ctrl.hud().savePageMode == ruido::SavePageMode::Store);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 8);
    CHECK(ctrl.hud().saveArmed && ctrl.hud().savePageMode == ruido::SavePageMode::Init);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, -4);
    CHECK(ctrl.hud().saveArmed && ctrl.hud().savePageMode == ruido::SavePageMode::Delete);
    ctrl.onButtonEvent(ruido::ButtonId::Save, true);
    ctrl.onButtonEvent(ruido::ButtonId::Save, false);
    CHECK(ctrl.hud().saveArmed && ctrl.hud().savePageMode == ruido::SavePageMode::Init);
    CHECK(ctrl.hud().mode == ruido::HudMode::SaveArmed);
    ctrl.onButtonEvent(ruido::ButtonId::Save, true);
    ctrl.onButtonEvent(ruido::ButtonId::Save, false);
    CHECK(!ctrl.hud().saveArmed);
    CHECK(ctrl.hud().mode == ruido::HudMode::SaveArmed);
    ctrl.tick(0.075f, tel);
    CHECK(near(ctrl.hud().opacity, 0.50f, 0.03f));
    ctrl.tick(0.085f, tel);
    CHECK(near(ctrl.hud().opacity, 0.0f));
    CHECK(ctrl.hud().mode == ruido::HudMode::None);

    ctrl.onButtonEvent(ruido::ButtonId::Save, true);
    ctrl.onButtonEvent(ruido::ButtonId::Save, false);
    CHECK(ctrl.hud().saveArmed);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    ctrl.tick(0.160f, tel);
    CHECK(near(ctrl.hud().opacity, 0.0f));
    CHECK(ctrl.hud().mode == ruido::HudMode::None);

    // Verify unassigned buttons are strictly 0% dark, Mode 1 LIVE MIXER 20+7 keybed zones step in a
    // calibrated 65% -> 40% -> 15% left-to-right gradient, TAP=0% in LiveMixer, SHIFT=100% beacon,
    // HOME=100% on Clean Scope, and FX/SEL/LFO/EDIT/GLO rest at 15%:
    const auto& leds = ctrl.leds();
    CHECK(near(leds.blackKeyLeds[static_cast<size_t>(ruido::BlackKeyId::Op1)], 0.65f));
    CHECK(near(leds.blackKeyLeds[static_cast<size_t>(ruido::BlackKeyId::Op2)], 0.65f));
    CHECK(near(leds.blackKeyLeds[static_cast<size_t>(ruido::BlackKeyId::Op3)], 0.65f));
    CHECK(near(leds.blackKeyLeds[static_cast<size_t>(ruido::BlackKeyId::Op4)], 0.40f));
    CHECK(near(leds.blackKeyLeds[static_cast<size_t>(ruido::BlackKeyId::Op5)], 0.40f));
    CHECK(near(leds.blackKeyLeds[static_cast<size_t>(ruido::BlackKeyId::Op6)], 0.15f));
    CHECK(near(leds.blackKeyLeds[static_cast<size_t>(ruido::BlackKeyId::Pit)], 0.15f));
    CHECK(near(leds.blackKeyLeds[static_cast<size_t>(ruido::BlackKeyId::Glo)], 0.15f));
    CHECK(near(leds.blackKeyLeds[ruido::kHoldBlackKeyIdx], 0.15f));
    CHECK(near(leds.blackKeyLeds[ruido::kTapBlackKeyIdx], 0.0f));
    CHECK(near(leds.blackKeyLeds[ruido::kShiftBlackKeyIdx], 1.0f));
    CHECK(near(leds.buttonLeds[static_cast<size_t>(ruido::ButtonId::Home)], 1.0f));
    CHECK(leds.buttonLeds[static_cast<size_t>(ruido::ButtonId::Fx)] > 0.15f &&
          leds.buttonLeds[static_cast<size_t>(ruido::ButtonId::Fx)] <= 0.375f);
    CHECK(near(leds.buttonLeds[static_cast<size_t>(ruido::ButtonId::Sel)], 0.15f));
    CHECK(near(leds.buttonLeds[static_cast<size_t>(ruido::ButtonId::Env)], 0.0f));
    CHECK(leds.buttonLeds[static_cast<size_t>(ruido::ButtonId::Lfo)] > 0.15f &&
          leds.buttonLeds[static_cast<size_t>(ruido::ButtonId::Lfo)] <= 0.375f);
    CHECK(near(leds.buttonLeds[static_cast<size_t>(ruido::ButtonId::Edit)], 0.15f));
    CHECK(near(leds.buttonLeds[static_cast<size_t>(ruido::ButtonId::GloRight)], 0.15f));
    CHECK(near(leds.buttonLeds[static_cast<size_t>(ruido::ButtonId::Arp)], 0.15f));
    CHECK(near(leds.buttonLeds[static_cast<size_t>(ruido::ButtonId::Seq)], 0.0f));
    CHECK(near(leds.buttonLeds[static_cast<size_t>(ruido::ButtonId::Rec)], 0.0f));

    // Bottom 4x4 groups step 65% (FILTER) -> 40% (OCTAVE) -> 15% (DUTY) -> 80% (MUTE 1-4 audible
    // >= 20 Hz, leaving SHIFT at 100% brightest), while SAVE gently breathes (12%..28%) when
    // EDITED:
    for (size_t i = 0u; i < 4u; ++i) {
        CHECK(near(leds.whiteKeyLeds[i], 0.65f));
        CHECK(near(leds.whiteKeyLeds[4u + i], 0.40f));
        CHECK(near(leds.whiteKeyLeds[8u + i], 0.15f));
        CHECK(near(leds.whiteKeyLeds[12u + i], 0.80f));
    }
    CHECK(leds.buttonLeds[static_cast<size_t>(ruido::ButtonId::Save)] >= 0.12f &&
          leds.buttonLeds[static_cast<size_t>(ruido::ButtonId::Save)] <= 0.28f);
    ctrl.onWhiteKeyPressure(0u, 0.75f);
    ctrl.tick(0.016f, tel);
    CHECK(ctrl.leds().whiteKeyLeds[0u] > 0.80f);
    CHECK(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Fx)] > 0.45f &&
          ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Fx)] <= 1.0f);
    ctrl.onWhiteKeyGate(0u, false);
    ctrl.tick(0.016f, tel);
    CHECK(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Fx)] > 0.15f &&
          ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Fx)] <= 0.375f);

    // Universal 11th Key = SHIFT: opens ShiftMap, keeps SHIFT 100%, slow-blinks active model on OP1
    // (15%..100%) with OP2/OP3 at 15%, ghosts unassigned keys dark (0%), and lights SCENE & SOLO:
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, true);
    ctrl.tick(0.016f, tel);
    CHECK(ctrl.hud().mode == ruido::HudMode::ShiftMap && ctrl.hud().shiftHeld);
    CHECK(near(ctrl.leds().blackKeyLeds[ruido::kShiftBlackKeyIdx], 1.0f));
    CHECK(near(ctrl.leds().whiteKeyLeds[0], 0.0f));
    CHECK(ctrl.leds().blackKeyLeds[0] >= 0.15f && ctrl.leds().blackKeyLeds[0] <= 1.0f);
    CHECK(near(ctrl.leds().blackKeyLeds[1], 0.15f));
    CHECK(near(ctrl.leds().blackKeyLeds[2], 0.15f));
    CHECK(near(ctrl.leds().blackKeyLeds[3], 0.0f));
    CHECK(near(ctrl.leds().whiteKeyLeds[8], 0.80f));
    CHECK(near(ctrl.leds().whiteKeyLeds[9], 0.40f));
    CHECK(near(ctrl.leds().whiteKeyLeds[12], 0.80f));
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, false);
    ctrl.tick(0.016f, tel);

    // White Keys 13-16 (MUTE 1-4) reflect steady oscillator sound status (80% >= 20 Hz, 25% < 20
    // Hz, 0% muted/silent) and NEVER dance with sub-audio LFO breathing; HOLD rests at exact 15%:
    CHECK(near(ctrl.leds().whiteKeyLeds[12], 0.80f));
    CHECK(near(ctrl.leds().blackKeyLeds[ruido::kHoldBlackKeyIdx], 0.15f));

    ctrl.onButtonEvent(ruido::ButtonId::OctPlus, true);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, -110);
    ctrl.onButtonEvent(ruido::ButtonId::OctPlus, false);
    CHECK(ctrl.state().voices[0].frequencyHz < 5.0f);
    bool consoleSteady = true;
    for (int i = 0; i < 200; ++i) {
        ctrl.tick(0.016f, tel);
        if (!near(ctrl.leds().whiteKeyLeds[12], 0.25f) ||
            !near(ctrl.leds().whiteKeyLeds[13], 0.80f) ||
            !near(ctrl.leds().blackKeyLeds[ruido::kHoldBlackKeyIdx], 0.15f)) {
            consoleSteady = false;
        }
    }
    CHECK(consoleSteady);

    // Verify dual-channel PLAY/STOP split cap:
    // - Sound ON (AUDIO OUTPUT = ON): PLAY (Green) = 0.0, STOP (Red) = 1.0
    // - Mid-transition (~32 ms): both channels > 0 (smooth Yellow/Amber optical crossfade)
    // - Quiet (AUDIO OUTPUT = OFF settled): PLAY (Green) = 1.0, STOP (Red) = 0.0
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::PlayStop)], 0.0f));
    CHECK(near(ctrl.leds().stopLed, 1.0f));

    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    ctrl.tick(0.032f, tel);
    CHECK(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::PlayStop)] > 0.15f &&
          ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::PlayStop)] < 0.85f);
    CHECK(ctrl.leds().stopLed > 0.15f && ctrl.leds().stopLed < 0.85f);

    for (int i = 0; i < 20; ++i) {
        ctrl.tick(0.050f, tel);
    }
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::PlayStop)], 1.0f));
    CHECK(near(ctrl.leds().stopLed, 0.0f));

    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    for (int i = 0; i < 20; ++i) {
        ctrl.tick(0.050f, tel);
    }
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::PlayStop)], 0.0f));
    CHECK(near(ctrl.leds().stopLed, 1.0f));
}

void testMonochromeCrtScanlineAndUncompressedWave() {
    std::printf("[Test 6] Monochrome CRT Equivalence, Pure B&W & Zero Wave Compression...\n");
    ruido::DroneEngine engine;
    ruido::RuidoController ctrl;
    ruido::ScopeHudRenderer renderer;

    engine.init(ruido::kBaseSampleRate);
    ctrl.attachControlBus(&engine.controlBus());
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    engine.snapParametersToLatest();

    // Open the latching FX Filter page so live CRT beam + HUD + MS-20 filter curve render
    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 32);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob2, 90);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob3, -32);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob4, 120);

    std::array<float, ruido::kBlockFrames> outL{};
    std::array<float, ruido::kBlockFrames> outR{};
    for (int f = 0; f < 6; ++f) {
        for (int b = 0; b < 10; ++b) {
            engine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
            renderer.ingestScopeRing(engine.scopeBuffer());
        }
        ctrl.tick(0.050f, engine.telemetry());
        renderer.prepareFrame(0.016f, ctrl.state(), ctrl.hud(), engine.telemetry());
    }

    // 1. Render via 15 x (240x16) strips vs 30 x (240x8) vs 10 x (240x24)
    static std::array<uint16_t, 240u * 240u> img16{};
    static std::array<uint16_t, 240u * 240u> img8{};
    static std::array<uint16_t, 240u * 240u> img24{};

    renderer.renderFullScreenStrips(img16.data());
    for (uint16_t y = 0u; y < 240u; y = static_cast<uint16_t>(y + 8u)) {
        renderer.renderStrip(y, 8u, img8.data() + static_cast<size_t>(y) * 240u);
    }
    for (uint16_t y = 0u; y < 240u; y = static_cast<uint16_t>(y + 24u)) {
        renderer.renderStrip(y, 24u, img24.data() + static_cast<size_t>(y) * 240u);
    }

    bool identical8 = true;
    bool identical24 = true;
    bool strictlyMonochrome = true;
    size_t litPixels = 0u;
    size_t pitchBlackPixels = 0u;

    for (size_t i = 0u; i < img16.size(); ++i) {
        const uint16_t px = img16[i];
        if (px != img8[i]) {
            identical8 = false;
        }
        if (px != img24[i]) {
            identical24 = false;
        }
        const uint16_t r5 = (px >> 11u) & 0x1Fu;
        const uint16_t g6 = (px >> 5u) & 0x3Fu;
        const uint16_t b5 = px & 0x1Fu;
        if (r5 != b5 || g6 != ((r5 << 1u) | (r5 >> 4u))) {
            strictlyMonochrome = false;
        }
        if (px == 0x0000u) {
            ++pitchBlackPixels;
        }
        if (px > 0x18E3u) {
            ++litPixels;
        }
    }
    CHECK(identical8);
    CHECK(identical24);
    CHECK(strictlyMonochrome);
    CHECK(pitchBlackPixels > 16000u); // Pitch-black #000000 sky preserved above full-screen filter
    CHECK(litPixels > 2400u);

    // 2. Verify zero vertical waveform compression when non-filter HUD opens vs closes:
    // Close FX page, let the filter backdrop dim recovery settle cleanly, then compare Frequency
    // HUD open (opacity = 1.0) vs HUD dismissed (opacity = 0.0) on the exact frozen trace!
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    ctrl.tick(0.250f, engine.telemetry());
    ruido::HudState freqOpenHud = ctrl.hud();
    freqOpenHud.mode = ruido::HudMode::VoiceFrequency;
    freqOpenHud.knobBank = ruido::KnobBankMode::Frequency;
    freqOpenHud.freqPageOpen = true;
    freqOpenHud.opacity = 1.0f;
    freqOpenHud.scopeFrozen = true;
    for (int settle = 0; settle < 16; ++settle) {
        renderer.prepareFrame(0.150f, ctrl.state(), freqOpenHud, engine.telemetry());
    }
    renderer.renderFullScreenStrips(img16.data()); // Frequency HUD opacity == 1.0

    ruido::HudState hiddenHud = ctrl.hud();
    hiddenHud.opacity = 0.0f;
    hiddenHud.mode = ruido::HudMode::None;
    hiddenHud.scopeFrozen = true;
    renderer.prepareFrame(0.016f, ctrl.state(), hiddenHud, engine.telemetry());
    renderer.renderFullScreenStrips(img8.data()); // HUD opacity == 0.0
    size_t idleBlackPixels = 0u;
    for (const uint16_t px : img8) {
        if (px == 0x0000u) {
            ++idleBlackPixels;
        }
    }
    CHECK(idleBlackPixels > 20000u); // Pitch-black #000000 idle CRT background preserved

    bool centerWaveUncompressed = true;
    size_t centerLit = 0u;
    for (size_t y = 48u; y < 136u; ++y) {
        for (size_t x = 0u; x < 240u; ++x) {
            const uint16_t pHud = img16[y * 240u + x];
            const uint16_t pIdle = img8[y * 240u + x];
            if (pHud != pIdle) {
                centerWaveUncompressed = false;
            }
            if (pIdle > 0x1082u) {
                ++centerLit;
            }
        }
    }
    CHECK(centerWaveUncompressed);
    CHECK(centerLit > 400u);

    // 3. Verify idle CRT trace spans all 240 horizontal columns edge-to-edge
    size_t colsWithTrace = 0u;
    for (size_t x = 0u; x < 240u; ++x) {
        bool colLit = false;
        for (size_t y = 4u; y < 236u; ++y) {
            if (img8[y * 240u + x] > 0x1082u) {
                colLit = true;
                break;
            }
        }
        if (colLit) {
            ++colsWithTrace;
        }
    }
    CHECK(colsWithTrace == 240u);

    // 4. Verify GLO mixer renders 0% identically for muted voices regardless of remembered level
    ruido::EngineControlState stMuteA = ctrl.state();
    stMuteA.voices[0].muted = true;
    stMuteA.voices[0].amplitude = 0.85f;
    ruido::EngineControlState stMuteB = stMuteA;
    stMuteB.voices[0].amplitude = 0.18f;

    ruido::HudState gloHud = ctrl.hud();
    gloHud.mode = ruido::HudMode::Amplitude;
    gloHud.knobBank = ruido::KnobBankMode::Amplitude;
    gloHud.opacity = 1.0f;
    gloHud.scopeFrozen = true;

    for (int f = 0; f < 10; ++f) {
        renderer.prepareFrame(0.025f, stMuteA, gloHud, engine.telemetry());
    }
    renderer.renderFullScreenStrips(img16.data());
    renderer.prepareFrame(0.016f, stMuteB, gloHud, engine.telemetry());
    renderer.renderFullScreenStrips(img8.data());

    bool mutedMixerShowsZero = true;
    for (size_t y = 190u; y < 236u; ++y) {
        for (size_t x = 0u; x < 60u; ++x) {
            if (img16[y * 240u + x] != img8[y * 240u + x]) {
                mutedMixerShowsZero = false;
            }
        }
    }
    CHECK(mutedMixerShowsZero);

    // 5. Verify coupled 4-voice caustic ribbon responds to muting Osc 2-4 (solo Osc 1)
    // while keeping open edge-to-edge 240-column coverage and organic frame-to-frame motion.
    if (ctrl.hud().mode != ruido::HudMode::None) {
        ctrl.onButtonEvent(ruido::ButtonId::Home, true);
        ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    }
    renderer.prepareFrame(0.016f, ctrl.state(), ctrl.hud(), engine.telemetry());
    renderer.renderFullScreenStrips(img24.data()); // Live 4-voice caustic mesh

    ctrl.onButtonEvent(ruido::ButtonId::Edit, true);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, false);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob2, -240);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob3, -240);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob4, -240);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    for (int f = 0; f < 12; ++f) {
        ctrl.tick(0.025f, engine.telemetry());
    }

    for (int b = 0; b < 18; ++b) {
        engine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
        renderer.ingestScopeRing(engine.scopeBuffer());
    }
    renderer.prepareFrame(0.032f, ctrl.state(), ctrl.hud(), engine.telemetry());
    renderer.renderFullScreenStrips(img16.data()); // Solo Osc 1 frame A

    for (int b = 0; b < 10; ++b) {
        engine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
        renderer.ingestScopeRing(engine.scopeBuffer());
    }
    renderer.prepareFrame(0.032f, ctrl.state(), ctrl.hud(), engine.telemetry());
    renderer.renderFullScreenStrips(img8.data()); // Solo Osc 1 frame B

    size_t chordVsSoloDiffs = 0u;
    size_t soloFrameMotionDiffs = 0u;
    size_t soloColsLit = 0u;
    for (size_t x = 0u; x < 240u; ++x) {
        bool colLit = false;
        for (size_t y = 20u; y < 220u; ++y) {
            const size_t idx = y * 240u + x;
            if (img24[idx] != img16[idx]) {
                ++chordVsSoloDiffs;
            }
            if (img16[idx] != img8[idx]) {
                ++soloFrameMotionDiffs;
            }
            if (img16[idx] > 0x1082u) {
                colLit = true;
            }
        }
        if (colLit) {
            ++soloColsLit;
        }
    }
    CHECK(chordVsSoloDiffs > 500u);
    CHECK(soloFrameMotionDiffs > 40u);
    CHECK(soloColsLit == 240u);

    // 6. Verify 4096-sample super-period lock & phosphor persistence eliminate 30 Hz chord tremble:
    // Part A: Pure 3:2 fifth + 2:1 + 3:1 lock (55, 82.5, 110, 165 Hz) advancing by ~17.4 ms
    // (~0.96 cycles of 55 Hz, where naive single-cycle triggering flips Osc 2 upside-down!)
    ruido::DroneEngine calmEngine;
    ruido::RuidoController calmCtrl;
    calmCtrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    calmCtrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    calmCtrl.onButtonEvent(ruido::ButtonId::Home, true);
    calmCtrl.onButtonEvent(ruido::ButtonId::Home, false);
    ruido::ScopeHudRenderer calmRenderer;
    calmEngine.init(ruido::kBaseSampleRate);
    calmEngine.setAnalogCharacterEnabled(false, true);

    ruido::EngineControlState lockedSt = ruido::EngineControlState::makeDefault();
    lockedSt.global.masterRun = true;
    lockedSt.voices[0].frequencyHz = 55.0f;
    lockedSt.voices[1].frequencyHz = 82.5f;
    lockedSt.voices[2].frequencyHz = 110.0f;
    lockedSt.voices[3].frequencyHz = 165.0f;
    calmEngine.controlBus().publish(lockedSt);
    calmEngine.snapParametersToLatest();

    // Settle initial boot AC-coupling capacitor transient (~0.5 s) before measuring scope lock
    std::array<ruido::ScopeFrame, ruido::kBlockFrames> scopeDrain{};
    for (int b = 0; b < 360; ++b) {
        calmEngine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
        calmEngine.scopeBuffer().popBatch(scopeDrain.data(), scopeDrain.size());
    }

    for (int f = 0; f < 10; ++f) {
        for (int b = 0; b < 12; ++b) {
            calmEngine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
            calmRenderer.ingestScopeRing(calmEngine.scopeBuffer());
        }
        calmRenderer.prepareFrame(0.0174f, lockedSt, calmCtrl.hud(), calmEngine.telemetry());
    }
    calmRenderer.renderFullScreenStrips(img16.data());

    for (int b = 0; b < 12; ++b) {
        calmEngine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
        calmRenderer.ingestScopeRing(calmEngine.scopeBuffer());
    }
    calmRenderer.prepareFrame(0.0174f, lockedSt, calmCtrl.hud(), calmEngine.telemetry());
    calmRenderer.renderFullScreenStrips(img8.data());

    auto measureMeanGrayDelta = [&]() -> double {
        double sum = 0.0;
        for (size_t i = 0u; i < img16.size(); ++i) {
            const int gA = static_cast<int>((img16[i] >> 5u) & 0x3Fu) * 4;
            const int gB = static_cast<int>((img8[i] >> 5u) & 0x3Fu) * 4;
            sum += static_cast<double>((gA >= gB) ? (gA - gB) : (gB - gA));
        }
        return sum / static_cast<double>(img16.size());
    };
    const double lockedDelta = measureMeanGrayDelta();

    // Part B: Default free-beating boot chord (55 + 82.41 + 110.15 + 164.81 Hz + analog drift)
    calmEngine.setAnalogCharacterEnabled(true, true);
    calmEngine.controlBus().publish(calmCtrl.state());
    calmEngine.snapParametersToLatest();
    calmRenderer.reset();
    for (int f = 0; f < 10; ++f) {
        for (int b = 0; b < 12; ++b) {
            calmEngine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
            calmRenderer.ingestScopeRing(calmEngine.scopeBuffer());
        }
        calmRenderer.prepareFrame(0.0174f, calmCtrl.state(), calmCtrl.hud(),
                                  calmEngine.telemetry());
    }
    calmRenderer.renderFullScreenStrips(img16.data());
    for (int b = 0; b < 12; ++b) {
        calmEngine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
        calmRenderer.ingestScopeRing(calmEngine.scopeBuffer());
    }
    calmRenderer.prepareFrame(0.0174f, calmCtrl.state(), calmCtrl.hud(), calmEngine.telemetry());
    calmRenderer.renderFullScreenStrips(img8.data());
    const double beatingDelta = measureMeanGrayDelta();

    std::printf("  Super-period stability |dLum|: locked 3:2 fifth = %.3f, free-beating = %.3f\n",
                lockedDelta, beatingDelta);
    CHECK(lockedDelta < 0.8);
    // Free-beating ceiling allows the fully open (zero-cost) parked 28 kHz LPF's crisper edges.
    CHECK(beatingDelta < 9.5);

    // 7. Verify Full-Screen (x = 0..239, y = 26..186, 160 px) Dual-Resonance MS-20 Filter Graph,
    //    0% Voice Offset on GLO GlobalFilter, and smooth 72% BG Wave Dimming on FX open/close:
    ruido::RuidoController a3Ctrl;
    ruido::EngineControlState a3State = ruido::EngineControlState::makeDefault();
    a3State.global.masterRun = true;
    for (size_t v = 0u; v < ruido::kNumOscillators; ++v) {
        a3State.voices[v].hpCutoffHz = 150.0f;
        a3State.voices[v].hpResonance = 0.72f;
        a3State.voices[v].lpCutoffHz = 1500.0f;
        a3State.voices[v].lpResonance = 0.78f;
    }

    // Freeze calmRenderer's scope trace so background luminance is 100% deterministic across steps
    ruido::HudState idleFrozen{};
    idleFrozen.mode = ruido::HudMode::None;
    idleFrozen.opacity = 0.0f;
    idleFrozen.scopeFrozen = true;
    calmRenderer.prepareFrame(0.016f, a3State, idleFrozen, calmEngine.telemetry());
    calmRenderer.renderFullScreenStrips(img24.data()); // Baseline 100% undimmed background

    auto sumUpperBandGray = [](const std::array<uint16_t, 240u * 240u>& img) -> double {
        double sum = 0.0;
        // Measure y = 38..80 in outer columns (x < 76 or x >= 196), strictly outside top header
        // scrim (0..34), 0 dB horizon (y = 86), and 150..1500 Hz resonant horns (x = 92..182)
        for (size_t y = 38u; y < 80u; ++y) {
            for (size_t x = 0u; x < 240u; ++x) {
                if (x >= 76u && x < 196u) {
                    continue;
                }
                sum += static_cast<double>((img[y * 240u + x] >> 5u) & 0x3Fu) * 4.0;
            }
        }
        return sum;
    };
    const double lumIdle = sumUpperBandGray(img24);
    CHECK(lumIdle > 2000.0);

    // Open FX Filter page: step 64 ms (4 x 16 ms) -> mid-attack fade-out; then settle -> 100%
    // hidden
    a3Ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    a3Ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    for (int step = 0; step < 4; ++step) {
        a3Ctrl.tick(0.016f, calmEngine.telemetry());
        ruido::HudState h = a3Ctrl.hud();
        h.scopeFrozen = true;
        calmRenderer.prepareFrame(0.016f, a3State, h, calmEngine.telemetry());
    }
    calmRenderer.renderFullScreenStrips(img16.data());
    const double lumMidAttack = sumUpperBandGray(img16);

    for (int step = 0; step < 20; ++step) {
        a3Ctrl.tick(0.080f, calmEngine.telemetry());
        ruido::HudState h = a3Ctrl.hud();
        h.scopeFrozen = true;
        calmRenderer.prepareFrame(0.080f, a3State, h, calmEngine.telemetry());
    }
    calmRenderer.renderFullScreenStrips(img16.data());
    const double lumSettledFilter = sumUpperBandGray(img16);
    CHECK(lumMidAttack < lumIdle * 0.96 && lumMidAttack > 50.0);
    CHECK(lumSettledFilter == 0.0); // 100% hidden BG oscilloscope while FX menu is open

    // Verify full-screen filter zone: resonant horns reach upper half (y = 26..80)
    // and passband silhouette fills all the way down to kGraphBaselineY (y = 183)!
    size_t hornPixels = 0u;
    size_t fullFillPixels = 0u;
    for (size_t x = 90u; x < 185u; ++x) {
        for (size_t y = 26u; y < 80u; ++y) {
            if (img16[y * 240u + x] > 0x3186u) {
                ++hornPixels;
            }
        }
        for (size_t y = 92u; y <= 183u; ++y) {
            if (((img16[y * 240u + x] >> 5u) & 0x3Fu) >= 4u) {
                ++fullFillPixels;
            }
        }
    }
    CHECK(hornPixels > 160u);
    CHECK(fullFillPixels > 2400u);

    // Verify 0% Voice Offset: GlobalFilter matches FX VoiceFilter pixel-for-pixel across
    // the entire full-screen filter viewport (x = 0..239, y = 26..183)
    ruido::HudState gloFilterHud = a3Ctrl.hud();
    gloFilterHud.fxPageOpen = false;
    gloFilterHud.mode = ruido::HudMode::KeyboardPlay;
    gloFilterHud.activePunch = ruido::KeyPunchKind::DubLpfDrop;
    gloFilterHud.knobBank = ruido::KnobBankMode::GlobalFilter;
    gloFilterHud.scopeFrozen = true;
    for (int step = 0; step < 12; ++step) {
        calmRenderer.prepareFrame(0.080f, a3State, gloFilterHud, calmEngine.telemetry());
    }
    calmRenderer.renderFullScreenStrips(img8.data());
    bool zeroVoiceOffsetIdentical = true;
    for (size_t y = 26u; y <= 183u; ++y) {
        for (size_t x = 0u; x < 240u; ++x) {
            if (img16[y * 240u + x] != img8[y * 240u + x]) {
                zeroVoiceOffsetIdentical = false;
            }
        }
    }
    CHECK(zeroVoiceOffsetIdentical);

    // Close FX: verify smooth 150 ms recovery transition (no 1-frame snap) back to 100%
    a3Ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    a3Ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    for (int step = 0; step < 4; ++step) { // 4 x 16 ms = 64 ms (~43% of 150 ms fade)
        a3Ctrl.tick(0.016f, calmEngine.telemetry());
        ruido::HudState h = a3Ctrl.hud();
        h.scopeFrozen = true;
        calmRenderer.prepareFrame(0.016f, a3State, h, calmEngine.telemetry());
    }
    calmRenderer.renderFullScreenStrips(img8.data());
    const double lumMidRelease = sumUpperBandGray(img8);
    CHECK(lumMidRelease > lumIdle * 0.10);
    CHECK(lumMidRelease < lumIdle * 0.96);

    for (int step = 0; step < 25; ++step) {
        a3Ctrl.tick(0.100f, calmEngine.telemetry());
        ruido::HudState h = a3Ctrl.hud();
        h.scopeFrozen = true;
        calmRenderer.prepareFrame(0.100f, a3State, h, calmEngine.telemetry());
    }
    calmRenderer.renderFullScreenStrips(img8.data());
    const double lumRecovered = sumUpperBandGray(img8);
    CHECK(near(static_cast<float>(lumRecovered / lumIdle), 1.0f, 0.01f));

    // Verify edge-to-edge horizontal span (x = 0..3 and x = 236..239), top-of-viewport Korg35
    // self-oscillation crest (y = 26..36), and 8/16/24-row strip bit-exactness on FX page:
    {
        ruido::ScopeHudRenderer fltFullRenderer;
        ruido::EngineControlState fltFullSt = ruido::EngineControlState::makeDefault();
        fltFullSt.global.masterRun = true;
        fltFullSt.global.masterTrim = 0.0f;
        fltFullSt.voices[0].hpCutoffHz = ruido::kFilterCutoffMinHz;
        fltFullSt.voices[0].hpResonance = 0.0f;
        fltFullSt.voices[0].lpCutoffHz = ruido::kFilterCutoffMaxHz;
        fltFullSt.voices[0].lpResonance = 0.0f;
        a3Ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
        a3Ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
        for (int step = 0; step < 12; ++step) {
            a3Ctrl.tick(0.032f, calmEngine.telemetry());
            fltFullRenderer.prepareFrame(0.032f, fltFullSt, a3Ctrl.hud(), calmEngine.telemetry());
        }
        fltFullRenderer.renderFullScreenStrips(img16.data());
        size_t leftEdgeFltLit = 0u;
        size_t rightEdgeFltLit = 0u;
        for (size_t y = 84u; y <= 183u; ++y) {
            for (size_t x = 0u; x <= 3u; ++x) {
                if (((img16[y * 240u + x] >> 5u) & 0x3Fu) >= 4u) {
                    ++leftEdgeFltLit;
                }
            }
            for (size_t x = 236u; x <= 239u; ++x) {
                if (((img16[y * 240u + x] >> 5u) & 0x3Fu) >= 4u) {
                    ++rightEdgeFltLit;
                }
            }
        }
        CHECK(leftEdgeFltLit > 80u);
        CHECK(rightEdgeFltLit > 80u);

        // Crank LP RES -> 0.98 at 800 Hz: Korg35 horn reaches top viewport rows y = 26..36
        fltFullSt.voices[0].lpCutoffHz = 800.0f;
        fltFullSt.voices[0].lpResonance = 0.98f;
        for (int step = 0; step < 12; ++step) {
            fltFullRenderer.prepareFrame(0.040f, fltFullSt, a3Ctrl.hud(), calmEngine.telemetry());
        }
        fltFullRenderer.renderFullScreenStrips(img16.data());
        for (uint16_t y = 0u; y < 240u; y = static_cast<uint16_t>(y + 8u)) {
            fltFullRenderer.renderStrip(y, 8u, img8.data() + static_cast<size_t>(y) * 240u);
        }
        for (uint16_t y = 0u; y < 240u; y = static_cast<uint16_t>(y + 24u)) {
            fltFullRenderer.renderStrip(y, 24u, img24.data() + static_cast<size_t>(y) * 240u);
        }
        bool fltStripEq = true;
        size_t topViewportHornLit = 0u;
        for (size_t i = 0u; i < img16.size(); ++i) {
            if (img16[i] != img8[i] || img16[i] != img24[i]) {
                fltStripEq = false;
            }
        }
        for (size_t y = 26u; y <= 36u; ++y) {
            for (size_t x = 0u; x < 240u; ++x) {
                if (((img16[y * 240u + x] >> 5u) & 0x3Fu) >= 16u) {
                    ++topViewportHornLit;
                }
            }
        }
        CHECK(fltStripEq);
        CHECK(topViewportHornLit > 20u);
    }

    // 8. Verify Zero Hard-Cut Transitions:
    //    (a) Active wave -> y=120 flatline on PLAY/STOP off (no 1-frame snap)
    //    (b) y=120 flatline -> active wave on PLAY/STOP resume (smooth expansion)
    //    (c) Stream stall (paused audio engine) -> y=120 flatline
    //    (d) Momentary modifier release dissolves outgoing HUD view without FREQUENCY flash
    //    (e) Live HOME dismissal dissolves smoothly without 1-frame backdrop snap
    ruido::DroneEngine trEngine;
    ruido::RuidoController trCtrl;
    ruido::ScopeHudRenderer trRenderer;
    trEngine.init(ruido::kBaseSampleRate);
    trCtrl.attachControlBus(&trEngine.controlBus());
    trCtrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    trCtrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    trCtrl.onButtonEvent(ruido::ButtonId::Home, true);
    trCtrl.onButtonEvent(ruido::ButtonId::Home, false);
    trEngine.snapParametersToLatest();

    for (int f = 0; f < 16; ++f) {
        for (int b = 0; b < 12; ++b) {
            trEngine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
            trRenderer.ingestScopeRing(trEngine.scopeBuffer());
        }
        trCtrl.tick(0.016f, trEngine.telemetry());
        trRenderer.prepareFrame(0.016f, trCtrl.state(), trCtrl.hud(), trEngine.telemetry());
    }
    trRenderer.renderFullScreenStrips(img24.data());

    // Measure energy-weighted RMS vertical radius around y=120 & core filament span (g6 >= 24)
    // using pure scope frames (idleHud) so HUD text at top/bottom never clips y=4..236!
    ruido::HudState pureScopeHud{};
    pureScopeHud.mode = ruido::HudMode::None;
    pureScopeHud.opacity = 0.0f;

    auto measureWaveMetrics = [](const std::array<uint16_t, 240u * 240u>& img, int& coreSpanOut,
                                 int& minCoreOut, int& maxCoreOut, uint16_t minWeightG6 = 8u,
                                 uint16_t minCoreG6 = 14u) -> double {
        int minY = 240;
        int maxY = -1;
        double sumWeightedY2 = 0.0;
        double sumWeight = 0.0;
        // Scan y = 20..220 to exclude the idle top-right stereo peak meter at y = 8..13.
        for (int y = 20; y <= 220; ++y) {
            const double dy = static_cast<double>(y) - 120.0;
            for (size_t x = 0u; x < 240u; ++x) {
                const uint16_t g6 = (img[static_cast<size_t>(y) * 240u + x] >> 5u) & 0x3Fu;
                if (g6 >= minWeightG6) {
                    const double w = static_cast<double>(g6);
                    sumWeightedY2 += w * dy * dy;
                    sumWeight += w;
                }
                if (g6 >= minCoreG6) {
                    if (y < minY) {
                        minY = y;
                    }
                    if (y > maxY) {
                        maxY = y;
                    }
                }
            }
        }
        minCoreOut = minY;
        maxCoreOut = maxY;
        coreSpanOut = (maxY >= minY) ? (maxY - minY + 1) : 0;
        return (sumWeight > 0.0) ? std::sqrt(sumWeightedY2 / sumWeight) : 0.0;
    };

    trRenderer.prepareFrame(0.016f, trCtrl.state(), pureScopeHud, trEngine.telemetry());
    trRenderer.renderFullScreenStrips(img24.data());
    int spanActive = 0;
    int minAct = 0;
    int maxAct = 0;
    const double rmsYActive = measureWaveMetrics(img24, spanActive, minAct, maxAct);
    CHECK(spanActive > 125);
    CHECK(rmsYActive > 28.0);

    // (a) Stop audio via PLAY/STOP: after 80 ms (5 frames, past DSP mute + ring window delay),
    //     waveform must smoothly contract toward y=120 rather than snapping in 1 frame!
    trCtrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    trCtrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    for (int f = 0; f < 5; ++f) {
        for (int b = 0; b < 12; ++b) {
            trEngine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
            trRenderer.ingestScopeRing(trEngine.scopeBuffer());
        }
        trCtrl.tick(0.016f, trEngine.telemetry());
        trRenderer.prepareFrame(0.016f, trCtrl.state(), pureScopeHud, trEngine.telemetry());
    }
    trRenderer.renderFullScreenStrips(img16.data());
    int spanStop80ms = 0;
    int min80 = 0;
    int max80 = 0;
    const double rmsYStop80ms = measureWaveMetrics(img16, spanStop80ms, min80, max80);
    CHECK(rmsYStop80ms > 12.0);
    CHECK(rmsYStop80ms < rmsYActive * 0.94);

    // Step another 112 ms (7 frames -> 192 ms total): monotonically narrower ribbon
    for (int f = 0; f < 7; ++f) {
        for (int b = 0; b < 12; ++b) {
            trEngine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
            trRenderer.ingestScopeRing(trEngine.scopeBuffer());
        }
        trCtrl.tick(0.016f, trEngine.telemetry());
        trRenderer.prepareFrame(0.016f, trCtrl.state(), pureScopeHud, trEngine.telemetry());
    }
    trRenderer.renderFullScreenStrips(img16.data());
    int spanStop192ms = 0;
    int min192 = 0;
    int max192 = 0;
    const double rmsYStop192ms = measureWaveMetrics(img16, spanStop192ms, min192, max192);
    CHECK(rmsYStop192ms > 3.5);
    CHECK(rmsYStop192ms < rmsYStop80ms * 0.80);

    // Settle to 1.15 s: cleanly converged onto y=120 horizon across all 240 columns
    for (int f = 0; f < 30; ++f) {
        for (int b = 0; b < 24; ++b) {
            trEngine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
            trRenderer.ingestScopeRing(trEngine.scopeBuffer());
        }
        trCtrl.tick(0.032f, trEngine.telemetry());
        trRenderer.prepareFrame(0.032f, trCtrl.state(), pureScopeHud, trEngine.telemetry());
    }
    trRenderer.renderFullScreenStrips(img8.data());
    int spanFlatline = 0;
    int minFlat = 0;
    int maxFlat = 0;
    const double rmsYFlatline = measureWaveMetrics(img8, spanFlatline, minFlat, maxFlat, 4u, 6u);
    std::printf("  Wave->Flatline RMS-Y: active=%.1fpx -> 80ms=%.1fpx -> 192ms=%.1fpx -> "
                "flat=%.2fpx (coreSpan=%d)\n",
                rmsYActive, rmsYStop80ms, rmsYStop192ms, rmsYFlatline, spanFlatline);
    CHECK(spanFlatline >= 1 && spanFlatline <= 6);
    CHECK(minFlat >= 117 && maxFlat <= 123);
    CHECK(rmsYFlatline < 3.0);
    size_t horizonCols = 0u;
    for (size_t x = 0u; x < 240u; ++x) {
        const uint16_t g6 = (img8[120u * 240u + x] >> 5u) & 0x3Fu;
        if (g6 >= 6u && g6 <= 20u) {
            ++horizonCols;
        }
    }
    CHECK(horizonCols == 240u);

    // (b) Resume audio via PLAY/STOP: after 48 ms, wave expands smoothly out of y=120 (no snap)
    trCtrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    trCtrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    for (int f = 0; f < 3; ++f) {
        for (int b = 0; b < 12; ++b) {
            trEngine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
            trRenderer.ingestScopeRing(trEngine.scopeBuffer());
        }
        trCtrl.tick(0.016f, trEngine.telemetry());
        trRenderer.prepareFrame(0.016f, trCtrl.state(), pureScopeHud, trEngine.telemetry());
    }
    trRenderer.renderFullScreenStrips(img16.data());
    int spanResume48ms = 0;
    int minRes48 = 0;
    int maxRes48 = 0;
    const double rmsYResume48ms =
        measureWaveMetrics(img16, spanResume48ms, minRes48, maxRes48, 4u, 6u);
    CHECK(rmsYResume48ms > rmsYFlatline + 5.0);
    CHECK(rmsYResume48ms < rmsYActive * 0.92);

    // Settle back to full active wave
    for (int f = 0; f < 24; ++f) {
        for (int b = 0; b < 16; ++b) {
            trEngine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
            trRenderer.ingestScopeRing(trEngine.scopeBuffer());
        }
        trCtrl.tick(0.025f, trEngine.telemetry());
        trRenderer.prepareFrame(0.025f, trCtrl.state(), pureScopeHud, trEngine.telemetry());
    }
    trRenderer.renderFullScreenStrips(img16.data());
    int spanResumedFull = 0;
    int minFull = 0;
    int maxFull = 0;
    const double rmsYResumedFull = measureWaveMetrics(img16, spanResumedFull, minFull, maxFull);
    CHECK(rmsYResumedFull > 20.0);

    // (c) Simulate paused audio engine (zero scope pushes for > 65 ms): smooth collapse to flatline
    for (int f = 0; f < 3; ++f) {
        trCtrl.tick(0.040f, trEngine.telemetry());
        trRenderer.prepareFrame(0.040f, trCtrl.state(), pureScopeHud, trEngine.telemetry());
    }
    trRenderer.renderFullScreenStrips(img16.data());
    int spanStallMid = 0;
    int minStallMid = 0;
    int maxStallMid = 0;
    const double rmsYStallMid = measureWaveMetrics(img16, spanStallMid, minStallMid, maxStallMid);
    CHECK(rmsYStallMid > 8.0 && rmsYStallMid < rmsYResumedFull * 0.88);

    for (int f = 0; f < 28; ++f) {
        trCtrl.tick(0.035f, trEngine.telemetry());
        trRenderer.prepareFrame(0.035f, trCtrl.state(), pureScopeHud, trEngine.telemetry());
    }
    trRenderer.renderFullScreenStrips(img8.data());
    int spanStallEnd = 0;
    int minStallEnd = 0;
    int maxStallEnd = 0;
    const double rmsYStallEnd = measureWaveMetrics(img8, spanStallEnd, minStallEnd, maxStallEnd);
    CHECK(spanStallEnd >= 1 && spanStallEnd <= 6);
    CHECK(rmsYStallEnd < 3.5);

    // Clear latched PlayStop switch HUD via HOME and resume live scope feed before testing
    // unlatched momentary HUD dissolve transitions
    trCtrl.onButtonEvent(ruido::ButtonId::Home, true);
    trCtrl.onButtonEvent(ruido::ButtonId::Home, false);
    for (int f = 0; f < 16; ++f) {
        for (int b = 0; b < 12; ++b) {
            trEngine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
            trRenderer.ingestScopeRing(trEngine.scopeBuffer());
        }
        trCtrl.tick(0.020f, trEngine.telemetry());
        trRenderer.prepareFrame(0.020f, trCtrl.state(), trCtrl.hud(), trEngine.telemetry());
    }

    // (d) Closing EDIT Page 2 (PAN) holds PAN labels smoothly during dissolve (no FREQUENCY snap)
    trCtrl.onButtonEvent(ruido::ButtonId::Edit, true);
    trCtrl.onButtonEvent(ruido::ButtonId::Edit, false);
    trCtrl.onButtonEvent(ruido::ButtonId::Edit, true);
    trCtrl.onButtonEvent(ruido::ButtonId::Edit, false);
    CHECK(trCtrl.hud().panPageOpen);
    for (int f = 0; f < 12; ++f) {
        trCtrl.tick(0.030f, trEngine.telemetry());
        ruido::HudState h = trCtrl.hud();
        h.scopeFrozen = true;
        trRenderer.prepareFrame(0.030f, trCtrl.state(), h, trEngine.telemetry());
    }
    trRenderer.renderFullScreenStrips(img16.data());

    trCtrl.onButtonEvent(ruido::ButtonId::Home, true);
    trCtrl.onButtonEvent(ruido::ButtonId::Home, false);
    CHECK(trCtrl.hud().knobBank == ruido::KnobBankMode::Frequency);
    trCtrl.tick(0.016f, trEngine.telemetry());
    {
        ruido::HudState h = trCtrl.hud();
        h.scopeFrozen = true;
        trRenderer.prepareFrame(0.016f, trCtrl.state(), h, trEngine.telemetry());
    }
    trRenderer.renderFullScreenStrips(img8.data());

    double botStripDelta = 0.0;
    size_t botStripPx = 0u;
    for (size_t y = 212u; y < 232u; ++y) {
        for (size_t x = 0u; x < 240u; ++x) {
            const int gA = static_cast<int>((img16[y * 240u + x] >> 5u) & 0x3Fu) * 4;
            const int gB = static_cast<int>((img8[y * 240u + x] >> 5u) & 0x3Fu) * 4;
            botStripDelta += static_cast<double>((gA >= gB) ? (gA - gB) : (gB - gA));
            ++botStripPx;
        }
    }
    botStripDelta /= static_cast<double>(botStripPx);
    CHECK(botStripDelta < 2.5); // Text readout stays PANNING ("75L..") on frame 1 of fade-out!

    // (e) Live HOME dismissal from FX Filter page smoothly restores background brightness
    trCtrl.onButtonEvent(ruido::ButtonId::Fx, true);
    trCtrl.onButtonEvent(ruido::ButtonId::Fx, false);
    for (int f = 0; f < 16; ++f) {
        for (int b = 0; b < 12; ++b) {
            trEngine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
            trRenderer.ingestScopeRing(trEngine.scopeBuffer());
        }
        trCtrl.tick(0.040f, trEngine.telemetry());
        trRenderer.prepareFrame(0.040f, trCtrl.state(), trCtrl.hud(), trEngine.telemetry());
    }
    trRenderer.renderFullScreenStrips(img16.data());
    const double lumLiveDimmed = sumUpperBandGray(img16);

    trCtrl.onButtonEvent(ruido::ButtonId::Home, true);
    trCtrl.onButtonEvent(ruido::ButtonId::Home, false);
    for (int b = 0; b < 12; ++b) {
        trEngine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
        trRenderer.ingestScopeRing(trEngine.scopeBuffer());
    }
    trCtrl.tick(0.024f, trEngine.telemetry());
    trRenderer.prepareFrame(0.024f, trCtrl.state(), trCtrl.hud(), trEngine.telemetry());
    trRenderer.renderFullScreenStrips(img8.data());
    const double lumLiveHomeMid = sumUpperBandGray(img8);

    for (int f = 0; f < 18; ++f) {
        for (int b = 0; b < 12; ++b) {
            trEngine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
            trRenderer.ingestScopeRing(trEngine.scopeBuffer());
        }
        trCtrl.tick(0.040f, trEngine.telemetry());
        trRenderer.prepareFrame(0.040f, trCtrl.state(), trCtrl.hud(), trEngine.telemetry());
    }
    trRenderer.renderFullScreenStrips(img24.data());
    const double lumLiveHomeSettled = sumUpperBandGray(img24);
    CHECK(lumLiveDimmed == 0.0);
    CHECK(lumLiveHomeMid > lumLiveHomeSettled * 0.02);
    CHECK(lumLiveHomeMid < lumLiveHomeSettled * 0.90);

    // (f) HOME -> FREQUENCY keeps 100% live waveform visible, whereas HOME -> DUTY & DRIFT and
    //     EDIT -> LEVEL all fade the background scope cleanly to #000000:
    {
        auto sumInterColWaveGray = [](const std::array<uint16_t, 240u * 240u>& img) -> double {
            double sum = 0.0;
            // Sample 8 background-only columns (x = 55..58 & 62..65) strictly between Col 0
            // [11..49], the standardized x = 60 lane separator [59..61], and Col 1 [71..109],
            // away from LEVEL 70% knee line (y = 81):
            for (size_t y = 40u; y <= 170u; ++y) {
                if ((y >= 77u && y <= 85u) || (y >= 108u && y <= 116u)) {
                    continue;
                }
                for (size_t x = 55u; x <= 65u; ++x) {
                    if (x >= 59u && x <= 61u) {
                        continue;
                    }
                    sum += static_cast<double>((img[y * 240u + x] >> 5u) & 0x3Fu) * 4.0;
                }
            }
            return sum;
        };
        auto stepLiveFrames = [&](int frames) {
            for (int f = 0; f < frames; ++f) {
                for (int b = 0; b < 8; ++b) {
                    trEngine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
                    trRenderer.ingestScopeRing(trEngine.scopeBuffer());
                }
                trCtrl.tick(0.032f, trEngine.telemetry());
                trRenderer.prepareFrame(0.032f, trCtrl.state(), trCtrl.hud(), trEngine.telemetry());
            }
        };

        trCtrl.onButtonEvent(ruido::ButtonId::Home, true); // 1st -> FREQUENCY (100% wave)
        trCtrl.onButtonEvent(ruido::ButtonId::Home, false);
        stepLiveFrames(10);
        trRenderer.renderFullScreenStrips(img16.data());
        const double lumWaveFreq = sumInterColWaveGray(img16);
        CHECK(lumWaveFreq > 400.0);

        trCtrl.onButtonEvent(ruido::ButtonId::Home, true); // 2nd -> DUTY (0% opaque black BG)
        trCtrl.onButtonEvent(ruido::ButtonId::Home, false);
        stepLiveFrames(10);
        trRenderer.renderFullScreenStrips(img16.data());
        const double lumWaveDuty = sumInterColWaveGray(img16);
        CHECK(lumWaveDuty == 0.0);
        // Standardized mid-brightness vertical oscillator-lane separators at x = 60, 120, 180 on
        // DUTY (`kGraphSeparatorLum = 35.0f`, exact full-lane span `y = 42..181`, 0 px overhang)
        // and photon spine tonemapping (`0` clipped >= 180 glare pixels):
        for (size_t sepX : {60u, 120u, 180u}) {
            CHECK(((img16[41u * 240u + sepX] >> 5u) & 0x3Fu) == 0u);
            CHECK(((img16[182u * 240u + sepX] >> 5u) & 0x3Fu) == 0u);
            for (size_t sepY : {42u, 50u, 72u, 181u}) {
                const uint8_t sepGray =
                    static_cast<uint8_t>(((img16[sepY * 240u + sepX] >> 5u) & 0x3Fu) * 4u);
                const uint8_t bgGray =
                    static_cast<uint8_t>(((img16[sepY * 240u + (sepX - 4u)] >> 5u) & 0x3Fu) * 4u);
                CHECK(sepGray >= 28u && sepGray <= 42u);
                CHECK(bgGray == 0u);
            }
        }
        size_t dutyClippedPx = 0u;
        for (size_t y = 38u; y <= 182u; ++y) {
            for (size_t x = 0u; x < 240u; ++x) {
                if ((((img16[y * 240u + x] >> 5u) & 0x3Fu) * 4u) >= 180u) {
                    ++dutyClippedPx;
                }
            }
        }
        CHECK(dutyClippedPx == 0u);

        trCtrl.onButtonEvent(ruido::ButtonId::Home,
                             true); // 3rd -> DRIFT (0% opaque black BG + lanes)
        trCtrl.onButtonEvent(ruido::ButtonId::Home, false);
        stepLiveFrames(10);
        trRenderer.renderFullScreenStrips(img16.data());
        const double lumWaveDrift = sumInterColWaveGray(img16);
        CHECK(lumWaveDrift == 0.0);
        for (size_t sepX : {60u, 120u, 180u}) {
            const uint8_t sepGray =
                static_cast<uint8_t>(((img16[64u * 240u + sepX] >> 5u) & 0x3Fu) * 4u);
            CHECK(sepGray >= 28u && sepGray <= 42u);
        }

        trCtrl.onButtonEvent(ruido::ButtonId::Edit, true); // EDIT -> LEVEL (0% opaque black BG)
        trCtrl.onButtonEvent(ruido::ButtonId::Edit, false);
        if (!trCtrl.hud().editPageOpen) {
            trCtrl.onButtonEvent(ruido::ButtonId::Edit, true);
            trCtrl.onButtonEvent(ruido::ButtonId::Edit, false);
        }
        CHECK(trCtrl.hud().editPageOpen);
        stepLiveFrames(10);
        trRenderer.renderFullScreenStrips(img16.data());
        const double lumWaveLevel = sumInterColWaveGray(img16);
        CHECK(lumWaveLevel == 0.0);

        trCtrl.onButtonEvent(ruido::ButtonId::Home, true); // Escape back to Clean Scope
        trCtrl.onButtonEvent(ruido::ButtonId::Home, false);
        stepLiveFrames(10);
    }

    // 9. Verify 13 pt Bold top-left title ("FILTER OSC 1"): bright "FILTER" + dimmed "OSC 1"
    ruido::EngineControlState silentCtrl = ruido::EngineControlState::makeDefault();
    silentCtrl.global.masterRun = false;
    silentCtrl.global.masterTrim = 0.0f;
    ruido::ScopeHudRenderer hdrRenderer;
    ruido::HudState filterHud{};
    filterHud.mode = ruido::HudMode::VoiceFilter;
    filterHud.knobBank = ruido::KnobBankMode::VoiceFilter;
    filterHud.focusedVoice = 0u;
    filterHud.opacity = 1.0f;
    filterHud.modifierHeld = true;
    hdrRenderer.prepareFrame(0.016f, silentCtrl, filterHud, trEngine.telemetry());
    hdrRenderer.renderFullScreenStrips(img16.data());

    uint16_t maxG6Main = 0u;
    uint16_t maxG6Suffix = 0u;
    int leftTopY = 240;
    int leftBotY = -1;
    int rightTopY = 240;
    for (int y = 6; y <= 22; ++y) {
        const size_t rowBase = static_cast<size_t>(y) * 240u;
        for (int x = 10; x <= 54; ++x) {
            const uint16_t g6 = (img16[rowBase + static_cast<size_t>(x)] >> 5u) & 0x3Fu;
            if (g6 > maxG6Main) {
                maxG6Main = g6;
            }
            if (g6 >= 16u) {
                if (y < leftTopY) {
                    leftTopY = y;
                }
                if (y > leftBotY) {
                    leftBotY = y;
                }
            }
        }
        for (int x = 59; x <= 100; ++x) {
            const uint16_t g6 = (img16[rowBase + static_cast<size_t>(x)] >> 5u) & 0x3Fu;
            if (g6 > maxG6Suffix) {
                maxG6Suffix = g6;
            }
        }
        // Check "1 / 4" step badge at right edge (x = 195..230, kFontSansMedium at y = 6)
        for (int x = 195; x <= 230; ++x) {
            const uint16_t g6 = (img16[rowBase + static_cast<size_t>(x)] >> 5u) & 0x3Fu;
            if (g6 >= 16u && y < rightTopY) {
                rightTopY = y;
            }
        }
    }
    const int hdrCapSpan = (leftBotY >= leftTopY) ? (leftBotY - leftTopY + 1) : 0;
    CHECK(hdrCapSpan == 10);                         // 13 pt Bold caps == 10 px (matches numbers)
    CHECK(maxG6Main == 63u);                         // "FILTER" emphasized first at 100% white
    CHECK(maxG6Suffix >= 24u && maxG6Suffix <= 36u); // Trailing "OSC 1" dimmed (~46% silver)
    CHECK(leftTopY == 9 && (rightTopY == 9 || rightTopY == 10));

    // Verify EVERY active HudMode renders top-right header feedback (x = 170..230), EXCEPT
    // GLOBAL CONFIG list (which intentionally keeps its top-right corner clean without 1/9):
    {
        ruido::ScopeHudRenderer hdrRend;
        ruido::EngineControlState hdrCtrl = ruido::EngineControlState::makeDefault();
        ruido::EngineTelemetry hdrTel{};
        const ruido::LfoSignalArray zeroLfoHdr{};
        std::array<uint16_t, 240u * 24u> hdrStrip{};
        for (uint8_t m = 1u; m < static_cast<uint8_t>(ruido::HudMode::Count); ++m) {
            const auto mode = static_cast<ruido::HudMode>(m);
            ruido::HudState hs{};
            hs.mode = mode;
            hs.opacity = 1.0f;
            hdrRend.reset();
            hdrRend.prepareFrame(0.016f, hdrCtrl, hs, hdrTel);
            hdrRend.renderStrip(0u, 24u, hdrStrip.data());
            uint16_t maxRightG6 = 0u;
            for (int y = 7; y <= 19; ++y) {
                for (int x = 170; x <= 230; ++x) {
                    const uint16_t g6 =
                        (hdrStrip[static_cast<size_t>(y) * 240u + static_cast<size_t>(x)] >> 5u) &
                        0x3Fu;
                    if (g6 > maxRightG6) {
                        maxRightG6 = g6;
                    }
                }
            }
            if (mode == ruido::HudMode::GlobalConfig) {
                CHECK(maxRightG6 == 0u);
            } else {
                CHECK(maxRightG6 >= 24u);
            }
        }
        // Verify FILTER OSC 1..4 always shows 1/4..4/4 step badge (never hijacked by MUTED/AUDIO
        // OFF):
        hdrCtrl.global.masterRun = true;
        for (uint8_t fv = 0u; fv < 4u; ++fv) {
            ruido::HudState fhs{};
            fhs.mode = ruido::HudMode::VoiceFilter;
            fhs.fxVoiceFocus = fv;
            fhs.opacity = 1.0f;
            ruido::PreparedHudHeader ph{};
            ruido::prepareHudHeader(ph, hdrCtrl, fhs, zeroLfoHdr, 0x0Fu, 0.0f, 0.0f);
            char expBadge[8]{};
            std::snprintf(expBadge, sizeof(expBadge), "%u / 4", static_cast<unsigned>(fv + 1u));
            CHECK(std::strcmp(ph.rightText, expBadge) == 0 && ph.isStepBadgeText);
        }
        {
            ruido::EngineControlState mutedCtrl = hdrCtrl;
            mutedCtrl.voices[1].muted = true;
            ruido::HudState fhs{};
            fhs.mode = ruido::HudMode::VoiceFilter;
            fhs.fxVoiceFocus = 1u;
            fhs.opacity = 1.0f;
            ruido::PreparedHudHeader phMuted{};
            ruido::prepareHudHeader(phMuted, mutedCtrl, fhs, zeroLfoHdr, 0x0Fu, 0.0f, 0.0f);
            CHECK(std::strcmp(phMuted.rightText, "2 / 4") == 0 && phMuted.isStepBadgeText);
            mutedCtrl.global.masterRun = false;
            ruido::PreparedHudHeader phOff{};
            ruido::prepareHudHeader(phOff, mutedCtrl, fhs, zeroLfoHdr, 0x0Fu, 0.0f, 0.0f);
            CHECK(std::strcmp(phOff.rightText, "2 / 4") == 0 && phOff.isStepBadgeText);
        }
    }

    // 10. Verify uncompressed CRT deflection: hot resonant MS-20 peaks cross y=0 and y=239 cleanly
    //     without piling up a clamped horizontal rail inside the bezel (y=4 or y=235)
    ruido::DroneEngine hotEngine;
    ruido::ScopeHudRenderer hotRenderer;
    hotEngine.init(ruido::kBaseSampleRate);
    ruido::EngineControlState hotState = ruido::EngineControlState::makeDefault();
    hotState.global.masterRun = true;
    hotState.global.masterTrim = 1.15f;
    for (size_t v = 0u; v < ruido::kNumOscillators; ++v) {
        hotState.voices[v].amplitude = 1.0f;
        hotState.voices[v].muted = (v != 0u);
        hotState.voices[v].lpCutoffHz = 220.0f;
        hotState.voices[v].lpResonance = 0.88f;
    }
    hotEngine.controlBus().publish(hotState);
    hotEngine.snapParametersToLatest();
    for (int f = 0; f < 10; ++f) {
        for (int b = 0; b < 14; ++b) {
            hotEngine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
            hotRenderer.ingestScopeRing(hotEngine.scopeBuffer());
        }
        hotRenderer.prepareFrame(0.016f, hotState, pureScopeHud, hotEngine.telemetry());
    }
    hotRenderer.renderFullScreenStrips(img16.data());
    size_t topEdgeLit = 0u;
    size_t botEdgeLit = 0u;
    for (size_t x = 0u; x < 190u; ++x) { // Exclude idle top-right stereo meter at x >= 200
        if (((img16[0u * 240u + x] >> 5u) & 0x3Fu) >= 12u) {
            ++topEdgeLit;
        }
        if (((img16[239u * 240u + x] >> 5u) & 0x3Fu) >= 12u) {
            ++botEdgeLit;
        }
    }
    CHECK(topEdgeLit > 0u);
    CHECK(botEdgeLit > 0u);
}

void testPerVoiceLfoPageAndHudGraph() {
    std::printf("[Test 7] Per-Voice LFO Page, SELECT Voice Focus, Beads & Strip Equivalence...\n");
    ruido::DroneEngine engine;
    ruido::RuidoController ctrl;
    ruido::ScopeHudRenderer renderer;

    engine.init(ruido::kBaseSampleRate);
    ctrl.attachControlBus(&engine.controlBus());
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    engine.snapParametersToLatest();
    engine.snapParametersToLatest();

    // 1. Open LFO Page via ButtonId::Lfo: latched indefinitely, LED 100%, KNOB1-4 = Lfo bank
    ctrl.onButtonEvent(ruido::ButtonId::Lfo, true);
    ctrl.onButtonEvent(ruido::ButtonId::Lfo, false);
    CHECK(ctrl.hud().lfoPageOpen);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceLfo);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::Lfo);
    CHECK(ctrl.hud().lfoVoiceFocus == 0u);

    for (int i = 0; i < 40; ++i) {
        ctrl.tick(0.250f, engine.telemetry()); // 10.0 s elapsed -> stays latched at 1.0f!
    }
    CHECK(near(ctrl.hud().opacity, 1.0f));
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Lfo)], 1.0f));

    // 2. SELECT encoder steps across all 8 Dual-LFO slots:
    //    LFO A OSC 1(0) · LFO B OSC 1(1) .. LFO A OSC 4(6) · LFO B OSC 4(7), clamped with 0 windup!
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 4); // -> 1 (LFO B OSC 1)
    CHECK(ctrl.hud().lfoVoiceFocus == 1u);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceLfo);
    // Verify LFO B reaches exclusive A RATE (8) & A DEPTH (9) targets while LFO A clamps at Pan (7)
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 40);
    CHECK(ctrl.state().voices[0].lfoBTarget == ruido::LfoTarget::LfoADepth);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, -4);
    CHECK(ctrl.state().voices[0].lfoBTarget == ruido::LfoTarget::LfoARate);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, -24); // Back to LpCutoff (2)
    CHECK(ctrl.state().voices[0].lfoBTarget == ruido::LfoTarget::LpCutoff);

    ctrl.onEncoderDelta(ruido::EncoderId::Select, 24); // -> 7 (LFO B OSC 4)
    CHECK(ctrl.hud().lfoVoiceFocus == 7u);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceLfo);

    // Wind +200 extra CW ticks at LFO B OSC 4 rail -> stays at 7, -4 CCW detent steps to 6
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 200);
    CHECK(ctrl.hud().lfoVoiceFocus == 7u);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, -4);
    CHECK(ctrl.hud().lfoVoiceFocus == 6u);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceLfo);

    // Wind -200 CCW ticks past LFO A OSC 1 -> clamps at 0, +8 CW steps to 2 (LFO A OSC 2)
    ctrl.onEncoderDelta(ruido::EncoderId::Select, -200);
    CHECK(ctrl.hud().lfoVoiceFocus == 0u);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1,
                        40); // LFO A clamps at Pan (7), never A RATE/DEPTH!
    CHECK(ctrl.state().voices[0].lfoTarget == ruido::LfoTarget::Pan);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, -20); // Back to LpCutoff (2)
    CHECK(ctrl.state().voices[0].lfoTarget == ruido::LfoTarget::LpCutoff);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 8);
    CHECK(ctrl.hud().lfoVoiceFocus == 2u); // LFO A OSC 2

    // 3. Per-slot editing on LFO A OSC 2 (KNOB 1-4 = TARGET | SHAPE | RATE | DEPTH) leaves OSC
    // 1/3/4 and LFO B OSC 2 untouched; Keybed GLO -> GLOBAL LFO scales only active LFOs when any >
    // 0%, and wakes LFO A (OSC 1..4) when all 8 LFOs are at 0%!
    const float v0ADepthBefore = ctrl.state().voices[0].lfoDepth;
    const float v2ADepthBefore = ctrl.state().voices[2].lfoDepth;
    const float v1BDepthBefore = ctrl.state().voices[1].lfoBDepth;
    const float v1ARateBefore = ctrl.state().voices[1].lfoRateHz;
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 16);  // +4 steps from LpCutoff(2) -> Amplitude(6)
    ctrl.onEncoderDelta(ruido::EncoderId::Knob2, 60);  // SHAPE
    ctrl.onEncoderDelta(ruido::EncoderId::Knob3, 40);  // RATE
    ctrl.onEncoderDelta(ruido::EncoderId::Knob4, 100); // DEPTH
    CHECK(ctrl.state().voices[1].lfoTarget == ruido::LfoTarget::Amplitude);
    CHECK(ctrl.state().voices[1].lfoShape > 0.40f);
    CHECK(ctrl.state().voices[1].lfoRateHz > v1ARateBefore * 1.5f);
    CHECK(ctrl.state().voices[1].lfoDepth > 0.55f);
    CHECK(near(ctrl.state().voices[1].lfoBDepth, v1BDepthBefore));
    CHECK(ctrl.state().voices[0].lfoTarget == ruido::LfoTarget::LpCutoff);
    CHECK(near(ctrl.state().voices[0].lfoDepth, v0ADepthBefore));
    CHECK(near(ctrl.state().voices[2].lfoDepth, v2ADepthBefore));

    // Also set OSC 2B to LfoARate at faster speed to verify smart GLOBAL LFO scaling + A:B lock!
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 4); // -> 3 (OSC 2B)
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 40); // Top rail LfoADepth(9)
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, -4); // -> LfoARate(8)
    ctrl.onEncoderDelta(ruido::EncoderId::Knob3, 80); // Faster rate on 2B
    ctrl.onEncoderDelta(ruido::EncoderId::Knob4, 60); // Active depth on 2B

    // 3b. Every LFO slot (A1..A4, B1..B4) hits exact integer Hz (e.g. 1.000 Hz, 2.000 Hz)
    //     regardless of arbitrary initial preset rate, and steps reversibly across boundaries!
    {
        ruido::RuidoController rateCtrl;
        rateCtrl.onButtonEvent(ruido::ButtonId::Lfo, true);
        rateCtrl.onButtonEvent(ruido::ButtonId::Lfo, false);
        for (uint8_t slot = 0u; slot < 8u; ++slot) {
            if (slot > 0u) {
                rateCtrl.onEncoderDelta(ruido::EncoderId::Select, 4);
            }
            const size_t v = ruido::lfoFocusVoice(slot);
            const size_t s = ruido::lfoFocusSub(slot);
            float cur = ruido::lfoSlotRateHz(rateCtrl.state().voices[v], s);
            bool hitOneHz = false;
            const int32_t dir = (cur < 1.0f) ? 4 : -4;
            for (int step = 0; step < 30; ++step) {
                rateCtrl.onEncoderDelta(ruido::EncoderId::Knob3, dir);
                cur = ruido::lfoSlotRateHz(rateCtrl.state().voices[v], s);
                if (near(cur, 1.0f, 1.0e-5f)) {
                    hitOneHz = true;
                    break;
                }
            }
            CHECK(hitOneHz);
            // Step from exact 1.0 Hz up to exact 2.0 Hz (10 detents of 0.1 Hz), then across
            // boundary 2.0 -> 2.2 -> 2.0 -> 1.9 -> 2.0 reversibly
            rateCtrl.onEncoderDelta(ruido::EncoderId::Knob3, 40);
            CHECK(near(ruido::lfoSlotRateHz(rateCtrl.state().voices[v], s), 2.0f, 1.0e-5f));
            rateCtrl.onEncoderDelta(ruido::EncoderId::Knob3, 4);
            CHECK(near(ruido::lfoSlotRateHz(rateCtrl.state().voices[v], s), 2.2f, 1.0e-5f));
            rateCtrl.onEncoderDelta(ruido::EncoderId::Knob3, -4);
            CHECK(near(ruido::lfoSlotRateHz(rateCtrl.state().voices[v], s), 2.0f, 1.0e-5f));
            rateCtrl.onEncoderDelta(ruido::EncoderId::Knob3, -4);
            CHECK(near(ruido::lfoSlotRateHz(rateCtrl.state().voices[v], s), 1.9f, 1.0e-5f));
            rateCtrl.onEncoderDelta(ruido::EncoderId::Knob3, 4);
            CHECK(near(ruido::lfoSlotRateHz(rateCtrl.state().voices[v], s), 2.0f, 1.0e-5f));
        }
    }

    // 4. Momentary Keybed punch-in overrides LFO Page temporarily and returns cleanly on release!
    ctrl.onEncoderDelta(ruido::EncoderId::Select, -32); // Focus OSC 1A (0)
    ctrl.onEncoderDelta(ruido::EncoderId::Knob4, 150);  // Active depth on OSC 1A for telemetry test
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceLfo);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op4, true);
    CHECK(ctrl.hud().mode == ruido::HudMode::KeyboardPlay);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op4, false);
    CHECK(ctrl.hud().lfoPageOpen);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceLfo);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::Lfo);
    CHECK(near(ctrl.hud().opacity, 1.0f));

    // 5. Render LFO Page via 16-row, 8-row, and 24-row strips: verify 100% bit-identical monochrome
    //    and verify live Optical Phase Bead moves across x = 10..230 as lfoPhase advances!
    std::array<float, ruido::kBlockFrames> outL{};
    std::array<float, ruido::kBlockFrames> outR{};
    for (int f = 0; f < 10; ++f) {
        for (int b = 0; b < 8; ++b) {
            engine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
            renderer.ingestScopeRing(engine.scopeBuffer());
        }
        ctrl.tick(0.032f, engine.telemetry());
        renderer.prepareFrame(0.032f, ctrl.state(), ctrl.hud(), engine.telemetry());
    }

    static std::array<uint16_t, 240u * 240u> lfo16{};
    static std::array<uint16_t, 240u * 240u> lfo8{};
    static std::array<uint16_t, 240u * 240u> lfo24{};
    renderer.renderFullScreenStrips(lfo16.data());
    for (uint16_t y = 0u; y < 240u; y = static_cast<uint16_t>(y + 8u)) {
        renderer.renderStrip(y, 8u, lfo8.data() + static_cast<size_t>(y) * 240u);
    }
    for (uint16_t y = 0u; y < 240u; y = static_cast<uint16_t>(y + 24u)) {
        renderer.renderStrip(y, 24u, lfo24.data() + static_cast<size_t>(y) * 240u);
    }

    bool stripIdentical = true;
    bool monoGray = true;
    for (size_t i = 0u; i < lfo16.size(); ++i) {
        const uint16_t px = lfo16[i];
        if (px != lfo8[i] || px != lfo24[i]) {
            stripIdentical = false;
        }
        const uint16_t r5 = (px >> 11u) & 0x1Fu;
        const uint16_t g6 = (px >> 5u) & 0x3Fu;
        const uint16_t b5 = px & 0x1Fu;
        if (r5 != b5 || g6 != ((r5 << 1u) | (r5 >> 4u))) {
            monoGray = false;
        }
    }
    CHECK(stripIdentical);
    CHECK(monoGray);

    // Use a silent scope-free renderer and move lfoPhase[0] from 0.15 (left) to 0.80 (right)
    // to verify full-screen LFO geometry (x = 0..239, y = 26..188) and radiant Phase Beacon!
    ruido::ScopeHudRenderer beadRenderer;
    ruido::EngineControlState beadCtrl = ctrl.state();
    beadCtrl.global.masterRun = true;
    beadCtrl.global.masterTrim = 0.0f;
    beadCtrl.voices[0].lfoDepth = 1.0f;
    beadCtrl.voices[0].lfoShape = 0.0f;  // Full-amplitude Sine spanning upper & lower viewport
    beadCtrl.voices[0].lfoBDepth = 0.0f; // Isolate solo LFO A1 before companion sibling test below
    ruido::EngineTelemetry customTel{};
    customTel.lfoPhase[0].store(0.15f, std::memory_order_relaxed);
    customTel.lfoOutput[0].store(0.8f, std::memory_order_relaxed);
    for (int f = 0; f < 10; ++f) {
        beadRenderer.prepareFrame(0.050f, beadCtrl, ctrl.hud(), customTel);
    }
    beadRenderer.renderFullScreenStrips(lfo16.data());

    customTel.lfoPhase[0].store(0.80f, std::memory_order_relaxed);
    beadRenderer.prepareFrame(0.016f, beadCtrl, ctrl.hud(), customTel);
    beadRenderer.renderFullScreenStrips(lfo8.data());

    // Verify LFO wave spans upper viewport (y = 32..80), lower viewport (y = 135..182),
    // and both left/right screen edges (x = 0..3 and x = 236..239)
    size_t upperHalfLit = 0u;
    size_t lowerHalfLit = 0u;
    size_t leftEdgeLit = 0u;
    size_t rightEdgeLit = 0u;
    for (size_t y = 30u; y <= 184u; ++y) {
        for (size_t x = 0u; x < 240u; ++x) {
            const uint16_t g6 = (lfo16[y * 240u + x] >> 5u) & 0x3Fu;
            if (g6 >= 12u) {
                if (y <= 80u) {
                    ++upperHalfLit;
                }
                if (y >= 135u) {
                    ++lowerHalfLit;
                }
                if (x <= 3u) {
                    ++leftEdgeLit;
                }
                if (x >= 236u) {
                    ++rightEdgeLit;
                }
            }
        }
    }
    CHECK(upperHalfLit > 150u);
    CHECK(lowerHalfLit > 150u);
    CHECK(leftEdgeLit > 4u);
    CHECK(rightEdgeLit > 4u);

    double leftBeadDiff = 0.0;
    double rightBeadDiff = 0.0;
    uint16_t leftBeadMaxG6 = 0u;
    uint16_t rightBeadMaxG6 = 0u;
    for (size_t y = 24u; y <= 190u; ++y) {
        for (size_t x = 24u; x <= 48u; ++x) {
            const uint16_t g6A = (lfo16[y * 240u + x] >> 5u) & 0x3Fu;
            const uint16_t g6B = (lfo8[y * 240u + x] >> 5u) & 0x3Fu;
            if (g6A > leftBeadMaxG6) {
                leftBeadMaxG6 = g6A;
            }
            leftBeadDiff +=
                static_cast<double>(static_cast<int>(g6A) - static_cast<int>(g6B)) * 4.0;
        }
        for (size_t x = 180u; x <= 204u; ++x) {
            const uint16_t g6A = (lfo16[y * 240u + x] >> 5u) & 0x3Fu;
            const uint16_t g6B = (lfo8[y * 240u + x] >> 5u) & 0x3Fu;
            if (g6B > rightBeadMaxG6) {
                rightBeadMaxG6 = g6B;
            }
            rightBeadDiff +=
                static_cast<double>(static_cast<int>(g6B) - static_cast<int>(g6A)) * 4.0;
        }
    }
    CHECK(leftBeadMaxG6 == 63u); // Crisp #FFFFFF pure-white pinpoint core
    CHECK(rightBeadMaxG6 == 63u);
    CHECK(leftBeadDiff > 250.0 && leftBeadDiff < 2600.0); // Compact, non-bloated optical halo
    CHECK(rightBeadDiff > 250.0 && rightBeadDiff < 2600.0);

    // Verify shaded LFO interior (around positive Sine crest x = 60..63 in lfo16, y = 40..96)
    // decays smoothly with zero decorative inner contour lines!
    bool monotonicShade = true;
    bool firstTile = true;
    uint32_t prevTileSum = 0u;
    for (size_t ty = 40u; ty <= 96u; ty += 4u) {
        uint32_t tileSum = 0u;
        for (size_t dy = 0u; dy < 4u; ++dy) {
            for (size_t x = 60u; x < 64u; ++x) {
                tileSum += (lfo16[(ty + dy) * 240u + x] >> 5u) & 0x3Fu;
            }
        }
        if (!firstTile && tileSum > prevTileSum + 2u) {
            monotonicShade = false;
        }
        prevTileSum = tileSum;
        firstTile = false;
    }
    CHECK(monotonicShade);

    // Verify companion sibling trace renders dimmed behind focused LFO A OSC 1 when LFO B > 0,
    // and verify header renders "LFO A OSC 1" / "LFO B OSC 1" / "LFO A OSC 2" cleanly!
    {
        ruido::EngineControlState sibCtrl = beadCtrl;
        sibCtrl.voices[0].lfoBDepth = 0.85f;
        sibCtrl.voices[0].lfoBShape = 0.75f; // Square sibling trace (differs from LFO A Sine!)
        customTel.lfoPhase[4].store(0.62f, std::memory_order_relaxed);
        for (int f = 0; f < 8; ++f) {
            beadRenderer.prepareFrame(0.050f, sibCtrl, ctrl.hud(), customTel);
        }
        beadRenderer.renderFullScreenStrips(lfo24.data());
        size_t companionDiffPixels = 0u;
        for (size_t y = 32u; y <= 182u; ++y) {
            for (size_t x = 0u; x < 240u; ++x) {
                if (lfo24[y * 240u + x] != lfo8[y * 240u + x]) {
                    ++companionDiffPixels;
                }
            }
        }
        CHECK(companionDiffPixels > 120u);

        // Compare top header (y = 6..20) across LFO A1 OSC 1 (slot 0), LFO B1 OSC 1 (slot 1),
        // and LFO A2 OSC 2 (slot 2), ensuring both "LFO A1..B4" and dimmed "OSC 1..4" render:
        ruido::HudState hudA1 = ctrl.hud();
        hudA1.lfoVoiceFocus = 0u;
        ruido::HudState hudB1 = ctrl.hud();
        hudB1.lfoVoiceFocus = 1u;
        ruido::HudState hudA2 = ctrl.hud();
        hudA2.lfoVoiceFocus = 2u;

        std::array<uint16_t, 240u * 24u> stripA1{};
        std::array<uint16_t, 240u * 24u> stripB1{};
        std::array<uint16_t, 240u * 24u> stripA2{};
        beadRenderer.prepareFrame(0.016f, sibCtrl, hudA1, customTel);
        beadRenderer.renderStrip(0u, 24u, stripA1.data());
        beadRenderer.prepareFrame(0.016f, sibCtrl, hudB1, customTel);
        beadRenderer.renderStrip(0u, 24u, stripB1.data());
        beadRenderer.prepareFrame(0.016f, sibCtrl, hudA2, customTel);
        beadRenderer.renderStrip(0u, 24u, stripA2.data());

        bool lfoPrefixMatches = true;
        size_t lfoABMainDiff = 0u;
        size_t osc12DigitDiff = 0u;
        size_t oscSuffixLit = 0u;
        size_t osc12SuffixDiff = 0u;
        size_t stepBadgeDiff = 0u;
        for (size_t y = 6u; y <= 20u; ++y) {
            for (size_t x = 10u; x <= 35u; ++x) {
                const size_t idx = y * 240u + x;
                if (stripA1[idx] != stripA2[idx] || stripA1[idx] != stripB1[idx]) {
                    lfoPrefixMatches = false;
                }
            }
            for (size_t x = 36u; x <= 48u; ++x) {
                if (stripA1[y * 240u + x] != stripB1[y * 240u + x]) {
                    ++lfoABMainDiff;
                }
            }
            for (size_t x = 46u; x <= 66u; ++x) {
                if (stripA1[y * 240u + x] != stripA2[y * 240u + x]) {
                    ++osc12DigitDiff;
                }
            }
            for (size_t x = 68u; x <= 118u; ++x) {
                if (stripA1[y * 240u + x] != 0u) {
                    ++oscSuffixLit;
                }
                if (stripA1[y * 240u + x] != stripA2[y * 240u + x]) {
                    ++osc12SuffixDiff;
                }
            }
            for (size_t x = 190u; x <= 230u; ++x) {
                if (stripA1[y * 240u + x] != stripB1[y * 240u + x]) {
                    ++stepBadgeDiff;
                }
            }
        }
        CHECK(lfoPrefixMatches);
        CHECK(lfoABMainDiff > 8u);
        CHECK(osc12DigitDiff > 8u);
        CHECK(oscSuffixLit > 20u);
        CHECK(osc12SuffixDiff > 8u);
        CHECK(stepBadgeDiff > 8u);
    }

    // 6. Close LFO Page via HOME: active LFOs keep running and LFO LED pulses live!
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    CHECK(!ctrl.hud().lfoPageOpen);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::Frequency);

    for (size_t li = 0u; li < ruido::kNumVoiceLfos; ++li) {
        customTel.lfoOutput[li].store(-1.0f, std::memory_order_relaxed);
    }
    ctrl.tick(0.016f, customTel);
    const float ledTrough = ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Lfo)];

    customTel.lfoOutput[0].store(1.0f, std::memory_order_relaxed);
    ctrl.tick(0.016f, customTel);
    const float ledCrest = ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Lfo)];

    CHECK(ledTrough >= 0.15f && ledTrough < 0.25f);
    CHECK(ledCrest > 0.34f && ledCrest <= 0.375f);
    CHECK(ledCrest > ledTrough + 0.12f);
}

void testBootIntroCrtSequence() {
    std::printf("[Test 8] Cold-Boot CRT RUIDO Intro Sequence, Scanlines & Fast-Dismiss...\n");
    static ruido::ScopeHudRenderer renderer{};
    ruido::EngineControlState ctrl = ruido::EngineControlState::makeDefault();
    ctrl.global.masterRun = false; // Silent flatline after intro so background check is isolated
    ruido::HudState hud{};
    ruido::EngineTelemetry tel{};
    static std::array<uint16_t, ruido::kDisplayWidth * ruido::kDisplayHeight> frame{};

    renderer.reset();
    CHECK(!renderer.isBootIntroActive());

    // 1. Arm cold-boot intro -> Phase 1 Beam Strike (~40 ms)
    renderer.armBootIntro();
    CHECK(renderer.isBootIntroActive());
    renderer.prepareFrame(0.040f, ctrl, hud, tel);
    renderer.renderFullScreenStrips(frame.data());

    bool neutralAll = true;
    uint32_t outerLit = 0u;
    for (size_t y = 0u; y < ruido::kDisplayHeight; ++y) {
        for (size_t x = 0u; x < ruido::kDisplayWidth; ++x) {
            const uint16_t px = frame[y * ruido::kDisplayWidth + x];
            const uint16_t r5 = (px >> 11u) & 0x1Fu;
            const uint16_t b5 = px & 0x1Fu;
            if (r5 != b5) {
                neutralAll = false;
            }
            if ((y < 64u || y >= 176u) && px != 0x0000u) {
                ++outerLit;
            }
        }
    }
    CHECK(neutralAll);
    CHECK(outerLit == 0u); // Pure #000000 background outside CRT beam
    const uint16_t beamCenterR5 = (frame[120u * 240u + 120u] >> 11u) & 0x1Fu;
    CHECK(beamCenterR5 >= 28u);

    // 2. Advance into settled RUIDO Hold (~690 ms): verify 1.00x wordmark, O counter hole,
    //    scanlineDepth = 0.0 (continuous vertical phosphor), and tight phosphor halo!
    for (int i = 0; i < 13; ++i) {
        renderer.prepareFrame(0.050f, ctrl, hud, tel);
    }
    CHECK(renderer.isBootIntroActive());
    renderer.renderFullScreenStrips(frame.data());

    uint32_t evenSum = 0u;
    uint32_t oddSum = 0u;
    for (size_t y = 94u; y < 144u; ++y) {
        for (size_t x = 0u; x < ruido::kDisplayWidth; ++x) {
            const uint16_t px = frame[y * 240u + x];
            if (((px >> 11u) & 0x1Fu) != (px & 0x1Fu)) {
                neutralAll = false;
            }
            const uint32_t r5 = (px >> 11u) & 0x1Fu;
            if ((y & 1u) == 0u) {
                evenSum += r5;
            } else {
                oddSum += r5;
            }
        }
    }
    CHECK(neutralAll);
    CHECK(evenSum > 1000u && oddSum > 1000u);

    // 'I' vertical stem around x=114, y=120 vs 'O' outer ring x=207, inner counter hole x=190
    const uint16_t stemI = (frame[120u * 240u + 114u] >> 11u) & 0x1Fu;
    const uint16_t ringO = (frame[120u * 240u + 207u] >> 11u) & 0x1Fu;
    const uint16_t holeO = (frame[120u * 240u + 190u] >> 11u) & 0x1Fu;
    CHECK(stemI == 25u); // Settled coreLum=205 -> exact 5-bit CRT level 25!
    CHECK(ringO == 25u);
    CHECK(holeO < ringO - 6u);

    // Bottom-right firmware version badge (`vX.Y.Z beta`) rendered during settled hold while
    // bottom-left remains pure black:
    uint32_t botRightVerLit = 0u;
    uint32_t botLeftDarkCheck = 0u;
    for (size_t y = 216u; y < 232u; ++y) {
        for (size_t x = 172u; x < 232u; ++x) {
            if (frame[y * 240u + x] != 0x0000u) {
                ++botRightVerLit;
            }
        }
        for (size_t x = 0u; x < 160u; ++x) {
            if (frame[y * 240u + x] != 0x0000u) {
                ++botLeftDarkCheck;
            }
        }
    }
    CHECK(botRightVerLit >= 50u);
    CHECK(botLeftDarkCheck == 0u);

    // 3. Advance through +1.00 s extended hold + 180 ms collapse-y exit (2.00 s total) -> hands off
    for (int i = 0; i < 20; ++i) {
        renderer.prepareFrame(0.050f, ctrl, hud, tel);
    }
    CHECK(renderer.isBootIntroActive()); // Still active at ~1.69 s (< 1.82 s hold end)!
    for (int i = 0; i < 8; ++i) {
        renderer.prepareFrame(0.050f, ctrl, hud, tel);
    }
    CHECK(!renderer.isBootIntroActive());

    // 4. Touching any control mid-intro triggers smooth fast-collapse (not jarring cut)
    renderer.armBootIntro();
    renderer.prepareFrame(0.050f, ctrl, hud, tel);
    renderer.prepareFrame(0.050f, ctrl, hud, tel);
    renderer.notifyUserInput();
    CHECK(renderer.isBootIntroActive());
    for (int i = 0; i < 4; ++i) {
        renderer.prepareFrame(0.050f, ctrl, hud, tel);
    }
    CHECK(!renderer.isBootIntroActive());
}

void testRailCouplingHudAnalyzer() {
    std::printf(
        "[Test 8b] Rail Coupling HUD Analyzer (0%%, ~32%% Pull & ~78%% Starved Regimes)...\n");
    ruido::DroneEngine engine;
    ruido::RuidoController ctrl;
    ruido::ScopeHudRenderer renderer;

    engine.init(ruido::kBaseSampleRate);
    ctrl.attachControlBus(&engine.controlBus());
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    engine.snapParametersToLatest();
    CHECK(ctrl.hud().keyboardModel == ruido::KeyboardModel::LiveMixer);

    std::array<float, ruido::kBlockFrames> outL{};
    std::array<float, ruido::kBlockFrames> outR{};
    static std::array<uint16_t, 240u * 240u> frameZero{};
    static std::array<uint16_t, 240u * 240u> framePull{};
    static std::array<uint16_t, 240u * 240u> frameStarved{};

    const auto renderCouplingState = [&](std::array<uint16_t, 240u * 240u>& outFrame) {
        engine.snapParametersToLatest();
        for (int f = 0; f < 10; ++f) {
            for (int b = 0; b < 8; ++b) {
                engine.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
                renderer.ingestScopeRing(engine.scopeBuffer());
            }
            ctrl.tick(0.025f, engine.telemetry());
            renderer.prepareFrame(0.025f, ctrl.state(), ctrl.hud(), engine.telemetry());
        }
        renderer.renderFullScreenStrips(outFrame.data());
    };

    // 1. Turn ALGORITHM CCW in LiveMixer mode to 0% coupling baseline
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, -100);
    CHECK(ctrl.hud().mode == ruido::HudMode::RailCoupling);
    CHECK(near(ctrl.state().global.circuitCoupling, 0.0f));
    renderCouplingState(frameZero);
    CHECK(ctrl.hud().mode == ruido::HudMode::RailCoupling);
    CHECK(near(ctrl.hud().opacity, 1.0f));

    // 2. Turn ALGORITHM CW into the 0..45% sympathetic pull regime (~32%)
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 76);
    CHECK(ctrl.hud().mode == ruido::HudMode::RailCoupling);
    CHECK(ctrl.state().global.circuitCoupling > 0.30f &&
          ctrl.state().global.circuitCoupling < 0.45f);
    renderCouplingState(framePull);
    CHECK(ctrl.hud().mode == ruido::HudMode::RailCoupling);
    CHECK(near(ctrl.hud().opacity, 1.0f));

    // 3. Turn ALGORITHM CW into the >45% starved-rail regime (~78%)
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 110);
    CHECK(ctrl.hud().mode == ruido::HudMode::RailCoupling);
    CHECK(ctrl.state().global.circuitCoupling > 0.75f &&
          ctrl.state().global.circuitCoupling < 0.82f);
    renderCouplingState(frameStarved);
    CHECK(ctrl.hud().mode == ruido::HudMode::RailCoupling);
    CHECK(near(ctrl.hud().opacity, 1.0f));

    const auto verifyRegimeFrame = [&](const std::array<uint16_t, 240u * 240u>& img) {
        size_t upperLobeLit = 0u;
        size_t lowerLobeLit = 0u;
        size_t botCaptionLit = 0u;
        for (size_t y = 36u; y <= 108u; ++y) {
            for (size_t x = 10u; x < 230u; ++x) {
                if (((img[y * 240u + x] >> 5u) & 0x3Fu) >= 6u) {
                    ++upperLobeLit;
                }
            }
        }
        for (size_t y = 114u; y <= 185u; ++y) {
            for (size_t x = 10u; x < 230u; ++x) {
                if (((img[y * 240u + x] >> 5u) & 0x3Fu) >= 6u) {
                    ++lowerLobeLit;
                }
            }
        }
        for (size_t y = 198u; y <= 224u; ++y) {
            for (size_t x = 20u; x < 220u; ++x) {
                if (((img[y * 240u + x] >> 5u) & 0x3Fu) >= 8u) {
                    ++botCaptionLit;
                }
            }
        }
        CHECK(upperLobeLit > 600u);
        CHECK(lowerLobeLit > 600u);
        CHECK(botCaptionLit > 80u);
    };

    verifyRegimeFrame(frameZero);
    verifyRegimeFrame(framePull);
    verifyRegimeFrame(frameStarved);

    // 4. Verify live real-audio motion in BOTH Soft Pull (~24%) AND Starved Hard Sync (~80%):
    ctrl.onEncoderDelta(ruido::EncoderId::Knob2,
                        29); // Detune Osc 2 for lively multi-voice phase & sync interaction
    ctrl.onEncoderDelta(ruido::EncoderId::Knob3, 19);
    static std::array<uint16_t, 240u * 240u> frameLiveA{};
    static std::array<uint16_t, 240u * 240u> frameLiveB{};

    // First verify at ~80% Starved Hard Sync (must NEVER freeze while real oscillators slip/tear!)
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 8);
    CHECK(ctrl.hud().mode == ruido::HudMode::RailCoupling);
    CHECK(ctrl.state().global.circuitCoupling > 0.78f);
    renderCouplingState(frameLiveA);
    renderCouplingState(frameLiveB);
    size_t hardSyncMotionDiffs = 0u;
    for (size_t y = 38u; y <= 182u; ++y) {
        for (size_t x = 48u; x < 228u; ++x) {
            if (frameLiveA[y * 240u + x] != frameLiveB[y * 240u + x]) {
                ++hardSyncMotionDiffs;
            }
        }
    }
    CHECK(hardSyncMotionDiffs > 100u);

    // Next verify at ~24% Soft Pull + 3.0s toast hold:
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, -135);
    CHECK(ctrl.hud().mode == ruido::HudMode::RailCoupling);
    renderCouplingState(frameLiveA);
    renderCouplingState(frameLiveB);
    size_t osc2BeatDiffs = 0u;
    for (size_t y = 104u; y <= 125u; ++y) {
        for (size_t x = 48u; x < 228u; ++x) {
            if (frameLiveA[y * 240u + x] != frameLiveB[y * 240u + x]) {
                ++osc2BeatDiffs;
            }
        }
    }
    CHECK(osc2BeatDiffs > 60u);

    // After 0.50 s already elapsed in renderCouplingState, tick another 2.20 s (2.70 s total < 3.0
    // s):
    for (int i = 0; i < 22; ++i) {
        ctrl.tick(0.100f, engine.telemetry());
    }
    CHECK(ctrl.hud().mode == ruido::HudMode::RailCoupling);
    CHECK(near(ctrl.hud().opacity, 1.0f));
    // Tick another 0.50 s (3.20 s total > 3.0 s + 0.15 s fade) -> cleanly faded out!
    for (int i = 0; i < 5; ++i) {
        ctrl.tick(0.100f, engine.telemetry());
    }
    CHECK(near(ctrl.hud().opacity, 0.0f));

    size_t pullVsZeroGraphDiffs = 0u;
    size_t starvedVsZeroGraphDiffs = 0u;
    size_t starvedVsPullGraphDiffs = 0u;
    size_t pullVsZeroBotDiffs = 0u;
    size_t starvedVsZeroBotDiffs = 0u;
    for (size_t y = 40u; y <= 185u; ++y) {
        for (size_t x = 0u; x < 240u; ++x) {
            const size_t idx = y * 240u + x;
            if (framePull[idx] != frameZero[idx]) {
                ++pullVsZeroGraphDiffs;
            }
            if (frameStarved[idx] != frameZero[idx]) {
                ++starvedVsZeroGraphDiffs;
            }
            if (frameStarved[idx] != framePull[idx]) {
                ++starvedVsPullGraphDiffs;
            }
        }
    }
    for (size_t y = 190u; y <= 230u; ++y) {
        for (size_t x = 0u; x < 240u; ++x) {
            const size_t idx = y * 240u + x;
            if (framePull[idx] != frameZero[idx]) {
                ++pullVsZeroBotDiffs;
            }
            if (frameStarved[idx] != frameZero[idx]) {
                ++starvedVsZeroBotDiffs;
            }
        }
    }
    CHECK(pullVsZeroGraphDiffs > 40u);
    CHECK(starvedVsZeroGraphDiffs > 80u);
    CHECK(starvedVsPullGraphDiffs > 40u);
    CHECK(pullVsZeroBotDiffs > 10u);
    CHECK(starvedVsZeroBotDiffs > 10u);
}

void testPlayStopFreezesAllVisualsAndLeds() {
    std::printf("[Test 8c] PLAY/STOP Visual & 42-LED Freeze Across All Screens...\n");
    static ruido::DroneEngine engine;
    static ruido::RuidoController ctrl;
    static ruido::ScopeHudRenderer renderer;
    static std::array<float, 128> outL{};
    static std::array<float, 128> outR{};
    static std::array<uint16_t, 240u * 240u> frameA{};
    static std::array<uint16_t, 240u * 240u> frameB{};

    engine.init(44100.0f);
    ctrl.reset();
    CHECK(!ctrl.state().global.masterRun);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    renderer.reset();

    // Switch to 3/3 RHYTHM LAB so TAP (`POLY`) beat-glow is also exercised
    ctrl.onButtonEvent(ruido::ButtonId::Sel, true);
    ctrl.onButtonEvent(ruido::ButtonId::Sel, false);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 8);
    CHECK(ctrl.hud().keyboardModel == ruido::KeyboardModel::RhythmLab);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);

    // Patch heavy live modulation across all 4 voices (Pitch, Duty, Level+Overdrive, Pan, LPF,
    // Drift, Rail Coupling, and snapshotDirty) so every screen has active motion while running.
    ruido::EngineControlState modPatch = ctrl.state();
    modPatch.global.circuitCoupling = 0.65f;
    modPatch.voices[0].amplitude = 1.00f;
    modPatch.voices[0].drift = 0.85f;
    modPatch.voices[0].lpCutoffHz = 1400.0f;
    modPatch.voices[0].lpResonance = 0.55f;
    modPatch.voices[0].lfoTarget = ruido::LfoTarget::Pan;
    modPatch.voices[0].lfoRateHz = 3.2f;
    modPatch.voices[0].lfoDepth = 0.85f;
    modPatch.voices[0].lfoBTarget = ruido::LfoTarget::Amplitude;
    modPatch.voices[0].lfoBRateHz = 2.4f;
    modPatch.voices[0].lfoBDepth = 0.75f;

    modPatch.voices[1].drift = 0.75f;
    modPatch.voices[1].lfoTarget = ruido::LfoTarget::Pitch;
    modPatch.voices[1].lfoRateHz = 4.1f;
    modPatch.voices[1].lfoDepth = 0.80f;
    modPatch.voices[1].lfoBTarget = ruido::LfoTarget::PulseWidth;
    modPatch.voices[1].lfoBRateHz = 2.9f;
    modPatch.voices[1].lfoBDepth = 0.70f;

    modPatch.voices[2].lfoTarget = ruido::LfoTarget::LpCutoff;
    modPatch.voices[2].lfoRateHz = 3.7f;
    modPatch.voices[2].lfoDepth = 0.85f;
    modPatch.voices[2].lfoShape = 0.95f; // S&H / Drift knots

    CHECK(ctrl.loadLivePatch(ruido::encodePatchSnapshot(modPatch)));
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 4); // Mark snapshotDirty = true

    const auto stepLive = [&](int frames60Hz) {
        for (int f = 0; f < frames60Hz; ++f) {
            engine.controlBus().publish(ctrl.state());
            for (int b = 0; b < 6; ++b) {
                engine.processBlock(outL.data(), outR.data(), outL.size());
                renderer.ingestScopeRing(engine.scopeBuffer());
            }
            ctrl.tick(0.016f, engine.telemetry());
            renderer.prepareFrame(0.016f, ctrl.state(), ctrl.hud(), engine.telemetry());
        }
    };

    stepLive(18);
    CHECK(ctrl.state().global.masterRun);

    // Stop sound via PLAY/STOP button!
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    CHECK(!ctrl.state().global.masterRun);

    // Let 8 ms audio ramp + scope phosphor decay + LED smoothers settle completely (~900 ms)
    stepLive(60);

    const float frozenLfoPhase0 = engine.telemetry().lfoPhase[0].load(std::memory_order_relaxed);
    const float frozenRhythmPhase = engine.telemetry().rhythmPhase.load(std::memory_order_relaxed);
    stepLive(12);
    CHECK(near(engine.telemetry().lfoPhase[0].load(std::memory_order_relaxed), frozenLfoPhase0));
    CHECK(near(engine.telemetry().rhythmPhase.load(std::memory_order_relaxed), frozenRhythmPhase));
    CHECK(near(engine.telemetry().lfoOutput[0].load(std::memory_order_relaxed), 0.0f));
    CHECK(near(engine.telemetry().voicePeak[0].load(std::memory_order_relaxed), 0.0f));
    CHECK(engine.telemetry().stutterGateMask.load(std::memory_order_relaxed) == 0x0Fu);

    const auto assertScreenAndLedsMotionless = [&](const char* label) {
        (void)label;
        stepLive(24);
        renderer.renderFullScreenStrips(frameA.data());
        const ruido::LedState ledsA = ctrl.leds();

        stepLive(10);
        renderer.renderFullScreenStrips(frameB.data());
        const ruido::LedState ledsB = ctrl.leds();

        bool pixelsIdentical = true;
        for (size_t i = 0u; i < frameA.size(); ++i) {
            if (frameA[i] != frameB[i]) {
                pixelsIdentical = false;
                break;
            }
        }
        bool ledsIdentical = near(ledsA.stopLed, ledsB.stopLed);
        for (size_t i = 0u; i < ledsA.buttonLeds.size(); ++i) {
            if (!near(ledsA.buttonLeds[i], ledsB.buttonLeds[i])) {
                ledsIdentical = false;
            }
        }
        for (size_t i = 0u; i < ledsA.blackKeyLeds.size(); ++i) {
            if (!near(ledsA.blackKeyLeds[i], ledsB.blackKeyLeds[i])) {
                ledsIdentical = false;
            }
        }
        for (size_t i = 0u; i < ledsA.whiteKeyLeds.size(); ++i) {
            if (!near(ledsA.whiteKeyLeds[i], ledsB.whiteKeyLeds[i])) {
                ledsIdentical = false;
            }
        }
        CHECK(pixelsIdentical);
        CHECK(ledsIdentical);
    };

    // 1. Dismiss AUDIO OUTPUT OFF banner -> Idle Scope + Closed Panel LEDs (FX, LFO, SAVE, TAP)
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    assertScreenAndLedsMotionless("IdleScope");
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Fx)], 0.15f));
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Lfo)], 0.15f));
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Save)], 0.15f));
    CHECK(near(ctrl.leds().blackKeyLeds[ruido::kTapBlackKeyIdx], 0.15f));

    // 2. LFO Screen (header reads "1 / 8" step badge and curve has zero moving phase beacon)
    ctrl.onButtonEvent(ruido::ButtonId::Lfo, true);
    ctrl.onButtonEvent(ruido::ButtonId::Lfo, false);
    assertScreenAndLedsMotionless("LFO");
    {
        ruido::LfoSignalArray zeroLfo{};
        ruido::PreparedHudHeader hdr{};
        ruido::prepareHudHeader(hdr, ctrl.state(), ctrl.hud(), zeroLfo, 0x0Fu, 0.0f, 0.0f);
        CHECK(std::strcmp(hdr.rightText, "1 / 8") == 0);
        CHECK(hdr.isStepBadgeText);
    }

    // 3. EDIT -> LEVEL (100% overdrive stem settled & motionless) and EDIT -> PAN
    ctrl.onButtonEvent(ruido::ButtonId::Edit, true);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, false);
    assertScreenAndLedsMotionless("LEVEL");
    ctrl.onButtonEvent(ruido::ButtonId::Edit, true);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, false);
    assertScreenAndLedsMotionless("PAN");

    // 4. HOME -> FREQUENCY, DUTY, DRIFT
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false); // Dismiss PAN
    stepLive(12);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false); // 1st -> FREQUENCY
    assertScreenAndLedsMotionless("FREQUENCY");
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false); // 2nd -> DUTY
    assertScreenAndLedsMotionless("DUTY");
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false); // 3rd -> DRIFT
    assertScreenAndLedsMotionless("DRIFT");

    // 5. FX Filter Screen & RAIL COUPLING Analyzer & SEL Guidance
    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    assertScreenAndLedsMotionless("FX");

    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 4);
    assertScreenAndLedsMotionless("RAIL_COUPLING");

    ctrl.onButtonEvent(ruido::ButtonId::Sel, true);
    ctrl.onButtonEvent(ruido::ButtonId::Sel, false);
    assertScreenAndLedsMotionless("SEL");

    // 6. Resume via PLAY/STOP -> LFO phase & audio peaks immediately resume!
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    CHECK(ctrl.state().global.masterRun);
    stepLive(8);
    CHECK(!near(engine.telemetry().lfoPhase[0].load(std::memory_order_relaxed), frozenLfoPhase0));
    CHECK(engine.telemetry().peakLeft.load(std::memory_order_relaxed) > 0.05f);
}

void testMultiKnobAndMultiKeyColumnSpotlight() {
    std::printf("[Test 8d] Multi-Knob & Multi-Key Simultaneous Column Spotlighting...\n");
    ruido::RuidoController ctrl;
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    static ruido::ScopeHudRenderer renderer{};
    renderer.reset();
    const ruido::EngineTelemetry zeroTel{};
    const ruido::LfoSignalArray zeroLfos{};
    static std::array<uint16_t, ruido::kDisplayWidth * ruido::kDisplayHeight> frame{};

    // 1. Turning Knob 1 + Knob 3 within the 350 ms chord window lights BOTH Columns 1 & 3:
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 8);
    ctrl.tick(0.040f, zeroTel);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob3, 8);
    for (int f = 0; f < 10; ++f) {
        ctrl.tick(0.020f, zeroTel);
        renderer.prepareFrame(0.020f, ctrl.state(), ctrl.hud(), zeroTel);
    }
    CHECK(ctrl.hud().focusedKnob == 2u); // Latest knob for single-value Top Bar
    CHECK(ctrl.hud().focusedColumnMask == 0x05u);
    const auto tgt13 = ruido::computeHudGaugeTargets(ctrl.state(), ctrl.hud(), zeroLfos, 0x0Fu);
    CHECK(tgt13.focused[0] && !tgt13.focused[1] && tgt13.focused[2] && !tgt13.focused[3]);

    renderer.renderFullScreenStrips(frame.data());
    const auto maxColLabelR5 = [&](uint8_t colIdx) -> uint16_t {
        const int cx = ruido::hudColumnCenterX(colIdx);
        uint16_t maxR5 = 0u;
        for (int y = ruido::kHudBotLabelY; y < ruido::kHudBotLabelY + 11; ++y) {
            for (int x = cx - 18; x <= cx + 18; ++x) {
                const uint16_t r5 =
                    (frame[static_cast<size_t>(y) * 240u + static_cast<size_t>(x)] >> 11u) & 0x1Fu;
                if (r5 > maxR5) {
                    maxR5 = r5;
                }
            }
        }
        return maxR5;
    };
    CHECK(maxColLabelR5(0u) >= 29u && maxColLabelR5(2u) >= 29u);
    CHECK(maxColLabelR5(1u) <= 22u && maxColLabelR5(3u) <= 22u);

    // 2. After > 350 ms pause without turning, turning a single knob (Knob 4) focuses ONLY Col 4:
    for (int f = 0; f < 10; ++f) {
        ctrl.tick(0.045f, zeroTel);
    }
    CHECK(ctrl.hud().focusedColumnMask == 0x05u); // Both stay steady while hands lift to read!
    ctrl.onEncoderDelta(ruido::EncoderId::Knob4, 4);
    ctrl.tick(0.016f, zeroTel);
    CHECK(ctrl.hud().focusedColumnMask == 0x08u);
    CHECK(ctrl.hud().focusedKnob == 3u);

    // 3. EDIT -> PAN simultaneous Knob 1 (L100) + Knob 2 (R100): both stereo bells spotlighted!
    ctrl.onButtonEvent(ruido::ButtonId::Edit, true);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, false);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, true);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, false); // PAN page -> clears previous focus
    CHECK(ctrl.hud().focusedColumnMask == 0x00u);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, -96); // Osc 1 -> L100 (x ~ 14)
    ctrl.tick(0.020f, zeroTel);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob2, 96); // Osc 2 -> R100 (x ~ 226)
    for (int f = 0; f < 12; ++f) {
        ctrl.tick(0.020f, zeroTel);
        renderer.prepareFrame(0.020f, ctrl.state(), ctrl.hud(), zeroTel);
    }
    CHECK(ctrl.hud().focusedColumnMask == 0x03u);
    renderer.renderFullScreenStrips(frame.data());
    uint32_t panLeftBellSum = 0u;
    uint32_t panRightBellSum = 0u;
    for (size_t y = 80u; y < 175u; ++y) {
        for (size_t x = 8u; x <= 22u; ++x) {
            panLeftBellSum += (frame[y * 240u + x] >> 11u) & 0x1Fu;
        }
        for (size_t x = 218u; x <= 232u; ++x) {
            panRightBellSum += (frame[y * 240u + x] >> 11u) & 0x1Fu;
        }
    }
    CHECK(panLeftBellSum > 350u && panRightBellSum > 350u);

    // 4. Multi-finger per-voice keybed holds (OCTAVE 1 + OCTAVE 4 = White 4 & 7 on Clean Scope):
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    for (int f = 0; f < 10; ++f) {
        ctrl.tick(0.025f, zeroTel);
    }
    CHECK(ctrl.hud().focusedColumnMask == 0x00u);
    ctrl.onWhiteKeyPressure(4u, 0.80f); // OCTAVE 1
    ctrl.onWhiteKeyPressure(7u, 0.80f); // OCTAVE 4
    ctrl.tick(0.020f, zeroTel);
    CHECK(ctrl.hud().focusedColumnMask == 0x09u);
    const auto tgtKeys = ruido::computeHudGaugeTargets(ctrl.state(), ctrl.hud(), zeroLfos, 0x0Fu);
    CHECK(tgtKeys.focused[0] && !tgtKeys.focused[1] && !tgtKeys.focused[2] && tgtKeys.focused[3]);
    ctrl.onWhiteKeyGate(4u, false);
    ctrl.onWhiteKeyGate(7u, false);
    ctrl.tick(0.020f, zeroTel);
    CHECK(ctrl.hud().focusedColumnMask == 0x00u);
}

void testAutoRuidoPatchAndUndo() {
    std::printf("[Test 12] Automatic Ruido Patch (ARP) Screen & Scoped SHIFT+ARP Undo...\n");
    ruido::RuidoController ctrl;
    ruido::EngineTelemetry zeroTel{};
    static ruido::ScopeHudRenderer renderer{};
    renderer.reset();
    static std::array<uint16_t, ruido::kDisplayWidth * ruido::kDisplayHeight> frame{};

    // 1. Outside AUTO RUIDO PATCH flow: ARP rests at 15%, SHIFT dims ARP alongside other switches,
    //    and SHIFT + ARP leaves patch untouched and never exposes UNDO
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Arp)], 0.15f));
    CHECK(!ctrl.hud().arpPageOpen);
    CHECK(ctrl.hud().arpUndoCount == 0u);
    CHECK(!ctrl.snapshots().isDirty());

    const auto cleanSnap = ruido::encodePatchSnapshot(ctrl.state());
    const uint8_t seqBeforeEmpty = ctrl.hud().phantomPinSeq;
    ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), true);
    ctrl.tick(0.016f, zeroTel);
    CHECK(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Arp)] < 0.10f);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    CHECK(ctrl.hud().shiftFocus != ruido::ShiftFocus::Undo);
    CHECK(ctrl.hud().phantomPinSeq == static_cast<uint8_t>(seqBeforeEmpty + 1u));
    CHECK(ctrl.hud().arpUndoCount == 0u);
    CHECK(ruido::encodePatchSnapshot(ctrl.state()).crc32 == cleanSnap.crc32);
    renderer.prepareFrame(0.032f, ctrl.state(), ctrl.hud(), zeroTel);
    renderer.renderFullScreenStrips(frame.data());
    uint32_t sumOutside = 0u;
    for (uint16_t px : frame) {
        sumOutside += (px >> 11u) & 0x1Fu;
    }
    CHECK(sumOutside > 500u);
    ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), false);

    // 2. While audio is STOPPED (`!masterRun`), 1st ARP tap opens AUTO RUIDO PATCH (`AUDIO OFF`),
    //    and subsequent ARP taps do NOT randomize or spin the die until audio is started!
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    CHECK(ctrl.hud().arpPageOpen && ctrl.hud().mode == ruido::HudMode::AutoPatch);
    {
        const ruido::LfoSignalArray zeroLfo{};
        ruido::PreparedHudHeader hdr{};
        ruido::prepareHudHeader(hdr, ctrl.state(), ctrl.hud(), zeroLfo, 0x0Fu, 0.0f, 0.0f);
        CHECK(std::strcmp(hdr.rightText, "AUDIO OFF") == 0);
    }
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    CHECK(ctrl.hud().arpPageOpen && ctrl.hud().arpRollNum == 0u && ctrl.hud().arpUndoCount == 0u &&
          ctrl.hud().arpRollSeq == 0u);
    CHECK(!ctrl.snapshots().isDirty());
    CHECK(ruido::encodePatchSnapshot(ctrl.state()).crc32 == cleanSnap.crc32);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true); // Start audio (`masterRun = true`)
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);

    // First ARP tap with audio ON opens AUTO RUIDO PATCH at ORIGINAL without modifying sound;
    // subsequent ARP taps generate random patches (#1, #2, ...) and SHIFT+ARP rolls back to
    // ORIGINAL Scene 1
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    CHECK(ctrl.hud().arpPageOpen);
    CHECK(ctrl.hud().mode == ruido::HudMode::AutoPatch);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::None);
    CHECK(ctrl.hud().arpRollNum == 0u);
    CHECK(ctrl.hud().arpUndoCount == 0u);
    CHECK(!ctrl.snapshots().isDirty());
    CHECK(ruido::encodePatchSnapshot(ctrl.state()).crc32 == cleanSnap.crc32);
    ctrl.tick(0.250f, zeroTel);
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Arp)], 1.0f));
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Home)], 0.15f));
    ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), true);
    ctrl.tick(0.016f, zeroTel);
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Arp)], 0.22f));
    ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), false);

    // Second ARP tap generates roll #1
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    CHECK(ctrl.hud().arpPageOpen);
    CHECK(ctrl.hud().mode == ruido::HudMode::AutoPatch);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::None);
    CHECK(ctrl.hud().arpRollNum == 1u);
    CHECK(ctrl.hud().arpUndoCount == 1u);
    CHECK(ctrl.snapshots().isDirty());
    ctrl.tick(0.250f, zeroTel);
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Arp)], 1.0f));
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Home)], 0.15f));
    renderer.prepareFrame(0.032f, ctrl.state(), ctrl.hud(), zeroTel);
    renderer.renderFullScreenStrips(frame.data());
    uint32_t sumConstellation = 0u;
    for (uint16_t px : frame) {
        sumConstellation += (px >> 11u) & 0x1Fu;
    }
    CHECK(sumConstellation > 1200u);

    // Hold SHIFT while inside ARP flow -> ARP LED lights (`>= 0.65f`), SHIFT+ARP reverts to
    // ORIGINAL and immediately returns screen to AUTO RUIDO PATCH (even while SHIFT remains held)
    ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), true);
    ctrl.tick(0.016f, zeroTel);
    CHECK(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Arp)] >= 0.64f);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    CHECK(ctrl.hud().arpPageOpen);
    CHECK(ctrl.hud().shiftFocus == ruido::ShiftFocus::Undo);
    CHECK(ctrl.hud().mode == ruido::HudMode::AutoPatch);
    CHECK(ctrl.hud().arpRollNum == 0u);
    CHECK(ctrl.hud().arpUndoCount == 0u);
    CHECK(!ctrl.snapshots().isDirty());
    CHECK(ruido::encodePatchSnapshot(ctrl.state()).crc32 == cleanSnap.crc32);
    renderer.prepareFrame(0.032f, ctrl.state(), ctrl.hud(), zeroTel);
    renderer.renderFullScreenStrips(frame.data());
    // Extra SHIFT+ARP at ORIGINAL pulses phantom recoil cleanly without corrupting state
    const uint8_t seqAtOrig = ctrl.hud().phantomPinSeq;
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    CHECK(ctrl.hud().phantomPinSeq == static_cast<uint8_t>(seqAtOrig + 1u));
    ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), false);
    CHECK(ctrl.hud().mode == ruido::HudMode::AutoPatch && ctrl.hud().arpRollNum == 0u);
    // Fresh roll followed by fresh SHIFT hold opens ShiftMap with UNDO lit
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    CHECK(ctrl.hud().arpRollNum == 1u);
    renderer.prepareFrame(0.032f, ctrl.state(), ctrl.hud(), zeroTel);
    std::array<uint16_t, 240u * 240u> frameAfterRoll{};
    renderer.renderFullScreenStrips(frameAfterRoll.data());
    uint32_t headerSumAfterRoll = 0u;
    for (size_t y = 0u; y < 24u; ++y) {
        for (size_t x = 160u; x < 236u; ++x) {
            headerSumAfterRoll += (frameAfterRoll[y * 240u + x] >> 11u) & 0x1Fu;
        }
    }
    CHECK(headerSumAfterRoll > 0u);
    ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), true);
    CHECK(ctrl.hud().mode == ruido::HudMode::ShiftMap && ctrl.hud().arpUndoCount == 1u);
    ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), false);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);

    // Master pot jitter & PLAY/STOP transient toasts must keep AUTO RUIDO PATCH die visible
    ctrl.onMasterPot(0.55f);
    ctrl.tick(0.032f, zeroTel);
    CHECK(ctrl.hud().arpPageOpen && ctrl.hud().mode == ruido::HudMode::MasterLevel);
    CHECK(ruido::HudAutoPatchView::isActive(ctrl.hud()));
    renderer.prepareFrame(0.032f, ctrl.state(), ctrl.hud(), zeroTel);
    renderer.renderFullScreenStrips(frame.data());
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    ctrl.tick(0.032f, zeroTel);
    CHECK(ctrl.hud().arpPageOpen && ctrl.hud().mode == ruido::HudMode::AudioOutput);
    CHECK(ruido::HudAutoPatchView::isActive(ctrl.hud()));
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    for (int t = 0; t < 8; ++t) {
        ctrl.tick(0.250f, zeroTel);
    }
    CHECK(ctrl.hud().arpPageOpen && ctrl.hud().mode == ruido::HudMode::AutoPatch);

    // Return to clean Scene 1 via SHIFT+ARP twice (since we rolled #1 and #2)
    ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), false);
    CHECK(ctrl.hud().arpRollNum == 0u && ctrl.hud().arpUndoCount == 0u);
    // Verify renderer updates cleanly from ORIGINAL -> #1 after SHIFT+ARP undo + release + ARP
    renderer.prepareFrame(0.032f, ctrl.state(), ctrl.hud(), zeroTel);
    renderer.renderFullScreenStrips(frame.data());
    uint32_t headerSumOrig = 0u;
    for (size_t y = 0u; y < 24u; ++y) {
        for (size_t x = 160u; x < 236u; ++x) {
            headerSumOrig += (frame[y * 240u + x] >> 11u) & 0x1Fu;
        }
    }
    CHECK(headerSumOrig != headerSumAfterRoll);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    renderer.prepareFrame(0.032f, ctrl.state(), ctrl.hud(), zeroTel);
    renderer.renderFullScreenStrips(frame.data());
    uint32_t headerSumReRoll = 0u;
    for (size_t y = 0u; y < 24u; ++y) {
        for (size_t x = 160u; x < 236u; ++x) {
            headerSumReRoll += (frame[y * 240u + x] >> 11u) & 0x1Fu;
        }
    }
    CHECK(headerSumReRoll != headerSumOrig);
    ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), false);
    CHECK(ctrl.hud().arpRollNum == 0u && ctrl.hud().arpUndoCount == 0u);

    // Exiting via HOME closes ARP screen and clears undo stack (`ARP` returns to 15%)
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    ctrl.tick(0.200f, zeroTel);
    CHECK(!ctrl.hud().arpPageOpen);
    CHECK(ctrl.hud().mode == ruido::HudMode::None);
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Arp)], 0.15f));

    // 3. Multi-step undo chain inside ARP flow (3 rolls -> 3 exact restores back to clean Scene 1)
    auto patchesMatch = [](const ruido::PatchFrame& got, const ruido::PatchFrame& expected) {
        if (!near(got.circuitCoupling, expected.circuitCoupling, 1.0e-3f)) {
            return false;
        }
        auto nearRel = [](float a, float b, float relEps) {
            const float ref = std::fabs(b) > 1.0e-6f ? std::fabs(b) : 1.0f;
            return std::fabs(a - b) <= relEps * ref;
        };
        for (size_t v = 0u; v < ruido::kNumOscillators; ++v) {
            const auto& gv = got.voices[v];
            const auto& ev = expected.voices[v];
            if (!nearRel(gv.frequencyHz, ev.frequencyHz, 2.0e-3f) ||
                !nearRel(gv.hpCutoffHz, ev.hpCutoffHz, 5.0e-3f) ||
                !nearRel(gv.lpCutoffHz, ev.lpCutoffHz, 5.0e-3f) ||
                !nearRel(gv.lfoRateHz, ev.lfoRateHz, 5.0e-3f) ||
                !nearRel(gv.lfoBRateHz, ev.lfoBRateHz, 5.0e-3f) ||
                !near(gv.pulseWidth, ev.pulseWidth, 2.0e-3f) ||
                !near(gv.drift, ev.drift, 2.0e-3f) ||
                !near(gv.hpResonance, ev.hpResonance, 2.0e-3f) ||
                !near(gv.lpResonance, ev.lpResonance, 2.0e-3f) ||
                !near(gv.amplitude, ev.amplitude, 2.0e-3f) || !near(gv.pan, ev.pan, 2.0e-3f) ||
                !near(gv.lfoDepth, ev.lfoDepth, 2.0e-3f) ||
                !near(gv.lfoBDepth, ev.lfoBDepth, 2.0e-3f) || gv.lfoTarget != ev.lfoTarget ||
                gv.lfoBTarget != ev.lfoBTarget || gv.muted != ev.muted) {
                return false;
            }
        }
        return true;
    };
    std::array<ruido::PatchFrame, 4> chainFrames{};
    chainFrames[0] = ruido::extractPatchFrame(ctrl.state());
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false); // Enter AUTO RUIDO PATCH at ORIGINAL
    CHECK(ctrl.hud().arpPageOpen && ctrl.hud().arpRollNum == 0u && ctrl.hud().arpUndoCount == 0u);
    for (size_t step = 1u; step <= 3u; ++step) {
        ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
        ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
        chainFrames[step] = ruido::extractPatchFrame(ctrl.state());
        CHECK(ctrl.hud().arpRollNum == step);
        CHECK(ctrl.hud().arpUndoCount == step);
        CHECK(!patchesMatch(chainFrames[step], chainFrames[step - 1u]));
    }
    ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), true);
    for (int step = 2; step >= 0; --step) {
        ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
        ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
        CHECK(patchesMatch(ruido::extractPatchFrame(ctrl.state()),
                           chainFrames[static_cast<size_t>(step)]));
        CHECK(ctrl.hud().arpRollNum == static_cast<uint8_t>(step));
        CHECK(ctrl.hud().arpUndoCount == static_cast<uint8_t>(step));
    }
    CHECK(!ctrl.snapshots().isDirty());
    CHECK(ruido::encodePatchSnapshot(ctrl.state()).crc32 == cleanSnap.crc32);
    ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), false);

    // Turning KNOB 1-4 on ARP tweaks Osc 1-4 Frequency, closes ARP, checkpoints untouched roll,
    // and keeps SHIFT + ARP undo available from anywhere until Scene load / Save / Reset
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false); // Roll #1
    CHECK(ctrl.hud().arpPageOpen && ctrl.hud().arpRollNum == 1u && ctrl.hud().arpUndoCount == 1u);
    const auto untouchedRoll1 = ruido::extractPatchFrame(ctrl.state());
    const float freqBeforeTweak = ctrl.state().voices[0].frequencyHz;
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 8);
    CHECK(!ctrl.hud().arpPageOpen);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceFrequency);
    CHECK(ctrl.state().voices[0].frequencyHz > freqBeforeTweak);
    CHECK(ctrl.hud().arpUndoCount == 2u); // [ORIGINAL, untouched #1]
    // Further knob/algorithm tweaks do not push duplicate undo entries
    ctrl.onEncoderDelta(ruido::EncoderId::Knob2, -8);
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 8);
    CHECK(ctrl.hud().arpUndoCount == 2u);

    // Holding SHIFT outside ARP lights ARP LED & exposes UNDO; 1st SHIFT+ARP re-opens ARP and
    // restores untouched #1, 2nd SHIFT+ARP restores ORIGINAL Scene 1
    ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), true);
    ctrl.tick(0.016f, zeroTel);
    CHECK(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Arp)] >= 0.64f);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    CHECK(ctrl.hud().arpPageOpen && ctrl.hud().mode == ruido::HudMode::AutoPatch);
    CHECK(ctrl.hud().arpRollNum == 1u && ctrl.hud().arpUndoCount == 1u);
    CHECK(patchesMatch(ruido::extractPatchFrame(ctrl.state()), untouchedRoll1));
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    CHECK(ctrl.hud().arpRollNum == 0u && ctrl.hud().arpUndoCount == 0u);
    CHECK(!ctrl.snapshots().isDirty());
    CHECK(ruido::encodePatchSnapshot(ctrl.state()).crc32 == cleanSnap.crc32);
    ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), false);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    CHECK(!ctrl.hud().arpPageOpen && ctrl.hud().arpUndoCount == 0u);

    // 4. Curated musical quality across 32 consecutive rolls (leaves masterRun, masterTrim, config
    //    untouched) + ring cap at 12
    ctrl.onMasterPot(0.77f);
    const bool runBefore = ctrl.state().global.masterRun;
    const float trimBefore = ctrl.state().global.masterTrim;
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false); // Enter AUTO RUIDO PATCH at ORIGINAL
    CHECK(ctrl.hud().arpPageOpen && ctrl.hud().arpRollNum == 0u);
    for (int r = 0; r < 32; ++r) {
        ctrl.tick(0.016f, zeroTel);
        ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
        ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
        CHECK(ctrl.hud().arpPageOpen && ctrl.hud().mode == ruido::HudMode::AutoPatch);
        CHECK(ctrl.state().global.masterRun == runBefore);
        CHECK(near(ctrl.state().global.masterTrim, trimBefore));

        uint8_t audible = 0u;
        float maxAmp = 0.0f;
        for (size_t v = 0u; v < ruido::kNumOscillators; ++v) {
            const auto& vp = ctrl.state().voices[v];
            CHECK(!vp.muted);
            CHECK(vp.frequencyHz >= ruido::kAudioFreqMinHz &&
                  vp.frequencyHz <= ruido::kAudioFreqMaxHz);
            CHECK(vp.pulseWidth >= ruido::kPulseWidthMin && vp.pulseWidth <= ruido::kPulseWidthMax);
            CHECK(vp.hpCutoffHz >= ruido::kFilterCutoffMinHz &&
                  vp.hpCutoffHz <= ruido::kFilterCutoffMaxHz);
            CHECK(vp.lpCutoffHz >= ruido::kFilterCutoffMinHz &&
                  vp.lpCutoffHz <= ruido::kFilterCutoffMaxHz);
            if (vp.hpCutoffHz > 10.0f && vp.lpCutoffHz < 20000.0f) {
                CHECK(vp.lpCutoffHz >= vp.hpCutoffHz * 1.50f);
            }
            if (vp.lpCutoffHz > 4000.0f) {
                CHECK(vp.lpResonance <= 0.56f);
            }
            if (vp.hpCutoffHz > 3000.0f) {
                CHECK(vp.hpResonance <= 0.53f);
            }
            const float peakRateA = (vp.lfoBTarget == ruido::LfoTarget::LfoARate)
                                        ? ruido::applyLfoModRateHz(vp.lfoRateHz, vp.lfoBDepth, 1.0f)
                                        : vp.lfoRateHz;
            CHECK(peakRateA <= 80.0f);
            if (vp.lfoTarget == ruido::LfoTarget::LpCutoff ||
                vp.lfoTarget == ruido::LfoTarget::HpCutoff) {
                CHECK(peakRateA <= 25.0f);
            }
            if (vp.amplitude >= 0.30f) {
                ++audible;
            }
            if (vp.amplitude > maxAmp) {
                maxAmp = vp.amplitude;
            }
        }
        CHECK(audible >= 3u);
        CHECK(maxAmp >= 0.55f);
    }
    CHECK(ctrl.hud().arpUndoCount == ruido::AutoPatchEngine::kUndoCapacity);

    // Render tumbling & settled AutoPatch screen cleanly while verifying Core 0 co-proc yields
    static uint32_t gArpYieldCalls = 0u;
    gArpYieldCalls = 0u;
    renderer.prepareFrame(0.016f, ctrl.state(), ctrl.hud(), zeroTel);
    for (uint16_t y = 0u; y < ruido::kDisplayHeight; y += 4u) {
        renderer.renderStrip(y, 4u, frame.data() + static_cast<size_t>(y) * ruido::kDisplayWidth,
                             false, []() noexcept { ++gArpYieldCalls; });
    }
    CHECK(gArpYieldCalls >= 120u);
    renderer.prepareFrame(0.050f, ctrl.state(), ctrl.hud(), zeroTel);
    renderer.renderFullScreenStrips(frame.data());

    // 5. Undo capacity (12 steps inside flow) then 13th is phantom empty
    ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), true);
    for (size_t i = 0u; i < ruido::AutoPatchEngine::kUndoCapacity; ++i) {
        ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
        ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
        CHECK(ctrl.hud().shiftFocus == ruido::ShiftFocus::Undo);
    }
    CHECK(ctrl.hud().arpUndoCount == 0u);
    const uint8_t seqBefore13 = ctrl.hud().phantomPinSeq;
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    CHECK(ctrl.hud().phantomPinSeq == static_cast<uint8_t>(seqBefore13 + 1u));
    ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), false);

    // 6. Opening FX closes ARP screen while preserving undo; loading/morphing Scene clears undo
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    CHECK(ctrl.hud().arpPageOpen && ctrl.hud().arpUndoCount == 1u);
    const uint8_t preservedRollNum = ctrl.hud().arpRollNum;
    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    CHECK(!ctrl.hud().arpPageOpen && ctrl.hud().arpUndoCount == 1u);
    CHECK(ctrl.hud().fxPageOpen);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    CHECK(ctrl.hud().arpPageOpen && ctrl.hud().arpRollNum == preservedRollNum &&
          ctrl.hud().arpUndoCount == 1u);
    ctrl.onEncoderDelta(ruido::EncoderId::Presets, 8);
    CHECK(!ctrl.hud().arpPageOpen && ctrl.hud().arpRollNum == 0u && ctrl.hud().arpUndoCount == 0u);

    // 7. Open ARP + roll once more then trigger Factory Reset via GLOBAL CONFIG -> closes flow
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    CHECK(ctrl.hud().arpPageOpen && ctrl.hud().arpUndoCount == 1u);
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, true);
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, false);
    ctrl.onEncoderDelta(ruido::EncoderId::Select,
                        64); // Clamp to last item (About), then -4 to Reset
    ctrl.onEncoderDelta(ruido::EncoderId::Select, -4);
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 4);  // Enter Reset Mode
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 4);  // Enter FactoryResetConfirm
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 24); // Confirm 6 detents
    CHECK(!ctrl.hud().arpPageOpen && ctrl.hud().arpUndoCount == 0u);

    // 8. Opening ARP from another screen or idle NEVER spins the die; only rolls & undo spin
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true); // Start audio after Factory Reset
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    {
        ruido::HudAutoPatchView dieView{};
        dieView.reset();
        CHECK(ctrl.hud().arpRollSeq > 0u);

        // Open ARP at ORIGINAL when arpRollSeq > 0 -> must not spin
        ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
        ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
        dieView.update(0.016f, ctrl.state(), ctrl.hud());
        CHECK(!dieView.isTumbling());

        // Tap ARP while open -> generates patch #1 and spins, then settles smoothly
        ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
        ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
        dieView.update(0.016f, ctrl.state(), ctrl.hud());
        CHECK(dieView.isTumbling());
        for (int f = 0; f < 96; ++f) {
            ctrl.tick(0.016f, zeroTel);
            dieView.update(0.016f, ctrl.state(), ctrl.hud());
        }
        CHECK(!dieView.isTumbling());

        // Verify exact rigid orthogonality (det == 1, unit rows) across all 6 poses + C2 coast
        const float tPreRest = 1.0f - (0.016f / ruido::arp_die::tumbleDurationSec(0.55f));
        CHECK((1.0f - ruido::arp_die::easeOutTumble(tPreRest)) < 0.0001f);
        for (size_t pi = 0u; pi < 6u; ++pi) {
            const ruido::arp_die::Mat3 m = ruido::arp_die::quatToMat3(ruido::arp_die::poseQuat(pi));
            const float r0 = m.m00 * m.m00 + m.m01 * m.m01 + m.m02 * m.m02;
            const float r1 = m.m10 * m.m10 + m.m11 * m.m11 + m.m12 * m.m12;
            const float r2 = m.m20 * m.m20 + m.m21 * m.m21 + m.m22 * m.m22;
            const float d01 = m.m00 * m.m10 + m.m01 * m.m11 + m.m02 * m.m12;
            CHECK(near(r0, 1.0f, 1.0e-4f) && near(r1, 1.0f, 1.0e-4f) && near(r2, 1.0f, 1.0e-4f));
            CHECK(ruido::absf(d01) < 1.0e-4f);
        }
        {
            const ruido::arp_die::Quat q0 = ruido::arp_die::poseQuat(0u);
            const ruido::arp_die::Quat q1 = ruido::arp_die::poseQuat(1u);
            ruido::arp_die::Vec3 ax{};
            float tr = 0.0f;
            ruido::arp_die::extractSpinGeodesic(q0, q1, false, ax, tr);
            const ruido::arp_die::Quat q0Rec =
                ruido::arp_die::mulQuat(ruido::arp_die::quatFromAxisTurns(ax, -tr), q1);
            const float dot =
                ruido::absf(q0.w * q0Rec.w + q0.x * q0Rec.x + q0.y * q0Rec.y + q0.z * q0Rec.z);
            CHECK(dot > 0.9999f);
        }

        // Exit to idle (clearImmediate resets lastRollSeq_=0), open FX, then re-open ARP -> no spin
        ctrl.onButtonEvent(ruido::ButtonId::Home, true);
        ctrl.onButtonEvent(ruido::ButtonId::Home, false);
        dieView.clearImmediate();
        ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
        ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
        dieView.update(0.016f, ctrl.state(), ctrl.hud());
        ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
        ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
        dieView.update(0.016f, ctrl.state(), ctrl.hud());
        CHECK(!dieView.isTumbling());

        // Generating #1 spins, and SHIFT + ARP undo spins
        ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
        ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
        dieView.update(0.016f, ctrl.state(), ctrl.hud());
        CHECK(dieView.isTumbling());
        for (int f = 0; f < 96; ++f) {
            ctrl.tick(0.016f, zeroTel);
            dieView.update(0.016f, ctrl.state(), ctrl.hud());
        }
        CHECK(!dieView.isTumbling());

        ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), true);
        ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
        ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
        dieView.update(0.016f, ctrl.state(), ctrl.hud());
        CHECK(dieView.isTumbling());
        ctrl.onBlackKeyEvent(static_cast<ruido::BlackKeyId>(ruido::kShiftBlackKeyIdx), false);
    }
}

void testAudioOffDimsAllFeatureVisualizations() {
    std::printf("[Test 8f] Audio-OFF Visualization Dimming Across All 10 Feature Screens...\n");
    static ruido::ScopeHudRenderer renderer{};
    static std::array<uint16_t, 240u * 240u> runFrame{};
    static std::array<uint16_t, 240u * 240u> stopFrame{};
    const ruido::EngineTelemetry zeroTel{};

    auto avgLumBand = [](const std::array<uint16_t, 240u * 240u>& img, int x0, int x1, int y0,
                         int y1) -> double {
        double sum = 0.0;
        for (int y = y0; y < y1; ++y) {
            for (int x = x0; x < x1; ++x) {
                const uint16_t g6 =
                    (img[static_cast<size_t>(y) * 240u + static_cast<size_t>(x)] >> 5u) & 0x3Fu;
                sum += static_cast<double>(g6) * (255.0 / 63.0);
            }
        }
        return sum / static_cast<double>((x1 - x0) * (y1 - y0));
    };

    auto maxDiffBand = [](const std::array<uint16_t, 240u * 240u>& a,
                          const std::array<uint16_t, 240u * 240u>& b, int x0, int x1, int y0,
                          int y1) -> uint32_t {
        uint32_t maxD = 0u;
        for (int y = y0; y < y1; ++y) {
            for (int x = x0; x < x1; ++x) {
                const size_t idx = static_cast<size_t>(y) * 240u + static_cast<size_t>(x);
                const uint32_t gA = (a[idx] >> 5u) & 0x3Fu;
                const uint32_t gB = (b[idx] >> 5u) & 0x3Fu;
                const uint32_t d = (gA > gB) ? (gA - gB) : (gB - gA);
                if (d > maxD) {
                    maxD = d;
                }
            }
        }
        return maxD;
    };

    auto renderSettled = [&](bool masterRun, const ruido::EngineControlState& baseCtrl,
                             const ruido::HudState& hud, std::array<uint16_t, 240u * 240u>& out) {
        renderer.reset();
        ruido::EngineControlState st = baseCtrl;
        st.global.masterRun = masterRun;
        // Settle all HUD sub-view and 150 ms audioRunPhase_ fades smoothly
        for (int f = 0; f < 24; ++f) {
            renderer.prepareFrame(0.016f, st, hud, zeroTel);
        }
        renderer.renderFullScreenStrips(out.data());
    };

    ruido::EngineControlState base = ruido::EngineControlState::makeDefault();
    base.global.circuitCoupling = 0.65f;
    base.voices[0].amplitude = 0.85f;
    base.voices[0].drift = 0.60f;
    base.voices[0].lpCutoffHz = 1600.0f;
    base.voices[0].lpResonance = 0.50f;
    base.voices[0].lfoTarget = ruido::LfoTarget::LpCutoff;
    base.voices[0].lfoDepth = 0.70f;
    base.voices[1].amplitude = 0.72f;
    base.voices[1].pan = 0.45f;
    base.voices[1].drift = 0.50f;

    auto verifyFeatureDim = [&](const char* name, const ruido::HudState& hud, int y0, int y1,
                                bool checkHeaderLeft, bool checkBotKnobs) {
        renderSettled(true, base, hud, runFrame);
        renderSettled(false, base, hud, stopFrame);
        const double runLum = avgLumBand(runFrame, 0, 240, y0, y1);
        const double stopLum = avgLumBand(stopFrame, 0, 240, y0, y1);
        std::printf("  [%s] viz avgLum: run=%.2f -> stop=%.2f (ratio=%.2f)\n", name, runLum,
                    stopLum, (runLum > 0.0) ? (stopLum / runLum) : 0.0);
        CHECK(runLum > 0.25);
        CHECK(stopLum < runLum * 0.72);
        CHECK(stopLum > runLum * 0.15);
        if (checkHeaderLeft) {
            CHECK(maxDiffBand(runFrame, stopFrame, 0, 96, 4, 22) == 0u);
        }
        if (checkBotKnobs) {
            CHECK(maxDiffBand(runFrame, stopFrame, 0, 240, 192, 236) == 0u);
        }
    };

    // 1. Idle Oscilloscope flatline (y = 116..125)
    {
        ruido::HudState hud{};
        hud.mode = ruido::HudMode::None;
        hud.opacity = 0.0f;
        verifyFeatureDim("IdleScope", hud, 116, 125, false, false);
    }

    // 2. FX — Dual MS-20 Filter
    {
        ruido::HudState hud{};
        hud.mode = ruido::HudMode::VoiceFilter;
        hud.knobBank = ruido::KnobBankMode::GlobalFilter;
        hud.fxPageOpen = true;
        hud.opacity = 1.0f;
        verifyFeatureDim("FX", hud, 32, 184, true, true);
    }

    // 3. LFO — Dual Modulation Graph
    {
        ruido::HudState hud{};
        hud.mode = ruido::HudMode::VoiceLfo;
        hud.knobBank = ruido::KnobBankMode::Lfo;
        hud.lfoPageOpen = true;
        hud.opacity = 1.0f;
        verifyFeatureDim("LFO", hud, 32, 184, true, true);
    }

    // 4. EDIT -> LEVEL
    {
        ruido::HudState hud{};
        hud.mode = ruido::HudMode::Amplitude;
        hud.knobBank = ruido::KnobBankMode::Amplitude;
        hud.editPageOpen = true;
        hud.opacity = 1.0f;
        verifyFeatureDim("LEVEL", hud, 32, 184, true, true);
    }

    // 5. HOME -> DUTY
    {
        ruido::HudState hud{};
        hud.mode = ruido::HudMode::PulseWidth;
        hud.knobBank = ruido::KnobBankMode::PulseWidth;
        hud.freqPageOpen = true;
        hud.opacity = 1.0f;
        verifyFeatureDim("DUTY", hud, 32, 184, true, true);
        // Structural lane separators stay at full Option C height & brightness even when stopped:
        for (size_t sepX : {60u, 120u, 180u}) {
            for (size_t sepY : {50u, 110u}) {
                const uint8_t runSep =
                    static_cast<uint8_t>(((runFrame[sepY * 240u + sepX] >> 5u) & 0x3Fu) * 4u);
                const uint8_t stopSep =
                    static_cast<uint8_t>(((stopFrame[sepY * 240u + sepX] >> 5u) & 0x3Fu) * 4u);
                CHECK(runSep >= 28u && runSep <= 42u);
                CHECK(stopSep == runSep);
            }
        }
    }

    // 6. HOME -> DRIFT
    {
        ruido::HudState hud{};
        hud.mode = ruido::HudMode::VoiceDrift;
        hud.knobBank = ruido::KnobBankMode::VoiceDrift;
        hud.freqPageOpen = true;
        hud.opacity = 1.0f;
        verifyFeatureDim("DRIFT", hud, 32, 184, true, true);
    }

    // 7. EDIT -> PAN
    {
        ruido::HudState hud{};
        hud.mode = ruido::HudMode::Panning;
        hud.knobBank = ruido::KnobBankMode::Panning;
        hud.panPageOpen = true;
        hud.opacity = 1.0f;
        verifyFeatureDim("PAN", hud, 32, 184, true, true);
    }

    // 8. ALGORITHM — Rail Coupling
    {
        ruido::HudState hud{};
        hud.mode = ruido::HudMode::RailCoupling;
        hud.knobBank = ruido::KnobBankMode::Frequency;
        hud.opacity = 1.0f;
        verifyFeatureDim("ALGORITHM", hud, 32, 184, true, true);
    }

    // 9. ARP — AUTO RUIDO PATCH (D20 die dims; bottom instructions stay 100% crisp)
    {
        ruido::HudState hud{};
        hud.mode = ruido::HudMode::AutoPatch;
        hud.arpPageOpen = true;
        hud.arpRollSeq = 1u;
        hud.arpRollNum = 1u;
        hud.arpUndoCount = 1u;
        hud.opacity = 1.0f;
        verifyFeatureDim("ARP", hud, 32, 184, true, false);
        CHECK(avgLumBand(stopFrame, 0, 240, 200, 232) > 1.2);
    }

    // 10a. SEQ — Active MIDI Note Monitor dims
    {
        ruido::HudState hud{};
        hud.mode = ruido::HudMode::MidiSeq;
        hud.seqPageOpen = true;
        hud.midiActivitySeen = true;
        hud.config.midiNoteMode = ruido::MidiNoteMode::FourChGate;
        hud.midiVoiceHeldMask = 0x01u;
        hud.midiVoiceNote[0] = 60;
        hud.midiVoiceVel7[0] = 100u;
        hud.midiVoiceStrikeSeq[0] = 1u;
        hud.opacity = 1.0f;
        verifyFeatureDim("SEQ_ACTIVE", hud, 38, 184, true, false);
    }

    // 10b. SEQ — WAITING FOR MIDI prompt stays at 100% brightness (even if a mode was saved)
    {
        ruido::HudState hud{};
        hud.mode = ruido::HudMode::MidiSeq;
        hud.seqPageOpen = true;
        hud.midiActivitySeen = false;
        hud.config.midiNoteMode = ruido::MidiNoteMode::FourChGate;
        hud.opacity = 1.0f;
        renderSettled(true, base, hud, runFrame);
        renderSettled(false, base, hud, stopFrame);
        CHECK(maxDiffBand(runFrame, stopFrame, 0, 240, 38, 184) == 0u);
    }

    // 11. Utility screens (GLOBAL CONFIG, SEL, SAVE) remain 100% brightness
    {
        ruido::HudState hudCfg{};
        hudCfg.mode = ruido::HudMode::GlobalConfig;
        hudCfg.configPageOpen = true;
        hudCfg.opacity = 1.0f;
        renderSettled(true, base, hudCfg, runFrame);
        renderSettled(false, base, hudCfg, stopFrame);
        CHECK(maxDiffBand(runFrame, stopFrame, 0, 240, 36, 220) == 0u);

        ruido::HudState hudSel{};
        hudSel.mode = ruido::HudMode::KeyboardModel;
        hudSel.selPageOpen = true;
        hudSel.opacity = 1.0f;
        renderSettled(true, base, hudSel, runFrame);
        renderSettled(false, base, hudSel, stopFrame);
        CHECK(maxDiffBand(runFrame, stopFrame, 0, 240, 36, 70) == 0u);
        CHECK(maxDiffBand(runFrame, stopFrame, 0, 240, 198, 224) == 0u);

        ruido::HudState hudSave{};
        hudSave.mode = ruido::HudMode::SaveArmed;
        hudSave.saveArmed = true;
        hudSave.opacity = 1.0f;
        renderSettled(true, base, hudSave, runFrame);
        renderSettled(false, base, hudSave, stopFrame);
        CHECK(maxDiffBand(runFrame, stopFrame, 0, 240, 36, 112) == 0u);
        CHECK(maxDiffBand(runFrame, stopFrame, 0, 240, 128, 224) == 0u);
    }

    // 12. 150 ms smooth slew check on PLAY/STOP transition (midway between full & 0.36x dim)
    {
        ruido::HudState hudFx{};
        hudFx.mode = ruido::HudMode::VoiceFilter;
        hudFx.knobBank = ruido::KnobBankMode::GlobalFilter;
        hudFx.fxPageOpen = true;
        hudFx.opacity = 1.0f;

        renderer.reset();
        ruido::EngineControlState st = base;
        st.global.masterRun = true;
        for (int f = 0; f < 24; ++f) {
            renderer.prepareFrame(0.016f, st, hudFx, zeroTel);
        }
        renderer.renderFullScreenStrips(runFrame.data());
        const double lumFull = avgLumBand(runFrame, 0, 240, 32, 184);

        st.global.masterRun = false;
        for (int f = 0; f < 5; ++f) { // 80 ms (~halfway across 150 ms fade)
            renderer.prepareFrame(0.016f, st, hudFx, zeroTel);
        }
        renderer.renderFullScreenStrips(stopFrame.data());
        const double lumMid = avgLumBand(stopFrame, 0, 240, 32, 184);

        for (int f = 0; f < 10; ++f) { // Settled past 150 ms
            renderer.prepareFrame(0.016f, st, hudFx, zeroTel);
        }
        renderer.renderFullScreenStrips(stopFrame.data());
        const double lumSettled = avgLumBand(stopFrame, 0, 240, 32, 184);

        CHECK(lumMid < lumFull * 0.90);
        CHECK(lumMid > lumSettled * 1.15);
    }
}

void testRecKeyLoopFlowAndVisuals() {
    std::printf("[Test 13] REC KEY LOOP 20-Pad Gesture Looper, Sync, LEDs & CRT Screen...\n");
    static ruido::RuidoController ctrl;
    static ruido::ScopeHudRenderer renderer;
    static std::array<uint16_t, 240u * 240u> f16{};
    static std::array<uint16_t, 240u * 240u> f8{};
    static std::array<uint16_t, 240u * 240u> f24{};
    const ruido::EngineTelemetry zeroTel{};
    const ruido::LfoSignalArray zeroLfo{};

    ctrl.reset();
    renderer.reset();
    // 1. At idle: REC rests at 0%, SHIFT + REC fires unassigned glint when empty
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Rec)], 0.0f));
    CHECK(!ctrl.hud().recPageOpen && ctrl.hud().keyLoopState == ruido::KeyLoopState::Empty);
    const uint8_t seq0 = ctrl.hud().phantomPinSeq;
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, false);
    CHECK(ctrl.hud().phantomPinSeq == static_cast<uint8_t>(seq0 + 1u));

    // Turn audio ON via PLAY/STOP
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    CHECK(ctrl.state().global.masterRun);

    // 2. 1st REC tap opens `REC KEY LOOP` in `READY` without altering audio; 2nd tap before
    //    touching a key exits cleanly back to scope!
    ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    CHECK(ctrl.hud().recPageOpen && ctrl.hud().mode == ruido::HudMode::KeyLoop);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::None);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Empty);
    {
        ruido::PreparedHudHeader hdr{};
        ruido::prepareHudHeader(hdr, ctrl.state(), ctrl.hud(), zeroLfo, 0x0Fu, 0.0f, 0.0f);
        CHECK(std::strcmp(hdr.leftMain, "REC KEY LOOP") == 0);
        CHECK(std::strcmp(hdr.rightText, "READY") == 0);
        for (int f = 0; f < 12; ++f) {
            ctrl.tick(0.020f, zeroTel);
            renderer.prepareFrame(0.020f, ctrl.state(), ctrl.hud(), zeroTel);
        }
        renderer.renderFullScreenStrips(f16.data());
        uint32_t centerPromptLit = 0u;
        uint32_t baselineBandLit = 0u;
        for (size_t y = 98u; y <= 132u; ++y) {
            for (size_t x = 20u; x < 220u; ++x) {
                if (((f16[y * 240u + x] >> 5u) & 0x3Fu) >= 8u) {
                    ++centerPromptLit;
                }
            }
        }
        for (size_t y = 175u; y <= 192u; ++y) {
            for (size_t x = 0u; x < 240u; ++x) {
                if (f16[y * 240u + x] != 0u) {
                    ++baselineBandLit;
                }
            }
        }
        CHECK(centerPromptLit > 500u && baselineBandLit == 0u);
    }
    ctrl.tick(0.050f, zeroTel);
    CHECK(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Rec)] >= 0.25f);
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Home)], 0.15f));

    ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    for (int i = 0; i < 6; ++i) {
        ctrl.tick(0.040f, zeroTel);
    }
    CHECK(!ctrl.hud().recPageOpen && ctrl.hud().mode == ruido::HudMode::None);
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Rec)], 0.0f));

    // 3. Wait-for-touch start: open REC KEY LOOP, wait 0.4s (still READY), touch OP4 LOW PASS
    //    -> immediately transitions to Recording (100% solid Red LED) while keeping KeyLoop screen!
    ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    for (int i = 0; i < 8; ++i) {
        ctrl.tick(0.050f, zeroTel);
    }
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Empty);

    ctrl.onBlackKeyPressure(ruido::BlackKeyId::Op4, 0.80f);
    CHECK(ctrl.hud().recPageOpen && ctrl.hud().mode == ruido::HudMode::KeyLoop);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Recording);
    CHECK(!ctrl.hud().keyLoopClockSynced);
    for (int i = 0; i < 15; ++i) { // 0.30 s @ 0.80 pressure
        ctrl.tick(0.020f, zeroTel);
    }
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Rec)], 1.0f));
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op4, false);
    for (int i = 0; i < 15; ++i) { // 0.30 s @ 0.00 pressure -> total ~0.60 s free-time take
        ctrl.tick(0.020f, zeroTel);
    }
    {
        ruido::PreparedHudHeader hdr{};
        ruido::prepareHudHeader(hdr, ctrl.state(), ctrl.hud(), zeroLfo, 0x0Fu, 0.0f, 0.0f);
        CHECK(std::strcmp(hdr.leftMain, "REC KEY LOOP") == 0);
        CHECK(hdr.rightText[0] >= '0' && hdr.rightText[0] <= '9');
    }

    // 4. Tap REC to close into Playing: verifies automated OP4 playback, live finger max-override,
    //    240x8 == 240x16 == 240x24 strip equivalence, and pure B&W neutrality!
    ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Playing);
    ctrl.tick(0.080f, zeroTel); // Inside first half of loop where OP4 was 0.80!
    CHECK(ctrl.state().keyMod.dubLpfDrop > 0.70f);
    CHECK((ctrl.hud().loopBlackMask & (1u << static_cast<size_t>(ruido::BlackKeyId::Op4))) != 0u);

    // Live finger squeeze at 0.96 overrides loop (~0.80); release drops smoothly back to loop!
    ctrl.onBlackKeyPressure(ruido::BlackKeyId::Op4, 0.96f);
    CHECK(near(ctrl.state().keyMod.dubLpfDrop, 0.96f, 0.01f));
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op4, false);
    CHECK(ctrl.state().keyMod.dubLpfDrop > 0.70f && ctrl.state().keyMod.dubLpfDrop < 0.86f);

    for (int f = 0; f < 10; ++f) {
        renderer.prepareFrame(0.016f, ctrl.state(), ctrl.hud(), zeroTel);
    }
    renderer.renderFullScreenStrips(f16.data());
    for (uint16_t y = 0u; y < 240u; y = static_cast<uint16_t>(y + 8u)) {
        renderer.renderStrip(y, 8u, f8.data() + static_cast<size_t>(y) * 240u);
    }
    for (uint16_t y = 0u; y < 240u; y = static_cast<uint16_t>(y + 24u)) {
        renderer.renderStrip(y, 24u, f24.data() + static_cast<size_t>(y) * 240u);
    }
    uint32_t litPx = 0u;
    for (size_t i = 0u; i < f16.size(); ++i) {
        CHECK(f16[i] == f8[i] && f16[i] == f24[i]);
        const uint16_t r5 = (f16[i] >> 11u) & 0x1Fu;
        const uint16_t g6 = (f16[i] >> 5u) & 0x3Fu;
        const uint16_t b5 = f16[i] & 0x1Fu;
        CHECK(r5 == b5 && g6 == static_cast<uint16_t>((r5 << 1u) | (r5 >> 4u)));
        if (r5 > 0u) {
            ++litPx;
        }
    }
    CHECK(litPx > 1400u);

    // 5. Navigating to HOME / FX keeps the key loop running in background + slow 0.50 Hz REC LED
    //    breathing pulse; tapping REC from FX re-opens REC KEY LOOP without interrupting playback!
    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    CHECK(ctrl.hud().fxPageOpen && !ctrl.hud().recPageOpen);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Playing);
    float recLedMin = 1.0f;
    float recLedMax = 0.0f;
    for (int i = 0; i < 60; ++i) { // 2.4 s -> spans full 2.0 s slow REC breath cycle
        ctrl.tick(0.040f, zeroTel);
        const float v = ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Rec)];
        if (v < recLedMin) {
            recLedMin = v;
        }
        if (v > recLedMax) {
            recLedMax = v;
        }
    }
    CHECK(recLedMin >= 0.19f && recLedMin <= 0.30f);
    CHECK(recLedMax >= 0.78f && recLedMax <= 0.90f);

    ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    CHECK(ctrl.hud().recPageOpen && ctrl.hud().keyLoopState == ruido::KeyLoopState::Playing);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::KeyLoop);

    // 6. Per-key Edit Loop (`Playing -> Tap REC -> EDIT KEY LOOP -> Tap REC -> KEY LOOP`) +
    //    `START · SPEED · QUANTIZE · END` (`KNOB 1..4`) + `SELECT` (`FORWARD -> REVERSE ->
    //    BOUNCE`):
    ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Overdub);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::None);
    ctrl.tick(0.020f, zeroTel);
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Rec)], 1.0f));
    {
        ruido::PreparedHudHeader hdr{};
        ruido::prepareHudHeader(hdr, ctrl.state(), ctrl.hud(), zeroLfo, 0x0Fu, 0.0f, 0.0f);
        CHECK(std::strcmp(hdr.leftMain, "REDO KEY LOOP") == 0);
        CHECK(std::strcmp(hdr.rightText, "FORWARD") == 0);
    }
    // Update OP1 (Drive) across the loop while leaving OP4 untouched!
    ctrl.onBlackKeyPressure(ruido::BlackKeyId::Op1, 0.90f);
    for (int i = 0; i < 32; ++i) {
        ctrl.tick(0.020f, zeroTel);
    }
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op1, false);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, true); // Exit EDIT KEY LOOP -> Playing!
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Playing);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::KeyLoop);
    ctrl.tick(0.050f, zeroTel);
    CHECK(ctrl.state().keyMod.overloadSurge > 0.50f); // Updated OP1 plays hands-free!

    // SELECT steps direction: Forward -> Reverse -> Bounce (without doubling window length!)
    const uint32_t fwdCycleMs = ctrl.hud().keyLoopCycleMs;
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 4);
    CHECK(ctrl.hud().keyLoopDir == ruido::KeyLoopDir::Reverse);
    {
        ruido::PreparedHudHeader hdr{};
        ruido::prepareHudHeader(hdr, ctrl.state(), ctrl.hud(), zeroLfo, 0x0Fu, 0.0f, 0.0f);
        CHECK(std::strcmp(hdr.leftMain, "REC KEY LOOP") == 0);
        CHECK(std::strcmp(hdr.rightText, "REVERSE") == 0);
    }
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 4);
    CHECK(ctrl.hud().keyLoopDir == ruido::KeyLoopDir::Bounce);
    CHECK(ctrl.hud().keyLoopCycleMs == fwdCycleMs);
    {
        ruido::PreparedHudHeader hdr{};
        ruido::prepareHudHeader(hdr, ctrl.state(), ctrl.hud(), zeroLfo, 0x0Fu, 0.0f, 0.0f);
        CHECK(std::strcmp(hdr.leftMain, "REC KEY LOOP") == 0);
        CHECK(std::strcmp(hdr.rightText, "BOUNCE") == 0);
    }

    // KNOB 1..4: START (time s), SPEED, QUANTIZE (0%..100%), END (time s) + ~30 ms micro-loop!
    {
        ruido::PreparedHudChrome chr{};
        ruido::prepareHudChrome(chr, ctrl.state(), ctrl.hud(), zeroLfo, 0x0Fu);
        CHECK(std::strcmp(chr.cols[0].valStr, "0.00s") == 0);
        CHECK(std::strcmp(chr.cols[2].roleLbl, "QUANTIZE") == 0);
        CHECK(std::strcmp(chr.cols[2].valStr, "0%") == 0);
        CHECK(std::strchr(chr.cols[3].valStr, 's') != nullptr &&
              std::strchr(chr.cols[3].valStr, '%') == nullptr);
    }
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 16);  // START > 0.00s
    ctrl.onEncoderDelta(ruido::EncoderId::Knob4, -16); // END < take length
    CHECK(ctrl.hud().keyLoopStartMs > 0u && ctrl.hud().keyLoopEndMs < ctrl.hud().keyLoopTakeMs);
    CHECK(ctrl.hud().keyLoopEndMs >= ctrl.hud().keyLoopStartMs + 25u);
    // Sweep END all the way down to minimum ~30 ms micro-loop window, then restore full take:
    ctrl.onEncoderDelta(ruido::EncoderId::Knob4, -300);
    const uint16_t minSpanMs =
        static_cast<uint16_t>(ctrl.hud().keyLoopEndMs - ctrl.hud().keyLoopStartMs);
    CHECK(minSpanMs >= 25u && minSpanMs <= 35u);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, -300); // Restore START = 0.00s
    ctrl.onEncoderDelta(ruido::EncoderId::Knob4, 300);  // Restore END = full take
    CHECK(ctrl.hud().keyLoopStartMs == 0u && ctrl.hud().keyLoopEndMs == ctrl.hud().keyLoopTakeMs);

    CHECK(ctrl.hud().keyLoopQuantPct == 0u);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob3, 24);
    CHECK(ctrl.hud().keyLoopQuantPct > 0u && ctrl.hud().keyLoopQuantPct < 100u);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob3, 400);
    CHECK(ctrl.hud().keyLoopQuantPct == 100u);
    {
        ruido::PreparedHudChrome chr{};
        ruido::prepareHudChrome(chr, ctrl.state(), ctrl.hud(), zeroLfo, 0x0Fu);
        CHECK(std::strcmp(chr.cols[2].valStr, "100%") == 0);
    }
    ctrl.onEncoderDelta(ruido::EncoderId::Knob3, -400); // Restore QUANTIZE = 0%
    CHECK(ctrl.hud().keyLoopQuantPct == 0u);
    {
        ruido::PreparedHudChrome chr{};
        ruido::prepareHudChrome(chr, ctrl.state(), ctrl.hud(), zeroLfo, 0x0Fu);
        CHECK(std::strcmp(chr.cols[2].valStr, "0%") == 0);
    }

    // 7. Holding SHIFT on KEY LOOP stays on HudMode::KeyLoop (no ShiftMap diagram!), and
    //    SHIFT + REC symmetrically toggles Pause <-> Play while keeping KNOB 1-4 + SELECT live!
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, true);
    CHECK(ctrl.hud().mode == ruido::HudMode::KeyLoop &&
          ctrl.hud().knobBank == ruido::KnobBankMode::KeyLoop);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, true); // 1st SHIFT + REC -> Paused!
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, false);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Paused);
    CHECK(ctrl.hud().recPageOpen && ctrl.hud().knobBank == ruido::KnobBankMode::KeyLoop);
    {
        ruido::PreparedHudHeader hdr{};
        ruido::prepareHudHeader(hdr, ctrl.state(), ctrl.hud(), zeroLfo, 0x0Fu, 0.0f, 0.0f);
        CHECK(std::strcmp(hdr.leftMain, "REC KEY LOOP") == 0);
        CHECK(std::strcmp(hdr.rightText, "BOUNCE|PAUSED") == 0);
    }
    // Bare REC tap while Paused is ignored; SELECT & KNOB 1-4 remain live while Paused!
    ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Paused);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, -8); // Bounce -> Forward while Paused
    {
        ruido::PreparedHudHeader hdr{};
        ruido::prepareHudHeader(hdr, ctrl.state(), ctrl.hud(), zeroLfo, 0x0Fu, 0.0f, 0.0f);
        CHECK(std::strcmp(hdr.rightText, "FORWARD|PAUSED") == 0);
    }
    for (int i = 0; i < 10; ++i) {
        ctrl.tick(0.020f, zeroTel);
    }
    CHECK(near(ctrl.state().keyMod.overloadSurge, 0.0f, 1.0e-3f));
    CHECK(near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Rec)], 0.22f));

    // 2nd SHIFT + REC short-tap resumes Playing from start of active window (symmetric toggle!):
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, false);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Playing);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::KeyLoop);
    ctrl.tick(0.050f, zeroTel);
    CHECK(ctrl.state().keyMod.overloadSurge > 0.45f);

    // Background SHIFT + REC from FX flashes LOOP PAUSED / LOOP PLAYING capsule pills:
    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    CHECK(ctrl.hud().fxPageOpen && !ctrl.hud().recPageOpen);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Paused &&
          ctrl.hud().capsuleToast == ruido::CapsuleToastKind::LoopPaused);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Playing &&
          ctrl.hud().capsuleToast == ruido::CapsuleToastKind::LoopPlaying);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, false);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    CHECK(ctrl.hud().recPageOpen);

    // Switch to 2/3 CIRCUIT LAB via SHIFT + OP2 -> smooth 150 ms crossfade
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, true);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op2, true);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op2, false);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, false);
    ctrl.tick(0.020f, zeroTel);
    const float screamEarly = ctrl.state().keyMod.filterScream;
    for (int i = 0; i < 8; ++i) {
        ctrl.tick(0.020f, zeroTel);
    }
    CHECK(screamEarly < 0.35f && ctrl.state().keyMod.filterScream > screamEarly + 0.20f);

    // Short SHIFT + REC pauses, another short SHIFT + REC resumes, and 1.00 s long-hold erases!
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Paused);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Playing);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
    for (int i = 0; i < 36; ++i) { // 0.72 s < 1.00 s -> NOT erased yet!
        ctrl.tick(0.020f, zeroTel);
    }
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Playing);
    for (int i = 0; i < 16; ++i) { // 1.04 s total >= 1.00 s erase threshold -> erased!
        ctrl.tick(0.020f, zeroTel);
    }
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Empty);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::LoopErased);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false); // Release after erase is a clean no-op
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Empty);
    CHECK(ctrl.hud().recPageOpen && ctrl.hud().mode == ruido::HudMode::KeyLoop);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::None);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, false);
    CHECK(near(ctrl.state().keyMod.filterScream, 0.0f));

    // 8. Beat-locked recording in 3/3 RHYTHM LAB: quantizes to whole beats & scales with SPEED!
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, true);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op3, true);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op3, false);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, false);
    CHECK(ctrl.hud().keyboardModel == ruido::KeyboardModel::RhythmLab);
    // At 120 BPM (2 beats/sec), record ~0.96 s -> snaps cleanly to 2 BEATS (4 half-beats)
    ctrl.onWhiteKeyPressure(0u, 0.85f);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Recording &&
          ctrl.hud().keyLoopClockSynced);
    for (int i = 0; i < 48; ++i) {
        ctrl.tick(0.020f, zeroTel);
    }
    ctrl.onWhiteKeyGate(0u, false);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Playing);
    CHECK(ctrl.hud().keyLoopHalfBeats == 4u);
    {
        ruido::PreparedHudHeader hdr{};
        ruido::prepareHudHeader(hdr, ctrl.state(), ctrl.hud(), zeroLfo, 0x0Fu, 0.0f, 0.0f);
        CHECK(std::strcmp(hdr.rightText, "FORWARD") == 0);
    }
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 8); // BOUNCE keeps 2 BEATS (no 2x doubling!)
    CHECK(ctrl.hud().keyLoopHalfBeats == 4u);
    {
        ruido::PreparedHudHeader hdr{};
        ruido::prepareHudHeader(hdr, ctrl.state(), ctrl.hud(), zeroLfo, 0x0Fu, 0.0f, 0.0f);
        CHECK(std::strcmp(hdr.rightText, "BOUNCE") == 0);
    }
    ctrl.onEncoderDelta(ruido::EncoderId::Select, -8); // Back to FORWARD
    ctrl.onEncoderDelta(ruido::EncoderId::Knob2, 4);   // SPEED = 2x -> 1 BEAT (2 half-beats)!
    CHECK(ctrl.hud().keyLoopHalfBeats == 2u);
    {
        ruido::PreparedHudHeader hdr{};
        ruido::prepareHudHeader(hdr, ctrl.state(), ctrl.hud(), zeroLfo, 0x0Fu, 0.0f, 0.0f);
        CHECK(std::strcmp(hdr.rightText, "FORWARD") == 0);
    }
    // Trim beat-synced loop down to minimum micro-loop -> sub-beat quantization
    // (`kKeyLoopBeatSixteenth`)!
    ctrl.onEncoderDelta(ruido::EncoderId::Knob4, -300);
    CHECK(ctrl.hud().keyLoopHalfBeats == ruido::kKeyLoopBeatSixteenth);

    // 9. Non-Destructive 0-100% 1/16 Timing `QUANTIZE` (`KNOB 3`): 1.00 s hold SHIFT + REC erases
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
    for (int i = 0; i < 52; ++i) {
        ctrl.tick(0.020f, zeroTel);
    }
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op1, true); // 1/3 LIVE MIXER @ 120 BPM internal
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op1, false);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, false);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Empty);
    CHECK(ctrl.hud().keyboardModel == ruido::KeyboardModel::LiveMixer);

    // Trigger recording at t = 0.00s on WhiteKey 0, then hit OP4 ~50 ms early before Beat 2
    // (0.50s, nearest 1/16 slot = 0.50s @ 120 BPM)
    ctrl.onWhiteKeyPressure(0u, 0.30f);
    for (int i = 0; i < 2; ++i) { // t = 0.00..0.04s
        ctrl.tick(0.020f, zeroTel);
    }
    ctrl.onWhiteKeyGate(0u, false);
    for (int i = 0; i < 20; ++i) { // t = 0.04..0.44s
        ctrl.tick(0.020f, zeroTel);
    }
    ctrl.onBlackKeyPressure(ruido::BlackKeyId::Op4, 0.92f);
    for (int i = 0; i < 4; ++i) { // Early staccato hit at t = 0.44..0.52s
        ctrl.tick(0.020f, zeroTel);
    }
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op4, false);
    for (int i = 0; i < 24; ++i) { // Complete 1.00s (2-beat @ 120 BPM) loop
        ctrl.tick(0.020f, zeroTel);
    }
    ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Playing);
    CHECK(ctrl.hud().keyLoopQuantPct == 0u);

    const auto advanceSec = [&](float sec) {
        int steps = static_cast<int>(sec / 0.020f + 0.5f);
        for (int i = 0; i < steps; ++i) {
            ctrl.tick(0.020f, zeroTel);
        }
    };
    const auto restartLoopAtZero = [&]() {
        ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, true);
        ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
        ctrl.onButtonEvent(ruido::ButtonId::Rec, false); // Pause
        ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
        ctrl.onButtonEvent(ruido::ButtonId::Rec, false); // Resume at 0!
        ctrl.onBlackKeyEvent(ruido::BlackKeyId::ScopeFreezeKey, false);
    };

    // Unquantized (`0%`): OP4 fires early at t = 0.46s and ends by t = 0.54s
    advanceSec(0.46f);
    CHECK(ctrl.state().keyMod.dubLpfDrop > 0.70f);
    advanceSec(0.10f);
    CHECK(ctrl.state().keyMod.dubLpfDrop < 0.05f);

    // 100% Quantize Strength (OP-Z style `1/16` grid @ 120 BPM = 0.125s slots):
    // 0.44s attack slides smoothly onto Beat 2 (`4 * 0.125s = 0.50s..0.58s`) without collapsing!
    ctrl.onEncoderDelta(ruido::EncoderId::Knob3, 400);
    CHECK(ctrl.hud().keyLoopQuantPct == 100u);
    restartLoopAtZero();
    advanceSec(0.46f);
    CHECK(ctrl.state().keyMod.dubLpfDrop < 0.05f);
    advanceSec(0.08f);
    CHECK(ctrl.state().keyMod.dubLpfDrop > 0.70f);
    advanceSec(0.10f);
    CHECK(ctrl.state().keyMod.dubLpfDrop < 0.05f);

    // Returning `KNOB 3` to `0%` restores exact original unquantized timing!
    ctrl.onEncoderDelta(ruido::EncoderId::Knob3, -400);
    CHECK(ctrl.hud().keyLoopQuantPct == 0u);
    restartLoopAtZero();
    advanceSec(0.46f);
    CHECK(ctrl.state().keyMod.dubLpfDrop > 0.70f);

    // 10. Audio-OFF `PRESS PLAY` stadium pill (`~1.0 s`) on mod keys (excluded on `SEL` & `MUTE`):
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true); // Stop audio (`!masterRun`)
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    CHECK(!ctrl.state().global.masterRun);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::None);

    // `MUTE 1` (`White 12`) works quietly while stopped without triggering `PRESS PLAY`:
    ctrl.onWhiteKeyGate(12u, true);
    ctrl.onWhiteKeyGate(12u, false);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::None);

    // `SEL` (`KEYBOARD` explorer) inspects keys without triggering `PRESS PLAY`:
    ctrl.onButtonEvent(ruido::ButtonId::Sel, true);
    ctrl.onButtonEvent(ruido::ButtonId::Sel, false);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op4, true);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op4, false);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::None);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);

    // Pressing any mod pad (`OP4`), 2nd `ARP` tap, or `REC` redo while audio is OFF triggers
    // `PRESS PLAY` (`REC` LED rests at 35% dim steady red when Empty & Audio OFF):
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    CHECK(ctrl.hud().arpPageOpen && ctrl.hud().capsuleToast == ruido::CapsuleToastKind::None);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::PressPlay);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, true);
    ctrl.onButtonEvent(ruido::ButtonId::Rec, false);
    ctrl.tick(0.016f, zeroTel);
    CHECK(ctrl.hud().recPageOpen &&
          near(ctrl.leds().buttonLeds[static_cast<size_t>(ruido::ButtonId::Rec)], 0.35f));
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op4, true);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::PressPlay);
    ctrl.tick(0.200f, zeroTel);
    CHECK(ctrl.hud().capsuleAlphaQ8 == 255u);
    ctrl.onBlackKeyEvent(ruido::BlackKeyId::Op4, false);

    // Pressing `PLAY` immediately clears `PRESS PLAY`:
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    CHECK(ctrl.state().global.masterRun);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::None);
    CHECK(ctrl.hud().capsuleAlphaQ8 == 0u);

    // 11. `TAP` key (`Black 9`) stays 0% off in `LIVE MIXER` without external MIDI clock, and
    //     blinks to current tempo across all models whenever external MIDI clock is connected!
    for (int i = 0; i < 16; ++i) { // Wait past any mode-wipe animation
        ctrl.tick(0.025f, zeroTel);
    }
    CHECK(ctrl.hud().keyboardModel == ruido::KeyboardModel::LiveMixer &&
          !ctrl.hud().midiClockSynced);
    CHECK(near(ctrl.leds().blackKeyLeds[ruido::kTapBlackKeyIdx], 0.0f));
    float tapMin = 1.0f;
    float tapMax = 0.0f;
    constexpr float kTick120BpmSec = 60.0f / (120.0f * 24.0f); // ~20.833 ms per 24-PPQN tick
    for (int t = 0; t < 36; ++t) {
        ctrl.onMidiRealtime(0xF8u);
        ctrl.tick(kTick120BpmSec, zeroTel);
        if (ctrl.hud().midiClockSynced) {
            const float v = ctrl.leds().blackKeyLeds[ruido::kTapBlackKeyIdx];
            if (v < tapMin) {
                tapMin = v;
            }
            if (v > tapMax) {
                tapMax = v;
            }
        }
    }
    CHECK(ctrl.hud().midiClockSynced);
    CHECK(tapMax > 0.85f && tapMin < tapMax - 0.35f);
}

void testExternalMidiSynthCcAndThreeKeyboardPadMap() {
    std::printf(
        "[Test 26] External MIDI Synth CC + Program Change & 3-Keyboard Pad Map (CH 16)...\n");
    ruido::EngineTelemetry tel{};
    ruido::RuidoController ctrl;

    // 1. Default Macro Channel = CH 16 (16), Main Channel = OMNI (0), PICKUP, MIDI Out = OFF
    CHECK(ctrl.hud().config.midiChannel == 0u);
    CHECK(ctrl.hud().config.midiKeybedChannel == 16u);
    CHECK(ctrl.hud().config.midiCcMode == ruido::MidiCcMode::Pickup);
    CHECK(!ctrl.hud().config.midiOutEnabled);
    CHECK(ctrl.acceptsMidiKeybedChannel(0x9Fu));
    CHECK(!ctrl.acceptsMidiKeybedChannel(0x90u));
    {
        // Legacy v0.9.5 DeviceSettingsBlob had upper bits == 0 -> decodes CH 16 + PICKUP + MIDI Out
        // OFF
        ruido::DeviceSettingsBlob legacyBlob = ctrl.exportSettings();
        legacyBlob.activeSnapshotSlot &= 0x03u;
        legacyBlob.keyboardModel &= 0x03u;
        const auto* payload = reinterpret_cast<const uint8_t*>(&legacyBlob) + sizeof(uint32_t);
        legacyBlob.crc32 =
            ruido::computeCrc32Bytes(payload, sizeof(ruido::DeviceSettingsBlob) - sizeof(uint32_t));
        ruido::GlobalConfigState decCfg{};
        decCfg.midiKeybedChannel = 0u;
        decCfg.midiCcMode = ruido::MidiCcMode::Jump;
        decCfg.midiOutEnabled = true;
        ruido::GlobalParams decGlob{};
        ruido::KeyboardModel decMod = ruido::KeyboardModel::LiveMixer;
        uint8_t decSlot = 0u;
        CHECK(ruido::decodeDeviceSettings(legacyBlob, decCfg, decGlob, decMod, decSlot));
        CHECK(decCfg.midiKeybedChannel == 16u);
        CHECK(decCfg.midiCcMode == ruido::MidiCcMode::Pickup);
        CHECK(!decCfg.midiOutEnabled);

        // Explicit OFF (0), CH 1..16, PICKUP/JUMP, and MIDI Out OFF/ON round-trip in 16 bytes
        for (uint8_t ch = 0u; ch <= 16u; ++ch) {
            ruido::GlobalConfigState srcCfg{};
            srcCfg.midiKeybedChannel = ch;
            srcCfg.midiCcMode =
                ((ch & 1u) != 0u) ? ruido::MidiCcMode::Jump : ruido::MidiCcMode::Pickup;
            srcCfg.midiOutEnabled = ((ch & 2u) != 0u);
            const ruido::DeviceSettingsBlob enc = ruido::encodeDeviceSettings(
                srcCfg, decGlob, ruido::KeyboardModel::CircuitLab, 2u, 128.0f);
            ruido::GlobalConfigState outCfg{};
            uint8_t outSlot = 0u;
            CHECK(ruido::decodeDeviceSettings(enc, outCfg, decGlob, decMod, outSlot));
            CHECK(decMod == ruido::KeyboardModel::CircuitLab);
            CHECK(outSlot == 2u);
            CHECK(outCfg.midiKeybedChannel == ch);
            CHECK(outCfg.midiCcMode == srcCfg.midiCcMode);
            CHECK(outCfg.midiOutEnabled == srcCfg.midiOutEnabled);
        }
    }

    // Immediate startup MIDI flush does NOT show PRESS PLAY; after >= 1.5 s of idle uptime,
    // pressing an expressive pad on CH 16 while stopped triggers PRESS PLAY capsule toast!
    ctrl.onMidiMessage(0x90u, 0u, 127u); // e.g. startup HUI/flush byte -> suppressed!
    ctrl.onMidiMessage(0x80u, 0u, 0u);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::None);
    for (int i = 0; i < 8; ++i) {
        ctrl.tick(0.200f, tel);
    }
    ctrl.onMidiMessage(0x9Fu, 60u, 100u); // FOLD 1 (Grid A Note 60) while stopped
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::PressPlay);
    ctrl.onMidiMessage(0x8Fu, 60u, 0u);

    // Start audio via CC 63 (PLAY / STOP rising edge >= 64)
    ctrl.onMidiMessage(0xB0u, 63u, 127u);
    ctrl.onMidiMessage(0xB0u, 63u, 0u);
    CHECK(ctrl.state().global.masterRun);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::None);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    for (int i = 0; i < 8; ++i) {
        ctrl.tick(0.050f, tel);
    }

    // 2. Simultaneous Cross-Keyboard Pressure Grid A on CH 16 + Zero OMNI Melodic Collision:
    //    Play CH 1 Note 69 (A4 = 440 Hz CHORD GATE) while simultaneously pressing:
    //      - Note 92 (Row 8 Green: LIVE MIXER FILTER 1, vel 64)
    //      - Note 60 (Row 4 Red: CIRCUIT LAB FOLD 1, vel 96)
    //      - Note 48 (Row 2 Yellow: RHYTHM LAB EUCLID 1, vel 110)
    //      - Note 96 (Row 8 Green: LIVE MIXER LOW PASS, vel 80)
    ctrl.onMidiMessage(0x90u, 69u, 100u); // CH 1 A4 melodic chord gate
    CHECK(near(ctrl.state().midi.voiceFreqHz[0], 440.0f, 0.25f));
    CHECK(ctrl.state().midi.gateHeldMask == 0x0Fu);

    ctrl.onMidiMessage(0x9Fu, 92u, 64u);  // CH 16 LIVE MIXER FILTER 1
    ctrl.onMidiMessage(0x9Fu, 60u, 96u);  // CH 16 CIRCUIT LAB FOLD 1
    ctrl.onMidiMessage(0x9Fu, 48u, 110u); // CH 16 RHYTHM LAB EUCLID 1
    ctrl.onMidiMessage(0x9Fu, 96u, 80u);  // CH 16 LIVE MIXER LOW PASS
    // CH 1 melodic chord pitch stays at 440 Hz (CH 16 notes never leak into MidiNoteEngine!)
    CHECK(near(ctrl.state().midi.voiceFreqHz[0], 440.0f, 0.25f));
    CHECK(ctrl.state().voicePressure[0] > 0.45f);
    CHECK(near(ctrl.state().keyMod.foldDepth[0], 96.0f / 127.0f, 0.01f));
    CHECK(ctrl.state().keyMod.rhythmMode[0] == 3u); // VoiceRhythmMode::Euclid
    CHECK(near(ctrl.state().keyMod.dubLpfDrop, 80.0f / 127.0f, 0.01f));
    CHECK(ctrl.hud().mode == ruido::HudMode::KeyboardPlay);
    CHECK(ctrl.hud().activePunch == ruido::KeyPunchKind::DubLpfDrop);

    // Polyphonic Aftertouch (0xAF) overrides initial velocity smoothly, including AT=0 without
    // dropping gate, then re-squeezing to AT=127!
    ctrl.onMidiMessage(0xAFu, 60u, 0u);
    CHECK(near(ctrl.state().keyMod.foldDepth[0], 0.0f, 0.005f));
    ctrl.onMidiMessage(0xAFu, 60u, 127u);
    CHECK(near(ctrl.state().keyMod.foldDepth[0], 1.0f, 0.005f));

    // Channel Aftertouch (0xDF) updates held pads without Poly AT (Note 96), leaving Poly-AT Note
    // 60 at 1.0!
    ctrl.onMidiMessage(0xDFu, 32u, 0u);
    CHECK(near(ctrl.state().keyMod.dubLpfDrop, 32.0f / 127.0f, 0.01f));
    CHECK(near(ctrl.state().keyMod.foldDepth[0], 1.0f, 0.005f));

    // Holding CH 16 pads across > 32 seconds never triggers the 30 s MIDI silence timeout!
    ctrl.onMidiMessage(0x80u, 69u, 0u);
    for (int i = 0; i < 165; ++i) {
        ctrl.tick(0.200f, tel);
    }
    CHECK(ctrl.hud().midiActivitySeen);
    CHECK(near(ctrl.state().keyMod.foldDepth[0], 1.0f, 0.005f));

    // LATCH via Note 32 captures both active-model (Note 96) and cross-model (Note 60, 48) pads!
    ctrl.onMidiMessage(0x9Fu, 32u, 100u);
    ctrl.onMidiMessage(0x8Fu, 32u, 0u);
    CHECK(ctrl.hud().keyHoldLatched);
    ctrl.onMidiMessage(0x8Fu, 92u, 0u);
    ctrl.onMidiMessage(0x8Fu, 60u, 0u);
    ctrl.onMidiMessage(0x8Fu, 48u, 0u);
    ctrl.onMidiMessage(0x8Fu, 96u, 0u);
    // Hands-off LATCH keeps all 3 keyboards sounding while HUD dissolves back to Clean Scope!
    CHECK(near(ctrl.state().keyMod.foldDepth[0], 1.0f, 0.005f));
    CHECK(ctrl.state().keyMod.rhythmMode[0] == 3u);
    CHECK(ctrl.state().keyMod.dubLpfDrop > 0.20f);
    for (int i = 0; i < 6; ++i) {
        ctrl.tick(0.050f, tel);
    }
    CHECK(ctrl.hud().mode == ruido::HudMode::None);

    // Toggle LATCH off via Note 32 -> clears all latched effects back to 0%
    ctrl.onMidiMessage(0x9Fu, 32u, 100u);
    ctrl.onMidiMessage(0x8Fu, 32u, 0u);
    CHECK(!ctrl.hud().keyHoldLatched);
    CHECK(near(ctrl.state().keyMod.foldDepth[0], 0.0f));
    CHECK(ctrl.state().keyMod.rhythmMode[0] == 0u);
    CHECK(near(ctrl.state().keyMod.dubLpfDrop, 0.0f));

    // 3. Console Switches Notes 24-31 (MUTE 1-4, SOLO 1-4), Note 33 (TAP TEMPO), Notes 80-83
    //    (SCENE 1-4 pressure morph & SAVE interception)
    ctrl.onMidiMessage(0x9Fu, 24u, 100u); // MUTE 1 on
    ctrl.onMidiMessage(0x8Fu, 24u, 0u);
    CHECK((ctrl.state().keyMod.muteMask & 0x01u) != 0u);
    ctrl.onMidiMessage(0x9Fu, 29u, 100u); // SOLO 2 isolates OSC 2 (saves MUTE 1 in preSoloMemory)
    ctrl.onMidiMessage(0x8Fu, 29u, 0u);
    CHECK(ctrl.state().keyMod.muteMask == 0x0Du);
    ctrl.onMidiMessage(0x9Fu, 29u, 100u); // Tap SOLO 2 again -> restores MUTE 1 pre-solo mix!
    ctrl.onMidiMessage(0x8Fu, 29u, 0u);
    CHECK(ctrl.state().keyMod.muteMask == 0x01u);
    ctrl.onMidiMessage(0x9Fu, 24u, 100u); // Unmute OSC 1
    ctrl.onMidiMessage(0x8Fu, 24u, 0u);
    CHECK(ctrl.state().keyMod.muteMask == 0x00u);

    // Note 33 / CC 62 TAP TEMPO at 150 BPM (0.400 s interval = 2 x 0.200 s ticks) requires 4+ taps
    // and displays the centralized `TAP TEMPO` pill without tearing down an open page!
    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    CHECK(ctrl.hud().fxPageOpen);
    const float bpmBeforeMidiTap = ctrl.hud().effectiveClockBpm;
    ctrl.onMidiMessage(0x9Fu, 33u, 100u); // Tap 1
    ctrl.onMidiMessage(0x8Fu, 33u, 0u);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::TapTempo &&
          ctrl.hud().capsuleAlphaQ8 > 0u);
    CHECK(ctrl.hud().mode == ruido::HudMode::MasterTempo && ctrl.hud().fxPageOpen &&
          ctrl.hud().knobBank == ruido::KnobBankMode::VoiceFilter);
    ctrl.tick(0.200f, tel);
    ctrl.tick(0.200f, tel);
    ctrl.onMidiMessage(0xB0u, 62u, 127u); // Tap 2 (Main Channel CC 62) -> must NOT jump BPM yet!
    ctrl.onMidiMessage(0xB0u, 62u, 0u);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::TapTempo);
    CHECK(near(ctrl.hud().effectiveClockBpm, bpmBeforeMidiTap, 0.1f));
    ctrl.onButtonEvent(ruido::ButtonId::Home, true); // Close FX page back to Clean Scope
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    ctrl.tick(0.200f, tel);
    ctrl.tick(0.200f, tel);
    ctrl.onMidiMessage(0x9Fu, 33u, 100u); // Tap 3 -> must NOT jump BPM yet!
    ctrl.onMidiMessage(0x8Fu, 33u, 0u);
    CHECK(near(ctrl.hud().effectiveClockBpm, bpmBeforeMidiTap, 0.1f));
    ctrl.tick(0.200f, tel);
    ctrl.tick(0.200f, tel);
    ctrl.onMidiMessage(0x9Fu, 33u, 100u); // Tap 4 -> commits 150 BPM!
    ctrl.onMidiMessage(0x8Fu, 33u, 0u);
    CHECK(near(ctrl.hud().effectiveClockBpm, 150.0f, 1.0f));
    ctrl.tick(0.200f, tel);
    ctrl.tick(0.200f, tel);
    ctrl.onMidiMessage(0x9Fu, 33u, 100u); // Tap 5 -> continues refining 150 BPM!
    ctrl.onMidiMessage(0x8Fu, 33u, 0u);
    CHECK(near(ctrl.hud().effectiveClockBpm, 150.0f, 1.0f));

    // Notes 56..59 (Grid A White Scenes) recall Scene 2 and intercept SAVE arm to store Scene 4!
    ctrl.onMidiMessage(0x9Fu, 57u, 100u);
    ctrl.onMidiMessage(0x8Fu, 57u, 0u);
    for (int i = 0; i < 15; ++i) {
        ctrl.tick(0.050f, tel);
    }
    CHECK(ctrl.snapshots().activeSlot() == 1u);

    // 4. Complete Synth MIDI CC + Program Change Map in explicit JUMP mode (active in CLOCK ONLY!)
    //    (Default PICKUP soft-takeover is verified in detail in Test 27.)
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, true);
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, false);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 16);   // Row 4: MIDI (`CONFIG >`)
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 4); // Enter MIDI CONFIG
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 16);   // Submenu Row 4: CC Mode
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 4); // PICKUP -> JUMP
    CHECK(ctrl.hud().config.midiCcMode == ruido::MidiCcMode::Jump);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);

    // Switch SEQ to CLOCK ONLY to prove Synth CCs, CC 70-74, and CH 16 Keybed all remain active!
    ctrl.onButtonEvent(ruido::ButtonId::Seq, true);
    ctrl.onButtonEvent(ruido::ButtonId::Seq, false);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 40); // Clamped at CLOCK ONLY (5)
    CHECK(ctrl.hud().config.midiNoteMode == ruido::MidiNoteMode::ClockOnly);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    for (int i = 0; i < 6; ++i) {
        ctrl.tick(0.050f, tel);
    }

    // Coarse Pitch (CC 16 = 69 -> 440.0 Hz) + Fine Detune (CC 20: 0 -> -100c, 127 -> +100c, 64 ->
    // 0c) + seamless handoff after physical KNOB 1 turn!
    ctrl.onMidiMessage(0xB0u, 16u, 69u);
    CHECK(near(ctrl.state().voices[0].frequencyHz, 440.0f, 0.25f));
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceFrequency);
    ctrl.onMidiMessage(0xB0u, 20u, 0u); // -1 semitone (G#4 = 415.30 Hz)
    CHECK(near(ctrl.state().voices[0].frequencyHz, 415.30f, 0.4f));
    ctrl.onMidiMessage(0xB0u, 20u, 127u); // +1 semitone (A#4 = 466.16 Hz)
    CHECK(near(ctrl.state().voices[0].frequencyHz, 466.16f, 0.5f));
    ctrl.onMidiMessage(0xB0u, 20u, 64u); // Center 64 -> exact 440.0 Hz
    CHECK(near(ctrl.state().voices[0].frequencyHz, 440.0f, 0.25f));
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, -16); // Physical KNOB 1 steps down to 380/360 Hz
    const float panelHz = ctrl.state().voices[0].frequencyHz;
    CHECK(panelHz < 400.0f);
    ctrl.onMidiMessage(0xB0u, 20u, 64u); // Re-anchors cleanly around panelHz without jumping!
    CHECK(near(ctrl.state().voices[0].frequencyHz, panelHz, 0.05f));

    // Level & Overdrive (CC 12..15): 0 mutes, > 0 unmutes even from latched console mute!
    ctrl.onMidiMessage(0xB0u, 75u, 127u); // CC 75 MUTE 1 momentary press latches mute in LATCHING
    ctrl.onMidiMessage(0xB0u, 75u, 0u);
    CHECK((ctrl.state().keyMod.muteMask & 0x01u) != 0u);
    ctrl.onMidiMessage(0xB0u, 12u, 127u); // CC 12 Level 1 -> 100% overdrive & unmutes!
    CHECK((ctrl.state().keyMod.muteMask & 0x01u) == 0u);
    CHECK(!ctrl.state().voices[0].muted);
    CHECK(near(ctrl.state().voices[0].amplitude, 1.0f));
    ctrl.onMidiMessage(0xB0u, 12u, 0u);
    CHECK(ctrl.state().voices[0].muted && near(ctrl.state().voices[0].amplitude, 0.0f));
    ctrl.onMidiMessage(0xB0u, 12u, 89u); // ~70% Clean VCA knee
    CHECK(!ctrl.state().voices[0].muted && near(ctrl.state().voices[0].amplitude, 89.0f / 127.0f));

    // Collision-safe Duty (CC 24..27), Pan (CC 28..31), Drift (CC 33..36), Dual Filters (CC
    // 39..54), LFO A (CC 102..117), CH 16 LFO B (CC 102..117), Coupling (CC 70), and CC 73 Global
    // HPF overlay:
    ctrl.onMidiMessage(0xB0u, 25u, 64u);
    CHECK(near(ctrl.state().voices[1].pulseWidth, 0.50f));
    ctrl.onMidiMessage(0xB0u, 25u, 127u);
    CHECK(near(ctrl.state().voices[1].pulseWidth, ruido::kPulseWidthMax));
    ctrl.onMidiMessage(0xB0u, 29u, 0u);
    CHECK(near(ctrl.state().voices[1].pan, -1.0f));
    ctrl.onMidiMessage(0xB0u, 29u, 64u);
    CHECK(near(ctrl.state().voices[1].pan, 0.0f));

    ctrl.onMidiMessage(0xB0u, 41u, 64u);  // OSC 3 HPF Cutoff (CC 39 + 2)
    ctrl.onMidiMessage(0xB0u, 45u, 127u); // OSC 3 HPF Res = 1.0 (CC 43 + 2)
    ctrl.onMidiMessage(0xB0u, 49u, 32u);  // OSC 3 LPF Cutoff (CC 47 + 2)
    ctrl.onMidiMessage(0xB0u, 53u, 64u);  // OSC 3 LPF Res (CC 51 + 2)
    CHECK(ctrl.hud().fxVoiceFocus == 2u);
    CHECK(ctrl.state().voices[2].hpCutoffHz > 100.0f &&
          ctrl.state().voices[2].hpCutoffHz < 1000.0f);
    CHECK(near(ctrl.state().voices[2].hpResonance, 1.0f));
    CHECK(ctrl.state().voices[2].lpCutoffHz > 15.0f && ctrl.state().voices[2].lpCutoffHz < 100.0f);
    CHECK(near(ctrl.state().voices[2].lpResonance, 64.0f / 127.0f, 0.01f));

    ctrl.onMidiMessage(0xB0u, 105u, 127u); // LFO A4 Rate (CC 102 + 3) -> 2000 Hz
    ctrl.onMidiMessage(0xB0u, 109u, 127u); // LFO A4 Depth (CC 106 + 3) -> 1.0
    ctrl.onMidiMessage(0xB0u, 113u, 64u);  // LFO A4 Shape (CC 110 + 3) -> ~0.504
    CHECK(ctrl.hud().lfoVoiceFocus == 6u);
    CHECK(near(ctrl.state().voices[3].lfoRateHz, ruido::kLfoFreqMaxHz));
    CHECK(near(ctrl.state().voices[3].lfoDepth, 1.0f));
    CHECK(near(ctrl.state().voices[3].lfoShape, 64.0f / 127.0f, 0.01f));

    // Standard General MIDI, Pedal, Bank Select, Data Entry LSB, FX Send & RPN/NRPN CCs cause ZERO
    // unwanted mute/solo/scene/patch collisions in OMNI!
    const uint8_t preSlot = ctrl.snapshots().activeSlot();
    const uint8_t preMute = ctrl.state().keyMod.muteMask;
    const float preHpRes1 = ctrl.state().voices[0].hpResonance;
    const float preDrift3 = ctrl.state().voices[2].drift;
    const float preCoupling = ctrl.state().global.circuitCoupling;
    for (uint8_t hazardCc :
         {0u,  2u,  4u,  5u,  6u,  7u,  8u,  10u, 11u, 32u, 38u, 65u, 66u,  67u,
          68u, 69u, 88u, 91u, 92u, 93u, 94u, 95u, 96u, 97u, 98u, 99u, 100u, 101u}) {
        ctrl.onMidiMessage(0xB0u, hazardCc, 127u);
        ctrl.onMidiMessage(0xB0u, hazardCc, 0u);
    }
    CHECK(ctrl.snapshots().activeSlot() == preSlot);
    CHECK(ctrl.state().keyMod.muteMask == preMute);
    CHECK(near(ctrl.state().voices[0].hpResonance, preHpRes1));
    CHECK(near(ctrl.state().voices[2].drift, preDrift3));
    CHECK(near(ctrl.state().global.circuitCoupling, preCoupling));

    // Secondary LFO B1..B4 mirrors CC 102..117 on Macro Channel (CH 16 = 0xBF)!
    ctrl.onMidiMessage(0xBFu, 103u, 0u);   // LFO B2 Rate -> 0.01 Hz
    ctrl.onMidiMessage(0xBFu, 107u, 100u); // LFO B2 Depth
    ctrl.onMidiMessage(0xBFu, 111u, 127u); // LFO B2 Shape -> 1.0 (DRIFT)
    ctrl.onMidiMessage(0xBFu, 115u, 127u); // LFO B2 Target -> A4 Depth
    CHECK(ctrl.hud().lfoVoiceFocus == 3u);
    CHECK(near(ctrl.state().voices[1].lfoBRateHz, ruido::kLfoFreqMinHz));
    CHECK(near(ctrl.state().voices[1].lfoBDepth, 100.0f / 127.0f, 0.01f));
    CHECK(near(ctrl.state().voices[1].lfoBShape, 1.0f));

    ctrl.onMidiMessage(0xB0u, 33u, 127u); // OSC 1 Drift (CC 33) -> 100%
    ctrl.onMidiMessage(0xB0u, 70u, 127u); // Stored Rail Coupling (CC 70) -> 100%
    ctrl.onMidiMessage(0xB0u, 73u, 127u); // Global HPF overlay -> 100% (even in CLOCK ONLY!)
    CHECK(near(ctrl.state().voices[0].drift, 1.0f));
    CHECK(near(ctrl.state().global.circuitCoupling, 1.0f));
    CHECK(near(ctrl.state().midi.ccHighPassSweep, 1.0f));

    // Save edited patch into Scene 4 via physical SAVE + CH 16 Note 59 (Grid A SCENE 4 pad)!
    ctrl.onButtonEvent(ruido::ButtonId::Save, true);
    ctrl.onButtonEvent(ruido::ButtonId::Save, false);
    CHECK(ctrl.hud().saveArmed);
    ctrl.onMidiMessage(0x9Fu, 59u, 100u);
    ctrl.onMidiMessage(0x8Fu, 59u, 0u);
    CHECK(!ctrl.hud().saveArmed);
    CHECK(ctrl.snapshots().activeSlot() == 3u && !ctrl.hud().snapshotDirty);

    // Program Change (0xC0 0..3) & CC 83..86 Scene Recall & CC 87 360-deg Scene Morph
    ctrl.onMidiMessage(0xC0u, 0u, 0u); // Program Change 0 -> Scene 1
    for (int i = 0; i < 15; ++i) {
        ctrl.tick(0.050f, tel);
    }
    CHECK(ctrl.snapshots().activeSlot() == 0u && !ctrl.hud().snapshotDirty);

    // Unified Main-Channel Console Switches (CC 90 SHIFT, CC 75..78 MUTE, CC 79..82 SOLO, CC 59/60
    // Clear Mutes/Solos) + CH 16 CC 1 isolation (Midi Fighter Twister Bank 2 telemetry never leaks
    // into OMNI CC 1 Mod Wheel!):
    ctrl.onMidiMessage(0xBFu, 1u, 127u); // MFT Bank 2 CH 16 CC 1 -> exclusively consumed on CH 16!
    CHECK(near(ctrl.state().midi.voiceFilterMod[0], 0.0f));
    ctrl.onMidiMessage(0xB0u, 90u, 127u); // Main Ch CC 90 = SHIFT Hold
    CHECK(ctrl.hud().midiShiftHeld);
    ctrl.onMidiMessage(0xB0u, 75u, 127u); // SHIFT + CC 75 (MUTE 1) -> latches SOLO 1!
    ctrl.onMidiMessage(0xB0u, 75u, 0u);
    ctrl.onMidiMessage(0xB0u, 90u, 0u); // Release SHIFT Hold
    CHECK(!ctrl.hud().midiShiftHeld);
    CHECK(ctrl.state().keyMod.muteMask == 0x0Eu && !ctrl.hud().snapshotDirty);
    ctrl.onMidiMessage(0xB0u, 60u, 127u); // CC 60 (Clear All Solos)
    ctrl.onMidiMessage(0xB0u, 60u, 0u);
    CHECK(ctrl.state().keyMod.muteMask == 0x00u && !ctrl.hud().snapshotDirty);
    ctrl.onMidiMessage(0xB0u, 79u, 127u); // CC 79 (SOLO 1) momentary tap 1 -> SOLO 1 ON
    ctrl.onMidiMessage(0xB0u, 79u, 0u);
    CHECK(ctrl.state().keyMod.muteMask == 0x0Eu && !ctrl.hud().snapshotDirty);
    ctrl.onMidiMessage(0xB0u, 79u, 127u); // CC 79 (SOLO 1) momentary tap 2 -> SOLO 1 OFF
    ctrl.onMidiMessage(0xB0u, 79u, 0u);
    CHECK(ctrl.state().keyMod.muteMask == 0x00u && !ctrl.hud().snapshotDirty);
    ctrl.onMidiMessage(0xB0u, 76u, 127u); // CC 76 (MUTE 2) -> MUTE 2 ON
    ctrl.onMidiMessage(0xB0u, 76u, 0u);
    CHECK(ctrl.state().keyMod.muteMask == 0x02u);
    ctrl.onMidiMessage(0xB0u, 59u, 127u); // CC 59 (Clear All Mutes) -> clears!
    ctrl.onMidiMessage(0xB0u, 59u, 0u);
    CHECK(ctrl.state().keyMod.muteMask == 0x00u && !ctrl.hud().snapshotDirty);

    // CC 87 360-deg Scene Morph hits pure nodes at 0 (S1), 32 (S2), 64 (S3), 96 (S4), 127 (S1)
    // and smoothly blends in between!
    ctrl.onMidiMessage(0xB0u, 87u, 16u); // Midpoint S1 <-> S2
    CHECK(ctrl.hud().snapshotDirty);
    CHECK(ctrl.snapshots().slotWeights()[0] > 0.25f && ctrl.snapshots().slotWeights()[1] > 0.25f);
    ctrl.onMidiMessage(0xB0u, 87u, 32u); // Pure Scene 2 plateau
    CHECK(ctrl.snapshots().activeSlot() == 1u && !ctrl.hud().snapshotDirty);
    ctrl.onMidiMessage(0xB0u, 87u, 64u); // Pure Scene 3 plateau
    CHECK(ctrl.snapshots().activeSlot() == 2u && !ctrl.hud().snapshotDirty);
    ctrl.onMidiMessage(0xB0u, 87u, 96u); // Pure Scene 4 plateau (our saved Coupling = 1.0!)
    CHECK(ctrl.snapshots().activeSlot() == 3u && !ctrl.hud().snapshotDirty);
    CHECK(near(ctrl.state().global.circuitCoupling, 1.0f, 0.01f));
    ctrl.onMidiMessage(0xB0u, 87u, 127u); // Wraps 4 -> 1 back to Pure Scene 1!
    CHECK(ctrl.snapshots().activeSlot() == 0u && !ctrl.hud().snapshotDirty);

    // Setting Macro Channel = OFF (0) allows CH 16 notes to play melodic CHORD GATE
    ctrl.onButtonEvent(ruido::ButtonId::Seq, true);
    ctrl.onButtonEvent(ruido::ButtonId::Seq, false);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, -40); // Back to CHORD GATE
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, true);
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, false);
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 4);   // Enter MIDI CONFIG (cursor at 4)
    ctrl.onEncoderDelta(ruido::EncoderId::Select, -12);    // Submenu Row 4 -> Row 1: Macro Channel
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, -64); // OFF (0)
    CHECK(ctrl.hud().config.midiKeybedChannel == 0u);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    ctrl.onMidiMessage(0x9Fu, 57u, 100u); // CH 16 A3 = 220 Hz now routes to melodic CHORD GATE!
    CHECK(near(ctrl.state().midi.voiceFreqHz[0], 220.0f, 0.25f));
    CHECK(near(ctrl.state().keyMod.foldDepth[0], 0.0f));
    ctrl.onMidiMessage(0x8Fu, 57u, 0u);

    // Stopping PLAY/STOP does NOT show PRESS PLAY on its own (or on ongoing <1.5 s background
    // notes / HUI pings); only after >= 1.5 s of stopped note silence does a fresh Note On pop up
    // PRESS PLAY once, and pressing PLAY/STOP immediately clears it!
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    CHECK(!ctrl.state().global.masterRun);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::None);
    ctrl.onMidiMessage(0x90u, 60u, 80u); // Immediate note right after STOP -> suppressed!
    ctrl.onMidiMessage(0x80u, 60u, 0u);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::None);
    for (int i = 0; i < 8; ++i) {
        ctrl.tick(0.200f, tel); // 1.6 s of true stopped note silence -> arms prompt
    }
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::None);
    ctrl.onMidiMessage(0x90u, 60u, 80u);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::PressPlay);
    CHECK(ctrl.hud().capsuleAlphaQ8 > 0u);
    ctrl.onMidiMessage(0x80u, 60u, 0u);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    CHECK(ctrl.state().global.masterRun);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::None);
}

// -----------------------------------------------------------------------------
// Test 27: Standard Synth MIDI Out (OFF / ON), Zero Incoming Echo, Default PICKUP & 2.2s Peek
// -----------------------------------------------------------------------------
void testTwoWayMidiControllerSync() {
    std::printf(
        "Test 27: Standard Synth MIDI Out (OFF/ON), zero incoming echo, PICKUP & 2.2s peek\n");
    ruido::RuidoController ctrl;
    ruido::EngineTelemetry tel{};

    uint32_t totalNoteOutCount = 0u;
    std::array<uint8_t, 128> echoedCcs{};
    std::array<uint8_t, 128> echoedCh16Ccs{};
    std::array<uint32_t, 128> ccEchoCounts{};
    echoedCcs.fill(0xFFu);
    echoedCh16Ccs.fill(0xFFu);
    ccEchoCounts.fill(0u);

    uint32_t lastDrainMsgCount = 0u;
    const auto stepAndDrain = [&](float dtSec) {
        ctrl.tick(dtSec, tel);
        lastDrainMsgCount = 0u;
        while (const uint32_t pk = ctrl.popMidiOutPacked()) {
            ++lastDrainMsgCount;
            CHECK(((pk >> 24u) & 0xFFu) == 0u); // Pure 3-byte MIDI 1.0
            const uint8_t st = static_cast<uint8_t>((pk >> 16u) & 0xFFu);
            const uint8_t d1 = static_cast<uint8_t>((pk >> 8u) & 0x7Fu);
            const uint8_t d2 = static_cast<uint8_t>(pk & 0x7Fu);
            const uint8_t hi = static_cast<uint8_t>(st & 0xF0u);
            const uint8_t ch = static_cast<uint8_t>(st & 0x0Fu);
            if (hi == 0x90u || hi == 0x80u) {
                ++totalNoteOutCount;
            } else if (hi == 0xB0u && ch == 0u) {
                CHECK(d1 != 121u); // Inbound-only CC 121 is never transmitted!
                CHECK(ruido::findMidiConsoleSwitchByCc(d1) < 0); // Zero switch LED CC traffic!
                echoedCcs[d1] = d2;
                ++ccEchoCounts[d1];
            } else if (hi == 0xB0u && ch == 15u) {
                CHECK(d1 >= 102u && d1 <= 117u); // Strictly LFO B patch CCs on Keybed Channel!
                echoedCh16Ccs[d1] = d2;
            }
        }
    };

    // 1. Cold boot defaults to MIDI Out = OFF + Soft-Takeover PICKUP: zero outbound bytes!
    stepAndDrain(0.016f);
    CHECK(!ctrl.state().global.masterRun);
    CHECK(ctrl.hud().config.midiCcMode == ruido::MidiCcMode::Pickup);
    CHECK(!ctrl.hud().config.midiOutEnabled);
    CHECK(lastDrainMsgCount == 0u);

    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    stepAndDrain(0.200f);
    CHECK(ctrl.state().global.masterRun);
    CHECK(lastDrainMsgCount == 0u); // Still 0 bytes while MIDI Out = OFF!

    // Enable GLOBAL CONFIG -> MIDI -> MIDI Out = ON + verify modal peek block while open!
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, true);
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, false);
    CHECK(ctrl.hud().configPageOpen);
    ctrl.onMidiMessage(0xB0u, 12u, 10u); // Uncaught & blocked from waking peek while CONFIG open!
    stepAndDrain(0.016f);
    CHECK(ctrl.hud().configPageOpen && ctrl.hud().mode == ruido::HudMode::GlobalConfig);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 16);   // Row 4: MIDI (`CONFIG >`)
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 4); // Enter MIDI CONFIG
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 20);   // Submenu Row 5: MIDI Out
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 4); // OFF -> ON
    CHECK(ctrl.hud().config.midiOutEnabled);
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, true);
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, false); // Step back to GLOBAL CONFIG
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, true);
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, false); // Close GLOBAL CONFIG
    stepAndDrain(0.050f);

    // Industry-standard silent prime: enabling MIDI Out emits ZERO unsolicited boot/enable dump,
    // ZERO CH 16 Note Ons, and ZERO TAP beat-flash traffic!
    CHECK(lastDrainMsgCount == 0u);
    for (int b = 0; b < 12; ++b) {
        stepAndDrain(0.050f);
        CHECK(lastDrainMsgCount == 0u);
    }
    CHECK(totalNoteOutCount == 0u);

    // Turning physical FM-1 ALGORITHM encoder transmits CC 70, and FM-1 LFO B1 encoder transmits
    // CH 16 CC 106 (LFO B1 Depth)!
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 16);
    stepAndDrain(0.016f);
    CHECK(ccEchoCounts[70] >= 1u &&
          echoedCcs[70] == ruido::encodeMidiUnit7(ctrl.state().global.circuitCoupling));

    ctrl.onButtonEvent(ruido::ButtonId::Lfo, true);
    ctrl.onButtonEvent(ruido::ButtonId::Lfo, false);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 4); // LFO B OSC 1
    ctrl.onEncoderDelta(ruido::EncoderId::Knob4, 24); // LFO B1 Depth
    stepAndDrain(0.016f);
    CHECK(echoedCh16Ccs[106] == ruido::encodeMidiUnit7(ctrl.state().voices[0].lfoBDepth));
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    ctrl.onMidiMessage(0xC0u, 0u, 0u); // Restore clean Scene 1 (with zero outbound echo!)
    stepAndDrain(0.016f);
    CHECK(lastDrainMsgCount == 0u && !ctrl.hud().snapshotDirty);

    // 2. Default PICKUP Soft-Takeover + Clean 2.2s Screen Peek & Return:
    //    Latch FX page open on OSC 3; send uncaught CC 12 far from Scene 1's live LEVEL 1 ->
    //    wakes 2.2s EDIT LEVELS peek & spotlights OSC 1 WITHOUT jumping amplitude or dirtying!
    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    CHECK(ctrl.hud().fxPageOpen && ctrl.hud().fxVoiceFocus == 2u);

    const float initAmp1 = ctrl.state().voices[0].amplitude;
    const uint8_t tgtAmp1 = ruido::encodeMidiUnit7(initAmp1);
    const uint8_t farVal = (tgtAmp1 > 40u) ? 4u : 123u;
    const uint8_t crossVal = (tgtAmp1 > 40u) ? 123u : 4u;
    ctrl.onMidiMessage(0xB0u, 12u, farVal); // Uncaught!
    stepAndDrain(0.016f);
    CHECK(near(ctrl.state().voices[0].amplitude, initAmp1)); // Zero jump!
    CHECK(!ctrl.hud().snapshotDirty);
    CHECK(ruido::HudAmpGraph::isLevelViewActive(ctrl.hud()));
    CHECK(ruido::effectiveFocusedColumnMask(ctrl.hud()) == 0x01u);

    // Sweep across live target -> catches seamlessly and tracks 1:1!
    ctrl.onMidiMessage(0xB0u, 12u, crossVal);
    ctrl.onMidiMessage(0xB0u, 12u, 100u);
    ctrl.onMidiMessage(0xB0u, 14u, 0u);
    ctrl.onMidiMessage(0xB0u, 14u, 127u);
    ctrl.onMidiMessage(0xB0u, 14u, 110u);
    stepAndDrain(0.016f);
    CHECK(near(ctrl.state().voices[0].amplitude, 100.0f / 127.0f, 0.01f));
    CHECK(near(ctrl.state().voices[2].amplitude, 110.0f / 127.0f, 0.01f));
    CHECK(ruido::HudAmpGraph::isLevelViewActive(ctrl.hud()));
    CHECK(ruido::effectiveFocusedColumnMask(ctrl.hud()) == 0x05u);

    // Still peeking at 1.6 s (< 2.2 s), then restores FX (OSC 3) after 2.35 s!
    for (int i = 0; i < 16; ++i) {
        stepAndDrain(0.100f);
    }
    CHECK(ruido::HudAmpGraph::isLevelViewActive(ctrl.hud()));
    for (int i = 0; i < 8; ++i) {
        stepAndDrain(0.100f);
    }
    CHECK(ctrl.hud().fxPageOpen && ctrl.hud().fxVoiceFocus == 2u);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceFilter);

    // Recalling Scene 1 uncatches CC 12; +/-2 endless-encoder proximity catches immediately!
    ctrl.onMidiMessage(0xC0u, 0u, 0u);
    for (int i = 0; i < 15; ++i) {
        stepAndDrain(0.050f);
    }
    const float s1Amp = ctrl.state().voices[0].amplitude;
    const uint8_t s1Tgt = ruido::encodeMidiUnit7(s1Amp);
    ctrl.onMidiMessage(0xB0u, 12u, (s1Tgt > 40u) ? 3u : 124u); // Uncaught again -> no jump!
    CHECK(near(ctrl.state().voices[0].amplitude, s1Amp));
    const uint8_t nearVal = static_cast<uint8_t>((s1Tgt >= 2u) ? (s1Tgt - 1u) : (s1Tgt + 1u));
    ctrl.onMidiMessage(0xB0u, 12u, nearVal); // Within +/-2 -> immediate catch!
    CHECK(near(ctrl.state().voices[0].amplitude, static_cast<float>(nearVal) / 127.0f, 0.01f));

    // Master HPF overlay (CC 73 starts at target 0 -> CC 73=2 catches immediately) peeks
    // GlobalFilter curve over open FX page with zero outbound echo!
    ctrl.onMidiMessage(0xB0u, 73u, 2u);
    ctrl.onMidiMessage(0xB0u, 73u, 96u);
    stepAndDrain(0.016f);
    CHECK(lastDrainMsgCount == 0u);
    CHECK(ctrl.hud().mode == ruido::HudMode::KeyboardPlay);
    CHECK(ctrl.hud().activePunch == ruido::KeyPunchKind::HighPass);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::GlobalFilter);
    for (int i = 0; i < 24; ++i) {
        stepAndDrain(0.100f);
    }
    CHECK(ctrl.hud().fxPageOpen && ctrl.hud().mode == ruido::HudMode::VoiceFilter);

    // Main-Channel CC 119 smoothly morph-resets overlays over 0.65 s (zero jarring jump!)
    // and uncatches overlay CCs immediately!
    const float preResetHpf = ctrl.state().midi.ccHighPassSweep;
    CHECK(preResetHpf > 0.70f);
    ctrl.onMidiMessage(0xB0u, 119u, 127u);
    ctrl.onMidiMessage(0xB0u, 119u, 0u);
    stepAndDrain(0.016f);
    CHECK(ctrl.state().midi.ccHighPassSweep > preResetHpf * 0.90f);
    ctrl.onMidiMessage(0xB0u, 73u, 20u); // Uncaught away from live target -> zero jump!
    CHECK(ctrl.state().midi.ccHighPassSweep > preResetHpf * 0.90f);
    for (int i = 0; i < 6; ++i) {
        stepAndDrain(0.050f);
    }
    const float midResetHpf = ctrl.state().midi.ccHighPassSweep;
    CHECK(midResetHpf > 0.10f && midResetHpf < preResetHpf * 0.85f);
    for (int i = 0; i < 10; ++i) {
        stepAndDrain(0.050f);
    }
    CHECK(near(ctrl.state().midi.ccHighPassSweep, 0.0f));
    ctrl.onMidiMessage(0xB0u, 73u, 110u); // Still uncaught at 0 -> zero jump!
    CHECK(near(ctrl.state().midi.ccHighPassSweep, 0.0f));
    for (int i = 0; i < 25; ++i) {
        stepAndDrain(0.100f);
    }
    CHECK(ctrl.hud().fxPageOpen);

    // 3. CH 16 Grid A Pad Performance emits zero stray Note Ons to DAWs:
    ctrl.onMidiMessage(0x9Fu, 92u, 126u);
    stepAndDrain(0.016f);
    ctrl.onMidiMessage(0x8Fu, 92u, 0u);
    stepAndDrain(0.016f);
    CHECK(totalNoteOutCount == 0u && lastDrainMsgCount == 0u);

    // Enable JUMP mode to verify ARP tweak-and-exit, zero incoming-MIDI echo & ±4 OCTAVE 2 (CC 56)
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, true);
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, false);
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 4); // Enter MIDI CONFIG (midiConfigCursor = 5)
    ctrl.onEncoderDelta(ruido::EncoderId::Select, -4);   // Submenu Row 4: CC Mode
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 4); // JUMP
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    stepAndDrain(0.016f);

    // ARP roll on FM-1 panel transmits new patch CCs; external synth CC closes ARP with undo kept!
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, true);
    ctrl.onButtonEvent(ruido::ButtonId::Arp, false);
    stepAndDrain(0.016f);
    CHECK(ctrl.hud().arpPageOpen && ctrl.hud().arpRollNum == 1u);
    CHECK(lastDrainMsgCount > 10u);      // FM-1 ARP roll transmits changed patch CCs!
    ctrl.onMidiMessage(0xB0u, 47u, 80u); // External LPF 1 (CC 47) tweak -> zero echo!
    stepAndDrain(0.016f);
    CHECK(lastDrainMsgCount == 0u);
    CHECK(!ctrl.hud().arpPageOpen && ctrl.hud().arpUndoCount >= 1u);
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceFilter);

    // External MUTE 1 (Note 24 / CC 75), LEVEL 1 (CC 12), SOLO 1 (CC 79), and Scene switches
    // execute cleanly with zero outbound switch/patch echo (immune to MIDI feedback loops!):
    ctrl.onMidiMessage(0x9Fu, 24u, 127u);
    ctrl.onMidiMessage(0x8Fu, 24u, 0u);
    stepAndDrain(0.016f);
    CHECK(ctrl.hud().mode == ruido::HudMode::KeyboardPlay);
    CHECK(ctrl.hud().activePunch == ruido::KeyPunchKind::VoiceCut);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::Amplitude);
    CHECK(ruido::HudAmpGraph::isLevelViewActive(ctrl.hud()));
    CHECK(ctrl.hud().activePunchValue > 0.5f);
    CHECK(lastDrainMsgCount == 0u);

    ctrl.onMidiMessage(0xB0u, 12u, 100u);
    stepAndDrain(0.016f);
    CHECK((ctrl.state().keyMod.muteMask & 0x01u) == 0u);
    CHECK(lastDrainMsgCount == 0u);

    ctrl.onMidiMessage(0xB0u, 79u, 127u); // Latch SOLO 1
    ctrl.onMidiMessage(0xB0u, 79u, 0u);
    stepAndDrain(0.016f);
    CHECK(ctrl.hud().activePunch == ruido::KeyPunchKind::SpotlightSolo &&
          ctrl.hud().knobBank == ruido::KnobBankMode::Amplitude &&
          ruido::HudAmpGraph::isLevelViewActive(ctrl.hud()) && ctrl.hud().activePunchValue > 0.5f);
    CHECK(lastDrainMsgCount == 0u);
    ctrl.onMidiMessage(0xB0u, 60u, 127u); // Clear All Solos
    ctrl.onMidiMessage(0xB0u, 60u, 0u);
    stepAndDrain(0.016f);
    CHECK(ctrl.state().keyMod.muteMask == 0u && lastDrainMsgCount == 0u);

    // External CC 87 Scene Morph & Program Change do NOT bounce 62 CCs back out, whereas physical
    // FM-1 PRESETS encoder morph DOES transmit changed patch CCs + CC 87!
    ctrl.onMidiMessage(0xB0u, 87u, 32u); // External fader morph to Scene 2
    stepAndDrain(0.016f);
    CHECK(ctrl.snapshots().activeSlot() == 1u && lastDrainMsgCount == 0u);
    ctrl.onMidiMessage(0xC0u, 0u, 0u); // External PC 0 -> Scene 1
    stepAndDrain(0.016f);
    CHECK(ctrl.snapshots().activeSlot() == 0u && lastDrainMsgCount == 0u);
    const uint32_t prevMorphEcho = ccEchoCounts[87];
    ctrl.onEncoderDelta(ruido::EncoderId::Presets, 16); // Local FM-1 PRESETS turn -> transmits!
    stepAndDrain(0.016f);
    CHECK(ccEchoCounts[87] > prevMorphEcho && lastDrainMsgCount > 5u);

    // Physical FM-1 KNOB 1 turn transmits CC 16/20/55, while incoming CC 48/17/56 never echoes
    // (including zero cross-echo across Coarse/Fine/Octave CCs!):
    const uint32_t prevCoarseEcho = ccEchoCounts[16];
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    ctrl.onButtonEvent(ruido::ButtonId::OctPlus, true);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, -120);
    ctrl.onButtonEvent(ruido::ButtonId::OctPlus, false);
    stepAndDrain(0.016f);
    CHECK(ctrl.state().voices[0].frequencyHz < 20.0f);
    CHECK(ccEchoCounts[16] > prevCoarseEcho);

    const uint32_t prevLpf2Echo = ccEchoCounts[48];
    ctrl.onMidiMessage(0xB0u, 48u, 12u);
    stepAndDrain(0.016f);
    ctrl.onMidiMessage(0xB0u, 48u, 64u);
    stepAndDrain(0.016f);
    ctrl.onMidiMessage(0xB0u, 48u, 120u);
    stepAndDrain(0.016f);
    CHECK(ccEchoCounts[48] == prevLpf2Echo);

    // LFO A TARGET 2 (CC 115) & Fixed-Center OCTAVE 2 (CC 56, JUMP mode active here):
    const uint32_t prevPitch2Echo = ccEchoCounts[17] + ccEchoCounts[21] + ccEchoCounts[56];
    ctrl.onMidiMessage(0xB0u, 115u, 127u); // Target 7 = Pan
    stepAndDrain(0.016f);
    CHECK(ctrl.state().voices[1].lfoTarget == ruido::LfoTarget::Pan);

    ctrl.onMidiMessage(0xB0u, 17u, 45u); // Set OSC 2 to A2 (110 Hz, octave -2)
    CHECK(near(ctrl.state().voices[1].frequencyHz, 110.0f, 1.0e-2f));
    ctrl.onMidiMessage(0xB0u, 56u, 64u); // Center Detent (64) -> center octave A4 (440 Hz)!
    stepAndDrain(0.016f);
    CHECK(near(ctrl.state().voices[1].frequencyHz, 440.0f, 1.0e-2f));
    ctrl.onMidiMessage(0xB0u, 56u, 0u); // -4 Oct -> A0 (27.5 Hz)
    stepAndDrain(0.016f);
    CHECK(near(ctrl.state().voices[1].frequencyHz, 27.5f, 1.0e-2f));
    ctrl.onMidiMessage(0xB0u, 56u, 127u); // +4 Oct -> A8 (7040 Hz)
    stepAndDrain(0.016f);
    CHECK(near(ctrl.state().voices[1].frequencyHz, 7040.0f, 5.0e-1f));
    ctrl.onMidiMessage(0xB0u, 56u, 64u); // Back to Center Detent (64) -> ALWAYS 440 Hz center!
    stepAndDrain(0.016f);
    CHECK(near(ctrl.state().voices[1].frequencyHz, 440.0f, 1.0e-2f));
    CHECK((ccEchoCounts[17] + ccEchoCounts[21] + ccEchoCounts[56]) == prevPitch2Echo);

    // CH 16 Macro CCs (`RISE / SIREN 3 = CC 86`) & `PLAY / STOP` (`CC 63` & `Note 34`):
    ctrl.onMidiMessage(0xBFu, 86u, 100u);
    stepAndDrain(0.016f);
    CHECK(ctrl.state().keyMod.voicePitchMul[2] > 1.5f);
    ctrl.onMidiMessage(0xBFu, 86u, 0u);
    stepAndDrain(0.016f);

    ctrl.onMidiMessage(0x9Fu, 34u, 127u);
    ctrl.onMidiMessage(0x8Fu, 34u, 0u);
    stepAndDrain(0.016f);
    CHECK(!ctrl.state().global.masterRun);
    ctrl.onMidiMessage(0xB0u, 63u, 127u);
    ctrl.onMidiMessage(0xB0u, 63u, 0u);
    stepAndDrain(0.016f);
    CHECK(ctrl.state().global.masterRun);
    CHECK(totalNoteOutCount == 0u);

    // Turning MIDI Out back OFF silences all outbound traffic immediately
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, true);
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, false);
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 4);  // Enter MIDI CONFIG (cursor at 4)
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 4);     // Submenu Row 5: MIDI Out
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, -4); // ON -> OFF
    CHECK(!ctrl.hud().config.midiOutEnabled);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 12);
    stepAndDrain(0.050f);
    CHECK(lastDrainMsgCount == 0u);
}

// -----------------------------------------------------------------------------
// Test 28: Centralized 150ms Screen-to-Screen Transitions & Faceplate Console Notes (CH 16 12..23)
// -----------------------------------------------------------------------------
void testCentralizedScreenTransitionsAndFaceplateConsoleMap() {
    std::printf(
        "Test 28: Centralized 150ms screen-to-screen transitions & faceplate console notes\n");
    ruido::RuidoController ctrl;
    ruido::EngineTelemetry tel{};
    ruido::ScopeHudRenderer rend;
    std::array<uint16_t, 240u * 24u> hdrStrip{};

    const auto measureHeaderPeakG6 = [&]() -> uint16_t {
        rend.renderStrip(0u, 24u, hdrStrip.data());
        uint16_t maxG6 = 0u;
        for (size_t px : hdrStrip) {
            const uint16_t g6 = (px >> 5u) & 0x3Fu;
            if (g6 > maxG6) {
                maxG6 = g6;
            }
        }
        return maxG6;
    };

    // 1. Centralized 150ms Screen A -> Screen B Soft Transition in ScopeHudRenderer:
    //    Start audio, open FX (FILTER OSC 1), and settle to 100% brightness.
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    for (int i = 0; i < 14; ++i) {
        ctrl.tick(0.016f, tel);
        rend.prepareFrame(0.016f, ctrl.state(), ctrl.hud(), tel);
    }
    CHECK(ctrl.hud().mode == ruido::HudMode::VoiceFilter);
    CHECK(near(ctrl.hud().opacity, 1.0f, 0.01f));
    CHECK(measureHeaderPeakG6() == 63u);

    // Same-screen voice focus step (OSC 1 -> OSC 2 on FX) stays at 100% without dipping!
    ctrl.onMidiMessage(0x9Fu, 23u, 100u); // Track Select ► -> OSC 2
    ctrl.onMidiMessage(0x8Fu, 23u, 0u);
    ctrl.tick(0.035f, tel);
    rend.prepareFrame(0.035f, ctrl.state(), ctrl.hud(), tel);
    CHECK(ctrl.hud().fxVoiceFocus == 1u);
    CHECK(measureHeaderPeakG6() == 63u);

    // Switch Screen A (FX) -> Screen B (EDIT LEVELS) while hud.opacity is already 1.0:
    //   - At +35 ms (< 75 ms half-fade): outgoing FX header is smoothly dimmed (not hard-cut!)
    //   - At +75 ms (zero-crossing handover): near black before Screen B blooms in
    //   - At +115 ms: incoming EDIT LEVELS header is mid-bloom
    //   - At +165 ms: incoming EDIT LEVELS header reaches 100% white (63)
    ctrl.onButtonEvent(ruido::ButtonId::Edit, true);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, false);
    CHECK(ctrl.hud().mode == ruido::HudMode::Amplitude);
    CHECK(near(ctrl.hud().opacity, 1.0f, 0.01f));

    ctrl.tick(0.035f, tel);
    rend.prepareFrame(0.035f, ctrl.state(), ctrl.hud(), tel);
    const uint16_t midOutG6 = measureHeaderPeakG6();
    CHECK(midOutG6 >= 12u && midOutG6 <= 55u);

    ctrl.tick(0.040f, tel); // Total 75 ms (handover)
    rend.prepareFrame(0.040f, ctrl.state(), ctrl.hud(), tel);
    const uint16_t crossG6 = measureHeaderPeakG6();
    CHECK(crossG6 <= 12u);

    ctrl.tick(0.040f, tel); // Total 115 ms (mid-bloom)
    rend.prepareFrame(0.040f, ctrl.state(), ctrl.hud(), tel);
    const uint16_t midInG6 = measureHeaderPeakG6();
    CHECK(midInG6 >= 12u && midInG6 <= 58u);

    ctrl.tick(0.055f, tel); // Total 170 ms (settled)
    rend.prepareFrame(0.055f, ctrl.state(), ctrl.hud(), tel);
    CHECK(measureHeaderPeakG6() == 63u);

    // Brief <75ms switch EDIT -> FX -> EDIT reverses mid-fade without plunging through zero!
    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    ctrl.tick(0.030f, tel);
    rend.prepareFrame(0.030f, ctrl.state(), ctrl.hud(), tel);
    const uint16_t dipG6 = measureHeaderPeakG6();
    CHECK(dipG6 >= 20u && dipG6 < 63u);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, true);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, false);
    ctrl.tick(0.025f, tel);
    rend.prepareFrame(0.025f, ctrl.state(), ctrl.hud(), tel);
    CHECK(measureHeaderPeakG6() > dipG6);
    for (int i = 0; i < 6; ++i) {
        ctrl.tick(0.025f, tel);
        rend.prepareFrame(0.025f, ctrl.state(), ctrl.hud(), tel);
    }
    CHECK(measureHeaderPeakG6() == 63u);

    // 2. Faceplate-Silkscreen-Aligned Console Switches (CH 16 Notes 12..35 & Main Ch Switch CCs):
    uint32_t switchOutCount = 0u;
    const auto stepAndDrain = [&](float dtSec) {
        ctrl.tick(dtSec, tel);
        while (const uint32_t pk = ctrl.popMidiOutPacked()) {
            const uint8_t st = static_cast<uint8_t>((pk >> 16u) & 0xFFu);
            const uint8_t d1 = static_cast<uint8_t>((pk >> 8u) & 0x7Fu);
            const uint8_t hi = static_cast<uint8_t>(st & 0xF0u);
            if (hi == 0x90u || hi == 0x80u ||
                (hi == 0xB0u && ruido::findMidiConsoleSwitchByCc(d1) >= 0)) {
                ++switchOutCount;
            }
        }
    };

    // Enable MIDI Out = ON and verify switches never emit Note/Switch-CC LED traffic!
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, true);
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, false);
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 16);   // Row 4: MIDI (`CONFIG >`)
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 4); // Enter MIDI CONFIG
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 20);   // Submenu Row 5: MIDI Out
    ctrl.onEncoderDelta(ruido::EncoderId::Algorithm, 4); // OFF -> ON
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    stepAndDrain(0.050f);

    // Notes 12..15 & CC 83..86: Immediate Non-Morphing SCENE 1..4 Switch + SAVE Intercept
    ctrl.onMidiMessage(0x9Fu, 13u, 100u); // SCENE 2 immediate switch
    CHECK(ctrl.snapshots().activeSlot() == 1u);
    CHECK(!ctrl.snapshots().isTransitioning());
    CHECK(!ctrl.hud().snapshotDirty);
    ctrl.onMidiMessage(0x9Fu, 12u, 100u);
    CHECK(ctrl.snapshots().activeSlot() == 0u);
    CHECK(!ctrl.snapshots().isTransitioning());
    CHECK(!ctrl.hud().snapshotDirty);
    ctrl.onMidiMessage(0x8Fu, 13u, 0u);
    ctrl.onMidiMessage(0x8Fu, 12u, 0u);
    stepAndDrain(0.016f);

    // Program Change (0xC0) is also an immediate non-morphing scene switch
    ctrl.onMidiMessage(0xC0u, 3u, 0u); // PC 3 -> Scene 4 immediately
    CHECK(ctrl.snapshots().activeSlot() == 3u);
    CHECK(!ctrl.snapshots().isTransitioning());

    // SAVE armed + Note 14 stores into Scene 3 and disarms SAVE
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 8); // Dirty Scene 4
    CHECK(ctrl.hud().snapshotDirty);
    ctrl.onButtonEvent(ruido::ButtonId::Save, true);
    ctrl.onButtonEvent(ruido::ButtonId::Save, false);
    CHECK(ctrl.hud().saveArmed);
    ctrl.onMidiMessage(0x9Fu, 14u, 100u); // Store into Scene 3
    ctrl.onMidiMessage(0x8Fu, 14u, 0u);
    stepAndDrain(0.016f);
    CHECK(!ctrl.hud().saveArmed);
    CHECK(ctrl.snapshots().activeSlot() == 2u && !ctrl.hud().snapshotDirty);

    // Default LATCHING SOLO 1..4 (Notes 28..31 / CC 79..82) + Side Solo (Note 17 / CC 60)
    CHECK(ctrl.hud().config.muteMode == ruido::KeySwitchMode::Latching);
    ctrl.onMidiMessage(0x9Fu, 29u, 100u); // SOLO 2 on
    ctrl.onMidiMessage(0x8Fu, 29u, 0u);
    stepAndDrain(0.016f);
    CHECK(ctrl.state().keyMod.muteMask == 0x0Du);

    ctrl.onMidiMessage(0x9Fu, 17u, 100u); // Clear All Solos!
    ctrl.onMidiMessage(0x8Fu, 17u, 0u);
    stepAndDrain(0.016f);
    CHECK(ctrl.state().keyMod.muteMask == 0x00u);

    // Side Mute (Note 16 / CC 59 = Clear All Mutes)
    ctrl.onMidiMessage(0x9Fu, 24u, 100u); // Mute OSC 1
    ctrl.onMidiMessage(0x8Fu, 24u, 0u);
    ctrl.onMidiMessage(0x9Fu, 26u, 100u); // Mute OSC 3
    ctrl.onMidiMessage(0x8Fu, 26u, 0u);
    stepAndDrain(0.016f);
    CHECK(ctrl.state().keyMod.muteMask == 0x05u);

    ctrl.onMidiMessage(0x9Fu, 16u, 100u); // Unmute All Voices!
    ctrl.onMidiMessage(0x8Fu, 16u, 0u);
    stepAndDrain(0.016f);
    CHECK(ctrl.state().keyMod.muteMask == 0x00u);

    // Device (Note 19 / CC 90 = Momentary SHIFT Hold Modifier) & Record Arm (Note 18 / CC 89)
    CHECK(!ctrl.hud().shiftHeld && !ctrl.hud().midiShiftHeld);
    ctrl.onMidiMessage(0x9Fu, 19u, 100u); // Hold Device -> shows center SHIFT pill (no ShiftMap!)
    stepAndDrain(0.016f);
    CHECK(!ctrl.hud().shiftHeld && ctrl.hud().midiShiftHeld && !ctrl.hud().arpPageOpen);
    CHECK(ctrl.hud().mode != ruido::HudMode::ShiftMap);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::Shift);
    CHECK(ctrl.hud().capsuleAlphaQ8 > 0u);

    // Hold past 150 ms fade-in + 1.5 s -> SHIFT pill stays pinned at 100% opacity while held
    for (int i = 0; i < 34; ++i) {
        stepAndDrain(0.050f);
    }
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::Shift);
    CHECK(ctrl.hud().capsuleAlphaQ8 == 255u);
    {
        ruido::EngineTelemetry pillTel{};
        auto* pillRenderer = new ruido::ScopeHudRenderer();
        auto* pillFb = new std::array<uint16_t, ruido::kDisplayWidth * ruido::kDisplayHeight>{};
        pillRenderer->prepareFrame(0.016f, ctrl.state(), ctrl.hud(), pillTel);
        pillRenderer->renderFullScreenStrips(pillFb->data());
        int shiftGlyphLit = 0;
        for (size_t py = 113u; py <= 125u; ++py) {
            for (size_t px = 98u; px <= 142u; ++px) {
                const uint32_t g = (((*pillFb)[py * 240u + px] >> 5u) & 0x3Fu) * 4u;
                if (g > 180u) {
                    ++shiftGlyphLit;
                }
            }
        }
        CHECK(shiftGlyphLit >= 40);
        delete pillFb;
        delete pillRenderer;
    }

    // Device (SHIFT) + Track Select ► / ◄ (Notes 23, 22) steps FM-1 Keyboard 1/3 -> 2/3 -> 1/3
    CHECK(ctrl.hud().keyboardModel == ruido::KeyboardModel::LiveMixer);
    ctrl.onMidiMessage(0x9Fu, 23u, 100u);
    ctrl.onMidiMessage(0x8Fu, 23u, 0u);
    CHECK(ctrl.hud().keyboardModel == ruido::KeyboardModel::CircuitLab);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::Shift);
    ctrl.onMidiMessage(0x9Fu, 22u, 100u);
    ctrl.onMidiMessage(0x8Fu, 22u, 0u);
    CHECK(ctrl.hud().keyboardModel == ruido::KeyboardModel::LiveMixer);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::Shift);

    // Release Device -> fades out SHIFT pill smoothly over 150 ms
    ctrl.onMidiMessage(0x8Fu, 19u, 0u);
    stepAndDrain(0.016f);
    CHECK(!ctrl.hud().midiShiftHeld && !ctrl.hud().shiftHeld);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::Shift);
    CHECK(ctrl.hud().capsuleAlphaQ8 > 0u && ctrl.hud().capsuleAlphaQ8 < 255u);
    for (int i = 0; i < 6; ++i) {
        stepAndDrain(0.040f);
    }
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::None);
    CHECK(ctrl.hud().capsuleAlphaQ8 == 0u);

    // Record Arm (Note 18 / CC 89) -> record a quick gesture loop, then test SHIFT + Record Arm
    // tap = Pause/Resume & 1.0 s hold = Erase!
    ctrl.onMidiMessage(0x9Fu, 18u, 100u); // Record Arm -> opens REC KEY LOOP armed
    ctrl.onMidiMessage(0x8Fu, 18u, 0u);
    for (int i = 0; i < 12; ++i) {
        stepAndDrain(0.050f);
    }
    CHECK(ctrl.hud().recPageOpen);
    CHECK(switchOutCount == 0u);

    // Capture a short physical pad gesture and close into Playing state
    ctrl.onWhiteKeyGate(0u, true);
    ctrl.onWhiteKeyPressure(0u, 0.70f);
    stepAndDrain(0.100f);
    ctrl.onWhiteKeyPressure(0u, 0.0f);
    ctrl.onWhiteKeyGate(0u, false);
    ctrl.onMidiMessage(0x9Fu, 18u, 100u);
    ctrl.onMidiMessage(0x8Fu, 18u, 0u);
    stepAndDrain(0.020f);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Playing);

    // Device (Note 19) + short tap Record Arm (Note 18) -> Pauses loop!
    ctrl.onMidiMessage(0x9Fu, 19u, 100u);
    ctrl.onMidiMessage(0x9Fu, 18u, 100u);
    stepAndDrain(0.100f);
    ctrl.onMidiMessage(0x8Fu, 18u, 0u);
    stepAndDrain(0.020f);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Paused);

    // Device (Note 19) + 1.05 s hold Record Arm (Note 18) -> Erases loop!
    ctrl.onMidiMessage(0x9Fu, 18u, 100u);
    for (int i = 0; i < 6; ++i) {
        stepAndDrain(0.200f);
    }
    ctrl.onMidiMessage(0x8Fu, 18u, 0u);
    ctrl.onMidiMessage(0x8Fu, 19u, 0u);
    stepAndDrain(0.020f);
    CHECK(ctrl.hud().keyLoopState == ruido::KeyLoopState::Empty);

    // Hands-Free Rhythm & Percussion Lab Macro CCs (`CH 16 CC 36..99`):
    // Start uncaught far from 0% (`CRUSH 1 = CH 16 CC 64 = 96`) -> PICKUP prevents sudden slam and
    // shows blurry dot on top-right header bar (`pickupAlphaQ8[4]`) while `crushDepth[0]` stays 0!
    ctrl.onMidiMessage(0xBFu, 64u, 96u);
    stepAndDrain(0.016f);
    CHECK(ctrl.state().keyMod.crushDepth[0] == 0.0f);
    CHECK(ctrl.hud().mode == ruido::HudMode::KeyboardPlay);
    CHECK(ctrl.hud().activePunch == ruido::KeyPunchKind::VoiceCrush);
    CHECK(ctrl.hud().pickupAlphaQ8[4] == 255u && ctrl.hud().pickupPos7[4] == 96u);

    // Sweep down to 0 to catch, then dial `CRUSH 1` up to 80 (~63%) hands-free!
    ctrl.onMidiMessage(0xBFu, 64u, 0u);
    ctrl.onMidiMessage(0xBFu, 64u, 80u);
    stepAndDrain(0.016f);
    CHECK(ctrl.state().keyMod.crushDepth[0] > 0.60f);

    // Mutually-exclusive Rhythm Lab auto-handoff on `OSC 1`: dial `DIVIDE 1` (`CC 44`), then catch
    // and dial `EUCLID 1` (`CC 48`) -> returning `EUCLID 1` to 0 restores clean drone (mode == 0)!
    ctrl.onMidiMessage(0xBFu, 44u, 0u);
    ctrl.onMidiMessage(0xBFu, 44u, 72u);
    stepAndDrain(0.016f);
    CHECK(ctrl.state().keyMod.rhythmMode[0] == 2u); // Divide
    ctrl.onMidiMessage(0xBFu, 48u, 0u);
    ctrl.onMidiMessage(0xBFu, 48u, 90u);
    stepAndDrain(0.016f);
    CHECK(ctrl.state().keyMod.rhythmMode[0] == 3u); // Euclid auto-cleared Divide!
    ctrl.onMidiMessage(0xBFu, 48u, 0u);
    stepAndDrain(0.016f);
    CHECK(ctrl.state().keyMod.rhythmMode[0] == 0u); // Clean drone — no ghost jump back to Divide!

    // Also engage DIVIDE 1 (`CH 16 CC 44`) alongside `CRUSH 1`, then tap `CLEAR MACROS` (`Note
    // 35`): smoothly morph-clears `CRUSH 1` and `DIVIDE 1` chop depth back to 0 over 0.65 s while
    // keeping `DIVIDE 1`'s clock division locked (zero division-scrambling or hard audio snap!),
    // shows `MACROS CLEARED` capsule toast, and emits zero Note 35 / CC 119 switch echo!
    ctrl.onMidiMessage(0xBFu, 44u, 0u);
    ctrl.onMidiMessage(0xBFu, 44u, 112u);
    stepAndDrain(0.016f);
    const uint8_t lockedDivParam = ctrl.state().keyMod.rhythmParam[0];
    const float preResetCrush = ctrl.state().keyMod.crushDepth[0];
    CHECK(ctrl.state().keyMod.rhythmMode[0] == 2u && preResetCrush > 0.60f);

    ctrl.onMidiMessage(0x9Fu, 35u, 100u);
    ctrl.onMidiMessage(0x8Fu, 35u, 0u);
    stepAndDrain(0.016f);
    CHECK(ctrl.hud().capsuleToast == ruido::CapsuleToastKind::MacrosCleared);
    CHECK(ctrl.state().keyMod.crushDepth[0] > preResetCrush * 0.90f);
    CHECK(ctrl.state().keyMod.rhythmMode[0] == 2u);
    CHECK(ctrl.state().keyMod.rhythmParam[0] == lockedDivParam);

    for (int i = 0; i < 6; ++i) {
        stepAndDrain(0.050f);
    }
    CHECK(ctrl.state().keyMod.crushDepth[0] > 0.08f &&
          ctrl.state().keyMod.crushDepth[0] < preResetCrush * 0.85f);
    CHECK(ctrl.state().keyMod.stutterDepth[0] > 0.08f &&
          ctrl.state().keyMod.stutterDepth[0] < 0.85f);
    CHECK(ctrl.state().keyMod.rhythmMode[0] == 2u);
    CHECK(ctrl.state().keyMod.rhythmParam[0] == lockedDivParam);

    for (int i = 0; i < 10; ++i) {
        stepAndDrain(0.050f);
    }
    CHECK(ctrl.state().keyMod.crushDepth[0] == 0.0f);
    CHECK(ctrl.state().keyMod.stutterDepth[0] == 0.0f);
    CHECK(ctrl.state().keyMod.rhythmMode[0] == 0u);
    CHECK(switchOutCount == 0u);

    // Send Select ▲▼ (CC 3, CC 9) step FM-1 Views & Track Select ◄► (CC 37, CC 118) step OSC 1..4
    ctrl.onButtonEvent(ruido::ButtonId::Home, true); // Exit REC to Clean Scope
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    stepAndDrain(0.200f);
    CHECK(!ctrl.hud().recPageOpen && !ctrl.hud().freqPageOpen);

    ctrl.onMidiMessage(0xB0u, 9u, 127u); // ▼ -> HOME (FREQ)
    ctrl.onMidiMessage(0xB0u, 9u, 0u);
    CHECK(ctrl.hud().freqPageOpen);

    ctrl.onMidiMessage(0xB0u, 9u, 127u); // ▼ -> EDIT
    ctrl.onMidiMessage(0xB0u, 9u, 0u);
    CHECK(ctrl.hud().editPageOpen);

    ctrl.onMidiMessage(0xB0u, 9u, 127u); // ▼ -> FX (remembers OSC 2 from Part 1)
    ctrl.onMidiMessage(0xB0u, 9u, 0u);
    CHECK(ctrl.hud().fxPageOpen && ctrl.hud().fxVoiceFocus == 1u);

    ctrl.onMidiMessage(0xB0u, 118u, 127u); // ► -> FX OSC 3
    ctrl.onMidiMessage(0xB0u, 118u, 0u);
    ctrl.onMidiMessage(0xB0u, 118u, 127u); // ► -> FX OSC 4
    ctrl.onMidiMessage(0xB0u, 118u, 0u);
    CHECK(ctrl.hud().fxVoiceFocus == 3u);

    ctrl.onMidiMessage(0xB0u, 37u, 127u); // ◄ -> FX OSC 3
    ctrl.onMidiMessage(0xB0u, 37u, 0u);
    CHECK(ctrl.hud().fxVoiceFocus == 2u);

    ctrl.onMidiMessage(0xB0u, 9u, 127u); // ▼ -> LFO
    ctrl.onMidiMessage(0xB0u, 9u, 0u);
    CHECK(ctrl.hud().lfoPageOpen);

    // Send Select ▲ (CC 3) steps back up LFO -> FX -> EDIT -> HOME -> Clean Scope
    for (int i = 0; i < 4; ++i) {
        ctrl.onMidiMessage(0xB0u, 3u, 127u);
        ctrl.onMidiMessage(0xB0u, 3u, 0u);
    }
    CHECK(!ctrl.hud().freqPageOpen && !ctrl.hud().editPageOpen && !ctrl.hud().fxPageOpen &&
          !ctrl.hud().lfoPageOpen);

    // 3. Compact Blurry CRT Pickup Dot (Bottom Slider Bars + Center 2D Charts + Proximity
    //    Tightening + 110 ms Optical Catch Condensation + 1.0 s Idle Evaporation):
    ctrl.onMidiMessage(0xC0u, 0u, 0u); // Immediate recall Scene 1 -> uncatches all patch CCs
    stepAndDrain(0.200f);
    rend.reset();

    // Open FX on OSC 1 (LPF 1 is wide open at 127 in factory Scene 1); settle FX view at 100%
    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    while (ctrl.hud().fxVoiceFocus != 0u) {
        ctrl.onMidiMessage(0xB0u, 37u, 127u);
        ctrl.onMidiMessage(0xB0u, 37u, 0u);
    }
    for (int i = 0; i < 12; ++i) {
        ctrl.tick(0.020f, tel);
        rend.prepareFrame(0.020f, ctrl.state(), ctrl.hud(), tel);
    }
    std::array<uint16_t, 240u * 240u> baseFrame{};
    std::array<uint16_t, 240u * 240u> ghostFrame{};
    rend.renderFullScreenStrips(baseFrame.data());

    // Move uncaught LPF 1 (CC 47 = 38, far from live 127) -> blurry dot appears on BOTH bottom
    // Column 3 slider bar (x ~ 138, y = 207) AND center MS-20 filter curve (x ~ 71, y = 80..95)!
    ctrl.onMidiMessage(0xB0u, 47u, 38u);
    ctrl.tick(0.016f, tel);
    CHECK(ctrl.hud().pickupAlphaQ8[2] == 255u);
    CHECK(ctrl.hud().pickupPos7[2] == 38u);
    CHECK(ctrl.hud().pickupTightQ8[2] == 0u);
    rend.prepareFrame(0.016f, ctrl.state(), ctrl.hud(), tel);
    rend.renderFullScreenStrips(ghostFrame.data());

    uint16_t barDeltaMaxG6 = 0u;
    for (int y = 203; y <= 211; ++y) {
        for (int x = 134; x <= 146; ++x) {
            const uint16_t gBase = (baseFrame[static_cast<size_t>(y) * 240u + x] >> 5u) & 0x3Fu;
            const uint16_t gNow = (ghostFrame[static_cast<size_t>(y) * 240u + x] >> 5u) & 0x3Fu;
            if (gNow > gBase && (gNow - gBase) > barDeltaMaxG6) {
                barDeltaMaxG6 = static_cast<uint16_t>(gNow - gBase);
            }
        }
    }
    uint16_t curveDeltaMaxG6 = 0u;
    for (int y = 76; y <= 96; ++y) {
        for (int x = 66; x <= 78; ++x) {
            const uint16_t gBase = (baseFrame[static_cast<size_t>(y) * 240u + x] >> 5u) & 0x3Fu;
            const uint16_t gNow = (ghostFrame[static_cast<size_t>(y) * 240u + x] >> 5u) & 0x3Fu;
            if (gNow > gBase && (gNow - gBase) > curveDeltaMaxG6) {
                curveDeltaMaxG6 = static_cast<uint16_t>(gNow - gBase);
            }
        }
    }
    CHECK(barDeltaMaxG6 >= 12u && barDeltaMaxG6 <= 42u);
    CHECK(curveDeltaMaxG6 >= 10u);

    // Regression: pickup lens must retain its full 25% opacity even when Audio is OFF
    // (`!masterRun`) AND when the voice is muted (`dim == 1.0f`)!
    {
        ruido::EngineControlState mutedStoppedSt = ctrl.state();
        mutedStoppedSt.global.masterRun = false;
        mutedStoppedSt.voices[0].muted = true;
        ruido::HudState cleanHud = ctrl.hud();
        cleanHud.pickupAlphaQ8.fill(0u);
        ruido::ScopeHudRenderer stopRend;
        for (int i = 0; i < 14; ++i) {
            stopRend.prepareFrame(0.020f, mutedStoppedSt, cleanHud, tel);
        }
        std::array<uint16_t, 240u * 240u> stopBase{};
        std::array<uint16_t, 240u * 240u> stopGhost{};
        stopRend.renderFullScreenStrips(stopBase.data());
        stopRend.prepareFrame(0.016f, mutedStoppedSt, ctrl.hud(), tel);
        stopRend.renderFullScreenStrips(stopGhost.data());

        uint16_t stopBarDeltaG6 = 0u;
        for (int y = 200; y <= 211; ++y) {
            for (int x = 134; x <= 147; ++x) {
                const uint16_t g0 = (stopBase[static_cast<size_t>(y) * 240u + x] >> 5u) & 0x3Fu;
                const uint16_t g1 = (stopGhost[static_cast<size_t>(y) * 240u + x] >> 5u) & 0x3Fu;
                if (g1 > g0 && (g1 - g0) > stopBarDeltaG6) {
                    stopBarDeltaG6 = static_cast<uint16_t>(g1 - g0);
                }
            }
        }
        uint16_t stopCurveDeltaG6 = 0u;
        for (int y = 76; y <= 96; ++y) {
            for (int x = 66; x <= 78; ++x) {
                const uint16_t g0 = (stopBase[static_cast<size_t>(y) * 240u + x] >> 5u) & 0x3Fu;
                const uint16_t g1 = (stopGhost[static_cast<size_t>(y) * 240u + x] >> 5u) & 0x3Fu;
                if (g1 > g0 && (g1 - g0) > stopCurveDeltaG6) {
                    stopCurveDeltaG6 = static_cast<uint16_t>(g1 - g0);
                }
            }
        }
        CHECK(stopBarDeltaG6 >= 12u);
        CHECK(stopCurveDeltaG6 >= 12u);
    }

    // Approach live LPF 1: stays completely steady outside physical overlap (`dist >= 6`), then
    // tightens only upon physical edge contact (`dist <= 5`)!
    const uint8_t liveLp7 = ruido::encodeMidiCutoff7(ctrl.state().voices[0].lpCutoffHz);
    CHECK(liveLp7 > 55u);
    ctrl.onMidiMessage(0xB0u, 47u, static_cast<uint8_t>(liveLp7 - 8u));
    ctrl.tick(0.016f, tel);
    CHECK(ctrl.hud().pickupAlphaQ8[2] == 255u && ctrl.hud().pickupTightQ8[2] == 0u);
    ctrl.onMidiMessage(0xB0u, 47u, static_cast<uint8_t>(liveLp7 - 4u));
    ctrl.tick(0.016f, tel);
    CHECK(ctrl.hud().pickupAlphaQ8[2] == 255u);
    CHECK(ctrl.hud().pickupTightQ8[2] >= 55u && ctrl.hud().pickupTightQ8[2] <= 148u);

    // Cross / catch at liveLp7 -> triggers 110 ms optical catch condensation (>= 148 -> 255),
    // then finishes cleanly to alpha == 0 after 130 ms!
    ctrl.onMidiMessage(0xB0u, 47u, liveLp7);
    ctrl.tick(0.025f, tel);
    CHECK(ctrl.hud().pickupAlphaQ8[2] > 0u && ctrl.hud().pickupAlphaQ8[2] < 255u);
    CHECK(ctrl.hud().pickupTightQ8[2] > 155u);
    for (int i = 0; i < 6; ++i) {
        ctrl.tick(0.025f, tel);
    }
    CHECK(ctrl.hud().pickupAlphaQ8[2] == 0u);

    // Abandoning an uncaught fader (CC 12 LEVEL 1 = 10, far from Scene 1's ~82) holds steady at
    // 0.80 s (4 x 0.200 s ticks), then evaporates cleanly to 0 after 1.40 s!
    ctrl.onMidiMessage(0xB0u, 12u, 10u);
    for (int i = 0; i < 4; ++i) {
        ctrl.tick(0.200f, tel);
    }
    CHECK(ctrl.hud().pickupAlphaQ8[0] == 255u);
    for (int i = 0; i < 6; ++i) {
        ctrl.tick(0.100f, tel);
    }
    CHECK(ctrl.hud().pickupAlphaQ8[0] == 0u);

    // MIDI-CC-Only 2D Graph Position Dots (`FILTER`, `LEVEL 0-100%`, `DUTY`, `PAN`; zero on `DRIFT`
    // and zero in standalone mode!): standalone endless encoders & physical keys NEVER light MIDI
    // catch-up position dots, while touching an external continuous MIDI CC fades in ONLY that
    // active parameter's live dot over 150 ms and idling fades it cleanly out!
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    if (!ctrl.hud().freqPageOpen) {
        ctrl.onButtonEvent(ruido::ButtonId::Home, true);
        ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    }
    ctrl.onEncoderDelta(ruido::EncoderId::Select, 8); // -> HOME 3/3 DRIFT
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::VoiceDrift);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 16);
    CHECK(ctrl.hud().activeAdjustMask == 0u);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, true);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, false); // -> EDIT 1/2 LEVEL
    ctrl.onEncoderDelta(ruido::EncoderId::Knob2, 12);
    CHECK(ctrl.hud().activeAdjustMask == 0u);

    if (!ctrl.hud().fxPageOpen) {
        ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
        ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    }
    while (ctrl.hud().fxVoiceFocus != 0u) {
        ctrl.onMidiMessage(0xB0u, 37u, 127u);
        ctrl.onMidiMessage(0xB0u, 37u, 0u);
    }
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 36);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob2, 24);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob3, -24);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob4, 24);
    // Standalone encoder turns on FX keep `activeAdjustMask == 0u` (zero MIDI catch-up dots)!
    CHECK(ctrl.hud().activeAdjustMask == 0u);
    for (int i = 0; i < 12; ++i) {
        ctrl.tick(0.050f, tel);
        rend.prepareFrame(0.050f, ctrl.state(), ctrl.hud(), tel);
    }
    CHECK(ctrl.hud().activeAdjustMask == 0u);
    rend.renderFullScreenStrips(baseFrame.data());

    const float uHpLive =
        ruido::clampf((ruido::fastLog2(ctrl.state().voices[0].hpCutoffHz) - ruido::kFilterLogMin) *
                          (1.0f / ruido::kFilterLogSpan),
                      0.0f, 1.0f);
    const float uLpLive =
        ruido::clampf((ruido::fastLog2(ctrl.state().voices[0].lpCutoffHz) - ruido::kFilterLogMin) *
                          (1.0f / ruido::kFilterLogSpan),
                      0.0f, 1.0f);
    const int hpBeadX = static_cast<int>(ruido::filterNormToScreenX(uHpLive) + 0.5f);
    const int lpBeadX = static_cast<int>(ruido::filterNormToScreenX(uLpLive) + 0.5f);
    const auto maxBeadPeakAtX = [&](const std::array<uint16_t, 240u * 240u>& fb,
                                    int cx) -> uint16_t {
        uint16_t mx = 0u;
        for (int y = 40; y <= 115; ++y) {
            for (int x = cx - 2; x <= cx + 2; ++x) {
                if (x >= 0 && x < 240) {
                    const uint16_t g = (fb[static_cast<size_t>(y) * 240u + x] >> 5u) & 0x3Fu;
                    if (g > mx) {
                        mx = g;
                    }
                }
            }
        }
        return mx;
    };
    const uint16_t hpPeakRest = maxBeadPeakAtX(baseFrame, hpBeadX);
    const uint16_t lpPeakRest = maxBeadPeakAtX(baseFrame, lpBeadX);

    // Touch uncaught LPF 1 (`CC 47`) -> fades in ONLY the LPF live dot while HPF stays at rest!
    const uint8_t curLp7 = ruido::encodeMidiCutoff7(ctrl.state().voices[0].lpCutoffHz);
    const uint8_t farLp7 = (curLp7 > 70u) ? 45u : 112u;
    ctrl.onMidiMessage(0xB0u, 47u, farLp7);
    for (int i = 0; i < 8; ++i) {
        ctrl.tick(0.025f, tel);
        rend.prepareFrame(0.025f, ctrl.state(), ctrl.hud(), tel);
    }
    rend.renderFullScreenStrips(ghostFrame.data());
    const uint16_t lpPeakActive = maxBeadPeakAtX(ghostFrame, lpBeadX);
    CHECK(lpPeakActive >= lpPeakRest + 8u && lpPeakActive >= 56u);
    CHECK(maxBeadPeakAtX(ghostFrame, hpBeadX) == hpPeakRest);

    // Catch LPF 1 and touch HPF 1 (`CC 39`) -> fades out LPF dot and fades in ONLY HPF dot!
    ctrl.onMidiMessage(0xB0u, 47u, curLp7);
    ctrl.onMidiMessage(0xB0u, 39u, 15u);
    for (int i = 0; i < 8; ++i) {
        ctrl.tick(0.030f, tel);
        rend.prepareFrame(0.030f, ctrl.state(), ctrl.hud(), tel);
    }
    rend.renderFullScreenStrips(ghostFrame.data());
    CHECK(maxBeadPeakAtX(ghostFrame, hpBeadX) >= hpPeakRest + 8u);
    CHECK(maxBeadPeakAtX(ghostFrame, hpBeadX) >= 56u);

    // Abandoning HPF 1 fades the HPF dot cleanly back out to resting curve level!
    for (int i = 0; i < 48; ++i) {
        ctrl.tick(0.035f, tel);
        rend.prepareFrame(0.035f, ctrl.state(), ctrl.hud(), tel);
    }
    rend.renderFullScreenStrips(ghostFrame.data());
    CHECK(maxBeadPeakAtX(ghostFrame, hpBeadX) == hpPeakRest);

    // Overdrive LEVEL (> 70% knee) shows its live position dot while adjusting, then hides at rest;
    // and latch-muted voices require catching at 0% (matching the displayed 0% dot)!
    ctrl.onButtonEvent(ruido::ButtonId::Edit, true);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, false);
    {
        ruido::EngineControlState hiSt = ctrl.state();
        hiSt.voices[0].frequencyHz = 110.0f;
        hiSt.voices[0].amplitude = 0.90f;
        hiSt.voices[0].muted = false;
        ctrl.loadLivePatch(ruido::encodePatchSnapshot(hiSt));
    }
    for (int i = 0; i < 24; ++i) {
        ctrl.tick(0.050f, tel);
        rend.prepareFrame(0.050f, ctrl.state(), ctrl.hud(), tel);
    }
    rend.renderFullScreenStrips(baseFrame.data());
    const int cx0 = ruido::hudColumnCenterX(0u);
    const int y90 = static_cast<int>(ruido::HudAmpGraph::kColYBot -
                                     0.90f * ruido::HudAmpGraph::kColYSpan + 0.5f);
    const auto beadDiscSumNearY90 = [&](const std::array<uint16_t, 240u * 240u>& fb) -> uint32_t {
        uint32_t sum = 0u;
        for (int y = y90 - 2; y <= y90 + 2; ++y) {
            for (int x = cx0 - 2; x <= cx0 + 2; ++x) {
                sum += (fb[static_cast<size_t>(y) * 240u + x] >> 5u) & 0x3Fu;
            }
        }
        return sum;
    };
    const uint32_t restOverdriveTipSum = beadDiscSumNearY90(baseFrame);
    const uint16_t restCapAboveG6 =
        (baseFrame[static_cast<size_t>(y90 - 1) * 240u + static_cast<size_t>(cx0)] >> 5u) & 0x3Fu;
    ctrl.onMidiMessage(0xB0u, 12u, 40u); // Uncaught pickup on 90% overdrive OSC 1 -> wakes live dot
    for (int i = 0; i < 8; ++i) {
        ctrl.tick(0.025f, tel);
        rend.prepareFrame(0.025f, ctrl.state(), ctrl.hud(), tel);
    }
    rend.renderFullScreenStrips(ghostFrame.data());
    const uint16_t activeCapAboveG6 =
        (ghostFrame[static_cast<size_t>(y90 - 1) * 240u + static_cast<size_t>(cx0)] >> 5u) & 0x3Fu;
    CHECK(activeCapAboveG6 >= 48u && activeCapAboveG6 > restCapAboveG6 + 15u);
    CHECK(beadDiscSumNearY90(ghostFrame) > restOverdriveTipSum + 80u);

    // Latch-mute OSC 1 (`WhiteKey 12`): target becomes 0% (not 90%), so fader at 114 stays uncaught
    // and pulling down to 0 catches cleanly at 0%!
    ctrl.onWhiteKeyGate(12u, true);
    ctrl.onWhiteKeyGate(12u, false);
    CHECK((ctrl.state().keyMod.muteMask & 0x01u) != 0u);
    for (int i = 0; i < 6; ++i) {
        ctrl.tick(0.100f, tel);
    }
    ctrl.onMidiMessage(0xB0u, 12u, 114u); // Pre-mute 90% position -> MUST NOT catch while muted!
    ctrl.tick(0.016f, tel);
    CHECK(ctrl.hud().pickupAlphaQ8[0] == 255u);
    CHECK((ctrl.state().keyMod.muteMask & 0x01u) != 0u);
    ctrl.onMidiMessage(0xB0u, 12u, 1u); // Pull down to 0% -> catches at 0% cleanly!
    ctrl.onMidiMessage(0xB0u, 12u, 82u);
    CHECK((ctrl.state().keyMod.muteMask & 0x01u) == 0u);
    CHECK(near(ctrl.state().voices[0].amplitude, 82.0f / 127.0f, 0.02f));

    // Feathered GLO HPF (`CC 73` starts smoothly at 2.0 Hz with zero 25% leap on count 1),
    // bijective GLO LPF (`CC 74`) readout/dot on diverging GlobalFilter, and CC 87 top-stop Scene 1
    // re-catch:
    CHECK(near(ruido::evalMasterHpfFloorHz(0.0f), 2.0f, 1.0e-4f));
    CHECK(ruido::evalMasterHpfFloorHz(1.0f / 127.0f) < 3.5f);
    ctrl.onMidiMessage(0xC0u, 0u, 0u); // Scene 1 (`snapshotLoopPhase == 0.0`, pure Scene 1)
    for (int i = 0; i < 6; ++i) {
        ctrl.tick(0.100f, tel);
    }
    ctrl.onMidiMessage(0xB0u, 87u, 126u); // Near top 127 Scene-1 wrap -> catches immediately!
    ctrl.tick(0.016f, tel);
    CHECK(ctrl.hud().pickupAlphaQ8[4] == 0u);
    ctrl.onMidiMessage(0xC0u, 0u, 0u);
    ctrl.onMidiMessage(0xB0u, 74u, 64u); // Uncaught GLO LPF on diverging Scene 1 -> wakes LPF dot!
    ctrl.tick(0.016f, tel);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::GlobalFilter);
    CHECK(ctrl.hud().focusedKnob == 2u);
    CHECK(ctrl.hud().activeAdjustMask == 0x04u);
    ctrl.onMidiMessage(0xB0u, 119u, 127u);
    ctrl.onMidiMessage(0xB0u, 119u, 0u);
    for (int i = 0; i < 16; ++i) {
        ctrl.tick(0.050f, tel);
    }

    // Fixed-Center `OCTAVE 1-4` (`CC 55-58`, ±4 stepped octaves) + `PICKUP` spatial alignment:
    ctrl.onMidiMessage(0xB0u, 16u, 52u);
    ctrl.onMidiMessage(0xC0u, 0u, 0u); // Scene 1 (`OSC 1` = 55 Hz A1 = octave -3, target7 = 21)
    const float s1Osc1Hz = ctrl.state().voices[0].frequencyHz;
    CHECK(s1Osc1Hz < 120.0f);
    ctrl.onMidiMessage(0xB0u, 55u, 64u); // Physical knob at Center Detent (64) -> uncaught!
    ctrl.tick(0.016f, tel);
    CHECK(near(ctrl.state().voices[0].frequencyHz, s1Osc1Hz, 1.0e-4f));
    CHECK(ctrl.hud().pickupAlphaQ8[0] == 255u);
    CHECK(ctrl.hud().pickupPos7[0] >= 58u && ctrl.hud().pickupPos7[0] <= 70u);
    ctrl.onMidiMessage(0xB0u, 55u, 20u); // Sweep left into live low octave -> catches cleanly!
    ctrl.onMidiMessage(0xB0u, 55u, 64u); // Sweep back to Center Detent (64) -> center octave!
    CHECK(ctrl.state().voices[0].frequencyHz >= ruido::kMidiOctCenterLoHz &&
          ctrl.state().voices[0].frequencyHz < ruido::kMidiOctCenterHiHz);

    // 4. Vendor-Neutral `lastWiper` Idle Re-Catch (`>= 0.40 s` idle & `|in7 - lastWiper| > 8`):
    //    (a) Fast knob turn after a 0.60 s pause (`64 -> 70 -> 76`, gap 6 <= 8 from `lastWiper`)
    //        stays caught and tracks continuously without freezing!
    ctrl.onMidiMessage(0xB0u, 47u, 127u); // Catch LPF 1 at live 127
    ctrl.onMidiMessage(0xB0u, 47u, 64u);  // Park LPF 1 at 64 (`lastWiper == 64`)
    const float lpAt64 = ctrl.state().voices[0].lpCutoffHz;
    for (int i = 0; i < 6; ++i) {
        ctrl.tick(0.100f, tel); // 0.60 s idle (>= 0.40 s)
    }
    ctrl.onMidiMessage(0xB0u, 47u, 70u); // Fast turn (+6 <= 8 from lastWiper) -> stays caught!
    ctrl.onMidiMessage(0xB0u, 47u, 76u);
    CHECK(ctrl.state().voices[0].lpCutoffHz > lpAt64 * 1.15f);
    CHECK(ctrl.hud().pickupAlphaQ8[2] == 0u);

    //    (b) Page-switch pot jump after >= 0.40 s idle (`76 -> 112`, gap 36 > 8 from `lastWiper`):
    //        un-catches cleanly, displays blurry pickup dot at 112, and causes ZERO audio jump!
    const float lpAt76 = ctrl.state().voices[0].lpCutoffHz;
    for (int i = 0; i < 5; ++i) {
        ctrl.tick(0.100f, tel); // 0.50 s idle (>= 0.40 s)
    }
    ctrl.onMidiMessage(0xB0u, 47u, 112u);
    ctrl.tick(0.016f, tel);
    CHECK(near(ctrl.state().voices[0].lpCutoffHz, lpAt76, 1.0e-4f));
    CHECK(ctrl.hud().pickupAlphaQ8[2] == 255u && ctrl.hud().pickupPos7[2] == 112u);

    //    (c) Cross-bank `CH 16` Macro (`FOLD 1 = CC 60`) idle gap & `0..2` bottom-stop deadzone
    //        (with zero Novation SysEx dependency — identical behavior over USB-C and 3.5 mm TRS!):
    ctrl.onMidiMessage(0xBFu, 60u, 0u); // Page 3 FOLD 1 caught at 0 (`lastWiper == 0`)
    for (int i = 0; i < 5; ++i) {
        ctrl.tick(0.100f, tel); // 0.50 s idle while player turns knob on Page 1 to 110
    }
    ctrl.onMidiMessage(0xBFu, 60u, 110u); // Return to Page 3 -> gap 110 > 8 -> un-catches!
    ctrl.tick(0.020f, tel);
    CHECK(ctrl.state().keyMod.foldDepth[0] == 0.0f);
    ctrl.onMidiMessage(0xBFu, 60u, 111u); // Uncaught pot dither at 111 -> still 0!
    CHECK(ctrl.state().keyMod.foldDepth[0] == 0.0f);

    ctrl.onMidiMessage(0xBFu, 84u, 2u); // Bottom-stop pot dither (2) on RISE 1 -> stays 1.0x!
    ctrl.onMidiMessage(0xBFu, 44u, 1u); // Bottom-stop pot dither (1) on DIVIDE 1 -> stays off!
    CHECK(near(ctrl.state().keyMod.voicePitchMul[0], 1.0f, 1.0e-5f));
    CHECK(ctrl.state().keyMod.rhythmMode[0] == 0u);
}

void testDriftScreenUxAndAccuracy() {
    std::printf(
        "Test 29: DRIFT 139px geometry, steady active lanes, sub-bass/stutter & stall immunity\n");
    ruido::RuidoController ctrl;
    ctrl.reset();
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    CHECK(ctrl.state().global.masterRun);

    ruido::ScopeHudRenderer rend;
    rend.reset();

    // Configure OSC 1 = 0% locked, OSC 2 = 40% @ 18 Hz sub-bass, OSC 3 = 72%, OSC 4 = 50% with
    // active stutter-gate pulse (`stutterDepth[3] = 1.0f` + `stutterGateMask = 0x07u`).
    {
        ruido::EngineControlState st = ctrl.state();
        st.voices[0].drift = 0.00f;
        st.voices[0].frequencyHz = 110.0f;
        st.voices[0].amplitude = 0.70f;
        st.voices[0].muted = false;
        st.voices[1].drift = 0.40f;
        st.voices[1].frequencyHz = 18.0f; // Sub-25 Hz drone: MUST NOT dim on DRIFT!
        st.voices[1].amplitude = 0.70f;
        st.voices[1].muted = false;
        st.voices[2].drift = 0.72f;
        st.voices[2].frequencyHz = 165.0f;
        st.voices[2].amplitude = 0.70f;
        st.voices[2].muted = false;
        st.voices[3].drift = 0.50f;
        st.voices[3].frequencyHz = 220.0f;
        st.voices[3].amplitude = 0.70f;
        st.voices[3].muted = false;
        ctrl.loadLivePatch(ruido::encodePatchSnapshot(st));
    }

    // 1. Continuous background recording while on idle scope (`HudMode::None`):
    ruido::EngineTelemetry tel{};
    tel.peakLeft.store(0.35f);
    tel.peakRight.store(0.35f);
    tel.voiceDriftNorm[0].store(0.0f);
    tel.voiceDriftNorm[1].store(-0.45f * 0.40f);
    tel.voiceDriftNorm[2].store(0.52f * 0.72f);
    tel.voiceDriftNorm[3].store(-0.48f * 0.50f);
    std::array<ruido::ScopeFrame, 128> dummyWave{};
    for (int i = 0; i < 90; ++i) {
        ctrl.tick(0.030f, tel);
        rend.pushScopeSamples(dummyWave.data(), dummyWave.size());
        rend.prepareFrame(0.030f, ctrl.state(), ctrl.hud(), tel);
    }
    CHECK(ctrl.hud().mode == ruido::HudMode::None);

    // Open HOME 3/3 -> DRIFT and focus Knob3 (`OSC 3`), then inject a >65 ms `streamStalled` frame
    // (no `pushScopeSamples`) to verify live deflection does NOT falsely snap back to zero!
    for (int tap = 0; tap < 3; ++tap) {
        ctrl.onButtonEvent(ruido::ButtonId::Home, true);
        ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    }
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::VoiceDrift);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob3, 1);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob3, -1);
    CHECK(ctrl.hud().focusedKnob == 2u);
    for (int i = 0; i < 12; ++i) {
        ctrl.tick(0.030f, tel);
        rend.pushScopeSamples(dummyWave.data(), dummyWave.size());
        rend.prepareFrame(0.030f, ctrl.state(), ctrl.hud(), tel);
    }
    // Stall scope stream (`dtSec = 0.10f > 0.065f` without pushing audio samples):
    rend.prepareFrame(0.100f, ctrl.state(), ctrl.hud(), tel);

    ruido::EngineControlState stutterSt = ctrl.state();
    stutterSt.keyMod.stutterDepth[3] = 1.0f;
    tel.stutterGateMask.store(0x07u); // Bit 3 closed: OSC 4 must STILL stay steady-bright!
    for (int i = 0; i < 8; ++i) {
        rend.prepareFrame(0.025f, stutterSt, ctrl.hud(), tel);
    }

    std::array<uint16_t, 240u * 240u> fb{};
    rend.renderFullScreenStrips(fb.data());
    const auto g6At = [&](int x, int y) -> uint16_t {
        return (fb[static_cast<size_t>(y) * 240u + static_cast<size_t>(x)] >> 5u) & 0x3Fu;
    };

    // 2. Exact `y = 42..181` 1-to-1 geometry alignment (zero separator overhang):
    for (int sepX : {60, 120, 180}) {
        CHECK((g6At(sepX - 1, 41) + g6At(sepX, 41)) == 0u);
        CHECK((g6At(sepX - 1, 42) + g6At(sepX, 42)) > 0u);
        CHECK((g6At(sepX - 1, 181) + g6At(sepX, 181)) > 0u);
        CHECK((g6At(sepX - 1, 182) + g6At(sepX, 182)) == 0u);
    }
    // Populated background history reaches all the way to bottom row `y = 180` AND stalled top row
    // `y = 43` stays deflected away from center `x = 150` on OSC 3 (`+0.52` wander -> `x > 156`):
    int peakXTop3 = 150;
    int peakXBot3 = 150;
    for (int x = 126; x <= 174; ++x) {
        if (g6At(x, 43) > g6At(peakXTop3, 43)) {
            peakXTop3 = x;
        }
        if (g6At(x, 180) > g6At(peakXBot3, 180)) {
            peakXBot3 = x;
        }
    }
    CHECK(peakXTop3 >= 157);
    CHECK(peakXBot3 >= 157);
    CHECK(g6At(30, 41) == 0u && g6At(30, 42) > 0u && g6At(30, 181) > 0u && g6At(30, 182) == 0u);

    // 3. Steady 4-lane brightness hierarchy (unfocused OSC 1 0%, sub-bass OSC 2, and stutter-gated
    //    OSC 4 all stay active-bright; focused OSC 3 steps higher; muting OSC 2 dims ONLY OSC 2):
    const auto laneMeanRowPeakG6 = [&](int cx) -> float {
        uint32_t sum = 0u;
        for (int y = 48; y <= 175; ++y) {
            uint16_t mx = 0u;
            for (int x = cx - 24; x <= cx + 24; ++x) {
                const uint16_t g = g6At(x, y);
                if (g > mx) {
                    mx = g;
                }
            }
            sum += mx;
        }
        return static_cast<float>(sum) / 128.0f;
    };
    const float p1Active = laneMeanRowPeakG6(30);
    const float p2SubBass = laneMeanRowPeakG6(90);
    const float p3Focused = laneMeanRowPeakG6(150);
    const float p4Stutter = laneMeanRowPeakG6(210);
    CHECK(p1Active >= 16.0f && p2SubBass >= 15.0f && p4Stutter >= 15.0f);
    CHECK(std::fabs(p1Active - p2SubBass) < 4.0f);
    CHECK(std::fabs(p2SubBass - p4Stutter) < 4.0f);
    CHECK(p3Focused >= p2SubBass + 5.0f);

    // Steady mute on OSC 2 dims ONLY OSC 2 while OSC 1 & OSC 4 remain active-bright:
    ruido::EngineControlState mutedSt = stutterSt;
    mutedSt.voices[1].muted = true;
    for (int i = 0; i < 14; ++i) {
        rend.prepareFrame(0.030f, mutedSt, ctrl.hud(), tel);
    }
    rend.renderFullScreenStrips(fb.data());
    const float p2Muted = laneMeanRowPeakG6(90);
    CHECK(p2Muted < p2SubBass * 0.55f);
    CHECK(laneMeanRowPeakG6(30) >= 16.0f && laneMeanRowPeakG6(210) >= 15.0f);

    // 4. `ratioLockAmount = 1.0` (`LOCK` key held) zeroes `effectiveVoiceDrift01`:
    ruido::EngineControlState lockSt = ctrl.state();
    lockSt.keyMod.ratioLockAmount = 1.0f;
    CHECK(ruido::effectiveVoiceDrift01(lockSt, 2u) == 0.0f);
}

void testLatchedPageKnobFocusStandardTimeout() {
    std::printf(
        "[Test 30] Latched-page 1.5s knob-focus timeout restores step indicator & overview...\n");
    ruido::RuidoController ctrl;
    const ruido::EngineTelemetry tel{};
    const ruido::LfoSignalArray zeroLfos{};
    ruido::PreparedHudHeader hdr{};

    const auto checkHeader = [&](const char* expMain, const char* expSuffix, const char* expRight,
                                 bool expStepBadge) {
        ruido::prepareHudHeader(hdr, ctrl.state(), ctrl.hud(), zeroLfos, 0x0Fu, 0.0f, 0.0f);
        CHECK(std::strcmp(hdr.leftMain, expMain) == 0);
        CHECK(std::strcmp(hdr.leftSuffix, expSuffix) == 0);
        if (expRight != nullptr) {
            CHECK(std::strcmp(hdr.rightText, expRight) == 0);
        }
        CHECK(hdr.isStepBadgeText == expStepBadge);
    };

    // 1. HOME 1/3 (FREQUENCY): turn Knob 2 -> shows "FREQUENCY OSC 2" + Hz, then reverts at 1.5s
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    ctrl.tick(0.25f, tel);
    checkHeader("FREQUENCY", "", "1 / 3", true);

    ctrl.onEncoderDelta(ruido::EncoderId::Knob2, 8);
    CHECK(ctrl.hud().focusedKnob == 1u);
    CHECK(ctrl.hud().focusedColumnMask == 0x02u);
    checkHeader("FREQUENCY", " OSC 2", nullptr, false);

    // Still focused at 1.40 s (< kHudToastHoldSec = 1.50 s)
    for (int i = 0; i < 14; ++i) {
        ctrl.tick(0.10f, tel);
    }
    CHECK(ctrl.hud().focusedKnob == 1u);
    checkHeader("FREQUENCY", " OSC 2", nullptr, false);

    // Past 1.50 s -> focus clears, page stays latched at 100% opacity, "1 / 3" returns!
    ctrl.tick(0.15f, tel);
    CHECK(ctrl.hud().freqPageOpen && ctrl.hud().opacity >= 0.99f);
    CHECK(ctrl.hud().focusedKnob == ruido::kNoFocusedKnob);
    CHECK(ctrl.hud().focusedColumnMask == 0u);
    checkHeader("FREQUENCY", "", "1 / 3", true);

    // 2. Holding OCT- (FINE) while turning pins focus past 1.5s; 1.5s countdown starts on release
    ctrl.onButtonEvent(ruido::ButtonId::OctMinus, true);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 4);
    for (int i = 0; i < 20; ++i) {
        ctrl.tick(0.10f, tel); // 2.0 s while FINE is held
    }
    CHECK(ctrl.hud().focusedKnob == 0u);
    ctrl.onButtonEvent(ruido::ButtonId::OctMinus, false);
    for (int i = 0; i < 14; ++i) {
        ctrl.tick(0.10f, tel); // 1.4 s after release -> still focused
    }
    CHECK(ctrl.hud().focusedKnob == 0u);
    ctrl.tick(0.15f, tel); // > 1.5 s after release -> reverts to "1 / 3"
    CHECK(ctrl.hud().focusedKnob == ruido::kNoFocusedKnob);
    checkHeader("FREQUENCY", "", "1 / 3", true);

    // 3. HOME 2/3 (DUTY), HOME 3/3 (DRIFT), EDIT 1/2 (LEVELS), EDIT 2/2 (PAN) all revert at 1.5s
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob3, 8);
    checkHeader("DUTY", " OSC 3", nullptr, false);
    for (int i = 0; i < 16; ++i) {
        ctrl.tick(0.10f, tel);
    }
    checkHeader("DUTY", "", "2 / 3", true);

    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob4, 8);
    checkHeader("DRIFT", " OSC 4", nullptr, false);
    for (int i = 0; i < 16; ++i) {
        ctrl.tick(0.10f, tel);
    }
    checkHeader("DRIFT", "", "3 / 3", true);

    ctrl.onButtonEvent(ruido::ButtonId::Edit, true);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, false);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob1, 8);
    checkHeader("EDIT LEVELS", " OSC 1", nullptr, false);
    for (int i = 0; i < 16; ++i) {
        ctrl.tick(0.10f, tel);
    }
    checkHeader("EDIT LEVELS", "", "1 / 2", true);

    ctrl.onButtonEvent(ruido::ButtonId::Edit, true);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, false);
    ctrl.onEncoderDelta(ruido::EncoderId::Knob2, 8);
    checkHeader("EDIT PAN", " OSC 2", nullptr, false);
    for (int i = 0; i < 16; ++i) {
        ctrl.tick(0.10f, tel);
    }
    checkHeader("EDIT PAN", "", "2 / 2", true);

    // 4. Verify smooth 150 ms (75 ms fade-out + 75 ms bloom-in) pixel transition in
    //    ScopeHudRenderer across the 1.5 s timeout (left screen title stays rock-steady at 63/63):
    ruido::ScopeHudRenderer rend;
    std::array<uint16_t, 240u * 24u> hdrStrip{};
    const auto maxBandG6 = [&](int x0, int x1) -> uint16_t {
        rend.renderStrip(0u, 24u, hdrStrip.data());
        uint16_t maxG6 = 0u;
        for (int y = 0; y < 24; ++y) {
            for (int x = x0; x <= x1; ++x) {
                const uint16_t px =
                    hdrStrip[static_cast<size_t>(y) * 240u + static_cast<size_t>(x)];
                const uint16_t g6 = (px >> 5u) & 0x3Fu;
                if (g6 > maxG6) {
                    maxG6 = g6;
                }
            }
        }
        return maxG6;
    };

    ctrl.onButtonEvent(ruido::ButtonId::Home, true); // Dismiss EDIT to idle
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true); // Open HOME 1/3 (FREQUENCY)
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    for (int i = 0; i < 12; ++i) {
        ctrl.tick(0.016f, tel);
        rend.prepareFrame(0.016f, ctrl.state(), ctrl.hud(), tel);
    }
    CHECK(maxBandG6(10, 80) == 63u);   // "FREQUENCY" title at 100% white
    CHECK(maxBandG6(195, 232) >= 38u); // "1 / 3" step badge settled

    // Turn Knob 2: immediate zero-latency readout on touch (" OSC 2" + live Hz right away)
    ctrl.onEncoderDelta(ruido::EncoderId::Knob2, 8);
    ctrl.tick(0.025f, tel);
    rend.prepareFrame(0.025f, ctrl.state(), ctrl.hud(), tel);
    const uint16_t focusedRightPeak = maxBandG6(150, 232);
    const uint16_t focusedSuffixPeak = maxBandG6(94, 136); // " OSC 2"
    CHECK(maxBandG6(10, 80) == 63u);
    CHECK(focusedRightPeak >= 40u);
    CHECK(focusedSuffixPeak >= 24u);

    // Advance straight to the 1.5 s timeout expiration frame, then step +35 ms, +75 ms, +160 ms:
    while (ctrl.hud().focusedKnob != ruido::kNoFocusedKnob) {
        ctrl.tick(0.010f, tel);
        if (ctrl.hud().focusedKnob != ruido::kNoFocusedKnob) {
            rend.prepareFrame(0.010f, ctrl.state(), ctrl.hud(), tel);
        }
    }
    // First 35 ms after timeout: outgoing " OSC 2" + Hz smoothly fading (not hard-cut!)
    rend.prepareFrame(0.035f, ctrl.state(), ctrl.hud(), tel);
    const uint16_t expMidRight = maxBandG6(150, 232);
    const uint16_t expMidSuffix = maxBandG6(94, 136);
    CHECK(expMidRight >= 10u && expMidRight < focusedRightPeak);
    CHECK(expMidSuffix >= 6u && expMidSuffix < focusedSuffixPeak);
    CHECK(maxBandG6(10, 80) == 63u);

    // +75 ms after timeout: zero-crossing handover between Hz readout and "1 / 3"
    ctrl.tick(0.040f, tel);
    rend.prepareFrame(0.040f, ctrl.state(), ctrl.hud(), tel);
    CHECK(maxBandG6(94, 232) <= 2u);
    CHECK(maxBandG6(10, 80) == 63u);

    // +115 ms after timeout: "1 / 3" mid-bloom while " OSC 2" stays gone
    ctrl.tick(0.040f, tel);
    rend.prepareFrame(0.040f, ctrl.state(), ctrl.hud(), tel);
    const uint16_t expMidIn = maxBandG6(195, 232);
    CHECK(expMidIn >= 10u && expMidIn < 42u);
    CHECK(maxBandG6(94, 136) == 0u);

    // +165 ms after timeout: "1 / 3" fully restored
    ctrl.tick(0.050f, tel);
    rend.prepareFrame(0.050f, ctrl.state(), ctrl.hud(), tel);
    CHECK(maxBandG6(195, 232) >= 38u);
    CHECK(maxBandG6(94, 136) == 0u);
    CHECK(maxBandG6(10, 80) == 63u);
}

void testLiveAudioScreenTransitionZeroScopeBleed() {
    std::printf(
        "[Test 31] Live-audio screen-to-screen transitions have zero oscilloscope bleed...\n");
    ruido::DroneEngine eng;
    eng.init(ruido::kBaseSampleRate);
    ruido::RuidoController ctrl;
    ctrl.attachControlBus(&eng.controlBus());
    const auto& tel = eng.telemetry();
    ruido::ScopeHudRenderer rend;
    std::array<float, ruido::kBlockFrames> outL{};
    std::array<float, ruido::kBlockFrames> outR{};
    std::array<uint16_t, 240u * 136u> centerStrip{};

    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, true);
    ctrl.onButtonEvent(ruido::ButtonId::PlayStop, false);
    CHECK(ctrl.state().global.masterRun);

    const auto pumpStep = [&](float dtSec) {
        eng.snapParametersToLatest();
        for (int b = 0; b < 8; ++b) {
            eng.processBlock(outL.data(), outR.data(), ruido::kBlockFrames);
            rend.ingestScopeRing(eng.scopeBuffer());
        }
        ctrl.tick(dtSec, tel);
        rend.prepareFrame(dtSec, ctrl.state(), ctrl.hud(), tel);
    };

    const auto measureCenterPeakG6 = [&]() -> uint16_t {
        rend.renderStrip(40u, 136u, centerStrip.data());
        uint16_t maxG6 = 0u;
        for (uint16_t px : centerStrip) {
            const uint16_t g6 = (px >> 5u) & 0x3Fu;
            if (g6 > maxG6) {
                maxG6 = g6;
            }
        }
        return maxG6;
    };

    // 1. Dismiss "AUDIO ON" toast, then open HOME 1/3 (FREQUENCY): live scope is visible
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    for (int i = 0; i < 12; ++i) {
        pumpStep(0.016f);
    }
    CHECK(ctrl.hud().freqPageOpen && ctrl.hud().knobBank == ruido::KnobBankMode::Frequency);
    const uint16_t liveScopePeakG6 = measureCenterPeakG6();
    CHECK(liveScopePeakG6 >= 18u);

    // 2. HOME 1/3 (FREQUENCY, scope) -> HOME 2/3 (DUTY, non-scope):
    //    Oscilloscope fades out in the first 75 ms so handover reaches black before DUTY blooms.
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::PulseWidth);
    pumpStep(0.075f);
    CHECK(measureCenterPeakG6() <= 4u);
    for (int i = 0; i < 8; ++i) {
        pumpStep(0.016f);
    }

    // 3. HOME 2/3 (DUTY) -> HOME 3/3 (DRIFT) (non-scope -> non-scope):
    //    Zero live oscilloscope bleed across the entire 150 ms transition!
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    CHECK(ctrl.hud().knobBank == ruido::KnobBankMode::VoiceDrift);
    pumpStep(0.075f);
    CHECK(measureCenterPeakG6() <= 4u);
    for (int i = 0; i < 8; ++i) {
        pumpStep(0.016f);
    }

    // 3b. HOME 3/3 (DRIFT, non-scope) -> HOME 1/3 (FREQUENCY, scope) via SELECT CCW:
    //     Outgoing DRIFT fades to black at +75 ms before live oscilloscope blooms back in!
    ctrl.onEncoderDelta(ruido::EncoderId::Select, -8);
    CHECK(ctrl.hud().freqPageOpen && ctrl.hud().knobBank == ruido::KnobBankMode::Frequency);
    pumpStep(0.075f);
    CHECK(measureCenterPeakG6() <= 4u);
    for (int i = 0; i < 8; ++i) {
        pumpStep(0.016f);
    }
    CHECK(measureCenterPeakG6() >= 18u);

    // 4. FX -> EDIT LEVELS & SEL -> GLOBAL CONFIG (non-scope -> non-scope):
    ctrl.onButtonEvent(ruido::ButtonId::Fx, true);
    ctrl.onButtonEvent(ruido::ButtonId::Fx, false);
    for (int i = 0; i < 12; ++i) {
        pumpStep(0.016f);
    }
    ctrl.onButtonEvent(ruido::ButtonId::Edit, true);
    ctrl.onButtonEvent(ruido::ButtonId::Edit, false);
    pumpStep(0.075f);
    CHECK(measureCenterPeakG6() <= 4u);
    for (int i = 0; i < 10; ++i) {
        pumpStep(0.016f);
    }

    ctrl.onButtonEvent(ruido::ButtonId::Sel, true);
    ctrl.onButtonEvent(ruido::ButtonId::Sel, false);
    for (int i = 0; i < 12; ++i) {
        pumpStep(0.016f);
    }
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, true);
    ctrl.onButtonEvent(ruido::ButtonId::GloRight, false);
    pumpStep(0.075f);
    CHECK(measureCenterPeakG6() <= 4u);
    for (int i = 0; i < 10; ++i) {
        pumpStep(0.016f);
    }

    // 5. Dismiss GLOBAL CONFIG via HOME back to clean idle oscilloscope:
    ctrl.onButtonEvent(ruido::ButtonId::Home, true);
    ctrl.onButtonEvent(ruido::ButtonId::Home, false);
    for (int i = 0; i < 12; ++i) {
        pumpStep(0.016f);
    }
    CHECK(ctrl.hud().mode == ruido::HudMode::None);
    CHECK(measureCenterPeakG6() >= 18u);
}

} // namespace

int main() {
    std::printf("=== Ruido Milestone 2 Monochrome CRT & Sans-Serif HUD Verification ===\n");
    testMemoryFootprint();
    testTwoHandErgonomicsAndLinearGears();
    testAllControlsDisplayOnScreen();
    testButtonsOctavesKeybedAndPressure();
    testHudEnvelopeAndVaribrightLeds();
    testMonochromeCrtScanlineAndUncompressedWave();
    testPerVoiceLfoPageAndHudGraph();
    testBootIntroCrtSequence();
    testRailCouplingHudAnalyzer();
    testPlayStopFreezesAllVisualsAndLeds();
    testMultiKnobAndMultiKeyColumnSpotlight();
    testAutoRuidoPatchAndUndo();
    testAudioOffDimsAllFeatureVisualizations();
    testRecKeyLoopFlowAndVisuals();
    ruido_test::runUnified150msFadesAndRateSplitHeaderTests(check);
    ruido_test::runGlobalFiveModesAndConfigMenuTests(check);
    ruido_test::runEditChannelDrivePageAndAmpGraphTests(check);
    ruido_test::runKeyboardModelAndLiveMixerTests(check);
    ruido_test::runRhythmLabAndMidiClockTests(check);
    ruido_test::runFm1PanelIoAndLedModulatorTests(check);
    testExternalMidiSynthCcAndThreeKeyboardPadMap();
    testTwoWayMidiControllerSync();
    testCentralizedScreenTransitionsAndFaceplateConsoleMap();
    testDriftScreenUxAndAccuracy();
    testLatchedPageKnobFocusStandardTimeout();
    testLiveAudioScreenTransitionZeroScopeBleed();

    if (gFailures == 0) {
        std::printf("\nALL UI & CONTROLLER VERIFICATION GATES PASSED (0 failures).\n");
        return 0;
    }
    std::fprintf(stderr, "\nFAILED with %d error(s).\n", gFailures);
    return 1;
}
