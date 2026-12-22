#pragma once

#include "core/ControlSurface.h"
#include "core/Parameters.h"
#include "ui/HudAutoPatchView.h"
#include "ui/HudKeyLoopView.h"

#include <array>
#include <cstdint>

namespace ruido {

inline constexpr std::array<float, kNumSnapshots> kSceneNodeX = {48.0f, 96.0f, 144.0f, 192.0f};

// Container-free scanline-composited Spatial Scene UX overlays (`0 B` framebuffer RAM):
//  1. `SAVE` 3-step screen (`SAVE SCENE 1 / 3` <-> `DELETE SCENE 2 / 3` <-> `INIT SCENE 3 / 3`):
//     1-line muted action subtitle, open 4-slot status columns (`ACTIVE` / `SAVED` / `EMPTY`),
//     shared `topY = 92` 27-key FM-1 diagram + `"SCENE"` bracket (pure blinking on `Keys 9-12`),
//     and calm 2-line action guidance.
//  2. Clean-Scope Momentary `PRESETS` 4-Key `SCENE` Morph Screen: renders only the 4 Scene key
//     capsules (`1-4`) with uniform full-height LED diffuser slits (zero pressure bars, zero
//     other keyboard keys) plus 2-line `SHIFT` location guidance below.
class HudSceneView {
  public:
    void reset() noexcept;
    void clearImmediate() noexcept;

    bool isSaveActive(const HudState& hud) const noexcept {
        return hud.opacity > 0.004f && !hud.shiftHeld &&
               (hud.saveArmed || (hud.mode == HudMode::SaveArmed && hud.opacity >= 0.99f));
    }

    bool isPresetSceneActive(const HudState& hud) const noexcept {
        return hud.opacity > 0.004f && !hud.shiftHeld && !hud.saveArmed &&
               !hasPinnedPageOpen(hud) && !hasSnapshotResultToast(hud) &&
               hud.mode == HudMode::SnapshotSlot;
    }

    bool isAutoPatchActive(const HudState& hud) const noexcept {
        return HudAutoPatchView::isActive(hud);
    }

    bool isKeyLoopActive(const HudState& hud) const noexcept {
        return HudKeyLoopView::isActive(hud);
    }

    bool hasResidualPhase() const noexcept {
        return savePhase_ > 0.002f || morphPhase_ > 0.002f || autoPatch_.hasResidualPhase() ||
               keyLoop_.hasResidualPhase();
    }

    float savePhase() const noexcept { return savePhase_; }
    float morphPhase() const noexcept { return morphPhase_; }
    float autoPatchPhase() const noexcept { return autoPatch_.phase(); }
    float keyLoopPhase() const noexcept { return keyLoop_.phase(); }

    void update(float dtClamped, const EngineControlState& control,
                const HudState& effectiveHud) noexcept;

    void compositeSaveStrip(int y0, int y1, uint8_t* lumBuf, uint8_t alpha8,
                            const HudState& frameHud,
                            void (*coProcYield)() noexcept = nullptr) const noexcept;

    void compositePresetSceneStrip(int y0, int y1, uint8_t* lumBuf, uint8_t alpha8,
                                   const HudState& frameHud,
                                   void (*coProcYield)() noexcept = nullptr) const noexcept;

    void compositeAutoPatchStrip(int y0, int y1, uint16_t stripHeight, uint8_t* lumBuf,
                                 uint16_t* linScratch, uint8_t uiAlpha8, uint8_t vizAlpha8,
                                 const EngineControlState& control, const HudState& frameHud,
                                 const LfoSignalArray& lfoOutput,
                                 const std::array<float, kNumOscillators>& voicePeak,
                                 void (*coProcYield)() noexcept = nullptr) const noexcept {
        autoPatch_.compositeStrip(y0, y1, stripHeight, lumBuf, linScratch, uiAlpha8, vizAlpha8,
                                  control, frameHud, lfoOutput, voicePeak, coProcYield);
    }

    void compositeAllStrips(int y0, int y1, uint16_t stripHeight, uint8_t* lumBuf,
                            uint16_t* linScratch, float hudAlpha01, float vizGain01,
                            const EngineControlState& control, const HudState& frameHud,
                            const LfoSignalArray& lfoOutput,
                            const std::array<float, kNumOscillators>& voicePeak,
                            void (*coProcYield)() noexcept = nullptr) const noexcept;

  private:
    HudAutoPatchView autoPatch_{};
    HudKeyLoopView keyLoop_{};
    std::array<float, kNumSnapshots> sceneKeyGlow_{};
    float savePhase_ = 0.0f;
    float morphPhase_ = 0.0f;
    uint8_t latchedOccupiedMask_ = 0x0Fu;
    uint8_t latchedSlot_ = 0u;
    SavePageMode latchedPageMode_ = SavePageMode::Store;
    bool primed_ = false;
};

} // namespace ruido
