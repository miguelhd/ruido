#pragma once

#include "core/ControlSurface.h"
#include "core/DspMath.h"
#include "core/LfoMath.h"
#include "ui/GraphStyle.h"
#include "ui/HudAutoPatchPrimitives.h"
#include "ui/HudKeybedView.h"
#include "ui/MonoCanvas.h"

#include <array>
#include <cstdint>
#include <cstring>

namespace ruido {

// Monochrome 3D polyhedral D20 die for Automatic Ruido Patch (ambient smoke + CRT photon edges)
class HudAutoPatchView {
  public:
    static bool isActive(const HudState& hud) noexcept {
        if (hud.opacity <= 0.004f) {
            return false;
        }
        const bool shiftBlocks = hud.shiftHeld && !(hud.mode == HudMode::AutoPatch &&
                                                    hud.shiftFocus == ShiftFocus::Undo);
        if (shiftBlocks || hud.mode == HudMode::ShiftMap) {
            return false;
        }
        return hud.arpPageOpen || (hud.mode == HudMode::AutoPatch && hud.opacity >= 0.99f);
    }

    void reset() noexcept {
        phase_ = 0.0f;
        tumbleT_ = 1.0f;
        idlePhase_ = 0.0f;
        startPitch_ = arp_die::kPoses[0].pitchTurns;
        startYaw_ = arp_die::kPoses[0].yawTurns;
        startRoll_ = arp_die::kPoses[0].rollTurns;
        tgtPitch_ = arp_die::kPoses[0].pitchTurns;
        tgtYaw_ = arp_die::kPoses[0].yawTurns;
        tgtRoll_ = arp_die::kPoses[0].rollTurns;
        lastRollSeq_ = 0u;
        lastRollNum_ = 0u;
        primed_ = false;
    }

    void clearImmediate() noexcept { reset(); }

    bool hasResidualPhase() const noexcept { return phase_ > 0.002f; }

    float phase() const noexcept { return phase_; }

    bool isTumbling() const noexcept { return tumbleT_ < 0.999f; }

    void update(float dtClamped, const EngineControlState& control,
                const HudState& effectiveHud) noexcept {
        const bool active = isActive(effectiveHud);
        const float target = active ? 1.0f : 0.0f;
        const float tau = active ? 0.055f : 0.075f;
        const float alpha = 1.0f - fastExpNeg(dtClamped / tau);
        phase_ += (target - phase_) * alpha;
        if (!effectiveHud.arpPageOpen) {
            primed_ = false;
        }
        if (!active && phase_ < 0.002f) {
            phase_ = 0.0f;
            return;
        }

        if (active && !primed_) {
            primed_ = true;
            lastRollSeq_ = effectiveHud.arpRollSeq;
            lastRollNum_ = effectiveHud.arpRollNum;
            const arp_die::DiePose& p = arp_die::kPoses[effectiveHud.arpRollNum % 6u];
            if (effectiveHud.shiftFocus == ShiftFocus::Undo) {
                const arp_die::DiePose& prev = arp_die::kPoses[(effectiveHud.arpRollNum + 1u) % 6u];
                float dYaw = arp_die::wrapSignedTurns(p.yawTurns - prev.yawTurns);
                while (dYaw > -0.42f) {
                    dYaw -= 1.0f;
                }
                startPitch_ = prev.pitchTurns;
                startYaw_ = prev.yawTurns;
                startRoll_ = prev.rollTurns;
                tgtPitch_ =
                    prev.pitchTurns + arp_die::wrapSignedTurns(p.pitchTurns - prev.pitchTurns);
                tgtYaw_ = prev.yawTurns + dYaw;
                tgtRoll_ = prev.rollTurns + arp_die::wrapSignedTurns(p.rollTurns - prev.rollTurns);
                tumbleT_ = 0.0f;
            } else {
                startPitch_ = p.pitchTurns;
                startYaw_ = p.yawTurns;
                startRoll_ = p.rollTurns;
                tgtPitch_ = p.pitchTurns;
                tgtYaw_ = p.yawTurns;
                tgtRoll_ = p.rollTurns;
                tumbleT_ = 1.0f;
            }
        } else if (active && effectiveHud.arpRollSeq != lastRollSeq_) {
            const arp_die::DiePose& p = arp_die::kPoses[effectiveHud.arpRollNum % 6u];
            const float ease = arp_die::easeOutQuad(tumbleT_);
            const float curPitch =
                arp_die::wrapSignedTurns(startPitch_ + ease * (tgtPitch_ - startPitch_));
            const float curYaw = arp_die::wrapSignedTurns(startYaw_ + ease * (tgtYaw_ - startYaw_));
            const float curRoll =
                arp_die::wrapSignedTurns(startRoll_ + ease * (tgtRoll_ - startRoll_) +
                                         arp_die::rollArcOffset(tumbleT_, startYaw_, tgtYaw_));

            const bool isUndo = (effectiveHud.shiftFocus == ShiftFocus::Undo) ||
                                (effectiveHud.arpRollNum < lastRollNum_);
            lastRollSeq_ = effectiveHud.arpRollSeq;
            lastRollNum_ = effectiveHud.arpRollNum;

            float dYaw = arp_die::wrapSignedTurns(p.yawTurns - curYaw);
            if (!isUndo) {
                while (dYaw < 0.42f) {
                    dYaw += 1.0f;
                }
            } else {
                while (dYaw > -0.42f) {
                    dYaw -= 1.0f;
                }
            }
            const float dPitch = arp_die::wrapSignedTurns(p.pitchTurns - curPitch);
            const float dRoll = arp_die::wrapSignedTurns(p.rollTurns - curRoll);

            startPitch_ = curPitch;
            startYaw_ = curYaw;
            startRoll_ = curRoll;
            tgtPitch_ = curPitch + dPitch;
            tgtYaw_ = curYaw + dYaw;
            tgtRoll_ = curRoll + dRoll;
            tumbleT_ = 0.0f;
        }

        if (tumbleT_ < 1.0f) {
            tumbleT_ += dtClamped * (1.0f / arp_die::kTumbleDurationSec);
            if (tumbleT_ >= 1.0f) {
                tumbleT_ = 1.0f;
            }
        }

        if (control.global.masterRun) {
            idlePhase_ = wrapLfoPhase01(idlePhase_ + dtClamped * 0.16f);
        }
    }

    void compositeStrip(int y0, int y1, uint16_t stripHeight, uint8_t* lumBuf, uint16_t* linScratch,
                        uint8_t uiAlpha8, uint8_t vizAlpha8, const EngineControlState& control,
                        const HudState& frameHud, const LfoSignalArray& lfoOutput,
                        const std::array<float, kNumOscillators>& voicePeak,
                        void (*coProcYield)() noexcept = nullptr) const noexcept {
        (void)control;
        (void)lfoOutput;
        (void)voicePeak;
        if (lumBuf == nullptr || uiAlpha8 < 2u || phase_ <= 0.002f) {
            return;
        }
        const float pEnv = smoothstep01(phase_);
        const uint8_t effUiAlpha8 = scaleAlpha8(uiAlpha8, pEnv);
        if (effUiAlpha8 < 2u) {
            return;
        }
        const uint8_t effVizAlpha8 = scaleAlpha8(vizAlpha8, pEnv);

        const MonoStripCanvas uiCanvas{lumBuf, y0, y1, effUiAlpha8};
        const MonoStripCanvas vizCanvas{lumBuf, y0, y1, effVizAlpha8};
        const float pulse01 = static_cast<float>(frameHud.arpPulseQ8) * (1.0f / 255.0f);

        if (effVizAlpha8 >= 2u) {
            // 1. Ambient CRT smoke aura behind/around die
            if (y1 > 24 && y0 < 184) {
                arp_die::drawAmbientSmokeAura(vizCanvas, pulse01, coProcYield);
                if (coProcYield != nullptr) {
                    coProcYield();
                }
            }

            // 2. Soft atmospheric facets + continuous photon filaments + rounded corners
            if (y1 > 28 && y0 < 180) {
                const float subtleMotion = tumbleT_ * evalAnalogSine(idlePhase_) * (1.6f / 360.0f);
                const float settleCos =
                    tumbleT_ * evalAnalogSine(wrapLfoPhase01(idlePhase_ + 0.25f)) * (1.4f / 360.0f);
                const float ease = arp_die::easeOutQuad(tumbleT_);
                const float curPitch =
                    startPitch_ + ease * (tgtPitch_ - startPitch_) + subtleMotion;
                const float curYaw = startYaw_ + ease * (tgtYaw_ - startYaw_) + settleCos;
                const float curRoll = startRoll_ + ease * (tgtRoll_ - startRoll_) +
                                      arp_die::rollArcOffset(tumbleT_, startYaw_, tgtYaw_);
                const float alphaScale = static_cast<float>(effVizAlpha8) * (1.0f / 255.0f);

                const arp_die::Mat3 rot = arp_die::makeEulerMat3(curPitch, curYaw, curRoll);
                std::array<arp_die::ProjectedCorner, 12> pts{};
                std::array<float, 12> rotZ{};
                for (size_t i = 0u; i < 12u; ++i) {
                    const arp_die::Vec3 rv = arp_die::mulMat3(rot, arp_die::kVertices[i]);
                    rotZ[i] = rv.z;
                    pts[i] = arp_die::projectPoint(rv);
                }
                std::array<float, 20> faceVis{};
                std::array<arp_die::Vec3, 20> rotNorm{};
                for (size_t f = 0u; f < 20u; ++f) {
                    rotNorm[f] = arp_die::mulMat3(rot, arp_die::kFaceNormals[f]);
                    faceVis[f] = smoothstep01(
                        (rotNorm[f].z - (arp_die::kFrontFaceNzThresh - 0.22f)) * (1.0f / 0.44f));
                }

                for (size_t f = 0u; f < 20u; ++f) {
                    if (faceVis[f] <= 0.01f) {
                        continue;
                    }
                    const arp_die::Vec3& rn = rotNorm[f];
                    const float ndotl =
                        clampf(-0.18f * rn.x - 0.58f * rn.y + 0.79f * rn.z, 0.0f, 1.0f);
                    const float facetAlpha = (2.5f + 19.0f * ndotl * ndotl + 5.0f * ndotl) *
                                             faceVis[f] * (1.0f + 0.20f * pulse01);
                    const auto& fv = arp_die::kFaces[f];
                    arp_die::shadeFrontFacet(vizCanvas, pts[fv[0]].sx, pts[fv[0]].sy, pts[fv[1]].sx,
                                             pts[fv[1]].sy, pts[fv[2]].sx, pts[fv[2]].sy,
                                             facetAlpha);
                    if (coProcYield != nullptr && (f & 3u) == 3u) {
                        coProcYield();
                    }
                }

                if (linScratch != nullptr) {
                    std::memset(linScratch, 0,
                                static_cast<size_t>(stripHeight) * kDisplayWidth *
                                    sizeof(uint16_t));
                    if (coProcYield != nullptr) {
                        coProcYield();
                    }

                    if (tumbleT_ < 0.995f && tumbleT_ > 0.02f) {
                        const float fadeWindow =
                            1.0f -
                            smoothstep01(clampf((tumbleT_ - 0.65f) * (1.0f / 0.35f), 0.0f, 1.0f));
                        if (fadeWindow > 0.02f) {
                            drawTrailEdgesAt(y0, y1, linScratch,
                                             clampf(tumbleT_ - 0.14f, 0.0f, 1.0f),
                                             46.0f * fadeWindow * alphaScale, coProcYield);
                            if (coProcYield != nullptr) {
                                coProcYield();
                            }
                            drawTrailEdgesAt(y0, y1, linScratch,
                                             clampf(tumbleT_ - 0.07f, 0.0f, 1.0f),
                                             94.0f * fadeWindow * alphaScale, coProcYield);
                        }
                    }
                    if (coProcYield != nullptr) {
                        coProcYield();
                    }

                    std::array<float, 12> vertMaxEnergy{};
                    std::array<float, 12> vertMaxVis{};
                    for (size_t e = 0u; e < 30u; ++e) {
                        const arp_die::DieEdge& edge = arp_die::kEdges[e];
                        const float vis = (faceVis[edge.faceA] > faceVis[edge.faceB])
                                              ? faceVis[edge.faceA]
                                              : faceVis[edge.faceB];
                        const float midZ = 0.5f * (rotZ[edge.a] + rotZ[edge.b]);
                        const float depth01 = clampf((midZ + 0.85f) * (1.0f / 1.70f), 0.0f, 1.0f);
                        const float energy = ((58.0f + 22.0f * depth01) +
                                              vis * (88.0f + 125.0f * depth01 +
                                                     (40.0f + 35.0f * depth01) * pulse01)) *
                                             alphaScale;
                        arp_die::splatPhotonEdge(y0, y1, linScratch, pts[edge.a].sx, pts[edge.a].sy,
                                                 pts[edge.b].sx, pts[edge.b].sy, energy,
                                                 0.17f * vis);
                        if (energy > vertMaxEnergy[edge.a]) {
                            vertMaxEnergy[edge.a] = energy;
                        }
                        if (energy > vertMaxEnergy[edge.b]) {
                            vertMaxEnergy[edge.b] = energy;
                        }
                        if (vis > vertMaxVis[edge.a]) {
                            vertMaxVis[edge.a] = vis;
                        }
                        if (vis > vertMaxVis[edge.b]) {
                            vertMaxVis[edge.b] = vis;
                        }
                        if (coProcYield != nullptr && (e & 7u) == 7u) {
                            coProcYield();
                        }
                    }

                    for (size_t i = 0u; i < 12u; ++i) {
                        const float vEnergy = vertMaxEnergy[i];
                        if (vEnergy <= 1.0f) {
                            continue;
                        }
                        const float pull = 0.55f * (0.35f + 0.65f * vertMaxVis[i]);
                        const float toCx = arp_die::kCenterX - pts[i].sx;
                        const float toCy = arp_die::kCenterY - pts[i].sy;
                        const float toLen2 = toCx * toCx + toCy * toCy;
                        float rx = pts[i].sx;
                        float ry = pts[i].sy;
                        if (toLen2 > 4.0f) {
                            const float invL = fastInvSqrt(toLen2);
                            rx += toCx * invL * pull;
                            ry += toCy * invL * pull;
                        }
                        arp_die::splatRoundedCorner(y0, y1, linScratch, rx, ry, vEnergy * 0.86f,
                                                    0.14f * vertMaxVis[i]);
                        if (coProcYield != nullptr && i == 5u) {
                            coProcYield();
                        }
                    }
                    if (coProcYield != nullptr) {
                        coProcYield();
                    }

                    screenBlendLinearStrip(stripHeight, 26u, 214u, linScratch, lumBuf, coProcYield);
                }
            }

            // 3. Roll history trail dots
            drawRollHistoryRow(vizCanvas, frameHud);
        }

        // 4. Scoped bottom action legend
        if (y1 > 200 && y0 < 234) {
            const char* primaryLine = control.global.masterRun ? "TAP ARP FOR A NEW RANDOM SOUND"
                                                               : "PRESS PLAY TO START AUDIO";
            if (frameHud.arpUndoCount > 0u) {
                uiCanvas.drawSansCentered(kFontSansSmall, static_cast<int>(kDisplayWidth / 2u),
                                          kKeybedFooterLine1Y, primaryLine, kKeybedFooterLine1Lum,
                                          0);
                uiCanvas.drawSansCentered(kFontSansSmall, static_cast<int>(kDisplayWidth / 2u),
                                          kKeybedFooterLine2Y, "SHIFT + ARP TO UNDO",
                                          kKeybedFooterLine2Lum, 0);
            } else {
                uiCanvas.drawSansCentered(kFontSansSmall, static_cast<int>(kDisplayWidth / 2u),
                                          kKeybedFooterSingleY, primaryLine, kKeybedFooterLine1Lum,
                                          0);
            }
        }
    }

  private:
    void drawTrailEdgesAt(int y0, int y1, uint16_t* linScratch, float tParam, float energy,
                          void (*coProcYield)() noexcept = nullptr) const noexcept {
        if (energy <= 0.5f) {
            return;
        }
        const float ease = arp_die::easeOutQuad(tParam);
        const float p = startPitch_ + ease * (tgtPitch_ - startPitch_);
        const float y = startYaw_ + ease * (tgtYaw_ - startYaw_);
        const float r = startRoll_ + ease * (tgtRoll_ - startRoll_) +
                        arp_die::rollArcOffset(tParam, startYaw_, tgtYaw_);
        const arp_die::Mat3 rot = arp_die::makeEulerMat3(p, y, r);

        std::array<arp_die::ProjectedCorner, 12> pts{};
        for (size_t i = 0u; i < 12u; ++i) {
            pts[i] = arp_die::projectPoint(arp_die::mulMat3(rot, arp_die::kVertices[i]));
        }
        std::array<bool, 20> faceFront{};
        for (size_t f = 0u; f < 20u; ++f) {
            faceFront[f] =
                arp_die::mulMat3(rot, arp_die::kFaceNormals[f]).z > arp_die::kFrontFaceNzThresh;
        }
        for (size_t e = 0u; e < 30u; ++e) {
            const arp_die::DieEdge& edge = arp_die::kEdges[e];
            if (faceFront[edge.faceA] != faceFront[edge.faceB]) {
                arp_die::splatPhotonEdge(y0, y1, linScratch, pts[edge.a].sx, pts[edge.a].sy,
                                         pts[edge.b].sx, pts[edge.b].sy, energy, 0.14f);
            }
            if (coProcYield != nullptr && e == 14u) {
                coProcYield();
            }
        }
    }

    static void drawRollHistoryRow(const MonoStripCanvas& canvas,
                                   const HudState& frameHud) noexcept {
        constexpr float kHistY = 186.0f;
        if (canvas.y1 <= static_cast<int>(kHistY) - 6 ||
            canvas.y0 >= static_cast<int>(kHistY) + 6) {
            return;
        }
        const uint8_t histCount = (frameHud.arpUndoCount < 12u) ? frameHud.arpUndoCount : 12u;
        const int totalDots = static_cast<int>(histCount) + 1;
        const float spacing = 9.0f;
        const float startX = 120.0f - 0.5f * static_cast<float>(totalDots - 1) * spacing;
        if (totalDots > 1) {
            canvas.drawHorizontalFilament(startX,
                                          startX + static_cast<float>(totalDots - 1) * spacing,
                                          kHistY, 16.0f, 0.5f, true);
        }
        for (int i = 0; i < totalDots; ++i) {
            const float dx = startX + static_cast<float>(i) * spacing;
            const bool isCurrent = (i == totalDots - 1);
            if (isCurrent) {
                canvas.drawLfoPhaseBeacon(dx, kHistY, 0.92f, 0.65f);
            } else {
                canvas.drawOpticalBead(dx, kHistY, (i == 0) ? 0.42f : 0.25f, 1.7f);
            }
        }
    }

    float phase_ = 0.0f;
    float tumbleT_ = 1.0f;
    float idlePhase_ = 0.0f;
    float startPitch_ = arp_die::kPoses[0].pitchTurns;
    float startYaw_ = arp_die::kPoses[0].yawTurns;
    float startRoll_ = arp_die::kPoses[0].rollTurns;
    float tgtPitch_ = arp_die::kPoses[0].pitchTurns;
    float tgtYaw_ = arp_die::kPoses[0].yawTurns;
    float tgtRoll_ = arp_die::kPoses[0].rollTurns;
    uint16_t lastRollSeq_ = 0u;
    uint8_t lastRollNum_ = 0u;
    bool primed_ = false;
};

} // namespace ruido
