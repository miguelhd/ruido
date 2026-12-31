#pragma once

#include "core/ControlSurface.h"
#include "core/DspMath.h"
#include "core/LfoMath.h"
#include "ui/GraphStyle.h"
#include "ui/HudAutoPatchPrimitives.h"
#include "ui/MonoCanvas.h"
#include "ui/TypographyStyle.h"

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
        tgtQuat_ = arp_die::poseQuat(0u);
        spinAxis_ = arp_die::Vec3{0.0f, 1.0f, 0.0f};
        spinTurns_ = 0.0f;
        lastRollSeq_ = 0u;
        lastRollNum_ = 0u;
        primed_ = false;
        prepareProjectedFrame(0.0f);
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
            const arp_die::Quat nextQ = arp_die::poseQuat(effectiveHud.arpRollNum);
            if (effectiveHud.shiftFocus == ShiftFocus::Undo) {
                const arp_die::Quat prevQ = arp_die::poseQuat(effectiveHud.arpRollNum + 1u);
                arp_die::extractSpinGeodesic(prevQ, nextQ, true, spinAxis_, spinTurns_);
                tgtQuat_ = nextQ;
                tumbleT_ = 0.0f;
            } else {
                tgtQuat_ = nextQ;
                spinAxis_ = arp_die::Vec3{0.0f, 1.0f, 0.0f};
                spinTurns_ = 0.0f;
                tumbleT_ = 1.0f;
            }
        } else if (active && effectiveHud.arpRollSeq != lastRollSeq_) {
            const arp_die::Quat curQ = arp_die::normalizeQuat(evalLiveQuat());
            const arp_die::Quat nextQ = arp_die::poseQuat(effectiveHud.arpRollNum);
            const bool isUndo = (effectiveHud.shiftFocus == ShiftFocus::Undo) ||
                                (effectiveHud.arpRollNum < lastRollNum_);
            lastRollSeq_ = effectiveHud.arpRollSeq;
            lastRollNum_ = effectiveHud.arpRollNum;

            arp_die::extractSpinGeodesic(curQ, nextQ, isUndo, spinAxis_, spinTurns_);
            tgtQuat_ = nextQ;
            tumbleT_ = 0.0f;
        }

        if (tumbleT_ < 1.0f) {
            const float durSec = arp_die::tumbleDurationSec(spinTurns_);
            tumbleT_ += dtClamped * (1.0f / durSec);
            if (tumbleT_ >= 1.0f) {
                tumbleT_ = 1.0f;
            }
        }

        if (control.global.masterRun) {
            idlePhase_ = wrapLfoPhase01(idlePhase_ + dtClamped * 0.16f);
        }

        const float pulse01 = static_cast<float>(effectiveHud.arpPulseQ8) * (1.0f / 255.0f);
        prepareProjectedFrame(pulse01);
    }

    void compositeStrip(int y0, int y1, uint16_t stripHeight, uint8_t* lumBuf, uint16_t* linScratch,
                        uint8_t uiAlpha8, uint8_t vizAlpha8, const EngineControlState& control,
                        const HudState& frameHud,
                        void (*coProcYield)() noexcept = nullptr) const noexcept {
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
            // 1. Ambient CRT smoke aura behind/around die (zero per-row float exp via kAuraYLut)
            if (y1 > 24 && y0 < 184) {
                arp_die::drawAmbientSmokeAura(vizCanvas, pulse01, coProcYield);
                if (coProcYield != nullptr) {
                    coProcYield();
                }
            }

            // 2. Cached 3D facets + photon filaments + rounded corners (projected 1x per frame)
            if (y1 > 28 && y0 < 180) {
                constexpr float kFromQ4 = 1.0f / 16.0f;
                const float alphaScale = static_cast<float>(effVizAlpha8) * (1.0f / 255.0f);

                for (size_t f = 0u; f < 20u; ++f) {
                    const uint8_t faQ3 = facetAlphaQ3_[f];
                    if (faQ3 > 0u) {
                        const auto& fv = arp_die::kFaces[f];
                        arp_die::shadeFrontFacet(vizCanvas,
                                                 static_cast<float>(ptsQ4_[fv[0]].sxQ4) * kFromQ4,
                                                 static_cast<float>(ptsQ4_[fv[0]].syQ4) * kFromQ4,
                                                 static_cast<float>(ptsQ4_[fv[1]].sxQ4) * kFromQ4,
                                                 static_cast<float>(ptsQ4_[fv[1]].syQ4) * kFromQ4,
                                                 static_cast<float>(ptsQ4_[fv[2]].sxQ4) * kFromQ4,
                                                 static_cast<float>(ptsQ4_[fv[2]].syQ4) * kFromQ4,
                                                 static_cast<float>(faQ3) * (1.0f / 8.0f));
                    }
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

                    for (size_t tIdx = 0u; tIdx < 2u; ++tIdx) {
                        const uint8_t teQ1 = trailEnergyQ1_[tIdx];
                        const uint32_t silMask = trailSilMask_[tIdx];
                        if (teQ1 == 0u || silMask == 0u) {
                            continue;
                        }
                        const float tEnergy = static_cast<float>(teQ1) * 2.0f * alphaScale;
                        if (tEnergy <= 0.5f) {
                            continue;
                        }
                        const auto& tPts = trailPtsQ4_[tIdx];
                        for (size_t e = 0u; e < 30u; ++e) {
                            if (((silMask >> e) & 1u) != 0u) {
                                const arp_die::DieEdge& edge = arp_die::kEdges[e];
                                arp_die::splatPhotonEdge(
                                    y0, y1, linScratch,
                                    static_cast<float>(tPts[edge.a].sxQ4) * kFromQ4,
                                    static_cast<float>(tPts[edge.a].syQ4) * kFromQ4,
                                    static_cast<float>(tPts[edge.b].sxQ4) * kFromQ4,
                                    static_cast<float>(tPts[edge.b].syQ4) * kFromQ4, tEnergy,
                                    0.08f);
                            }
                            if (coProcYield != nullptr && e == 14u) {
                                coProcYield();
                            }
                        }
                        if (coProcYield != nullptr) {
                            coProcYield();
                        }
                    }

                    for (size_t e = 0u; e < 30u; ++e) {
                        const arp_die::DieEdge& edge = arp_die::kEdges[e];
                        const float energy =
                            static_cast<float>(edgeEnergyQ1_[e]) * 2.0f * alphaScale;
                        const float vis = static_cast<float>(edgeVisQ8_[e]) * (1.0f / 255.0f);
                        arp_die::splatPhotonEdge(
                            y0, y1, linScratch, static_cast<float>(ptsQ4_[edge.a].sxQ4) * kFromQ4,
                            static_cast<float>(ptsQ4_[edge.a].syQ4) * kFromQ4,
                            static_cast<float>(ptsQ4_[edge.b].sxQ4) * kFromQ4,
                            static_cast<float>(ptsQ4_[edge.b].syQ4) * kFromQ4, energy, 0.09f * vis);
                        if (coProcYield != nullptr && (e & 7u) == 7u) {
                            coProcYield();
                        }
                    }

                    for (size_t i = 0u; i < 12u; ++i) {
                        const float vEnergy =
                            static_cast<float>(vertMaxEnergyQ1_[i]) * 2.0f * alphaScale;
                        if (vEnergy <= 1.0f) {
                            continue;
                        }
                        const float py = static_cast<float>(ptsQ4_[i].syQ4) * kFromQ4;
                        if (py + 4.0f < static_cast<float>(y0) ||
                            py - 4.0f >= static_cast<float>(y1)) {
                            continue;
                        }
                        const float px = static_cast<float>(ptsQ4_[i].sxQ4) * kFromQ4;
                        const float vVis = static_cast<float>(vertMaxVisQ8_[i]) * (1.0f / 255.0f);
                        float rx = px;
                        float ry = py;
                        if (((vertSilMask_ >> i) & 1u) != 0u) {
                            const float pull = 0.25f * (0.35f + 0.65f * vVis);
                            const float toCx = arp_die::kCenterX - px;
                            const float toCy = arp_die::kCenterY - py;
                            const float toLen2 = toCx * toCx + toCy * toCy;
                            if (toLen2 > 4.0f) {
                                const float invL = fastInvSqrt(toLen2);
                                rx += toCx * invL * pull;
                                ry += toCy * invL * pull;
                            }
                        }
                        arp_die::splatRoundedCorner(y0, y1, linScratch, rx, ry, vEnergy * 0.80f,
                                                    0.08f * vVis);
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
                uiCanvas.drawSansCentered(kTypoFooterFont, static_cast<int>(kDisplayWidth / 2u),
                                          kTypoFooterLine1Y, primaryLine, kTypoSubtitleLum, 0);
                uiCanvas.drawSansCentered(kTypoFooterFont, static_cast<int>(kDisplayWidth / 2u),
                                          kTypoFooterLine2Y, "SHIFT + ARP TO UNDO", kTypoFooterLum,
                                          0);
            } else {
                uiCanvas.drawSansCentered(kTypoFooterFont, static_cast<int>(kDisplayWidth / 2u),
                                          kTypoFooterSingleY, primaryLine, kTypoFooterLum, 0);
            }
        }
    }

  private:
    arp_die::Quat evalTumbleQuat(float tParam) const noexcept {
        const float remTurns = (1.0f - arp_die::easeOutTumble(tParam)) * spinTurns_;
        return arp_die::mulQuat(arp_die::quatFromAxisTurns(spinAxis_, -remTurns), tgtQuat_);
    }

    arp_die::Quat evalLiveQuat() const noexcept {
        const float idleEnv = smoothstep01(tumbleT_);
        const float subtlePitch = idleEnv * evalAnalogSine(idlePhase_) * (1.6f / 360.0f);
        const float settleYaw =
            idleEnv * evalAnalogSine(wrapLfoPhase01(idlePhase_ + 0.25f)) * (1.4f / 360.0f);
        return arp_die::mulQuat(arp_die::quatFromEuler(subtlePitch, settleYaw, 0.0f),
                                evalTumbleQuat(tumbleT_));
    }

    struct PointQ4 {
        int16_t sxQ4;
        int16_t syQ4;
    };

    static PointQ4 toPointQ4(const arp_die::ProjectedCorner& p) noexcept {
        return PointQ4{static_cast<int16_t>(p.sx * 16.0f + ((p.sx >= 0.0f) ? 0.5f : -0.5f)),
                       static_cast<int16_t>(p.sy * 16.0f + ((p.sy >= 0.0f) ? 0.5f : -0.5f))};
    }

    void prepareTrailPose(size_t slot, float tParam, float rawEnergy) noexcept {
        const auto eQ1 = static_cast<uint8_t>(clampf(rawEnergy * 0.5f + 0.5f, 0.0f, 255.0f));
        trailEnergyQ1_[slot] = eQ1;
        if (eQ1 == 0u) {
            trailSilMask_[slot] = 0u;
            return;
        }
        const arp_die::Mat3 rot = arp_die::quatToMat3(evalTumbleQuat(tParam));
        for (size_t i = 0u; i < 12u; ++i) {
            trailPtsQ4_[slot][i] =
                toPointQ4(arp_die::projectPoint(arp_die::mulMat3(rot, arp_die::kVertices[i])));
        }
        std::array<bool, 20> faceFront{};
        for (size_t f = 0u; f < 20u; ++f) {
            faceFront[f] =
                arp_die::mulMat3(rot, arp_die::kFaceNormals[f]).z > arp_die::kFrontFaceNzThresh;
        }
        uint32_t mask = 0u;
        for (size_t e = 0u; e < 30u; ++e) {
            const arp_die::DieEdge& edge = arp_die::kEdges[e];
            if (faceFront[edge.faceA] != faceFront[edge.faceB]) {
                mask |= (1u << e);
            }
        }
        trailSilMask_[slot] = mask;
    }

    void prepareProjectedFrame(float pulse01) noexcept {
        const arp_die::Mat3 rot = arp_die::quatToMat3(evalLiveQuat());
        std::array<float, 12> rotZ{};
        for (size_t i = 0u; i < 12u; ++i) {
            const arp_die::Vec3 rv = arp_die::mulMat3(rot, arp_die::kVertices[i]);
            rotZ[i] = rv.z;
            ptsQ4_[i] = toPointQ4(arp_die::projectPoint(rv));
        }

        std::array<float, 20> faceVis{};
        std::array<bool, 20> faceFront{};
        for (size_t f = 0u; f < 20u; ++f) {
            const arp_die::Vec3 rn = arp_die::mulMat3(rot, arp_die::kFaceNormals[f]);
            if (rn.z <= arp_die::kFrontFaceNzThresh) {
                faceVis[f] = 0.0f;
                faceFront[f] = false;
                facetAlphaQ3_[f] = 0u;
                continue;
            }
            faceFront[f] = true;
            const float vis = smoothstep01((rn.z - arp_die::kFrontFaceNzThresh) * (1.0f / 0.05f));
            faceVis[f] = vis;
            const float ndotl = clampf(-0.18f * rn.x - 0.58f * rn.y + 0.79f * rn.z, 0.0f, 1.0f);
            const float fa =
                (2.5f + 19.0f * ndotl * ndotl + 5.0f * ndotl) * vis * (1.0f + 0.20f * pulse01);
            facetAlphaQ3_[f] = static_cast<uint8_t>(clampf(fa * 8.0f + 0.5f, 1.0f, 255.0f));
        }

        vertMaxEnergyQ1_.fill(0u);
        vertMaxVisQ8_.fill(0u);
        uint16_t silVerts = 0u;
        for (size_t e = 0u; e < 30u; ++e) {
            const arp_die::DieEdge& edge = arp_die::kEdges[e];
            const bool isSil = (faceFront[edge.faceA] != faceFront[edge.faceB]);
            if (isSil) {
                silVerts |= static_cast<uint16_t>((1u << edge.a) | (1u << edge.b));
            }
            const float vis =
                isSil ? 1.0f
                      : ((faceVis[edge.faceA] > faceVis[edge.faceB]) ? faceVis[edge.faceA]
                                                                     : faceVis[edge.faceB]);
            const float midZ = 0.5f * (rotZ[edge.a] + rotZ[edge.b]);
            const float depth01 = clampf((midZ + 0.85f) * (1.0f / 1.70f), 0.0f, 1.0f);
            const float rawE =
                (36.0f + 16.0f * depth01) +
                vis * (76.0f + 106.0f * depth01 + (34.0f + 30.0f * depth01) * pulse01);
            const auto eQ1 = static_cast<uint8_t>(clampf(rawE * 0.5f + 0.5f, 0.0f, 255.0f));
            const auto vQ8 = static_cast<uint8_t>(clampf(vis * 255.0f + 0.5f, 0.0f, 255.0f));
            edgeEnergyQ1_[e] = eQ1;
            edgeVisQ8_[e] = vQ8;
            if (eQ1 > vertMaxEnergyQ1_[edge.a]) {
                vertMaxEnergyQ1_[edge.a] = eQ1;
            }
            if (eQ1 > vertMaxEnergyQ1_[edge.b]) {
                vertMaxEnergyQ1_[edge.b] = eQ1;
            }
            if (vQ8 > vertMaxVisQ8_[edge.a]) {
                vertMaxVisQ8_[edge.a] = vQ8;
            }
            if (vQ8 > vertMaxVisQ8_[edge.b]) {
                vertMaxVisQ8_[edge.b] = vQ8;
            }
        }

        vertSilMask_ = silVerts;

        trailEnergyQ1_ = {0u, 0u};
        trailSilMask_ = {0u, 0u};
        if (tumbleT_ < 0.995f && tumbleT_ > 0.01f) {
            const float fadeWindow =
                1.0f - smoothstep01(clampf((tumbleT_ - 0.30f) * (1.0f / 0.28f), 0.0f, 1.0f));
            if (fadeWindow > 0.02f) {
                const float invDur = 1.0f / arp_die::tumbleDurationSec(spinTurns_);
                prepareTrailPose(0u, clampf(tumbleT_ - 0.072f * invDur, 0.0f, 1.0f),
                                 40.0f * fadeWindow);
                prepareTrailPose(1u, clampf(tumbleT_ - 0.036f * invDur, 0.0f, 1.0f),
                                 82.0f * fadeWindow);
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

    std::array<PointQ4, 12> ptsQ4_{};
    std::array<std::array<PointQ4, 12>, 2> trailPtsQ4_{};
    std::array<uint32_t, 2> trailSilMask_{0u, 0u};
    std::array<uint8_t, 20> facetAlphaQ3_{};
    std::array<uint8_t, 30> edgeEnergyQ1_{};
    std::array<uint8_t, 30> edgeVisQ8_{};
    std::array<uint8_t, 12> vertMaxEnergyQ1_{};
    std::array<uint8_t, 12> vertMaxVisQ8_{};
    std::array<uint8_t, 2> trailEnergyQ1_{0u, 0u};
    uint16_t vertSilMask_ = 0u;
    float phase_ = 0.0f;
    float tumbleT_ = 1.0f;
    float idlePhase_ = 0.0f;
    arp_die::Quat tgtQuat_{1.0f, 0.0f, 0.0f, 0.0f};
    arp_die::Vec3 spinAxis_{0.0f, 1.0f, 0.0f};
    float spinTurns_ = 0.0f;
    uint16_t lastRollSeq_ = 0u;
    uint8_t lastRollNum_ = 0u;
    bool primed_ = false;
};

} // namespace ruido
