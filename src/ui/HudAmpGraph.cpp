#include "ui/HudAmpGraph.h"

#include "core/DspMath.h"
#include "core/HudEnvelope.h"
#include "core/LfoMath.h"
#include "core/VoiceCircuit.h"
#include "ui/MonoCanvas.h"

#include <cstring>

namespace ruido {

void HudAmpGraph::reset() noexcept {
    for (size_t v = 0u; v < kNumOscillators; ++v) {
        hairLayer1Q14_[v].fill(0);
        hairLayer2Q14_[v].fill(0);
    }
    driftHist_.reset();
    faderY_.fill(kColYBot);
    driveNorm_.fill(0.0f);
    pulseWidth_.fill(0.50f);
    driftAmt_.fill(kDefaultVoiceDrift);
    muteDim_.fill(0.0f);
    driftMuteDim_.fill(0.0f);
    laneFocus_.fill(0.0f);
    adjustVisQ8_.fill(0u);
    phase_ = widthPhase_ = driftPhase_ = 0.0f;
    primed_ = false;
}

void HudAmpGraph::clearImmediate() noexcept {
    adjustVisQ8_.fill(0u);
    phase_ = widthPhase_ = driftPhase_ = 0.0f;
    primed_ = false;
}

void HudAmpGraph::stepFadeOut(float dtClamped) noexcept {
    phase_ = stepHudFadeLinear(phase_, false, dtClamped);
    widthPhase_ = stepHudFadeLinear(widthPhase_, false, dtClamped);
    driftPhase_ = stepHudFadeLinear(driftPhase_, false, dtClamped);
    if (!hasResidualPhase()) {
        adjustVisQ8_.fill(0u);
        primed_ = false;
    }
}

void HudAmpGraph::update(float dtClamped, const EngineControlState& control, const HudState& rawHud,
                         const LfoSignalArray& lfoOutput, uint8_t stutterGateMask) noexcept {
    const bool levelAct = isLevelViewActive(rawHud);
    const bool widthAct = isWidthViewActive(rawHud);
    const bool driftAct = isDriftViewActive(rawHud);
    const bool anyAct = levelAct || widthAct || driftAct;
    const bool wasInvisible = !hasResidualPhase();

    phase_ = stepHudFadeLinear(phase_, levelAct, dtClamped);
    widthPhase_ = stepHudFadeLinear(widthPhase_, widthAct, dtClamped);
    driftPhase_ = stepHudFadeLinear(driftPhase_, driftAct, dtClamped);
    if (!anyAct && !hasResidualPhase()) {
        primed_ = false;
        return;
    }

    const bool snap = !primed_ || (anyAct && wasInvisible);
    primed_ = true;

    const float alphaFader = snap ? 1.0f : (1.0f - fastExpNeg(dtClamped * (1.0f / 0.036f)));
    const float alphaChop = snap ? 1.0f : (1.0f - fastExpNeg(dtClamped * (1.0f / 0.004f)));
    driftHist_.updateFocus(dtClamped, snap, rawHud);

    for (size_t v = 0u; v < kNumOscillators; ++v) {
        const VoiceParams& vp = control.voices[v];
        const float lfoA = lfoOutput[lfoBankIndex(v, 0u)];
        const float lfoB = lfoOutput[lfoBankIndex(v, 1u)];
        const VoiceCircuitState vc = evaluateVoiceCircuit(control, v, stutterGateMask);
        const float effAmp = evaluateLiveOscAmplitude(control, v, lfoA, lfoB, stutterGateMask);

        const float tgtY = clampf(kColYBot - effAmp * kColYSpan, kColYTop, kColYBot);
        const float tgtDrive =
            (effAmp > kCleanAmpKnee)
                ? clampf((effAmp - kCleanAmpKnee) * (1.0f / (1.0f - kCleanAmpKnee)), 0.0f, 1.0f)
                : 0.0f;
        const float tgtPw =
            clampf(computeLiveVoicePulseWidth(vp, lfoA, lfoB, control.keyMod.voicePwDelta[v]),
                   kPulseWidthMin, kPulseWidthMax);
        const float tgtDrAmt = effectiveVoiceDrift01(control, v);
        const float tgtDim = vc.inaudibleDim;
        const float tgtDriftDim = evaluateVoiceSteadyMuteDim(control, v);
        const float aGate = (control.keyMod.stutterDepth[v] > 1.0e-4f) ? alphaChop : alphaFader;

        faderY_[v] = slewScalar(faderY_[v], tgtY, aGate, 0.01f);
        driveNorm_[v] = slewScalar(driveNorm_[v], tgtDrive, aGate, 0.002f);
        pulseWidth_[v] = slewScalar(pulseWidth_[v], tgtPw, alphaFader, 0.002f);
        driftAmt_[v] = slewScalar(driftAmt_[v], tgtDrAmt, alphaFader, 0.002f);
        muteDim_[v] = slewScalar(muteDim_[v], tgtDim, aGate, 0.005f);
        driftMuteDim_[v] = slewScalar(driftMuteDim_[v], tgtDriftDim, alphaFader, 0.005f);
        const bool laneFocusAct =
            (levelAct && rawHud.knobBank != KnobBankMode::GlobalFilter) || widthAct;
        const float tgtLaneFoc = (laneFocusAct && isHudColumnFocused(rawHud, v)) ? 1.0f : 0.0f;
        laneFocus_[v] = slewScalar(laneFocus_[v], tgtLaneFoc, alphaFader, 0.002f);
        const bool wantDot =
            (levelAct || widthAct) && (((rawHud.activeAdjustMask >> v) & 1u) != 0u);
        adjustVisQ8_[v] =
            snap ? (wantDot ? 255u : 0u)
                 : static_cast<uint8_t>(
                       stepHudFadeLinear(static_cast<float>(adjustVisQ8_[v]) * (1.0f / 255.0f),
                                         wantDot, dtClamped) *
                           255.0f +
                       0.5f);
    }
}

void HudAmpGraph::prepareOverdriveHair(const OverdriveHairTable& overdriveHair) noexcept {
    if (phase_ <= 0.002f) {
        return;
    }
    OverdriveHairArray tmp{};
    for (size_t v = 0u; v < kNumOscillators; ++v) {
        if (muteDim_[v] < 0.92f && driveNorm_[v] > 0.002f && (kKneeY - faderY_[v]) > 0.10f) {
            smoothZeroPhase(overdriveHair[v].data(), tmp.data(), kOverdriveHairPoints, 0.35f, 1u);
            for (size_t i = 0u; i < kOverdriveHairPoints; ++i) {
                hairLayer1Q14_[v][i] =
                    static_cast<int16_t>(clampf(tmp[i], -1.99f, 1.99f) * 16384.0f);
            }
            smoothZeroPhase(overdriveHair[v].data(), tmp.data(), kOverdriveHairPoints, 0.38f, 2u);
            for (size_t i = 0u; i < kOverdriveHairPoints; ++i) {
                hairLayer2Q14_[v][i] =
                    static_cast<int16_t>(clampf(tmp[i], -1.99f, 1.99f) * 16384.0f);
            }
        }
    }
}

void HudAmpGraph::compositeStrip(int y0, int y1, uint16_t stripHeight, uint8_t* lumBuf,
                                 uint16_t* linScratch, float hudAlpha01, float vizGain01,
                                 const HudState& hud, const OverdriveHairTable& overdriveHair,
                                 CoProcYieldFn coProcYield) const noexcept {
    const float vizAlpha01 = hudAlpha01 * vizGain01;
    if (hudAlpha01 <= 0.002f || y1 <= kGraphStripMinY1 || y0 >= kGraphStripMaxY0) {
        return;
    }

    if (widthPhase_ > 0.002f) {
        float wAlpha01 = 0.0f;
        float uiDummy01 = 0.0f;
        const uint8_t wAlpha8 = resolveSubViewAlpha(widthPhase_, vizAlpha01, wAlpha01);
        const uint8_t wUiAlpha8 = resolveSubViewAlpha(widthPhase_, hudAlpha01, uiDummy01);
        if (wAlpha8 > 0u || wUiAlpha8 > 0u) {
            compositeWidthStrip(y0, y1, stripHeight, lumBuf, linScratch, wAlpha01, wAlpha8,
                                wUiAlpha8, hud, coProcYield);
        }
    }
    if (driftPhase_ > 0.002f) {
        float dAlpha01 = 0.0f;
        float uiDummy01 = 0.0f;
        const uint8_t dAlpha8 = resolveSubViewAlpha(driftPhase_, vizAlpha01, dAlpha01);
        const uint8_t dUiAlpha8 = resolveSubViewAlpha(driftPhase_, hudAlpha01, uiDummy01);
        if (dAlpha8 > 0u || dUiAlpha8 > 0u) {
            driftHist_.compositeStrip(y0, y1, stripHeight, lumBuf, linScratch, dAlpha01, dAlpha8,
                                      dUiAlpha8, driftAmt_, driftMuteDim_, coProcYield);
        }
    }
    if (phase_ > 0.002f) {
        float lAlpha01 = 0.0f;
        float uiDummy01 = 0.0f;
        const uint8_t lAlpha8 = resolveSubViewAlpha(phase_, vizAlpha01, lAlpha01);
        const uint8_t lUiAlpha8 = resolveSubViewAlpha(phase_, hudAlpha01, uiDummy01);
        if (lAlpha8 > 0u || lUiAlpha8 > 0u) {
            compositeLevelStrip(y0, y1, stripHeight, lumBuf, linScratch, lAlpha01, lAlpha8,
                                lUiAlpha8, hud, overdriveHair, coProcYield);
        }
    }
}

void HudAmpGraph::compositeLevelStrip(int y0, int y1, uint16_t stripHeight, uint8_t* lumBuf,
                                      uint16_t* linScratch, float effAlpha01, uint8_t alpha8,
                                      uint8_t uiAlpha8, const HudState& hud,
                                      const OverdriveHairTable& overdriveHair,
                                      CoProcYieldFn coProcYield) const noexcept {
    if ((alpha8 == 0u && uiAlpha8 == 0u) || y1 <= kGraphStripMinY1 || y0 >= kGraphStripMaxY0) {
        return;
    }

    const MonoStripCanvas cv{lumBuf, y0, y1, alpha8};
    const MonoStripCanvas pickupCv{lumBuf, y0, y1, uiAlpha8};

    // 1. Canonical edge-to-edge 0% baseline (y = 183, shared with FILTER & PAN) + 70% Drive Knee
    drawGraphBaseline(cv);
    drawGraphRefHorizon(cv, kKneeY);

    for (size_t v = 0u; v < kNumOscillators; ++v) {
        drawGraphGuideSlit(cv, hudColumnCenterXF(v), kColYTop);
    }

    // 1b. Translucent V-cone overdrive skirt fill (`lumBuf`) + linear-photon bar & 3-strand wave:
    const int pyStart = (y0 > 32) ? y0 : 32;
    const int pyEnd = (y1 < 188) ? y1 : 188;
    const int kneeClipY = static_cast<int>(kKneeY) + 1;
    const int driveYEnd = (pyEnd < kneeClipY) ? pyEnd : kneeClipY;
    if (effAlpha01 > 0.004f && pyStart < driveYEnd) {
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            if (coProcYield != nullptr) {
                coProcYield();
            }
            const float dim = clampf(muteDim_[v], 0.0f, 1.0f);
            if (dim >= 0.92f || driveNorm_[v] <= 0.002f) {
                continue;
            }
            const float effFoc = clampf(laneFocus_[v], 0.0f, 1.0f) * (1.0f - dim);
            const float fillScale = evalSeparatedLaneFillScale(effFoc, dim, effAlpha01);
            shadeLevelDriveCone(hudColumnCenterX(v), faderY_[v], kKneeY, fillScale, pyStart,
                                driveYEnd, y0, lumBuf);
        }
    }

    // 2. Linear-photon columns using centralized `GraphStyle.h` fader-stem & V-cone drive tokens:
    if (pyStart < pyEnd) {
        std::memset(linScratch, 0,
                    static_cast<size_t>(stripHeight) * kDisplayWidth * sizeof(uint16_t));
        const float masterE = clampf(effAlpha01, 0.0f, 1.0f);

        for (size_t v = 0u; v < kNumOscillators; ++v) {
            if (coProcYield != nullptr) {
                coProcYield();
            }
            const int cxInt = hudColumnCenterX(v);
            const float cx = static_cast<float>(cxInt);
            const float fy = faderY_[v];
            const float drv = driveNorm_[v];
            const float dim = clampf(muteDim_[v], 0.0f, 1.0f);
            const float effFoc = clampf(laneFocus_[v], 0.0f, 1.0f) * (1.0f - dim);
            const float stemWeight = evalLevelStemPhotonWeight(effFoc, dim, masterE);
            if (stemWeight <= 0.004f) {
                continue;
            }
            const float hZone = kKneeY - fy;
            const bool hasDriveCap = (dim < 0.92f && drv > 0.002f && hZone > 0.10f);
            const float stemTop = hasDriveCap ? kKneeY : fy;
            splatVerticalPhotonBar(cxInt, stemTop, kColYBot, stemWeight, !hasDriveCap, y0, y1,
                                   linScratch);

            if (hasDriveCap && pyStart < driveYEnd) {
                constexpr float kInvQ14 = 1.0f / 16384.0f;
                const float* rawHair = overdriveHair[v].data();
                const int16_t* q14Layers[2] = {hairLayer1Q14_[v].data(), hairLayer2Q14_[v].data()};
                constexpr float kHairMaxIdx = static_cast<float>(kOverdriveHairPoints - 1u);
                const auto evalClipped = [&](size_t layerIdx, float uPt,
                                             float gain) noexcept -> float {
                    const float idxF = clampf(uPt, 0.0f, 1.0f) * kHairMaxIdx;
                    const size_t i0 = static_cast<size_t>(idxF);
                    const size_t i1 = (i0 + 1u < kOverdriveHairPoints) ? (i0 + 1u) : i0;
                    const float frac = idxF - static_cast<float>(i0);
                    float rawVal = 0.0f;
                    if (layerIdx == 0u) {
                        rawVal = rawHair[i0] + frac * (rawHair[i1] - rawHair[i0]);
                    } else {
                        const int16_t* qLayer = q14Layers[layerIdx - 1u];
                        const float s0 = static_cast<float>(qLayer[i0]) * kInvQ14;
                        const float s1 = static_cast<float>(qLayer[i1]) * kInvQ14;
                        rawVal = s0 + frac * (s1 - s0);
                    }
                    return clampf(rawVal * gain, -1.0f, 1.0f);
                };

                int hairY0 = static_cast<int>(fy - 2.2f);
                if (hairY0 < pyStart) {
                    hairY0 = pyStart;
                }
                const float waveSpanY =
                    (hZone > kGraphDriveMinWaveSpanPx) ? hZone : kGraphDriveMinWaveSpanPx;
                const float invWaveSpan = 1.0f / waveSpanY;

                // Smoothly taper the 2-px clean stem shoulders across the first ~1.5 px above
                // kKneeY so the bar transitions seamlessly into the V-cone overdrive filaments.
                for (int py = hairY0; py < driveYEnd; ++py) {
                    const float pyF = static_cast<float>(py);
                    const float dyMid = (kKneeY > pyF) ? (kKneeY - pyF) : 0.0f;
                    if (dyMid >= 5.0f || pyF < fy - 0.5f) {
                        continue;
                    }
                    const float topCov = clampf((pyF + 0.5f) - fy, 0.0f, 1.0f);
                    const float botCov = clampf(kKneeY - (pyF - 0.5f), 0.0f, 1.0f);
                    const float shoulder =
                        fastExpNeg(dyMid * kGraphDriveKneeJoinDecay) * topCov * botCov;
                    const auto addSide = static_cast<uint32_t>(
                        stemWeight * 256.0f * (kGraphLevelStemSideRatio - 0.157f) * shoulder +
                        0.5f);
                    if (addSide > 0u) {
                        uint16_t* linRow =
                            linScratch + static_cast<size_t>(py - y0) * kDisplayWidth;
                        const auto uCol = static_cast<size_t>(cxInt);
                        const uint32_t nextL = static_cast<uint32_t>(linRow[uCol - 1u]) + addSide;
                        const uint32_t nextR = static_cast<uint32_t>(linRow[uCol + 1u]) + addSide;
                        linRow[uCol - 1u] = static_cast<uint16_t>((nextL > 4095u) ? 4095u : nextL);
                        linRow[uCol + 1u] = static_cast<uint16_t>((nextR > 4095u) ? 4095u : nextR);
                    }
                }

                // True 2D Euclidean SDF polyline rasterization (`k = 0` at `fy` full-potency cone
                // mouth -> `k = nSegs` at `kKneeY`) bounded strictly inside
                // `evalLevelDriveConeFlarePx`.
                int nSegs = static_cast<int>(hZone * 1.35f + 0.99f);
                if (nSegs < 2) {
                    nSegs = 2;
                } else if (nSegs > 60) {
                    nSegs = 60;
                }
                const float stepY = hZone / static_cast<float>(nSegs);
                const float invStepY = 1.0f / stepY;

                std::array<float, 61> vX{};
                std::array<float, 61> vY{};
                std::array<float, 61> vC{};
                for (int k = 0; k <= nSegs; ++k) {
                    vY[static_cast<size_t>(k)] = fy + static_cast<float>(k) * stepY;
                }
                vY[static_cast<size_t>(nSegs)] = kKneeY;

                for (size_t s = 0u; s < 3u; ++s) {
                    const float overlapShare = kGraphDriveHairOverlapShare[s];
                    const float splayShare = kGraphDriveHairSplayShare[s];
                    const float layerGain =
                        (1.30f + 2.20f * drv) * (1.0f - 0.14f * static_cast<float>(s));

                    float minLayerX = cx;
                    float maxLayerX = cx;
                    for (int k = 0; k <= nSegs; ++k) {
                        const auto uk = static_cast<size_t>(k);
                        const float dy = (kKneeY > vY[uk]) ? (kKneeY - vY[uk]) : 0.0f;
                        const float env = evalLevelDriveConeFlarePx(dy);
                        const float c = evalClipped(s, dy * invWaveSpan, layerGain);
                        const float xk = cx + c * env;
                        vX[uk] = xk;
                        vC[uk] = absf(c);
                        if (xk < minLayerX) {
                            minLayerX = xk;
                        }
                        if (xk > maxLayerX) {
                            maxLayerX = xk;
                        }
                    }

                    int pxLo = static_cast<int>(minLayerX) - 2;
                    int pxHi = static_cast<int>(maxLayerX) + 3;
                    if (pxLo < 2) {
                        pxLo = 2;
                    }
                    if (pxHi > 237) {
                        pxHi = 237;
                    }

                    for (int py = hairY0; py < driveYEnd; ++py) {
                        yieldCoProcEvery(coProcYield, static_cast<size_t>(py), 7u);
                        const float pyF = static_cast<float>(py);
                        const float botCov = clampf(kKneeY - (pyF - 0.5f), 0.0f, 1.0f);
                        if (botCov <= 0.004f) {
                            continue;
                        }

                        int k0 = static_cast<int>((pyF - 2.1f - fy) * invStepY);
                        int k1 = static_cast<int>((pyF + 2.1f - fy) * invStepY) + 1;
                        if (k0 < 0) {
                            k0 = 0;
                        }
                        if (k1 > nSegs) {
                            k1 = nSegs;
                        }
                        if (k0 >= k1) {
                            continue;
                        }

                        const float yClamped = (pyF > fy) ? pyF : fy;
                        const float dyRow = (kKneeY > yClamped) ? (kKneeY - yClamped) : 0.0f;
                        const float splay01 =
                            clampf(evalLevelDriveConeFlarePx(dyRow) * 0.55f, 0.0f, 1.0f);
                        const float share = overlapShare + (splayShare - overlapShare) * splay01;
                        const auto kMid = static_cast<size_t>((k0 + k1) >> 1);
                        const float crest =
                            (vC[kMid] >= 0.93f)
                                ? (1.0f + (kGraphDriveClipCrestGain - 1.0f) * splay01)
                                : 1.0f;
                        const auto dwellQ8 = static_cast<uint32_t>(
                            stemWeight * share * crest * botCov * 256.0f + 0.5f);
                        if (dwellQ8 == 0u) {
                            continue;
                        }

                        uint16_t* linRow =
                            linScratch + static_cast<size_t>(py - y0) * kDisplayWidth;
                        for (int px = pxLo; px <= pxHi; ++px) {
                            const float pxF = static_cast<float>(px);
                            float bestD2 = 4.0f;
                            for (int k = k0; k < k1; ++k) {
                                const auto uk = static_cast<size_t>(k);
                                const float ax = vX[uk];
                                const float ay = vY[uk];
                                const float vx = vX[uk + 1u] - ax;
                                const float vy = vY[uk + 1u] - ay;
                                const float wx = pxF - ax;
                                const float wy = pyF - ay;
                                const float segL2 = vx * vx + vy * vy;
                                const float t =
                                    (segL2 > 1.0e-5f)
                                        ? clampf((wx * vx + wy * vy) * fastRecipPos(segL2), 0.0f,
                                                 1.0f)
                                        : 0.0f;
                                const float dx = wx - t * vx;
                                const float dy = wy - t * vy;
                                const float d2 = dx * dx + dy * dy;
                                if (d2 < bestD2) {
                                    bestD2 = d2;
                                }
                            }
                            if (bestD2 < 3.95f) {
                                const auto lutIdx = static_cast<size_t>(bestD2 * 16.0f);
                                const uint32_t add =
                                    (static_cast<uint32_t>(kGaussLut[lutIdx]) * dwellQ8) >> 8u;
                                const uint32_t next = static_cast<uint32_t>(linRow[px]) + add;
                                linRow[px] = static_cast<uint16_t>((next > 4095u) ? 4095u : next);
                            }
                        }
                    }
                }
            }
        }

        screenBlendLinearStrip(stripHeight, 2u, 238u, linScratch, lumBuf);
    }

    // 3. Active-only optical crest bead across the full 0-100% throw while adjusting/catching.
    for (size_t v = 0u; v < kNumOscillators; ++v) {
        const float cx = hudColumnCenterXF(v);
        if (hud.pickupAlphaQ8[v] > 0u) {
            const float pNorm = static_cast<float>(hud.pickupPos7[v] & 0x7Fu) * (1.0f / 127.0f);
            drawPickupFocusDot(pickupCv, cx, kColYBot - pNorm * kColYSpan, hud.pickupAlphaQ8[v],
                               hud.pickupTightQ8[v]);
        }
        const float dim = clampf(muteDim_[v], 0.0f, 1.0f);
        const float effFoc = clampf(laneFocus_[v], 0.0f, 1.0f) * (1.0f - dim);
        drawSeparatedLaneAdjustBead(pickupCv, cx, faderY_[v], adjustVisQ8_[v], effFoc, dim);
    }
}

void HudAmpGraph::compositeWidthStrip(int y0, int y1, uint16_t stripHeight, uint8_t* lumBuf,
                                      uint16_t* linScratch, float effAlpha01, uint8_t alpha8,
                                      uint8_t uiAlpha8, const HudState& hud,
                                      CoProcYieldFn coProcYield) const noexcept {
    constexpr float kYHigh = 42.0f;
    constexpr float kYLow = kGraphBaselineY - 2.0f;  // 181.0f (1:1 match with DRIFT separators)
    constexpr float kYMid = 0.5f * (kYHigh + kYLow); // 111.5f
    constexpr float kHalfSpanX = 19.0f;
    constexpr float kDutyDecayRate = kGraphFillDecayRate * 0.80f;

    const MonoStripCanvas sepCv{lumBuf, y0, y1, uiAlpha8};
    drawGraphColumnSeparators(sepCv, kYHigh, kYLow);

    const MonoStripCanvas cv{lumBuf, y0, y1, alpha8};
    for (size_t v = 0u; v < kNumOscillators; ++v) {
        const float cx = hudColumnCenterXF(v);
        const float x0 = cx - kHalfSpanX;
        const float x1 = cx + kHalfSpanX;
        const float xEdge =
            x0 + clampf(pulseWidth_[v], kPulseWidthMin, kPulseWidthMax) * (2.0f * kHalfSpanX);
        cv.drawHorizontalFilament(x0, x1, kYMid, kGraphRefLinePeakLum, kGraphRefLineHalfSigma,
                                  false);
        if (absf(xEdge - cx) >= 0.75f) {
            cv.drawVerticalSlit(cx, kYHigh, kYLow, kGraphGuideSlitLum);
        }
    }

    // 1. LFO-style soft bipolar zero-decay fill strictly inside positive/negative pulse lobes
    const int fillY0 = (y0 > 40) ? y0 : 40;
    const int fillY1 = (y1 - 1 < 182) ? (y1 - 1) : 182;
    if (effAlpha01 > 0.004f && fillY0 <= fillY1) {
        for (size_t v = 0u; v < kNumOscillators; ++v) {
            if (coProcYield != nullptr) {
                coProcYield();
            }
            const int cxInt = hudColumnCenterX(v);
            const float cx = static_cast<float>(cxInt);
            const float x0 = cx - kHalfSpanX;
            const float x1 = cx + kHalfSpanX;
            const float xEdge =
                x0 + clampf(pulseWidth_[v], kPulseWidthMin, kPulseWidthMax) * (2.0f * kHalfSpanX);
            const float dim = clampf(muteDim_[v], 0.0f, 1.0f);
            const float effFoc = clampf(laneFocus_[v], 0.0f, 1.0f) * (1.0f - dim);
            const float fillScale = evalSeparatedLaneFillScale(effFoc, dim, effAlpha01);
            if (fillScale <= 0.004f) {
                continue;
            }
            const int pxLo = cxInt - 20;
            const int pxHi = cxInt + 20;
            for (int py = fillY0; py <= fillY1; ++py) {
                const float pyF = static_cast<float>(py);
                const float boxLo = pyF - 0.5f;
                const float boxHi = pyF + 0.5f;
                uint8_t* lumRow = lumBuf + static_cast<size_t>(py - y0) * kDisplayWidth;
                if (boxHi > kYHigh && boxLo < kYMid) {
                    const float vLo = (boxLo > kYHigh) ? boxLo : kYHigh;
                    const float vHi = (boxHi < kYMid) ? boxHi : kYMid;
                    const float vCov = vHi - vLo;
                    const float dist = (pyF > kYHigh) ? (pyF - kYHigh) : 0.0f;
                    const float rowAmp =
                        (kGraphFillBaseAlpha +
                         kGraphFillCrestAmp * evalGraphFillDecay(dist, kDutyDecayRate)) *
                        fillScale * vCov;
                    for (int px = pxLo; px <= pxHi; ++px) {
                        const float pL = (static_cast<float>(px) - 0.5f > x0)
                                             ? (static_cast<float>(px) - 0.5f)
                                             : x0;
                        const float pR = (static_cast<float>(px) + 0.5f < xEdge)
                                             ? (static_cast<float>(px) + 0.5f)
                                             : xEdge;
                        if (pR > pL) {
                            blendGraphFillPixel(lumRow[px], rowAmp * (pR - pL));
                        }
                    }
                }
                if (boxHi > kYMid && boxLo < kYLow) {
                    const float vLo = (boxLo > kYMid) ? boxLo : kYMid;
                    const float vHi = (boxHi < kYLow) ? boxHi : kYLow;
                    const float vCov = vHi - vLo;
                    const float dist = (kYLow > pyF) ? (kYLow - pyF) : 0.0f;
                    const float rowAmp =
                        (kGraphFillBaseAlpha +
                         kGraphFillCrestAmp * evalGraphFillDecay(dist, kDutyDecayRate)) *
                        kGraphFillBipolarNegRatio * fillScale * vCov;
                    for (int px = pxLo; px <= pxHi; ++px) {
                        const float pL = (static_cast<float>(px) - 0.5f > xEdge)
                                             ? (static_cast<float>(px) - 0.5f)
                                             : xEdge;
                        const float pR = (static_cast<float>(px) + 0.5f < x1)
                                             ? (static_cast<float>(px) + 0.5f)
                                             : x1;
                        if (pR > pL) {
                            blendGraphFillPixel(lumRow[px], rowAmp * (pR - pL));
                        }
                    }
                }
            }
        }
    }

    // 2. Seamless 5-segment open 1-cycle bipolar pulse photon spine (`0.62 -> 1.04` focus)
    const int spStart = (y0 > 38) ? y0 : 38;
    const int spEnd = (y1 < 185) ? y1 : 185;
    if (effAlpha01 > 0.004f && spStart < spEnd) {
        std::memset(linScratch, 0,
                    static_cast<size_t>(stripHeight) * kDisplayWidth * sizeof(uint16_t));
        const auto hSegD2 = [](float px, float py, float xLo, float xHi, float ySeg) noexcept {
            const float dx = (px < xLo) ? (xLo - px) : ((px > xHi) ? (px - xHi) : 0.0f);
            const float dy = py - ySeg;
            return dx * dx + dy * dy;
        };
        const auto vSegD2 = [](float px, float py, float xSeg, float yLo, float yHi) noexcept {
            const float dx = px - xSeg;
            const float dy = (py < yLo) ? (yLo - py) : ((py > yHi) ? (py - yHi) : 0.0f);
            return dx * dx + dy * dy;
        };

        for (size_t v = 0u; v < kNumOscillators; ++v) {
            if (coProcYield != nullptr) {
                coProcYield();
            }
            const int cxInt = hudColumnCenterX(v);
            const float cx = static_cast<float>(cxInt);
            const float x0 = cx - kHalfSpanX;
            const float x1 = cx + kHalfSpanX;
            const float xEdge =
                x0 + clampf(pulseWidth_[v], kPulseWidthMin, kPulseWidthMax) * (2.0f * kHalfSpanX);
            const float dim = clampf(muteDim_[v], 0.0f, 1.0f);
            const float effFoc = clampf(laneFocus_[v], 0.0f, 1.0f) * (1.0f - dim);
            const float weight = evalSeparatedLanePhotonWeight(effFoc, dim, effAlpha01);
            if (weight <= 0.004f) {
                continue;
            }
            const auto dwellQ8 = static_cast<uint32_t>(weight * 256.0f + 0.5f);
            const int pxLo = (cxInt - 22 > 2) ? (cxInt - 22) : 2;
            const int pxHi = (cxInt + 22 < 237) ? (cxInt + 22) : 237;

            for (int py = spStart; py < spEnd; ++py) {
                const float pyF = static_cast<float>(py);
                uint16_t* linRow = linScratch + static_cast<size_t>(py - y0) * kDisplayWidth;
                for (int px = pxLo; px <= pxHi; ++px) {
                    const float pxF = static_cast<float>(px);
                    float d2 = vSegD2(pxF, pyF, x0, kYHigh, kYMid);
                    const float dTop = hSegD2(pxF, pyF, x0, xEdge, kYHigh);
                    if (dTop < d2) {
                        d2 = dTop;
                    }
                    const float dMid = vSegD2(pxF, pyF, xEdge, kYHigh, kYLow);
                    if (dMid < d2) {
                        d2 = dMid;
                    }
                    const float dBot = hSegD2(pxF, pyF, xEdge, x1, kYLow);
                    if (dBot < d2) {
                        d2 = dBot;
                    }
                    const float dEnd = vSegD2(pxF, pyF, x1, kYMid, kYLow);
                    if (dEnd < d2) {
                        d2 = dEnd;
                    }
                    if (d2 < 3.95f) {
                        const size_t lutIdx = static_cast<size_t>(d2 * 16.0f);
                        const uint32_t add =
                            (static_cast<uint32_t>(kGaussLut[lutIdx]) * dwellQ8) >> 8u;
                        const uint32_t next = static_cast<uint32_t>(linRow[px]) + add;
                        linRow[px] = static_cast<uint16_t>((next > 4095u) ? 4095u : next);
                    }
                }
            }
        }
        screenBlendLinearStrip(stripHeight, 2u, 238u, linScratch, lumBuf);
    }

    // 3. External MIDI CC pickup lens & active-only adjustment pearl at the kYMid zero-crossing
    for (size_t v = 0u; v < kNumOscillators; ++v) {
        const float cx = hudColumnCenterXF(v);
        const float x0 = cx - kHalfSpanX;
        const float xEdge =
            x0 + clampf(pulseWidth_[v], kPulseWidthMin, kPulseWidthMax) * (2.0f * kHalfSpanX);
        if (hud.pickupAlphaQ8[v] > 0u) {
            const float pNorm = static_cast<float>(hud.pickupPos7[v] & 0x7Fu) * (1.0f / 127.0f);
            const float gPw = kPulseWidthMin + pNorm * (kPulseWidthMax - kPulseWidthMin);
            drawPickupFocusDot(sepCv, x0 + gPw * (2.0f * kHalfSpanX), kYMid, hud.pickupAlphaQ8[v],
                               hud.pickupTightQ8[v]);
        }
        const float dim = clampf(muteDim_[v], 0.0f, 1.0f);
        const float effFoc = clampf(laneFocus_[v], 0.0f, 1.0f) * (1.0f - dim);
        drawSeparatedLaneAdjustBead(sepCv, xEdge, kYMid, adjustVisQ8_[v], effFoc, dim);
    }
}

} // namespace ruido
