// BatchRaceProcessor.cpp - Offline-RACE fuer den OAPW-Batch-Prozessor
// U. Thibaut, 29.11.2026

#include "BatchRaceProcessor.h"

#include <algorithm>
#include <cmath>

// Gleiche Grenzen wie in RACEDspEngine.cpp (V21.4)
static constexpr double kMaxRaceFeedback   = 0.95;
static constexpr double kDenormalGuard     = 1e-25;
static constexpr double kMinFilterFreqHz   = 20.0;
static constexpr double kMaxFreqFraction   = 0.45;
static constexpr double kMinCrossoverGapHz = 200.0;

std::mutex& BatchRaceProcessor::fftwPlannerMutex() {
    static std::mutex m;
    return m;
}

RaceEffective BatchRaceProcessor::computeEffective(const RaceParams& p, int sr) {
    RaceEffective e;
    e.sampleRate = sr;

    // Delay: Ab 5 Samples exakt wie der Player (abschneiden). Darunter verwendet der Player
    // fest 10 Samples - das ist bei 192 kHz nie der Fall, bei 44.1/48 kHz aber immer
    // (68 us = 3.0 bzw. 3.3 Samples). Offline nehmen wir hier das naechste ganze Sample.
    const double ds = p.delayUs * static_cast<double>(sr) / 1e6;
    const int maxDn = sr - 1;
    if (ds >= 5.0)      e.dn = static_cast<int>(ds);
    else                e.dn = std::max(1, static_cast<int>(std::lround(ds)));
    if (e.dn > maxDn) e.dn = maxDn;
    e.delayUs = e.dn * 1e6 / static_cast<double>(sr);

    // Attenuation wie Player: Betrag in dB, Obergrenze fuer a (Stabilitaet der Rekursion)
    e.attenuationLinear = std::pow(10.0, -std::abs(p.attenuationDb) / 20.0);
    if (!(e.attenuationLinear < kMaxRaceFeedback)) {
        e.attenuationLinear = kMaxRaceFeedback;
        e.attenuationCapped = true;
    }

    e.centerP = std::clamp(p.centerP, 0.0, 1.0);

    // Trennfrequenzen wie Player: [20 Hz, 0.45*fs], Mindestabstand 200 Hz
    const double maxHigh = std::max(kMinFilterFreqHz + kMinCrossoverGapHz,
                                    kMaxFreqFraction * static_cast<double>(sr));
    e.freqHigh = std::clamp(p.freqHigh, kMinFilterFreqHz + kMinCrossoverGapHz, maxHigh);
    e.freqLow  = std::clamp(p.freqLow, kMinFilterFreqHz, e.freqHigh - kMinCrossoverGapHz);
    e.crossoverAdjusted = (e.freqHigh != p.freqHigh) || (e.freqLow != p.freqLow);

    e.gainLinear = std::pow(10.0, p.gainDb / 20.0);

    e.eqEnabled = false;
    if (p.eqEnabled) {
        for (int b = 0; b < 3; ++b) if (p.eq[b].g != 0.0) e.eqEnabled = true;
    }
    return e;
}

BatchRaceProcessor::BatchRaceProcessor(const RaceParams& p, int sr) {
    eff = computeEffective(p, sr);

    lowL.assign(kBlock, 0.0); midL.assign(kBlock, 0.0); highL.assign(kBlock, 0.0);
    lowR.assign(kBlock, 0.0); midR.assign(kBlock, 0.0); highR.assign(kBlock, 0.0);
    delayL.assign(static_cast<size_t>(eff.dn) + 1, 0.0);
    delayR.assign(static_cast<size_t>(eff.dn) + 1, 0.0);
    writeIndex = 0;

    {
        std::lock_guard<std::mutex> lock(fftwPlannerMutex());
        xoverL = std::make_unique<FirCrossover>(kBlock, kFilterLength, sr);
        xoverR = std::make_unique<FirCrossover>(kBlock, kFilterLength, sr);
        if (eff.eqEnabled) eq = std::make_unique<FirEq>(sr, 65536);  // wie Player
    }

    // Ab hier nur fftw_execute (thread-sicher)
    xoverL->updateFilters(eff.freqLow, eff.freqHigh);
    xoverR->updateFilters(eff.freqLow, eff.freqHigh);

    if (eq) {
        // wie RACEDspEngine::setEqBand: reset, dann alle Baender mit Gain != 0 hinzufuegen
        eq->reset();
        for (int b = 0; b < 3; ++b) {
            const double f = std::clamp(p.eq[b].f, kMinFilterFreqHz, kMaxFreqFraction * static_cast<double>(sr));
            const double q = std::clamp(p.eq[b].q, 0.1, 20.0);
            const double g = std::clamp(p.eq[b].g, -24.0, 24.0);
            if (g != 0.0) eq->addPeakingBand(static_cast<float>(f), static_cast<float>(g), static_cast<float>(q));
        }
        eqSpectrum = eq->getSpectrum();
    }
}

BatchRaceProcessor::~BatchRaceProcessor() {
    std::lock_guard<std::mutex> lock(fftwPlannerMutex());
    eq.reset();
    xoverR.reset();
    xoverL.reset();
}

void BatchRaceProcessor::processBlock(const double* inL, const double* inR, double* outL, double* outR) {
    xoverL->processBlock(inL, lowL.data(), midL.data(), highL.data(), eqSpectrum);
    xoverR->processBlock(inR, lowR.data(), midR.data(), highR.data(), eqSpectrum);

    const int size = static_cast<int>(delayL.size());
    const double a = eff.attenuationLinear;
    const double p = eff.centerP;
    const double g = eff.gainLinear;

    for (int k = 0; k < kBlock; ++k) {
        // V21.4: Bass und Hoehen laufen an RACE vorbei, das Mittenband geht durch RACE
        const double bypassL = lowL[k] + highL[k];
        const double bypassR = lowR[k] + highR[k];

        // RACE mit echter Rekursion (identisch zu RACEDspEngine::processSamples)
        const int readIndex = (writeIndex - eff.dn + size) % size;
        const double delayedOutL = delayL[readIndex];
        const double delayedOutR = delayR[readIndex];

        const double crossTalkL = a * (delayedOutR - p * delayedOutL) / (1.0 + p);
        const double crossTalkR = a * (delayedOutL - p * delayedOutR) / (1.0 + p);

        double raceL = midL[k] - crossTalkL;
        double raceR = midR[k] - crossTalkR;

        if (!std::isfinite(raceL) || !std::isfinite(raceR)) {
            std::fill(delayL.begin(), delayL.end(), 0.0);
            std::fill(delayR.begin(), delayR.end(), 0.0);
            raceL = 0.0;
            raceR = 0.0;
            ++nanResetCount;
        }

        delayL[writeIndex] = (std::fabs(raceL) < kDenormalGuard) ? 0.0 : raceL;
        delayR[writeIndex] = (std::fabs(raceR) < kDenormalGuard) ? 0.0 : raceR;
        writeIndex = (writeIndex + 1) % size;

        outL[k] = (bypassL + raceL) * g;
        outR[k] = (bypassR + raceR) * g;
    }
}
