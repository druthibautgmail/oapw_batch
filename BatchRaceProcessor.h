// BatchRaceProcessor.h - Offline-RACE fuer den OAPW-Batch-Prozessor
//
// Nutzt unveraendert FirCrossover und FirEq aus RACEDspEngine.cpp / FirEq.cpp (V21.4):
// gleiche FIR-Weiche (32767 Taps, Blackman-Harris), gleicher phasenlinearer EQ,
// gleiche RACE-Rekursion, gleiche Parametergrenzen. Unterschiede zum Player:
//   - keine Lautstaerke-Rampe, kein Clamp auf +-1 (Uebersteuerungen zaehlt der Aufrufer)
//   - Verarbeitung in double durchgehend (kein float-Zwischenschritt wie bei ALSA)
//   - Delay unter 5 Samples (44.1/48 kHz): naechstes ganzes Sample statt fest 10 Samples
//
// U. Thibaut, 29.11.2026

#ifndef BATCH_RACE_PROCESSOR_H
#define BATCH_RACE_PROCESSOR_H

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "RACEDspEngine.h"   // FirCrossover, EqBand
#include "FirEq.h"

struct RaceParams {
    double delayUs       = 68.0;
    double attenuationDb = -2.3;
    double centerP       = 0.1;
    double freqLow       = 400.0;
    double freqHigh      = 4530.0;
    double gainDb        = 0.0;      // Headroom / Ausgangsverstaerkung (--gain)
    bool   eqEnabled     = false;
    EqBand eq[3] = { {100.0, 0.707, 0.0}, {1000.0, 0.707, 0.0}, {5000.0, 0.707, 0.0} };
};

// Tatsaechlich verwendete Werte fuer eine bestimmte Abtastrate (nach allen Begrenzungen)
struct RaceEffective {
    int    sampleRate = 0;
    int    dn = 0;                   // Delay in Samples
    double delayUs = 0.0;            // dn in Mikrosekunden zurueckgerechnet
    double attenuationLinear = 0.0;
    double centerP = 0.0;
    double freqLow = 0.0;
    double freqHigh = 0.0;
    double gainLinear = 1.0;
    bool   eqEnabled = false;
    bool   attenuationCapped = false; // a wurde auf kMaxRaceFeedback begrenzt
    bool   crossoverAdjusted = false; // Trennfrequenzen wurden angepasst
};

class BatchRaceProcessor {
public:
    static constexpr int kBlock        = 32768;                  // wie Player (L)
    static constexpr int kFilterLength = 32767;                  // wie Player (M)
    static constexpr int kLatency      = (kFilterLength - 1) / 2; // 16383 Samples, phasenlinear

    BatchRaceProcessor(const RaceParams& params, int sampleRate);
    ~BatchRaceProcessor();
    BatchRaceProcessor(const BatchRaceProcessor&) = delete;
    BatchRaceProcessor& operator=(const BatchRaceProcessor&) = delete;

    // Genau kBlock Samples je Kanal hinein, kBlock Samples je Kanal heraus.
    // Der Ausgang ist um kLatency Samples gegenueber dem Eingang verzoegert.
    void processBlock(const double* inL, const double* inR, double* outL, double* outR);

    const RaceEffective& effective() const { return eff; }
    long nanResets() const { return nanResetCount; }

    static RaceEffective computeEffective(const RaceParams& params, int sampleRate);

    // Der FFTW-Planer ist nicht thread-sicher (fftw_plan_* / fftw_destroy_plan).
    // fftw_execute dagegen schon. Alle Konstruktionen/Zerstoerungen laufen unter diesem Mutex.
    static std::mutex& fftwPlannerMutex();

private:
    RaceEffective eff;
    std::unique_ptr<FirCrossover> xoverL, xoverR;
    std::unique_ptr<FirEq> eq;
    const fftw_complex* eqSpectrum = nullptr;

    std::vector<double> lowL, midL, highL, lowR, midR, highR;
    std::vector<double> delayL, delayR;
    int writeIndex = 0;
    long nanResetCount = 0;
};

#endif
