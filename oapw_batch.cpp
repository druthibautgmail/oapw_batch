// oapw_batch.cpp - OAPW Batch-Prozessor
//
// Durchlaeuft einen Verzeichnisbaum mit .flac/.wav-Dateien, bearbeitet jede Stereo-Datei
// mit RACE (FIR-Weiche + rekursives RACE aus OAPW_Player V21.4) und legt das Ergebnis in
// einem gespiegelten Verzeichnisbaum ab. FLAC bleibt FLAC, WAV bleibt WAV, Ausgabe immer
// 24 Bit bei unveraenderter Abtastrate. Tags und eingebettete Cover werden uebernommen,
// Cover-Dateien (cover.jpg, folder.png, ...) mitkopiert.
//
// U. Thibaut, 29.11.2026

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <clocale>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <sndfile.h>

#include "BatchRaceProcessor.h"
#include "FlacIO.h"

namespace fs = std::filesystem;

static const char* kVersion = "1.0";
static std::atomic<bool> g_abort{false};

static void onSignal(int) {
    g_abort.store(true);
    // Ein zweites Strg+C beendet sofort
    std::signal(SIGINT, SIG_DFL);
    std::signal(SIGTERM, SIG_DFL);
}

// ---------------------------------------------------------------------------------------
// Hilfsfunktionen
// ---------------------------------------------------------------------------------------
static std::string lower(std::string s) {
    for (auto& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

static std::string trim(const std::string& s) {
    size_t a = 0, b = s.size();
    while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

static bool parseNumber(const std::string& in, double& out) {
    const std::string s = trim(in);
    if (s.empty()) return false;
    char* end = nullptr;
    errno = 0;
    const double v = std::strtod(s.c_str(), &end);
    if (end == s.c_str() || *end != '\0' || errno == ERANGE || !std::isfinite(v)) return false;
    out = v;
    return true;
}

static std::string fmt(const char* f, double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), f, v);
    return buf;
}

static std::string duration(double sec) {
    if (!(sec >= 0)) sec = 0;
    const long s = std::lround(sec);
    char buf[32];
    if (s >= 3600) std::snprintf(buf, sizeof(buf), "%ld:%02ld:%02ld", s / 3600, (s / 60) % 60, s % 60);
    else           std::snprintf(buf, sizeof(buf), "%ld:%02ld", s / 60, s % 60);
    return buf;
}

static std::string rateText(int sr) {
    if (sr % 1000 == 0) return std::to_string(sr / 1000) + " kHz";
    return fmt("%.1f kHz", sr / 1000.0);
}

static std::string bitsText(int format) {
    switch (format & SF_FORMAT_SUBMASK) {
        case SF_FORMAT_PCM_S8: case SF_FORMAT_PCM_U8: return "8";
        case SF_FORMAT_PCM_16: return "16";
        case SF_FORMAT_PCM_24: return "24";
        case SF_FORMAT_PCM_32: return "32";
        case SF_FORMAT_FLOAT:  return "32f";
        case SF_FORMAT_DOUBLE: return "64f";
        default: return "?";
    }
}

static bool isSubPath(const fs::path& child, const fs::path& parent) {
    auto c = child.begin(), p = parent.begin();
    for (; p != parent.end(); ++p, ++c) {
        if (p->empty()) continue;           // abschliessender Slash
        if (c == child.end() || *c != *p) return false;
    }
    return true;
}

static double dbfs(double lin) { return lin > 0 ? 20.0 * std::log10(lin) : -200.0; }

// ---------------------------------------------------------------------------------------
// Einstellungen
// ---------------------------------------------------------------------------------------
struct Settings {
    fs::path inDir, outDir;
    RaceParams params;
    int threads = 0;
    bool force = false;
    bool dryRun = false;
    bool copyAll = false;
    std::string reportPath;
    std::string configPath;
};

static const std::set<std::string> kAudioExt = {".flac", ".wav"};
static const std::set<std::string> kImageExt = {".jpg", ".jpeg", ".png", ".gif", ".bmp", ".webp", ".tif", ".tiff"};

static void printHelp() {
    std::cout <<
R"(OAPW Batch-Prozessor )" << kVersion << R"( - RACE fuer ganze Musikbibliotheken

Aufruf:
  oapw_batch --in <Quellordner> --out <Zielordner> [Optionen]

RACE-Parameter (Standard = Werkseinstellung OAPW_Player V21.4):
  --delay <us>          Interaural Delay in Mikrosekunden          (68)
  --attenuation <dB>    Daempfung, <= 0 dB (auch --att)              (-2.3)
  --center <0..1>       Center-Parameter p                          (0.1)
  --low <Hz>            untere Trennfrequenz (Bass an RACE vorbei)  (400)
  --high <Hz>           obere Trennfrequenz (Hoehen an RACE vorbei) (4530)
  --gain <dB>           Headroom / Ausgangspegel, -24..+6 dB        (0.0)
  --eq-band B,F,Q,G     EQ-Band B (1..3) mit Frequenz, Q, Gain; schaltet EQ ein
  --no-eq               EQ ausschalten (auch wenn --config ihn einschaltet)
  --config <Datei>      Werte aus einer oapw_config.txt des Players uebernehmen
                        (delay, att, center, freqLow, freqHigh, eqActive, eq*).
                        Angaben auf der Kommandozeile haben Vorrang.

Ablauf:
  --threads <n>         parallele Dateien (Standard: Anzahl CPU-Kerne)
  --force               alles neu berechnen (sonst werden fertige Dateien mit
                        gleichen Parametern uebersprungen)
  --copy-all            alle uebrigen Dateien mitkopieren (Standard: nur Bilder)
  --report <Datei>      CSV-Report (Standard: <Zielordner>/oapw_batch_report.csv)
  --dry-run             nur anzeigen, was getan wuerde
  --help, --version

Beispiel:
  oapw_batch --in /mnt/raid/music/flac --out /mnt/raid/music/flac_race \
             --delay 68 --attenuation -2.3 --low 600 --high 3500 --gain -1.0
)";
}

static bool loadPlayerConfig(const std::string& path, RaceParams& p, std::vector<std::string>& notes, std::string& err) {
    std::ifstream f(path);
    if (!f.is_open()) { err = "Config-Datei nicht lesbar: " + path; return false; }
    std::string line;
    std::vector<std::string> ignored;
    int lineNo = 0;
    while (std::getline(f, line)) {
        ++lineNo;
        line = trim(line);
        if (line.empty() || line[0] == '#') continue;
        const auto pos = line.find('=');
        if (pos == std::string::npos) continue;
        const std::string key = trim(line.substr(0, pos));
        double v = 0;
        if (!parseNumber(line.substr(pos + 1), v)) {
            notes.push_back("Config Zeile " + std::to_string(lineNo) + " ignoriert (kein Zahlenwert): " + line);
            continue;
        }
        if      (key == "delay")    p.delayUs = v;
        else if (key == "att")      p.attenuationDb = v;
        else if (key == "center")   p.centerP = v;
        else if (key == "freqLow")  p.freqLow = v;
        else if (key == "freqHigh" || key == "freq") p.freqHigh = v;
        else if (key == "eqActive") p.eqEnabled = (v != 0);
        else if (key.size() == 4 && key.compare(0, 2, "eq") == 0 && key[2] >= '0' && key[2] <= '2') {
            EqBand& b = p.eq[key[2] - '0'];
            if (key[3] == 'f') b.f = v; else if (key[3] == 'q') b.q = v; else if (key[3] == 'g') b.g = v;
        }
        else if ((key == "race" || key == "filters") && v == 0) {
            notes.push_back("Config: " + key + "=0 wird ignoriert (im Batch ist RACE immer an)");
        }
        else ignored.push_back(key);
    }
    if (!ignored.empty()) {
        std::string s = "Config: nicht verwendet (nur fuer den Player): ";
        for (size_t i = 0; i < ignored.size(); ++i) s += (i ? ", " : "") + ignored[i];
        notes.push_back(s);
    }
    return true;
}

// Rueckgabe: 0 = weiter, 1 = Ende ok (help/version), 2 = Fehler
static int parseArgs(int argc, char** argv, Settings& S, std::vector<std::string>& notes) {
    std::vector<std::string> args(argv + 1, argv + argc);

    // 1. Durchgang: --config zuerst, damit die Kommandozeile Vorrang hat
    for (size_t i = 0; i < args.size(); ++i) {
        std::string a = args[i], val;
        const bool hasEq = a.rfind("--config=", 0) == 0;
        if (a == "--config" || hasEq) {
            if (hasEq) val = a.substr(9);
            else if (i + 1 < args.size()) val = args[++i];
            else { std::cerr << "Fehler: --config braucht einen Dateinamen\n"; return 2; }
            std::string err;
            if (!loadPlayerConfig(val, S.params, notes, err)) { std::cerr << "Fehler: " << err << "\n"; return 2; }
            S.configPath = val;
        }
    }

    bool noEq = false;
    for (size_t i = 0; i < args.size(); ++i) {
        std::string a = args[i];
        std::string val;
        bool inlineVal = false;
        if (a.rfind("--", 0) == 0) {
            const auto eq = a.find('=');
            if (eq != std::string::npos) { val = a.substr(eq + 1); a = a.substr(0, eq); inlineVal = true; }
        }
        auto need = [&](std::string& out) -> bool {
            if (inlineVal) { out = val; return true; }
            if (i + 1 >= args.size()) { std::cerr << "Fehler: " << a << " braucht einen Wert\n"; return false; }
            out = args[++i];
            return true;
        };
        auto needNum = [&](double& out) -> bool {
            std::string s;
            if (!need(s)) return false;
            if (!parseNumber(s, out)) { std::cerr << "Fehler: ungueltige Zahl fuer " << a << ": " << s << "\n"; return false; }
            return true;
        };

        if (a == "--help" || a == "-h") { printHelp(); return 1; }
        else if (a == "--version") { std::cout << "oapw_batch " << kVersion << "\n"; return 1; }
        else if (a == "--config") { if (!inlineVal) ++i; }  // schon im 1. Durchgang verarbeitet
        else if (a == "--in")  { std::string s; if (!need(s)) return 2; S.inDir = s; }
        else if (a == "--out") { std::string s; if (!need(s)) return 2; S.outDir = s; }
        else if (a == "--delay")                     { if (!needNum(S.params.delayUs)) return 2; }
        else if (a == "--attenuation" || a == "--att") { if (!needNum(S.params.attenuationDb)) return 2; }
        else if (a == "--center")                    { if (!needNum(S.params.centerP)) return 2; }
        else if (a == "--low" || a == "--freq-low")  { if (!needNum(S.params.freqLow)) return 2; }
        else if (a == "--high" || a == "--freq-high"){ if (!needNum(S.params.freqHigh)) return 2; }
        else if (a == "--gain")                      { if (!needNum(S.params.gainDb)) return 2; }
        else if (a == "--no-eq")                     { noEq = true; }
        else if (a == "--eq-band") {
            std::string s; if (!need(s)) return 2;
            std::vector<double> v; std::stringstream ss(s); std::string part;
            while (std::getline(ss, part, ',')) { double d; if (!parseNumber(part, d)) { v.clear(); break; } v.push_back(d); }
            if (v.size() != 4 || v[0] < 1 || v[0] > 3 || v[0] != std::floor(v[0])) {
                std::cerr << "Fehler: --eq-band erwartet B,F,Q,G mit B = 1..3, z.B. --eq-band 1,100,0.7,-3\n"; return 2;
            }
            S.params.eq[static_cast<int>(v[0]) - 1] = {v[1], v[2], v[3]};
            S.params.eqEnabled = true;
        }
        else if (a == "--threads") { double d; if (!needNum(d)) return 2; S.threads = static_cast<int>(d); }
        else if (a == "--force")    S.force = true;
        else if (a == "--dry-run")  S.dryRun = true;
        else if (a == "--copy-all") S.copyAll = true;
        else if (a == "--report")   { if (!need(S.reportPath)) return 2; }
        else { std::cerr << "Fehler: unbekannte Option " << args[i] << " (siehe --help)\n"; return 2; }
    }
    if (noEq) S.params.eqEnabled = false;

    // --- Pruefungen ---
    const RaceParams& p = S.params;
    if (S.inDir.empty() || S.outDir.empty()) { std::cerr << "Fehler: --in und --out sind Pflicht (siehe --help)\n"; return 2; }
    if (!(p.delayUs >= 1.0 && p.delayUs <= 1000.0)) { std::cerr << "Fehler: --delay muss zwischen 1 und 1000 us liegen\n"; return 2; }
    if (p.attenuationDb > 0.0) { std::cerr << "Fehler: --attenuation muss <= 0 dB sein (z.B. -2.3)\n"; return 2; }
    if (p.attenuationDb < -40.0) { std::cerr << "Fehler: --attenuation unter -40 dB ist nicht sinnvoll\n"; return 2; }
    if (!(p.centerP >= 0.0 && p.centerP <= 1.0)) { std::cerr << "Fehler: --center muss zwischen 0 und 1 liegen\n"; return 2; }
    if (!(p.gainDb >= -24.0 && p.gainDb <= 6.0)) { std::cerr << "Fehler: --gain muss zwischen -24 und +6 dB liegen\n"; return 2; }
    if (!(p.freqLow >= 20.0 && p.freqHigh <= 40000.0 && p.freqLow < p.freqHigh)) {
        std::cerr << "Fehler: Trennfrequenzen muessen 20 Hz <= low < high sein\n"; return 2;
    }
    for (int b = 0; b < 3 && p.eqEnabled; ++b) {
        if (!(p.eq[b].f > 0 && p.eq[b].q > 0)) { std::cerr << "Fehler: EQ-Band " << b + 1 << " ungueltig\n"; return 2; }
    }
    if (S.threads < 0 || S.threads > 64) { std::cerr << "Fehler: --threads 1..64\n"; return 2; }
    if (S.threads == 0) S.threads = std::max(1u, std::thread::hardware_concurrency());

    std::error_code ec;
    if (!fs::is_directory(S.inDir, ec)) { std::cerr << "Fehler: Quellordner existiert nicht: " << S.inDir << "\n"; return 2; }
    S.inDir = fs::canonical(S.inDir, ec);
    S.outDir = fs::weakly_canonical(fs::absolute(S.outDir, ec), ec);
    if (S.outDir == S.inDir || isSubPath(S.outDir, S.inDir) || isSubPath(S.inDir, S.outDir)) {
        std::cerr << "Fehler: Ziel- und Quellordner duerfen nicht ineinander liegen\n"; return 2;
    }
    if (S.reportPath.empty()) S.reportPath = (S.outDir / "oapw_batch_report.csv").string();
    return 0;
}

static std::string paramTag(const RaceParams& p) {
    std::string s = std::string("oapw_batch ") + kVersion +
        "; delay=" + fmt("%.1f", p.delayUs) + "us" +
        "; att=" + fmt("%.2f", -std::abs(p.attenuationDb)) + "dB" +
        "; center=" + fmt("%.3f", p.centerP) +
        "; low=" + fmt("%.1f", p.freqLow) + "Hz" +
        "; high=" + fmt("%.1f", p.freqHigh) + "Hz" +
        "; gain=" + fmt("%.2f", p.gainDb) + "dB";
    bool eqOn = false;
    for (int b = 0; b < 3; ++b) if (p.eqEnabled && p.eq[b].g != 0.0) eqOn = true;
    if (!eqOn) s += "; eq=off";
    else {
        s += "; eq=";
        bool first = true;
        for (int b = 0; b < 3; ++b) {
            if (p.eq[b].g == 0.0) continue;
            s += (first ? "" : ",") + fmt("%.1f", p.eq[b].f) + "/" + fmt("%.2f", p.eq[b].q) + "/" + fmt("%.2f", p.eq[b].g);
            first = false;
        }
    }
    return s;
}

// ---------------------------------------------------------------------------------------
// Auftraege und Ergebnisse
// ---------------------------------------------------------------------------------------
enum class JobKind { Audio, Copy };
struct Job { JobKind kind; fs::path src, dst; std::string rel; };

enum class Status { Ok, Skipped, Copied, CopiedUnprocessed, Error, Aborted };
static const char* statusText(Status s) {
    switch (s) {
        case Status::Ok: return "OK";
        case Status::Skipped: return "VORHANDEN";
        case Status::Copied: return "KOPIERT";
        case Status::CopiedUnprocessed: return "UNBEARBEITET";
        case Status::Error: return "FEHLER";
        case Status::Aborted: return "ABBRUCH";
    }
    return "?";
}

struct Result {
    Status status = Status::Error;
    std::string message;
    int sampleRate = 0;
    std::string bitsIn;
    int64_t frames = 0;
    int64_t oversL = 0, oversR = 0, overEvents = 0;
    double peak = 0.0;        // linear, vor Begrenzung
    double seconds = 0.0;     // Rechenzeit
    int pictures = 0;
    bool processed = false;
};

// Begrenzung auf 24 Bit mit Zaehlung der Uebersteuerungen
struct ClipCounter {
    int64_t overs[2] = {0, 0};
    int64_t events = 0;
    bool inOver = false;
    double peak = 0.0;
    int64_t nonFinite = 0;

    inline int32_t q(double x, int ch, bool& over) {
        if (!std::isfinite(x)) { ++nonFinite; x = 0.0; }
        const double ax = std::fabs(x);
        if (ax > peak) peak = ax;
        double v = std::nearbyint(x * 8388608.0);
        if (v > 8388607.0)       { v = 8388607.0;  ++overs[ch]; over = true; }
        else if (v < -8388608.0) { v = -8388608.0; ++overs[ch]; over = true; }
        return static_cast<int32_t>(v);
    }
    inline void frameDone(bool over) {
        if (over && !inOver) ++events;
        inOver = over;
    }
};

class WavWriter {
public:
    ~WavWriter() { if (f) sf_close(f); }
    bool open(const std::string& path, int sr, int64_t frames, SNDFILE* source, const std::string& tag, std::string& err) {
        SF_INFO info{};
        info.samplerate = sr;
        info.channels = 2;
        // WAV ist auf 4 GB begrenzt; laengere Dateien (z.B. 192 kHz > 60 min) als RF64
        const bool big = frames * 6 > 4000000000LL;
        info.format = (big ? SF_FORMAT_RF64 : SF_FORMAT_WAV) | SF_FORMAT_PCM_24;
        f = sf_open(path.c_str(), SFM_WRITE, &info);
        if (!f) { err = std::string("WAV nicht schreibbar: ") + sf_strerror(nullptr); return false; }
        static const int ids[] = {SF_STR_TITLE, SF_STR_COPYRIGHT, SF_STR_ARTIST, SF_STR_COMMENT, SF_STR_DATE,
                                  SF_STR_ALBUM, SF_STR_LICENSE, SF_STR_TRACKNUMBER, SF_STR_GENRE};
        for (int id : ids) {
            const char* s = sf_get_string(source, id);
            if (s && *s) sf_set_string(f, id, s);
        }
        sf_set_string(f, SF_STR_SOFTWARE, (std::string(FlacIO::kParamTag) + " " + tag).c_str());
        return true;
    }
    bool write(const int32_t* interleaved24, size_t frames, std::string& err) {
        buf.resize(frames * 2);
        for (size_t i = 0; i < frames * 2; ++i) buf[i] = static_cast<int>(static_cast<uint32_t>(interleaved24[i]) << 8);
        if (sf_writef_int(f, buf.data(), static_cast<sf_count_t>(frames)) != static_cast<sf_count_t>(frames)) {
            err = std::string("WAV-Schreibfehler: ") + sf_strerror(f);
            return false;
        }
        return true;
    }
    void abort() { if (f) { sf_close(f); f = nullptr; } }
    bool finish(std::string& err) {
        const int rc = sf_close(f);
        f = nullptr;
        if (rc != 0) { err = "WAV konnte nicht abgeschlossen werden"; return false; }
        return true;
    }
private:
    SNDFILE* f = nullptr;
    std::vector<int> buf;
};

static bool existingMatches(const fs::path& dst, bool isFlac, const std::string& tag) {
    std::error_code ec;
    if (!fs::exists(dst, ec)) return false;
    if (isFlac) return FlacIO::readTag(dst.string(), FlacIO::kParamTag) == tag;
    SF_INFO info{};
    SNDFILE* f = sf_open(dst.c_str(), SFM_READ, &info);
    if (!f) return false;
    const char* s = sf_get_string(f, SF_STR_SOFTWARE);
    // libsndfile haengt beim Schreiben " (libsndfile-x.y.z)" an -> Praefix vergleichen
    const std::string want = std::string(FlacIO::kParamTag) + " " + tag;
    const bool match = s && std::string(s).compare(0, want.size(), want) == 0 &&
                       (std::strlen(s) == want.size() || s[want.size()] == ' ');
    sf_close(f);
    return match;
}

static bool needsCopy(const fs::path& src, const fs::path& dst, bool force) {
    std::error_code ec;
    if (force || !fs::exists(dst, ec)) return true;
    if (fs::file_size(src, ec) != fs::file_size(dst, ec)) return true;
    return fs::last_write_time(src, ec) > fs::last_write_time(dst, ec);
}

static bool copyFile(const fs::path& src, const fs::path& dst, std::string& err) {
    std::error_code ec;
    fs::create_directories(dst.parent_path(), ec);
    fs::path tmp = dst; tmp += ".oapwtmp";
    fs::copy_file(src, tmp, fs::copy_options::overwrite_existing, ec);
    if (!ec) fs::rename(tmp, dst, ec);
    if (ec) { fs::remove(tmp); err = ec.message(); return false; }
    return true;
}

static Result processAudio(const Job& job, const Settings& S, const std::string& tag) {
    Result r;
    const auto t0 = std::chrono::steady_clock::now();
    const bool isFlac = lower(job.src.extension().string()) == ".flac";

    SF_INFO info{};
    SNDFILE* in = sf_open(job.src.c_str(), SFM_READ, &info);
    if (!in) { r.message = std::string("nicht lesbar: ") + sf_strerror(nullptr); return r; }
    struct Closer { SNDFILE* f; ~Closer() { if (f) sf_close(f); } } inCloser{in};

    r.sampleRate = info.samplerate;
    r.bitsIn = bitsText(info.format);
    r.frames = info.frames;

    if (info.channels != 2) {
        // Mono/Mehrkanal: RACE ist nur fuer Stereo definiert -> unveraendert uebernehmen,
        // damit die Bibliothek vollstaendig bleibt
        r.message = std::to_string(info.channels) + " Kanaele, unveraendert kopiert";
        if (!needsCopy(job.src, job.dst, S.force)) { r.status = Status::Skipped; return r; }
        std::string err;
        if (!copyFile(job.src, job.dst, err)) { r.status = Status::Error; r.message = "Kopieren: " + err; return r; }
        r.status = Status::CopiedUnprocessed;
        return r;
    }

    if (!S.force && existingMatches(job.dst, isFlac, tag)) { r.status = Status::Skipped; return r; }

    std::error_code ec;
    fs::create_directories(job.dst.parent_path(), ec);
    if (ec) { r.message = "Zielordner: " + ec.message(); return r; }
    fs::path tmp = job.dst; tmp += ".oapwtmp";   // halbfertige Dateien tragen nie den Endnamen

    std::unique_ptr<BatchRaceProcessor> proc;
    try { proc = std::make_unique<BatchRaceProcessor>(S.params, info.samplerate); }
    catch (const std::exception& e) { r.message = std::string("DSP: ") + e.what(); return r; }

    FlacIO::FlacWriter flac;
    WavWriter wav;
    std::string err, warn;
    const uint64_t totalFrames = info.frames > 0 ? static_cast<uint64_t>(info.frames) : 0;
    bool ok = isFlac ? flac.open(tmp.string(), info.samplerate, totalFrames, job.src.string(), tag, warn, err)
                     : wav.open(tmp.string(), info.samplerate, info.frames, in, tag, err);
    if (!ok) { fs::remove(tmp, ec); r.message = err; return r; }

    constexpr int L = BatchRaceProcessor::kBlock;
    constexpr int64_t D = BatchRaceProcessor::kLatency;
    std::vector<double> rbuf(static_cast<size_t>(L) * 2), inL(L), inR(L), outL(L), outR(L);
    std::vector<int32_t> obuf(static_cast<size_t>(L) * 2);
    ClipCounter clip;

    int64_t readTotal = 0, produced = 0, written = 0;
    bool eof = false;
    bool aborted = false;

    while (ok) {
        if (g_abort.load()) { aborted = true; break; }
        sf_count_t got = 0;
        if (!eof) {
            got = sf_readf_double(in, rbuf.data(), L);
            if (got < 0) got = 0;
            if (got < L) {
                eof = true;
                if (sf_error(in) != SF_ERR_NO_ERROR) { err = std::string("Lesefehler: ") + sf_strerror(in); ok = false; break; }
            }
        }
        for (sf_count_t i = 0; i < got; ++i) { inL[i] = rbuf[2 * i]; inR[i] = rbuf[2 * i + 1]; }
        for (int i = static_cast<int>(got); i < L; ++i) { inL[i] = 0.0; inR[i] = 0.0; }
        readTotal += got;

        proc->processBlock(inL.data(), inR.data(), outL.data(), outR.data());

        // Ausgabeindex o entspricht Eingabeindex o - D (phasenlineare FIR-Latenz)
        size_t n = 0;
        for (int k = 0; k < L; ++k) {
            const int64_t srcIdx = produced + k - D;
            if (srcIdx < 0) continue;
            if (srcIdx >= readTotal) break;     // nur nach Dateiende moeglich
            bool over = false;
            obuf[2 * n]     = clip.q(outL[k], 0, over);
            obuf[2 * n + 1] = clip.q(outR[k], 1, over);
            clip.frameDone(over);
            ++n;
        }
        produced += L;
        if (n > 0) {
            ok = isFlac ? flac.write(obuf.data(), n, err) : wav.write(obuf.data(), n, err);
            written += static_cast<int64_t>(n);
        }
        if (eof && written >= readTotal) break;
    }

    if (ok && !aborted) ok = isFlac ? flac.finish(err) : wav.finish(err);

    r.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    r.frames = readTotal;
    r.oversL = clip.overs[0];
    r.oversR = clip.overs[1];
    r.overEvents = clip.events;
    r.peak = clip.peak;
    r.pictures = flac.pictureCount();

    if (aborted || !ok) {
        flac.abort();
        wav.abort();
        fs::remove(tmp, ec);
        r.status = aborted ? Status::Aborted : Status::Error;
        r.message = aborted ? "abgebrochen" : err;
        return r;
    }

    fs::rename(tmp, job.dst, ec);
    if (ec) { fs::remove(tmp, ec); r.message = "Umbenennen: " + ec.message(); return r; }

    r.status = Status::Ok;
    r.processed = true;
    std::vector<std::string> msg;
    if (!warn.empty()) msg.push_back(warn);
    if (clip.nonFinite > 0) msg.push_back(std::to_string(clip.nonFinite) + " ungueltige Samples (NaN/Inf) auf 0 gesetzt");
    if (proc->nanResets() > 0) msg.push_back("RACE-Zustand " + std::to_string(proc->nanResets()) + "x zurueckgesetzt");
    for (size_t i = 0; i < msg.size(); ++i) r.message += (i ? "; " : "") + msg[i];
    return r;
}

// ---------------------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------------------
int main(int argc, char** argv) {
    std::setlocale(LC_ALL, "C");

    Settings S;
    std::vector<std::string> notes;
    const int pr = parseArgs(argc, argv, S, notes);
    if (pr == 1) return 0;
    if (pr == 2) return 2;

    const std::string tag = paramTag(S.params);

    std::cout << "=== OAPW Batch-Prozessor " << kVersion << " (RACE wie OAPW_Player V21.4) ===\n";
    std::cout << "Quelle:  " << S.inDir.string() << "\n";
    std::cout << "Ziel:    " << S.outDir.string() << "\n";
    if (!S.configPath.empty()) std::cout << "Config:  " << S.configPath << "\n";
    for (const auto& n : notes) std::cout << "Hinweis: " << n << "\n";
    std::cout << "Parameter: " << tag.substr(tag.find(';') + 2) << "\n";

    // Effektive Werte fuer die ueblichen Abtastraten
    {
        const RaceEffective e44 = BatchRaceProcessor::computeEffective(S.params, 44100);
        if (e44.attenuationCapped) std::cout << "Hinweis: Attenuation auf -0.45 dB begrenzt (Stabilitaet der Rekursion)\n";
        std::cout << "Delay je Abtastrate:";
        for (int sr : {44100, 48000, 88200, 96000, 176400, 192000}) {
            const RaceEffective e = BatchRaceProcessor::computeEffective(S.params, sr);
            std::cout << "  " << rateText(sr) << ": " << e.dn << " (" << fmt("%.1f", e.delayUs) << " us)";
        }
        std::cout << "\n";
        if (e44.crossoverAdjusted)
            std::cout << "Hinweis: Trennfrequenzen angepasst auf " << fmt("%.0f", e44.freqLow) << " / "
                      << fmt("%.0f", e44.freqHigh) << " Hz (Mindestabstand 200 Hz)\n";
    }

    // --- Verzeichnisbaum einsammeln ---
    std::vector<Job> jobs;
    std::map<std::string, int> ignoredExt;
    std::error_code ec;
    for (auto it = fs::recursive_directory_iterator(S.inDir, fs::directory_options::skip_permission_denied, ec);
         it != fs::recursive_directory_iterator(); it.increment(ec)) {
        if (ec) { std::cerr << "Warnung: " << ec.message() << "\n"; ec.clear(); continue; }
        const std::string name = it->path().filename().string();
        // Versteckte Dateien/Ordner, macOS-Reste und Synology-Indexordner auslassen
        if (name.empty() || name[0] == '.' || name == "@eaDir" || name == "#recycle") {
            if (it->is_directory(ec)) it.disable_recursion_pending();
            continue;
        }
        if (!it->is_regular_file(ec)) continue;
        const std::string ext = lower(it->path().extension().string());
        if (ext == ".oapwtmp") continue;
        const fs::path rel = fs::relative(it->path(), S.inDir, ec);
        Job j{JobKind::Copy, it->path(), S.outDir / rel, rel.string()};
        if (kAudioExt.count(ext)) j.kind = JobKind::Audio;
        else if (kImageExt.count(ext) || S.copyAll) j.kind = JobKind::Copy;
        else { ignoredExt[ext.empty() ? "(ohne Endung)" : ext]++; continue; }
        jobs.push_back(std::move(j));
    }
    std::sort(jobs.begin(), jobs.end(), [](const Job& a, const Job& b) { return a.rel < b.rel; });

    const size_t nAudio = std::count_if(jobs.begin(), jobs.end(), [](const Job& j) { return j.kind == JobKind::Audio; });
    std::cout << "Gefunden: " << nAudio << " Audiodateien, " << jobs.size() - nAudio << " Begleitdateien";
    if (!ignoredExt.empty()) {
        std::cout << ", nicht uebernommen:";
        for (const auto& [e, n] : ignoredExt) std::cout << " " << n << "x " << e;
        std::cout << " (--copy-all)";
    }
    std::cout << "\nThreads: " << S.threads << (S.force ? ", --force" : "") << "\n\n";

    if (S.dryRun) {
        for (const auto& j : jobs) {
            const bool isFlac = lower(j.src.extension().string()) == ".flac";
            std::string what;
            if (j.kind == JobKind::Audio) {
                SF_INFO info{};
                SNDFILE* f = sf_open(j.src.c_str(), SFM_READ, &info);
                if (!f) what = "nicht lesbar";
                else if (info.channels != 2) what = needsCopy(j.src, j.dst, S.force) ? "kopieren, nicht Stereo" : "vorhanden";
                else what = (!S.force && existingMatches(j.dst, isFlac, tag)) ? "vorhanden" : "RACE";
                if (f) sf_close(f);
            }
            else what = needsCopy(j.src, j.dst, S.force) ? "kopieren" : "vorhanden";
            std::cout << "  [" << what << "] " << j.rel << "\n";
        }
        std::cout << "\n--dry-run: nichts geschrieben.\n";
        return 0;
    }

    fs::create_directories(S.outDir, ec);
    if (ec) { std::cerr << "Fehler: Zielordner nicht anlegbar: " << ec.message() << "\n"; return 2; }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    // --- Parallel abarbeiten ---
    std::vector<Result> results(jobs.size());
    for (auto& r : results) { r.status = Status::Aborted; r.message = "nicht begonnen"; }
    std::atomic<size_t> next{0};
    std::atomic<size_t> done{0};
    std::mutex logMutex;
    const auto tStart = std::chrono::steady_clock::now();
    const size_t width = std::to_string(jobs.size()).size();

    auto worker = [&]() {
        while (!g_abort.load()) {
            const size_t i = next.fetch_add(1);
            if (i >= jobs.size()) break;
            const Job& j = jobs[i];
            Result r;
            if (j.kind == JobKind::Audio) {
                r = processAudio(j, S, tag);
            } else {
                if (!needsCopy(j.src, j.dst, S.force)) r.status = Status::Skipped;
                else {
                    std::string err;
                    r.status = copyFile(j.src, j.dst, err) ? Status::Copied : Status::Error;
                    r.message = err;
                }
            }
            results[i] = r;
            const size_t d = ++done;

            std::ostringstream line;
            line << "[" << std::string(width - std::to_string(d).size(), ' ') << d << "/" << jobs.size() << "] "
                 << statusText(r.status) << "  " << j.rel;
            if (r.processed) {
                const double audioSec = r.sampleRate > 0 ? static_cast<double>(r.frames) / r.sampleRate : 0.0;
                line << "  " << rateText(r.sampleRate) << "/" << r.bitsIn << "->24 Bit  " << duration(audioSec)
                     << "  Spitze " << fmt("%+.2f", dbfs(r.peak)) << " dBFS  ";
                if (r.oversL + r.oversR == 0) line << "keine Uebersteuerung";
                else line << "UEBERSTEUERT: " << (r.oversL + r.oversR) << " Samples (L " << r.oversL << ", R " << r.oversR
                          << ") an " << r.overEvents << " Stellen";
                line << "  (" << fmt("%.1f", r.seconds) << " s, " << fmt("%.0f", r.seconds > 0 ? audioSec / r.seconds : 0) << "x)";
            }
            if (!r.message.empty()) line << "  - " << r.message;
            std::lock_guard<std::mutex> lock(logMutex);
            std::cout << line.str() << std::endl;
        }
    };

    std::vector<std::thread> pool;
    for (int t = 0; t < S.threads; ++t) pool.emplace_back(worker);
    for (auto& t : pool) t.join();

    const double totalSec = std::chrono::duration<double>(std::chrono::steady_clock::now() - tStart).count();

    // --- Report ---
    {
        std::ofstream rep(S.reportPath);
        if (rep.is_open()) {
            rep << "# " << tag << "\n";
            rep << "status;datei;abtastrate;bit_quelle;dauer_s;uebersteuert_L;uebersteuert_R;stellen;spitze_dBFS;rechenzeit_s;meldung\n";
            for (size_t i = 0; i < jobs.size(); ++i) {
                const Result& r = results[i];
                if (jobs[i].kind != JobKind::Audio && r.status != Status::Error) continue;
                std::string file = jobs[i].rel, msg = r.message;
                for (auto* s : {&file, &msg}) { size_t p = 0; while ((p = s->find('"', p)) != std::string::npos) { s->insert(p, 1, '"'); p += 2; } }
                rep << statusText(r.status) << ";\"" << file << "\";" << r.sampleRate << ";" << r.bitsIn << ";"
                    << fmt("%.2f", r.sampleRate > 0 ? static_cast<double>(r.frames) / r.sampleRate : 0.0) << ";"
                    << r.oversL << ";" << r.oversR << ";" << r.overEvents << ";"
                    << (r.processed ? fmt("%.2f", dbfs(r.peak)) : "") << ";" << fmt("%.1f", r.seconds) << ";\"" << msg << "\"\n";
            }
        } else {
            std::cerr << "Warnung: Report nicht schreibbar: " << S.reportPath << "\n";
        }
    }

    // --- Zusammenfassung ---
    std::map<Status, int> count;
    int overFiles = 0;
    double maxPeak = 0.0, audioTotal = 0.0;
    std::string maxPeakFile;
    for (size_t i = 0; i < jobs.size(); ++i) {
        const Result& r = results[i];
        count[r.status]++;
        if (r.processed) {
            audioTotal += r.sampleRate > 0 ? static_cast<double>(r.frames) / r.sampleRate : 0.0;
            if (r.oversL + r.oversR > 0) ++overFiles;
            if (r.peak > maxPeak) { maxPeak = r.peak; maxPeakFile = jobs[i].rel; }
        }
    }

    std::cout << "\n=== Zusammenfassung ===\n";
    std::cout << "RACE bearbeitet:     " << count[Status::Ok] << " Dateien (" << duration(audioTotal) << " Musik in "
              << duration(totalSec) << ", " << fmt("%.0f", totalSec > 0 ? audioTotal / totalSec : 0) << "x Echtzeit)\n";
    std::cout << "schon vorhanden:     " << count[Status::Skipped] << "\n";
    std::cout << "kopiert:             " << count[Status::Copied] << " Begleitdateien, "
              << count[Status::CopiedUnprocessed] << " Nicht-Stereo-Dateien unbearbeitet\n";
    if (count[Status::Error]) std::cout << "FEHLER:              " << count[Status::Error] << " (siehe oben / Report)\n";
    if (count[Status::Aborted]) std::cout << "ABGEBROCHEN:         " << count[Status::Aborted]
                                          << " Dateien offen - erneuter Aufruf setzt fort\n";
    if (count[Status::Ok] > 0) {
        std::cout << "mit Uebersteuerung:  " << overFiles << " von " << count[Status::Ok] << " Dateien\n";
        std::cout << "hoechste Spitze:     " << fmt("%+.2f", dbfs(maxPeak)) << " dBFS (" << maxPeakFile << ")\n";
        if (maxPeak > 8388607.0 / 8388608.0) {
            const double rec = std::floor((S.params.gainDb - dbfs(maxPeak) - 0.05) * 10.0) / 10.0;
            std::cout << "ohne Uebersteuerung: --gain " << fmt("%.1f", rec) << " (aktuell " << fmt("%.1f", S.params.gainDb) << ")\n";
        }
    }
    std::cout << "Report:              " << S.reportPath << "\n";

    if (g_abort.load()) return 130;
    return count[Status::Error] ? 1 : 0;
}
