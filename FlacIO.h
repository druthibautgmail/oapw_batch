// FlacIO.h - FLAC-Ausgabe (24 Bit) mit Uebernahme der Metadaten der Quelldatei
//
// Uebernommen werden alle Vorbis-Comments (TITLE, ARTIST, ALBUMARTIST, DISCNUMBER,
// MUSICBRAINZ_*, ...) und alle eingebetteten Bilder (PICTURE). Neu geschrieben werden
// SEEKTABLE (alle 10 s, schnelles Spulen in Navidrome-Clients) und PADDING (8 KiB,
// spaeteres Taggen ohne Neuschreiben der Datei). Zusaetzlich: Tag OAPW_RACE mit den
// verwendeten Parametern (Reproduzierbarkeit, Wiederaufnahme abgebrochener Laeufe).
//
// U. Thibaut, 29.11.2026

#ifndef OAPW_FLAC_IO_H
#define OAPW_FLAC_IO_H

#include <cstdint>
#include <string>
#include <vector>

#include <FLAC/metadata.h>
#include <FLAC/stream_encoder.h>

namespace FlacIO {

static constexpr const char* kParamTag = "OAPW_RACE";

// Wert eines Vorbis-Comments (erster Treffer, Name ohne Gross-/Kleinschreibung).
// Leerer String, wenn die Datei nicht lesbar ist oder das Tag fehlt.
std::string readTag(const std::string& path, const std::string& name);

class FlacWriter {
public:
    FlacWriter() = default;
    ~FlacWriter();
    FlacWriter(const FlacWriter&) = delete;
    FlacWriter& operator=(const FlacWriter&) = delete;

    // sourcePath: FLAC-Quelle, aus der Tags und Bilder kopiert werden (leer = keine).
    // totalFrames: Laenge in Samples je Kanal (fuer Seektable/Streaminfo, 0 = unbekannt).
    // warning wird gesetzt, wenn die Metadaten der Quelle nicht gelesen werden konnten.
    bool open(const std::string& outPath, int sampleRate, uint64_t totalFrames,
              const std::string& sourcePath, const std::string& paramTagValue,
              std::string& warning, std::string& error);

    // interleaved: L,R,L,R ... als vorzeichenbehaftete 24-Bit-Werte im int32
    bool write(const int32_t* interleaved, size_t frames, std::string& error);

    bool finish(std::string& error);

    // Abbruch: Encoder schliessen, Datei bleibt unvollstaendig (der Aufrufer loescht sie)
    void abort() { release(); }

    int pictureCount() const { return numPictures; }
    int commentCount() const { return numComments; }

private:
    FLAC__StreamEncoder* enc = nullptr;
    std::vector<FLAC__StreamMetadata*> blocks;
    int numPictures = 0;
    int numComments = 0;
    void release();
};

} // namespace FlacIO

#endif
