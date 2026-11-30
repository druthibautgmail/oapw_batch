// FlacIO.cpp - FLAC-Ausgabe (24 Bit) mit Uebernahme der Metadaten der Quelldatei
// U. Thibaut, 29.11.2026

#include "FlacIO.h"

#include <cctype>
#include <cstring>

namespace FlacIO {

static bool entryNameIs(const FLAC__StreamMetadata_VorbisComment_Entry& e, const std::string& name,
                        std::string* valueOut) {
    const char* s = reinterpret_cast<const char*>(e.entry);
    const size_t len = e.length;
    if (len <= name.size() || s[name.size()] != '=') return false;
    for (size_t i = 0; i < name.size(); ++i) {
        if (std::toupper(static_cast<unsigned char>(s[i])) != std::toupper(static_cast<unsigned char>(name[i])))
            return false;
    }
    if (valueOut) valueOut->assign(s + name.size() + 1, len - name.size() - 1);
    return true;
}

std::string readTag(const std::string& path, const std::string& name) {
    FLAC__StreamMetadata* tags = nullptr;
    if (!FLAC__metadata_get_tags(path.c_str(), &tags) || tags == nullptr) return {};
    std::string value;
    const auto& vc = tags->data.vorbis_comment;
    for (FLAC__uint32 i = 0; i < vc.num_comments; ++i) {
        if (entryNameIs(vc.comments[i], name, &value)) break;
    }
    FLAC__metadata_object_delete(tags);
    return value;
}

FlacWriter::~FlacWriter() { release(); }

void FlacWriter::release() {
    if (enc) {
        // finish() wurde nicht aufgerufen (Fehler/Abbruch): Encoder sauber schliessen.
        // Die unvollstaendige Datei entfernt der Aufrufer.
        if (FLAC__stream_encoder_get_state(enc) == FLAC__STREAM_ENCODER_OK) FLAC__stream_encoder_finish(enc);
        FLAC__stream_encoder_delete(enc);
        enc = nullptr;
    }
    for (auto* b : blocks) FLAC__metadata_object_delete(b);
    blocks.clear();
}

bool FlacWriter::open(const std::string& outPath, int sampleRate, uint64_t totalFrames,
                      const std::string& sourcePath, const std::string& paramTagValue,
                      std::string& warning, std::string& error) {
    release();
    numPictures = 0;
    numComments = 0;

    // --- Metadaten der Quelle einsammeln ---
    FLAC__StreamMetadata* vc = nullptr;
    std::vector<FLAC__StreamMetadata*> pictures;

    if (!sourcePath.empty()) {
        FLAC__Metadata_Chain* chain = FLAC__metadata_chain_new();
        if (chain && FLAC__metadata_chain_read(chain, sourcePath.c_str())) {
            FLAC__Metadata_Iterator* it = FLAC__metadata_iterator_new();
            if (it) {
                FLAC__metadata_iterator_init(it, chain);
                do {
                    const FLAC__MetadataType t = FLAC__metadata_iterator_get_block_type(it);
                    if (t == FLAC__METADATA_TYPE_VORBIS_COMMENT && vc == nullptr) {
                        vc = FLAC__metadata_object_clone(FLAC__metadata_iterator_get_block(it));
                    } else if (t == FLAC__METADATA_TYPE_PICTURE) {
                        FLAC__StreamMetadata* pic = FLAC__metadata_object_clone(FLAC__metadata_iterator_get_block(it));
                        if (pic) pictures.push_back(pic);
                    }
                    // STREAMINFO, SEEKTABLE, PADDING werden neu erzeugt; CUESHEET/APPLICATION entfallen
                } while (FLAC__metadata_iterator_next(it));
                FLAC__metadata_iterator_delete(it);
            }
        } else if (chain) {
            warning = std::string("Metadaten der Quelle nicht lesbar (") +
                      FLAC__Metadata_ChainStatusString[FLAC__metadata_chain_status(chain)] + ")";
        }
        if (chain) FLAC__metadata_chain_delete(chain);
    }

    if (vc == nullptr) vc = FLAC__metadata_object_new(FLAC__METADATA_TYPE_VORBIS_COMMENT);
    if (vc == nullptr) { error = "Speicherfehler (VORBIS_COMMENT)"; for (auto* p : pictures) FLAC__metadata_object_delete(p); return false; }

    // Altes OAPW_RACE-Tag (z.B. bei erneuter Bearbeitung) ersetzen
    FLAC__metadata_object_vorbiscomment_remove_entries_matching(vc, kParamTag);
    FLAC__StreamMetadata_VorbisComment_Entry entry;
    if (!FLAC__metadata_object_vorbiscomment_entry_from_name_value_pair(&entry, kParamTag, paramTagValue.c_str()) ||
        !FLAC__metadata_object_vorbiscomment_append_comment(vc, entry, /*copy=*/false)) {
        error = "OAPW_RACE-Tag konnte nicht angelegt werden";
        FLAC__metadata_object_delete(vc);
        for (auto* p : pictures) FLAC__metadata_object_delete(p);
        return false;
    }
    numComments = static_cast<int>(vc->data.vorbis_comment.num_comments);
    numPictures = static_cast<int>(pictures.size());

    blocks.push_back(vc);
    for (auto* p : pictures) blocks.push_back(p);

    if (totalFrames > 0) {
        FLAC__StreamMetadata* st = FLAC__metadata_object_new(FLAC__METADATA_TYPE_SEEKTABLE);
        if (st && FLAC__metadata_object_seektable_template_append_spaced_points_by_samples(
                      st, static_cast<uint32_t>(sampleRate) * 10u, totalFrames) &&
            FLAC__metadata_object_seektable_template_sort(st, /*compact=*/true)) {
            blocks.push_back(st);
        } else if (st) {
            FLAC__metadata_object_delete(st);
        }
    }

    FLAC__StreamMetadata* pad = FLAC__metadata_object_new(FLAC__METADATA_TYPE_PADDING);
    if (pad) { pad->length = 8192; blocks.push_back(pad); }

    // --- Encoder ---
    enc = FLAC__stream_encoder_new();
    if (!enc) { error = "FLAC-Encoder konnte nicht angelegt werden"; release(); return false; }

    bool ok = true;
    ok &= FLAC__stream_encoder_set_verify(enc, false) != 0;
    ok &= FLAC__stream_encoder_set_compression_level(enc, 5) != 0;
    ok &= FLAC__stream_encoder_set_channels(enc, 2) != 0;
    ok &= FLAC__stream_encoder_set_bits_per_sample(enc, 24) != 0;
    ok &= FLAC__stream_encoder_set_sample_rate(enc, static_cast<uint32_t>(sampleRate)) != 0;
    if (totalFrames > 0) ok &= FLAC__stream_encoder_set_total_samples_estimate(enc, totalFrames) != 0;
    ok &= FLAC__stream_encoder_set_metadata(enc, blocks.data(), static_cast<uint32_t>(blocks.size())) != 0;
    if (!ok) { error = "FLAC-Encoder: Einstellungen abgelehnt"; release(); return false; }

    const FLAC__StreamEncoderInitStatus st = FLAC__stream_encoder_init_file(enc, outPath.c_str(), nullptr, nullptr);
    if (st != FLAC__STREAM_ENCODER_INIT_STATUS_OK) {
        error = std::string("FLAC-Encoder: ") + FLAC__StreamEncoderInitStatusString[st];
        if (st == FLAC__STREAM_ENCODER_INIT_STATUS_ENCODER_ERROR)
            error += std::string(" / ") + FLAC__StreamEncoderStateString[FLAC__stream_encoder_get_state(enc)];
        release();
        return false;
    }
    return true;
}

bool FlacWriter::write(const int32_t* interleaved, size_t frames, std::string& error) {
    if (!enc) { error = "FLAC-Encoder nicht offen"; return false; }
    if (frames == 0) return true;
    if (!FLAC__stream_encoder_process_interleaved(enc, reinterpret_cast<const FLAC__int32*>(interleaved),
                                                  static_cast<uint32_t>(frames))) {
        error = std::string("FLAC-Encoder: ") + FLAC__StreamEncoderStateString[FLAC__stream_encoder_get_state(enc)];
        return false;
    }
    return true;
}

bool FlacWriter::finish(std::string& error) {
    if (!enc) { error = "FLAC-Encoder nicht offen"; return false; }
    const bool ok = FLAC__stream_encoder_finish(enc) != 0;
    if (!ok) error = std::string("FLAC-Encoder (finish): ") + FLAC__StreamEncoderStateString[FLAC__stream_encoder_get_state(enc)];
    FLAC__stream_encoder_delete(enc);
    enc = nullptr;
    for (auto* b : blocks) FLAC__metadata_object_delete(b);
    blocks.clear();
    return ok;
}

} // namespace FlacIO
