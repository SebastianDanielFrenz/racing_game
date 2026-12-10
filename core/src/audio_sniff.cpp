#include "rg/audio_sniff.h"

#include <algorithm>
#include <cctype>
#include <string>

namespace rg {
namespace {
bool has(const std::uint8_t* d, std::size_t n, const char* tag, std::size_t from, std::size_t to) {
    const std::size_t len = std::char_traits<char>::length(tag);
    to = std::min(to, n);
    if (to < len || from > to - len) return false;
    for (std::size_t i = from; i + len <= to; ++i)
        if (std::equal(tag, tag + len, reinterpret_cast<const char*>(d + i))) return true;
    return false;
}
} // namespace

AudioFormat sniff_audio_format(const std::uint8_t* d, std::size_t n) {
    if (!d || n < 4) return AudioFormat::Unknown;
    if (n >= 4 && d[0] == 'O' && d[1] == 'g' && d[2] == 'g' && d[3] == 'S') {
        // the first page holds the codec's identification header
        if (has(d, n, "OpusHead", 0, 128)) return AudioFormat::OggOpus;
        if (has(d, n, "vorbis", 0, 128)) return AudioFormat::OggVorbis;
        return AudioFormat::Unknown; // Ogg FLAC / Speex / Theora: not played
    }
    if (n >= 12 && has(d, n, "RIFF", 0, 4) && has(d, n, "WAVE", 8, 12)) return AudioFormat::Wav;
    if (has(d, n, "fLaC", 0, 4)) return AudioFormat::Flac;
    if (n >= 12 && has(d, n, "ftyp", 4, 8)) return AudioFormat::Mp4Aac;
    if (d[0] == 0x1A && d[1] == 0x45 && d[2] == 0xDF && d[3] == 0xA3) return AudioFormat::Matroska;
    if (has(d, n, "ID3", 0, 3)) return AudioFormat::Mp3;
    if (d[0] == 0xFF && (d[1] & 0xE0) == 0xE0 && (d[1] & 0x06) != 0x00) return AudioFormat::Mp3; // MPEG audio frame sync
    // a web page (a gate's login page) or a JSON error body instead of audio
    std::size_t i = 0;
    while (i < n && i < 16 && std::isspace(d[i])) ++i;
    if (i < n && (d[i] == '<' || d[i] == '{')) return AudioFormat::Html;
    return AudioFormat::Unknown;
}

const char* audio_format_name(AudioFormat f) {
    switch (f) {
    case AudioFormat::Mp3: return "mp3";
    case AudioFormat::OggVorbis: return "ogg_vorbis";
    case AudioFormat::OggOpus: return "opus";
    case AudioFormat::Wav: return "wav";
    case AudioFormat::Flac: return "flac";
    case AudioFormat::Mp4Aac: return "aac";
    case AudioFormat::Matroska: return "matroska";
    case AudioFormat::Html: return "html";
    case AudioFormat::Unknown: break;
    }
    return "unknown";
}

bool audio_format_playable(AudioFormat f) {
    return f == AudioFormat::Mp3 || f == AudioFormat::OggVorbis || f == AudioFormat::OggOpus || f == AudioFormat::Wav;
}

} // namespace rg
