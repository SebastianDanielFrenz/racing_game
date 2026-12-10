#pragma once
// Audio container / codec sniffed from the leading bytes (never from the extension: a service file named .mka is an Ogg Opus
// remux, an .opus can be anything). Engine-neutral; used by the radio's player to pick a decoder and to tell a login page
// (HTML / JSON) from audio.
#include <cstddef>
#include <cstdint>

namespace rg {

enum class AudioFormat { Unknown, Mp3, OggVorbis, OggOpus, Wav, Flac, Mp4Aac, Matroska, Html };

AudioFormat sniff_audio_format(const std::uint8_t* data, std::size_t size);
const char* audio_format_name(AudioFormat f); // "mp3", "ogg_vorbis", "opus", "wav", "flac", "aac", "matroska", "html", "unknown"
// What the game can play: mp3, ogg vorbis, ogg opus, wav.
bool audio_format_playable(AudioFormat f);

} // namespace rg
