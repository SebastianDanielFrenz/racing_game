// godot_ext/src/rg_opus_decoder.h - RgOpusDecoder: thin Godot binding of rg::OpusStream (rg/opus_stream.h) and rg::sniff_audio_format.
// radio_player.gd feeds the decoded frames into an AudioStreamGenerator, so a track is never held as PCM.
#pragma once

#include "rg/opus_stream.h"

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>
#include <godot_cpp/variant/packed_vector2_array.hpp>
#include <godot_cpp/variant/string.hpp>

#include <memory>

namespace rg_godot {

class RgOpusDecoder : public godot::RefCounted {
    GDCLASS(RgOpusDecoder, godot::RefCounted)

public:
    // "" on success, else the reason.
    godot::String open(const godot::PackedByteArray& bytes);
    [[nodiscard]] double get_length() const;
    [[nodiscard]] double get_position() const;
    [[nodiscard]] bool is_finished() const;
    [[nodiscard]] int get_sample_rate() const { return rg::OpusStream::kSampleRate; }
    godot::PackedVector2Array read(int frames);
    // "opus", "ogg_vorbis", "mp3", "wav", "flac", "aac", "matroska", "html" or "unknown" - from the leading bytes.
    static godot::String sniff(const godot::PackedByteArray& bytes);
    static bool is_playable_format(const godot::String& name);

protected:
    static void _bind_methods();

private:
    std::unique_ptr<rg::OpusStream> stream_;
};

} // namespace rg_godot
