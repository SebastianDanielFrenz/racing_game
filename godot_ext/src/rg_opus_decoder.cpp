#include "rg_opus_decoder.h"

#include "rg/audio_sniff.h"

#include <godot_cpp/core/class_db.hpp>

#include <vector>

namespace rg_godot {

godot::String RgOpusDecoder::open(const godot::PackedByteArray& bytes) {
    std::vector<std::uint8_t> v(static_cast<std::size_t>(bytes.size()));
    if (!v.empty()) memcpy(v.data(), bytes.ptr(), v.size());
    std::string err;
    stream_ = rg::OpusStream::open(std::move(v), &err);
    return stream_ ? godot::String() : godot::String(err.c_str());
}

double RgOpusDecoder::get_length() const { return stream_ ? stream_->length_s() : 0.0; }
double RgOpusDecoder::get_position() const { return stream_ ? stream_->position_s() : 0.0; }
bool RgOpusDecoder::is_finished() const { return !stream_ || stream_->finished(); }

godot::PackedVector2Array RgOpusDecoder::read(int frames) {
    godot::PackedVector2Array out;
    if (!stream_ || frames <= 0) return out;
    std::vector<float> buf(static_cast<std::size_t>(frames) * 2);
    const std::size_t n = stream_->read(buf.data(), static_cast<std::size_t>(frames));
    out.resize(static_cast<int64_t>(n));
    for (std::size_t i = 0; i < n; ++i) out.set(static_cast<int64_t>(i), godot::Vector2(buf[i * 2], buf[i * 2 + 1]));
    return out;
}

godot::String RgOpusDecoder::sniff(const godot::PackedByteArray& bytes) {
    return rg::audio_format_name(rg::sniff_audio_format(bytes.ptr(), static_cast<std::size_t>(bytes.size())));
}

bool RgOpusDecoder::is_playable_format(const godot::String& name) {
    const char* names[] = {"opus", "ogg_vorbis", "mp3", "wav"};
    for (const char* n : names)
        if (name == n) return true;
    return false;
}

void RgOpusDecoder::_bind_methods() {
    using godot::ClassDB;
    using godot::D_METHOD;
    ClassDB::bind_method(D_METHOD("open", "bytes"), &RgOpusDecoder::open);
    ClassDB::bind_method(D_METHOD("get_length"), &RgOpusDecoder::get_length);
    ClassDB::bind_method(D_METHOD("get_position"), &RgOpusDecoder::get_position);
    ClassDB::bind_method(D_METHOD("is_finished"), &RgOpusDecoder::is_finished);
    ClassDB::bind_method(D_METHOD("get_sample_rate"), &RgOpusDecoder::get_sample_rate);
    ClassDB::bind_method(D_METHOD("read", "frames"), &RgOpusDecoder::read);
    ClassDB::bind_static_method("RgOpusDecoder", D_METHOD("sniff", "bytes"), &RgOpusDecoder::sniff);
    ClassDB::bind_static_method("RgOpusDecoder", D_METHOD("is_playable_format", "name"), &RgOpusDecoder::is_playable_format);
}

} // namespace rg_godot
