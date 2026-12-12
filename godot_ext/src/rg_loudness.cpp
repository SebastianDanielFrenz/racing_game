#include "rg_loudness.h"

#include "rg/loudness.h"
#include "rg/opus_stream.h"

#include <godot_cpp/core/class_db.hpp>

#include <cmath>
#include <vector>

namespace rg_godot {

RgLoudness::~RgLoudness() {
    if (job_.valid()) job_.wait();
}

void RgLoudness::begin_opus(const godot::PackedByteArray& bytes) {
    std::vector<std::uint8_t> v(static_cast<std::size_t>(bytes.size()));
    if (!v.empty()) memcpy(v.data(), bytes.ptr(), v.size());
    done_ = false;
    job_ = std::async(std::launch::async, [this, v = std::move(v)]() mutable {
        std::string err;
        if (auto s = rg::OpusStream::open(std::move(v), &err)) {
            rg::LoudnessMeter m(rg::OpusStream::kSampleRate, 2);
            std::vector<float> buf(4800 * 2);
            for (std::size_t n; (n = s->read(buf.data(), 4800)) > 0;) m.add(buf.data(), n);
            lufs_ = m.integrated_lufs();
            headroom_ = m.headroom_db();
            valid_ = std::isfinite(lufs_) && std::isfinite(headroom_);
        }
        done_ = true;
    });
}

void RgLoudness::begin_pcm16(const godot::PackedByteArray& pcm, int sample_rate, bool stereo) {
    std::vector<std::int16_t> v(static_cast<std::size_t>(pcm.size()) / 2);
    if (!v.empty()) memcpy(v.data(), pcm.ptr(), v.size() * 2);
    done_ = false;
    job_ = std::async(std::launch::async, [this, v = std::move(v), sample_rate, stereo]() {
        const int ch = stereo ? 2 : 1;
        rg::LoudnessMeter m(sample_rate, ch);
        std::vector<float> f(v.size());
        for (std::size_t i = 0; i < v.size(); ++i) f[i] = static_cast<float>(v[i]) / 32768.0F;
        m.add(f.data(), f.size() / static_cast<std::size_t>(ch));
        lufs_ = m.integrated_lufs();
        headroom_ = m.headroom_db();
        valid_ = std::isfinite(lufs_) && std::isfinite(headroom_);
        done_ = true;
    });
}

void RgLoudness::_bind_methods() {
    using godot::ClassDB;
    using godot::D_METHOD;
    ClassDB::bind_method(D_METHOD("begin_opus", "bytes"), &RgLoudness::begin_opus);
    ClassDB::bind_method(D_METHOD("begin_pcm16", "pcm", "sample_rate", "stereo"), &RgLoudness::begin_pcm16);
    ClassDB::bind_method(D_METHOD("is_done"), &RgLoudness::is_done);
    ClassDB::bind_method(D_METHOD("is_valid"), &RgLoudness::is_valid);
    ClassDB::bind_method(D_METHOD("get_lufs"), &RgLoudness::get_lufs);
    ClassDB::bind_method(D_METHOD("get_headroom_db"), &RgLoudness::get_headroom_db);
}

} // namespace rg_godot
