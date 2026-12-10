// godot_ext/src/rg_loudness.h - RgLoudness: background BS.1770 measurement (rg::LoudnessMeter) of a decoded track for the radio's
// levelling. One instance = one measurement on a worker thread; the player polls is_done().
#pragma once

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/packed_byte_array.hpp>

#include <atomic>
#include <future>
#include <memory>

namespace rg_godot {

class RgLoudness : public godot::RefCounted {
    GDCLASS(RgLoudness, godot::RefCounted)

public:
    ~RgLoudness() override;
    void begin_opus(const godot::PackedByteArray& bytes);                                  // decodes the Ogg Opus file and measures it
    void begin_pcm16(const godot::PackedByteArray& pcm, int sample_rate, bool stereo);     // 16-bit little-endian PCM
    [[nodiscard]] bool is_done() const { return done_.load(); }
    [[nodiscard]] bool is_valid() const { return valid_; }  // false: nothing measurable (silence, too short, undecodable)
    [[nodiscard]] double get_lufs() const { return lufs_; }
    [[nodiscard]] double get_headroom_db() const { return headroom_; } // -sample peak in dBFS

protected:
    static void _bind_methods();

private:
    std::future<void> job_;
    std::atomic<bool> done_{false};
    bool valid_ = false;
    double lufs_ = 0, headroom_ = 0;
};

} // namespace rg_godot
