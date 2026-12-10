#pragma once
// Ogg Opus decoder (libopus + libogg, pinned FetchContent builds): the radio's service library is ~95 % Ogg Opus, which Godot
// cannot decode. Engine-neutral. The whole compressed file is held (a few MB) and decoded ON DEMAND in small reads, so a long
// track never exists as PCM in memory (a 3-minute stereo track would be 35 MB). Output is always 48 kHz interleaved stereo float
// (mono is duplicated), pre-skip and the end-trim of the last page applied, the header's output gain applied.
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace rg {

class OpusStream {
public:
    ~OpusStream();
    OpusStream(const OpusStream&) = delete;
    OpusStream& operator=(const OpusStream&) = delete;

    // Opens an Ogg Opus file (mapping family 0: mono / stereo). nullptr + *err on anything else.
    static std::unique_ptr<OpusStream> open(std::vector<std::uint8_t> bytes, std::string* err);

    static constexpr int kSampleRate = 48000;
    int source_channels() const;
    double length_s() const;     // exact (last granule position - pre-skip), 0 when the file has none
    double position_s() const;   // decoded so far
    double remaining_s() const { return length_s() - position_s(); }
    bool finished() const;       // every frame has been returned
    // Writes up to `frames` stereo frames (2 floats each) to `out`; returns the frames written, 0 at the end.
    std::size_t read(float* out, std::size_t frames);

private:
    OpusStream();
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace rg
