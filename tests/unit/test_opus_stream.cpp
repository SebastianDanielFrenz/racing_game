// Ogg Opus decoding for the radio (rg/opus_stream.h) and the magic-byte sniffing (rg/audio_sniff.h).
// Fixtures (tests/data/radio, made with ffmpeg): a 0.5 s 440 Hz sine as mono and stereo Opus, a 0.3 s Vorbis in Ogg.
// Recorded sabotages: S1 pre-skip not applied -> "exact length" fails (the track would start with silence and be 312 frames long);
// S2 the Opus magic checked as Vorbis (the Vorbis path) -> "sniff" fails and the player would hand Opus to the Vorbis decoder;
// S3 the end trim ignored -> "exact length" fails.
#include "rg/audio_sniff.h"
#include "rg/opus_stream.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cmath>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

namespace {
std::vector<std::uint8_t> fixture(const std::string& name) {
    std::ifstream in(std::string(RG_SOURCE_DIR) + "/tests/data/radio/" + name, std::ios::binary);
    REQUIRE(in.good());
    return std::vector<std::uint8_t>(std::istreambuf_iterator<char>(in), {});
}
std::vector<float> decode_all(rg::OpusStream& s, std::size_t chunk) {
    std::vector<float> out, buf(chunk * 2);
    for (;;) {
        const std::size_t n = s.read(buf.data(), chunk);
        if (n == 0) break;
        out.insert(out.end(), buf.begin(), buf.begin() + static_cast<std::ptrdiff_t>(n * 2));
    }
    return out;
}
double rms(const std::vector<float>& v, std::size_t from = 0) {
    double s = 0;
    for (std::size_t i = from; i < v.size(); ++i) s += double(v[i]) * v[i];
    return std::sqrt(s / std::max<std::size_t>(1, v.size() - from));
}
} // namespace

TEST_CASE("opus: a mono fixture decodes to the exact length, stereo float, at the tone's level", "[opus][radio]") {
    std::string err;
    auto s = rg::OpusStream::open(fixture("tone_440_0p5s_mono.opus"), &err);
    INFO(err);
    REQUIRE(s);
    CHECK(s->source_channels() == 1);
    CHECK(s->length_s() == Catch::Approx(0.5).margin(1e-6));
    const auto pcm = decode_all(*s, 1000);
    CHECK(pcm.size() == 2 * 24000); // exact length: pre-skip and end trim applied (S1, S3)
    CHECK(s->finished());
    CHECK(s->position_s() == Catch::Approx(0.5).margin(1e-6));
    // mono is duplicated into both channels
    for (std::size_t i = 0; i < pcm.size(); i += 2 * 997) CHECK(pcm[i] == pcm[i + 1]);
    // the waveform lines up with the source sine (pre-skip applied: S1 shifts it by 312 frames = 2.86 cycles)
    double worst = 0;
    for (std::size_t i = 600; i < 2000; ++i)
        worst = std::max(worst, std::abs(double(pcm[i * 2]) - 0.125 * std::sin(2.0 * 3.14159265358979 * 440.0 * double(i) / 48000.0)));
    CHECK(worst < 0.03);
    // ffmpeg's sine is 1/8 full scale: rms = 0.125 / sqrt(2) = 0.088 (lossy codec: 15 %)
    CHECK(rms(pcm, 2 * 2400) == Catch::Approx(0.0884).epsilon(0.15));
}

TEST_CASE("opus: stereo fixture, any read size gives the same bits", "[opus][radio]") {
    std::string err;
    auto a = rg::OpusStream::open(fixture("tone_440_0p5s_stereo.opus"), &err);
    auto b = rg::OpusStream::open(fixture("tone_440_0p5s_stereo.opus"), &err);
    auto c = rg::OpusStream::open(fixture("tone_440_0p5s_stereo.opus"), &err);
    REQUIRE(a); REQUIRE(b); REQUIRE(c);
    CHECK(a->source_channels() == 2);
    const auto one = decode_all(*a, 100000);
    const auto many = decode_all(*b, 333);
    const auto tiny = decode_all(*c, 1);
    REQUIRE(one.size() == 2 * 24000);
    CHECK(many == one); // bit-identical whatever the chunking: the player may ask for any number of frames per call
    CHECK(tiny == one);
    CHECK(rms(one, 2 * 2400) == Catch::Approx(0.0625).epsilon(0.15)); // ffmpeg's mono->stereo upmix is -3 dB
}

TEST_CASE("opus: decoding is far faster than real time (on-demand decode on the main thread is safe)", "[opus][radio]") {
    auto s = rg::OpusStream::open(fixture("tone_440_0p5s_stereo.opus"), nullptr);
    REQUIRE(s);
    const auto t0 = std::chrono::steady_clock::now();
    decode_all(*s, 4096);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    INFO("0.5 s of audio decoded in " << ms << " ms");
    CHECK(ms < 100.0); // generous for a debug build; release is ~1 ms
}

TEST_CASE("opus: anything that is not Ogg Opus is refused with a reason", "[opus][radio]") {
    std::string err;
    CHECK_FALSE(rg::OpusStream::open(fixture("tone_440_vorbis.ogg"), &err)); // an Ogg Vorbis file (the wrong decoder path)
    CHECK_FALSE(err.empty());
    CHECK_FALSE(rg::OpusStream::open({}, &err));
    CHECK_FALSE(rg::OpusStream::open(std::vector<std::uint8_t>(5000, 0x41), &err));
    auto bytes = fixture("tone_440_0p5s_mono.opus");
    bytes.resize(30); // cut inside the headers
    CHECK_FALSE(rg::OpusStream::open(bytes, &err));
    auto cut = fixture("tone_440_0p5s_mono.opus");
    cut.resize(cut.size() / 2); // cut inside the audio: opens, decodes what is there, then ends (no hang)
    auto s = rg::OpusStream::open(cut, &err);
    REQUIRE(s);
    const auto pcm = decode_all(*s, 777);
    CHECK(pcm.size() < 2 * 24000);
    CHECK(s->finished());
}

TEST_CASE("audio sniff: the format comes from the leading bytes, not the extension (S2)", "[audio_sniff][radio]") {
    using rg::AudioFormat;
    const auto sn = [](const std::vector<std::uint8_t>& b) { return rg::sniff_audio_format(b.data(), b.size()); };
    CHECK(sn(fixture("tone_440_0p5s_mono.opus")) == AudioFormat::OggOpus);
    CHECK(sn(fixture("tone_440_0p5s_stereo.opus")) == AudioFormat::OggOpus);
    CHECK(sn(fixture("tone_440_vorbis.ogg")) == AudioFormat::OggVorbis);
    const auto str = [](const std::string& s) { return std::vector<std::uint8_t>(s.begin(), s.end()); };
    CHECK(sn(std::vector<std::uint8_t>{'R','I','F','F',0x24,0,0,0,'W','A','V','E','f','m','t',' '}) == AudioFormat::Wav);
    CHECK(sn(std::vector<std::uint8_t>{'I','D','3',4,0,0,0,0,0,0}) == AudioFormat::Mp3);
    CHECK(sn({0xFF, 0xFB, 0x90, 0x00, 0, 0, 0, 0}) == AudioFormat::Mp3);
    CHECK(sn(std::vector<std::uint8_t>{'f','L','a','C',0,0,0,34}) == AudioFormat::Flac);
    CHECK(sn(std::vector<std::uint8_t>{0,0,0,0x1c,'f','t','y','p','M','4','A',' '}) == AudioFormat::Mp4Aac);
    CHECK(sn({0x1A, 0x45, 0xDF, 0xA3, 0x9F, 0x42}) == AudioFormat::Matroska);
    CHECK(sn(str("  <!DOCTYPE html><html>")) == AudioFormat::Html);
    CHECK(sn(str("{\"error\":\"nope\"}")) == AudioFormat::Html);
    CHECK(sn(str("garbage garbage")) == AudioFormat::Unknown);
    CHECK(sn({}) == AudioFormat::Unknown);
    CHECK(rg::audio_format_playable(AudioFormat::OggOpus));
    CHECK_FALSE(rg::audio_format_playable(AudioFormat::Mp4Aac)); // AAC stays filtered out
    CHECK_FALSE(rg::audio_format_playable(AudioFormat::Html));
    CHECK(std::string(rg::audio_format_name(AudioFormat::OggOpus)) == "opus");
}
