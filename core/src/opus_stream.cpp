#include "rg/opus_stream.h"

#include <ogg/ogg.h>
#include <opus.h>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace rg {

struct OpusStream::Impl {
    std::vector<std::uint8_t> bytes;
    ogg_sync_state sync{};
    ogg_stream_state stream{};
    bool stream_ready = false;
    std::size_t fed = 0;
    OpusDecoder* dec = nullptr;
    int channels = 2;
    int pre_skip = 0;
    float gain = 1.0F;
    std::int64_t total_frames = -1; // from the last page's granule position
    std::int64_t produced = 0;      // frames returned to the caller
    std::int64_t to_skip = 0;
    bool eos = false;
    bool decoder_done = false;
    std::vector<float> pending; // decoded stereo floats not yet handed out
    std::size_t pending_at = 0;
    ~Impl() {
        if (dec) opus_decoder_destroy(dec);
        if (stream_ready) ogg_stream_clear(&stream);
        ogg_sync_clear(&sync);
    }
    // Feeds the next chunk of the file to libogg; false at the end of the bytes.
    bool feed() {
        if (fed >= bytes.size()) return false;
        const std::size_t n = std::min<std::size_t>(4096, bytes.size() - fed);
        char* buf = ogg_sync_buffer(&sync, static_cast<long>(n));
        std::memcpy(buf, bytes.data() + fed, n);
        ogg_sync_wrote(&sync, static_cast<long>(n));
        fed += n;
        return true;
    }
};

OpusStream::OpusStream() : impl_(new Impl) {}
OpusStream::~OpusStream() = default;

static std::uint16_t le16(const unsigned char* p) { return static_cast<std::uint16_t>(p[0] | (p[1] << 8)); }

std::unique_ptr<OpusStream> OpusStream::open(std::vector<std::uint8_t> bytes, std::string* err) {
    auto fail = [&](const char* m) -> std::unique_ptr<OpusStream> { if (err) *err = std::string("opus: ") + m; return nullptr; };
    std::unique_ptr<OpusStream> s(new OpusStream());
    Impl& d = *s->impl_;
    d.bytes = std::move(bytes);
    ogg_sync_init(&d.sync);

    // ---- headers: OpusHead, OpusTags ----
    ogg_page page;
    int header_packets = 0;
    while (header_packets < 2) {
        int r = ogg_sync_pageout(&d.sync, &page);
        if (r == 0) { if (!d.feed()) return fail("truncated headers"); continue; }
        if (r < 0) continue; // skipped bytes
        if (!d.stream_ready) {
            if (ogg_stream_init(&d.stream, ogg_page_serialno(&page)) != 0) return fail("ogg init");
            d.stream_ready = true;
        } else if (ogg_page_serialno(&page) != d.stream.serialno) {
            continue; // another logical stream: only the first one is played
        }
        if (ogg_stream_pagein(&d.stream, &page) != 0) return fail("bad page");
        ogg_packet pk;
        while (header_packets < 2 && ogg_stream_packetout(&d.stream, &pk) == 1) {
            if (header_packets == 0) {
                if (pk.bytes < 19 || std::memcmp(pk.packet, "OpusHead", 8) != 0) return fail("not Ogg Opus");
                if ((pk.packet[8] >> 4) != 0) return fail("unsupported OpusHead version");
                d.channels = pk.packet[9];
                d.pre_skip = le16(pk.packet + 10);
                const int q78 = static_cast<std::int16_t>(le16(pk.packet + 16));
                d.gain = static_cast<float>(std::pow(10.0, q78 / (256.0 * 20.0)));
                if (pk.packet[18] != 0) return fail("multichannel Opus is not supported");
                if (d.channels < 1 || d.channels > 2) return fail("channel count");
            } else if (pk.bytes < 8 || std::memcmp(pk.packet, "OpusTags", 8) != 0) {
                return fail("missing OpusTags");
            }
            ++header_packets;
        }
    }
    int oerr = 0;
    d.dec = opus_decoder_create(kSampleRate, d.channels, &oerr);
    if (!d.dec || oerr != OPUS_OK) return fail("decoder create");
    d.to_skip = d.pre_skip;

    // ---- length: the last page's granule position of this stream (a scan of the page headers, no decoding) ----
    {
        ogg_sync_state sc;
        ogg_sync_init(&sc);
        std::int64_t last = -1;
        const long serial = d.stream.serialno;
        std::size_t at = 0;
        ogg_page pg;
        for (;;) {
            const int r = ogg_sync_pageout(&sc, &pg);
            if (r == 1) {
                if (ogg_page_serialno(&pg) == serial) {
                    const ogg_int64_t g = ogg_page_granulepos(&pg);
                    if (g >= 0) last = g;
                }
                continue;
            }
            if (r < 0) continue;
            if (at >= d.bytes.size()) break;
            const std::size_t n = std::min<std::size_t>(65536, d.bytes.size() - at);
            char* buf = ogg_sync_buffer(&sc, static_cast<long>(n));
            std::memcpy(buf, d.bytes.data() + at, n);
            ogg_sync_wrote(&sc, static_cast<long>(n));
            at += n;
        }
        ogg_sync_clear(&sc);
        if (last >= d.pre_skip) d.total_frames = last - d.pre_skip;
    }
    return s;
}

int OpusStream::source_channels() const { return impl_->channels; }
double OpusStream::length_s() const { return impl_->total_frames < 0 ? 0.0 : static_cast<double>(impl_->total_frames) / kSampleRate; }
double OpusStream::position_s() const { return static_cast<double>(impl_->produced) / kSampleRate; }
bool OpusStream::finished() const {
    const Impl& d = *impl_;
    if (d.total_frames >= 0 && d.produced >= d.total_frames) return true; // what is left is the end trim
    if (d.pending_at < d.pending.size()) return false;
    return d.decoder_done;
}

std::size_t OpusStream::read(float* out, std::size_t frames) {
    Impl& d = *impl_;
    std::size_t written = 0;
    while (written < frames) {
        if (d.total_frames >= 0 && d.produced >= d.total_frames) break;
        if (d.pending_at < d.pending.size()) {
            std::size_t avail = (d.pending.size() - d.pending_at) / 2;
            avail = std::min(avail, frames - written);
            if (d.total_frames >= 0) avail = std::min<std::size_t>(avail, static_cast<std::size_t>(d.total_frames - d.produced));
            std::memcpy(out + written * 2, d.pending.data() + d.pending_at, avail * 2 * sizeof(float));
            d.pending_at += avail * 2;
            written += avail;
            d.produced += static_cast<std::int64_t>(avail);
            continue;
        }
        // next packet
        ogg_packet pk;
        int r = ogg_stream_packetout(&d.stream, &pk);
        if (r == 0) {
            // need another page
            ogg_page page;
            int pr = ogg_sync_pageout(&d.sync, &page);
            if (pr == 1) { if (ogg_page_serialno(&page) == d.stream.serialno) ogg_stream_pagein(&d.stream, &page); continue; }
            if (pr < 0) continue;
            if (!d.feed()) { d.decoder_done = true; break; }
            continue;
        }
        if (r < 0) continue; // a gap: libogg resynchronises
        constexpr int kMaxFrame = 5760; // 120 ms at 48 kHz
        static thread_local std::vector<float> tmp;
        tmp.resize(static_cast<std::size_t>(kMaxFrame) * static_cast<std::size_t>(d.channels));
        const int n = opus_decode_float(d.dec, pk.packet, static_cast<opus_int32>(pk.bytes), tmp.data(), kMaxFrame, 0);
        if (n < 0) continue; // a damaged packet: skip it (the decoder conceals the next ones)
        d.pending.clear();
        d.pending_at = 0;
        std::int64_t from = 0;
        if (d.to_skip > 0) { from = std::min<std::int64_t>(d.to_skip, n); d.to_skip -= from; }
        for (std::int64_t i = from; i < n; ++i) {
            const float l = tmp[static_cast<std::size_t>(i) * static_cast<std::size_t>(d.channels)] * d.gain;
            const float rr = d.channels == 2 ? tmp[static_cast<std::size_t>(i) * 2 + 1] * d.gain : l;
            d.pending.push_back(l);
            d.pending.push_back(rr);
        }
    }
    return written;
}

} // namespace rg
