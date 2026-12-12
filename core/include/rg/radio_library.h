// radio_library.h - what the radio can play and how a mood picks from it (docs/radio_plan.md section 3, owner decisions
// 2026-12-10: sources are a local folder and an AtriHord-compatible music service; no internet radio). Engine-neutral: the
// adapter does the I/O (fetch the library JSON, play a file), this decides.
//
// Service contract (generic; AtriHord's GET /api/music/library already answers it): a JSON object with
//   "fields": [column names], "songs": [[row]...]  (columns used: title, artist, duration, root, path, genre, gain, level, bpm)
//   "playlists"/"channels"/"mine": [{"title"|"name": ..., "songs": [row index...]}]
// and a file URL "/api/media/file?root=<root>&path=<path>" under the service base URL, requested with an X-API-Key header.
// bpm may be a number or [bpm, confidence, ...]; level = loudness in LUFS; gain = dB that brings it to the library's target.
#pragma once

#include "rg/loudness.h"
#include "rg/radio_mood.h"

#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace rg {

struct RadioTrack {
    std::string id;       // unique inside the library
    std::string ref;      // opaque to the core: a path ("C:/music/a.ogg") or a service-relative URL; the adapter plays it
    std::string title, artist;
    double duration_s = 0; // 0 = unknown
    double bpm = 0;        // 0 = unknown
    double level_lufs = std::numeric_limits<double>::quiet_NaN();
    double gain_db = std::numeric_limits<double>::quiet_NaN(); // the service's own gain (its target differs): not used
    double level_ceiling_lufs = std::numeric_limits<double>::quiet_NaN(); // service: the loudness at which the true peak reaches 0 dBTP
    std::string genre, category;
    bool has_p3 = false; double p3[3] = {0, 0, 0}; // the service's 3D position of the track in its audio-similarity map (AtriHord "p3")
    bool genre_inferred = false; // no genre of its own: taken from the artist's other tracks (RadioLibrary::finish)
    std::string format;    // lower-case file extension without the dot ("mp3"); "" = unknown
    std::vector<std::string> tags; // lower-case names of the playlists / folders the track is in
};

struct RadioLibrary {
    std::vector<RadioTrack> tracks;
    std::vector<std::string> groups; // every lower-case tag that occurs, sorted
    bool empty() const { return tracks.empty(); }
    void finish(); // builds `groups`; fills a missing genre from the artist's most common genre in the library
    // Drops the tracks whose format is not in `formats` (what the adapter can decode); returns how many were dropped.
    size_t retain_formats(const std::vector<std::string>& formats);
};

enum class RadioSourceKind { None, Folder, Service };
enum class RadioSourceStatus { Pending, Ready, Unavailable };

// The source interface of docs/radio_plan.md: what the Radio asks of a source. A FakeSource in tests implements it.
class IRadioSource {
public:
    virtual ~IRadioSource() = default;
    virtual RadioSourceKind kind() const = 0;
    virtual RadioSourceStatus status() const = 0;
    virtual const RadioLibrary* library() const = 0; // null unless Ready
};

// The plain source the adapter feeds: a library loaded off the main thread arrives through set_library().
class RadioLibrarySource : public IRadioSource {
public:
    explicit RadioLibrarySource(RadioSourceKind k = RadioSourceKind::None) : kind_(k) {}
    RadioSourceKind kind() const override { return kind_; }
    RadioSourceStatus status() const override { return status_; }
    const RadioLibrary* library() const override { return status_ == RadioSourceStatus::Ready ? &lib_ : nullptr; }
    void set_pending(RadioSourceKind k) { kind_ = k; status_ = RadioSourceStatus::Pending; lib_ = {}; }
    void set_library(RadioLibrary lib) { lib_ = std::move(lib); status_ = RadioSourceStatus::Ready; }
    void set_unavailable() { status_ = RadioSourceStatus::Unavailable; lib_ = {}; }

private:
    RadioSourceKind kind_;
    RadioSourceStatus status_ = RadioSourceStatus::Unavailable;
    RadioLibrary lib_;
};

// Parses the service's library document (see above). Rows with a missing path are skipped.
std::optional<RadioLibrary> parse_service_library(const std::string& json_text, std::string* err);
// "/api/media/file?root=..&path=.." with the pieces percent-encoded.
std::string service_file_ref(const std::string& root, const std::string& path);
std::string percent_encode(const std::string& s);
// Walks a music folder (mp3 / ogg / wav). Tags = the lower-case names of the subfolders; title/artist from "Artist - Title".
std::optional<RadioLibrary> scan_music_folder(const std::string& dir, std::string* err);

// ---- mood -> query -----------------------------------------------------------------------------------------------------
struct RadioMoodQuery {
    double bpm_lo = 0, bpm_hi = 0;          // the target band; the target inside it is lo + (hi - lo) * intensity
    std::vector<std::string> styles;        // substrings of the track genre (lower-case): a match adds genre_weight
    std::vector<std::string> avoid_styles;  // a track with such a genre is never picked while any other candidate exists
    std::vector<std::string> categories;    // exact category ids
    std::vector<std::string> groups;        // playlist / folder names (lower-case)
    std::optional<std::pair<double, double>> lufs; // preferred loudness range
};
struct RadioQueryTable {
    RadioMoodQuery moods[kRadioMoodCount];
    double min_score = 1.0;       // below this a track does not match the mood
    int top_k = 5;                // pick among the best k
    double target_lufs = -6;      // every track with a known level and peak is brought to this ...
    double peak_ceiling_dbfs = 0; // ... unless the boost would take its peak above this
    double max_gain_db = 40, min_gain_db = -60;
    // scoring weights (owner 2026-12-11: genre decides inside the BPM band): bpm_weight is the best BPM fit, genre_weight a matching style
    double bpm_weight = 1.5, genre_weight = 4.0, group_weight = 2.5, category_weight = 1.5, lufs_weight = 0.3;
    // softmax temperature of the pick among the best top_k (higher = more variety)
    double temperature = 1.0;
    // played-recently memory (the adapter keeps it across restarts): penalty = history_penalty * 0.5^(age_h / history_half_life_h)
    double history_penalty = 12.0, history_half_life_h = 4.0;
    // vector space (owner 2026-12-11): each mood is a region around the centroid of the tracks that clearly fit it (style + BPM band, not avoided);
    // a track scores by closeness to it. Tracks near the one playing get a continuity bonus; on a mood change the target steps from the
    // playing track towards the new anchor.
    double vector_weight = 3.0, vector_radius_factor = 2.0, continuity_weight = 1.0, continuity_radius = 0.3, mood_step = 0.5;
    int vector_min_seeds = 5;
    // switching a playing track out when the mood moved on (Radio): fit_min = the score below which the track no longer suits the current
    // mood (0 = off); it must stay below it for up_delay_s when the energy went up, down_delay_s when it went down (an avoided genre: avoid_delay_s);
    // a track plays at least min_play_s first, and at most one such switch per cooldown_s
    double mismatch_fit_min = 4.0, mismatch_up_delay_s = 3, mismatch_down_delay_s = 25, mismatch_avoid_delay_s = 1, mismatch_min_play_s = 20, mismatch_cooldown_s = 30;
    LoudnessLaw law() const { return {target_lufs, peak_ceiling_dbfs, min_gain_db, max_gain_db}; }
};
std::optional<RadioQueryTable> parse_radio_query_table(const std::string& json_text, std::string* err);
std::optional<RadioQueryTable> load_radio_query_table(const std::string& path, std::string* err);

struct TrackRequest {
    RadioMood mood = RadioMood::OpenRoad;
    double intensity = 0.5;
    std::string group;                      // when set: a station bound to a playlist / folder instead of a mood
    std::vector<std::string> exclude_recent; // track ids
    std::vector<std::pair<std::string, double>> history; // (track ref, hours since it was played), from the persisted history
    bool has_prev = false; double prev_p3[3] = {0, 0, 0}; // the track that played last (continuity)
    bool mood_changed = false;                           // the mood differs from the one the last track was picked for
};
struct TrackChoice {
    const RadioTrack* track = nullptr;
    double gain_db = 0;
    bool matched = true; // false: nothing fit the mood and a fallback track was taken
    struct Parts { double bpm = 0, genre = 0, group = 0, category = 0, lufs = 0, history = 0, penalty = 0, vec = 0, cont = 0; bool avoided = false; double total() const { return bpm + genre + group + category + lufs + history + penalty + vec + cont; } } parts;
};
// A tiny deterministic generator (xorshift64*), so a picked sequence is reproducible from the seed.
struct RadioRng {
    std::uint64_t s = 0x9E3779B97F4A7C15ull;
    explicit RadioRng(std::uint64_t seed = 1) : s(seed ? seed : 1) {}
    std::uint64_t next() { s ^= s >> 12; s ^= s << 25; s ^= s >> 27; return s * 0x2545F4914F6CDD1Dull; }
    double unit() { return static_cast<double>(next() >> 11) / 9007199254740992.0; }
};
double score_track(const RadioTrack& t, const RadioMoodQuery& q, double intensity); // without history; default weights
TrackChoice::Parts score_parts(const RadioTrack& t, const RadioMoodQuery& q, double intensity, const RadioQueryTable& tab);
TrackChoice pick_track(const RadioLibrary& lib, const RadioQueryTable& table, const TrackRequest& req, RadioRng& rng);
// How well a track suits a mood right now (score parts without history and continuity; the map term uses the mood's anchor), and whether
// its genre is avoided there. Used to switch a playing track out when the mood changed.
struct TrackFit { double score = 0; bool avoided = false; };
TrackFit track_fit(const RadioLibrary& lib, const RadioQueryTable& table, const RadioTrack& t, RadioMood mood, double intensity);

// ---- credentials -------------------------------------------------------------------------------------------------------
// radio_credentials.cfg: "api_key=<value>" lines ('#' comments). Never logged; settings show "set / not set" only.
struct RadioCredentials {
    std::string api_key;
    bool has_key() const { return !api_key.empty(); }
};
RadioCredentials parse_radio_credentials(const std::string& text);
// A log-safe copy of `line`: the key, every URL query string and every header-looking "X-API-Key: ..." is removed.
std::string radio_log_safe(const std::string& line, const RadioCredentials& creds);

} // namespace rg
