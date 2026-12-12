#include "rg/radio_library.h"

#include "json_util.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <map>
#include <random>
#include <set>

namespace rg {

namespace {
std::string lower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}
std::string to_utf8(const std::filesystem::path& p) {
    const auto u = p.generic_u8string();
    return std::string(u.begin(), u.end());
}
std::string trim(const std::string& s) {
    size_t a = 0, b = s.size();
    while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}
} // namespace

size_t RadioLibrary::retain_formats(const std::vector<std::string>& formats) {
    const size_t before = tracks.size();
    tracks.erase(std::remove_if(tracks.begin(), tracks.end(), [&](const RadioTrack& t) { return std::find(formats.begin(), formats.end(), t.format) == formats.end(); }), tracks.end());
    finish();
    return before - tracks.size();
}

void RadioLibrary::finish() {
    // a track with no genre takes its artist's most common genre from the other tracks (flagged genre_inferred)
    std::map<std::string, std::map<std::string, int>> by_artist;
    for (const auto& t : tracks) if (!t.genre.empty() && !t.artist.empty()) ++by_artist[lower(t.artist)][t.genre];
    for (auto& t : tracks) {
        if (!t.genre.empty() || t.artist.empty()) continue;
        const auto it = by_artist.find(lower(t.artist));
        if (it == by_artist.end()) continue;
        int best = 0;
        for (const auto& [g, n] : it->second) if (n > best) { best = n; t.genre = g; t.genre_inferred = true; }
    }
    std::set<std::string> g;
    for (auto& t : tracks) {
        std::sort(t.tags.begin(), t.tags.end());
        t.tags.erase(std::unique(t.tags.begin(), t.tags.end()), t.tags.end());
        g.insert(t.tags.begin(), t.tags.end());
    }
    groups.assign(g.begin(), g.end());
}

std::string percent_encode(const std::string& s) {
    static const char* hex = "0123456789ABCDEF";
    std::string out;
    for (unsigned char c : s) {
        if (std::isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') out += static_cast<char>(c);
        else { out += '%'; out += hex[c >> 4]; out += hex[c & 15]; }
    }
    return out;
}
std::string service_file_ref(const std::string& root, const std::string& path) {
    return "/api/media/file?root=" + percent_encode(root) + "&path=" + percent_encode(path);
}

std::optional<RadioLibrary> parse_service_library(const std::string& text, std::string* err) {
    using detail::json;
    auto fail = [&](const char* m) -> std::optional<RadioLibrary> { if (err) *err = std::string("radio library: ") + m; return std::nullopt; };
    auto doc = detail::parse_json(text);
    if (!doc || !doc->is_object()) return fail("not a JSON object");
    auto fields = doc->find("fields");
    auto songs = doc->find("songs");
    if (fields == doc->end() || !fields->is_array() || songs == doc->end() || !songs->is_array()) return fail("missing fields/songs");
    std::map<std::string, size_t> col;
    for (size_t i = 0; i < fields->size(); ++i)
        if ((*fields)[i].is_string()) col[(*fields)[i].get<std::string>()] = i;
    if (!col.count("root") || !col.count("path")) return fail("no root/path columns");
    RadioLibrary lib;
    std::vector<int> row_to_track(songs->size(), -1);
    auto cell = [&](const json& row, const char* name) -> const json* {
        auto it = col.find(name);
        if (it == col.end() || it->second >= row.size()) return nullptr;
        const json& c = row[it->second];
        return c.is_null() ? nullptr : &c;
    };
    auto str = [&](const json& row, const char* name) { const json* c = cell(row, name); return c && c->is_string() ? c->get<std::string>() : std::string(); };
    auto num = [&](const json& row, const char* name, double def) {
        const json* c = cell(row, name);
        if (!c) return def;
        if (c->is_number()) return c->get<double>();
        if (c->is_array() && !c->empty() && (*c)[0].is_number()) return (*c)[0].get<double>(); // bpm: [bpm, confidence, ...]
        return def;
    };
    for (size_t i = 0; i < songs->size(); ++i) {
        const json& row = (*songs)[i];
        if (!row.is_array()) continue;
        const std::string root = str(row, "root"), path = str(row, "path");
        if (root.empty() || path.empty()) continue;
        RadioTrack t;
        t.id = root + ":" + path;
        t.ref = service_file_ref(root, path);
        t.title = str(row, "title");
        t.artist = str(row, "artist");
        t.duration_s = std::max(0.0, num(row, "duration", 0));
        t.bpm = std::max(0.0, num(row, "bpm", 0));
        if (const json* p = cell(row, "p3"); p && p->is_array() && p->size() == 3 && (*p)[0].is_number() && (*p)[1].is_number() && (*p)[2].is_number()) {
            t.has_p3 = true;
            for (int k = 0; k < 3; ++k) t.p3[k] = (*p)[static_cast<size_t>(k)].get<double>();
        }
        t.level_lufs = num(row, "level", std::numeric_limits<double>::quiet_NaN());
        t.gain_db = num(row, "gain", std::numeric_limits<double>::quiet_NaN());
        if (const json* lv = cell(row, "level"); lv && lv->is_array() && lv->size() >= 2 && (*lv)[1].is_number()) t.level_ceiling_lufs = (*lv)[1].get<double>();
        t.genre = lower(str(row, "genre"));
        t.category = lower(str(row, "cat"));
        if (const size_t dot = path.rfind('.'); dot != std::string::npos && path.size() - dot <= 6) t.format = lower(path.substr(dot + 1));
        row_to_track[i] = static_cast<int>(lib.tracks.size());
        lib.tracks.push_back(std::move(t));
    }
    for (const char* list : {"playlists", "channels", "mine"}) {
        auto it = doc->find(list);
        if (it == doc->end() || !it->is_array()) continue;
        for (const auto& p : *it) {
            if (!p.is_object()) continue;
            std::string name = lower(trim(p.value("title", p.value("name", std::string()))));
            auto members = p.find("songs");
            if (name.empty() || members == p.end() || !members->is_array()) continue;
            for (const auto& m : *members)
                if (m.is_number_integer()) {
                    const long idx = m.get<long>();
                    if (idx >= 0 && static_cast<size_t>(idx) < row_to_track.size() && row_to_track[idx] >= 0)
                        lib.tracks[row_to_track[idx]].tags.push_back(name);
                }
        }
    }
    lib.finish();
    return lib;
}

std::optional<RadioLibrary> scan_music_folder(const std::string& dir, std::string* err) {
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path root{std::u8string(reinterpret_cast<const char8_t*>(dir.data()), dir.size())};
    if (dir.empty() || !fs::is_directory(root, ec)) { if (err) *err = "radio folder: not a folder"; return std::nullopt; }
    RadioLibrary lib;
    std::vector<fs::path> files;
    for (fs::recursive_directory_iterator it(root, fs::directory_options::skip_permission_denied, ec), end; !ec && it != end; it.increment(ec)) {
        if (!it->is_regular_file(ec)) continue;
        const std::string ext = lower(it->path().extension().string());
        if (ext == ".mp3" || ext == ".ogg" || ext == ".wav" || ext == ".opus") files.push_back(it->path());
    }
    std::sort(files.begin(), files.end());
    for (const auto& f : files) {
        RadioTrack t;
        const fs::path rel = f.lexically_relative(root);
        t.id = to_utf8(rel);
        t.ref = to_utf8(f);
        t.format = lower(to_utf8(f.extension()));
        if (!t.format.empty() && t.format[0] == '.') t.format.erase(0, 1);
        std::string stem = to_utf8(f.stem());
        const size_t dash = stem.find(" - ");
        if (dash != std::string::npos) { t.artist = trim(stem.substr(0, dash)); t.title = trim(stem.substr(dash + 3)); }
        else t.title = stem;
        for (auto p = rel.begin(); p != rel.end(); ++p) {
            auto next = p; ++next;
            if (next != rel.end()) t.tags.push_back(lower(to_utf8(*p)));
        }
        lib.tracks.push_back(std::move(t));
    }
    lib.finish();
    return lib;
}

// ---------------------------------------------------------------------------------------------------------------------
std::optional<RadioQueryTable> parse_radio_query_table(const std::string& text, std::string* err) {
    auto fail = [&](const std::string& m) -> std::optional<RadioQueryTable> { if (err) *err = "radio queries: " + m; return std::nullopt; };
    auto doc = detail::parse_json(text);
    if (!doc || !doc->is_object()) return fail("not a JSON object");
    std::string fmt;
    if (!detail::get_string(*doc, "format", fmt) || fmt != "rg.radio_queries/1") return fail("format must be rg.radio_queries/1");
    RadioQueryTable t;
    double v;
    if (!detail::get_number(*doc, "min_score", v) || v < 0) return fail("bad min_score");
    t.min_score = v;
    if (!detail::get_number(*doc, "top_k", v) || v < 1 || v > 100) return fail("bad top_k");
    t.top_k = static_cast<int>(v);
    if (!detail::get_number(*doc, "target_lufs", t.target_lufs) || t.target_lufs > 0 || t.target_lufs < -40) return fail("bad target_lufs");
    if (doc->contains("peak_ceiling_dbfs") && (!detail::get_number(*doc, "peak_ceiling_dbfs", t.peak_ceiling_dbfs) || t.peak_ceiling_dbfs > 3 || t.peak_ceiling_dbfs < -20)) return fail("bad peak_ceiling_dbfs");
    if (!detail::get_number(*doc, "max_gain_db", t.max_gain_db) || !detail::get_number(*doc, "min_gain_db", t.min_gain_db) || t.min_gain_db > t.max_gain_db)
        return fail("bad gain limits");
    if (auto w = doc->find("weights"); w != doc->end()) {
        if (!w->is_object()) return fail("bad weights");
        struct W { const char* k; double* d; double lo, hi; };
        const W ws[] = {{"bpm", &t.bpm_weight, 0, 20}, {"genre", &t.genre_weight, 0, 50}, {"group", &t.group_weight, 0, 50}, {"category", &t.category_weight, 0, 50},
                        {"lufs", &t.lufs_weight, 0, 20}, {"temperature", &t.temperature, 0.05, 20}};
        for (auto k = w->begin(); k != w->end(); ++k) {
            bool known = false;
            for (const auto& x : ws) if (k.key() == x.k) { known = true; if (!k.value().is_number() || k.value().get<double>() < x.lo || k.value().get<double>() > x.hi) return fail(std::string("bad weight ") + x.k); *x.d = k.value().get<double>(); }
            if (!known) return fail("unknown weight '" + k.key() + "'");
        }
    }
    if (auto vz = doc->find("vector"); vz != doc->end()) {
        if (!vz->is_object()) return fail("bad vector");
        for (auto k = vz->begin(); k != vz->end(); ++k) {
            if (!k.value().is_number()) return fail("bad vector value");
            const double x = k.value().get<double>();
            if (k.key() == "weight" && x >= 0 && x <= 50) t.vector_weight = x;
            else if (k.key() == "radius_factor" && x > 0 && x <= 20) t.vector_radius_factor = x;
            else if (k.key() == "min_seeds" && x >= 1 && x <= 1000) t.vector_min_seeds = static_cast<int>(x);
            else if (k.key() == "continuity_weight" && x >= 0 && x <= 50) t.continuity_weight = x;
            else if (k.key() == "continuity_radius" && x > 0 && x <= 100) t.continuity_radius = x;
            else if (k.key() == "mood_step" && x >= 0 && x <= 1) t.mood_step = x;
            else return fail("bad vector key '" + k.key() + "'");
        }
    }
    if (auto mm = doc->find("mismatch"); mm != doc->end()) {
        if (!mm->is_object()) return fail("bad mismatch");
        for (auto k = mm->begin(); k != mm->end(); ++k) {
            if (!k.value().is_number()) return fail("bad mismatch value");
            const double x = k.value().get<double>();
            double* dst = k.key() == "fit_min" ? &t.mismatch_fit_min : k.key() == "up_delay_s" ? &t.mismatch_up_delay_s : k.key() == "down_delay_s" ? &t.mismatch_down_delay_s
                        : k.key() == "avoid_delay_s" ? &t.mismatch_avoid_delay_s : k.key() == "min_play_s" ? &t.mismatch_min_play_s : k.key() == "cooldown_s" ? &t.mismatch_cooldown_s : nullptr;
            if (!dst || x < 0 || x > 1000) return fail("bad mismatch key '" + k.key() + "'");
            *dst = x;
        }
    }
    if (auto h = doc->find("history"); h != doc->end()) {
        if (!h->is_object()) return fail("bad history");
        for (auto k = h->begin(); k != h->end(); ++k) {
            if (!k.value().is_number()) return fail("bad history value");
            const double x = k.value().get<double>();
            if (k.key() == "penalty" && x >= 0 && x <= 200) t.history_penalty = x;
            else if (k.key() == "half_life_h" && x > 0 && x <= 1000) t.history_half_life_h = x;
            else return fail("bad history key '" + k.key() + "'");
        }
    }
    auto moods = doc->find("moods");
    if (moods == doc->end() || !moods->is_object()) return fail("missing moods");
    for (auto it = doc->begin(); it != doc->end(); ++it)
        if (it.key() != "format" && it.key() != "min_score" && it.key() != "top_k" && it.key() != "target_lufs" && it.key() != "peak_ceiling_dbfs" && it.key() != "max_gain_db" &&
            it.key() != "min_gain_db" && it.key() != "moods" && it.key() != "source" && it.key() != "weights" && it.key() != "history" && it.key() != "vector" && it.key() != "mismatch")
            return fail("unknown key '" + it.key() + "'");
    int seen = 0;
    for (auto it = moods->begin(); it != moods->end(); ++it) {
        auto mood = parse_radio_mood(it.key());
        if (!mood || !it.value().is_object()) return fail("bad mood '" + it.key() + "'");
        RadioMoodQuery& q = t.moods[static_cast<int>(*mood)];
        const auto& o = it.value();
        for (auto k = o.begin(); k != o.end(); ++k)
            if (k.key() != "bpm" && k.key() != "styles" && k.key() != "categories" && k.key() != "groups" && k.key() != "lufs" && k.key() != "avoid_styles")
                return fail("unknown key '" + k.key() + "' in " + it.key());
        auto bpm = o.find("bpm");
        if (bpm == o.end() || !bpm->is_array() || bpm->size() != 2 || !(*bpm)[0].is_number() || !(*bpm)[1].is_number()) return fail("bad bpm in " + it.key());
        q.bpm_lo = (*bpm)[0].get<double>(); q.bpm_hi = (*bpm)[1].get<double>();
        if (q.bpm_lo < 0 || q.bpm_hi < q.bpm_lo || q.bpm_hi > 400) return fail("bad bpm band in " + it.key());
        for (auto [key, dst] : {std::pair<const char*, std::vector<std::string>*>{"styles", &q.styles}, {"avoid_styles", &q.avoid_styles}, {"categories", &q.categories}, {"groups", &q.groups}}) {
            auto a = o.find(key);
            if (a == o.end()) continue;
            if (!a->is_array()) return fail(std::string("bad ") + key + " in " + it.key());
            for (const auto& e : *a) { if (!e.is_string()) return fail(std::string("bad ") + key + " in " + it.key()); dst->push_back(lower(e.get<std::string>())); }
        }
        auto l = o.find("lufs");
        if (l != o.end()) {
            if (!l->is_array() || l->size() != 2 || !(*l)[0].is_number() || !(*l)[1].is_number()) return fail("bad lufs in " + it.key());
            q.lufs = std::make_pair((*l)[0].get<double>(), (*l)[1].get<double>());
        }
        ++seen;
    }
    if (seen != kRadioMoodCount) return fail("every mood needs a query");
    return t;
}
std::optional<RadioQueryTable> load_radio_query_table(const std::string& path, std::string* err) {
    auto text = detail::read_text_file(path);
    if (!text) { if (err) *err = "radio queries: cannot read " + path; return std::nullopt; }
    return parse_radio_query_table(*text, err);
}

// ---------------------------------------------------------------------------------------------------------------------
TrackChoice::Parts score_parts(const RadioTrack& t, const RadioMoodQuery& q, double intensity, const RadioQueryTable& tab) {
    TrackChoice::Parts p;
    if (t.bpm > 0 && q.bpm_hi > 0) {
        const double target = q.bpm_lo + (q.bpm_hi - q.bpm_lo) * std::clamp(intensity, 0.0, 1.0);
        const double width = (q.bpm_hi - q.bpm_lo) * 0.5 + 12.0;
        p.bpm = tab.bpm_weight * std::max(0.0, 1.0 - std::fabs(t.bpm - target) / width);
    }
    for (const auto& st : q.styles) if (!st.empty() && t.genre.find(st) != std::string::npos) { p.genre = tab.genre_weight; break; }
    for (const auto& st : q.avoid_styles) if (!st.empty() && t.genre.find(st) != std::string::npos) { p.avoided = true; p.penalty = -100.0; break; }
    for (const auto& c : q.categories) if (!t.category.empty() && t.category == c) { p.category = tab.category_weight; break; }
    for (const auto& g : q.groups) if (std::find(t.tags.begin(), t.tags.end(), g) != t.tags.end()) { p.group = tab.group_weight; break; }
    if (q.lufs && std::isfinite(t.level_lufs) && t.level_lufs >= q.lufs->first && t.level_lufs <= q.lufs->second) p.lufs = tab.lufs_weight;
    return p;
}
double score_track(const RadioTrack& t, const RadioMoodQuery& q, double intensity) {
    static const RadioQueryTable defaults;
    return score_parts(t, q, intensity, defaults).total();
}

namespace {
double dist3(const double* a, const double* b) { return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2])); }
// The anchor of a mood: the centroid of the tracks that clearly fit it (a style match inside the BPM band, not avoided) and their mean
// distance to it. false when fewer than vector_min_seeds tracks have a position.
bool mood_anchor(const RadioLibrary& lib, const RadioMoodQuery& q, const RadioQueryTable& tab, double* centre, double* spread) {
    double sum[3] = {0, 0, 0};
    int n = 0;
    auto seed = [&](const RadioTrack& t) {
        if (!t.has_p3 || t.bpm < q.bpm_lo || t.bpm > q.bpm_hi) return false;
        bool style = false;
        for (const auto& st : q.styles) if (!st.empty() && t.genre.find(st) != std::string::npos) { style = true; break; }
        if (!style) return false;
        for (const auto& st : q.avoid_styles) if (!st.empty() && t.genre.find(st) != std::string::npos) return false;
        return true;
    };
    for (const auto& t : lib.tracks) if (seed(t)) { for (int k = 0; k < 3; ++k) sum[k] += t.p3[k]; ++n; }
    if (n < tab.vector_min_seeds) return false;
    for (int k = 0; k < 3; ++k) centre[k] = sum[k] / n;
    double d = 0;
    for (const auto& t : lib.tracks) if (seed(t)) d += dist3(t.p3, centre);
    *spread = std::max(d / n, 1e-6);
    return true;
}
double gain_for(const RadioTrack& t, const RadioQueryTable& tab) {
    // Levelling law of rg/loudness.h from the service's measurement; NaN (not measured, or no peak) = the player measures it.
    return loudness_gain_db(tab.law(), t.level_lufs, t.level_ceiling_lufs - t.level_lufs);
}
struct Cand { double score; const RadioTrack* t; TrackChoice::Parts parts; };
const Cand& weighted_pick(std::vector<Cand>& pool, int k, double temperature, RadioRng& rng) {
    std::stable_sort(pool.begin(), pool.end(), [](const auto& a, const auto& b) { return a.score > b.score; });
    if (static_cast<int>(pool.size()) > k) pool.resize(static_cast<size_t>(k));
    // softmax over the best k: a good candidate usually wins, a slightly worse one sometimes does (variety), a far worse one never
    const double top = pool.front().score, T = std::max(temperature, 0.05);
    double total = 0;
    for (const auto& c : pool) total += std::exp((c.score - top) / T);
    double r = rng.unit() * total;
    for (const auto& c : pool) { r -= std::exp((c.score - top) / T); if (r <= 0) return c; }
    return pool.back();
}
} // namespace

TrackChoice pick_track(const RadioLibrary& lib, const RadioQueryTable& tab, const TrackRequest& req, RadioRng& rng) {
    TrackChoice out;
    if (lib.tracks.empty()) return out;
    const std::set<std::string> recent(req.exclude_recent.begin(), req.exclude_recent.end());
    std::map<std::string, double> age_h;
    for (const auto& [ref, h] : req.history) { auto it = age_h.find(ref); if (it == age_h.end() || h < it->second) age_h[ref] = h; }
    auto history_penalty = [&](const RadioTrack& t) {
        const auto it = age_h.find(t.ref);
        return it == age_h.end() ? 0.0 : -tab.history_penalty * std::pow(0.5, std::max(0.0, it->second) / tab.history_half_life_h);
    };
    auto take = [&](std::vector<Cand>& pool, bool matched) {
        const Cand& c = weighted_pick(pool, tab.top_k, tab.temperature, rng);
        return TrackChoice{c.t, gain_for(*c.t, tab), matched, c.parts};
    };
    // include(t, base score, parts) decides whether the track is a candidate; the ranking score adds the history penalty (a track
    // played recently stays a candidate, but only wins when nothing else fits)
    auto build = [&](bool respect_recent, bool allow_avoided, auto&& include) {
        std::vector<Cand> pool;
        for (const auto& t : lib.tracks) {
            if (respect_recent && recent.count(t.id)) continue;
            TrackChoice::Parts parts;
            double s = 0;
            if (!include(t, s, parts)) continue;
            if (parts.avoided && !allow_avoided) continue;
            parts.history = history_penalty(t);
            pool.push_back({s + parts.history + parts.penalty, &t, parts});
        }
        return pool;
    };
    // 1. a station bound to a group
    if (!req.group.empty()) {
        const std::string g = lower(req.group);
        for (bool rr : {true, false}) {
            auto pool = build(rr, true, [&](const RadioTrack& t, double& s, TrackChoice::Parts&) { s = 0; return std::find(t.tags.begin(), t.tags.end(), g) != t.tags.end(); });
            if (!pool.empty()) return take(pool, true);
        }
    } else {
        // 2. a mood query: never an avoided style while any other candidate exists, then the same without that rule
        const RadioMoodQuery& q = tab.moods[static_cast<int>(req.mood)];
        double centre[3] = {0, 0, 0}, spread = 0, target[3] = {0, 0, 0};
        const bool anchored = tab.vector_weight > 0 && mood_anchor(lib, q, tab, centre, &spread);
        if (anchored) {
            // on a mood change the target steps from the playing track towards the new anchor, otherwise it is the anchor
            for (int k = 0; k < 3; ++k) target[k] = req.has_prev && req.mood_changed ? req.prev_p3[k] + tab.mood_step * (centre[k] - req.prev_p3[k]) : centre[k];
        }
        for (bool avoided : {false, true}) {
            for (bool rr : {true, false}) {
                auto pool = build(rr, avoided, [&](const RadioTrack& t, double& s, TrackChoice::Parts& parts) {
                    parts = score_parts(t, q, req.intensity, tab);
                    if (anchored && t.has_p3) parts.vec = tab.vector_weight * std::max(0.0, 1.0 - dist3(t.p3, target) / (tab.vector_radius_factor * spread));
                    if (req.has_prev && t.has_p3) parts.cont = tab.continuity_weight * std::max(0.0, 1.0 - dist3(t.p3, req.prev_p3) / tab.continuity_radius);
                    s = parts.bpm + parts.genre + parts.group + parts.category + parts.lufs + parts.vec + parts.cont;
                    return s >= tab.min_score;
                });
                if (!pool.empty()) return take(pool, true);
            }
        }
    }
    // 3. fallback: anything not played recently and not avoided, then anything
    {
        const RadioMoodQuery& q = tab.moods[static_cast<int>(req.mood)];
        for (bool avoided : {false, true}) for (bool rr : {true, false}) {
            auto pool = build(rr, avoided, [&](const RadioTrack& t, double& s, TrackChoice::Parts& parts) {
                if (req.group.empty()) parts = score_parts(t, q, req.intensity, tab);
                s = 0; parts.bpm = parts.genre = parts.group = parts.category = parts.lufs = 0;
                return true;
            });
            if (!pool.empty()) return take(pool, false);
        }
    }
    return out;
}

TrackFit track_fit(const RadioLibrary& lib, const RadioQueryTable& tab, const RadioTrack& t, RadioMood mood, double intensity) {
    const RadioMoodQuery& q = tab.moods[static_cast<int>(mood)];
    TrackChoice::Parts p = score_parts(t, q, intensity, tab);
    double centre[3] = {0, 0, 0}, spread = 0;
    if (tab.vector_weight > 0 && t.has_p3 && mood_anchor(lib, q, tab, centre, &spread))
        p.vec = tab.vector_weight * std::max(0.0, 1.0 - dist3(t.p3, centre) / (tab.vector_radius_factor * spread));
    return {p.bpm + p.genre + p.group + p.category + p.lufs + p.vec, p.avoided};
}

// ---------------------------------------------------------------------------------------------------------------------
RadioCredentials parse_radio_credentials(const std::string& text) {
    RadioCredentials c;
    size_t pos = 0;
    while (pos <= text.size()) {
        size_t nl = text.find('\n', pos);
        std::string line = trim(text.substr(pos, nl == std::string::npos ? std::string::npos : nl - pos));
        pos = nl == std::string::npos ? text.size() + 1 : nl + 1;
        if (line.empty() || line[0] == '#') continue;
        const size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        if (trim(line.substr(0, eq)) == "api_key") c.api_key = trim(line.substr(eq + 1));
    }
    return c;
}

std::string radio_log_safe(const std::string& line, const RadioCredentials& creds) {
    std::string s = line;
    if (creds.has_key()) {
        size_t p;
        while ((p = s.find(creds.api_key)) != std::string::npos) s.replace(p, creds.api_key.size(), "***");
    }
    // header-looking "x-api-key: value" up to the end of the line
    const std::string low = lower(s);
    size_t h = low.find("x-api-key");
    if (h != std::string::npos) s = s.substr(0, h) + "x-api-key: ***";
    // every query string: "?..." up to whitespace
    for (size_t q = s.find('?'); q != std::string::npos; q = s.find('?', q + 1)) {
        size_t e = q;
        while (e < s.size() && !std::isspace(static_cast<unsigned char>(s[e]))) ++e;
        s.replace(q, e - q, "?...");
    }
    return s;
}

} // namespace rg
