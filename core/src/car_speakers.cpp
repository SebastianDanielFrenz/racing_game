#include "rg/car_speakers.h"

#include "json_util.h"

namespace rg {

std::optional<CarSpeakerTable> parse_car_speakers(const std::string& text, std::string* err) {
    using detail::json;
    auto fail = [&](const std::string& m) -> std::optional<CarSpeakerTable> { if (err) *err = "car speakers: " + m; return std::nullopt; };
    auto doc = detail::parse_json(text);
    if (!doc || !doc->is_object()) return fail("not a JSON object");
    std::string fmt;
    if (!detail::get_string(*doc, "format", fmt) || fmt != "rg.car_speakers/2") return fail("format must be rg.car_speakers/2");
    for (auto it = doc->begin(); it != doc->end(); ++it)
        if (it.key() != "format" && it.key() != "source" && it.key() != "profiles") return fail("unknown key '" + it.key() + "'");
    auto profiles = doc->find("profiles");
    if (profiles == doc->end() || !profiles->is_object() || profiles->empty()) return fail("missing profiles");
    CarSpeakerTable t;
    for (auto it = profiles->begin(); it != profiles->end(); ++it) {
        const std::string where = "profiles." + it.key();
        if (!it.value().is_object()) return fail(where + " is not an object");
        SpeakerProfile s;
        for (auto k = it.value().begin(); k != it.value().end(); ++k)
            if (k.key() != "highpass_hz" && k.key() != "lowpass_hz" && k.key() != "gain_db" && k.key() != "eq_db" && k.key() != "source")
                return fail(where + ": unknown key '" + k.key() + "'");
        if ((it.value().contains("highpass_hz") && !detail::get_number(it.value(), "highpass_hz", s.highpass_hz)) ||
            (it.value().contains("lowpass_hz") && !detail::get_number(it.value(), "lowpass_hz", s.lowpass_hz)) ||
            (it.value().contains("gain_db") && !detail::get_number(it.value(), "gain_db", s.gain_db)))
            return fail(where + ": a value is not a number");
        if (auto e = it.value().find("eq_db"); e != it.value().end()) {
            if (!e->is_array() || e->size() != kSpeakerEqBands) return fail(where + ": eq_db needs exactly 6 numbers (32, 100, 320, 1000, 3200, 10000 Hz)");
            for (int i = 0; i < kSpeakerEqBands; ++i) {
                if (!(*e)[static_cast<std::size_t>(i)].is_number()) return fail(where + ": eq_db must be numbers");
                s.eq_db[static_cast<std::size_t>(i)] = (*e)[static_cast<std::size_t>(i)].get<double>();
                if (s.eq_db[static_cast<std::size_t>(i)] < -24 || s.eq_db[static_cast<std::size_t>(i)] > 12) return fail(where + ": eq_db values must be -24..12 dB");
            }
        }
        if (s.highpass_hz < 0 || s.highpass_hz > 1000) return fail(where + ": highpass_hz must be 0..1000");
        if (s.lowpass_hz != 0 && (s.lowpass_hz < 1000 || s.lowpass_hz > 20000)) return fail(where + ": lowpass_hz must be 0 or 1000..20000");
        if (s.lowpass_hz != 0 && s.highpass_hz != 0 && s.lowpass_hz <= s.highpass_hz) return fail(where + ": lowpass_hz must be above highpass_hz");
        if (s.gain_db < -24 || s.gain_db > 12) return fail(where + ": gain_db must be -24..12");
        t.profiles[it.key()] = s;
    }
    return t;
}

std::optional<CarSpeakerTable> load_car_speakers(const std::string& path, std::string* err) {
    const auto text = detail::read_text_file(path);
    if (!text) { if (err) *err = "car speakers: cannot open " + path; return std::nullopt; }
    return parse_car_speakers(*text, err);
}

std::optional<SpeakerProfile> speaker_profile_for(const CarSpeakerTable& table, bool slot_exists, const std::string& key) {
    if (!slot_exists) return std::nullopt;
    if (key.empty()) { SpeakerProfile none; none.muted = true; return none; }
    if (const SpeakerProfile* p = table.find(key)) return *p;
    return std::nullopt; // an audio part without a profile: flat
}

} // namespace rg
