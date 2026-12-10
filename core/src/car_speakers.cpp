#include "rg/car_speakers.h"

#include "json_util.h"

namespace rg {

std::optional<CarSpeakerTable> parse_car_speakers(const std::string& text, std::string* err) {
    using detail::json;
    auto fail = [&](const std::string& m) -> std::optional<CarSpeakerTable> { if (err) *err = "car speakers: " + m; return std::nullopt; };
    auto doc = detail::parse_json(text);
    if (!doc || !doc->is_object()) return fail("not a JSON object");
    std::string fmt;
    if (!detail::get_string(*doc, "format", fmt) || fmt != "rg.car_speakers/1") return fail("format must be rg.car_speakers/1");
    for (auto it = doc->begin(); it != doc->end(); ++it)
        if (it.key() != "format" && it.key() != "source" && it.key() != "cars") return fail("unknown key '" + it.key() + "'");
    auto cars = doc->find("cars");
    if (cars == doc->end() || !cars->is_object()) return fail("missing cars");
    CarSpeakerTable t;
    for (auto it = cars->begin(); it != cars->end(); ++it) {
        if (!it.value().is_object()) return fail("cars." + it.key() + " is not an object");
        CarSpeakers s;
        for (auto k = it.value().begin(); k != it.value().end(); ++k)
            if (k.key() != "highpass_hz" && k.key() != "lowpass_hz" && k.key() != "gain_db" && k.key() != "note") return fail("cars." + it.key() + ": unknown key '" + k.key() + "'");
        if ((it.value().contains("highpass_hz") && !detail::get_number(it.value(), "highpass_hz", s.highpass_hz)) ||
            (it.value().contains("lowpass_hz") && !detail::get_number(it.value(), "lowpass_hz", s.lowpass_hz)) ||
            (it.value().contains("gain_db") && !detail::get_number(it.value(), "gain_db", s.gain_db)))
            return fail("cars." + it.key() + ": a value is not a number");
        if (s.highpass_hz < 0 || s.highpass_hz > 1000) return fail("cars." + it.key() + ": highpass_hz must be 0..1000");
        if (s.lowpass_hz != 0 && (s.lowpass_hz < 1000 || s.lowpass_hz > 20000)) return fail("cars." + it.key() + ": lowpass_hz must be 0 or 1000..20000");
        if (s.lowpass_hz != 0 && s.highpass_hz != 0 && s.lowpass_hz <= s.highpass_hz) return fail("cars." + it.key() + ": lowpass_hz must be above highpass_hz");
        if (s.gain_db < -24 || s.gain_db > 12) return fail("cars." + it.key() + ": gain_db must be -24..12");
        t.cars[it.key()] = s;
    }
    return t;
}

std::optional<CarSpeakerTable> load_car_speakers(const std::string& path, std::string* err) {
    const auto text = detail::read_text_file(path);
    if (!text) { if (err) *err = "car speakers: cannot open " + path; return std::nullopt; }
    return parse_car_speakers(*text, err);
}

} // namespace rg
