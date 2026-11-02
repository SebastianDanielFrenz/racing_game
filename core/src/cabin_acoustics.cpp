// cabin_acoustics.cpp - rg/cabin_acoustics.h: cabin insulation -> wind / tyre level multipliers.
#include "rg/cabin_acoustics.h"

#include "json_util.h"

#include <algorithm>
#include <cmath>
#include <set>

namespace rg {

namespace {

using json = nlohmann::json;

bool fail(std::string* err, const std::string& origin, const std::string& msg) {
    if (err != nullptr) *err = origin + ": " + msg;
    return false;
}

// A source line must say what kind of number it is: [C]ited, [D]erived, [M]easured or [AS]sumed.
bool tagged(const std::string& s) {
    for (const char* tag : {"[AS]", "[C]", "[D]", "[M]"}) {
        if (s.find(tag) != std::string::npos) return true;
    }
    return false;
}

// {"wind_db": n, "tyre_db": n, "source": "[AS] ..."} within [lo, hi].
bool read_loss(const json& o, const std::string& origin, const std::string& what, double lo, double hi, CabinLoss& out, std::string* err) {
    if (!o.is_object()) return fail(err, origin, what + " must be an object");
    for (auto it = o.begin(); it != o.end(); ++it) {
        if (it.key() != "wind_db" && it.key() != "tyre_db" && it.key() != "source") return fail(err, origin, what + ": unknown key \"" + it.key() + "\"");
    }
    if (!detail::get_number(o, "wind_db", out.wind_db) || !detail::get_number(o, "tyre_db", out.tyre_db)) {
        return fail(err, origin, what + " needs numeric \"wind_db\" and \"tyre_db\"");
    }
    if (!std::isfinite(out.wind_db) || !std::isfinite(out.tyre_db) || out.wind_db < lo || out.wind_db > hi || out.tyre_db < lo || out.tyre_db > hi) {
        return fail(err, origin, what + ": dB values must be finite and in [" + std::to_string(static_cast<int>(lo)) + ", " + std::to_string(static_cast<int>(hi)) + "]");
    }
    if (!detail::get_string(o, "source", out.source) || !tagged(out.source)) {
        return fail(err, origin, what + " needs a \"source\" line tagged [AS], [C], [D] or [M]");
    }
    return true;
}

bool read_loss_map(const json& root, const char* key, const std::string& origin, double lo, double hi, std::map<std::string, CabinLoss>& out,
                   std::string* err) {
    const auto it = root.find(key);
    if (it == root.end() || !it->is_object() || it->empty()) return fail(err, origin, std::string("\"") + key + "\" must be a non-empty object");
    for (auto e = it->begin(); e != it->end(); ++e) {
        CabinLoss l;
        if (e.key().empty() || !read_loss(e.value(), origin, std::string(key) + "." + e.key(), lo, hi, l, err)) {
            if (e.key().empty()) return fail(err, origin, std::string("\"") + key + "\" has an empty name");
            return false;
        }
        out[e.key()] = std::move(l);
    }
    return true;
}

bool read_string_map(const json& o, const std::string& what, const std::string& origin, std::map<std::string, std::string>& out, std::string* err) {
    for (auto e = o.begin(); e != o.end(); ++e) {
        if (e.key() == "note") continue;
        if (e.key().empty() || !e.value().is_string() || e.value().get<std::string>().empty()) {
            return fail(err, origin, what + ": \"" + e.key() + "\" must map to a non-empty string");
        }
        out[e.key()] = e.value().get<std::string>();
    }
    return true;
}

} // namespace

bool CabinAcoustics::loss(const std::string& shell, const std::vector<FittedPart>& trim, const std::vector<std::string>& options, CabinLoss& out,
                          std::string* err) const {
    const auto s = shells.find(shell);
    if (s == shells.end()) {
        if (err != nullptr) *err = "cabin_acoustics: unknown shell \"" + shell + "\"";
        return false;
    }
    std::vector<const FittedPart*> order;
    order.reserve(trim.size());
    for (const FittedPart& f : trim) order.push_back(&f);
    std::stable_sort(order.begin(), order.end(), [](const FittedPart* a, const FittedPart* b) { return a->slot < b->slot; });
    double wind = s->second.wind_db, tyre = s->second.tyre_db;
    for (const FittedPart* f : order) {
        const auto p = parts.find(f->key);
        if (p == parts.end()) continue; // seats, audio, spare wheel, bonnet ...: no acoustic effect
        const double factor = std::max(0.0, f->factor);
        wind += p->second.wind_db * factor;
        tyre += p->second.tyre_db * factor;
    }
    std::vector<std::string> opts(options);
    std::sort(opts.begin(), opts.end());
    opts.erase(std::unique(opts.begin(), opts.end()), opts.end());
    for (const std::string& o : opts) {
        const auto m = model_options.find(o);
        if (m == model_options.end()) continue;
        wind += m->second.wind_db;
        tyre += m->second.tyre_db;
    }
    out.wind_db = wind;
    out.tyre_db = tyre;
    out.source.clear();
    return true;
}

bool CabinAcoustics::shell_for(const std::string& base_car_id, const std::string& base_body_type, std::string& shell, std::string* err) const {
    if (const auto c = car_shell.find(base_car_id); c != car_shell.end()) {
        shell = c->second;
        return true;
    }
    if (const auto b = body_type_shell.find(base_body_type); b != body_type_shell.end()) {
        shell = b->second;
        return true;
    }
    if (err != nullptr) *err = "cabin_acoustics: no shell for body type \"" + base_body_type + "\" (car " + base_car_id + ")";
    return false;
}

double cabin_gain_from_db(const CabinAcoustics& table, double db) {
    if (!std::isfinite(db)) return 1.0;
    return std::pow(10.0, std::clamp(db, table.min_gain_db, table.max_gain_db) / 20.0);
}

bool cabin_levels(const CabinAcoustics& table, const std::string& shell, const std::vector<FittedPart>& trim,
                  const std::vector<std::string>& model_options, CabinLevels& out, std::string* err) {
    std::vector<FittedPart> ref_trim;
    for (const auto& [slot, key] : table.reference_interior) ref_trim.push_back(FittedPart{slot, key, 1.0, ""});
    CabinLoss ref, car;
    if (!table.loss(table.reference_shell, ref_trim, {}, ref, err) || !table.loss(shell, trim, model_options, car, err)) return false;
    out.wind_db = ref.wind_db - car.wind_db;
    out.tyre_db = ref.tyre_db - car.tyre_db;
    out.wind_gain = cabin_gain_from_db(table, out.wind_db);
    out.tyre_gain = cabin_gain_from_db(table, out.tyre_db);
    return true;
}

std::optional<CabinAcoustics> parse_cabin_acoustics(const std::string& json_text, const std::string& origin, std::string* err) {
    const auto doc = detail::parse_json(json_text);
    if (!doc || !doc->is_object()) {
        fail(err, origin, "not a JSON object");
        return std::nullopt;
    }
    static const std::set<std::string> known{"format", "source", "reference", "limits", "cabin_shells", "body_type_shell", "car_shell", "model_options", "parts"};
    for (auto it = doc->begin(); it != doc->end(); ++it) {
        if (!known.count(it.key())) {
            fail(err, origin, "unknown key \"" + it.key() + "\"");
            return std::nullopt;
        }
    }
    CabinAcoustics t;
    if (!detail::get_string(*doc, "format", t.format) || t.format != "rg.cabin_acoustics/1") {
        fail(err, origin, "\"format\" must be \"rg.cabin_acoustics/1\"");
        return std::nullopt;
    }
    // shells and parts first: the other blocks point into them
    if (!read_loss_map(*doc, "cabin_shells", origin, -20.0, 20.0, t.shells, err)) return std::nullopt;
    if (!read_loss_map(*doc, "parts", origin, 0.0, 30.0, t.parts, err)) return std::nullopt;
    if (const auto m = doc->find("model_options"); m != doc->end()) {
        if (!read_loss_map(*doc, "model_options", origin, -20.0, 30.0, t.model_options, err)) return std::nullopt;
    }
    {
        const auto b = doc->find("body_type_shell");
        if (b == doc->end() || !b->is_object() || b->empty()) {
            fail(err, origin, "\"body_type_shell\" must be a non-empty object");
            return std::nullopt;
        }
        if (!read_string_map(*b, "body_type_shell", origin, t.body_type_shell, err)) return std::nullopt;
    }
    if (const auto c = doc->find("car_shell"); c != doc->end()) {
        if (!c->is_object()) {
            fail(err, origin, "\"car_shell\" must be an object");
            return std::nullopt;
        }
        for (auto it = c->begin(); it != c->end(); ++it) {
            if (it.key() != "note" && it.key() != "cars") {
                fail(err, origin, "car_shell: unknown key \"" + it.key() + "\"");
                return std::nullopt;
            }
        }
        if (const auto cars = c->find("cars"); cars != c->end()) {
            if (!cars->is_object() || !read_string_map(*cars, "car_shell.cars", origin, t.car_shell, err)) {
                if (err != nullptr && err->empty()) *err = origin + ": car_shell.cars must be an object";
                return std::nullopt;
            }
        }
    }
    for (const auto& [name, shell] : t.body_type_shell) {
        if (!t.shells.count(shell)) {
            fail(err, origin, "body_type_shell." + name + " names the unknown shell \"" + shell + "\"");
            return std::nullopt;
        }
    }
    for (const auto& [name, shell] : t.car_shell) {
        if (!t.shells.count(shell)) {
            fail(err, origin, "car_shell.cars." + name + " names the unknown shell \"" + shell + "\"");
            return std::nullopt;
        }
    }
    {
        const auto r = doc->find("reference");
        if (r == doc->end() || !r->is_object()) {
            fail(err, origin, "\"reference\" must be an object");
            return std::nullopt;
        }
        for (auto it = r->begin(); it != r->end(); ++it) {
            if (it.key() != "note" && it.key() != "shell" && it.key() != "interior") {
                fail(err, origin, "reference: unknown key \"" + it.key() + "\"");
                return std::nullopt;
            }
        }
        if (!detail::get_string(*r, "shell", t.reference_shell) || !t.shells.count(t.reference_shell)) {
            fail(err, origin, "reference.shell must name a shell");
            return std::nullopt;
        }
        const auto in = r->find("interior");
        if (in == r->end() || !in->is_object() || !read_string_map(*in, "reference.interior", origin, t.reference_interior, err)) {
            if (err != nullptr && err->empty()) *err = origin + ": reference.interior must map slots to part keys";
            return std::nullopt;
        }
    }
    if (const auto l = doc->find("limits"); l != doc->end()) {
        if (!l->is_object()) {
            fail(err, origin, "\"limits\" must be an object");
            return std::nullopt;
        }
        for (auto it = l->begin(); it != l->end(); ++it) {
            if (it.key() != "note" && it.key() != "min_gain_db" && it.key() != "max_gain_db") {
                fail(err, origin, "limits: unknown key \"" + it.key() + "\"");
                return std::nullopt;
            }
        }
        if (!detail::get_number(*l, "min_gain_db", t.min_gain_db) || !detail::get_number(*l, "max_gain_db", t.max_gain_db) ||
            !(t.min_gain_db >= -60.0 && t.min_gain_db <= 0.0 && t.max_gain_db >= 0.0 && t.max_gain_db <= 60.0)) {
            fail(err, origin, "limits.min_gain_db must be in [-60, 0] and limits.max_gain_db in [0, 60]");
            return std::nullopt;
        }
    }
    return t;
}

std::optional<CabinAcoustics> load_cabin_acoustics(const std::string& path, std::string* err) {
    const auto text = detail::read_text_file(path);
    if (!text) {
        fail(err, path, "cannot open");
        return std::nullopt;
    }
    return parse_cabin_acoustics(*text, path, err);
}

} // namespace rg
