// rg/field_raster_config.cpp - see rg/field_raster_config.h. Loader style as rg/crop_looks.cpp: parsed without
// exceptions (json_util.h), every key required and type-checked, unknown keys rejected, the first problem reported as
// "<file>: <block>: <what>".
#include "rg/field_raster_config.h"

#include "json_util.h"

#include <set>

namespace rg {

namespace {

using detail::json;

class Reader {
public:
    Reader(const json& o, std::string ctx, std::string& err) : o_(o), ctx_(std::move(ctx)), err_(err) {
        if (!o_.is_object()) fail("an object expected");
    }
    bool ok() const { return err_.empty(); }
    void fail(const std::string& what) {
        if (err_.empty()) err_ = ctx_ + ": " + what;
    }
    const json* field(const char* key) {
        seen_.insert(key);
        if (!ok()) return nullptr;
        const auto it = o_.find(key);
        if (it == o_.end()) {
            fail(std::string("missing key \"") + key + "\"");
            return nullptr;
        }
        return &*it;
    }
    void ignore(const char* key) { seen_.insert(key); }
    double number(const char* key, double lo, double hi) {
        const json* v = field(key);
        if (!v) return lo;
        if (!v->is_number()) {
            fail(std::string(key) + ": a number expected");
            return lo;
        }
        const double x = v->get<double>();
        if (!(x >= lo && x <= hi)) fail(std::string(key) + ": out of range");
        return x;
    }
    std::int32_t integer(const char* key, std::int32_t lo, std::int32_t hi) {
        const json* v = field(key);
        if (!v) return lo;
        if (!v->is_number_integer()) {
            fail(std::string(key) + ": an integer expected");
            return lo;
        }
        const std::int64_t x = v->get<std::int64_t>();
        if (x < lo || x > hi) fail(std::string(key) + ": out of range");
        return static_cast<std::int32_t>(x);
    }
    std::string str(const char* key) {
        const json* v = field(key);
        if (!v) return {};
        if (!v->is_string()) fail(std::string(key) + ": a string expected");
        return v->is_string() ? v->get<std::string>() : std::string();
    }
    void finish() {
        if (!ok()) return;
        for (auto it = o_.begin(); it != o_.end(); ++it)
            if (!seen_.contains(it.key())) {
                fail("unknown key \"" + it.key() + "\"");
                return;
            }
    }

private:
    const json& o_;
    std::string ctx_;
    std::string& err_;
    std::set<std::string> seen_;
};

} // namespace

std::optional<FieldRasterConfig> load_field_raster_config(const std::string& path, std::string* error) {
    std::string err;
    const auto bad = [&](const std::string& what) -> std::optional<FieldRasterConfig> {
        if (error) *error = path + ": " + what;
        return std::nullopt;
    };
    const auto text = detail::read_text_file(path);
    if (!text) return bad("cannot read");
    const auto parsed = detail::parse_json(*text);
    if (!parsed) return bad("not JSON");
    const json& j = *parsed;
    FieldRasterConfig out;
    Reader r(j, "field_render", err);
    r.ignore("note");
    if (const std::string fmt = r.str("format"); r.ok() && fmt != "rg.field_render/1") r.fail("format must be \"rg.field_render/1\"");
    if (const json* ids = r.field("ids")) {
        Reader s(*ids, "field_render.ids", err);
        out.id_texels = s.integer("texels", 16, 4096);
        if (s.ok() && (out.id_texels & (out.id_texels - 1)) != 0) s.fail("texels: must be a power of two");
        out.sd_range_texels = s.integer("sd_range_texels", 1, 8);
        out.thin_bias_permille = s.integer("thin_bias_permille", 0, 1000);
        out.id_layers_per_frame = s.integer("layers_per_frame", 1, 64);
        out.plan_hz = s.integer("plan_hz", 1, 240);
        if (const json* levels = s.field("levels")) {
            if (!levels->is_array() || levels->size() != 2) s.fail("levels: two levels expected (near, far)");
            else {
                for (std::size_t i = 0; i < 2 && s.ok(); ++i) {
                    Reader l((*levels)[i], "field_render.ids.levels[" + std::to_string(i) + "]", err);
                    FieldIdLevel& lv = out.levels[i];
                    lv.id = l.str("id");
                    lv.texel_mm = l.integer("texel_mm", 100, 1000000);
                    lv.toroid = l.integer("toroid", 2, 16);
                    lv.reach_m = l.integer("reach_m", 0, 1000000);
                    l.finish();
                }
            }
        }
        s.finish();
        if (s.ok()) {
            if (out.levels[0].reach_m <= 0) s.fail("levels[0].reach_m: the near level needs a reach");
            // A resident toroid keeps (toroid / 2 - 1) whole pages in every direction from the camera's page.
            const double guaranteed_m = static_cast<double>(out.levels[0].toroid / 2 - 1) * static_cast<double>(out.page_mm(0)) / 1000.0;
            if (s.ok() && out.levels[0].reach_m > guaranteed_m)
                s.fail("levels[0].reach_m: the near toroid only keeps " + std::to_string(guaranteed_m) + " m resident");
            if (s.ok() && out.page_mm(1) % out.page_mm(0) != 0) s.fail("levels: the far page must be a whole number of near pages");
            if (s.ok() && out.page_mm(0) % 64000 != 0) s.fail("levels: a page must be a whole number of 64 m (the shader's origin tile)");
        }
    }
    if (const json* t = r.field("table")) {
        Reader s(*t, "field_render.table", err);
        out.table_layers_per_frame = s.integer("layers_per_frame", 1, 64);
        s.finish();
    }
    if (const json* v = r.field("view")) {
        Reader s(*v, "field_render.view", err);
        if (const json* fade = s.field("fade_m")) {
            if (!fade->is_array() || fade->size() != 2 || !(*fade)[0].is_number() || !(*fade)[1].is_number()) s.fail("fade_m: two numbers expected");
            else {
                out.fade_m = {(*fade)[0].get<double>(), (*fade)[1].get<double>()};
                if (!(out.fade_m[0] > 0.0 && out.fade_m[1] > out.fade_m[0])) s.fail("fade_m: start < end expected");
            }
        }
        out.soil_range_m = s.number("soil_range_m", 0.0, 100000.0);
        s.finish();
    }
    if (const json* m = r.field("map")) {
        Reader s(*m, "field_render.map", err);
        out.map.texels = s.integer("tile_texels", 16, 4096);
        if (s.ok() && (out.map.texels & (out.map.texels - 1)) != 0) s.fail("tile_texels: must be a power of two");
        out.map.cache_tiles = s.integer("cache_tiles", 1, 4096);
        s.finish();
    }
    if (const json* src = r.field("sources")) {
        if (!src->is_object()) r.fail("sources: an object expected");
        else {
            for (const char* need : {"ids", "table", "view", "map"})
                if (r.ok() && (!src->contains(need) || !(*src)[need].is_string() || (*src)[need].get<std::string>().size() < 4))
                    r.fail(std::string("sources: no source for \"") + need + "\"");
        }
    }
    r.finish();
    if (!err.empty()) return bad(err);
    return out;
}

} // namespace rg
