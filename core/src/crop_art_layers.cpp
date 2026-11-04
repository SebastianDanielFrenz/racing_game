// rg/crop_art_layers.cpp - see rg/crop_art_layers.h.
#include "rg/crop_art_layers.h"

#include "json_util.h"

namespace rg {

namespace {
using detail::json;

bool number(const json& o, const char* key, double& out) {
    const auto it = o.find(key);
    if (it == o.end() || !it->is_number()) return false;
    out = it->get<double>();
    return true;
}
} // namespace

std::optional<std::vector<CropImpostor>> load_crop_impostors(const std::string& path, std::string* error) {
    const auto fail = [error](const std::string& what) -> std::optional<std::vector<CropImpostor>> {
        if (error) *error = what;
        return std::nullopt;
    };
    const auto text = detail::read_text_file(path);
    if (!text) return fail("cannot read " + path);
    const auto doc = detail::parse_json(*text);
    if (!doc || !doc->is_object()) return fail(path + ": not a JSON object");
    std::string format;
    if (!detail::get_string(*doc, "format", format) || format != "rg.crop_impostors/1") return fail(path + ": format must be \"rg.crop_impostors/1\"");
    const auto list = doc->find("impostors");
    if (list == doc->end() || !list->is_array()) return fail(path + ": \"impostors\" must be an array");
    std::vector<CropImpostor> out;
    out.reserve(list->size());
    for (std::size_t i = 0; i < list->size(); ++i) {
        const json& e = (*list)[i];
        const std::string ctx = path + ": impostors[" + std::to_string(i) + "]";
        if (!e.is_object()) return fail(ctx + ": an object expected");
        CropImpostor c;
        double look_id = 0, stage = 0;
        if (!detail::get_string(e, "look", c.look) || !detail::get_string(e, "file", c.file)) return fail(ctx + ": \"look\" and \"file\" must be strings");
        if (!number(e, "look_id", look_id) || !number(e, "stage", stage) || !number(e, "h_ref_m", c.h_ref_m) || !number(e, "width_m", c.width_m) ||
            !number(e, "height_m", c.height_m) || !number(e, "foot_offset_m", c.foot_offset_m))
            return fail(ctx + ": look_id, stage, h_ref_m, width_m, height_m and foot_offset_m must be numbers");
        c.look_id = static_cast<std::int32_t>(look_id);
        c.stage = static_cast<std::int32_t>(stage);
        if (c.look_id < 1 || c.look_id > CropLooks::kMaxLooks || static_cast<double>(c.look_id) != look_id) return fail(ctx + ": look_id out of range 1.." + std::to_string(CropLooks::kMaxLooks));
        if (c.stage < 0 || c.stage >= kImpostorStages || static_cast<double>(c.stage) != stage) return fail(ctx + ": stage out of range");
        if (!(c.h_ref_m > 0) || !(c.width_m > 0) || !(c.height_m > 0)) return fail(ctx + ": h_ref_m, width_m and height_m must be positive");
        for (const CropImpostor& o : out)
            if (o.look_id == c.look_id && o.stage == c.stage) return fail(ctx + ": a second impostor for look " + std::to_string(c.look_id) + " stage " + std::to_string(c.stage));
        out.push_back(std::move(c));
    }
    return out;
}

std::vector<std::string> crop_ribbon_files(const CropArt& art) {
    std::vector<std::string> out;
    for (const std::string& set : art.tuft_sets)
        for (std::int32_t s = 0; s < art.tuft_stages; ++s) out.push_back("ribbon_" + set + "_" + std::to_string(s) + ".png");
    for (const std::string& extra : art.extra_layers) out.push_back("ribbon_" + extra + ".png");
    return out;
}

std::vector<std::string> crop_canopy_files(const CropArt& art) {
    std::vector<std::string> out;
    for (const std::string& tile : art.canopy_tiles) out.push_back("canopy_" + tile + ".png");
    return out;
}

void encode_impostor_frames(const std::vector<CropImpostor>& impostors, std::vector<float>& out) {
    out.assign(static_cast<std::size_t>(kImpostorStages) * kImpostorFrameRows * 4, 0.0f);
    const auto texel = [&out](int x, int y) { return &out[(static_cast<std::size_t>(y) * kImpostorStages + x) * 4]; };
    for (int look = 0; look < kImpostorFrameRows / 2; ++look)
        for (int stage = 0; stage < kImpostorStages; ++stage) texel(stage, look)[0] = -1.0f;
    for (std::size_t i = 0; i < impostors.size(); ++i) {
        const CropImpostor& c = impostors[i];
        float* a = texel(c.stage, c.look_id);
        a[0] = static_cast<float>(i);
        a[1] = static_cast<float>(c.width_m);
        a[2] = static_cast<float>(c.height_m);
        a[3] = static_cast<float>(c.foot_offset_m);
        texel(c.stage, 16 + c.look_id)[0] = static_cast<float>(c.h_ref_m);
    }
}

} // namespace rg
