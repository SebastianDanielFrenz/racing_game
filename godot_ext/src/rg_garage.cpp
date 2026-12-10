#include "rg_garage.h"
#include "rg_damage_convert.h"

#include "rg/engine_swap.h"
#include "rg/upgrade_badges.h"

#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/utility_functions.hpp>
#include <godot_cpp/variant/packed_float64_array.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>

#include <cstdint>
#include <filesystem>
#include <string>
#include <system_error>
#include <utility>
#include <variant>
#include <vector>

using godot::D_METHOD;
using godot::String;

namespace rg_godot {

namespace {

std::string to_std(const String& s) { return std::string(s.utf8().get_data()); }
String from_std(const std::string& s) { return String::utf8(s.c_str()); }

// ISO 8855 (x forward, y left, z up) -> Godot (x right, y up, z back).
godot::Vector3 iso_to_godot(const rg::GVec3& v) {
    return godot::Vector3(static_cast<float>(-v.y), static_cast<float>(v.z), static_cast<float>(-v.x));
}

const char* kind_name(rg::OptionKind k) { return rg::to_string(k); }

godot::Variant value_to_variant(const rg::SetupValue& v) {
    if (std::holds_alternative<double>(v)) return godot::Variant(std::get<double>(v));
    if (std::holds_alternative<bool>(v)) return godot::Variant(std::get<bool>(v));
    if (std::holds_alternative<std::string>(v)) return godot::Variant(from_std(std::get<std::string>(v)));
    godot::PackedFloat64Array a;
    for (const double d : std::get<std::vector<double>>(v)) a.push_back(d);
    return godot::Variant(a);
}

bool variant_to_value(const godot::Variant& in, rg::SetupValue* out, std::string* err) {
    switch (in.get_type()) {
        case godot::Variant::BOOL: *out = static_cast<bool>(in); return true;
        case godot::Variant::INT: *out = static_cast<double>(static_cast<int64_t>(in)); return true;
        case godot::Variant::FLOAT: *out = static_cast<double>(in); return true;
        case godot::Variant::STRING:
        case godot::Variant::STRING_NAME: *out = to_std(String(in)); return true;
        case godot::Variant::PACKED_FLOAT64_ARRAY:
        case godot::Variant::PACKED_FLOAT32_ARRAY:
        case godot::Variant::ARRAY: {
            const godot::Array a = in;
            std::vector<double> v;
            for (int64_t i = 0; i < a.size(); ++i) v.push_back(static_cast<double>(a[i]));
            *out = std::move(v);
            return true;
        }
        default:
            if (err != nullptr) *err = "unsupported value type";
            return false;
    }
}

godot::Dictionary stats_to_dict(const rg::VehicleStats& s) {
    godot::Dictionary d;
    d["ok"] = true;
    d["engine_name"] = from_std(s.engine_name);
    d["engine_kind"] = from_std(s.engine_kind);
    d["peak_torque_nm"] = s.peak_torque_nm;
    d["peak_torque_rpm"] = s.peak_torque_rpm;
    d["peak_power_kw"] = s.peak_power_kw;
    d["peak_power_rpm"] = s.peak_power_rpm;
    d["figures_declared"] = s.engine_figures_declared;
    d["mass_kg"] = s.mass_kg;
    d["layout"] = from_std(s.layout);
    d["driven_wheels"] = static_cast<int64_t>(s.driven_wheels);
    d["wheel_count"] = static_cast<int64_t>(s.wheel_count);
    d["driveline"] = from_std(s.driveline);
    d["gear_count"] = static_cast<int64_t>(s.gear_count);
    d["displacement_known"] = s.displacement_known;
    d["displacement_l"] = s.displacement_l;
    d["displacement_source"] = from_std(s.displacement_source);
    return d;
}

godot::Dictionary ok_reply() {
    godot::Dictionary d;
    d["ok"] = true;
    d["error"] = String();
    return d;
}

godot::Dictionary fail_reply(const std::string& err) {
    godot::Dictionary d;
    d["ok"] = false;
    d["error"] = from_std(err);
    return d;
}

} // namespace

RgGarage::~RgGarage() = default;

godot::Dictionary RgGarage::initialize(const String& repo_root, const String& user_dir, const String& work_root,
                                      const String& catalog_path) {
    dyno_.cancel();
    advisor_.reset();
    hints_.reset();
    hints_base_key_.clear();
    hint_candidates_.clear();
    advisor_error_.clear();
    garage_.reset();
    camera_.reset();
    rg::GarageConfig c;
    c.repo_root = to_std(repo_root);
    c.catalog_path = catalog_path.is_empty() ? c.repo_root + "/data/vehicles/catalog.json" : to_std(catalog_path);
    c.options_path = c.repo_root + "/data/vehicles/setup_options.json";
    c.set_path = c.repo_root + "/data/garage/garage_set.json";
    c.tyre_families_path = c.repo_root + "/data/tyres/families.json";
    c.user_dir = to_std(user_dir);
    c.work_root = to_std(work_root);
    work_root_ = c.work_root;
    std::string err;
    garage_ = rg::Garage::open(c, &err);
    if (garage_ == nullptr) return fail_reply(err);
    // The advisor is optional: a missing/bad data/garage/advisor.json only switches the advice off (reported by get_advice).
    std::string advisor_err;
    // The limit policy is data/garage/limit_policy.json (named by advisor.json); the player's optional layer is <user dir>/limit_policy.json.
    if (auto advisor_config = rg::load_advisor_config(c.repo_root + "/data/garage/advisor.json", &advisor_err, rg::user_limit_policy_path(c.user_dir)))
        advisor_ = std::make_unique<rg::LimitAdvisor>(std::move(*advisor_config));
    else
        advisor_error_ = advisor_err;
    // The electrified dyno's reference conditions (data/garage/dyno_reference.json): a bad file leaves combustion cars'
    // dyno as it is and gives electric/hybrid cars an error result naming the file.
    dyno_reference_.reset();
    std::string dyno_reference_err;
    if (auto reference = rg::load_dyno_reference(c.repo_root + "/data/garage/dyno_reference.json", &dyno_reference_err))
        dyno_reference_ = std::make_shared<const rg::DynoReference>(std::move(*reference));
    else
        godot::UtilityFunctions::push_warning(from_std("electric dyno off: " + dyno_reference_err));
    // Upgrade badges (data/garage/upgrade_badges.json) are optional too: a bad file shows no badges and is reported once.
    badge_config_ = {};
    std::string badge_err;
    if (auto badges = rg::load_upgrade_badge_config(c.repo_root + "/data/garage/upgrade_badges.json", &badge_err)) {
        badge_config_ = std::move(*badges);
        hints_ = std::make_unique<rg::UpgradeHints>(badge_config_);
    } else
        godot::UtilityFunctions::push_warning(from_std("upgrade badges off: " + badge_err));
    return ok_reply();
}

godot::Array RgGarage::get_vehicles() {
    godot::Array out;
    if (garage_ == nullptr) return out;
    for (const rg::CatalogEntry& e : garage_->catalog().entries) out.push_back(get_vehicle(from_std(e.id)));
    return out;
}

godot::Dictionary RgGarage::get_vehicle(const String& id) {
    godot::Dictionary d;
    if (garage_ == nullptr) return d;
    const rg::CatalogEntry* e = garage_->catalog().find(to_std(id));
    if (e == nullptr) return d;
    d["id"] = from_std(e->id);
    d["title"] = from_std(e->title);
    d["subtitle"] = from_std(e->subtitle);
    d["description"] = from_std(e->description);
    d["default"] = e->id == garage_->catalog().default_id;
    d["selected"] = e->id == garage_->selected_id();
    d["has_setup"] = garage_->has_saved_setup(e->id);
    d["model_path"] = from_std(e->model_path);
    d["sim_name"] = from_std(e->sim_name);
    d["engine_bay"] = from_std(e->engine_bay);
    // The paint a drive of this car shows: the saved setup on top of the preset's overlay (rg::Garage::browser_cars).
    std::string paint = e->default_paint;
    std::string rim = e->default_rim;
    if (const rg::BrowserCar* bc = garage_->browser().find(e->id)) {
        paint = bc->paint;
        rim = bc->rim;
    }
    d["paint"] = from_std(paint);
    d["rim"] = from_std(rim);
    d["body_type"] = from_std(e->body_type);
    d["manufacturer"] = from_std(e->manufacturer);
    d["preset_of"] = from_std(e->preset_of);
    std::string err;
    if (const auto s = garage_->stats(e->id, &err)) {
        d["stats"] = stats_to_dict(*s);
    } else {
        godot::Dictionary sd;
        sd["ok"] = false;
        sd["error"] = from_std(err);
        d["stats"] = sd;
    }
    return d;
}

String RgGarage::get_selected_id() const { return garage_ ? from_std(garage_->selected_id()) : String(); }

String RgGarage::get_last_driven_id() const { return garage_ ? from_std(garage_->last_driven_id()) : String(); }

godot::Dictionary RgGarage::remember_drive(const String& id) {
    if (!garage_) return fail_reply("garage not initialized");
    std::string err;
    if (!garage_->remember_drive(to_std(id), &err)) return fail_reply(err);
    return ok_reply();
}

godot::Dictionary RgGarage::select(const String& id) {
    if (garage_ == nullptr) return fail_reply("garage not initialised");
    std::string err;
    if (!garage_->select(to_std(id), &err)) return fail_reply(err);
    return ok_reply();
}

godot::Dictionary RgGarage::get_set() const {
    godot::Dictionary out;
    if (garage_ == nullptr) return out;
    const rg::GarageSetDesc& s = garage_->set();
    godot::Dictionary room;
    room["radius_m"] = s.room.radius_m;
    room["height_m"] = s.room.height_m;
    room["floor_colour"] = from_std(s.room.floor_colour);
    room["wall_colour"] = from_std(s.room.wall_colour);
    room["accent_colour"] = from_std(s.room.accent_colour);
    out["room"] = room;
    godot::Dictionary t;
    t["radius_m"] = s.turntable.radius_m;
    t["height_m"] = s.turntable.height_m;
    t["spin_deg_s"] = s.turntable.spin_deg_s;
    t["colour"] = from_std(s.turntable.colour);
    t["rim_colour"] = from_std(s.turntable.rim_colour);
    out["turntable"] = t;
    godot::Dictionary env;
    env["exposure"] = s.environment.exposure;
    env["ambient_energy"] = s.environment.ambient_energy;
    env["ambient_colour"] = from_std(s.environment.ambient_colour);
    env["reflection_energy"] = s.environment.reflection_energy;
    env["floor_reflectivity"] = s.environment.floor_reflectivity;
    out["environment"] = env;
    godot::Array lights;
    for (const rg::GarageLight& l : s.lights) {
        godot::Dictionary d;
        d["id"] = from_std(l.id);
        d["kind"] = from_std(l.kind);
        d["position"] = iso_to_godot(l.position);
        d["target"] = iso_to_godot(l.target);
        d["colour"] = from_std(l.colour);
        d["energy"] = l.energy;
        d["range_m"] = l.range_m;
        d["angle_deg"] = l.angle_deg;
        d["shadow"] = l.shadow;
        lights.push_back(d);
    }
    out["lights"] = lights;
    godot::Array boxes;
    for (const rg::GarageSoftbox& b : s.softboxes) {
        godot::Dictionary d;
        d["id"] = from_std(b.id);
        d["position"] = iso_to_godot(b.position);
        d["target"] = iso_to_godot(b.target);
        d["width_m"] = b.width_m;
        d["height_m"] = b.height_m;
        d["colour"] = from_std(b.colour);
        d["energy"] = b.energy;
        boxes.push_back(d);
    }
    out["softboxes"] = boxes;
    out["transition_s"] = s.transition_s;
    godot::Array areas;
    for (const rg::GarageAreaDef& a : s.areas) {
        godot::Dictionary d;
        d["id"] = from_std(a.id);
        d["label"] = from_std(a.label);
        d["spin"] = a.spin;
        areas.push_back(d);
    }
    out["areas"] = areas;
    return out;
}

// ---- configurator ------------------------------------------------------------

godot::Dictionary RgGarage::begin_edit(const String& id) {
    if (garage_ == nullptr) return fail_reply("garage not initialised");
    std::string err;
    if (!garage_->begin_edit(to_std(id), &err)) return fail_reply(err);
    refresh_dyno();
    return ok_reply();
}

String RgGarage::get_edit_id() const { return garage_ ? from_std(garage_->edit_id()) : String(); }

namespace {

godot::Dictionary entry_to_dictionary(const rg::NumberEntry& e) {
    godot::Dictionary d;
    d["multiplier"] = e.multiplier;
    d["unit"] = from_std(e.unit);
    d["decimals"] = static_cast<int64_t>(e.decimals);
    d["lo"] = e.lo;
    d["hi"] = e.hi;
    d["positional"] = e.positional;
    d["mapping"] = String(rg::to_string(e.mapping));
    return d;
}

const rg::OptionView* find_view(const rg::Garage* garage, const String& option_id) {
    if (garage == nullptr || !garage->editing()) return nullptr;
    const std::string id = to_std(option_id);
    for (const rg::OptionView& v : garage->model().options) {
        if (v.def.id == id) return &v;
    }
    return nullptr;
}

} // namespace

double RgGarage::option_entry_position(const String& option_id, int index, double value) const {
    const rg::OptionView* v = find_view(garage_.get(), option_id);
    return v != nullptr ? rg::entry_slider_position(rg::number_entry(*v, index), value) : 0.0;
}

double RgGarage::option_entry_value(const String& option_id, int index, double position) const {
    const rg::OptionView* v = find_view(garage_.get(), option_id);
    return v != nullptr ? rg::entry_value_at_position(rg::number_entry(*v, index), position) : 1.0;
}

String RgGarage::option_entry_text(const String& option_id, int index, double value) const {
    const rg::OptionView* v = find_view(garage_.get(), option_id);
    return v != nullptr ? from_std(rg::format_entry(rg::number_entry(*v, index), value)) : String();
}

godot::Dictionary RgGarage::option_entry_parse(const String& option_id, int index, double displayed) const {
    godot::Dictionary d;
    const rg::OptionView* v = find_view(garage_.get(), option_id);
    if (v == nullptr) {
        d["ok"] = false;
        d["value"] = 0.0;
        d["message"] = String("no such option");
        return d;
    }
    const rg::EntryConversion c = rg::entry_from_displayed(rg::number_entry(*v, index), displayed);
    d["ok"] = c.ok;
    d["value"] = c.value;
    d["message"] = from_std(c.message);
    return d;
}

godot::Array RgGarage::get_powertrain_engine_choices() const {
    godot::Array out;if(!garage_)return out;
    for(const auto& p:garage_->powertrain_engine_choices()) {
        godot::Dictionary d;d["id"]=from_std(p.id);d["label"]=from_std(p.label);d["image"]=from_std(p.image);d["size"]=from_std(p.detail);
        d["section"]=from_std(p.section);d["subtitle"]=from_std(p.subtitle);d["fits"]=p.fits;d["fit_reason"]=from_std(p.fit_reason);out.push_back(d);
    }return out;
}

godot::Array RgGarage::get_part_badges(const String& option_id, const String& part_id) const {
    godot::Array out;
    if (garage_ == nullptr || !garage_->editing()) return out;
    const std::string opt = to_std(option_id);
    const rg::OptionView* view = nullptr;
    for (const rg::OptionView& v : garage_->model().options) {
        if (v.def.id == opt) view = &v;
    }
    if (view == nullptr) return out;
    const rg::SetupValue cur = garage_->current_value(opt);
    const std::string* installed = std::get_if<std::string>(&cur);
    if (installed == nullptr) return out;
    for (const rg::UpgradeBadge& b : rg::option_part_badges(badge_config_, *view, *installed, to_std(part_id))) {
        godot::Dictionary d;
        d["quantity"] = static_cast<int64_t>(b.quantity);
        d["delta"] = b.delta;
        d["worse"] = b.worse;
        d["text"] = from_std(b.text);
        out.push_back(d);
    }
    return out;
}

// The base of the figures: the car, its current whole setup and the catalogs. Handed over only when it changed (an
// unchanged base must not cancel running work).
void RgGarage::ensure_hint_base(const rg::CatalogEntry& entry, const std::string& current_json) {
    const rg::SetupContext context = garage_->context_for(entry);
    const std::string base_key = entry.id + "#" + current_json + "#" +
                                 std::to_string(reinterpret_cast<std::uintptr_t>(context.engines.get())) + "#" +
                                 std::to_string(reinterpret_cast<std::uintptr_t>(context.gearboxes.get())) + "#" +
                                 std::to_string(reinterpret_cast<std::uintptr_t>(context.drivelines.get()));
    if (base_key != hints_base_key_) {
        hints_->set_base(rg::HintBase{entry, garage_->options(), context}, garage_->working());
        hints_base_key_ = base_key;
        hint_candidates_.clear();
    }
}

// The left specification pane (owner 2026-10-19): the car AS CONFIGURED NOW, unsaved edits included - mass, layout and gears
// from the working setup, peak power and torque from the same background figures the tile hints use (so a tile's hint and
// the pane move together), a pending flag until they are ready.
godot::String RgGarage::format_number(double value, int max_decimals) const { return from_std(rg::format_number(value, max_decimals)); }

godot::Dictionary RgGarage::get_working_spec() {
    godot::Dictionary out;
    out["ok"] = false;
    out["pending"] = false;
    if (garage_ == nullptr || !garage_->editing() || hints_ == nullptr) return out;
    const rg::CatalogEntry* entry = garage_->catalog().find(garage_->edit_id());
    if (entry == nullptr) return out;
    std::string err;
    if (const auto s = garage_->stats(entry->id, &err)) {
        out["ok"] = true;
        out["mass_kg"] = s->mass_kg;
        out["layout"] = from_std(s->layout);
        out["driveline"] = from_std(s->driveline);
        out["gear_count"] = static_cast<int64_t>(s->gear_count);
    } else {
        out["error"] = from_std(err);
        return out;
    }
    ensure_hint_base(*entry, rg::setup_to_json(garage_->working()));
    const rg::HintAnswer a = hints_->request_current({rg::UpgradeQuantity::Power, rg::UpgradeQuantity::Torque});
    out["pending"] = !a.pending.empty();
    if (!a.error.empty()) out["figure_error"] = from_std(a.error);
    if (const auto p = a.installed.find(rg::UpgradeQuantity::Power); p != a.installed.end()) out["power_kw"] = p->second;
    if (const auto t = a.installed.find(rg::UpgradeQuantity::Torque); t != a.installed.end()) out["torque_nm"] = t->second;
    return out;
}

godot::Dictionary RgGarage::get_hints(const String& option_id, const godot::Dictionary& edits) {
    godot::Dictionary out;
    godot::Array badges;
    out["badges"] = badges;
    out["pending"] = false;
    out["error"] = String();
    if (garage_ == nullptr || !garage_->editing() || hints_ == nullptr) return out;
    const std::string opt = to_std(option_id);
    const rg::OptionView* view = nullptr;
    for (const rg::OptionView& v : garage_->model().options) {
        if (v.def.id == opt) view = &v;
    }
    if (view == nullptr) return out;
    std::string category_key;
    const rg::UpgradeCategoryMetrics* category = rg::upgrade_category_for(badge_config_, opt, view->def.group, &category_key);
    if (category == nullptr) return out;

    std::vector<std::pair<std::string, rg::SetupValue>> list;
    const godot::Array names = edits.keys();
    std::string edit_key;
    for (int i = 0; i < names.size(); ++i) {
        rg::SetupValue v;
        std::string err;
        if (!variant_to_value(edits[names[i]], &v, &err)) {
            out["error"] = from_std(err);
            return out;
        }
        list.emplace_back(to_std(String(names[i])), std::move(v));
        edit_key += "|" + list.back().first + "=" + to_std(String(edits[names[i]]));
    }
    // The installed part has no hint at all (rule of the core): its click selects what the car has already.
    if (garage_->edits_installed(list)) return out;
    const rg::CatalogEntry* entry = garage_->catalog().find(garage_->edit_id());
    if (entry == nullptr) return out;
    const std::string current_json = rg::setup_to_json(garage_->working());
    ensure_hint_base(*entry, current_json);
    // The candidate: the click's edits replayed on a copy of the current setup (the working copy is kept).
    auto found = hint_candidates_.find(edit_key);
    if (found == hint_candidates_.end()) {
        std::string err;
        auto candidate = garage_->candidate_setup(list, &err);
        if (!candidate) {
            out["error"] = from_std(err);
            return out;
        }
        if (hint_candidates_.size() > 256) hint_candidates_.clear();
        found = hint_candidates_.emplace(edit_key, std::move(*candidate)).first;
    }
    if (rg::setup_to_json(found->second) == current_json) return out; // the installed part: nothing changes

    const rg::HintAnswer answer = hints_->request(found->second, category->metrics, category->nitrous_armed);
    out["error"] = from_std(answer.error);
    out["pending"] = !answer.pending.empty();
    for (const rg::UpgradeBadge& b : rg::upgrade_badges(badge_config_, category_key, answer.candidate, answer.installed, &answer.pending)) {
        godot::Dictionary d;
        d["quantity"] = static_cast<int64_t>(b.quantity);
        d["delta"] = b.delta;
        d["worse"] = b.worse;
        d["pending"] = b.pending;
        d["text"] = from_std(b.text);
        badges.push_back(d);
    }
    out["badges"] = badges;
    return out;
}

bool RgGarage::wait_for_hints(int timeout_ms) { return hints_ == nullptr || hints_->wait_idle(timeout_ms); }

void RgGarage::cancel_hints() {
    if (hints_) hints_->cancel();
}

godot::Dictionary RgGarage::get_hint_stats() const {
    godot::Dictionary d;
    if (hints_ == nullptr) return d;
    const rg::HintStats s = hints_->stats();
    d["jobs_started"] = s.jobs_started;
    d["jobs_finished"] = s.jobs_finished;
    d["jobs_cancelled"] = s.jobs_cancelled;
    d["figure_sets_computed"] = s.figure_sets_computed;
    d["cache_hits"] = s.cache_hits;
    d["last_job_seconds"] = s.last_job_seconds;
    return d;
}

godot::Array RgGarage::get_options() const {
    godot::Array out;
    if (garage_ == nullptr || !garage_->editing()) return out;
    for (const rg::OptionView& v : garage_->model().options) {
        godot::Dictionary d;
        d["id"] = from_std(v.def.id);
        d["label"] = from_std(v.def.label);
        d["group"] = from_std(v.def.group);
        d["area"] = from_std(v.def.area);
        d["help"] = from_std(v.def.help);
        d["unit"] = from_std(v.def.unit);
        d["kind"] = String(kind_name(v.def.kind));
        d["min"] = v.min;
        d["max"] = v.max;
        d["step"] = v.def.step;
        d["available"] = v.available;
        d["unavailable_reason"] = from_std(v.unavailable_reason);
        d["stock"] = value_to_variant(v.stock);
        const rg::SetupValue cur = garage_->current_value(v.def.id);
        d["value"] = value_to_variant(cur);
        d["modified"] = !rg::setup_values_equal(cur, v.stock);
        godot::PackedStringArray choices;
        for (const std::string& c : v.choices) choices.push_back(from_std(c));
        d["choices"] = choices;
        godot::Array parts;
        for (const auto& p : v.parts) {
            godot::Dictionary part;
            part["id"] = from_std(p.id);
            part["label"] = from_std(p.label);
            part["image"] = from_std(p.image);
            part["size"] = from_std(p.detail);
            part["section"] = from_std(p.section);
            part["subtitle"] = from_std(p.subtitle);
            part["fits"] = p.fits;
            part["fit_reason"] = from_std(p.fit_reason);
            parts.push_back(part);
        }
        d["parts"] = parts;
        d["hidden_reason"] = from_std(rg::hidden_parts_reason(v));
        godot::PackedStringArray coming_soon;
        for (const std::string& c : v.coming_soon) coming_soon.push_back(from_std(c));
        d["coming_soon"] = coming_soon;
        d["list_size"] = static_cast<int64_t>(v.list_size);
        godot::PackedFloat64Array nums;
        for (const double n : v.stock_numbers) nums.push_back(n);
        d["stock_numbers"] = nums;
        if (v.def.kind == rg::OptionKind::Scale || v.def.kind == rg::OptionKind::BrakeBias) d["entry"] = entry_to_dictionary(rg::number_entry(v));
        if (v.def.kind == rg::OptionKind::ScaleList) {
            godot::Array entries;
            for (int i = 0; i < v.list_size; ++i) entries.push_back(entry_to_dictionary(rg::number_entry(v, i)));
            d["entries"] = entries;
        }
        out.push_back(d);
    }
    return out;
}

godot::Dictionary RgGarage::edit_reply(const rg::EditResult& r) const {
    godot::Dictionary d;
    d["accepted"] = r.accepted;
    d["message"] = from_std(r.message);
    d["notice"] = from_std(r.notice);
    d["ok"] = r.validation.ok;
    d["validation_message"] = from_std(r.validation.message);
    d["dirty"] = garage_ != nullptr && garage_->dirty();
    return d;
}

godot::Dictionary RgGarage::set_option(const String& option_id, const godot::Variant& value) {
    if (garage_ == nullptr || !garage_->editing()) {
        godot::Dictionary d;
        d["accepted"] = false;
        d["message"] = String("no edit session");
        d["ok"] = false;
        d["validation_message"] = String();
        d["dirty"] = false;
        return d;
    }
    rg::SetupValue v;
    std::string err;
    if (!variant_to_value(value, &v, &err)) {
        rg::EditResult r;
        r.accepted = false;
        r.message = err;
        r.validation = garage_->validation();
        return edit_reply(r);
    }
    godot::Dictionary d = edit_reply(garage_->set_option(to_std(option_id), v));
    refresh_dyno();
    d["value"] = value_to_variant(garage_->current_value(to_std(option_id)));
    return d;
}

godot::Dictionary RgGarage::reset_option(const String& option_id) {
    godot::Dictionary d;
    if (garage_ == nullptr || !garage_->editing()) return d;
    garage_->reset_option(to_std(option_id));
    refresh_dyno();
    rg::EditResult r;
    r.accepted = true;
    r.validation = garage_->validation();
    d = edit_reply(r);
    d["value"] = value_to_variant(garage_->current_value(to_std(option_id)));
    return d;
}

godot::Dictionary RgGarage::reset_all() {
    godot::Dictionary d;
    if (garage_ == nullptr || !garage_->editing()) return d;
    garage_->reset_all();
    refresh_dyno();
    rg::EditResult r;
    r.accepted = true;
    r.validation = garage_->validation();
    return edit_reply(r);
}

bool RgGarage::is_dirty() const { return garage_ != nullptr && garage_->editing() && garage_->dirty(); }

godot::Dictionary RgGarage::get_validation() const {
    godot::Dictionary d;
    const bool editing = garage_ != nullptr && garage_->editing();
    d["ok"] = editing ? garage_->validation().ok : true;
    d["message"] = editing ? from_std(garage_->validation().message) : String();
    return d;
}

godot::Dictionary RgGarage::save() {
    if (garage_ == nullptr || !garage_->editing()) return fail_reply("no edit session");
    std::string err;
    if (!garage_->save(&err)) return fail_reply(err);
    return ok_reply();
}

void RgGarage::discard() {
    dyno_.cancel();
    if (advisor_) advisor_->cancel();
    if (hints_) hints_->cancel();
    if (garage_ != nullptr) garage_->discard();
}

godot::Dictionary RgGarage::get_working_colours() const {
    godot::Dictionary d;
    if (garage_ == nullptr || !garage_->editing()) return d;
    d["paint"] = from_std(garage_->working_paint());
    d["rim"] = from_std(garage_->working_rim());
    godot::PackedStringArray parts;
    for (const std::string& o : garage_->working_model_options()) parts.push_back(from_std(o));
    d["model_options"] = parts;
    godot::PackedStringArray hidden;
    for (const std::string& n : garage_->working_hidden_nodes()) hidden.push_back(from_std(n));
    d["hidden_nodes"] = hidden;
    return d;
}

// ---- drive hand-over ---------------------------------------------------------

godot::Dictionary RgGarage::prepare_drive(const String& id) {
    if (garage_ == nullptr) return fail_reply("garage not initialised");
    const rg::DriveSelection s = garage_->prepare_drive(to_std(id));
    godot::Dictionary d;
    d["ok"] = s.ok;
    d["error"] = from_std(s.error);
    d["warning"] = from_std(s.warning);
    d["vehicle_id"] = from_std(s.vehicle_id);
    d["sim_name"] = from_std(s.sim_name);
    d["vehicle_path"] = from_std(s.vehicle_path);
    d["model_path"] = from_std(s.model_path);
    d["paint"] = from_std(s.paint);
    d["rim"] = from_std(s.rim);
    godot::PackedStringArray model_options;
    for (const std::string& o : s.model_options) model_options.push_back(from_std(o));
    d["model_options"] = model_options;
    godot::PackedStringArray hidden_nodes;
    for (const std::string& n : s.hidden_nodes) hidden_nodes.push_back(from_std(n));
    d["hidden_nodes"] = hidden_nodes;
    d["engine_map_cache_dir"] = from_std(s.engine_map_cache_dir);
    d["turbo_map_extension_path"] = from_std(s.turbo_map_extension_path);
    d["damage_config_path"] = from_std(s.damage_config_path);
    d["damage_state_path"] = from_std(s.damage_state_path);
    d["modified"] = s.modified;
    {
        // Cabin insulation (rg/cabin_acoustics.h): dB louder than the reference saloon and the linear multipliers the wind and
        // tyre layers take (1.0 without the data file or on an error).
        godot::Dictionary cabin;
        cabin["wind_db"] = s.cabin.wind_db;
        cabin["tyre_db"] = s.cabin.tyre_db;
        cabin["wind_gain"] = s.cabin.wind_gain;
        cabin["tyre_gain"] = s.cabin.tyre_gain;
        cabin["shell"] = from_std(s.cabin_shell);
        cabin["error"] = from_std(s.cabin_error);
        d["cabin"] = cabin;
        // The radio's speaker character of this car; {} = no data (flat).
        godot::Dictionary speakers;
        if (s.speakers) {
            speakers["highpass_hz"] = s.speakers->highpass_hz;
            speakers["lowpass_hz"] = s.speakers->lowpass_hz;
            speakers["gain_db"] = s.speakers->gain_db;
            godot::PackedFloat32Array eq;
            for (double g : s.speakers->eq_db) eq.push_back(static_cast<float>(g));
            speakers["eq_db"] = eq;
            speakers["muted"] = s.speakers->muted;
        }
        d["speakers"] = speakers;
    }
    godot::Dictionary chassis;
    chassis["mass_kg"] = s.chassis.mass_kg;
    chassis["half_extents"] = godot::Vector3(static_cast<float>(s.chassis.half_extents[0]),
                                             static_cast<float>(s.chassis.half_extents[1]),
                                             static_cast<float>(s.chassis.half_extents[2]));
    chassis["z_m"] = s.chassis.spawn_z_m;
    if (!s.chassis.collision_path.empty()) chassis["collision"] = from_std(s.chassis.collision_path);
    d["chassis"] = chassis;
    d["assist_auto_clutch"] = s.assist_auto_clutch;
    d["assist_auto_blip"] = s.assist_auto_blip;
    d["assist_auto_shift"] = s.assist_auto_shift;
    d["manual_gearbox"] = s.manual_gearbox;
    d["engine_title"] = from_std(s.engine_title);
    godot::PackedStringArray lines;
    for (const std::string& l : s.swap_lines) lines.push_back(from_std(l));
    d["swap_lines"] = lines;
    return d;
}

// ---- damage ------------------------------------------------------------------

godot::Dictionary RgGarage::get_damage(const String& id) const {
    if (garage_ == nullptr || garage_->damage_config() == nullptr) return rg_godot::damage_view_to_dictionary(rg::DamageView{}, false);
    std::string err;
    const rg::DamageState state = garage_->damage_state(to_std(id), &err);
    godot::Dictionary d = rg_godot::damage_view_to_dictionary(rg::damage_view(*garage_->damage_config(), state), true);
    d["error"] = from_std(err);
    d["state_path"] = from_std(garage_->damage_state_path(to_std(id)));
    return d;
}

godot::Dictionary RgGarage::repair_damage(const String& id) {
    if (garage_ == nullptr) return fail_reply("garage not initialised");
    std::string err;
    godot::Dictionary d;
    d["ok"] = garage_->repair_damage(to_std(id), &err);
    d["error"] = from_std(err);
    return d;
}

godot::Dictionary RgGarage::get_swap_info() const {
    godot::Dictionary d;
    godot::PackedStringArray lines;
    d["mass_delta_kg"] = 0.0;
    d["engine_title"] = String();
    if (garage_ != nullptr && garage_->editing()) {
        for (const std::string& l : garage_->swap_lines()) lines.push_back(from_std(l));
        d["mass_delta_kg"] = garage_->chassis_mass_delta_kg();
        d["engine_title"] = from_std(garage_->model().engine_title);
    }
    d["lines"] = lines;
    return d;
}

namespace {
void flatten_parts(const rg::PartNode& n, int depth, godot::Array& out) {
    godot::Dictionary d;
    d["id"] = godot::String::utf8(n.id.c_str());
    d["label"] = godot::String::utf8(n.label.c_str());
    d["own_kg"] = n.own_kg;
    d["total_kg"] = n.total_kg();
    d["depth"] = depth;
    d["source"] = godot::String::utf8(n.source.c_str());
    out.push_back(d);
    for (const rg::PartNode& c : n.children) flatten_parts(c, depth + 1, out);
}
} // namespace

godot::Dictionary RgGarage::get_mass_breakdown(const String& id) const {
    godot::Dictionary d;
    d["ok"] = false;
    if (garage_ == nullptr) {
        d["error"] = String("garage not initialised");
        return d;
    }
    const std::string car = to_std(id);
    const rg::PartTree tree = garage_->part_tree(car);
    d["ok"] = tree.ok;
    d["error"] = from_std(tree.error);
    d["total_kg"] = tree.total_kg;
    d["chassis_kg"] = tree.chassis_kg;
    d["physics_carried_kg"] = tree.physics_carried_kg;
    d["layout"] = from_std(tree.layout);
    d["stock_layout"] = from_std(tree.stock_layout);
    const rg::CatalogEntry* entry = garage_->catalog().find(car);
    const rg::PartTree stock = garage_->stock_part_tree_of(car);
    d["stock_kg"] = stock.ok ? stock.total_kg : (entry != nullptr ? entry->chassis.mass_kg : 0.0);
    godot::Array groups;
    for (const rg::MassGroup& g : rg::mass_groups(tree)) {
        godot::Dictionary gd;
        gd["id"] = from_std(g.id);
        gd["label"] = from_std(g.label);
        gd["kg"] = g.kg;
        groups.push_back(gd);
    }
    d["groups"] = groups;
    godot::Array parts;
    if (tree.ok) flatten_parts(tree.root, 0, parts);
    d["parts"] = parts;
    return d;
}

godot::Dictionary RgGarage::get_bay_engine(const String& id) const {
    godot::Dictionary d;
    if (garage_ == nullptr) return d;
    const rg::CatalogEntry* car = garage_->catalog().find(to_std(id));
    const rg::EngineEntry* e = car != nullptr ? garage_->bay_engine(car->id) : nullptr;
    if (e == nullptr) return d;
    d["name"] = from_std(e->name);
    d["model_path"] = from_std(e->model_path);
    d["crank_axis"] = car->engine_bay_envelope ? String(car->engine_bay_envelope->crank_axis == 'y' ? "y" : "x") : String();
    const std::array<double, 3> mm = e->envelope_mm.value_or(std::array<double, 3>{0.0, 0.0, 0.0});
    d["envelope_mm"] = godot::Vector3(static_cast<float>(mm[0]), static_cast<float>(mm[1]), static_cast<float>(mm[2]));
    const rg::FitResult fit = rg::check_fit(*car, *e);
    d["fits"] = fit.allowed;
    godot::PackedStringArray reasons;
    for (const std::string& r : fit.reasons) reasons.push_back(from_std(r));
    d["fit_reasons"] = reasons;
    return d;
}

godot::Array RgGarage::get_engines() const {
    godot::Array out;
    if (garage_ == nullptr) return out;
    const rg::EngineStore& store = garage_->engines();
    for (const rg::EngineEntry& e : store.list()) {
        godot::Dictionary d;
        d["key"] = from_std(e.key);
        d["name"] = from_std(e.name);
        d["family"] = from_std(e.family);
        d["class"] = String(rg::to_string(e.cls));
        d["image"] = from_std(e.image);
        d["detail"] = from_std(e.detail);
        d["user"] = e.user;
        d["base_key"] = from_std(e.base_key);
        d["base_name"] = from_std(e.base_name);
        d["mass_kg"] = e.mass_kg;
        std::string err;
        godot::PackedStringArray fuels;
        if (const auto facts = rg::read_engine_facts(e.file, &err)) {
            d["idle_rpm"] = facts->idle_rpm;
            d["limiter_rpm"] = facts->limiter_rpm;
            for (const auto& f : facts->fuels) fuels.push_back(from_std(f.name));
        }
        d["fuels"] = fuels;
        const rg::EnginePeaks p = store.peaks(e);
        d["torque_nm"] = p.torque_nm;
        d["torque_rpm"] = p.torque_rpm;
        d["power_kw"] = p.power_kw;
        d["power_rpm"] = p.power_rpm;
        out.push_back(d);
    }
    return out;
}

godot::Dictionary RgGarage::create_user_engine(const String& base_key, const String& name, const String& patch_json) {
    if (garage_ == nullptr) return fail_reply("garage not initialised");
    std::string err;
    const auto key = garage_->create_user_engine(to_std(base_key), to_std(name), to_std(patch_json), &err);
    if (!key) return fail_reply(err);
    godot::Dictionary d = ok_reply();
    d["key"] = from_std(*key);
    return d;
}

godot::Dictionary RgGarage::update_user_engine(const String& key, const String& patch_json) {
    if (garage_ == nullptr) return fail_reply("garage not initialised");
    std::string err;
    if (!garage_->update_user_engine(to_std(key), to_std(patch_json), &err)) return fail_reply(err);
    return ok_reply();
}

godot::Dictionary RgGarage::rename_user_engine(const String& key, const String& name) {
    if (garage_ == nullptr) return fail_reply("garage not initialised");
    std::string err;
    if (!garage_->rename_user_engine(to_std(key), to_std(name), &err)) return fail_reply(err);
    return ok_reply();
}

godot::Dictionary RgGarage::remove_user_engine(const String& key) {
    if (garage_ == nullptr) return fail_reply("garage not initialised");
    std::string err;
    if (!garage_->remove_user_engine(to_std(key), &err)) return fail_reply(err);
    return ok_reply();
}

void RgGarage::cleanup() {
    dyno_.cancel();
    if (advisor_) advisor_->cancel();
    if (hints_) hints_->cancel();
    if (garage_ != nullptr) garage_->cleanup();
}

int RgGarage::get_work_file_count() const {
    if (work_root_.empty()) return 0;
    return static_cast<int>(rg::ScopedWorkDir::file_count(work_root_));
}

// ---- camera ------------------------------------------------------------------

godot::Dictionary RgGarage::setup_camera(const String& id, const godot::Vector3& model_min_iso,
                                         const godot::Vector3& model_max_iso, bool has_model_bounds) {
    if (garage_ == nullptr) return fail_reply("garage not initialised");
    rg::GVec3 lo{model_min_iso.x, model_min_iso.y, model_min_iso.z};
    rg::GVec3 hi{model_max_iso.x, model_max_iso.y, model_max_iso.z};
    std::string err;
    const auto subject = garage_->subject(to_std(id), has_model_bounds ? &lo : nullptr, has_model_bounds ? &hi : nullptr, &err);
    if (!subject) return fail_reply(err);
    if (camera_) {
        camera_->set_subject(*subject);
    } else {
        camera_.emplace(garage_->set(), *subject);
        camera_->go_to("overview", true);
    }
    return ok_reply();
}

bool RgGarage::camera_go_to(const String& area_id, bool instant) {
    return camera_ && camera_->go_to(to_std(area_id), instant);
}

void RgGarage::camera_update(double dt_s) {
    if (camera_) camera_->update(dt_s);
}

godot::Dictionary RgGarage::get_camera() const {
    godot::Dictionary d;
    if (!camera_) return d;
    const rg::GarageCameraPose p = camera_->pose();
    d["position"] = iso_to_godot(p.position);
    d["look_at"] = iso_to_godot(p.look_at);
    d["fov_deg"] = p.fov_deg;
    d["car_yaw_rad"] = camera_->car_yaw_deg() * 3.14159265358979323846 / 180.0;
    d["area"] = from_std(camera_->area());
    d["settled"] = camera_->settled();
    d["in_transition"] = camera_->in_transition();
    d["progress"] = camera_->progress();
    return d;
}

String RgGarage::get_area_for_option(const String& option_id) const {
    if (garage_ != nullptr)
        if (const rg::SetupOptionDef* def = garage_->options().find(to_std(option_id))) return from_std(def->area);
    return String("overview");
}

void RgGarage::refresh_dyno() {
    if(!garage_ || !garage_->editing() || !garage_->validation().ok) { dyno_.cancel(); if(advisor_) advisor_->cancel(); return; }
    const auto* entry=garage_->catalog().find(garage_->edit_id());
    if(!entry) return;
    if(advisor_) {
        // The advisor sees the WHOLE pending setup (colours and gearing matter as much as the engine): what a drive would load.
        const std::string advisor_key=garage_->edit_id()+"|"+rg::setup_to_json(garage_->working());
        advisor_->request({*entry,garage_->options(),garage_->context_for(*entry),garage_->working(),advisor_key});
    }
    const rg::VehicleSetup engine_setup=rg::dyno_setup(garage_->options(),*entry,garage_->working(),dyno_reference_.get());
    const std::string key=rg::setup_to_json(engine_setup);
    dyno_.request({*entry,garage_->options(),garage_->context_for(*entry),engine_setup,key,dyno_reference_});
}
godot::Dictionary RgGarage::get_advice() const {
    godot::Dictionary out;
    out["available"]=advisor_!=nullptr;
    if(!advisor_) { out["error"]=from_std(advisor_error_); return out; }
    const auto result=advisor_->result();
    out["busy"]=result.busy; out["progress"]=result.progress; out["stage"]=from_std(result.stage);
    out["error"]=from_std(result.error); out["revision"]=int64_t(result.revision);
    out["have_result"]=result.have_result; out["solving"]=result.solving; out["solve_progress"]=result.solve_progress;
    out["maps_seconds"]=result.maps_seconds; out["sweep_seconds"]=result.sweep_seconds;
    out["vehicle_id"]=from_std(result.vehicle_id);
    godot::Array items;
    for(const auto& item:result.items) {
        godot::Dictionary d;
        d["id"]=from_std(item.id); d["kind"]=from_std(item.kind_name);
        d["severity"]=int(item.severity); d["severity_name"]=from_std(rg::to_string(item.severity));
        d["title"]=from_std(item.title);
        godot::Array lines; std::string text=item.title;
        for(const auto& line:item.lines) { lines.push_back(from_std(line)); text+="\n"+line; }
        if(!item.suggestion.empty()) text+="\n"+item.suggestion;
        d["lines"]=lines; d["text"]=from_std(text); d["suggestion"]=from_std(item.suggestion);
        d["option_id"]=from_std(item.option_id);
        d["damage_part"]=from_std(item.damage_part); // the part a future damage model would break ("" = none)
        d["rpm_from"]=item.rpm_from; d["rpm_to"]=item.rpm_to;
        d["remedy_state"]=int(item.remedy_state); d["remedy_text"]=from_std(item.remedy_text);
        d["can_solve"]=item.can_solve;
        items.push_back(d);
    }
    out["items"]=items;
    return out;
}
void RgGarage::solve_advice(const String& item_id) {
    if(advisor_) advisor_->solve(to_std(item_id));
}
godot::Dictionary RgGarage::get_dyno() const {
    const auto result=dyno_.result();
    godot::Dictionary out;
    out["busy"]=result.busy; out["progress"]=result.progress;
    out["revision"]=int64_t(result.revision);
    out["vehicle_id"]=from_std(result.vehicle_id); out["error"]=from_std(result.error);
    const bool electrified=result.topology!=rg::DynoTopology::Combustion;
    const auto to_array=[&](const std::vector<rg::DynoPoint>& in) {
        godot::Array array;
        for(const auto& point:in) {
            godot::Dictionary p; p["rpm"]=point.rpm; p["torque_nm"]=point.torque_nm; p["power_kw"]=point.power_kw;
            p["turbo_simulation"]=point.turbo_simulation;
            p["compressor_sim_fraction"]=point.compressor_sim_fraction;
            p["turbine_sim_fraction"]=point.turbine_sim_fraction;
            p["turbo_fallback_fraction"]=point.turbo_fallback_fraction;
            if(electrified) {
                p["engine_rpm"]=point.engine_rpm; p["engine_torque_nm"]=point.engine_torque_nm; p["engine_power_kw"]=point.engine_power_kw;
                p["electric_torque_nm"]=point.electric_torque_nm; p["electric_power_kw"]=point.electric_power_kw;
                p["fuel_cell_power_kw"]=point.fuel_cell_power_kw; p["battery_power_kw"]=point.battery_power_kw;
                p["battery_limited"]=point.battery_limited; p["engine_running"]=point.engine_running; p["gear"]=point.gear;
                godot::Array motors;
                for(const auto& m:point.motors) {
                    godot::Dictionary md; md["rpm"]=m.rpm; md["torque_nm"]=m.torque_nm; md["power_kw"]=m.power_kw;
                    md["battery_limited"]=m.battery_limited; motors.push_back(md);
                }
                p["motors"]=motors;
            }
            array.push_back(p);
        }
        return array;
    };
    out["points"]=to_array(result.points);
    out["provisional_points"]=to_array(result.provisional_points);
    out["topology"]=from_std(rg::to_string(result.topology));
    out["axis"]=from_std(result.axis==rg::DynoAxis::EngineRpm ? "engine_rpm" : "motor_rpm");
    out["reference_gear"]=result.reference_gear;
    godot::Array labels; for(const auto& label:result.motor_labels) labels.push_back(from_std(label));
    out["motor_labels"]=labels;
    out["caption"]=from_std(result.caption);
    out["unsupported_reason"]=from_std(result.unsupported_reason);
    return out;
}

void RgGarage::_bind_methods() {
    using godot::ClassDB;
    ClassDB::bind_method(D_METHOD("initialize", "repo_root", "user_dir", "work_root", "catalog_path"), &RgGarage::initialize, DEFVAL(String()));
    bind_browser_methods();
    ClassDB::bind_method(D_METHOD("get_dyno"), &RgGarage::get_dyno);
    ClassDB::bind_method(D_METHOD("get_working_spec"), &RgGarage::get_working_spec);
    ClassDB::bind_method(D_METHOD("format_number", "value", "max_decimals"), &RgGarage::format_number);
    ClassDB::bind_method(D_METHOD("get_advice"), &RgGarage::get_advice);
    ClassDB::bind_method(D_METHOD("solve_advice", "item_id"), &RgGarage::solve_advice);
    ClassDB::bind_method(D_METHOD("is_ready"), &RgGarage::is_ready);
    ClassDB::bind_method(D_METHOD("get_vehicles"), &RgGarage::get_vehicles);
    ClassDB::bind_method(D_METHOD("get_vehicle", "id"), &RgGarage::get_vehicle);
    ClassDB::bind_method(D_METHOD("get_selected_id"), &RgGarage::get_selected_id);
    ClassDB::bind_method(D_METHOD("get_last_driven_id"), &RgGarage::get_last_driven_id);
    ClassDB::bind_method(D_METHOD("remember_drive", "id"), &RgGarage::remember_drive);
    ClassDB::bind_method(D_METHOD("select", "id"), &RgGarage::select);
    ClassDB::bind_method(D_METHOD("get_set"), &RgGarage::get_set);
    ClassDB::bind_method(D_METHOD("begin_edit", "id"), &RgGarage::begin_edit);
    ClassDB::bind_method(D_METHOD("get_edit_id"), &RgGarage::get_edit_id);
    ClassDB::bind_method(D_METHOD("get_options"), &RgGarage::get_options);
    ClassDB::bind_method(D_METHOD("get_part_badges", "option_id", "part_id"), &RgGarage::get_part_badges);
    ClassDB::bind_method(D_METHOD("get_hints", "option_id", "edits"), &RgGarage::get_hints);
    ClassDB::bind_method(D_METHOD("wait_for_hints", "timeout_ms"), &RgGarage::wait_for_hints);
    ClassDB::bind_method(D_METHOD("cancel_hints"), &RgGarage::cancel_hints);
    ClassDB::bind_method(D_METHOD("get_hint_stats"), &RgGarage::get_hint_stats);
    ClassDB::bind_method(D_METHOD("get_powertrain_engine_choices"), &RgGarage::get_powertrain_engine_choices);
    ClassDB::bind_method(D_METHOD("option_entry_position", "option_id", "index", "value"), &RgGarage::option_entry_position);
    ClassDB::bind_method(D_METHOD("option_entry_value", "option_id", "index", "position"), &RgGarage::option_entry_value);
    ClassDB::bind_method(D_METHOD("option_entry_text", "option_id", "index", "value"), &RgGarage::option_entry_text);
    ClassDB::bind_method(D_METHOD("option_entry_parse", "option_id", "index", "displayed"), &RgGarage::option_entry_parse);
    ClassDB::bind_method(D_METHOD("set_option", "option_id", "value"), &RgGarage::set_option);
    ClassDB::bind_method(D_METHOD("reset_option", "option_id"), &RgGarage::reset_option);
    ClassDB::bind_method(D_METHOD("reset_all"), &RgGarage::reset_all);
    ClassDB::bind_method(D_METHOD("is_dirty"), &RgGarage::is_dirty);
    ClassDB::bind_method(D_METHOD("get_validation"), &RgGarage::get_validation);
    ClassDB::bind_method(D_METHOD("get_swap_info"), &RgGarage::get_swap_info);
    ClassDB::bind_method(D_METHOD("get_mass_breakdown", "id"), &RgGarage::get_mass_breakdown);
    ClassDB::bind_method(D_METHOD("get_engines"), &RgGarage::get_engines);
    ClassDB::bind_method(D_METHOD("get_bay_engine", "id"), &RgGarage::get_bay_engine);
    ClassDB::bind_method(D_METHOD("create_user_engine", "base_key", "name", "patch_json"), &RgGarage::create_user_engine);
    ClassDB::bind_method(D_METHOD("update_user_engine", "key", "patch_json"), &RgGarage::update_user_engine);
    ClassDB::bind_method(D_METHOD("rename_user_engine", "key", "name"), &RgGarage::rename_user_engine);
    ClassDB::bind_method(D_METHOD("remove_user_engine", "key"), &RgGarage::remove_user_engine);
    ClassDB::bind_method(D_METHOD("save"), &RgGarage::save);
    ClassDB::bind_method(D_METHOD("discard"), &RgGarage::discard);
    ClassDB::bind_method(D_METHOD("get_working_colours"), &RgGarage::get_working_colours);
    ClassDB::bind_method(D_METHOD("prepare_drive", "id"), &RgGarage::prepare_drive);
    ClassDB::bind_method(D_METHOD("get_damage", "id"), &RgGarage::get_damage);
    ClassDB::bind_method(D_METHOD("repair_damage", "id"), &RgGarage::repair_damage);
    ClassDB::bind_method(D_METHOD("cleanup"), &RgGarage::cleanup);
    ClassDB::bind_method(D_METHOD("get_work_file_count"), &RgGarage::get_work_file_count);
    ClassDB::bind_method(D_METHOD("setup_camera", "id", "model_min_iso", "model_max_iso", "has_model_bounds"), &RgGarage::setup_camera);
    ClassDB::bind_method(D_METHOD("camera_go_to", "area_id", "instant"), &RgGarage::camera_go_to);
    ClassDB::bind_method(D_METHOD("camera_update", "dt_s"), &RgGarage::camera_update);
    ClassDB::bind_method(D_METHOD("get_camera"), &RgGarage::get_camera);
    ClassDB::bind_method(D_METHOD("get_area_for_option", "option_id"), &RgGarage::get_area_for_option);
}

} // namespace rg_godot
