// test_vehicle_display.cpp - rg/vehicle_display.h: the display file loader, the page model (menu, pages, scroll,
// touch), stats rows from live values, maintenance notices, the ray-to-screen touch point.
//
// Recorded sabotages (core/src/vehicle_display.cpp, each seen to fail, then reverted; run 2026-12-13):
//   VD-S1 input(): PreviousPage steps +1 like NextPage            -> D3 fails ("previous from the first page wraps to the last": power -> temps instead of service)
//   VD-S2 page_rows(): the section "when" test removed            -> D4 fails (total_rows 6 expected without a kit) and D6 (the page no longer shrinks)
//   VD-S3 value_row(): offset not added                           -> D5 fails (charge air shows 300 instead of 27)
//   VD-S4 touch(): tab test uses the first tab's rect for all     -> D7 fails (touch on the third tab leaves the page at power)
//   VD-S5 page_rows(): notices not sorted by severity             -> D8 fails (first row is "Radiator", not the seized "Pistons")
//   VD-S6 display_ray_uv(): v taken along the u edge              -> D10 fails (v 0.25 expected, got 0.75)
//   VD-S7 parse_row(): the exactly-one-of value/text test removed -> D2 fails (a row with both loads)
#include "rg/vehicle_display.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <string>

namespace {

using Catch::Approx;
const std::string kRepo = RG_SOURCE_DIR;

rg::VehicleDisplayConfig shipped() {
    std::string err;
    auto c = rg::load_vehicle_display(kRepo + "/data/displays/car_hyper_b.json", &err);
    INFO(err);
    REQUIRE(c.has_value());
    return *c;
}

rg::DisplayValues car_values(bool nitrous) {
    rg::DisplayValues v;
    v.set("powertrain.drive_power_kw", 512.4);
    v.set("powertrain.rpm", 6500.0);
    v.set("powertrain.boost_bar", 1.234);
    v.set("powertrain.fuel_flow_g_s", 41.26);
    v.set("powertrain.fuel_mass_kg", 2.5);
    v.set("nitrous.present", nitrous ? 1.0 : 0.0);
    if (nitrous) {
        v.set_text("nitrous.state", "ARMED");
        v.set("nitrous.bottle_kg", 4.5);
        v.set("nitrous.bottle_bar", 62.0);
        v.set("nitrous.flow_g_s", 0.0);
        v.set("nitrous.charge_temperature_k", 300.15);
    }
    return v;
}

const rg::DisplayRowView* row(const rg::DisplayView& view, const std::string& label) {
    for (const auto& r : view.rows)
        if (r.label == label) return &r;
    return nullptr;
}

std::string wrap(const std::string& pages_and_rest) {
    return R"({"format":"rg.vehicle_display/1","displays":[{"id":"a","node":"n","content":"pages","size_px":[512,256],
      "touch":true,"layout":{"menu_height":0.2,"rows":4,"scroll_width":0.1},)" + pages_and_rest + "}]}";
}
std::string one_row(const std::string& row_json) {
    return wrap(R"("start_page":"p","pages":[{"id":"p","title":"P","kind":"stats","sections":[{"rows":[)" + row_json +
                "]}]}]");
}
std::string error_of(const std::string& text) {
    std::string err;
    const auto c = rg::parse_vehicle_display(text, &err);
    CHECK_FALSE(c.has_value());
    return err;
}

} // namespace

TEST_CASE("D1 the shipped Hypercar B display file loads: a cluster screen and a paged centre screen", "[vehicle_display]") {
    const rg::VehicleDisplayConfig c = shipped();
    REQUIRE(c.displays.size() == 2);
    const rg::DisplayDef* cluster = c.find("cluster");
    const rg::DisplayDef* centre = c.find("centre");
    REQUIRE(cluster != nullptr);
    REQUIRE(centre != nullptr);
    CHECK(cluster->content == rg::DisplayContent::Cluster);
    CHECK(cluster->node == "instrument_cluster_display");
    CHECK(centre->content == rg::DisplayContent::Pages);
    CHECK(centre->node == "infotainment_display");
    CHECK(centre->touch);
    // The quads are 0.28 x 0.058 m and 0.28 x 0.117 m: the pixel sizes keep the aspect within 2 %.
    CHECK(double(cluster->width_px) / cluster->height_px == Approx(0.28 / 0.058).epsilon(0.02));
    CHECK(double(centre->width_px) / centre->height_px == Approx(0.28 / 0.117).epsilon(0.02));
    REQUIRE(centre->pages.size() == 4);
    CHECK(centre->pages[0].id == "power");
    CHECK(centre->pages[3].kind == rg::DisplayPageKind::Maintenance);
    CHECK(centre->start_page == "power");
}

TEST_CASE("D2 the loader refuses a broken file with words", "[vehicle_display]") {
    CHECK(error_of("[]").find("JSON object") != std::string::npos);
    CHECK(error_of(R"({"format":"rg.vehicle_display/2","displays":[]})").find("rg.vehicle_display/1") != std::string::npos);
    CHECK(error_of(wrap(R"("start_page":"x","pages":[{"id":"p","title":"P","kind":"maintenance","empty_text":"-"}])"))
              .find("start_page \"x\"") != std::string::npos);
    CHECK(error_of(wrap(R"("start_page":"p","pages":[{"id":"p","title":"P","kind":"radio"}])")).find("unknown kind \"radio\"") !=
          std::string::npos);
    CHECK(error_of(wrap(R"("start_page":"p","pages":[{"id":"p","title":"P","kind":"maintenance","empty_text":"-"},
                                                    {"id":"p","title":"Q","kind":"maintenance","empty_text":"-"}])"))
              .find("used twice") != std::string::npos);
    CHECK(error_of(one_row(R"({"label":"L","value":"a.b","text":"a.c"})")).find("exactly one of") != std::string::npos);
    CHECK(error_of(one_row(R"({"label":"L"})")).find("exactly one of") != std::string::npos);
    CHECK(error_of(one_row(R"({"label":"L","value":"a.b","colour":"red"})")).find("unknown key \"colour\"") != std::string::npos);
    CHECK(error_of(one_row(R"({"label":"L","value":"a.b","bar":[5,5]})")).find("min < max") != std::string::npos);
    CHECK(error_of(one_row(R"({"label":"L","value":"a.b","decimals":9})")).find("0 to 8") != std::string::npos);
    CHECK(error_of(one_row(R"({"label":"L","text":"a.b","unit":"kW"})")).find("needs a \"value\" row") != std::string::npos);
    CHECK(error_of(one_row(R"({"label":"L","value":"a.b","scale":0})")).find("must not be 0") != std::string::npos);
    // The good version of the same file loads.
    std::string err;
    CHECK(rg::parse_vehicle_display(one_row(R"({"label":"L","value":"a.b","bar":[0,5]})"), &err).has_value());
    // Two displays on one node, an unknown content.
    CHECK(error_of(R"({"format":"rg.vehicle_display/1","displays":[
        {"id":"a","node":"n","content":"cluster","size_px":[512,256]},{"id":"b","node":"n","content":"cluster","size_px":[512,256]}]})")
              .find("two displays") != std::string::npos);
    CHECK(error_of(R"({"format":"rg.vehicle_display/1","displays":[{"id":"a","node":"n","content":"tv","size_px":[512,256]}]})")
              .find("unknown content") != std::string::npos);
}

TEST_CASE("D3 next / previous page wrap, back returns to the start page", "[vehicle_display]") {
    rg::DisplayModel m(*shipped().find("centre"));
    CHECK(m.page_id() == "power");
    CHECK(m.input(rg::DisplayInput::PreviousPage)); // previous from the first page wraps to the last
    CHECK(m.page_id() == "service");
    CHECK(m.input(rg::DisplayInput::NextPage));
    CHECK(m.page_id() == "power");
    CHECK(m.input(rg::DisplayInput::NextPage));
    CHECK(m.page_id() == "temps");
    const std::uint64_t before = m.revision();
    CHECK(m.input(rg::DisplayInput::Back));
    CHECK(m.page_id() == "power");
    CHECK(m.revision() > before);
    CHECK_FALSE(m.input(rg::DisplayInput::Back)); // already there, at the top
    // The action ids map both ways.
    CHECK(rg::display_input_action(rg::DisplayInput::NextPage) == "display_next");
    CHECK(rg::display_input_from_action("display_back") == rg::DisplayInput::Back);
    CHECK_FALSE(rg::display_input_from_action("horn").has_value());
}

TEST_CASE("D4 the stats page: tabs across the top, sections, a section hidden while its 'when' value is zero", "[vehicle_display]") {
    rg::DisplayModel m(*shipped().find("centre"));
    const rg::DisplayView& without = m.update(car_values(false), {});
    REQUIRE(without.tabs.size() == 4);
    CHECK(without.tabs[0].active);
    CHECK(without.tabs[1].title == "Temps");
    CHECK(without.tabs[2].rect.x == Approx(0.5));
    CHECK(without.tabs[2].rect.w == Approx(0.25));
    CHECK(without.tabs[2].rect.h == Approx(0.17));
    CHECK(without.total_rows == 6); // "Engine" header + 5 rows; no Nitrous section
    CHECK(without.rows.size() == 6);
    CHECK_FALSE(without.can_scroll_down);
    CHECK(without.rows[0].kind == rg::DisplayRowKind::Section);
    CHECK(without.rows[0].label == "Engine");
    CHECK(row(without, "Nitrous") == nullptr);
    // Rows fill the area below the menu.
    CHECK(without.rows[0].rect.y == Approx(0.17));
    CHECK(without.rows[5].rect.y + without.rows[5].rect.h == Approx(1.0));
    CHECK(without.rows[0].rect.w == Approx(1.0));

    const rg::DisplayView& with = m.update(car_values(true), {});
    CHECK(with.total_rows == 12); // + "Nitrous" header + 5 rows
    CHECK(with.rows.size() == 6);
    CHECK(with.can_scroll_down);
    CHECK_FALSE(with.can_scroll_up);
    CHECK(with.rows[0].rect.w == Approx(0.91)); // the scroll strip takes the right 9 %
    CHECK(with.scroll_down.x == Approx(0.91));
}

TEST_CASE("D5 a value row: scale, offset, decimals, bar and limits", "[vehicle_display]") {
    rg::DisplayModel m(*shipped().find("centre"));
    const rg::DisplayView& top = m.update(car_values(true), {});
    const rg::DisplayRowView* power = row(top, "Power");
    REQUIRE(power != nullptr);
    CHECK(power->text == "512");
    CHECK(power->unit == "kW");
    CHECK(power->bar == Approx(0.5124));
    CHECK(power->severity == rg::DisplaySeverity::Normal);
    CHECK(row(top, "Boost")->text == "1.23");
    CHECK(row(top, "Fuel flow")->text == "41.3");
    const rg::DisplayRowView* fuel = row(top, "Fuel");
    CHECK(fuel->text == "2.5");
    CHECK(fuel->severity == rg::DisplaySeverity::Critical); // 2.5 kg <= critical_below 3
    CHECK(fuel->bar < 0.0);

    CHECK(m.input(rg::DisplayInput::Select)); // one screenful down
    const rg::DisplayView& low = m.update(car_values(true), {});
    CHECK(low.first_row == 6);
    CHECK(low.can_scroll_up);
    CHECK_FALSE(low.can_scroll_down);
    CHECK(row(low, "State")->text == "ARMED");
    CHECK(row(low, "State")->unit.empty());
    CHECK(row(low, "Charge air")->text == "27"); // 300.15 K - 273.15
    CHECK(row(low, "Bottle")->severity == rg::DisplaySeverity::Normal);
    CHECK(m.input(rg::DisplayInput::Select)); // at the end: wraps to the top
    CHECK(m.update(car_values(true), {}).first_row == 0);

    // A value the car does not publish shows "-", with no unit and no bar.
    rg::DisplayValues none;
    const rg::DisplayView& empty = m.update(none, {});
    CHECK(row(empty, "Power")->text == "-");
    CHECK(row(empty, "Power")->unit.empty());
    CHECK(row(empty, "Power")->bar < 0.0);
}

TEST_CASE("D6 the scroll position follows a page that shrinks, and back scrolls up first", "[vehicle_display]") {
    rg::DisplayModel m(*shipped().find("centre"));
    m.update(car_values(true), {});
    REQUIRE(m.input(rg::DisplayInput::Select));
    CHECK(m.update(car_values(true), {}).first_row == 6);
    CHECK(m.update(car_values(false), {}).first_row == 0); // the kit's rows went away
    m.update(car_values(true), {});
    REQUIRE(m.input(rg::DisplayInput::Select));
    m.update(car_values(true), {});
    CHECK(m.input(rg::DisplayInput::Back));
    CHECK(m.page_id() == "power");
    CHECK(m.update(car_values(true), {}).first_row == 0);
    // A page that fits does not scroll.
    m.update(car_values(false), {});
    CHECK_FALSE(m.input(rg::DisplayInput::Select));
}

TEST_CASE("D7 a touch selects the tab under it and works the scroll buttons", "[vehicle_display]") {
    rg::DisplayModel m(*shipped().find("centre"));
    m.update(car_values(true), {});
    CHECK(m.touch(0.60, 0.08)); // third tab
    CHECK(m.page_id() == "tyres");
    CHECK_FALSE(m.touch(0.60, 0.08)); // already there
    m.update(car_values(true), {});
    CHECK_FALSE(m.touch(0.5, 0.6)); // a row: nothing to do
    CHECK(m.touch(0.01, 0.01));     // first tab
    CHECK(m.page_id() == "power");
    m.update(car_values(true), {});
    CHECK_FALSE(m.touch(0.95, 0.3)); // scroll up at the top
    CHECK(m.touch(0.95, 0.9));       // scroll down: half a screen
    CHECK(m.update(car_values(true), {}).first_row == 3);
    CHECK(m.touch(0.95, 0.3));
    CHECK(m.update(car_values(true), {}).first_row == 0);
    // A screen without touch ignores it.
    rg::DisplayDef hard = *shipped().find("centre");
    hard.touch = false;
    rg::DisplayModel n(hard);
    n.update(car_values(true), {});
    CHECK_FALSE(n.touch(0.60, 0.08));
    CHECK(n.page_id() == "power");
}

TEST_CASE("D8 the maintenance page lists notices worst first and marks its tab", "[vehicle_display]") {
    std::vector<rg::DamagePartView> parts(3);
    parts[0].id = "radiator";
    parts[0].label = "Radiator";
    parts[0].health = 1.0;
    parts[1].id = "head_gasket";
    parts[1].label = "Head gasket";
    parts[1].health = 0.42;
    parts[1].damaged = true;
    parts[2].id = "pistons";
    parts[2].label = "Pistons";
    parts[2].health = 0.0;
    parts[2].damaged = true;
    parts[2].seized = true;
    const std::vector<rg::DisplayNotice> notices = rg::damage_notices(parts);
    REQUIRE(notices.size() == 3);
    CHECK(notices[0].severity == rg::DisplaySeverity::Normal);
    CHECK(notices[0].text == "100 %");
    CHECK(notices[1].severity == rg::DisplaySeverity::Warning); // damaged and below half
    CHECK(notices[1].text == "42 %");
    CHECK(notices[1].fraction == Approx(0.42));
    CHECK(notices[2].severity == rg::DisplaySeverity::Critical);
    CHECK(notices[2].text == "Seized");
    parts[1].health = 0.8;
    CHECK(rg::damage_notices(parts)[1].severity == rg::DisplaySeverity::Advice);

    rg::DisplayModel m(*shipped().find("centre"));
    REQUIRE(m.set_page("service"));
    const rg::DisplayView& view = m.update({}, notices);
    CHECK(view.kind == rg::DisplayPageKind::Maintenance);
    REQUIRE(view.rows.size() == 3);
    CHECK(view.rows[0].label == "Pistons");
    CHECK(view.rows[0].kind == rg::DisplayRowKind::Notice);
    CHECK(view.rows[1].label == "Head gasket");
    CHECK(view.rows[1].bar == Approx(0.42));
    CHECK(view.rows[2].label == "Radiator");
    CHECK(view.tabs[3].badge == rg::DisplaySeverity::Critical);
    CHECK(view.tabs[0].badge == rg::DisplaySeverity::Normal); // only the maintenance tab carries it
    // The badge shows on the tab from any page.
    m.set_page("power");
    CHECK(m.update(car_values(false), notices).tabs[3].badge == rg::DisplaySeverity::Critical);
}

TEST_CASE("D9 a maintenance page without notices shows its empty text", "[vehicle_display]") {
    rg::DisplayModel m(*shipped().find("centre"));
    m.set_page("service");
    const rg::DisplayView& view = m.update({}, {});
    REQUIRE(view.rows.size() == 1);
    CHECK(view.rows[0].kind == rg::DisplayRowKind::Empty);
    CHECK(view.rows[0].label == "No service data for this car");
    CHECK(view.tabs[3].badge == rg::DisplaySeverity::Normal);
}

TEST_CASE("D10 a ray meets the screen rectangle at the right fractions", "[vehicle_display]") {
    // A screen 0.28 wide and 0.117 high, tilted back 30 degrees about its top edge direction (x).
    const double tl[3] = {0.14, 1.0, 0.5};
    const double tr[3] = {-0.14, 1.0, 0.5};
    const double bl[3] = {0.14, 1.0 - 0.117 * 0.8660254, 0.5 - 0.117 * 0.5};
    const double eye[3] = {0.0, 1.0, 0.0};
    // Aim at the point u 0.75, v 0.25 of the screen.
    double target[3], dir[3];
    for (int i = 0; i < 3; ++i) {
        target[i] = tl[i] + 0.75 * (tr[i] - tl[i]) + 0.25 * (bl[i] - tl[i]);
        dir[i] = (target[i] - eye[i]) * 3.0; // not unit length
    }
    const auto hit = rg::display_ray_uv(eye, dir, tl, tr, bl);
    REQUIRE(hit.has_value());
    CHECK(hit->u == Approx(0.75));
    CHECK(hit->v == Approx(0.25));
    CHECK(hit->distance == Approx(1.0 / 3.0));
    // Beside the screen, behind the eye, parallel to it.
    const double off[3] = {dir[0] + 1.0, dir[1], dir[2]};
    CHECK_FALSE(rg::display_ray_uv(eye, off, tl, tr, bl).has_value());
    const double back[3] = {-dir[0], -dir[1], -dir[2]};
    CHECK_FALSE(rg::display_ray_uv(eye, back, tl, tr, bl).has_value());
    const double along[3] = {1.0, 0.0, 0.0};
    CHECK_FALSE(rg::display_ray_uv(eye, along, tl, tr, bl).has_value());
}
