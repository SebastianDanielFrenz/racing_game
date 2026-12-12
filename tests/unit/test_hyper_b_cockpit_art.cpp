// Hypercar B cockpit against the car art (RACE-19): the layout's lit markers are boxes laid over surfaces the model
// draws, so a model change can bury them without any GDScript check noticing. This reads the glb's triangles.
// Sabotage recorded: the layout before the hand-modelled cabin (P R N D markers at y -0.024, TC and NORMAL lamps at
// z 0.37) fails both cases below.
#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using nlohmann::json;
struct Point { double x, y, z; }; // ISO: x forward, y left, z up
struct Triangle { std::string material; std::array<Point, 3> v; };

std::string read(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    REQUIRE(f.good());
    return std::string(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
}

template <class T> T at(const std::string& b, std::size_t offset) {
    T v;
    if (offset + sizeof(T) > b.size()) throw std::runtime_error("car_hyper_b.glb: offset past the end");
    std::memcpy(&v, b.data() + offset, sizeof(T));
    return v;
}

// Every triangle of the car model. The art's nodes carry translations only (rig rest pose: identity rotations).
std::vector<Triangle> car_triangles() {
    const std::string b = read(std::string(RG_SOURCE_DIR) + "/external/physics_sim/data/models/car_hyper_b/car_hyper_b.glb");
    const auto length = at<std::uint32_t>(b, 12);
    const json doc = json::parse(b.substr(20, length));
    const std::size_t bin = 20 + length + 8;
    const json& nodes = doc.at("nodes");
    std::vector<int> parent(nodes.size(), -1);
    for (std::size_t i = 0; i < nodes.size(); ++i)
        for (const auto& child : nodes[i].value("children", json::array())) parent[child.get<std::size_t>()] = static_cast<int>(i);

    std::vector<Triangle> out;
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        if (!nodes[i].contains("mesh")) continue;
        double t[3] = {0, 0, 0};
        for (int n = static_cast<int>(i); n >= 0; n = parent[static_cast<std::size_t>(n)]) {
            const json& node = nodes[static_cast<std::size_t>(n)];
            REQUIRE_FALSE(node.contains("rotation"));
            const json offset = node.value("translation", json::array({0.0, 0.0, 0.0}));
            for (int k = 0; k < 3; ++k) t[k] += offset[static_cast<std::size_t>(k)].get<double>();
        }
        for (const auto& primitive : doc.at("meshes").at(nodes[i].at("mesh").get<std::size_t>()).at("primitives")) {
            const json& positions = doc.at("accessors").at(primitive.at("attributes").at("POSITION").get<std::size_t>());
            const json& view = doc.at("bufferViews").at(positions.at("bufferView").get<std::size_t>());
            const std::size_t stride = view.value("byteStride", 12);
            const std::size_t base = bin + view.value("byteOffset", std::size_t{0}) + positions.value("byteOffset", std::size_t{0});
            const json& indices = doc.at("accessors").at(primitive.at("indices").get<std::size_t>());
            const json& index_view = doc.at("bufferViews").at(indices.at("bufferView").get<std::size_t>());
            const int type = indices.at("componentType").get<int>();
            const std::size_t width = type == 5125 ? 4 : (type == 5123 ? 2 : 1);
            const std::size_t first = bin + index_view.value("byteOffset", std::size_t{0}) + indices.value("byteOffset", std::size_t{0});
            const std::string material = doc.at("materials").at(primitive.at("material").get<std::size_t>()).at("name");
            const auto count = indices.at("count").get<std::size_t>();
            for (std::size_t k = 0; k + 2 < count; k += 3) {
                Triangle tri{material, {}};
                for (std::size_t c = 0; c < 3; ++c) {
                    const std::size_t o = first + (k + c) * width;
                    const std::size_t vertex = width == 4 ? at<std::uint32_t>(b, o) : (width == 2 ? at<std::uint16_t>(b, o) : at<std::uint8_t>(b, o));
                    const std::size_t p = base + vertex * stride;
                    const double gx = at<float>(b, p) + t[0], gy = at<float>(b, p + 4) + t[1], gz = at<float>(b, p + 8) + t[2];
                    tri.v[c] = Point{gz, gx, gy}; // glTF (+X left, +Y up, +Z forward) -> ISO
                }
                out.push_back(tri);
            }
        }
    }
    return out;
}

// The highest surface under (x, y) within 2 cm of z, "" if none. `material` (if given) keeps only that material.
double top_under(const std::vector<Triangle>& tris, double x, double y, double z, std::string* material = nullptr, const char* only = nullptr) {
    double best = -1e9;
    for (const auto& t : tris) {
        if (only != nullptr && t.material != only) continue;
        const Point &a = t.v[0], &b = t.v[1], &c = t.v[2];
        const double d = (b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y);
        if (std::abs(d) < 1e-12) continue;
        const double l1 = ((b.y - c.y) * (x - c.x) + (c.x - b.x) * (y - c.y)) / d;
        const double l2 = ((c.y - a.y) * (x - c.x) + (a.x - c.x) * (y - c.y)) / d;
        const double l3 = 1 - l1 - l2;
        if (std::min({l1, l2, l3}) < -1e-6) continue;
        const double h = l1 * a.z + l2 * b.z + l3 * c.z;
        if (std::abs(h - z) < 0.02 && h > best) {
            best = h;
            if (material != nullptr) *material = t.material;
        }
    }
    return best;
}

json layout() { return json::parse(read(std::string(RG_SOURCE_DIR) + "/data/cockpits/car_hyper_b_common.json")); }
} // namespace

TEST_CASE("Hypercar B art: every lit marker stands proud of what the model draws under it", "[cockpit][hyperb]") {
    const auto tris = car_triangles();
    const json l = layout();
    int checked = 0;
    for (const auto& g : l.at("glows")) {
        const std::string id = g.at("id");
        const double x = g.at("position")[0], y = g.at("position")[1], z = g.at("position")[2];
        const double sx = g.at("size")[0], sy = g.at("size")[1], sz = g.at("size")[2];
        // Sampled inside the box's footprint: nothing the model draws there may reach above the box.
        for (const double fx : {-0.3, 0.001, 0.3}) {
            for (const double fy : {-0.3, 0.001, 0.3}) {
                std::string material;
                const double top = top_under(tris, x + fx * sx, y + fy * sy, z, &material);
                INFO(id << " over " << material << " top " << top << " marker top " << z + sz / 2);
                CHECK(top > -1e9);          // it lies on something
                CHECK(z + sz / 2 > top);    // and shows above it
                CHECK(z - sz / 2 < top + 0.001); // without floating
            }
        }
        ++checked;
    }
    CHECK(checked == 12);
}

TEST_CASE("Hypercar B art: the P R N D markers sit beside their own letters, driver side", "[cockpit][hyperb]") {
    const auto tris = car_triangles();
    const json l = layout();
    int found = 0;
    for (const auto& g : l.at("glows")) {
        if (!g.contains("slot")) continue;
        const double x = g.at("position")[0], y = g.at("position")[1], z = g.at("position")[2];
        const double sy = g.at("size")[1];
        // The letter is printed on a 21 x 25 mm quad centred at y 0.0445; the lever stands on the other side of it.
        INFO(g.at("id").get<std::string>());
        CHECK(top_under(tris, x + 1e-4, 0.0445, z, nullptr, "HB_console_glyphs") > -1e9);
        CHECK(y - sy / 2 > 0.0485); // outboard of the letter's own strokes (y 0.041 .. 0.048), not over them
        CHECK(y + sy / 2 <= 0.057); // still on the letter's quad
        // Front to rear: P R N D.
        CHECK(std::abs(x - (0.59 - 0.025 * g.at("slot").get<int>())) < 1e-9);
        ++found;
    }
    CHECK(found == 4);
}
