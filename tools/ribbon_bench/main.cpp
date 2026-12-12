// Measures the game-side road ribbon tile build (WorldTerrain::road_visual_tile_shared + the native paint step that
// RgTerrainView::get_road_visual_tile runs) at 1..N threads over a box of L2 tiles around the spawn, without Godot.
// usage: ribbon_bench [world_config.json] [threads...]   (defaults: data/world/world_config.json, 1 2 3 6)
#include "rg/world_config.h"
#include "rg/world_terrain.h"
#include "g2m/world/road_paint.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

using Clock = std::chrono::steady_clock;
static std::uint64_t fnv(const void* p, std::size_t n, std::uint64_t h) {
    const auto* b = static_cast<const unsigned char*>(p);
    for (std::size_t i = 0; i < n; ++i) { h ^= b[i]; h *= 1099511628211ull; }
    return h;
}

int main(int argc, char** argv) {
    try {
        std::string cfgpath = std::string(RG_SOURCE_DIR) + "/data/world/world_config.json";
        std::vector<int> counts;
        for (int i = 1; i < argc; ++i) {
            if (std::strstr(argv[i], ".json")) cfgpath = argv[i]; else counts.push_back(std::atoi(argv[i]));
        }
        if (counts.empty()) counts = {1, 2, 3, 6};
        std::string err;
        const auto cfg = rg::load_world_config(cfgpath, &err);
        if (!cfg) throw std::runtime_error(err);
        auto terrain = std::shared_ptr<rg::WorldTerrain>(rg::WorldTerrain::open(*cfg, &err));
        if (!terrain) throw std::runtime_error(err);
        const int cx = static_cast<int>(std::floor(cfg->spawn.e / 1024.0)), cy = static_cast<int>(std::floor(cfg->spawn.n / 1024.0));
        std::vector<g2m::TileKey> keys;
        for (int dy = -1; dy <= 1; ++dy) for (int dx = -2; dx <= 1; ++dx)
            keys.push_back(g2m::TileKey{terrain->frame().zone(), 2, cx + dx, cy + dy});
        // Warm every cache (heights, geometry, osm) serially at lift 0.5; timed runs use a fresh lift so the mesh cache misses.
        for (const auto& k : keys) terrain->road_visual_tile_shared(k, 0.5, 0, nullptr);
        int run = 0;
        for (int n : counts) {
            const double lift = 0.001 * (++run);
            std::vector<std::int64_t> fetch(keys.size()), build(keys.size()), paint(keys.size()), wall(keys.size());
            std::vector<std::uint64_t> hash(keys.size());
            std::atomic<std::size_t> next{0};
            const auto t0 = Clock::now();
            auto worker = [&] {
                for (;;) {
                    const std::size_t i = next.fetch_add(1);
                    if (i >= keys.size()) return;
                    rg::WorldTerrain::RoadTileTimes times;
                    const auto s = Clock::now();
                    const auto shared = terrain->road_visual_tile_shared(keys[i], lift, 0, &times);
                    const auto p = Clock::now();
                    g2m::world::RoadPaintOptions po; po.line_width_m = 0.15;
                    const auto pr = g2m::world::build_road_paint(*shared, po);
                    const auto e = Clock::now();
                    std::uint64_t h = 1469598103934665603ull;
                    h = fnv(pr.mesh.vertices.data(), pr.mesh.vertices.size() * sizeof(pr.mesh.vertices[0]), h);
                    h = fnv(pr.mesh.indices.data(), pr.mesh.indices.size() * sizeof(pr.mesh.indices[0]), h);
                    hash[i] = h;
                    fetch[i] = times.fetch_us; build[i] = times.build_us;
                    paint[i] = std::chrono::duration_cast<std::chrono::microseconds>(e - p).count();
                    wall[i] = std::chrono::duration_cast<std::chrono::microseconds>(e - s).count();
                }
            };
            std::vector<std::thread> ts;
            for (int t = 0; t < n; ++t) ts.emplace_back(worker);
            for (auto& t : ts) t.join();
            const double total = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
            double f = 0, b = 0, p = 0, w = 0; std::uint64_t hh = 1469598103934665603ull;
            for (std::size_t i = 0; i < keys.size(); ++i) { f += fetch[i]; b += build[i]; p += paint[i]; w += wall[i]; hh = fnv(&hash[i], 8, hh); }
            const double k = static_cast<double>(keys.size()) * 1000.0;
            std::printf("threads=%d total_ms=%.0f per_tile_ms fetch=%.0f build=%.0f paint=%.0f wall=%.0f hash=%016llx\n",
                        n, total, f / k, b / k, p / k, w / k, static_cast<unsigned long long>(hh));
            std::fflush(stdout);
        }
        return 0;
    } catch (const std::exception& e) { std::fprintf(stderr, "ribbon_bench: %s\n", e.what()); return 1; }
}
