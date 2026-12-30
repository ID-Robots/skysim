// M5: TileStreamer residency logic — proximity loading, hard max_resident memory bound,
// deterministic eviction — plus World add/remove_static_tile against a real cooked tile.
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "core/world.h"
#include "terrain/cook.h"
#include "terrain/tile_streamer.h"

namespace {

int g_failures = 0;

#define CHECK(cond)                                                                                          \
    do {                                                                                                     \
        if (!(cond)) {                                                                                       \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                      \
            ++g_failures;                                                                                    \
        }                                                                                                    \
    } while (0)

// 5x5 grid of 100 m tiles centered on the origin, index.json in tile_cooker's format.
void write_synthetic_index(const std::filesystem::path &dir) {
    std::ofstream f(dir / "index.json");
    f << "{\n  \"frame\": \"NED\",\n  \"tiles\": [\n";
    for (int i = -2; i <= 2; ++i) {
        for (int j = -2; j <= 2; ++j) {
            const double n0 = i * 100.0 - 50.0, n1 = i * 100.0 + 50.0;
            const double e0 = j * 100.0 - 50.0, e1 = j * 100.0 + 50.0;
            f << "    {\"file\":\"t_" << (i + 2) << "_" << (j + 2) << ".jshape\",\"triangles\":12,"
              << "\"aabb_min_ned\":[" << n0 << "," << e0 << ",-30.000],"
              << "\"aabb_max_ned\":[" << n1 << "," << e1 << ",-0.000]},\n";
        }
    }
    f << "  ]\n}\n";
}

} // namespace

int main() {
    using namespace skysim::terrain;
    const auto dir = std::filesystem::temp_directory_path() / "skysim_test_streamer";
    std::filesystem::create_directories(dir);
    write_synthetic_index(dir);

    // --- Bad config throws at startup only. ---
    {
        bool threw = false;
        try {
            TileStreamer bad({"/nonexistent/tiles", 100.0, 4});
        } catch (const std::exception &) {
            threw = true;
        }
        CHECK(threw);
    }

    // --- An index that lists no tile is an empty world, unless a survey scan's files are beside it
    // (TASK-4134): a scan of bare ground has nothing solid that stands on it. ---
    {
        const auto bare = dir / "bare";
        std::filesystem::remove_all(bare);
        std::filesystem::create_directories(bare);
        std::ofstream(bare / "index.json") << "{\n  \"frame\": \"NED\",\n  \"tiles\": [\n\n  ]\n}\n";
        bool threw = false;
        try {
            TileStreamer s({bare, 100.0, 4});
        } catch (const std::exception &) {
            threw = true;
        }
        CHECK(threw);
        for (const char *layer : {"scan_yard_0_0.ground", "scan_yard_0_0.visual"}) {
            std::ofstream(bare / layer) << "one of the two";
            try {
                TileStreamer s({bare, 100.0, 4});
                CHECK(s.tiles().empty());
                const auto plan = s.update({{0.0, 0.0, -10.0}});
                CHECK(plan.add.empty() && plan.remove.empty() && s.resident_count() == 0);
            } catch (const std::exception &e) {
                std::printf("a scan's %s alone: %s\n", layer, e.what());
                CHECK(false);
            }
            std::filesystem::remove(bare / layer);
        }
    }

    // --- Proximity: only tiles within the radius become resident. ---
    {
        TileStreamer s({dir, 120.0, 64});
        CHECK(s.tiles().size() == 25);
        auto plan = s.update({{0.0, 0.0, -10.0}});
        // 120 m from the origin: own tile (d=0), 4 edge neighbours (d=50), 4 corner
        // neighbours (d~70.7), plus the 4 next-over edge tiles (d=150 > 120? no).
        CHECK(plan.add.size() == 9);
        CHECK(s.resident_count() == 9);
        CHECK(plan.remove.empty());
        // No movement => no churn.
        plan = s.update({{0.0, 0.0, -10.0}});
        CHECK(plan.add.empty() && plan.remove.empty());
        // Move two tiles over: residency follows, old tiles unload.
        plan = s.update({{200.0, 0.0, -10.0}});
        CHECK(!plan.add.empty() && !plan.remove.empty());
        CHECK(s.resident_count() <= 9);
        // No vehicles: everything unloads.
        plan = s.update({});
        CHECK(s.resident_count() == 0);
    }

    // --- Hard memory bound: never more than max_resident, nearest win. ---
    {
        TileStreamer s({dir, 100000.0, 4}); // radius covers everything; the bound must cap
        auto plan = s.update({{0.0, 0.0, -10.0}});
        CHECK(plan.add.size() == 4);
        CHECK(s.resident_count() == 4);
        CHECK(s.is_resident(12));               // center tile (index 2*5+2) is nearest, must be in
        for (int step = 0; step < 20; ++step) { // sweep across the map; bound always holds
            s.update({{step * 25.0, step * 10.0, -10.0}});
            CHECK(s.resident_count() <= 4);
        }
    }

    // --- Two far-apart vehicles: union of neighbourhoods, still bounded. ---
    {
        TileStreamer s({dir, 60.0, 64});
        s.update({{-200.0, -200.0, -10.0}, {200.0, 200.0, -10.0}});
        CHECK(s.resident_count() >= 2);
        CHECK(s.is_resident(0) && s.is_resident(24)); // both corner tiles resident
        CHECK(!s.is_resident(12));                    // center is near neither
    }

    // --- World integration: streamed tile collides, unload removes the collision. ---
    {
        const auto obj = dir / "box.obj";
        {
            std::ofstream f(obj); // 40x40x30 box at ENU origin (pretile format subset)
            f << "v -20 -20 0\nv 20 -20 0\nv 20 20 0\nv -20 20 0\n"
              << "v -20 -20 30\nv 20 -20 30\nv 20 20 30\nv -20 20 30\n";
            const int quads[6][4] = {{1, 2, 6, 5}, {2, 3, 7, 6}, {3, 4, 8, 7},
                                     {4, 1, 5, 8}, {5, 6, 7, 8}, {4, 3, 2, 1}};
            for (const auto &q : quads) {
                f << "f " << q[0] << " " << q[1] << " " << q[2] << "\n"
                  << "f " << q[0] << " " << q[2] << " " << q[3] << "\n";
            }
        }
        std::string err;
        CHECK(skysim::terrain::cook_obj_tile(obj, dir / "box.jshape", nullptr, &err));

        skysim::core::WorldConfig cfg;
        cfg.dt_s = 1.0 / 800.0;
        cfg.worker_threads = 2;
        skysim::core::World w(cfg);
        CHECK(w.raycast({0.0, 0.0, -100.0}, {0.0, 0.0, 1.0}, 200.0) < 0.0); // empty world
        const uint32_t tile = w.add_static_tile(dir / "box.jshape");
        CHECK(tile != 0);
        const double d = w.raycast({0.0, 0.0, -100.0}, {0.0, 0.0, 1.0}, 200.0);
        CHECK(std::abs(d - 70.0) < 0.01); // roof at z=-30
        w.remove_static_tile(tile);
        CHECK(w.raycast({0.0, 0.0, -100.0}, {0.0, 0.0, 1.0}, 200.0) < 0.0); // gone again
        CHECK(w.add_static_tile(dir / "missing.jshape") == 0);              // load failure -> 0
        w.remove_static_tile(9999);                                         // unknown id: no-op
    }

    // --- Streaming without stepping must not exhaust the broadphase. ---
    //
    // A skysim answering mission path checks with no vehicles never steps: the strict
    // barrier is never satisfied, so PhysicsSystem::Update never runs. Jolt reclaims
    // broadphase quadtree nodes only when the tree is rebuilt, which normally happens
    // inside that update — so every tile added leaks nodes that removal does not return.
    // Prod died on this every ~12 minutes, reproducibly on the 187th path check:
    // "QuadTree: Out of nodes!" followed by std::abort().
    //
    // 4000 rounds is ~32 000 adds, past the ~22 500 that exhaust the default pool. Sized by
    // measurement, not guesswork: with optimize_broadphase() this takes 0.26 s and passes;
    // without it, it aborts after 1.5 s. Note it *aborts* rather than reporting a failure —
    // Jolt calls std::abort() directly — which is exactly how it presented in production,
    // so a red run here looks like a crashed test, not a failed assertion.
    {
        const auto obj = dir / "cycle.obj";
        {
            std::ofstream f(obj);
            f << "v -10 -10 0\nv 10 -10 0\nv 10 10 0\nv -10 10 0\n"
              << "v -10 -10 20\nv 10 -10 20\nv 10 10 20\nv -10 10 20\n";
            const int quads[6][4] = {{1, 2, 6, 5}, {2, 3, 7, 6}, {3, 4, 8, 7},
                                     {4, 1, 5, 8}, {5, 6, 7, 8}, {4, 3, 2, 1}};
            for (const auto &q : quads) {
                f << "f " << q[0] << " " << q[1] << " " << q[2] << "\n"
                  << "f " << q[0] << " " << q[2] << " " << q[3] << "\n";
            }
        }
        std::string err;
        CHECK(skysim::terrain::cook_obj_tile(obj, dir / "cycle.jshape", nullptr, &err));

        skysim::core::WorldConfig cfg;
        cfg.dt_s = 1.0 / 800.0;
        cfg.worker_threads = 0;
        skysim::core::World w(cfg); // deliberately never stepped

        // A rolling resident set, the way streaming actually behaves: some tiles come, some
        // go, the set is never empty. That distinction matters — optimizing a tree that has
        // just been emptied does not reclaim anything, so a drain-to-zero loop exhausts the
        // pool whether or not this call is made, and would test nothing.
        std::vector<uint32_t> resident;
        bool all_added = true;
        for (int round = 0; round < 4000; ++round) {
            for (int i = 0; i < 8; ++i) {
                const uint32_t id = w.add_static_tile(dir / "cycle.jshape");
                all_added = all_added && id != 0;
                resident.push_back(id);
            }
            // A path check queries geometry immediately after loading, so query here too.
            CHECK(w.raycast({0.0, 0.0, -100.0}, {0.0, 0.0, 1.0}, 200.0) > 0.0);
            while (resident.size() > 24) { // keep a floor of resident tiles
                w.remove_static_tile(resident.front());
                resident.erase(resident.begin());
            }
            w.optimize_broadphase();
        }
        CHECK(all_added);
        CHECK(w.add_static_tile(dir / "cycle.jshape") != 0); // pool still has room
    }

    if (g_failures == 0) {
        std::printf("test_streamer: all checks OK\n");
        return 0;
    }
    std::printf("test_streamer: %d failure(s)\n", g_failures);
    return 1;
}
