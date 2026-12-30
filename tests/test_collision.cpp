// Demo-map collision acceptance (ctest side): cook an OBJ building through the real
// cooker path, load it as a world tile, then (a) rest a body on the roof, (b) fly into a
// wall at 25 m/s and verify no tunneling (M5 acceptance: stable at <= 25 m/s), (c) raycast.
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "core/scan_files.h"
#include "core/world.h"
#include "scan_fixture.h"
#include "terrain/cook.h"

namespace {

int g_failures = 0;

#define CHECK(cond)                                                                                          \
    do {                                                                                                     \
        if (!(cond)) {                                                                                       \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                      \
            ++g_failures;                                                                                    \
        }                                                                                                    \
    } while (0)

// One 40x40 m, 30 m tall building centered at ENU (0, 50): NED north in [30, 70],
// east in [-20, 20], roof at NED z = -30. Written in the exact pretile.py box format.
void write_test_obj(const std::filesystem::path &path) {
    std::ofstream f(path);
    const double x0 = -20, x1 = 20, y0 = 30, y1 = 70, z0 = 0, z1 = 30;
    f << "v " << x0 << " " << y0 << " " << z0 << "\nv " << x1 << " " << y0 << " " << z0 << "\n"
      << "v " << x1 << " " << y1 << " " << z0 << "\nv " << x0 << " " << y1 << " " << z0 << "\n"
      << "v " << x0 << " " << y0 << " " << z1 << "\nv " << x1 << " " << y0 << " " << z1 << "\n"
      << "v " << x1 << " " << y1 << " " << z1 << "\nv " << x0 << " " << y1 << " " << z1 << "\n";
    const int quads[6][4] = {{1, 2, 6, 5}, {2, 3, 7, 6}, {3, 4, 8, 7},
                             {4, 1, 5, 8}, {5, 6, 7, 8}, {4, 3, 2, 1}};
    for (const auto &q : quads) {
        f << "f " << q[0] << " " << q[1] << " " << q[2] << "\n";
        f << "f " << q[0] << " " << q[2] << " " << q[3] << "\n";
    }
}

skysim::core::WorldConfig cfg() {
    skysim::core::WorldConfig c;
    c.dt_s = 1.0 / 800.0;
    c.worker_threads = 2;
    return c;
}

// Lets a vehicle down `drop_m` above the ground at (north, east) and waits until it lies still.
skysim::core::BodyState settled_at(skysim::core::World &w, double north, double east, double ground_m,
                                   double drop_m = 2.0) {
    skysim::core::VehicleBodyParams p;
    p.start_pos_ned = {north, east, -(ground_m + drop_m + p.half_extents_frd[2])};
    const uint32_t id = w.add_vehicle(p);
    for (int i = 0; i < 2400; ++i) { // 3 s
        w.step();
    }
    const auto s = w.get_state(id);
    w.remove_vehicle(id);
    return s;
}

// What a vehicle at rest there has under it, metres above z = 0.
double rest_height(const skysim::core::BodyState &s) {
    return -s.pos_ned[2] - skysim::core::VehicleBodyParams{}.half_extents_frd[2];
}

// --- TASK-4134: a survey scan's ground is ground, and what stands on it is solid. ---
void test_scanned_ground(const std::filesystem::path &work) {
    namespace scan = scan_fixture;
    const auto dir = work / "scan";
    std::filesystem::create_directories(dir);
    scan::write(dir / (std::string(scan::kTile) + ".ground"), scan::small_ground());
    scan::write_small_block(work / "block.obj");
    std::string err;
    CHECK(skysim::terrain::cook_obj_tile(work / "block.obj", dir / (std::string(scan::kTile) + ".jshape"),
                                         nullptr, &err));
    // A full disk is a failed cook, not a tile cut short.
    CHECK(!skysim::terrain::cook_obj_tile(work / "block.obj", "/dev/full", nullptr, &err) && !err.empty());

    skysim::core::World w(cfg());
    w.add_ground_plane();
    CHECK(w.ground() == nullptr);
    CHECK(w.load_ground(dir) == 1);
    CHECK(w.load_tiles(dir) == 1);
    CHECK(w.tile_names() == std::vector<std::string>{scan::kTile});
    CHECK(w.ground_height(10.0, 10.0) == 2.0 && w.ground_height(10.0, -10.0) == -3.0);
    CHECK(std::abs(w.ground_height(10.0, 1.0) - 0.75) < 1e-6); // on the ramp, between the samples' heights
    CHECK(w.ground_height(-10.0, 10.0) == 0.0);                // outside the scan
    // Which paths pass over it: with a point on it, across it from side to side, however far, and beside it.
    const auto &g = *w.ground();
    CHECK(g.under_path({{10.0, 10.0, -5.0}}) && g.under_path({{10.0, 10.0, -5.0}, {10.0, 10.0, -9.0}}));
    CHECK(g.under_path({{10.0, -400.0, -5.0}, {10.0, 400.0, -5.0}}));
    CHECK(g.under_path({{-1e6, -1e6, -5.0}, {1e6, 1e6, -5.0}}));
    CHECK(!g.under_path({{-10.0, -400.0, -5.0}, {-10.0, 400.0, -5.0}}));
    CHECK(!g.under_path({{-400.0, 10.0, -5.0}, {-10.0, 10.0, -5.0}}) && !g.under_path({}));

    // A landing above z = 0, one below it, and one outside the scan: each on its ground, and each a
    // touch of the ground, not a building strike.
    for (const auto &[north, east, ground] :
         {std::array<double, 3>{10.0, 10.0, 2.0}, std::array<double, 3>{10.0, -10.0, -3.0},
          std::array<double, 3>{-10.0, 10.0, 0.0}}) {
        const auto s = settled_at(w, north, east, ground);
        std::printf("test_collision: landed at N %g E %g: rests on %.3f m, static %llu, building %llu\n",
                    north, east, rest_height(s), static_cast<unsigned long long>(s.static_contacts),
                    static_cast<unsigned long long>(s.building_contacts));
        CHECK(std::abs(rest_height(s) - ground) < 0.03);
        CHECK(std::abs(s.vel_ned[2]) < 0.02);
        CHECK(s.static_contacts > 0);
        CHECK(s.building_contacts == 0);
    }

    // At 25 m/s into the scan's solid wall: a building strike, and no way through.
    {
        skysim::core::VehicleBodyParams p;
        p.start_pos_ned = {10.0, 10.0, -6.0};
        const uint32_t id = w.add_vehicle(p);
        const double m = p.mass_kg;
        w.apply_body_wrench(id, {m * 25.0 * 800.0, 0.0, -m * 9.81}, {0.0, 0.0, 0.0});
        w.step();
        CHECK(w.get_state(id).building_contacts == 0);
        double max_north = -1e9;
        for (int i = 0; i < 1600; ++i) {
            w.apply_body_wrench(id, {0.0, 0.0, -m * 9.81}, {0.0, 0.0, 0.0});
            w.step();
            max_north = std::max(max_north, w.get_state(id).pos_ned[0]);
        }
        const auto s = w.get_state(id);
        std::printf("test_collision: into the scan's wall: reached N %.2f, building %llu\n", max_north,
                    static_cast<unsigned long long>(s.building_contacts));
        CHECK(s.building_contacts > 0);
        CHECK(max_north > 29.0 && max_north < 29.5);
        w.remove_vehicle(id);
    }

    // Rays: the scanned ground's height, no slab over the low ground, and the ground goes on beside it.
    const skysim::core::Vec3 down{0.0, 0.0, 1.0};
    const auto over = [&](double north, double east) {
        return w.raycast_surface({north, east, -20.0}, down, 100.0);
    };
    CHECK(std::abs(over(10.0, 10.0).distance - 18.0) < 0.01 && over(10.0, 10.0).is_ground);
    CHECK(std::abs(over(10.0, -10.0).distance - 23.0) < 0.01 && over(10.0, -10.0).is_ground);
    CHECK(std::abs(over(-5.0, -10.0).distance - 20.0) < 0.01 && over(-5.0, -10.0).is_ground);
    CHECK(std::abs(over(33.0, 10.0).distance - 10.0) < 0.01 && !over(33.0, 10.0).is_ground); // the roof
    // Every metre across the scan's edges, on them, and a hair to either side, there is ground.
    for (double t = -25.0; t <= 45.0; t += 1.0) {
        for (const double at : {0.0, 40.0, -0.001, 0.001, 39.999, 40.001}) {
            CHECK(w.raycast({at, t * 0.99, -20.0}, down, 100.0) > 0.0);
            CHECK(w.raycast({t, at - 20.0, -20.0}, down, 100.0) > 0.0);
        }
    }
    // A ray down a line of the grid, or a rounding error beside it, does not fall between two triangles:
    // a rangefinder over a whole metre looks down just there.
    for (const double off : {0.0, 1e-9, 1e-7, 1e-6, 1e-5, -1e-7}) {
        for (const double lean : {0.0, 1e-9, -1e-8, 1e-6}) {
            for (const auto &[north, east, ground] :
                 {std::array<double, 3>{10.0, 10.0, 2.0}, std::array<double, 3>{7.0, -13.0, -3.0},
                  std::array<double, 3>{8.5, -9.5, -3.0}, std::array<double, 3>{0.0, -10.0, -3.0}}) {
                const double d = w.raycast({north + off, east + off, -20.0}, {lean, -lean, 1.0}, 40.0);
                CHECK(std::abs(d - (20.0 - ground)) < 0.02 || (north == 0.0 && std::abs(d - 20.0) < 0.02));
            }
        }
    }
    // The step up from the low ground to the plane round it is a wall of ground, not a slit under it.
    const auto step = w.raycast_surface({10.0, -10.0, 1.5}, {-1.0, 0.0, 0.0}, 100.0);
    CHECK(std::abs(step.distance - 10.0) < 0.01 && step.is_ground);

    // A dock's clearing takes the block away and leaves the scanned ground under it.
    w.set_clearings({skysim::core::ClearSquare{33.0, 10.0, 5.75}});
    CHECK(std::abs(over(33.0, 10.0).distance - 18.0) < 0.01 && over(33.0, 10.0).is_ground);
    const auto docked = settled_at(w, 33.0, 10.0, 2.0);
    CHECK(std::abs(rest_height(docked) - 2.0) < 0.03);
    CHECK(docked.static_contacts > 0 && docked.building_contacts == 0);
    w.set_clearings({});

    // Where a grid has no height (NaN), the plane is the ground: closed, and flush with nothing open.
    {
        const auto holed = work / "holed";
        std::filesystem::create_directories(holed);
        scan::write(holed / "scan_test_0_0.ground",
                    scan::ground(0.0, -20.0, 1.0F, 41, 41, [](double n, double e) {
                        return n > 10.0 && n < 20.0 && e > -15.0 && e < -5.0 ? NAN : scan::small_height(n, e);
                    }));
        skysim::core::World h(cfg());
        h.add_ground_plane();
        CHECK(h.load_ground(holed) == 1);
        CHECK(std::abs(h.raycast({15.0, -10.0, -20.0}, down, 100.0) - 20.0) < 0.01);
        CHECK(std::abs(h.raycast({5.0, -10.0, -20.0}, down, 100.0) - 23.0) < 0.01);
        CHECK(std::abs(rest_height(settled_at(h, 15.0, -10.0, 0.0))) < 0.03);
    }
}

// Every way a .ground can be bad: refused with a reason, and the ground is the flat one of old.
void test_damaged_ground(const std::filesystem::path &work) {
    namespace scan = scan_fixture;
    const auto dir = work / "damaged";
    std::filesystem::create_directories(dir);
    const auto path = dir / "scan_test_0_0.ground";
    const scan::Bytes good = scan::small_ground();
    const auto resealed = [&good](size_t at, const auto &value) { // a wrong value under a right checksum
        scan::Bytes b(good.begin(), good.end() - 4);
        std::memcpy(b.data() + at, &value, sizeof(value));
        return scan::seal(std::move(b));
    };
    constexpr size_t kNorth0 = 72, kStep = 88, kRows = 92, kCols = 96, kHeights = 100;
    scan::Bytes flipped = good;
    flipped[good.size() / 2] ^= 0x10;
    scan::Bytes longer = good;
    longer.push_back(0);
    const std::vector<std::pair<const char *, scan::Bytes>> bad = {
        {"empty", {}},
        {"cut in its head", scan::Bytes(good.begin(), good.begin() + 50)},
        {"cut short", scan::Bytes(good.begin(), good.begin() + static_cast<long>(good.size() / 2))},
        {"too long", longer},
        {"a flipped bit", flipped},
        {"another format",
         scan::small_visual([](int, int, const scan::Bytes &) { return scan::Bytes(9); }).bytes()},
        {"version 2", scan::ground(0.0, -20.0, 1.0F, 41, 41, scan::small_height, 2)},
        {"more rows than heights", resealed(kRows, uint32_t{42})},
        {"rows * cols past 32 bits", resealed(kRows, std::array<uint32_t, 2>{0x10000001U, 0x10000000U})},
        {"one row", scan::ground(0.0, -20.0, 1.0F, 1, 41, scan::small_height)},
        {"no columns", resealed(kCols, uint32_t{0})},
        {"no step", resealed(kStep, 0.0F)},
        {"a step that is no number", resealed(kStep, NAN)},
        {"an origin that is no number", resealed(kNorth0, static_cast<double>(NAN))},
        {"a height past anything", resealed(kHeights, 1e30F)},
    };
    const skysim::core::Vec3 down{0.0, 0.0, 1.0};
    for (const auto &[what, bytes] : bad) {
        scan::write(path, bytes);
        skysim::core::GroundGrid grid;
        std::string error;
        const bool read = skysim::core::read_ground(path, grid, error);
        std::printf("test_collision: .ground with %s: %s\n", what, read ? "READ" : error.c_str());
        CHECK(!read && !error.empty() && error.find('\n') == std::string::npos);
        skysim::core::World w(cfg());
        w.add_ground_plane();
        CHECK(w.load_ground(dir) == 0 && w.ground() == nullptr);
        CHECK(std::abs(w.raycast({10.0, -10.0, -20.0}, down, 100.0) - 20.0) < 0.01);
    }
    skysim::core::GroundGrid grid;
    std::string error;
    CHECK(!skysim::core::read_ground(dir / "scan_none.ground", grid, error) && !error.empty());
    // One bad file does not take its neighbour with it: each is ground, or flat, on its own.
    scan::write(dir / "scan_test_0_1.ground",
                scan::ground(0.0, 20.0, 1.0F, 41, 41, [](double, double) { return -1.0; }));
    skysim::core::World w(cfg());
    w.add_ground_plane();
    CHECK(w.load_ground(dir) == 1);
    CHECK(std::abs(w.raycast({10.0, -10.0, -20.0}, down, 100.0) - 20.0) < 0.01);
    CHECK(std::abs(w.raycast({10.0, 30.0, -20.0}, down, 100.0) - 21.0) < 0.01);
    CHECK(w.load_ground("/nonexistent/skysim/tiles") == 1); // once is all
}

} // namespace

int main() {
    const auto dir = std::filesystem::temp_directory_path() / "skysim_test_tiles";
    std::filesystem::create_directories(dir);
    const auto obj = dir / "building.obj";
    write_test_obj(obj);

    skysim::terrain::CookResult res;
    std::string err;
    if (!skysim::terrain::cook_obj_tile(obj, dir / "building.jshape", &res, &err)) {
        std::printf("FAIL cook: %s\n", err.c_str());
        return 1;
    }
    CHECK(res.triangles == 12);
    // ENU building (x:-20..20, y:30..70, z:0..30) => NED north 30..70, east -20..20, z -30..0.
    CHECK(std::abs(res.aabb_min_ned[0] - 30.0) < 0.01 && std::abs(res.aabb_max_ned[0] - 70.0) < 0.01);
    CHECK(std::abs(res.aabb_min_ned[1] + 20.0) < 0.01 && std::abs(res.aabb_max_ned[1] - 20.0) < 0.01);
    CHECK(std::abs(res.aabb_min_ned[2] + 30.0) < 0.01 && std::abs(res.aabb_max_ned[2] - 0.0) < 0.01);

    skysim::core::World w(cfg());
    w.add_ground_plane();
    CHECK(w.load_tiles(dir) == 1);
    CHECK(w.load_tiles("/nonexistent/skysim/tiles") == 0); // must not throw/abort

    // --- (a) Drop onto the roof from 5 m above: must come to rest ON the roof (z=-30). ---
    {
        skysim::core::VehicleBodyParams p;
        p.start_pos_ned = {50.0, 0.0, -35.0}; // above building center
        const uint32_t id = w.add_vehicle(p);
        for (int i = 0; i < 4000; ++i) { // 5 s
            w.step();
        }
        const auto s = w.get_state(id);
        CHECK(std::abs(s.pos_ned[2] + 30.0 + p.half_extents_frd[2]) < 0.05); // resting on roof
        CHECK(std::abs(s.vel_ned[2]) < 0.02);
        CHECK(std::abs(s.accel_body_frd[2] + 9.81) < 0.4); // accelerometer sees -g again
        w.remove_vehicle(id);
    }

    // --- (b) 25 m/s straight at the south wall (north face at NED north=30): no tunnel. ---
    {
        skysim::core::VehicleBodyParams p;
        p.start_pos_ned = {10.0, 0.0, -15.0}; // 20 m from the wall, at mid-building height
        const uint32_t id = w.add_vehicle(p);
        // Give it northward velocity by a strong initial push, then coast into the wall.
        // 25 m/s over dt=1/800 needs one impulse: F = m*v/dt applied for exactly one step.
        const double m = p.mass_kg;
        const double dt = 1.0 / 800.0;
        // counteract gravity during the approach so it flies level into the wall
        w.apply_body_wrench(id, {m * 25.0 / dt, 0.0, -m * 9.81}, {0.0, 0.0, 0.0});
        w.step();
        double max_north = -1e9;
        for (int i = 0; i < 2400; ++i) {                                     // 3 s: impact + settle
            w.apply_body_wrench(id, {0.0, 0.0, -m * 9.81}, {0.0, 0.0, 0.0}); // keep it airborne
            w.step();
            max_north = std::max(max_north, w.get_state(id).pos_ned[0]);
        }
        // Wall plane at north=30; body half-extent 0.18 → center may reach ~29.82 + slop.
        CHECK(max_north < 30.0); // center NEVER crosses the wall plane
        CHECK(max_north > 29.5); // and it really reached the wall
        const auto s = w.get_state(id);
        CHECK(s.pos_ned[0] < 30.0); // still outside after settling
        w.remove_vehicle(id);
    }

    // --- (b2) Contact attribution: a building strike must be distinguishable from a
    // landing. static_contacts lumps both together, so building_contacts is what a
    // crash alert can actually key on. ---
    {
        // Land on the ground plane well clear of the building: static_contacts rises,
        // building_contacts must NOT.
        skysim::core::VehicleBodyParams p;
        p.start_pos_ned = {-200.0, 0.0, -2.0}; // south of the building, 2 m up
        const uint32_t id = w.add_vehicle(p);
        for (int i = 0; i < 2400; ++i) { // 3 s: fall and settle on the ground
            w.step();
        }
        const auto landed = w.get_state(id);
        CHECK(landed.static_contacts > 0);    // it did touch something static
        CHECK(landed.building_contacts == 0); // but it was the ground, not a building
        w.remove_vehicle(id);
    }
    {
        // Drop onto the building roof: both counters rise.
        skysim::core::VehicleBodyParams p;
        p.start_pos_ned = {50.0, 0.0, -33.0}; // just above the roof at z=-30
        const uint32_t id = w.add_vehicle(p);
        for (int i = 0; i < 2400; ++i) {
            w.step();
        }
        const auto hit = w.get_state(id);
        CHECK(hit.building_contacts > 0); // struck the tile mesh
        CHECK(hit.static_contacts >= hit.building_contacts);
        w.remove_vehicle(id);
    }

    // --- (c) Rangefinder-style raycasts against the mesh. ---
    {
        // Down onto the roof from 10 m above it.
        const double d_roof = w.raycast({50.0, 0.0, -40.0}, {0.0, 0.0, 1.0}, 100.0);
        CHECK(std::abs(d_roof - 10.0) < 0.01);
        // North into the wall from 10 m south of it, at mid height.
        const double d_wall = w.raycast({20.0, 0.0, -15.0}, {1.0, 0.0, 0.0}, 100.0);
        CHECK(std::abs(d_wall - 10.0) < 0.01);
        // One-sided mesh: a ray from INSIDE the building hits the far wall's back face or
        // nothing before it — outward winding means back faces don't block from inside.
        const double d_inside = w.raycast({50.0, 0.0, -15.0}, {1.0, 0.0, 0.0}, 5.0);
        CHECK(d_inside < 0.0);
    }

    // --- (d) A dock is open ground (TASK-3069): over a clearing the building is not there, for
    // a ray or a vehicle; the ground plane is, and so is the rest of the building. ---
    {
        w.set_clearings({skysim::core::ClearSquare{50.0, 0.0, 5.75}});
        CHECK(std::abs(w.raycast({50.0, 0.0, -40.0}, {0.0, 0.0, 1.0}, 100.0) - 40.0) < 0.01); // the ground
        CHECK(w.raycast_surface({50.0, 0.0, -40.0}, {0.0, 0.0, 1.0}, 100.0).is_ground);
        CHECK(std::abs(w.raycast({50.0, 10.0, -40.0}, {0.0, 0.0, 1.0}, 100.0) - 10.0) <
              0.01); // roof beside it
        // A mission leg straight down onto the dock is clear; the same leg beside it meets the roof.
        CHECK(w.sweep_path({{50.0, 0.0, -40.0}, {50.0, 0.0, -1.0}}, 0.5).empty());
        CHECK(w.sweep_path({{50.0, 10.0, -40.0}, {50.0, 10.0, -1.0}}, 0.5).size() == 1);
        // Let down 2 m above the roof, a vehicle comes to rest on the ground under it.
        skysim::core::VehicleBodyParams p;
        p.start_pos_ned = {50.0, 0.0, -32.0};
        const uint32_t id = w.add_vehicle(p);
        for (int i = 0; i < 4000; ++i) { // 5 s
            w.step();
        }
        const auto s = w.get_state(id);
        CHECK(std::abs(s.pos_ned[2] + p.half_extents_frd[2]) < 0.05);
        CHECK(std::abs(s.pos_ned[0] - 50.0) < 0.5 && std::abs(s.pos_ned[1]) < 0.5);
        w.remove_vehicle(id);
        // Cleared no more: the roof is back.
        w.set_clearings({});
        CHECK(std::abs(w.raycast({50.0, 0.0, -40.0}, {0.0, 0.0, 1.0}, 100.0) - 10.0) < 0.01);
    }

    // --- (e) A dock that arrives under a vehicle at rest on the roof opens the ground under it
    // too: the contact it rested on goes with the building. ---
    {
        skysim::core::VehicleBodyParams p;
        p.start_pos_ned = {50.0, 0.0, -32.0};
        const uint32_t id = w.add_vehicle(p);
        for (int i = 0; i < 4000; ++i) { // 5 s
            w.step();
        }
        CHECK(std::abs(w.get_state(id).pos_ned[2] + 30.0 + p.half_extents_frd[2]) < 0.05); // on the roof
        w.set_clearings({skysim::core::ClearSquare{50.0, 0.0, 5.75}});
        for (int i = 0; i < 4000; ++i) {
            w.step();
        }
        CHECK(std::abs(w.get_state(id).pos_ned[2] + p.half_extents_frd[2]) < 0.05); // on the ground
        w.remove_vehicle(id);
        w.set_clearings({});
    }

    const auto work = std::filesystem::temp_directory_path() / "skysim_test_scan";
    std::filesystem::remove_all(work);
    test_scanned_ground(work);
    test_damaged_ground(work);
    std::filesystem::remove_all(work);

    if (g_failures == 0) {
        std::printf("test_collision: all checks OK\n");
        return 0;
    }
    std::printf("test_collision: %d failure(s)\n", g_failures);
    return 1;
}
