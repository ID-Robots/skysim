// Camera render acceptance: put one real cooked building in a world, point a
// camera at it, and check the picture says what the world says — sky above the
// horizon, ground below it, and the building where the building is.
//
// Asserting on pixels rather than on "it produced bytes" is the point: a renderer
// that silently draws a blank frame, or draws the world upside down, still
// produces a valid JPEG.
#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "core/scan_files.h"
#include "core/world.h"
#include "core/thread_pool.h"
#include "render/frame_store.h"
#include "render/ground_cache.h"
#include "render/jpeg.h"
#include "render/raster.h"
#include "render/render_service.h"
#include "render/renderer.h"
#include "render/resize.h"
#include "render/scan_layer.h"
#include "render/shading.h"
#include "render/still.h"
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

// Same box the collision test uses: NED north 30..70, east -20..20, roof at z=-30.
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

struct Px {
    int r, g, b;
};

Px pixel(const skysim::render::Image &img, int x, int y) {
    const size_t i = (static_cast<size_t>(y) * img.width + x) * 3;
    return {img.rgb[i], img.rgb[i + 1], img.rgb[i + 2]};
}

// CPU time the calling thread has used, in seconds.
double thread_cpu_s() {
    timespec ts{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

// CPU time this process has used, all threads, in seconds.
double process_cpu_s() {
    timespec ts{};
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts);
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

// Sky is the only thing in the palette that is markedly more blue than red.
bool looks_like_sky(const Px &p) { return p.b > p.r + 20; }

// Ground is the only thing in the palette with a green cast; building grey has
// its three channels within a few counts of each other.
bool looks_like_ground(const Px &p) { return p.g > p.b + 12; }

// --- TASK-2661: the lit-ground cache and the fast ground path --------------------------------

double mean_abs_diff(const skysim::render::Image &a, const skysim::render::Image &b, int *max_diff) {
    // Pictures of different sizes, or empty ones, are as different as pictures get: never "0".
    if (a.width != b.width || a.height != b.height || a.rgb.empty() ||
        a.rgb.size() != static_cast<size_t>(a.width) * a.height * 3 || a.rgb.size() != b.rgb.size()) {
        if (max_diff != nullptr) {
            *max_diff = 255;
        }
        return 255.0;
    }
    double sum = 0.0;
    int worst = 0;
    for (size_t i = 0; i < a.rgb.size() && i < b.rgb.size(); ++i) {
        const int d = std::abs(static_cast<int>(a.rgb[i]) - static_cast<int>(b.rgb[i]));
        sum += d;
        worst = std::max(worst, d);
    }
    if (max_diff != nullptr) {
        *max_diff = worst;
    }
    return a.rgb.empty() ? 0.0 : sum / static_cast<double>(a.rgb.size());
}

void test_ground_cache(const std::filesystem::path &tiles) {
    using skysim::render::GroundCache;
    const auto scene = skysim::render::load_scene(tiles.string(), 1);

    // Levels: a footprint of exactly 2^k m reads level k alone; between two, the blend follows
    // log2 (to the polynomial's 2e-4); outside the pyramid, the end levels.
    int level = 0;
    double blend = 0.0;
    GroundCache::level_of(0.03125, level, blend);
    CHECK(level == -5 && blend < 1e-9);
    GroundCache::level_of(0.03125 * std::sqrt(2.0), level, blend);
    CHECK(level == -5 && std::fabs(blend - 0.5) < 1e-3);
    GroundCache::level_of(1e-9, level, blend);
    CHECK(level == GroundCache::kMinLevel && blend == 0.0);
    GroundCache::level_of(1e9, level, blend);
    CHECK(level == GroundCache::kMaxLevel && blend == 0.0);
    GroundCache::level_of(std::nan(""), level, blend);
    CHECK(level == GroundCache::kMinLevel && blend == 0.0);
    GroundCache::level_of(-1.0, level, blend);
    CHECK(level == GroundCache::kMinLevel && blend == 0.0);
    double worst = 0.0;
    for (double fp = 1e-3; fp < 100.0; fp *= 1.37) {
        GroundCache::level_of(fp, level, blend);
        worst = std::max(worst, std::fabs(level + blend - std::log2(fp)));
    }
    CHECK(worst < 2e-3);

    // A texel centre, at that level's own footprint, is the direct colour to 16-bit precision:
    // the cache stores what WorldTexture and the light give, nothing else.
    GroundCache cache(scene, 0);
    cache.begin_frame();
    GroundCache::Sampler sampler(cache);
    double max_err = 0.0;
    for (int k = 0; k < 200; ++k) {
        const int lv = -9 + k % 12;
        const double size = std::ldexp(1.0, lv);
        const double n = (std::floor(-37.0 + k * 3.7) + 0.5) * size;
        const double e = (std::floor(51.0 - k * 2.3) + 0.5) * size;
        double cached[3];
        double direct[3];
        sampler.lit(n, e, size, cached);
        scene->lit_colour(skysim::render::kSurfaceGround, {n, e, 0.0}, size, direct);
        for (int c = 0; c < 3; ++c) {
            max_err = std::max(max_err, std::fabs(cached[c] - direct[c]));
        }
    }
    CHECK(max_err < 2e-4);

    // So is a flat roof's (TASK-4039), at its own height: the building's, 30 m up, not the ground
    // under it. Off its edge it is the edge's: a roof has no texels further out.
    {
        const int roof = scene->find_triangle({50.0, 3.0, -30.0});
        CHECK(roof >= 0 && scene->frame_of(static_cast<size_t>(std::max(roof, 0))).flat_roof());
        const auto &frame = scene->frame_of(static_cast<size_t>(std::max(roof, 0)));
        double roof_err = 0.0;
        double from_ground = 0.0;
        for (int k = 0; k < 200; ++k) {
            const double size = std::ldexp(1.0, -8 + k % 8);
            const double n = (std::floor((31.0 + 0.19 * k) / size) + 0.5) * size;
            const double e = (std::floor((-19.0 + 0.19 * k) / size) + 0.5) * size;
            double cached[3];
            double direct[3];
            double ground[3];
            sampler.lit(n, e, size, cached, frame.first_tri);
            scene->lit_colour(roof, {n, e, -30.0}, size, direct);
            sampler.lit(n, e, size, ground);
            for (int c = 0; c < 3; ++c) {
                roof_err = std::max(roof_err, std::fabs(cached[c] - direct[c]));
                from_ground = std::max(from_ground, std::fabs(cached[c] - ground[c]));
            }
        }
        CHECK(roof_err < 2e-4);
        CHECK(from_ground > 0.1);
        double edge[3];
        double off[3];
        sampler.lit(70.0, 20.0, 0.1, edge, frame.first_tri);
        sampler.lit(95.0, 44.0, 0.1, off, frame.first_tri);
        CHECK(std::equal(edge, edge + 3, off));
    }

    // Across a frame's worth of points and footprints the colour is the direct one, softened a
    // little: the mean error is a fraction of a byte, and a byte is 1/255.
    double sum = 0.0;
    int count = 0;
    for (int k = 0; k < 4000; ++k) {
        const double n = -40.0 + 0.0197 * k * 7.0;
        const double e = 25.0 - 0.0131 * k * 5.0;
        const double fp = 0.004 * std::pow(1.0009, k);
        double cached[3];
        double direct[3];
        cache.begin_frame(1 << 30); // all the optional tiles it wants: the full trilinear blend
        GroundCache::Sampler s2(cache);
        s2.lit(n, e, fp, cached);
        scene->lit_colour(skysim::render::kSurfaceGround, {n, e, 0.0}, fp, direct);
        for (int c = 0; c < 3; ++c) {
            sum += std::fabs(cached[c] - direct[c]);
            ++count;
        }
    }
    std::printf("test_render: ground cache mean |cached - direct| = %.4f (%.2f of a byte)\n", sum / count,
                sum / count * 255.0);
    CHECK(sum / count < 0.03);

    // Without a budget for the lighter level, a pixel between two levels reads the heavier alone;
    // with one, both: the two differ only by that level's weight.
    {
        GroundCache lean(scene, 0);
        lean.begin_frame(0);
        GroundCache::Sampler a(lean);
        double heavy_only[3];
        const double fp = 0.03125 * std::pow(2.0, 0.3); // blend 0.3: level -5 heavier
        a.lit(3.3, -7.1, fp, heavy_only);
        GroundCache full(scene, 0);
        full.begin_frame(1 << 30);
        GroundCache::Sampler b(full);
        double both[3];
        b.lit(3.3, -7.1, fp, both);
        double level5[3];
        GroundCache::Sampler c5(full);
        c5.lit(3.3, -7.1, 0.03125, level5); // level -5 alone (blend 0)
        for (int c = 0; c < 3; ++c) {
            CHECK(std::fabs(heavy_only[c] - level5[c]) < 1e-9);
        }
        CHECK(lean.stats().tiles < full.stats().tiles);
        (void)both;
    }

    // The budget holds: past it the least recently used tiles go, and a tile built again is the
    // same tile (texels are a function of where they are, not of when).
    {
        GroundCache small(scene, 20 * GroundCache::kTileBytes);
        double first[3];
        small.begin_frame();
        {
            GroundCache::Sampler a(small);
            a.lit(0.37, 0.41, 0.01, first);
        }
        for (int f = 0; f < 40; ++f) {
            small.begin_frame();
            GroundCache::Sampler a(small);
            double c[3];
            a.lit(100.0 + f * 50.0, -200.0, 0.01, c); // somewhere new each frame
            small.evict();
        }
        CHECK(small.stats().tiles * GroundCache::kTileBytes <= 20 * GroundCache::kTileBytes);
        CHECK(small.stats().tiles_evicted > 0);
        small.begin_frame();
        GroundCache::Sampler a(small);
        double again[3];
        a.lit(0.37, 0.41, 0.01, again);
        for (int c = 0; c < 3; ++c) {
            CHECK(again[c] == first[c]);
        }
    }

    // Four threads filling the same new ground at once agree with one thread doing it alone.
    {
        GroundCache shared(scene, 0);
        shared.begin_frame(1 << 30);
        std::vector<double> results(4 * 300 * 3);
        std::vector<std::thread> threads;
        for (int t = 0; t < 4; ++t) {
            threads.emplace_back([&, t] {
                GroundCache::Sampler s(shared);
                for (int k = 0; k < 300; ++k) {
                    s.lit(-5.0 + k * 0.037, 7.0 - k * 0.029, 0.006 + k * 1e-4, &results[(t * 300 + k) * 3]);
                }
            });
        }
        for (auto &th : threads) {
            th.join();
        }
        GroundCache alone(scene, 0);
        alone.begin_frame(1 << 30);
        GroundCache::Sampler s(alone);
        bool same = true;
        for (int k = 0; k < 300; ++k) {
            double c[3];
            s.lit(-5.0 + k * 0.037, 7.0 - k * 0.029, 0.006 + k * 1e-4, c);
            for (int t = 0; t < 4; ++t) {
                for (int ch = 0; ch < 3; ++ch) {
                    same = same && results[(t * 300 + k) * 3 + ch] == c[ch];
                }
            }
        }
        CHECK(same);
    }

    // prepare(): the tiles a frame reads, gathered ahead (tiles_for) and built across a pool, are
    // the tiles drawing then reads — it builds none of its own — with the same colours as tiles
    // built on demand. Negative coordinates included: the keys round-trip.
    {
        GroundCache pre(scene, 0);
        pre.begin_frame(1 << 30);
        std::vector<GroundCache::Key> required;
        std::vector<GroundCache::Key> optional;
        const auto point = [](int k, double &n, double &e, double &fp) {
            n = -3.0 + k * 0.05;
            e = -7.0 + k * 0.031;
            fp = 0.01 + k * 1e-4;
        };
        for (int k = 0; k < 200; ++k) {
            double n, e, fp;
            point(k, n, e, fp);
            GroundCache::tiles_for(n, e, fp, required, optional);
        }
        skysim::core::ThreadPool helpers(3);
        pre.prepare(required, optional, &helpers);
        const uint64_t built = pre.stats().tiles_built;
        CHECK(built > 0);
        GroundCache lazy(scene, 0);
        lazy.begin_frame(1 << 30);
        GroundCache::Sampler a(pre);
        GroundCache::Sampler b(lazy);
        bool same = true;
        for (int k = 0; k < 200; ++k) {
            double n, e, fp;
            point(k, n, e, fp);
            double ca[3];
            double cb[3];
            a.lit(n, e, fp, ca);
            b.lit(n, e, fp, cb);
            same = same && ca[0] == cb[0] && ca[1] == cb[1] && ca[2] == cb[2];
        }
        CHECK(same);
        CHECK(pre.stats().tiles_built == built);
        CHECK(lazy.stats().tiles_built == built);
    }

    // A cold frame builds the tiles it must and, of the lighter level, only what those left of the
    // frame's budget: the first frame a camera draws cost twice what drawing it without the cache
    // does, and camera.jpg's first request gave up on it (a 404 in a Debug build). What a frame put
    // off it says (deferred()); the frames after build it a budget at a time until nothing is.
    {
        std::vector<GroundCache::Key> required;
        std::vector<GroundCache::Key> optional;
        for (int k = 0; k < 4000; ++k) { // a frame's spread of points and footprints: both levels
            GroundCache::tiles_for(-40.0 + 0.137 * k, 25.0 - 0.0655 * k, 0.004 * std::pow(1.0009, k),
                                   required, optional);
        }
        std::vector<GroundCache::Key> must = required;
        std::sort(must.begin(), must.end());
        must.erase(std::unique(must.begin(), must.end()), must.end());
        std::vector<GroundCache::Key> extra = optional;
        std::sort(extra.begin(), extra.end());
        extra.erase(std::unique(extra.begin(), extra.end()), extra.end());
        std::vector<GroundCache::Key> only_optional;
        std::set_difference(extra.begin(), extra.end(), must.begin(), must.end(),
                            std::back_inserter(only_optional));
        const size_t r = must.size();
        const size_t o = only_optional.size();
        constexpr size_t kSpare = 10; // the budget beyond the required tiles in the first frame
        CHECK(r > 0 && o > 3 * kSpare);
        const int budget = static_cast<int>(r + kSpare);

        GroundCache cold(scene, 0);
        cold.begin_frame(budget);
        std::vector<GroundCache::Key> req = required;
        std::vector<GroundCache::Key> opt = optional;
        cold.prepare(req, opt, nullptr);
        CHECK(cold.stats().tiles_built == r + kSpare); // all it must, the budget's spare and no more
        CHECK(cold.deferred());
        // The next frames build none of the required again and the rest of the lighter level a
        // budget at a time; once nothing is put off, a frame says so.
        size_t frames = 1;
        while (cold.deferred() && frames < 100) {
            cold.begin_frame(budget);
            CHECK(!cold.deferred()); // a new frame has put nothing off yet
            req = required;
            opt = optional;
            const uint64_t before = cold.stats().tiles_built;
            cold.prepare(req, opt, nullptr);
            CHECK(cold.stats().tiles_built - before <= static_cast<uint64_t>(budget));
            ++frames;
        }
        CHECK(!cold.deferred());
        CHECK(cold.stats().tiles_built == r + o);
        CHECK(frames == 2 + (o - kSpare - 1) / static_cast<size_t>(budget));

        // With the budget for all of it, nothing is put off; a lighter-level tile asked for while
        // drawing is put off once the frame's budget is spent, but not once it is sealed (no frame
        // builds an optional tile then, so there is nothing to wait for).
        GroundCache roomy(scene, 0);
        roomy.begin_frame(1 << 30);
        req = required;
        opt = optional;
        roomy.prepare(req, opt, nullptr);
        CHECK(!roomy.deferred());
        GroundCache lazy(scene, 0);
        lazy.begin_frame(0);
        {
            GroundCache::Sampler s(lazy);
            double c[3];
            s.lit(3.3, -7.1, 0.03125 * std::pow(2.0, 0.3), c); // between two levels: wants the lighter
        }
        CHECK(lazy.deferred());
        lazy.begin_frame(0);
        lazy.seal();
        {
            GroundCache::Sampler s(lazy);
            double c[3];
            s.lit(-13.3, 17.1, 0.03125 * std::pow(2.0, 0.3), c);
        }
        CHECK(!lazy.deferred());
    }

    // The rasteriser with the cache draws the picture without it, to within a byte or two: looking
    // straight down at the ground and the building's roof, and obliquely across the city. Once the
    // cache is warm the picture does not depend on the thread count.
    skysim::render::CameraConfig cc;
    cc.width = 320;
    cc.height = 180;
    cc.fov_deg = 81.0;
    cc.pitch_deg = -90.0;
    skysim::core::ThreadPool pool(3);
    for (const auto &[pitch, position] : {std::pair{-90.0, skysim::core::Vec3{20.0, 0.0, -40.0}},
                                          std::pair{-20.0, skysim::core::Vec3{-60.0, 0.0, -25.0}}}) {
        cc.pitch_deg = pitch;
        const skysim::render::Camera camera(cc, position, {1.0, 0.0, 0.0, 0.0});
        const skysim::render::Rasterizer raster(cc);
        std::vector<int32_t> plain_surface;
        std::vector<int32_t> cached_surface;
        const auto plain = raster.render(*scene, camera, nullptr, &plain_surface);
        GroundCache warm(scene, 0);
        skysim::render::Image cached;
        for (int f = 0; f < 30; ++f) { // until the lighter levels are built too
            cached = raster.render(*scene, camera, &pool, &cached_surface, true, nullptr, &warm);
        }
        CHECK(!warm.deferred());
        int max_diff = 0;
        const double mean = mean_abs_diff(plain, cached, &max_diff);
        std::printf("test_render: pitch %.0f: cached vs direct mean %.3f, max %d levels\n", pitch, mean,
                    max_diff);
        CHECK(mean < 1.5);
        CHECK(plain_surface == cached_surface);
        const auto serial = raster.render(*scene, camera, nullptr, nullptr, true, nullptr, &warm);
        CHECK(serial.rgb == cached.rgb);
    }
}

// A vehicle that holds still is drawn again until its frame had every ground tile it asked for,
// and only then re-sent as it is: its cold first frame — the tiles it needed, the lighter level
// put off (GroundCache::deferred) — is not the picture it keeps. The frames are the ones a
// Rasterizer with a cache of its own draws from the same place: the first, then until none puts
// anything off.
void test_still_camera_settles() {
    using namespace std::chrono_literals;
    using skysim::render::GroundCache;
    skysim::render::CameraConfig cc;
    cc.width = 640;
    cc.height = 360;
    cc.fov_deg = 78.0;
    cc.pitch_deg = -20.0; // oblique: many tiles of both levels, more than a frame builds
    const auto scene = skysim::render::load_scene("", 1);
    const skysim::core::Vec3 position{-60.0, 0.0, -25.0};
    const skysim::core::Quat level{1.0, 0.0, 0.0, 0.0};
    constexpr size_t kCacheBytes = 64u << 20;

    const skysim::render::Camera camera(cc, position, level);
    const skysim::render::Rasterizer raster(cc);
    skysim::core::ThreadPool pool(2);
    GroundCache cache(scene, kCacheBytes);
    skysim::render::Image image = raster.render(*scene, camera, &pool, nullptr, true, nullptr, &cache);
    const uint64_t cold_tiles = cache.stats().tiles_built;
    CHECK(cache.deferred()); // the case in point
    uint64_t frames = 1;
    while (cache.deferred() && frames < 50) {
        cache.evict();
        image = raster.render(*scene, camera, &pool, nullptr, true, nullptr, &cache);
        ++frames;
    }
    CHECK(!cache.deferred() && frames >= 2);
    std::printf(
        "test_render: a still oblique 640x360 camera settles in %llu frames (cold frame %llu tiles)\n",
        static_cast<unsigned long long>(frames), static_cast<unsigned long long>(cold_tiles));

    skysim::render::RenderService::Config cfg;
    cfg.camera = cc;
    cfg.scene = scene;
    cfg.fps = 50.0;
    cfg.threads = 2;
    cfg.background_priority = false;
    cfg.ground_cache_bytes = kCacheBytes;
    const auto settled = skysim::render::encode_jpeg(image, cfg.quality);
    skysim::render::RenderService service(cfg);
    skysim::render::RenderService::Pose pose;
    pose.vehicle_id = 4;
    pose.position_ned = position;
    pose.quat_ned_frd = level;
    service.publish_poses({pose});
    // Generous waits: a cold 640x360 frame is a few seconds in the -O0 coverage build. One deadline
    // for the whole convergence, each wait cut to what is left of it, and a wait that brings nothing
    // newer — a service that stopped publishing — ends the test with where it stopped, rather than
    // failing the same check hundreds of times over.
    const auto give_up = std::chrono::steady_clock::now() + 120s;
    const auto stopped = [&](const char *why, uint64_t seq) {
        const auto s = service.stats();
        std::printf("test_render: still camera: %s (last frame seq %llu, %llu drawn, %llu re-sent)\n", why,
                    static_cast<unsigned long long>(seq), static_cast<unsigned long long>(s.frames_drawn),
                    static_cast<unsigned long long>(s.frames_reused));
        CHECK(false);
    };
    auto frame = service.frame(4, 0, 30000ms);
    if (frame.jpeg.empty()) {
        stopped("no first frame", frame.seq);
        return;
    }
    while (service.stats().frames_reused == 0) {
        const auto left =
            std::chrono::duration_cast<std::chrono::milliseconds>(give_up - std::chrono::steady_clock::now());
        if (left.count() <= 0) {
            stopped("nothing re-sent within 120 s", frame.seq);
            return;
        }
        const auto next = service.frame(4, frame.seq, std::min(left, std::chrono::milliseconds(10000)));
        if (next.seq == frame.seq) {
            stopped("no newer frame within the wait", frame.seq);
            return;
        }
        frame = next;
    }
    const auto stats = service.stats();
    CHECK(stats.frames_reused > 0);
    CHECK(stats.frames_drawn == frames); // drawn while a frame put tiles off, not once more
    frame = service.frame(4, frame.seq, 10000ms);
    CHECK(frame.jpeg == settled); // the warm picture is the one re-sent
}

// A view whose tiles do not fit the ground cache is not drawn again and again from a vehicle that
// holds still. With 1 MiB (128 tiles) a 640x360 oblique view needs far more than it keeps: every
// frame builds some of it, evicts others and puts the lighter level off again, so deferred() stays
// true for good and the camera redrew the same picture at its frame rate without ever having a
// whole one. refinable() says such a frame could not be finished; the service keeps its picture.
void test_unfit_view_is_resent() {
    using namespace std::chrono_literals;
    using skysim::render::GroundCache;
    skysim::render::CameraConfig cc;
    cc.width = 640;
    cc.height = 360;
    cc.fov_deg = 78.0;
    cc.pitch_deg = -20.0;
    const auto scene = skysim::render::load_scene("", 1);
    const skysim::core::Vec3 position{-60.0, 0.0, -25.0};
    const skysim::core::Quat level{1.0, 0.0, 0.0, 0.0};
    const skysim::render::Camera camera(cc, position, level);
    const skysim::render::Rasterizer raster(cc);
    skysim::core::ThreadPool pool(2);
    {
        GroundCache small(scene, 1u << 20);
        raster.render(*scene, camera, &pool, nullptr, true, nullptr, &small);
        small.evict();
        CHECK(small.deferred() && !small.refinable());
        // A later frame from the same place is no better off: it still puts tiles off.
        raster.render(*scene, camera, &pool, nullptr, true, nullptr, &small);
        small.evict();
        CHECK(small.deferred() && !small.refinable());
    }
    {
        GroundCache roomy(scene, 64u << 20);
        raster.render(*scene, camera, &pool, nullptr, true, nullptr, &roomy);
        roomy.evict();
        CHECK(roomy.deferred() && roomy.refinable()); // it fits: the next frames refine it
        GroundCache unbounded(scene, 0);
        raster.render(*scene, camera, &pool, nullptr, true, nullptr, &unbounded);
        unbounded.evict();
        CHECK(unbounded.refinable());
    }

    skysim::render::RenderService::Config cfg;
    cfg.camera = cc;
    cfg.scene = scene;
    cfg.fps = 50.0;
    cfg.threads = 2;
    cfg.background_priority = false;
    cfg.ground_cache_bytes = 1u << 20;
    skysim::render::RenderService service(cfg);
    skysim::render::RenderService::Pose pose;
    pose.vehicle_id = 4;
    pose.position_ned = position;
    pose.quat_ned_frd = level;
    service.publish_poses({pose});
    auto frame = service.frame(4, 0, 30000ms);
    CHECK(!frame.jpeg.empty());
    const auto give_up = std::chrono::steady_clock::now() + 60s;
    while (!frame.jpeg.empty() && service.stats().frames_reused == 0 &&
           std::chrono::steady_clock::now() < give_up) {
        const auto next = service.frame(4, frame.seq, 5000ms);
        if (next.seq == frame.seq) {
            break;
        }
        frame = next;
    }
    const auto stats = service.stats();
    std::printf("test_render: a view that does not fit a 1 MiB ground cache: %llu drawn, %llu re-sent\n",
                static_cast<unsigned long long>(stats.frames_drawn),
                static_cast<unsigned long long>(stats.frames_reused));
    CHECK(stats.frames_reused > 0 && stats.frames_drawn <= 2);
}

// The ground the camera sees through a mesh that lies below it is prefetched like any other: the
// prepass reads the ground there, as shade_band does (the plane wins over a triangle behind it). A
// basement in a scanned tile used to hide its pixels from the prepass, so a cold frame built that
// ground inside the bands instead of across the pool. What the prepass gathered shows in
// deferred(): it puts off the lighter-level tiles the frame has no budget for, and only what it
// gathered. A roof above the ground still hides it: the view is not gathered at all.
void test_buried_mesh_prefetch() {
    using skysim::core::World;
    using skysim::render::GroundCache;
    skysim::render::CameraConfig cc;
    cc.width = 640;
    cc.height = 360;
    cc.fov_deg = 78.0;
    cc.pitch_deg = -20.0;
    const skysim::core::Vec3 position{-60.0, 0.0, -25.0};
    const skysim::core::Quat level{1.0, 0.0, 0.0, 0.0};
    const skysim::render::Camera camera(cc, position, level);
    const skysim::render::Rasterizer raster(cc);
    skysim::core::ThreadPool pool(2);
    // A square sheet 6 km across at NED depth z, in view; `slope` metres higher along its north edge.
    const auto sheet = [](double z, double slope = 0.0) {
        std::vector<World::Triangle> tris(2);
        tris[0].a = {-3000.0, -3000.0, z};
        tris[0].b = {3000.0, -3000.0, z - slope};
        tris[0].c = {3000.0, 3000.0, z - slope};
        tris[1].a = {-3000.0, -3000.0, z};
        tris[1].b = {3000.0, 3000.0, z - slope};
        tris[1].c = {-3000.0, 3000.0, z};
        auto scene = std::make_shared<skysim::render::RasterScene>();
        scene->build(std::move(tris));
        return scene;
    };
    struct Result {
        bool deferred;
        uint64_t built;
        std::vector<int32_t> surface;
    };
    const auto draw = [&](const std::shared_ptr<const skysim::render::RasterScene> &scene) {
        GroundCache cache(scene, 64u << 20);
        std::vector<int32_t> surface;
        raster.render(*scene, camera, &pool, &surface, true, nullptr, &cache);
        return Result{cache.deferred(), cache.stats().tiles_built, std::move(surface)};
    };
    const auto bare = draw(skysim::render::load_scene("", 1));
    const auto basement_scene = sheet(3.0); // 3 m below the ground plane
    CHECK(basement_scene->triangle_count() == 2);
    const auto basement = draw(basement_scene);
    const auto roof_scene = sheet(-8.0, 0.5); // 8 m above it, under the camera
    CHECK(roof_scene->triangle_count() == 2 && !roof_scene->frame_of(0).flat_roof());
    const auto roof = draw(roof_scene);
    const auto flat_scene = sheet(-8.0);
    CHECK(flat_scene->frame_of(0).flat_roof());
    const auto flat = draw(flat_scene);
    std::printf(
        "test_render: prefetch: bare ground %llu tiles (deferred %d), basement %llu (%d), roof %llu (%d), "
        "flat roof %llu (%d)\n",
        static_cast<unsigned long long>(bare.built), bare.deferred,
        static_cast<unsigned long long>(basement.built), basement.deferred,
        static_cast<unsigned long long>(roof.built), roof.deferred,
        static_cast<unsigned long long>(flat.built), flat.deferred);
    CHECK(bare.deferred && bare.built > 0); // the case in point
    CHECK(basement.deferred);               // gathered as the bare ground's is
    // Level as it is, the basement is no roof: the ground over it is what is drawn.
    CHECK(!basement_scene->frame_of(0).flat_roof());
    CHECK(basement.surface == bare.surface && basement.built == bare.built);
    CHECK(!roof.deferred);                  // a roof in front of the ground: nothing gathered for it
    CHECK(flat.deferred && flat.built > roof.built); // but a flat one is itself in the cache (TASK-4039)
}

// What a patch can ask for is checked at the API's bounds, the sizes it implies included, and a draw
// size is held to one aspect-ratio rule at startup and over the API.
void test_camera_settings_checks() {
    using skysim::render::CameraSettingsPatch;
    using skysim::render::same_aspect_ratio;
    CHECK(same_aspect_ratio(1920, 1080, 1920, 1080) && same_aspect_ratio(640, 360, 1920, 1080));
    CHECK(same_aspect_ratio(640, 363, 1920, 1080)); // 0.8 % off: --camera-draw-size takes it
    CHECK(same_aspect_ratio(17, 10, 1920, 1080));   // one side given, the other rounded to the pixel
    CHECK(!same_aspect_ratio(640, 300, 1920, 1080) && !same_aspect_ratio(640, 0, 1920, 1080));
    CHECK(!same_aspect_ratio(0, 0, 1920, 1080) && !same_aspect_ratio(640, 360, 0, 0));

    skysim::render::RenderService::Config cfg;
    cfg.camera.width = 1920;
    cfg.camera.height = 1080;
    cfg.scene = skysim::render::load_scene("", 1);
    cfg.fps = 10.0;
    cfg.threads = 1;
    cfg.background_priority = false;
    std::string error;

    // A side inferred from the other is bounded too: 16x2160 with a draw width of 3840 would draw
    // 3840 x 518400 (5.9 GB of RGB), and the same the other way round. Nothing is changed.
    {
        skysim::render::RenderService service(cfg);
        CameraSettingsPatch tall;
        tall.picture_width = 16;
        tall.picture_height = 2160;
        tall.normal.width = 3840;
        CHECK(!service.configure(1, tall, &error) && error.find("draw height") != std::string::npos &&
              error.find("518400") != std::string::npos);
        CHECK(!service.check(tall, &error) && error.find("draw height") != std::string::npos);
        CHECK(!service.camera(1).picture_own && service.camera(1).picture_width == 1920);
        CameraSettingsPatch wide;
        wide.picture_width = 3840;
        wide.picture_height = 16;
        wide.normal.height = 2160;
        CHECK(!service.configure(1, wide, &error) && error.find("draw width") != std::string::npos);
        CameraSettingsPatch landing;
        landing.picture_width = 16;
        landing.picture_height = 2160;
        landing.landing.width = 3840;
        CHECK(!service.configure(1, landing, &error) && error.find("draw height") != std::string::npos);
        // A side that lands in bounds is fine, whatever the picture: 640 for 1920x1080 is 640x360.
        CameraSettingsPatch half;
        half.normal.width = 640;
        const auto cam = service.configure(1, half, &error);
        CHECK(cam && cam->normal.width == 640 && cam->normal.height == 360 && cam->normal_own);
    }
    {
        skysim::render::RenderService service(cfg); // the width inferred from a height alone
        CameraSettingsPatch by_height;
        by_height.normal.height = 540;
        const auto cam = service.configure(1, by_height, &error);
        CHECK(cam && cam->normal.width == 960 && cam->normal.height == 540);
    }
    {
        // A height given alone is rounded to a width the same way, and what it rounds to is accepted:
        // 33 high on a 1080x1920 picture is 19 wide (18.56), which is 33.78 high at that picture's
        // shape — more than half a pixel off the height, but under half a pixel off the width.
        skysim::render::RenderService service(cfg);
        CameraSettingsPatch portrait;
        portrait.picture_width = 1080;
        portrait.picture_height = 1920;
        portrait.normal.height = 33;
        const auto cam = service.configure(1, portrait, &error);
        CHECK(cam && cam->normal.width == 19 && cam->normal.height == 33);
        CHECK(skysim::render::same_aspect_ratio(19, 33, 1080, 1920));
        CHECK(!skysim::render::same_aspect_ratio(21, 33, 1080, 1920)); // 3 px wider is another shape
        CameraSettingsPatch narrow = portrait; // and a width alone: 17 wide is 30.2, so 30 high
        narrow.normal = {};
        narrow.normal.width = 17;
        const auto again = service.configure(2, narrow, &error);
        CHECK(again && again->normal.width == 17 && again->normal.height == 30);
    }

    // A fleet the command line accepted — 640x363 at 1920x1080, 0.8 % off — is one the API leaves
    // alone: a POST of the rate and a DELETE both succeed instead of refusing it.
    {
        auto fleet = cfg;
        fleet.draw_width = 640;
        fleet.draw_height = 363;
        skysim::render::RenderService service(fleet);
        CameraSettingsPatch rate;
        rate.normal.fps = 5.0;
        CHECK(service.configure(1, rate, &error).has_value());
        CameraSettingsPatch reset;
        reset.reset = true;
        const auto cam = service.configure(1, reset, &error);
        CHECK(cam && cam->normal == (skysim::render::CameraMode{640, 363, 10.0, 0}) && !cam->normal_own);
        CameraSettingsPatch off;
        off.normal.width = 640;
        off.normal.height = 300; // really another shape
        CHECK(!service.configure(1, off, &error) && error.find("aspect") != std::string::npos);
    }

    // What GET reports for a mode that draws at the picture's size is a number, not a setting of the
    // vehicle's: sent back, it must not pin the size. The vehicle goes on drawing at its picture's.
    {
        skysim::render::RenderService service(cfg);
        const auto before = service.camera(1);
        CHECK(before.normal.width == 1920 && before.normal.height == 1080 && !before.normal_own);
        CameraSettingsPatch replay; // GET's "normal" as it came, and the picture resized with it
        replay.normal.width = before.normal.width;
        replay.normal.height = before.normal.height;
        replay.normal.fps = before.normal.fps;
        replay.normal.bitrate_kbps = before.normal.bitrate_kbps;
        replay.picture_width = 1280;
        replay.picture_height = 960;
        auto cam = service.configure(1, replay, &error);
        CHECK(cam && cam->picture_width == 1280 && cam->normal.width == 1280 && cam->normal.height == 960);
        CameraSettingsPatch plain; // ... and in two steps: the replay first, then the picture alone
        plain.normal = replay.normal;
        skysim::render::RenderService second(cfg);
        CHECK(second.configure(1, plain, &error).has_value());
        CameraSettingsPatch resize;
        resize.picture_width = 1280;
        resize.picture_height = 960;
        cam = second.configure(1, resize, &error);
        CHECK(cam && cam->normal.width == 1280 && cam->normal.height == 960);
        // A draw size that differs is a request, and is the vehicle's own from then on.
        CameraSettingsPatch own;
        own.normal.width = 640;
        own.normal.height = 480;
        cam = second.configure(1, own, &error);
        CHECK(cam && cam->normal.width == 640 && cam->normal.height == 480);
        CHECK(second.configure(1, own, &error).has_value()); // the same again: nothing new
        CameraSettingsPatch back;
        back.picture_width = 1920;
        back.picture_height = 1080;
        CHECK(!second.configure(1, back, &error) && error.find("aspect") != std::string::npos);
    }
}

// With no vehicle and nobody asking, the render thread waits with no deadline. The first vehicle
// ends that wait, so its mode is followed — a vehicle that climbs near its dock before anyone
// asks for a frame is on the landing camera, as GET .../camera and an RTSP DESCRIBE say — and
// not only from the first request.
void test_first_vehicle_follows_modes() {
    using namespace std::chrono_literals;
    skysim::render::RenderService::Config cfg;
    cfg.camera.width = 128;
    cfg.camera.height = 72;
    cfg.scene = skysim::render::load_scene("", 1);
    cfg.fps = 20.0;
    cfg.threads = 1;
    cfg.background_priority = false;
    cfg.landing = {0, 0, 10.0, 0};
    cfg.landing_radius_m = 20.0;
    cfg.landing_height_m = 30.0;
    skysim::render::RenderService service(cfg);
    std::this_thread::sleep_for(300ms); // the thread has found nothing to do and parked
    skysim::render::RenderService::Pose pose;
    pose.vehicle_id = 1;
    pose.position_ned = {0.0, 0.0, -10.0}; // 10 m up over its dock (home 0, 0): in the landing zone
    service.publish_poses({pose});
    bool landing = false;
    for (int i = 0; i < 150 && !landing; ++i) {
        landing = service.camera(1).landing_active;
        std::this_thread::sleep_for(20ms);
    }
    CHECK(landing); // nobody asked for a frame
    CHECK(service.stats().frames_drawn == 0);
}

// --- TASK-2661: per-vehicle camera modes and the landing camera ------------------------------

// A JPEG's picture size, from its SOF0 or SOF2 marker; 0x0 when there is none.
std::pair<int, int> jpeg_size(const std::vector<uint8_t> &jpeg) {
    for (size_t i = 2; i + 9 < jpeg.size();) {
        if (jpeg[i] != 0xFF) {
            return {0, 0};
        }
        const uint8_t marker = jpeg[i + 1];
        const size_t length = (static_cast<size_t>(jpeg[i + 2]) << 8) | jpeg[i + 3];
        if (marker == 0xC0 || marker == 0xC2) {
            return {(jpeg[i + 7] << 8) | jpeg[i + 8], (jpeg[i + 5] << 8) | jpeg[i + 6]};
        }
        i += 2 + length;
    }
    return {0, 0};
}

// After POST .../camera changes a vehicle's picture size, camera.jpg never hands out a frame of the
// old size — not even one that was being drawn while the size changed (it is dropped, not
// published). A frame is in flight much of the time here (60 fps, two threads), so a race that let
// one through would show within these rounds.
void test_picture_size_change() {
    using namespace std::chrono_literals;
    skysim::render::RenderService::Config cfg;
    cfg.camera.width = 320;
    cfg.camera.height = 180;
    cfg.scene = skysim::render::load_scene("", 1);
    cfg.fps = 60.0;
    cfg.threads = 2;
    cfg.background_priority = false;
    cfg.ground_cache_bytes = 16u << 20;
    skysim::render::RenderService service(cfg);
    skysim::render::RenderService::Pose pose;
    pose.vehicle_id = 3;
    pose.position_ned = {0.0, 0.0, -20.0};
    service.publish_poses({pose}); // in the fleet before anything asks
    std::atomic<bool> stop{false};
    std::thread mover([&] { // moving, so every frame is drawn rather than re-sent
        for (int k = 0; !stop.load(); ++k) {
            pose.position_ned = {0.001 * k, 0.0, -20.0};
            service.publish_poses({pose});
            std::this_thread::sleep_for(2ms);
        }
    });
    // In the fleet, and drawn once, before the rounds start.
    for (int i = 0; i < 200 && service.frame(3, 0, 50ms).jpeg.empty(); ++i) {
        std::this_thread::sleep_for(5ms);
    }
    int wrong = 0;
    int rounds = 0;
    for (int k = 0; k < 40; ++k) {
        const int width = k % 2 == 0 ? 320 : 256;
        const int height = k % 2 == 0 ? 180 : 144;
        skysim::render::CameraSettingsPatch size;
        size.picture_width = width;
        size.picture_height = height;
        std::string error;
        CHECK(service.configure(3, size, &error).has_value());
        // Every change but the first (to the fleet's own size) is a new picture revision, and every
        // frame after it is stamped with the revision it was drawn for: the one the intrinsics name.
        const uint64_t revision = service.camera(3).picture_revision;
        if (revision != static_cast<uint64_t>(k)) {
            ++wrong;
            std::printf("test_render: round %d: picture revision %llu, want %d\n", k,
                        static_cast<unsigned long long>(revision), k);
        }
        // The next frame after the change, and two more.
        uint64_t seq = 0;
        for (int f = 0; f < 3; ++f) {
            const auto t0 = std::chrono::steady_clock::now();
            const auto frame = service.frame(3, seq, 2000ms);
            if (frame.jpeg.empty()) {
                ++wrong;
                if (wrong <= 2) {
                    std::printf(
                        "test_render: round %d frame %d: none after %.0f ms (drawn %llu)\n", k, f,
                        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0)
                            .count(),
                        static_cast<unsigned long long>(service.stats().frames_drawn));
                }
                break;
            }
            seq = frame.seq;
            const auto got = jpeg_size(frame.jpeg);
            if (frame.picture_revision != revision) {
                ++wrong;
                if (wrong <= 3) {
                    std::printf("test_render: round %d frame %d: revision %llu, want %llu\n", k, f,
                                static_cast<unsigned long long>(frame.picture_revision),
                                static_cast<unsigned long long>(revision));
                }
            }
            if (got != std::pair<int, int>{width, height}) {
                ++wrong;
                if (wrong <= 3) {
                    std::printf("test_render: round %d frame %d: %dx%d, want %dx%d\n", k, f, got.first,
                                got.second, width, height);
                }
            }
        }
        ++rounds;
    }
    stop = true;
    mover.join();
    std::printf("test_render: %d picture-size changes, %d frame(s) of the wrong size\n", rounds, wrong);
    CHECK(wrong == 0);
    CHECK(service.camera(3).picture_revision == 39); // 40 settings, the first the fleet's own size
}

// A frame drawn at the old picture size while POST .../camera changes it is dropped, not published
// — made to happen on every round, not left to chance. Vehicle 1 (video) and vehicle 2 (JPEG) are
// both due in every pass (a rate of 1000 fps is a period inside the scheduler's slack), 1 first.
// Vehicle 1's video sink runs on the render thread between the two draws, so a size change made
// there lands after the pass took its picture sizes and before vehicle 2's frame is published:
// exactly the frame in flight. In the pass after, before vehicle 2 is drawn again, what camera.jpg
// holds for it must be nothing: a frame there is the stale one.
void test_stale_frame_dropped() {
    using namespace std::chrono_literals;
    using skysim::render::RenderService;
    RenderService::Config cfg;
    cfg.camera.width = 160;
    cfg.camera.height = 90;
    cfg.scene = skysim::render::load_scene("", 1);
    cfg.fps = 1000.0;
    cfg.threads = 1;
    cfg.background_priority = false;
    cfg.demand_window_s = 60.0;
    constexpr int kRounds = 30;
    std::atomic<RenderService *> service_ptr{nullptr};
    std::atomic<bool> go{false};
    std::atomic<int> rounds{0};
    std::atomic<int> leaked{0};
    std::atomic<int> exercised{0};
    // Render thread only, from here on.
    bool pending = false;
    uint64_t work_at_change = 0;
    cfg.video_sink = [&](uint32_t id, std::shared_ptr<const skysim::render::Image>, double,
                         std::chrono::steady_clock::time_point, const skysim::render::CameraMode &) {
        RenderService *service = service_ptr.load();
        if (id != 1 || service == nullptr || !go.load()) {
            return;
        }
        const auto camera = service->camera(2);
        const uint64_t work = camera.frames_drawn + camera.frames_reused;
        if (pending) {
            // Vehicle 2's frame of the pass that changed its size: dropped, so nothing is stored.
            if (!service->frame(2, 0, 0ms).jpeg.empty()) {
                ++leaked;
            }
            // And vehicle 2 did have its turn in that pass: the race was run, not skipped.
            if (work > work_at_change) {
                ++exercised;
            }
            pending = false;
            ++rounds;
        }
        if (rounds.load() < kRounds) {
            skysim::render::CameraSettingsPatch size;
            size.picture_width = rounds.load() % 2 == 0 ? 128 : 160;
            size.picture_height = rounds.load() % 2 == 0 ? 72 : 90;
            std::string error;
            CHECK(service->configure(2, size, &error).has_value());
            work_at_change = work;
            pending = true;
        }
    };
    RenderService service(cfg);
    RenderService::Pose pose;
    pose.position_ned = {0.0, 0.0, -20.0};
    pose.vehicle_id = 1;
    RenderService::Pose other = pose;
    other.vehicle_id = 2;
    service.publish_poses({pose, other});
    service_ptr = &service;
    service.want_video(1);
    for (int i = 0; i < 400 && service.frame(2, 0, 50ms).jpeg.empty(); ++i) {
    }
    go = true;
    for (int i = 0; i < 600 && rounds.load() < kRounds; ++i) {
        std::this_thread::sleep_for(100ms);
    }
    go = false;
    std::printf("test_render: %d size changes in a pass, %d with a frame of the old size stored, %d with "
                "vehicle 2 in the pass\n",
                rounds.load(), leaked.load(), exercised.load());
    CHECK(rounds.load() == kRounds);
    CHECK(leaked.load() == 0);
    CHECK(exercised.load() == kRounds);
}

// The rate /metrics reports for a viewer that leaves between two passes. Two cameras are watched, one
// of them is not asked for again and its demand lapses (0.3 s), and the next frame is not due until
// 2.5 s: no pass ends the step the demand lapses in, so the step is booked when the watched set
// changes (note_watched) — about 0.5 s of two vehicles and the rest of one, not all of it as two.
void test_rate_when_a_viewer_leaves() {
    using namespace std::chrono_literals;
    skysim::render::RenderService::Config cfg;
    cfg.camera.width = 64;
    cfg.camera.height = 36;
    cfg.scene = skysim::render::load_scene("", 1);
    cfg.fps = 0.4; // a frame every 2.5 s
    cfg.threads = 1;
    cfg.background_priority = false;
    cfg.demand_window_s = 0.3;
    skysim::render::RenderService service(cfg);
    skysim::render::RenderService::Pose pose;
    pose.vehicle_id = 1;
    pose.position_ned = {0.0, 0.0, -10.0};
    skysim::render::RenderService::Pose other = pose;
    other.vehicle_id = 2;
    service.publish_poses({pose, other});
    CHECK(!service.frame(1, 0, 30000ms).jpeg.empty()); // pass 1: vehicle 1 alone starts the run
    CHECK(!service.frame(2, 0, 30000ms).jpeg.empty()); // pass 2: vehicle 2 joins, asked for once
    const auto joined = std::chrono::steady_clock::now();
    // Vehicle 1 stays asked for; vehicle 2's demand lapses. Its frame (and the first window) is due
    // when vehicle 1's next one is, 2.5 s after pass 1.
    for (int i = 0; i < 200 && service.stats().fps == 0.0; ++i) {
        service.frame(1, 0, 0ms);
        std::this_thread::sleep_for(50ms);
    }
    const double fps = service.stats().fps;
    const double span = std::chrono::duration<double>(std::chrono::steady_clock::now() - joined).count();
    std::printf("test_render: a camera that left %.1f s into a step of two: reported %.3f fps each\n", span,
                fps);
    // Frames over vehicle-seconds: 2 frames (vehicle 2's first, vehicle 1's second) in about 3.1
    // vehicle-seconds, 0.65. Counting the whole step as two vehicles makes it 4.9: 0.41.
    CHECK(fps > 0.53);
    CHECK(fps < 0.9);
}

// The ground cache is trimmed only once it holds more than its capacity. A view whose tiles fit it,
// even only just — more than the 90 % a trim leaves — is refined to the end: the older tiles go
// first and the few of its own that a trim takes are built again by the next frame. One that does
// not fit is not.
void test_view_that_fits_is_refined() {
    using skysim::render::GroundCache;
    skysim::render::CameraConfig cc;
    cc.width = 640;
    cc.height = 360;
    cc.fov_deg = 78.0;
    cc.pitch_deg = -20.0;
    const auto scene = skysim::render::load_scene("", 1);
    const skysim::render::Camera camera(cc, {-60.0, 0.0, -25.0}, {1.0, 0.0, 0.0, 0.0});
    const skysim::render::Rasterizer raster(cc);
    skysim::core::ThreadPool pool(2);
    // How many tiles the view reads, from a cache without a budget, until nothing is put off.
    GroundCache whole(scene, 0);
    int frames = 0;
    do {
        raster.render(*scene, camera, &pool, nullptr, true, nullptr, &whole);
        ++frames;
    } while (whole.deferred() && frames < 50);
    const size_t tiles = whole.stats().tiles;
    CHECK(!whole.deferred() && tiles > 100);
    // The smallest capacity at which a cold first frame says it can be finished: the tiles it used
    // plus those it put off, which does not depend on the capacity.
    const auto first_frame = [&](size_t capacity_tiles) {
        auto cache = std::make_unique<GroundCache>(scene, capacity_tiles * GroundCache::kTileBytes);
        raster.render(*scene, camera, &pool, nullptr, true, nullptr, cache.get());
        cache->evict();
        return cache;
    };
    const auto can_finish = [&](size_t capacity_tiles) {
        const auto cache = first_frame(capacity_tiles);
        return cache->deferred() && cache->refinable();
    };
    size_t lo = 1;
    size_t hi = 4 * tiles;
    CHECK(!can_finish(lo) && can_finish(hi));
    while (hi - lo > 1) {
        const size_t mid = lo + (hi - lo) / 2;
        (can_finish(mid) ? hi : lo) = mid;
    }
    const size_t fit = hi;
    std::printf("test_render: a view of %zu tiles whole; its first frame counts %zu used and put off\n",
                tiles, fit);
    // About the tiles the view comes to hold, not a ninth more (the 90 % a trim leaves would put it a
    // ninth higher): the cache is trimmed only past its whole capacity. A little over, as what the first
    // frame puts off includes tiles the later ones turn out not to need.
    CHECK(fit >= tiles && fit <= tiles + tiles / 10);
    // At exactly that capacity the cache is never trimmed, though the view is more than the 90 % a
    // trim leaves: it is refined to the end. One tile fewer and it cannot be (can_finish above).
    const auto snug = first_frame(fit);
    CHECK(snug->deferred() && snug->refinable());
    int more = 1;
    while (snug->deferred() && more < 50) {
        raster.render(*scene, camera, &pool, nullptr, true, nullptr, snug.get());
        snug->evict();
        CHECK(snug->refinable());
        ++more;
    }
    CHECK(!snug->deferred());
}

// Test data: a fixed sequence of well-mixed 32-bit numbers, the same on every machine.
class Sequence {
  public:
    uint32_t operator()() { return skysim::render::hash32(++k_); }

  private:
    uint32_t k_{0};
};

// What resize_bilinear computed before TASK-4039: each value the sum of four source values, each
// times both its weights.
skysim::render::Image one_pass_resize(const skysim::render::Image &src, int width, int height) {
    struct Tap {
        int a, b;
        uint32_t w;
    };
    const auto tap = [](int i, int from, int to) {
        const double scale = static_cast<double>(from) / static_cast<double>(to);
        const double x = std::clamp((i + 0.5) * scale - 0.5, 0.0, static_cast<double>(from - 1));
        const int a = std::min(static_cast<int>(x), from - 1);
        return Tap{a, std::min(a + 1, from - 1), static_cast<uint32_t>((x - a) * 256.0 + 0.5)};
    };
    skysim::render::Image out;
    out.width = width;
    out.height = height;
    for (int y = 0; y < height; ++y) {
        const Tap r = tap(y, src.height, height);
        for (int x = 0; x < width; ++x) {
            const Tap c = tap(x, src.width, width);
            for (int k = 0; k < 3; ++k) {
                const auto at = [&](int row, int col) -> uint32_t {
                    return src.rgb[(static_cast<size_t>(row) * src.width + static_cast<size_t>(col)) * 3 +
                                   static_cast<size_t>(k)];
                };
                const uint32_t v = (256 - c.w) * (256 - r.w) * at(r.a, c.a) +
                                   c.w * (256 - r.w) * at(r.a, c.b) + (256 - c.w) * r.w * at(r.b, c.a) +
                                   c.w * r.w * at(r.b, c.b);
                out.rgb.push_back(static_cast<uint8_t>((v + 32768) >> 16));
            }
        }
    }
    return out;
}

// RasterScene's shadow ray against one triangle, as it was before TASK-4039 put rejects in front of
// it: Moller-Trumbore, nothing at ground level, and nothing over a clearing.
bool sun_ray_hits(const skysim::core::World::Triangle &t, const skysim::core::Vec3 &o,
                  const skysim::core::Vec3 &d, const skysim::render::RasterScene::Clearings *clear) {
    using skysim::core::Vec3;
    const auto sub = [](const Vec3 &a, const Vec3 &b) { return Vec3{a[0] - b[0], a[1] - b[1], a[2] - b[2]}; };
    const auto dot = [](const Vec3 &a, const Vec3 &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
    const auto cross = [](const Vec3 &a, const Vec3 &b) {
        return Vec3{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    };
    if (-std::min({t.a[2], t.b[2], t.c[2]}) < 0.05) {
        return false;
    }
    const Vec3 e1 = sub(t.b, t.a), e2 = sub(t.c, t.a), pv = cross(d, e2);
    const double det = dot(e1, pv);
    if (std::fabs(det) < 1e-12) {
        return false;
    }
    const double inv = 1.0 / det;
    const Vec3 tv = sub(o, t.a), qv = cross(tv, e1);
    const double u = dot(tv, pv) * inv, v = dot(d, qv) * inv, along = dot(e2, qv) * inv;
    if (u < 0.0 || u > 1.0 || v < 0.0 || u + v > 1.0 || !(along > 1e-3)) {
        return false;
    }
    return clear == nullptr || std::none_of(clear->begin(), clear->end(), [&](const auto &c) {
               return c.contains(o[0] + d[0] * along, o[1] + d[1] * along);
           });
}

void test_resize() {
    using skysim::render::Image;
    // A 2x2 picture scaled to 4x4: the corners keep their colours, the middle is their blend, and
    // the result does not depend on the pool.
    Image src;
    src.width = 2;
    src.height = 2;
    src.rgb = {0, 0, 0, 200, 0, 0, 0, 200, 0, 200, 200, 0};
    const Image up = skysim::render::resize_bilinear(src, 4, 4);
    CHECK(up.width == 4 && up.height == 4 && up.rgb.size() == 48);
    if (up.rgb.size() != 48) {
        return; // the pixel checks below would read past the end
    }
    CHECK(up.rgb[0] == 0 && up.rgb[1] == 0 && up.rgb[2] == 0);                 // top-left: src (0,0)
    CHECK(up.rgb[(0 * 4 + 3) * 3] == 200 && up.rgb[(0 * 4 + 3) * 3 + 1] == 0); // top-right: src (1,0)
    CHECK(up.rgb[(3 * 4 + 3) * 3] == 200 && up.rgb[(3 * 4 + 3) * 3 + 1] == 200);
    // Pixel (1,1) samples src at (0.25, 0.25): 9/16 of (0,0), 3/16 each of (1,0) and (0,1), 1/16 of (1,1).
    CHECK(std::abs(up.rgb[(1 * 4 + 1) * 3] - (3 * 200 + 200) / 16) <= 1);
    skysim::core::ThreadPool pool(3);
    Image big;
    big.width = 64;
    big.height = 36;
    big.rgb.resize(64 * 36 * 3);
    for (size_t i = 0; i < big.rgb.size(); ++i) {
        big.rgb[i] = static_cast<uint8_t>((i * 37) % 251);
    }
    const Image a = skysim::render::resize_bilinear(big, 192, 108);
    const Image b = skysim::render::resize_bilinear(big, 192, 108, &pool);
    CHECK(a.rgb == b.rgb && a.width == 192 && a.height == 108);
    const Image same = skysim::render::resize_bilinear(big, 64, 36);
    CHECK(same.rgb == big.rgb); // its own size: unchanged
    CHECK(skysim::render::resize_bilinear(Image{}, 10, 10).empty());

    // Byte for byte the picture of the one-pass sum it replaced (TASK-4039), up and down, whole and
    // odd ratios, one-pixel sides, and values at both ends.
    Sequence rng;
    for (const auto &[sw, sh, dw, dh] :
         {std::array{640, 360, 1920, 1080}, std::array{37, 23, 101, 59}, std::array{97, 61, 33, 20},
          std::array{64, 36, 64, 36}, std::array{1, 1, 7, 5}, std::array{5, 1, 13, 4}}) {
        Image from;
        from.width = sw;
        from.height = sh;
        from.rgb.resize(static_cast<size_t>(sw) * static_cast<size_t>(sh) * 3);
        for (uint8_t &v : from.rgb) {
            const uint32_t r = rng();
            v = r % 4 == 0 ? 255 : (r % 4 == 1 ? 0 : static_cast<uint8_t>(r >> 8));
        }
        const Image want = one_pass_resize(from, dw, dh);
        CHECK(skysim::render::resize_bilinear(from, dw, dh).rgb == want.rgb);
        CHECK(skysim::render::resize_bilinear(from, dw, dh, &pool).rgb == want.rgb);
    }
}

// The rejects of TASK-4039 turn away only what would have changed nothing: a shadow ray hits what it
// hits when every triangle is tried, and a roof's edge is as far off, wherever that shows.
void test_rejects_change_nothing() {
    using skysim::core::Vec3;
    using skysim::core::World;
    using skysim::render::WorldTexture;
    Sequence rng;
    const auto uniform = [&rng](double lo, double hi) { return lo + (hi - lo) * (rng() / 4294967296.0); };
    const Vec3 sun = skysim::render::sun_direction();

    std::vector<World::Triangle> tris;
    const auto add = [&tris](const Vec3 &a, const Vec3 &b, const Vec3 &c) {
        World::Triangle t;
        t.a = a;
        t.b = b;
        t.c = c;
        t.is_ground = false;
        tris.push_back(t);
    };
    const auto box = [&add](double n0, double n1, double e0, double e1, double height) {
        const Vec3 low[4] = {{n0, e0, 0.0}, {n0, e1, 0.0}, {n1, e1, 0.0}, {n1, e0, 0.0}};
        Vec3 top[4];
        for (int k = 0; k < 4; ++k) {
            top[k] = {low[k][0], low[k][1], -height};
        }
        for (int k = 0; k < 4; ++k) {
            add(low[k], low[(k + 1) % 4], top[(k + 1) % 4]);
            add(low[k], top[(k + 1) % 4], top[k]);
        }
        add(top[0], top[1], top[2]);
        add(top[0], top[2], top[3]);
    };
    for (int k = 0; k < 40; ++k) { // houses, half of them of two parts under one roof
        const double n = uniform(-60.0, 60.0), e = uniform(-60.0, 60.0);
        const double wide = uniform(3.0, 12.0), deep = uniform(3.0, 12.0), height = uniform(2.5, 30.0);
        box(n, n + wide, e, e + deep, height);
        if (k % 2 == 0) {
            box(n + wide, n + 2.0 * wide, e, e + deep, height);
        }
    }
    const auto somewhere = [&uniform] {
        return Vec3{uniform(-70.0, 70.0), uniform(-70.0, 70.0), uniform(-40.0, -0.5)};
    };
    const auto towards = [](const Vec3 &p, const Vec3 &d, double by) {
        return Vec3{p[0] + d[0] * by, p[1] + d[1] * by, p[2] + d[2] * by};
    };
    for (int k = 0; k < 60; ++k) {
        const Vec3 a = somewhere();
        add(a, towards(a, somewhere(), 0.1), towards(a, somewhere(), 0.1)); // any which way
        // Edge-on to the sun, to the last bit and nearly so, and a sliver.
        const Vec3 along = towards(a, sun, uniform(0.5, 6.0));
        add(a, along, towards(a, somewhere(), 0.1));
        add(a, towards(along, somewhere(), k % 2 == 0 ? 1e-9 : 1e-6), towards(a, somewhere(), 0.1));
        const Vec3 b = towards(a, somewhere(), 0.1);
        add(a, b, {(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0, (a[2] + b[2]) / 2.0 + 1e-7});
    }
    // Edge-on by hardly more than the hit test calls parallel, 20 m a side: where it puts a hit there
    // is off by centimetres and more, and a ray that passes just beside one may "hit" it.
    const double flat = std::hypot(sun[0], sun[1]);
    const Vec3 across{-sun[1] / flat, sun[0] / flat, 0.0};
    const Vec3 normal{sun[1] * across[2] - sun[2] * across[1], sun[2] * across[0] - sun[0] * across[2],
                      sun[0] * across[1] - sun[1] * across[0]};
    std::vector<Vec3> beside;
    for (int k = 0; k < 300; ++k) {
        const Vec3 a = somewhere();
        add(a, towards(towards(a, sun, 20.0), normal, uniform(1e-13, 1e-12)), towards(a, across, 20.0));
        for (int j = 0; j < 4; ++j) {
            beside.push_back(towards(towards(a, across, uniform(-0.3, 0.0)), sun, uniform(0.0, a[2])));
        }
    }
    skysim::render::RasterScene scene;
    scene.build(tris);
    const skysim::render::RasterScene::Clearings clear{{10.0, -5.0, 6.0}};

    int shadowed = 0, sunlit = 0, wrong = 0;
    const auto compare = [&](const Vec3 &p, int tri) {
        for (const auto *c : {static_cast<const skysim::render::RasterScene::Clearings *>(nullptr), &clear}) {
            bool hit = false;
            for (size_t i = 0; i < scene.triangle_count() && !hit; ++i) {
                hit = static_cast<int>(i) != tri && sun_ray_hits(scene.triangles()[i], p, sun, c);
            }
            wrong += scene.in_shadow(p, tri, c) != hit ? 1 : 0;
            ++(hit ? shadowed : sunlit);
        }
    };
    for (int k = 0; k < 1500; ++k) {
        compare({uniform(-90.0, 90.0), uniform(-90.0, 90.0), 0.0}, -1); // the ground
        compare(somewhere(), -1);                                       // the air
        // On a triangle, and where the shadow of one of its corners falls: on the edge of it.
        const size_t i = rng() % scene.triangle_count();
        const auto &t = scene.triangles()[i];
        const double u = uniform(0.0, 1.0), v = uniform(0.0, 1.0 - u);
        compare({t.a[0] + (t.b[0] - t.a[0]) * u + (t.c[0] - t.a[0]) * v,
                 t.a[1] + (t.b[1] - t.a[1]) * u + (t.c[1] - t.a[1]) * v,
                 t.a[2] + (t.b[2] - t.a[2]) * u + (t.c[2] - t.a[2]) * v},
                static_cast<int>(i));
        compare(towards(t.b, sun, t.b[2] / -sun[2]), -1);
    }
    for (const Vec3 &p : beside) {
        compare(p, -1);
    }
    std::printf("test_render: rejects: %d shadowed, %d sunlit, %d wrong\n", shadowed, sunlit, wrong);
    CHECK(wrong == 0);
    CHECK(shadowed > 1000 && sunlit > 1000);

    // A roof's edge: the same distance to the last bit up to the reach asked for, and past it only
    // ever something past it.
    int near = 0, far = 0;
    bool same = true;
    for (int k = 0; k < 20000; ++k) {
        const size_t i = rng() % scene.triangle_count();
        if (scene.frame_of(i).kind != skysim::render::SurfaceFrame::Kind::kRoof) {
            continue;
        }
        const auto &t = scene.triangles()[i];
        const double u = uniform(0.0, 1.0), v = uniform(0.0, 1.0 - u);
        const Vec3 p{t.a[0] + (t.b[0] - t.a[0]) * u + (t.c[0] - t.a[0]) * v,
                     t.a[1] + (t.b[1] - t.a[1]) * u + (t.c[1] - t.a[1]) * v,
                     t.a[2] + (t.b[2] - t.a[2]) * u + (t.c[2] - t.a[2]) * v};
        const double exact = scene.edge_distance(i, p);
        const double reach = scene.edge_distance(i, p, WorldTexture::kRoofEdgeReachM);
        const bool shows = exact < WorldTexture::kRoofEdgeReachM;
        same = same && (shows ? reach == exact : reach >= WorldTexture::kRoofEdgeReachM);
        // The colour albedo() gives is the one the exact distance does.
        double colour[3], want[3];
        scene.albedo(static_cast<int>(i), p, 0.02, colour);
        scene.texture().building(p, {scene.building_of(i), &scene.frame_of(i), exact}, 0.02, want);
        same = same && std::equal(colour, colour + 3, want);
        ++(shows ? near : far);
    }
    CHECK(same);
    CHECK(near > 500 && far > 500);
    // And a roof looks the same from that reach on, whatever its building.
    skysim::render::BuildingPoint b;
    skysim::render::SurfaceFrame frame;
    frame.kind = skysim::render::SurfaceFrame::Kind::kRoof;
    frame.n_max = frame.e_max = 40.0;
    b.frame = &frame;
    bool alike = true;
    for (int k = 0; k < 2000; ++k) {
        const Vec3 p{uniform(0.0, 40.0), uniform(0.0, 40.0), -10.0};
        const double footprint = uniform(0.005, 0.5);
        b.building = rng();
        double at_reach[3], beyond[3];
        b.edge_distance_m = WorldTexture::kRoofEdgeReachM;
        scene.texture().building(p, b, footprint, at_reach);
        b.edge_distance_m = 1e9;
        scene.texture().building(p, b, footprint, beyond);
        alike = alike && std::equal(at_reach, at_reach + 3, beyond);
    }
    CHECK(alike);
}

void test_camera_modes() {
    using namespace std::chrono_literals;
    using skysim::render::CameraMode;
    using skysim::render::RenderService;
    struct Seen {
        uint32_t id;
        int width;
        int height;
        CameraMode mode;
    };
    std::mutex mutex;
    std::vector<Seen> seen;
    const auto make = [&](double rest_fps) {
        RenderService::Config cfg;
        cfg.camera.width = 128; // the picture: every frame of every vehicle
        cfg.camera.height = 72;
        cfg.camera.fov_deg = 81.0;
        cfg.draw_width = 64; // the normal mode draws half that and scales it up
        cfg.draw_height = 36;
        cfg.scene = skysim::render::load_scene("", 1);
        cfg.fps = 20.0;
        cfg.rest_fps = rest_fps;
        cfg.threads = 2;
        cfg.background_priority = false;
        cfg.demand_window_s = 1.0;
        cfg.landing = {0, 0, 10.0, 3000}; // the picture's own size
        cfg.landing_radius_m = 20.0;
        cfg.landing_height_m = 30.0;
        cfg.settle_s = 0.4;
        cfg.ground_cache_bytes = 16u << 20;
        cfg.video_sink = [&](uint32_t id, std::shared_ptr<const skysim::render::Image> image, double,
                             std::chrono::steady_clock::time_point, const CameraMode &mode) {
            std::lock_guard<std::mutex> lock(mutex);
            seen.push_back({id, image->width, image->height, mode});
        };
        return cfg;
    };
    RenderService service(make(0.0));
    const auto cfg = service.config();

    // Settings: the fleet's until given, bounds and aspect ratio checked (and nothing changed on a
    // refusal).
    auto cam = service.camera(1);
    CHECK(cam.picture_width == 128 && cam.picture_height == 72 && !cam.picture_own);
    CHECK(cam.normal == (CameraMode{64, 36, 20.0, 0}) && !cam.normal_own);
    CHECK(cam.landing_available && cam.landing == (CameraMode{128, 72, 10.0, 3000}) && !cam.landing_active);
    std::string error;
    skysim::render::CameraSettingsPatch bad;
    bad.normal.width = 8;
    CHECK(!service.configure(1, bad, &error) && error.find("width") != std::string::npos);
    bad = {};
    bad.landing.fps = 0.1;
    CHECK(!service.configure(1, bad, &error) && error.find("fps") != std::string::npos);
    bad = {};
    bad.normal.bitrate_kbps = 10;
    CHECK(!service.configure(1, bad, &error) && error.find("bitrate") != std::string::npos);
    bad = {};
    bad.picture_width = 100; // 100x72 against a 64x36 draw size: stretched, so refused
    CHECK(!service.configure(1, bad, &error) && error.find("aspect") != std::string::npos);
    CHECK(!service.camera(1).normal_own && !service.camera(1).picture_own);
    // check(): the same verdicts for a vehicle with no settings yet (a spawn's), nothing changed.
    CHECK(!service.check(bad, &error) && error.find("aspect") != std::string::npos);
    skysim::render::CameraSettingsPatch fine;
    fine.picture_width = 256;
    fine.picture_height = 144;
    CHECK(service.check(fine, &error) && !service.camera(1).picture_own);
    // "WxH" exactly, never wrapped into range.
    int pw = 0;
    int ph = 0;
    CHECK(skysim::render::parse_wxh("1920x1080", pw, ph) && pw == 1920 && ph == 1080);
    CHECK(!skysim::render::parse_wxh("4294969216x1080", pw, ph));
    CHECK(!skysim::render::parse_wxh("1920x", pw, ph) && !skysim::render::parse_wxh("x1080", pw, ph));
    CHECK(!skysim::render::parse_wxh("1920x1080x", pw, ph) &&
          !skysim::render::parse_wxh(" 1920x1080", pw, ph));
    skysim::render::CameraSettingsPatch slow;
    slow.normal.fps = 5.0;
    cam = *service.configure(2, slow, &error);
    CHECK(cam.normal == (CameraMode{64, 36, 5.0, 0}) && cam.normal_own);

    // Two vehicles parked on their docks (home), both watched: their own rates, 20 and 5 fps,
    // each on its own schedule; every picture 128x72, the stream told the mode's rate.
    RenderService::Pose a;
    a.vehicle_id = 1;
    a.position_ned = {0.0, 0.0, -0.1};
    RenderService::Pose b = a;
    b.vehicle_id = 2;
    b.position_ned = {0.0, 5.0, -0.1};
    b.home_east_m = 5.0;
    service.publish_poses({a, b});
    const auto watch = [&](RenderService &svc, std::chrono::milliseconds span) {
        const auto until = std::chrono::steady_clock::now() + span;
        while (std::chrono::steady_clock::now() < until) {
            svc.want_video(1);
            svc.want_video(2);
            std::this_thread::sleep_for(50ms);
        }
    };
    watch(service, 300ms);
    {
        std::lock_guard<std::mutex> lock(mutex);
        seen.clear();
    }
    watch(service, 2000ms);
    {
        std::lock_guard<std::mutex> lock(mutex);
        const auto n1 = std::count_if(seen.begin(), seen.end(), [](const Seen &s) { return s.id == 1; });
        const auto n2 = std::count_if(seen.begin(), seen.end(), [](const Seen &s) { return s.id == 2; });
        std::printf("test_render: 2 s at 20 and 5 fps: %ld and %ld pictures\n", static_cast<long>(n1),
                    static_cast<long>(n2));
        CHECK(n1 >= 30 && n1 <= 45);
        CHECK(n2 >= 8 && n2 <= 12);
        CHECK(std::all_of(seen.begin(), seen.end(), [](const Seen &s) {
            return s.width == 128 && s.height == 72 && s.mode.width == 128 && s.mode.height == 72;
        }));
        CHECK(std::all_of(seen.begin(), seen.end(),
                          [](const Seen &s) { return s.mode.fps == (s.id == 1 ? 20.0 : 5.0); }));
    }
    CHECK(service.camera(1).watched && service.camera(1).fps > 15.0 && service.camera(2).fps < 7.0);

    // Vehicle 1 lifts off its dock and climbs: the landing mode — drawn full size, at its rate and
    // bitrate — while it is in the zone; its normal mode again above it (30 m + the 5 m margin).
    // The picture stays 128x72 throughout.
    double z = -0.1;
    const auto climb_to = [&](double target, std::chrono::milliseconds span) {
        const auto start = std::chrono::steady_clock::now();
        const double from = z;
        while (std::chrono::steady_clock::now() - start < span) {
            const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - start) / span;
            z = from + (target - from) * std::min(t, 1.0);
            a.position_ned = {0.0, 0.0, z};
            service.publish_poses({a, b});
            service.want_video(1);
            service.want_video(2);
            std::this_thread::sleep_for(20ms);
        }
        // Exactly at the target at the end, however the last sleep fell.
        z = target;
        a.position_ned = {0.0, 0.0, z};
        service.publish_poses({a, b});
    };
    {
        std::lock_guard<std::mutex> lock(mutex);
        seen.clear();
    }
    climb_to(-10.0, 1000ms);
    cam = service.camera(1);
    CHECK(cam.landing_active && cam.now == (CameraMode{128, 72, 10.0, 3000}));
    CHECK(service.mode_now(1) == cam.now);
    CHECK(service.stats().landing == 1);
    CHECK(!service.camera(2).landing_active); // parked: never
    {
        std::lock_guard<std::mutex> lock(mutex);
        const bool landing_seen = std::any_of(seen.begin(), seen.end(), [](const Seen &s) {
            return s.id == 1 && s.mode.fps == 10.0 && s.mode.bitrate_kbps == 3000;
        });
        CHECK(landing_seen);
        CHECK(std::all_of(seen.begin(), seen.end(),
                          [](const Seen &s) { return s.width == 128 && s.height == 72; }));
    }
    climb_to(-33.0, 500ms); // inside the margin: still landing
    CHECK(service.camera(1).landing_active);
    climb_to(-40.0, 300ms);
    watch(service, 200ms);
    cam = service.camera(1);
    CHECK(!cam.landing_active && cam.now == cam.normal);

    // Back down onto the dock: landing on the way, and once it has sat still for settle_s on the
    // ground, its normal mode again.
    climb_to(-5.0, 600ms);
    CHECK(service.camera(1).landing_active);
    climb_to(-0.1, 400ms);
    watch(service, 200ms);
    CHECK(service.camera(1).landing_active); // just touched down: not at rest yet
    watch(service, 700ms);
    CHECK(!service.camera(1).landing_active);

    // A hover over the dock, however still, is not at rest: the landing mode stays — at 12 m, and
    // just off the ground at 0.2 m, held well past settle_s. Back on the ground (centre 0.075 m up)
    // it comes to rest.
    climb_to(-12.0, 400ms);
    watch(service, 1000ms);
    CHECK(service.camera(1).landing_active);
    climb_to(-0.2, 400ms);
    watch(service, 1000ms);
    CHECK(service.camera(1).landing_active);
    climb_to(-0.075, 100ms);
    watch(service, 800ms);
    CHECK(!service.camera(1).landing_active);
    climb_to(-12.0, 400ms); // and up again for what follows
    watch(service, 200ms);
    CHECK(service.camera(1).landing_active);

    // Turned off for the vehicle: its normal mode at once; reset gives the fleet's back.
    skysim::render::CameraSettingsPatch off;
    off.landing_enabled = false;
    cam = *service.configure(1, off, &error);
    CHECK(!cam.landing_available);
    watch(service, 200ms);
    CHECK(!service.camera(1).landing_active && service.mode_now(1) == service.camera(1).normal);
    skysim::render::CameraSettingsPatch reset;
    reset.reset = true;
    cam = *service.configure(1, reset, &error);
    CHECK(cam.landing_available && !cam.normal_own);

    // Its own landing mode, from the fleet's: a patch that names only a rate; and its own picture
    // size (the fleet's draw size does not fit it, so its normal mode is drawn at the picture size).
    skysim::render::CameraSettingsPatch own;
    own.landing.fps = 4.0;
    cam = *service.configure(1, own, &error);
    CHECK(cam.landing_own && cam.landing == (CameraMode{128, 72, 4.0, 3000}));
    skysim::render::CameraSettingsPatch picture;
    picture.picture_width = 256;
    picture.picture_height = 144;
    cam = *service.configure(1, picture, &error);
    // (its landing mode, drawn at the picture's own size, follows the picture)
    CHECK(cam.picture_own && cam.picture_width == 256 && cam.normal.width == 64 && cam.landing.width == 256);

    // forget(): a despawned vehicle's settings go with it.
    service.forget(2);
    CHECK(!service.camera(2).normal_own);
    (void)cfg;
    service.forget(1);
    service.publish_poses({}); // nothing left to draw for the sink the next service shares
    std::this_thread::sleep_for(200ms);

    // The rest rate: a vehicle parked on its dock is drawn at it (its picture unchanged, so these
    // are re-sends), and the stream is still told its mode's rate.
    {
        RenderService rest(make(2.0));
        RenderService::Pose p = a;
        p.position_ned = {0.0, 0.0, -0.1};
        rest.publish_poses({p});
        watch(rest, 300ms);
        {
            std::lock_guard<std::mutex> lock(mutex);
            seen.clear();
        }
        watch(rest, 2000ms);
        std::lock_guard<std::mutex> lock(mutex);
        const auto n = std::count_if(seen.begin(), seen.end(), [](const Seen &s) { return s.id == 1; });
        std::printf("test_render: 2 s parked at a 2 fps rest rate: %ld pictures\n", static_cast<long>(n));
        CHECK(n >= 3 && n <= 6);
        CHECK(std::all_of(seen.begin(), seen.end(), [](const Seen &s) { return s.mode.fps == 20.0; }));
        CHECK(rest.camera(1).resting && rest.camera(1).now.fps == 2.0);
    }
}

// --- TASK-4134: a survey scan in its photo colours -----------------------------------------

namespace scan = scan_fixture;

scan::Bytes jpeg_of(int width, int height, const scan::Bytes &rgb) {
    skysim::render::Image img;
    img.width = width;
    img.height = height;
    img.rgb = rgb;
    return skysim::render::encode_jpeg(img, 95);
}

// The small scan's three files, as a tiles directory holds them.
void write_scan(const std::filesystem::path &dir) {
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    const std::string stem = scan::kTile;
    scan::write(dir / (stem + ".ground"), scan::small_ground());
    scan::write(dir / (stem + ".visual"), scan::small_visual(jpeg_of).bytes());
    scan::write_small_block(dir / "block.obj");
    std::string err;
    CHECK(skysim::terrain::cook_obj_tile(dir / "block.obj", dir / (stem + ".jshape"), nullptr, &err));
}

// A camera at `eye` looking at `at`.
skysim::render::Camera look(const skysim::render::CameraConfig &cfg, const skysim::core::Vec3 &eye,
                            const skysim::core::Vec3 &at) {
    const double n = at[0] - eye[0];
    const double e = at[1] - eye[1];
    const double pitch = std::atan2(eye[2] - at[2], std::hypot(n, e));
    return skysim::render::Camera::with_attitude(
        cfg, eye, skysim::render::Camera::stabilised({1.0, 0.0, 0.0, 0.0}, std::atan2(e, n), pitch));
}

// The pixel a world point falls in.
std::pair<int, int> at_pixel(const skysim::render::Camera &camera, const skysim::core::Vec3 &p) {
    const auto d = skysim::core::Vec3{p[0] - camera.position()[0], p[1] - camera.position()[1],
                                      p[2] - camera.position()[2]};
    const auto dot = [&d](const skysim::core::Vec3 &a) { return a[0] * d[0] + a[1] * d[1] + a[2] * d[2]; };
    const double z = dot(camera.forward());
    return {static_cast<int>(
                std::floor(camera.config().width * 0.5 + camera.focal_px() * dot(camera.right()) / z)),
            static_cast<int>(
                std::floor(camera.config().height * 0.5 + camera.focal_px() * dot(camera.down()) / z))};
}

// Whether the picture shows a photo's colour where the world point is: that colour with the haze of
// its distance and nothing else. No light is added to it: a photo has its sunlight in it.
bool shows(const skysim::render::Image &img, const skysim::render::Camera &camera,
           const skysim::core::Vec3 &p, const scan::Rgb &colour, int tolerance = 4) {
    const auto [x, y] = at_pixel(camera, p);
    if (x < 0 || y < 0 || x >= img.width || y >= img.height) {
        std::printf("  (%g, %g, %g) is out of shot\n", p[0], p[1], p[2]);
        return false;
    }
    const auto &eye = camera.position();
    const double haze = skysim::render::haze_at(
        std::sqrt(std::pow(p[0] - eye[0], 2) + std::pow(p[1] - eye[1], 2) + std::pow(p[2] - eye[2], 2)),
        camera.config().max_range_m, camera.config().haze_start);
    const Px got = pixel(img, x, y);
    const int have[3] = {got.r, got.g, got.b};
    bool same = true;
    for (int c = 0; c < 3; ++c) {
        same = same && std::abs(have[c] - 255.0 * skysim::render::mix(colour[static_cast<size_t>(c)] / 255.0,
                                                                      skysim::render::kSkyHorizon[c],
                                                                      haze)) <= tolerance;
    }
    if (!same) {
        std::printf("  (%g, %g, %g) at pixel %d,%d is %d %d %d, not %d %d %d\n", p[0], p[1], p[2], x, y,
                    got.r, got.g, got.b, colour[0], colour[1], colour[2]);
    }
    return same;
}

// What load_scene() writes to stderr.
std::shared_ptr<const skysim::render::RasterScene> load_logged(const std::filesystem::path &dir,
                                                               std::string &log) {
    const auto file = dir / "stderr.txt";
    std::fflush(stderr);
    const int saved = dup(fileno(stderr));
    const int fd = open(file.c_str(), O_CREAT | O_TRUNC | O_WRONLY, 0600);
    dup2(fd, fileno(stderr));
    close(fd);
    auto scene = skysim::render::load_scene(dir.string(), 1);
    std::fflush(stderr);
    dup2(saved, fileno(stderr));
    close(saved);
    std::ifstream in(file);
    log.assign(std::istreambuf_iterator<char>(in), {});
    std::filesystem::remove(file);
    return scene;
}

void test_scan_colours(const std::filesystem::path &dir) {
    using skysim::core::Vec3;
    namespace render = skysim::render;
    write_scan(dir);
    std::string log;
    const auto scene = load_logged(dir, log);
    std::printf("test_render: %s", log.c_str());
    CHECK(std::count(log.begin(), log.end(), '\n') == 1); // one line says what was loaded
    CHECK(scene->scan() != nullptr);
    if (scene->scan() == nullptr) {
        return;
    }
    CHECK(scene->scan()->photographed(scan::kTile));
    CHECK(scene->drawn_count() == 0); // the block is drawn from its photo, not as a building

    render::CameraConfig cam;
    cam.width = 320;
    cam.height = 240;
    cam.fov_deg = 80.0;
    const render::Rasterizer raster(cam);
    skysim::core::ThreadPool pool(3);

    // Points in the open from each side, and what the photo shows there: the ground above and below
    // z = 0 with the colours changing where they do at the ground's true height, the ramp, the block's
    // roof and walls. Its sunny and its shaded sides, and the ground in its shadow, have the photo's one
    // colour: there is no second sun on them, and no shadow.
    struct View {
        Vec3 eye, at;
        std::vector<std::pair<Vec3, scan::Rgb>> points;
    };
    const std::vector<View> views = {
        {{20, 0, -45},
         {20.001, 0, 0},
         {{{10, 10, -2}, scan::kRed},
          {{25, 10, -2}, scan::kRed},
          {{28, 18, -2}, scan::kRed},
          {{19.6, -10, 3}, scan::kTeal},
          {{20.4, -10, 3}, scan::kBlue},
          {{19.6, -19.5, 3}, scan::kTeal},
          {{10, -2.4, 3}, scan::kTeal},
          {{10, 0, 0.5}, scan::kOlive},
          {{33, 10, -10}, scan::kYellow},
          {{30.3, 4.3, -10}, scan::kYellow},
          {{30.3, 15.7, -10}, scan::kYellow}}},
        {{5, 10, -5}, {30, 10, -5}, {{{30, 10, -6}, scan::kYellow}, {{29, 10, -2}, scan::kRed}}},
        {{55, 10, -8}, {36, 10, -5}, {{{36, 10, -6}, scan::kYellow}, {{37.5, 10, -2}, scan::kRed}}},
        {{33, -15, -8}, {33, 4, -5}, {{{33, 4, -6}, scan::kYellow}, {{33, 3, -2}, scan::kRed}}},
        {{33, 35, -8}, {33, 16, -5}, {{{33, 16, -6}, scan::kYellow}, {{33, 17.5, -2}, scan::kRed}}},
    };
    for (const View &v : views) {
        const render::Camera camera = look(cam, v.eye, v.at);
        std::vector<int32_t> surface;
        const render::Image img = raster.render(*scene, camera, nullptr, &surface);
        // Over the pool, and through the pilot camera's ground cache (cold, then warm).
        CHECK(raster.render(*scene, camera, &pool).rgb == img.rgb);
        render::GroundCache cache(scene, 64U << 20U);
        const render::Image cold = raster.render(*scene, camera, &pool, nullptr, true, nullptr, &cache);
        const render::Image warm = raster.render(*scene, camera, nullptr, nullptr, true, nullptr, &cache);
        for (const auto &[p, colour] : v.points) {
            CHECK(shows(img, camera, p, colour));
            CHECK(shows(cold, camera, p, colour));
            CHECK(shows(warm, camera, p, colour));
            const auto [x, y] = at_pixel(camera, p);
            CHECK(surface[static_cast<size_t>(y) * 320 + static_cast<size_t>(x)] == render::kSurfaceScan);
        }
    }

    // A mission's still, at another size and lens.
    {
        const Vec3 eye{20.0, 0.0, -40.0};
        render::StillRequest req;
        req.width = 400;
        req.height = 300;
        render::CameraConfig as = cam;
        as.width = req.width;
        as.height = req.height;
        as.fov_deg = req.hfov_deg;
        as.max_range_m = req.range_m;
        as.haze_start = 0.5;
        const render::Camera camera = look(as, eye, {20.001, 0.0, 0.0});
        const render::Image still = render::render_still(*scene, eye, camera.attitude(), req, &pool);
        CHECK(shows(still, camera, {10, 10, -2}, scan::kRed));
        CHECK(shows(still, camera, {30, -10, 3}, scan::kBlue));
        CHECK(shows(still, camera, {33, 10, -10}, scan::kYellow));
    }

    // Beside the scan and with it out of shot, the world is the one without it, byte for byte.
    const auto plain = render::load_scene("", 1);
    CHECK(plain->scan() == nullptr);
    for (const auto &[eye, at] : {std::pair<Vec3, Vec3>{{-30, 0, -20}, {-60, 10, 0}},
                                  std::pair<Vec3, Vec3>{{-30, 0, -20}, {-30.001, 0, 0}}}) {
        const render::Camera camera = look(cam, eye, at);
        CHECK(raster.render(*scene, camera, &pool).rgb == raster.render(*plain, camera, &pool).rgb);
    }

    // The ray caster has no photo to show, but its ground is where the scan's is.
    {
        skysim::core::World w(cfg());
        w.add_ground_plane();
        w.load_ground(dir);
        w.load_tiles(dir);
        const render::Image img =
            render::Renderer(cam).render(w, 0, {10, -10, 1}, {0.7071, 0, 0, -0.7071}, nullptr);
        CHECK(!looks_like_sky(pixel(img, 160, 120))); // 1 m below z = 0, level: the step's wall ahead
    }
}

// A building and a scan, each before the other: the nearer one is seen, from either side.
void test_scan_depth_order(const std::filesystem::path &dir) {
    using skysim::core::Vec3;
    namespace render = skysim::render;
    write_scan(dir);
    // A made-up building on the scan's high ground, north 20..24, east 6..14, 14 m above z = 0.
    {
        std::ofstream f(dir / "house.obj");
        for (const double z : {0.0, 14.0}) {
            f << "v 6 20 " << z << "\nv 14 20 " << z << "\nv 14 24 " << z << "\nv 6 24 " << z << "\n";
        }
        f << "f 1 2 6 5\nf 2 3 7 6\nf 3 4 8 7\nf 4 1 5 8\nf 5 6 7 8\nf 4 3 2 1\n";
    }
    std::string err;
    CHECK(skysim::terrain::cook_obj_tile(dir / "house.obj", dir / "house.jshape", nullptr, &err));
    const auto scene = render::load_scene(dir.string(), 1);
    CHECK(scene->drawn_count() > 0 && scene->drawn_count() < scene->triangle_count());

    render::CameraConfig cam;
    cam.width = 320;
    cam.height = 240;
    const render::Rasterizer raster(cam);
    skysim::core::ThreadPool pool(3);
    const auto seen = [&](const Vec3 &eye, const Vec3 &p) {
        std::vector<int32_t> surface;
        const render::Camera camera = look(cam, eye, p);
        raster.render(*scene, camera, &pool, &surface);
        const auto [x, y] = at_pixel(camera, p);
        return surface[static_cast<size_t>(y) * 320 + static_cast<size_t>(x)];
    };
    CHECK(seen({5, 10, -6}, {20, 10, -6}) >= 0);                     // the house, the block behind it
    CHECK(seen({5, 10, -6}, {36, 10, -6}) >= 0);                     // so not the block
    CHECK(seen({60, 10, -6}, {36, 10, -6}) == render::kSurfaceScan); // from the north: the block
    CHECK(seen({60, 10, -6}, {24, 10, -6}) == render::kSurfaceScan); // so not the house behind it
    CHECK(seen({60, 10, -14}, {24, 10, -13}) >= 0);                  // but the house's top above it
    CHECK(seen({5, 10, -30}, {14, 10, -2}) == render::kSurfaceScan); // the ground before the house
    CHECK(seen({22, 10, -12}, {33, 10, -10}) >= 0);                  // from inside the house: its wall
    // The house has no photo, so the made-up world's sun and colours are on it still.
    const render::Camera camera = look(cam, {5, 10, -6}, {20, 10, -6});
    CHECK(!shows(raster.render(*scene, camera, &pool), camera, {20, 10, -6}, scan::kYellow, 20));
}

// A far view shows the photo's average, not a texel here and there of it.
void test_scan_far_view(const std::filesystem::path &dir) {
    using skysim::core::Vec3;
    namespace render = skysim::render;
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    // A page of eight black and white stripes, laid 32 x 32 times over 40 x 40 m of ground: a stripe is
    // 15.6 cm wide there, a texel half a centimetre.
    scan::Visual v;
    scan::Page page{256, 256, {}};
    for (int side = 256; side >= 4; side /= 2) {
        scan::Bytes rgb;
        for (int y = 0; y < side; ++y) {
            for (int x = 0; x < side; ++x) {
                const int at = x * 256 / side; // 32 texels a stripe: nothing but grey once side < 8
                const uint8_t grey = side < 8 ? 128 : ((at / 32) % 2 == 0 ? 20 : 235);
                rgb.insert(rgb.end(), 3, grey);
            }
        }
        page.levels.push_back(jpeg_of(side, side, rgb));
    }
    v.pages.push_back(page);
    for (int i = 0; i < 32 * 32; ++i) {
        const double n0 = 1.25 * (i / 32);
        const double e0 = -20.0 + 1.25 * (i % 32);
        v.quad({{{n0, e0, 0}, {n0, e0 + 1.25, 0}, {n0 + 1.25, e0 + 1.25, 0}, {n0 + 1.25, e0, 0}}},
               {{{0, 1}, {1, 1}, {1, 0}, {0, 0}}});
    }
    scan::write(dir / "scan_test_0_0.visual", v.bytes());
    scan::write(dir / "scan_test_0_0.ground",
                scan::ground(0.0, -20.0, 1.0F, 41, 41, [](double, double) { return 0.0; }));
    const auto scene = render::load_scene(dir.string(), 1);
    CHECK(scene->scan() != nullptr);
    render::CameraConfig cam;
    cam.width = 160;
    cam.height = 120;
    const render::Rasterizer raster(cam);
    const auto spread = [&](double height) { // of the grey levels in the middle of the picture
        const render::Image img = raster.render(*scene, look(cam, {20, 0, -height}, {20.001, 0, 0}), nullptr);
        int lo = 255;
        int hi = 0;
        for (int x = 60; x < 100; ++x) {
            const Px p = pixel(img, x, 60);
            lo = std::min(lo, p.g);
            hi = std::max(hi, p.g);
        }
        return hi - lo;
    };
    std::printf("test_render: photo stripes from 2 m: %d grey levels apart, from 60 m: %d\n", spread(2.0),
                spread(60.0));
    CHECK(spread(2.0) > 150); // 2 cm to a pixel: black and white
    CHECK(spread(60.0) < 30); // 60 cm to a pixel, four stripes: their mean, and no moire
}

// A dock on the scanned ground: its marker lies on it, and what stands over it is out of the picture.
void test_scan_dock(const std::filesystem::path &dir) {
    using skysim::core::Vec3;
    namespace render = skysim::render;
    write_scan(dir);
    const auto scene = render::load_scene(dir.string(), 1);
    const auto plain = render::load_scene("", 1);
    render::CameraConfig cam;
    cam.width = 320;
    cam.height = 240;
    const render::Rasterizer raster(cam);
    skysim::core::ThreadPool pool(3);
    for (const auto &[north, east, ground] :
         {std::array<double, 3>{10.0, -10.0, -3.0}, std::array<double, 3>{10.0, 10.0, 2.0},
          std::array<double, 3>{33.0, 10.0, 2.0}}) {
        render::GroundMarker m;
        m.pose.north_m = north;
        m.pose.east_m = east;
        const render::GroundMarkers markers{m};
        // From 4 m above it: the marker as it looks from 4 m above one on the plane, in the same pixels.
        const Vec3 eye{north, east, -(ground + 4.0)};
        const render::Camera camera = look(cam, eye, {north + 1e-6, east, -ground});
        const render::Image img =
            raster.render(*scene, camera, &pool, nullptr, true, &markers, nullptr, &markers);
        const Vec3 eye0{north, east, -4.0};
        const render::Image flat = raster.render(*plain, look(cam, eye0, {north + 1e-6, east, 0.0}), &pool,
                                                 nullptr, true, &markers, nullptr, &markers);
        int black = 0;
        int worst = 0;
        const int half = static_cast<int>(camera.focal_px() * 0.45 / 4.0); // inside the 1 m marker
        for (int y = 120 - half; y < 120 + half; ++y) {
            for (int x = 160 - half; x < 160 + half; ++x) {
                const Px a = pixel(img, x, y);
                const Px b = pixel(flat, x, y);
                black += a.g < 60 ? 1 : 0;
                worst = std::max({worst, std::abs(a.r - b.r), std::abs(a.g - b.g), std::abs(a.b - b.b)});
            }
        }
        std::printf("test_render: dock on scanned ground at %g m: %d black pixels, at most %d from one on "
                    "the plane\n",
                    ground, black, worst);
        CHECK(black > half * half / 2);
        CHECK(worst <= 3);
        // The photo's ground goes on round the plate, also where the block stood.
        CHECK(shows(img, camera, {north + 1.0, east, -ground}, ground > 0.0 ? scan::kRed : scan::kTeal) ||
              north == 33.0);
    }
    // Without the dock the block is there.
    const render::Camera camera = look(cam, {33, 10, -14}, {33.001, 10, -10});
    CHECK(shows(raster.render(*scene, camera, &pool), camera, {33, 10, -10}, scan::kYellow));
}

// Where the reconstruction left a hole in the photo, the camera sees the ground a drone would land on
// there, at its own height above or below z = 0, not the plane z = 0; and no made-up ground anywhere else.
void test_scan_hole(const std::filesystem::path &dir) {
    using skysim::core::Vec3;
    namespace render = skysim::render;
    write_scan(dir);
    const auto whole = render::load_scene(dir.string(), 1); // the same place without the holes
    const std::string stem = scan::kTile;
    scan::write(dir / (stem + ".visual"), scan::small_visual(jpeg_of, true).bytes());
    // The grid runs a hand's breadth over or under the photo, as it does in a real scan: the photo stays.
    for (const double off : {0.0, 0.2, -0.2}) {
        const auto height = [off](double n, double e) { return scan::small_height(n, e) + off; };
        scan::write(dir / (stem + ".ground"), scan::ground(0.0, -20.0, 1.0F, 41, 41, height));
        const auto scene = render::load_scene(dir.string(), 1);
        CHECK(scene->scan() != nullptr && scene->scan()->photographed(stem));
        // Few triangles: the holes and a rim under the photo (3200 are all of the tile's ground).
        std::printf("test_render: a holed scan: %zu triangles\n", scene->scan()->triangle_count());
        CHECK(scene->scan()->triangle_count() < 700);

        render::CameraConfig cam;
        cam.width = 320;
        cam.height = 240;
        const render::Rasterizer raster(cam);
        skysim::core::ThreadPool pool(3);
        for (const auto &[n0, n1, e0, e1] : scan::kHoles) {
            const double ground = scan::small_height(n0, e0);
            const Vec3 middle{(n0 + n1) / 2, (e0 + e1) / 2, -ground};
            const Vec3 above{middle[0] + 1e-3, middle[1], -ground - 12.0};
            const Vec3 aslant{middle[0] - 9.0, middle[1] + 1.0, -ground - 5.0};
            for (const Vec3 &eye : {above, aslant}) {
                const render::Camera camera = look(cam, eye, middle);
                std::vector<int32_t> surface;
                const render::Image img = raster.render(*scene, camera, &pool, &surface);
                CHECK(raster.render(*scene, camera, nullptr).rgb == img.rgb);
                render::GroundCache cache(scene, 64U << 20U);
                const render::Image pilot =
                    raster.render(*scene, camera, &pool, nullptr, true, nullptr, &cache);
                const render::Image want = raster.render(*whole, camera, &pool);
                int inside = 0, not_scan = 0, off_colour = 0;
                for (int y = 0; y < cam.height; ++y) {
                    for (int x = 0; x < cam.width; ++x) {
                        // Where the pixel's ray meets the ground's level.
                        const Vec3 r = camera.ray(x, y);
                        const double t = (-ground - eye[2]) / r[2];
                        const double n = eye[0] + r[0] * t;
                        const double e = eye[1] + r[1] * t;
                        const double out = e0 > 0.0 ? e : -e; // from the ramp, on the hole's side of it
                        if (!(t > 0.0) || !(n > 0.5 && n < 27.0 && out > 2.5 && out < 19.5)) {
                            continue; // the ramp and beyond it, the block or beside the tile
                        }
                        const size_t i = static_cast<size_t>(y * cam.width + x);
                        inside += n > n0 && n < n1 && e > e0 && e < e1 ? 1 : 0;
                        not_scan += surface[i] != render::kSurfaceScan ? 1 : 0;
                        for (size_t c = 0; c < 3; ++c) {
                            for (const render::Image *seen : {&img, &pilot}) {
                                off_colour = std::max(off_colour,
                                                      std::abs(seen->rgb[i * 3 + c] - want.rgb[i * 3 + c]));
                            }
                        }
                    }
                }
                std::printf(
                    "test_render: a hole at %g m, the grid %+g m: %d pixels in it, %d not the scan's, "
                    "colours at most %d off those round it\n",
                    ground, off, inside, not_scan, off_colour);
                CHECK(inside > 500);
                CHECK(not_scan == 0);
                CHECK(off_colour <= 4);
            }
        }
    }
}

// A camera a hand above the scanned ground, as a parked drone's or one about to touch down: it sees that
// ground, near as it is, and not through it.
void test_scan_close(const std::filesystem::path &dir) {
    using skysim::core::Vec3;
    namespace render = skysim::render;
    write_scan(dir);
    const auto scene = render::load_scene(dir.string(), 1);
    render::CameraConfig cam;
    cam.width = 320;
    cam.height = 240;
    const Vec3 eye{10.0, 10.0, -2.05};
    for (const Vec3 &at : {Vec3{20.0, 10.0, -2.05}, Vec3{10.001, 10.0, -2.0}}) {
        const render::Camera camera = look(cam, eye, at);
        std::vector<int32_t> surface;
        render::Rasterizer(cam).render(*scene, camera, nullptr, &surface);
        int near_ground = 0, through = 0;
        for (int y = 0; y < cam.height; ++y) {
            for (int x = 0; x < cam.width; ++x) {
                if (0.05 / camera.ray(x, y)[2] < 5.0 && camera.ray(x, y)[2] > 0.0) {
                    ++near_ground;
                    through +=
                        surface[static_cast<size_t>(y * cam.width + x)] != render::kSurfaceScan ? 1 : 0;
                }
            }
        }
        std::printf("test_render: from 5 cm above the scan: %d pixels of the ground there, %d through it\n",
                    near_ground, through);
        CHECK(near_ground > 30000);
        CHECK(through == 0);
    }
}

// The latest pictures of vehicle 1's camera, as they are handed to a video stream.
struct Watched {
    std::mutex mutex;
    std::condition_variable drawn;
    std::shared_ptr<const skysim::render::Image> image;
    double sim_time_s{-1.0};
};

// Other vehicles in a scan's picture: the boxes that are solid of them, where the physics has them,
// before and behind the photo as they stand. In a world without a scan the picture stays as it was.
void test_scan_vehicles(const std::filesystem::path &dir) {
    using namespace std::chrono_literals;
    using skysim::core::Vec3;
    namespace render = skysim::render;
    write_scan(dir);
    render::RenderService::Config cfg;
    cfg.camera.width = 320;
    cfg.camera.height = 240;
    cfg.camera.pitch_deg = -20.0;
    cfg.threads = 2;
    cfg.fps = 100.0;
    cfg.background_priority = false;
    const auto scene = render::load_scene(dir.string(), 1);
    skysim::core::World solid(::cfg());
    solid.add_ground_plane();
    CHECK(solid.load_ground(dir) == 1 && solid.load_tiles(dir) == 1);

    // One camera on the high ground looking north at the block (north 30..36, roof 10 m up), and where
    // the other vehicle is: before the block twice, behind it, on the ground.
    const Vec3 eye{12.0, 10.0, -7.0};
    const std::vector<std::pair<Vec3, bool>> places = {{{16.0, 10.3, -7.0}, true},
                                                       {{20.0, 12.0, -6.0}, true},
                                                       {{38.0, 10.0, -7.0}, false},
                                                       {{20.0, 9.5, -2.075}, true}};
    for (const bool with_scan : {true, false}) {
        Watched watched;
        cfg.scene = with_scan ? scene : render::load_scene("", 1);
        cfg.video_sink = [&watched](uint32_t, std::shared_ptr<const render::Image> image, double t,
                                    std::chrono::steady_clock::time_point, const render::CameraMode &) {
            std::lock_guard<std::mutex> lock(watched.mutex);
            watched.image = std::move(image);
            watched.sim_time_s = t;
            watched.drawn.notify_all();
        };
        render::RenderService service(cfg);
        double now = 0.0;
        // Vehicle 1's picture with these others about.
        const auto picture = [&](const std::vector<Vec3> &others) {
            std::vector<render::RenderService::Pose> poses(1 + others.size());
            now += 1.0;
            for (size_t k = 0; k < poses.size(); ++k) {
                poses[k].vehicle_id = static_cast<uint32_t>(k + 1);
                poses[k].position_ned = k == 0 ? eye : others[k - 1];
                poses[k].sim_time_s = now;
            }
            service.publish_poses(std::move(poses));
            std::unique_lock<std::mutex> lock(watched.mutex);
            for (int k = 0; k < 100 && watched.sim_time_s != now; ++k) {
                lock.unlock();
                service.want_video(1);
                lock.lock();
                watched.drawn.wait_for(lock, 100ms, [&] { return watched.sim_time_s == now; });
            }
            CHECK(watched.sim_time_s == now);
            return watched.image;
        };
        const auto alone = picture({});
        for (const auto &[at, seen] : places) {
            const auto got = picture({at});
            if (!with_scan) {
                CHECK(got->rgb == alone->rgb);
                continue;
            }
            // Against the ray caster, which asks the physics what is in front.
            skysim::core::VehicleBodyParams box;
            box.start_pos_ned = at;
            const uint32_t id = solid.add_vehicle(box);
            std::vector<int32_t> surface;
            const render::Image want = render::Renderer(cfg.camera, scene.get())
                                           .render(solid, 0, eye, {1, 0, 0, 0}, nullptr, &surface);
            solid.remove_vehicle(id);
            int box_pixels = 0, right = 0, changed = 0;
            for (size_t i = 0; i < surface.size(); ++i) {
                int off = 0, moved = 0;
                for (size_t c = 0; c < 3; ++c) {
                    off = std::max(off, std::abs(got->rgb[i * 3 + c] - want.rgb[i * 3 + c]));
                    moved = std::max(moved, std::abs(got->rgb[i * 3 + c] - alone->rgb[i * 3 + c]));
                }
                box_pixels += surface[i] == render::kSurfaceUnknown ? 1 : 0;
                right += surface[i] == render::kSurfaceUnknown && off <= 1 ? 1 : 0;
                changed += moved > 0 ? 1 : 0;
            }
            std::printf("test_render: a vehicle at (%g, %g, %g): %d pixels of it, %d drawn, %d changed\n",
                        at[0], at[1], at[2], box_pixels, right, changed);
            CHECK((box_pixels > 20) == seen);
            CHECK(right >= box_pixels * 95 / 100);
            CHECK(changed <= box_pixels * 105 / 100 + 2); // and nothing else of the picture is another
        }
        if (with_scan) {
            // The camera holds still: its picture is drawn again when another vehicle in it moved, and
            // sent again when one out of its sight did.
            // (`before` is the image itself, not its pixels: one drawn again is another.)
            const auto before = picture({places[0].first});
            CHECK(picture({places[0].first}) == before);
            CHECK(picture({places[0].first, {-30.0, 0.0, -9.0}}) == before);
            CHECK(picture({places[0].first, {-30.0, 5.0, -9.0}}) == before);
            CHECK(picture({{16.5, 10.3, -7.0}})->rgb != before->rgb);
        }
    }

    // Seen from above on the other's dock: the vehicle lies over the marker, not the marker over it.
    {
        cfg.scene = scene;
        cfg.camera.pitch_deg = -90.0;
        render::DockMarkerSpec spec;
        const auto docks = std::make_shared<render::DockBoard>(spec, render::DockVisibility::kAll);
        docks->add(2, 10.0, 10.0);
        cfg.docks = docks;
        Watched watched;
        cfg.video_sink = [&watched](uint32_t, std::shared_ptr<const render::Image> image, double t,
                                    std::chrono::steady_clock::time_point, const render::CameraMode &) {
            std::lock_guard<std::mutex> lock(watched.mutex);
            watched.image = std::move(image);
            watched.sim_time_s = t;
            watched.drawn.notify_all();
        };
        render::RenderService service(cfg);
        std::vector<render::RenderService::Pose> poses(2);
        poses[0].vehicle_id = 1;
        poses[0].position_ned = {10.0, 10.0, -5.0};
        poses[1].vehicle_id = 2;
        poses[1].position_ned = {10.0, 10.0, -2.075};
        service.publish_poses(poses);
        std::unique_lock<std::mutex> lock(watched.mutex);
        for (int k = 0; k < 100 && !watched.image; ++k) {
            lock.unlock();
            service.want_video(1);
            lock.lock();
            watched.drawn.wait_for(lock, 100ms, [&] { return watched.image != nullptr; });
        }
        CHECK(watched.image != nullptr);
        if (watched.image) {
            const Px roof = pixel(*watched.image, 160, 120);
            int same = 0;
            for (int y = 112; y < 128; ++y) {
                for (int x = 152; x < 168; ++x) {
                    const Px p = pixel(*watched.image, x, y);
                    same += p.r == roof.r && p.g == roof.g && p.b == roof.b ? 1 : 0;
                }
            }
            std::printf(
                "test_render: a vehicle on its dock from above: %d of 256 pixels its top's %d %d %d\n", same,
                roof.r, roof.g, roof.b);
            CHECK(same == 256);
            CHECK(roof.r > 120 && std::abs(roof.r - roof.g) < 25); // plain grey, sunlit
        }
    }
}

// Every way a .visual can be bad: one line in the log, and that part of the scan in made-up colours,
// exactly as if there were no picture at all.
void test_damaged_visual(const std::filesystem::path &dir) {
    using skysim::core::Vec3;
    namespace render = skysim::render;
    write_scan(dir);
    const auto path = dir / (std::string(scan::kTile) + ".visual");
    const scan::Visual fine = scan::small_visual(jpeg_of);
    const scan::Bytes good = fine.bytes();
    const auto with = [&fine](const std::function<void(scan::Visual &)> &change) {
        scan::Visual v = fine;
        change(v);
        return v.bytes();
    };
    const auto resealed = [&good](size_t at, const auto &value) {
        scan::Bytes b(good.begin(), good.end() - 4);
        std::memcpy(b.data() + at, &value, sizeof(value));
        return scan::seal(std::move(b));
    };
    constexpr size_t kVertices = 76, kTriangles = 80, kPages = 84;
    const size_t page_at = 88 + fine.vertices.size() * 20 + fine.triangles.size() * 16;
    scan::Bytes flipped = good;
    flipped[good.size() - 100] ^= 0x01;
    const std::vector<std::pair<const char *, scan::Bytes>> bad = {
        {"no bytes", {}},
        {"its head cut", scan::Bytes(good.begin(), good.begin() + 40)},
        {"its end cut off", scan::Bytes(good.begin(), good.end() - 1000)},
        {"a flipped bit", flipped},
        {"version 2", fine.bytes(2)},
        {"another format", scan::small_ground()},
        {"more vertices than there are", resealed(kVertices, uint32_t{1000000})},
        {"4 billion vertices", resealed(kVertices, uint32_t{0xFFFFFFFF})},
        {"more triangles than there are", resealed(kTriangles, uint32_t{0x10000001})},
        {"more pages than there are", resealed(kPages, uint32_t{0x7FFFFFFF})},
        {"no pages", with([](scan::Visual &v) { v.pages.clear(); })},
        {"a corner that is no vertex", with([](scan::Visual &v) { v.triangles[3][1] = 5000; })},
        {"a page that is not there", with([](scan::Visual &v) { v.triangles[3][3] = 1; })},
        {"a place that is no number", with([](scan::Visual &v) { v.vertices[2][0] = NAN; })},
        {"a texture place that is no number", with([](scan::Visual &v) { v.vertices[2][3] = INFINITY; })},
        {"a page 0 wide", with([](scan::Visual &v) { v.pages[0].width = 0; })},
        {"a page 4 billion wide", with([](scan::Visual &v) { v.pages[0].width = 0xFFFFFFF0; })},
        {"a page of another size than its JPEG", with([](scan::Visual &v) { v.pages[0].width = 128; })},
        {"no mip levels", with([](scan::Visual &v) { v.pages[0].levels.clear(); })},
        {"a level longer than the file", resealed(page_at + 12, uint32_t{0x7FFFFFFF})},
        {"a level that is no JPEG",
         with([](scan::Visual &v) { v.pages[0].levels[1] = scan::Bytes(200, 7); })},
        {"half a JPEG", with([](scan::Visual &v) { v.pages[0].levels[0].resize(60); })},
        {"levels in the wrong order",
         with([](scan::Visual &v) { std::swap(v.pages[0].levels[0], v.pages[0].levels[1]); })},
    };
    render::CameraConfig cam;
    cam.width = 200;
    cam.height = 150;
    const render::Rasterizer raster(cam);
    const std::vector<render::Camera> cameras = {look(cam, {20, 0, -45}, {20.001, 0, 0}),
                                                 look(cam, {5, 10, -5}, {30, 10, -5}),
                                                 look(cam, {5, -15, -4}, {40, -5, 3})};
    const auto pictures = [&](const render::RasterScene &scene) {
        std::vector<render::Image> out;
        for (const render::Camera &c : cameras) {
            out.push_back(raster.render(scene, c, nullptr));
        }
        return out;
    };

    std::filesystem::remove(path);
    std::string log;
    const auto missing = load_logged(dir, log);
    std::printf("test_render: no .visual: %s", log.c_str());
    CHECK(missing->scan() != nullptr && !missing->scan()->photographed(scan::kTile));
    CHECK(missing->drawn_count() == missing->triangle_count()); // the block is a made-up building
    const auto made_up = pictures(*missing);
    CHECK(looks_like_ground(pixel(made_up[0], 100, 75)));
    // The made-up ground still lies where the scan's does: the ground in the west is 3 m down, where
    // the block's own foot and roof and the slab have other places. Its surface is ground.
    {
        std::vector<int32_t> surface;
        raster.render(*missing, cameras[0], nullptr, &surface);
        const auto [x, y] = at_pixel(cameras[0], {33, 10, -10});
        CHECK(surface[static_cast<size_t>(y) * 200 + static_cast<size_t>(x)] >= 0); // the roof
        const auto [gx, gy] = at_pixel(cameras[0], {10, -10, 3});
        CHECK(surface[static_cast<size_t>(gy) * 200 + static_cast<size_t>(gx)] == render::kSurfaceGround);
    }

    for (const auto &[what, bytes] : bad) {
        scan::write(path, bytes);
        const auto scene = load_logged(dir, log);
        // The first line is about the file and says what is wrong; the other is the scan's summary.
        const std::string first = log.substr(0, log.find('\n'));
        std::printf("test_render: .visual with %s: %s\n", what, first.c_str());
        CHECK(std::count(log.begin(), log.end(), '\n') == 2);
        CHECK(first.find("scan_test_0_0.visual") != std::string::npos);
        CHECK(scene->scan() != nullptr && !scene->scan()->photographed(scan::kTile));
        const auto got = pictures(*scene);
        for (size_t i = 0; i < got.size(); ++i) {
            CHECK(got[i].rgb == made_up[i].rgb);
        }
    }

    // A picture with no usable ground: the slab is closed there, so what is below z = 0 is under it.
    scan::write(path, good);
    scan::write(dir / (std::string(scan::kTile) + ".ground"), scan::Bytes(100, 1));
    const auto scene = load_logged(dir, log);
    CHECK(log.find("scan_test_0_0.ground") != std::string::npos);
    const render::Image img = raster.render(*scene, cameras[0], nullptr);
    CHECK(shows(img, cameras[0], {10, 10, -2}, scan::kRed));
    CHECK(shows(img, cameras[0], {33, 10, -10}, scan::kYellow));
    CHECK(!shows(img, cameras[0], {10, -10, 0}, scan::kTeal, 20));
    CHECK(scene->ground_height(10, -10) == 0.0);
}

} // namespace

int main() {
    const auto dir = std::filesystem::temp_directory_path() / "skysim_render_tiles";
    std::filesystem::create_directories(dir);
    const auto obj = dir / "building.obj";
    write_test_obj(obj);

    std::string err;
    if (!skysim::terrain::cook_obj_tile(obj, dir / "building.jshape", nullptr, &err)) {
        std::printf("FAIL cook: %s\n", err.c_str());
        return 1;
    }

    skysim::core::World w(cfg());
    w.add_ground_plane();
    CHECK(w.load_tiles(dir) == 1);

    skysim::render::CameraConfig cam;
    cam.width = 128;
    cam.height = 72;
    cam.pitch_deg = 0.0; // level, so the horizon lands across the middle
    const skysim::render::Renderer renderer(cam);

    // Level, facing north (identity attitude), 20 m up, well south of the building.
    const skysim::core::Vec3 pos{-60.0, 0.0, -20.0};
    const skysim::core::Quat level{1.0, 0.0, 0.0, 0.0};

    const skysim::render::Image img = renderer.render(w, 0, pos, level, nullptr);
    CHECK(img.width == cam.width);
    CHECK(img.height == cam.height);
    CHECK(img.rgb.size() == static_cast<size_t>(cam.width) * cam.height * 3);

    // --- The world is the right way up. ---
    // A level camera 20 m up sees sky along the top edge and ground along the
    // bottom. Upside down, or with the pitch sign flipped, this fails.
    CHECK(looks_like_sky(pixel(img, cam.width / 2, 1)));
    CHECK(!looks_like_sky(pixel(img, cam.width / 2, cam.height - 2)));

    // --- The building is in front, and it is not sky. ---
    // Straight ahead at eye level the ray runs into the box's south wall.
    const Px ahead = pixel(img, cam.width / 2, cam.height / 2 - 1);
    CHECK(!looks_like_sky(ahead));

    // --- Turning away from it shows sky at the same pixel. ---
    // Yaw 180 degrees: nothing behind but empty world, so the centre row above
    // the horizon must be sky. This is what catches a camera that ignores
    // attitude entirely and always renders the same frame.
    const skysim::core::Quat about_face{0.0, 0.0, 0.0, 1.0}; // 180 deg about NED down
    const skysim::render::Image behind = renderer.render(w, 0, pos, about_face, nullptr);
    CHECK(looks_like_sky(pixel(behind, cam.width / 2, cam.height / 2 - 1)));

    // --- Ground gets nearer as you look further down. ---
    // Bottom of the frame is closer ground than the middle, so it fogs less and
    // stays darker than the horizon haze.
    {
        skysim::render::CameraConfig down = cam;
        down.pitch_deg = -60.0;
        const skysim::render::Renderer looking_down(down);
        const skysim::render::Image g = looking_down.render(w, 0, pos, level, nullptr);
        for (int x = 0; x < g.width; x += 16) {
            CHECK(!looks_like_sky(pixel(g, x, g.height - 2)));
        }
    }

    // --- A flat roof is not a lawn. ---
    //
    // A roof normal points straight up, exactly like the ground's, so a renderer
    // that decides "ground or building" from the normal turns every rooftop in
    // the city into grass. Both renderers have to get this from the geometry's
    // provenance instead.
    //
    // Camera 50 m above the roof and 29 m south of its centre, pitched 60 deg
    // down: the centre ray clears the south wall and lands on the roof.
    {
        skysim::render::CameraConfig over = cam;
        over.pitch_deg = -60.0;
        const skysim::core::Vec3 above{21.0, 0.0, -80.0};

        const skysim::render::Image roof = skysim::render::Renderer(over).render(w, 0, above, level, nullptr);
        CHECK(!looks_like_sky(pixel(roof, over.width / 2, over.height / 2)));
        CHECK(!looks_like_ground(pixel(roof, over.width / 2, over.height / 2)));

        skysim::render::RasterScene scene;
        scene.build(w.collect_static_triangles());
        const skysim::render::Image r =
            skysim::render::Rasterizer(over).render(scene, skysim::render::Camera(over, above, level), nullptr);
        CHECK(!looks_like_sky(pixel(r, over.width / 2, over.height / 2)));
        CHECK(!looks_like_ground(pixel(r, over.width / 2, over.height / 2)));

        // And the actual ground still reads as ground, or the check above would
        // pass just as well on a renderer that had stopped drawing grass at all.
        CHECK(looks_like_ground(pixel(img, cam.width / 2, cam.height - 2)));
    }

    // --- It encodes, and to something a decoder will accept. ---
    const std::vector<uint8_t> jpeg = skysim::render::encode_jpeg(img, 70);
    CHECK(jpeg.size() > 256);
    CHECK(jpeg.size() < img.rgb.size()); // compression actually happened
    // Guarded: CHECK keeps going after a failure, and indexing an empty buffer
    // would crash the run instead of reporting which assertion failed.
    if (jpeg.size() >= 4) {
        CHECK(jpeg[0] == 0xFF && jpeg[1] == 0xD8);                             // SOI
        CHECK(jpeg[jpeg.size() - 2] == 0xFF && jpeg[jpeg.size() - 1] == 0xD9); // EOI
    }

    // --- An empty image encodes to nothing rather than crashing. ---
    CHECK(skysim::render::encode_jpeg(skysim::render::Image{}, 70).empty());

    // --- The rasteriser draws the same world as the ray caster. ---
    //
    // It is a different algorithm against the same geometry, so it is checked
    // against the same facts rather than against the other renderer's pixels:
    // sky up, ground down, building ahead, sky when you turn away.
    {
        skysim::render::RasterScene scene;
        scene.build(w.collect_static_triangles());
        CHECK(scene.triangle_count() > 0); // 0 means the extraction found nothing

        const skysim::render::Rasterizer raster(cam);

        const skysim::render::Image r = raster.render(scene, skysim::render::Camera(cam, pos, level), nullptr);
        CHECK(r.width == cam.width && r.height == cam.height);
        CHECK(looks_like_sky(pixel(r, cam.width / 2, 1)));
        CHECK(!looks_like_sky(pixel(r, cam.width / 2, cam.height - 2)));
        CHECK(!looks_like_sky(pixel(r, cam.width / 2, cam.height / 2 - 1))); // the building

        const skysim::render::Image back =
            raster.render(scene, skysim::render::Camera(cam, pos, about_face), nullptr);
        CHECK(looks_like_sky(pixel(back, cam.width / 2, cam.height / 2 - 1)));

        // Threaded and serial must agree exactly: each band owns its pixels, so
        // splitting the work cannot change a single one of them.
        skysim::core::ThreadPool pool(4);
        const skysim::render::Image threaded =
            raster.render(scene, skysim::render::Camera(cam, pos, level), &pool);
        CHECK(threaded.rgb == r.rgb);
    }

    // --- FrameStore hands one frame per vehicle across threads. ---
    {
        skysim::render::FrameStore store;
        CHECK(store.get(1).jpeg.empty()); // never rendered
        CHECK(store.get(1).sim_time_s == 0.0);

        store.publish(1, {1, 2, 3}, 4.5);
        CHECK(store.get(1).jpeg.size() == 3);
        CHECK(store.get(1).sim_time_s == 4.5);
        CHECK(store.get(2).jpeg.empty()); // one vehicle's frame is not another's

        // Replaced whole, not appended to: a viewer wants the newest picture.
        store.publish(1, {9}, 5.0);
        CHECK(store.get(1).jpeg.size() == 1);
        CHECK(store.get(1).jpeg[0] == 9);

        store.erase(1);
        CHECK(store.get(1).jpeg.empty());
        store.erase(404); // erasing a vehicle that was never there is not an error

        // A despawned vehicle's last frame must go with it, or the camera route
        // serves a picture of an aircraft that no longer exists.
        store.publish(1, {1}, 1.0);
        store.publish(2, {2}, 1.0);
        store.retain({2});
        CHECK(store.get(1).jpeg.empty());
        CHECK(!store.get(2).jpeg.empty());
        store.retain({}); // whole fleet gone
        CHECK(store.get(2).jpeg.empty());
    }

    // --- RenderService draws on its own thread, off its own world. ---
    //
    // The service is what actually runs in flight, and its two failure modes are
    // both silent: a world that loaded no geometry, and a thread that never
    // produces a frame. Both look like a working server serving nothing.
    {
        const auto tiles = std::filesystem::temp_directory_path() / "skysim_service_tiles";
        std::filesystem::create_directories(tiles);
        write_test_obj(tiles / "building.obj");
        CHECK(skysim::terrain::cook_obj_tile(tiles / "building.obj", tiles / "building.jshape", nullptr, &err));

        skysim::render::RenderService::Config scfg;
        scfg.camera = cam;
        scfg.tiles_dir = tiles.string();
        scfg.fps = 60.0; // fast, so the test is not mostly sleeping
        scfg.threads = 2;

        skysim::render::RenderService service(scfg);
        CHECK(service.tiles_loaded() == 1);
        CHECK(service.triangle_count() > 0);
        CHECK(service.frame(1).jpeg.empty()); // nothing published yet, so nothing to draw

        skysim::render::RenderService::Pose pose;
        pose.vehicle_id = 1;
        pose.position_ned = pos;
        pose.quat_ned_frd = level;
        pose.sim_time_s = 12.5;
        service.publish_poses({pose});

        std::vector<uint8_t> frame;
        for (int i = 0; i < 200 && frame.empty(); ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            frame = service.frame(1).jpeg;
        }
        CHECK(!frame.empty());
        CHECK(frame.size() > 2 && frame[0] == 0xFF && frame[1] == 0xD8); // a real JPEG
        CHECK(service.frame(2).jpeg.empty());                            // only the posed vehicle

        // Despawn it: the next pass must drop the frame rather than keep serving
        // a picture of a vehicle that is gone.
        service.publish_poses({});
        bool cleared = false;
        for (int i = 0; i < 200 && !cleared; ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            cleared = service.frame(1).jpeg.empty();
        }
        CHECK(cleared);

        std::filesystem::remove_all(tiles);
    } // ~RenderService must stop and join its thread rather than hang here

    // --- RenderService draws only what somebody is watching. ---
    //
    // It used to draw every vehicle in the fleet at the camera rate whether or not anyone was
    // looking: a dev server with one parked vehicle slot and no viewer burned two vCPU on it.
    // Idle must cost nothing, a request must still get a frame promptly, and a vehicle that
    // has not moved must not be drawn again.
    {
        using namespace std::chrono_literals;
        using Clock = std::chrono::steady_clock;
        skysim::render::RenderService::Config dcfg;
        dcfg.camera = cam;
        dcfg.scene = skysim::render::load_scene("", 1); // ground plane only: cheap frames
        dcfg.fps = 50.0;
        dcfg.threads = 2;
        dcfg.demand_window_s = 0.3;
        skysim::render::RenderService service(dcfg);
        CHECK(service.threads() == 2);

        // A vehicle in the fleet and nobody asking: nothing drawn, and no CPU spent.
        skysim::render::RenderService::Pose pose;
        pose.vehicle_id = 7;
        pose.position_ned = pos;
        pose.quat_ned_frd = level;
        pose.sim_time_s = 1.0;
        service.publish_poses({pose});
        double cpu0 = process_cpu_s();
        std::this_thread::sleep_for(500ms);
        const double idle_cpu = process_cpu_s() - cpu0;
        std::printf("test_render: idle camera with one unwatched vehicle used %.1f ms CPU in 500 ms\n",
                    idle_cpu * 1e3);
        CHECK(service.stats().frames_drawn == 0);
        CHECK(service.stats().watched == 0);
        CHECK(idle_cpu < 0.05); // it used to be the whole frame rate's worth: >1 core

        // The first request starts the drawing and gets its frame within the wait.
        const auto first = service.frame(7, 0, 2000ms);
        CHECK(!first.jpeg.empty() && first.jpeg[0] == 0xFF && first.jpeg[1] == 0xD8);
        CHECK(first.seq > 0);

        // A stream waits for the next frame rather than reading the same one again.
        pose.position_ned[0] += 1.0;
        pose.sim_time_s = 2.0;
        service.publish_poses({pose});
        auto next = service.frame(7, first.seq, 2000ms);
        CHECK(next.seq > first.seq);
        for (int i = 0; i < 10 && next.sim_time_s != 2.0; ++i) {
            next = service.frame(7, next.seq, 2000ms); // the pass that read the old pose
        }
        CHECK(next.sim_time_s == 2.0);

        // Not moving: the frame is re-sent each pass, not drawn again.
        const uint64_t drawn_before = service.stats().frames_drawn;
        uint64_t seq = next.seq;
        for (int i = 0; i < 6; ++i) {
            const auto f = service.frame(7, seq, 2000ms);
            CHECK(f.seq > seq && f.jpeg == next.jpeg);
            seq = f.seq;
        }
        const auto busy = service.stats();
        CHECK(busy.frames_drawn <= drawn_before + 1); // at most the one being recorded as this ran
        CHECK(busy.frames_reused >= 5);
        CHECK(busy.target_fps == 50.0 && busy.threads == 2);

        // TASK-2548: the gimbal moving while the vehicle holds still is a new picture, drawn.
        pose.gimbal = true;
        pose.gimbal_pitch_rad = -60.0 * M_PI / 180.0;
        service.publish_poses({pose});
        auto tilted = service.frame(7, seq, 2000ms);
        for (int i = 0; i < 10 && tilted.jpeg == next.jpeg; ++i) {
            tilted = service.frame(7, tilted.seq, 2000ms); // the pass that read the old pose
        }
        CHECK(!tilted.jpeg.empty() && tilted.jpeg != next.jpeg);
        // A pass is counted after its frame is out: by the next frame, this one's is.
        CHECK(service.frame(7, tilted.seq, 2000ms).seq > tilted.seq);
        CHECK(service.stats().frames_drawn > busy.frames_drawn);

        // A vehicle that is not in the fleet never gets a frame, so asking does not wait.
        const auto asked = Clock::now();
        CHECK(service.frame(99, 0, 2000ms).jpeg.empty());
        CHECK(Clock::now() - asked < 500ms);

        // A stream watching for a couple of seconds sees the camera rate, and /metrics says so.
        const auto watch_until = Clock::now() + 2300ms;
        while (Clock::now() < watch_until) {
            seq = service.frame(7, seq, 2000ms).seq;
        }
        const auto watched = service.stats();
        std::printf("test_render: watched at %.1f fps (target 50), render %.2f ms, encode %.2f ms\n",
                    watched.fps, watched.render_ms, watched.encode_ms);
        CHECK(watched.watched == 1);
        CHECK(watched.fps > 10.0 && watched.fps < 60.0);
        CHECK(watched.render_ms > 0.0 && watched.render_ms_max >= watched.render_ms);

        // Stop asking: within the demand window the service stops drawing, reports idle,
        // drops the frame (it is no longer the camera's view) and goes back to costing nothing.
        std::this_thread::sleep_for(800ms);
        const auto lapsed = service.stats();
        CHECK(lapsed.watched == 0 && lapsed.fps == 0.0);
        // Requests for vehicles that are not in the fleet go nowhere: not on the draw list, not
        // waking the render thread. 20000 made-up ids used to be 20000 wake-ups, each scanning
        // a draw list as long as the ids so far.
        cpu0 = process_cpu_s();
        const double caller0 = thread_cpu_s();
        for (uint32_t id = 1000; id < 21000; ++id) {
            (void)service.frame(id);
        }
        std::this_thread::sleep_for(400ms);
        const double after_cpu = (process_cpu_s() - cpu0) - (thread_cpu_s() - caller0);
        const auto still_lapsed = service.stats();
        CHECK(still_lapsed.frames_drawn == lapsed.frames_drawn);
        CHECK(still_lapsed.frames_reused == lapsed.frames_reused);
        CHECK(after_cpu < 0.05);
        // Asking again restarts the drawing, but never serves the stale frame: what comes back is
        // nothing yet, or (if the renderer was quick) a frame of the pose published now.
        pose.sim_time_s = 9.0;
        service.publish_poses({pose});
        const auto again = service.frame(7);
        CHECK(again.jpeg.empty() || again.sim_time_s == 9.0);
    }

    // The "camera:" log: a line a period while drawing, none while idle, and a viewer that
    // comes and goes neither floods it nor loses what it watched.
    {
        using namespace std::chrono_literals;
        using Clock = std::chrono::steady_clock;
        std::mutex lines_mutex;
        std::vector<std::pair<Clock::time_point, std::string>> lines;
        skysim::render::RenderService::Config lcfg;
        lcfg.camera = cam;
        lcfg.scene = skysim::render::load_scene("", 1);
        lcfg.fps = 50.0;
        lcfg.threads = 1;
        lcfg.demand_window_s = 0.2;
        lcfg.log_every_s = 0.8;
        lcfg.log_sink = [&](const char *line) {
            std::lock_guard<std::mutex> lock(lines_mutex);
            lines.emplace_back(Clock::now(), line);
        };
        skysim::render::RenderService service(lcfg);
        skysim::render::RenderService::Pose pose;
        pose.vehicle_id = 4;
        pose.position_ned = pos;
        service.publish_poses({pose});
        std::this_thread::sleep_for(300ms);
        {
            std::lock_guard<std::mutex> lock(lines_mutex);
            CHECK(lines.empty()); // nothing drawn, nothing to say
        }

        // Four short looks, each well under the log period, then nobody for two periods.
        for (int look = 0; look < 4; ++look) {
            uint64_t seq = 0;
            const auto until = Clock::now() + 150ms;
            while (Clock::now() < until) {
                seq = service.frame(4, seq, 1000ms).seq;
            }
            std::this_thread::sleep_for(350ms); // past the demand window: idle again
        }
        std::this_thread::sleep_for(1700ms);
        const auto totals = service.stats();

        std::lock_guard<std::mutex> lock(lines_mutex);
        std::printf("test_render: camera log lines:\n");
        for (const auto &[at, line] : lines) {
            std::printf("  %s\n", line.c_str());
        }
        // Never more than one log event a period: a summary and the idle line right behind it
        // are one event; anything else is a period apart (less a little scheduling slack).
        size_t events = 0;
        unsigned long long summarised = 0;
        for (size_t i = 0; i < lines.size(); ++i) {
            const bool idle = lines[i].second.find("idle, nobody watching") != std::string::npos;
            const bool paired = idle && i > 0 && lines[i].first - lines[i - 1].first < 20ms &&
                                lines[i - 1].second.find("fps each") != std::string::npos;
            if (!paired) {
                if (events > 0) {
                    CHECK(lines[i].first - lines[i - 1].first > 700ms);
                }
                ++events;
            }
            unsigned long long drawn = 0, resent = 0;
            const size_t at = lines[i].second.find(" drawn + ");
            if (at != std::string::npos) {
                const size_t num = lines[i].second.rfind(", ", at);
                std::sscanf(lines[i].second.c_str() + num + 2, "%llu drawn + %llu re-sent", &drawn, &resent);
                summarised += drawn + resent;
            }
        }
        // Nothing the viewer watched went unreported: the summaries add up to every frame, and
        // the last thing said is that the camera went idle.
        CHECK(summarised == totals.frames_drawn + totals.frames_reused);
        CHECK(totals.frames_drawn + totals.frames_reused > 4);
        CHECK(events >= 2 && events <= 4);
        CHECK(!lines.empty() && lines.back().second.find("idle, nobody watching") != std::string::npos);
    }

    // One render thread is the service's own: no pool at all.
    {
        skysim::render::RenderService::Config one;
        one.camera = cam;
        one.scene = skysim::render::load_scene("", 1);
        one.threads = 1;
        skysim::render::RenderService service(one);
        CHECK(service.threads() == 1);
        skysim::render::RenderService::Pose pose;
        pose.vehicle_id = 1;
        pose.position_ned = pos;
        service.publish_poses({pose});
        CHECK(!service.frame(1, 0, std::chrono::milliseconds(2000)).jpeg.empty());
    }

    {
        const auto work = std::filesystem::temp_directory_path() / "skysim_render_scan";
        test_scan_colours(work);
        test_scan_depth_order(work);
        test_scan_far_view(work);
        test_scan_dock(work);
        test_scan_hole(work);
        test_scan_close(work);
        test_scan_vehicles(work);
        test_damaged_visual(work);
        std::filesystem::remove_all(work);
    }
    test_ground_cache(dir);
    test_still_camera_settles();
    test_resize();
    test_rejects_change_nothing();
    test_camera_modes();
    test_picture_size_change();
    test_stale_frame_dropped();
    test_rate_when_a_viewer_leaves();
    test_view_that_fits_is_refined();
    test_unfit_view_is_resent();
    test_buried_mesh_prefetch();
    test_camera_settings_checks();
    test_first_vehicle_follows_modes();

    std::filesystem::remove_all(dir);
    if (g_failures == 0) {
        std::printf("test_render: OK\n");
    }
    return g_failures == 0 ? 0 : 1;
}
