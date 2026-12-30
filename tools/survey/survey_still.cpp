// Render survey stills of a cooked world from poses given on stdin, without a simulator.
//
// The server's GET /instances/<n>/still.jpg draws a frame from wherever a vehicle is; this
// draws the same frame — same scene, same texture seed, same render_still() — from wherever
// it is told, so a survey's photo set can be produced without flying anything. It is the
// renderer behind tools/survey/survey_fixture.py, which plans the grid and writes the
// geotags; on its own it is also the quickest way to benchmark a still.
//
//   survey_still --tiles build/demo/tiles --out /tmp/frames < poses.csv
//
// Pose lines: name,north_m,east_m,down_m,yaw_deg,pitch_deg,roll_deg (camera axes, NED; '#'
// starts a comment). For each frame one CSV line goes to stdout:
//   name,lat,lon,alt_amsl,alt_rel,yaw,pitch,roll,render_ms
//
// --light R,G,B scales every rendered pixel by those per-channel gains before the JPEG encode
// (TASK-3153: dusk, overcast and low-sun looks for the Guardian bench). The sun's direction and
// the cast shadows stay the renderer's own; without the flag the frame is untouched.
//
// Two questions about a world's solid geometry, the one a drone hits (TASK-4134). --distances N
// writes NAME.distances.csv beside each frame: x,y,picture_m,solid_m for every N-th pixel each way
// that shows a scan's photo, how far along the pixel's ray the photo's surface is and how far the
// first solid thing (empty: none). --rays draws nothing: each line on stdin is a ray,
// north_m,east_m,down_m,dir_north,dir_east,dir_down,max_m, and is answered by the metres to the
// first solid thing on it, ground included, or an empty line.
#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "core/geo.h"
#include "core/thread_pool.h"
#include "core/world.h"
#include "render/jpeg.h"
#include "render/scan_raster.h"
#include "render/scene.h"
#include "render/still.h"

namespace {

struct Options {
    std::string tiles;
    std::string out = ".";
    uint32_t seed = 1;
    int threads = 0; // 0 = hardware concurrency
    int repeat = 1;
    double light[3] = {1.0, 1.0, 1.0}; // per-channel gain after rendering; 1,1,1 = untouched
    int distances = 0;                 // > 0: picture and solid distances at every so many pixels
    bool rays = false;                 // answer rays instead of drawing frames
    skysim::render::StillRequest request;
    skysim::core::GeoOrigin home{42.1403890, 24.7645490, 0.0}; // skysim's default --spawn-home
};

[[noreturn]] void usage(const char *why) {
    std::fprintf(stderr, "survey_still: %s\n", why);
    std::fprintf(stderr, "usage: survey_still [--tiles DIR] --out DIR [--seed N] [--threads N] [--size WxH]\n"
                         "                    [--hfov DEG] [--range M] [--quality Q] [--home LAT,LON,ALT]\n"
                         "                    [--repeat N] [--light R,G,B] [--distances N] < poses.csv\n"
                         "       survey_still [--tiles DIR] --rays < rays.csv\n");
    std::exit(2);
}

double number(const char *flag, const char *text) {
    char *end = nullptr;
    const double v = std::strtod(text, &end);
    if (end == text || *end != '\0' || !std::isfinite(v)) {
        usage(flag);
    }
    return v;
}

// A whole number in [lo, hi]; anything else is a usage error, never an out-of-range cast.
long long whole(const char *flag, const char *text, long long lo, long long hi) {
    const double v = number(flag, text);
    if (v != std::floor(v) || v < static_cast<double>(lo) || v > static_cast<double>(hi)) {
        usage(flag);
    }
    return static_cast<long long>(v);
}

Options parse(int argc, char **argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        const auto value = [&](const char *flag) -> const char * {
            if (i + 1 >= argc) {
                usage(flag);
            }
            return argv[++i];
        };
        const char *a = argv[i];
        if (std::strcmp(a, "--tiles") == 0) {
            o.tiles = value(a);
        } else if (std::strcmp(a, "--out") == 0) {
            o.out = value(a);
        } else if (std::strcmp(a, "--seed") == 0) {
            o.seed = static_cast<uint32_t>(whole(a, value(a), 0, 4294967295LL));
        } else if (std::strcmp(a, "--threads") == 0) {
            o.threads = static_cast<int>(whole(a, value(a), 0, 256));
        } else if (std::strcmp(a, "--repeat") == 0) {
            o.repeat = static_cast<int>(whole(a, value(a), 1, 100000));
        } else if (std::strcmp(a, "--size") == 0) {
            const char *v = value(a);
            const char *x = std::strchr(v, 'x');
            if (x == nullptr) {
                usage(a);
            }
            const std::string w(v, x);
            o.request.width = static_cast<int>(whole(a, w.c_str(), 1, 100000));
            o.request.height = static_cast<int>(whole(a, x + 1, 1, 100000));
        } else if (std::strcmp(a, "--hfov") == 0) {
            o.request.hfov_deg = number(a, value(a));
        } else if (std::strcmp(a, "--range") == 0) {
            o.request.range_m = number(a, value(a));
        } else if (std::strcmp(a, "--quality") == 0) {
            o.request.quality = static_cast<int>(whole(a, value(a), 1, 100));
        } else if (std::strcmp(a, "--home") == 0) {
            if (std::sscanf(value(a), "%lf,%lf,%lf", &o.home.lat_deg, &o.home.lon_deg, &o.home.alt_amsl_m) !=
                3) {
                usage(a);
            }
        } else if (std::strcmp(a, "--distances") == 0) {
            o.distances = static_cast<int>(whole(a, value(a), 1, 4096));
        } else if (std::strcmp(a, "--rays") == 0) {
            o.rays = true;
        } else if (std::strcmp(a, "--light") == 0) {
            char extra = 0;
            double *g = o.light;
            if (std::sscanf(value(a), "%lf,%lf,%lf%c", &g[0], &g[1], &g[2], &extra) != 3) {
                usage(a);
            }
            for (int c = 0; c < 3; ++c) {
                if (!std::isfinite(g[c]) || g[c] < 0.0 || g[c] > 4.0) {
                    usage("--light gains must be in 0..4");
                }
            }
        } else {
            usage(a);
        }
    }
    const std::string bad = o.request.invalid();
    if (!bad.empty()) {
        usage(bad.c_str());
    }
    if (o.repeat < 1) {
        usage("--repeat must be at least 1");
    }
    return o;
}

// Scales each channel by its gain, rounding and clamping to 0..255. Gains of exactly 1 leave the
// image as rendered, byte for byte.
void apply_light(skysim::render::Image *image, const double (&gain)[3]) {
    if (gain[0] == 1.0 && gain[1] == 1.0 && gain[2] == 1.0) {
        return;
    }
    for (size_t i = 0; i < image->rgb.size(); ++i) {
        const double v = std::round(image->rgb[i] * gain[i % 3]);
        image->rgb[i] = static_cast<uint8_t>(std::clamp(v, 0.0, 255.0));
    }
}

// The next `count` comma-separated numbers of a line. The whole field is the number: "12junk" is
// malformed, not 12.
bool read_numbers(std::istream &fields, double *v, int count) {
    for (int i = 0; i < count; ++i) {
        std::string f;
        if (!std::getline(fields, f, ',')) {
            return false;
        }
        char *end = nullptr;
        v[i] = std::strtod(f.c_str(), &end);
        if (end == f.c_str() || !std::isfinite(v[i])) {
            return false;
        }
        while (*end != '\0' && std::isspace(static_cast<unsigned char>(*end)) != 0) {
            ++end;
        }
        if (*end != '\0') {
            return false;
        }
    }
    return true;
}

// What is solid in the world of a tiles directory, as skysim's physics loads it.
std::unique_ptr<skysim::core::World> solid_world(const std::string &tiles) {
    auto world = std::make_unique<skysim::core::World>(skysim::core::WorldConfig{});
    world->add_ground_plane();
    if (!tiles.empty()) {
        world->load_ground(tiles);
        world->load_tiles(tiles);
    }
    return world;
}

int answer_rays(const std::string &tiles) {
    const auto world = solid_world(tiles);
    std::string line;
    while (std::getline(std::cin, line)) {
        std::stringstream fields(line);
        double v[7];
        const bool ok = read_numbers(fields, v, 7);
        const double length = ok ? std::hypot(v[3], v[4], v[5]) : 0.0;
        if (!(length > 0.0) || !(v[6] > 0.0)) {
            std::fprintf(stderr, "survey_still: bad ray line: %s\n", line.c_str());
            return 2;
        }
        const double hit =
            world->raycast({v[0], v[1], v[2]}, {v[3] / length, v[4] / length, v[5] / length}, v[6]);
        if (hit >= 0.0) {
            std::printf("%.3f", hit);
        }
        std::printf("\n");
    }
    return 0;
}

// --distances: the depths are the renderer's own, of the scan as it was drawn into this frame, and
// only where the frame shows its photo (`surface`), not something in front of it.
bool write_distances(const std::string &path, const Options &o, const skysim::render::ScanLayer &scan,
                     const skysim::core::World &world, const skysim::render::Camera &camera,
                     const std::vector<int32_t> &surface) {
    const std::vector<skysim::core::ClearSquare> no_docks;
    skysim::render::ScanView view(scan, camera, no_docks, 0, 1);
    view.project(nullptr, true);
    std::vector<float> depth(surface.size(), std::numeric_limits<float>::infinity());
    std::vector<int32_t> ids(surface.size(), skysim::render::kSurfaceSky);
    view.fill(0, 0, o.request.height, depth, ids);
    std::ofstream f(path);
    f << "x,y,picture_m,solid_m\n";
    for (int y = o.distances / 2; y < o.request.height; y += o.distances) {
        for (int x = o.distances / 2; x < o.request.width; x += o.distances) {
            const size_t i = static_cast<size_t>(y) * o.request.width + static_cast<size_t>(x);
            if (surface[i] != skysim::render::kSurfaceScan) {
                continue;
            }
            const skysim::core::Vec3 ray = camera.ray(x, y);
            const auto &fwd = camera.forward();
            const double picture = depth[i] / (ray[0] * fwd[0] + ray[1] * fwd[1] + ray[2] * fwd[2]);
            const double solid = world.raycast(camera.position(), ray, o.request.range_m);
            char row[96];
            std::snprintf(row, sizeof(row), solid >= 0.0 ? "%d,%d,%.3f,%.3f\n" : "%d,%d,%.3f,\n", x, y,
                          picture, solid);
            f << row;
        }
    }
    f.close();
    return static_cast<bool>(f);
}

} // namespace

int main(int argc, char **argv) {
    const Options o = parse(argc, argv);
    if (o.rays) {
        return answer_rays(o.tiles);
    }
    std::filesystem::create_directories(o.out);

    size_t tiles = 0;
    const auto scene = skysim::render::load_scene(o.tiles, o.seed, &tiles);
    std::fprintf(stderr, "survey_still: %zu tile(s), %zu triangle(s), %zu building(s), seed %u\n", tiles,
                 scene->triangle_count(), scene->building_count(), o.seed);

    std::unique_ptr<skysim::core::World> solid;
    if (o.distances > 0) {
        if (scene->scan() == nullptr) {
            std::fprintf(stderr, "survey_still: --distances: no survey scan in %s\n", o.tiles.c_str());
            return 2;
        }
        solid = solid_world(o.tiles);
    }

    const int threads =
        o.threads > 0 ? o.threads : std::max(1, static_cast<int>(std::thread::hardware_concurrency()));
    // The caller helps, so threads - 1 workers make `threads` in all.
    skysim::core::ThreadPool pool(std::max(1, threads - 1));
    skysim::core::ThreadPool *workers = threads > 1 ? &pool : nullptr;

    std::printf("name,lat,lon,alt_amsl,alt_rel,yaw,pitch,roll,render_ms\n");
    std::string line;
    int frames = 0;
    while (std::getline(std::cin, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        std::stringstream fields(line);
        std::string name;
        std::getline(fields, name, ',');
        double v[6];
        if (name.empty() || name.find('/') != std::string::npos || !read_numbers(fields, v, 6)) {
            std::fprintf(stderr, "survey_still: bad pose line: %s\n", line.c_str());
            return 2;
        }

        const skysim::core::Vec3 position{v[0], v[1], v[2]};
        const skysim::core::Quat camera = skysim::render::camera_quat_from_angles(v[3], v[4], v[5]);
        const skysim::render::CameraAngles angles = skysim::render::angles_from_camera_quat(camera);

        skysim::render::Image image;
        std::vector<int32_t> surface;
        const auto t0 = std::chrono::steady_clock::now();
        for (int r = 0; r < o.repeat; ++r) {
            image = skysim::render::render_still(*scene, position, camera, o.request, workers, true,
                                                 solid ? &surface : nullptr);
        }
        const auto t1 = std::chrono::steady_clock::now();
        apply_light(&image, o.light);
        const auto jpeg = skysim::render::encode_jpeg(image, o.request.quality);
        const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count() / o.repeat;

        const std::string path = (std::filesystem::path(o.out) / name).string();
        std::ofstream f(path, std::ios::binary);
        f.write(reinterpret_cast<const char *>(jpeg.data()), static_cast<std::streamsize>(jpeg.size()));
        f.close();
        if (jpeg.empty() || !f) {
            std::fprintf(stderr, "survey_still: failed writing %s\n", path.c_str());
            return 1;
        }
        if (solid) {
            const auto lens = skysim::render::Camera::with_attitude(
                skysim::render::still_camera_config(o.request), position, camera);
            const std::string beside =
                std::filesystem::path(path).replace_extension(".distances.csv").string();
            if (!write_distances(beside, o, *scene->scan(), *solid, lens, surface)) {
                std::fprintf(stderr, "survey_still: failed writing %s\n", beside.c_str());
                return 1;
            }
        }

        const skysim::core::GeoPoint geo = skysim::core::geo_from_ned(o.home, v[0], v[1], v[2]);
        std::printf("%s,%.9f,%.9f,%.3f,%.3f,%.4f,%.4f,%.4f,%.1f\n", name.c_str(), geo.lat_deg, geo.lon_deg,
                    geo.alt_amsl_m, geo.alt_rel_m, angles.yaw_deg, angles.pitch_deg, angles.roll_deg, ms);
        std::fflush(stdout);
        ++frames;
    }
    std::fprintf(stderr, "survey_still: %d frame(s) in %s\n", frames, o.out.c_str());
    return 0;
}
