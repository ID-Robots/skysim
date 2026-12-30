#include "render/raster.h"

#include "render/scan_raster.h"
#include "render/shading.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <optional>

namespace skysim::render {
namespace {

using core::Vec3;

Vec3 sub(const Vec3 &a, const Vec3 &b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }

double dot(const Vec3 &a, const Vec3 &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

// Near plane, metres in front of the camera. Geometry closer than this is clipped off.
constexpr double kNear = 0.25;

// Ground further than this is shaded as if it were this far: it is fully filtered and
// fully hazed long before, and a texture lookup at astronomic coordinates is not defined.
constexpr double kMaxGroundM = 20000.0;

struct CamVertex {
    double x, y, z; // camera space: right, down, forward
};

// One band of rows, owned by one thread.
struct Band {
    int y0;
    int y1;
    std::vector<float> depth;
    std::vector<int32_t> ids;
};

// A convex polygon in a triangle's plane, in world coordinates.
using Polygon = std::vector<Vec3>;

// The part of `in` on one side of a vertical plane: where coordinate `axis` (0 north, 1 east) is
// at least `at` (keep_above) or at most `at` (Sutherland-Hodgman).
Polygon clip(const Polygon &in, int axis, double at, bool keep_above) {
    Polygon out;
    for (size_t k = 0; k < in.size(); ++k) {
        const Vec3 &a = in[k];
        const Vec3 &b = in[(k + 1) % in.size()];
        const double da = keep_above ? a[axis] - at : at - a[axis];
        const double db = keep_above ? b[axis] - at : at - b[axis];
        if (da >= 0.0) {
            out.push_back(a);
        }
        if ((da < 0.0) != (db < 0.0)) {
            const double s = da / (da - db);
            out.push_back({a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s, a[2] + (b[2] - a[2]) * s});
        }
    }
    return out;
}

// What of `polygons` lies outside square c (TASK-3069): four convex pieces each, the ground north
// of it, south of it, and east and west of it between those two.
std::vector<Polygon> outside(const std::vector<Polygon> &polygons, const core::ClearSquare &c) {
    const double n0 = c.north_m - c.half_m;
    const double n1 = c.north_m + c.half_m;
    const double e0 = c.east_m - c.half_m;
    const double e1 = c.east_m + c.half_m;
    std::vector<Polygon> out;
    const auto keep = [&out](Polygon p) {
        if (p.size() >= 3) {
            out.push_back(std::move(p));
        }
    };
    for (const Polygon &p : polygons) {
        double lo_n = p[0][0], hi_n = p[0][0], lo_e = p[0][1], hi_e = p[0][1];
        for (const Vec3 &v : p) {
            lo_n = std::min(lo_n, v[0]);
            hi_n = std::max(hi_n, v[0]);
            lo_e = std::min(lo_e, v[1]);
            hi_e = std::max(hi_e, v[1]);
        }
        if (hi_n < n0 || lo_n > n1 || hi_e < e0 || lo_e > e1) {
            out.push_back(p); // clear of the square: whole
            continue;
        }
        keep(clip(p, 0, n1, true));
        keep(clip(p, 0, n0, false));
        const Polygon band = clip(clip(p, 0, n0, true), 0, n1, false);
        if (band.size() >= 3) {
            keep(clip(band, 1, e1, true));
            keep(clip(band, 1, e0, false));
        }
    }
    return out;
}

void fill(const std::vector<ScreenTriangle> &tris, int width, Band &band) {
    for (const ScreenTriangle &t : tris) {
        if (t.max_y < band.y0 || t.min_y >= band.y1) {
            continue;
        }
        const float area = (t.x[1] - t.x[0]) * (t.y[2] - t.y[0]) - (t.x[2] - t.x[0]) * (t.y[1] - t.y[0]);
        if (std::abs(area) < 1e-9f) {
            continue;
        }
        const float inv_area = 1.0f / area;
        const int ys = std::max(band.y0, t.min_y);
        const int ye = std::min(band.y1 - 1, t.max_y);
        const int xs = std::max(0, static_cast<int>(std::floor(std::min({t.x[0], t.x[1], t.x[2]}))));
        const int xe = std::min(width - 1, static_cast<int>(std::ceil(std::max({t.x[0], t.x[1], t.x[2]}))));
        for (int y = ys; y <= ye; ++y) {
            const float py = static_cast<float>(y) + 0.5f;
            for (int x = xs; x <= xe; ++x) {
                const float px = static_cast<float>(x) + 0.5f;
                const float w0 = ((t.x[1] - px) * (t.y[2] - py) - (t.x[2] - px) * (t.y[1] - py)) * inv_area;
                const float w1 = ((t.x[2] - px) * (t.y[0] - py) - (t.x[0] - px) * (t.y[2] - py)) * inv_area;
                const float w2 = 1.0f - w0 - w1;
                if (w0 < 0.0f || w1 < 0.0f || w2 < 0.0f) {
                    continue;
                }
                const float inv_w = w0 * t.inv_w[0] + w1 * t.inv_w[1] + w2 * t.inv_w[2];
                if (inv_w <= 0.0f) {
                    continue;
                }
                const float z = 1.0f / inv_w;
                const size_t i =
                    static_cast<size_t>(y - band.y0) * static_cast<size_t>(width) + static_cast<size_t>(x);
                // Ties go to the lower triangle index, so the winner never depends on the
                // order triangles arrive in.
                if (z < band.depth[i] || (z == band.depth[i] && static_cast<int32_t>(t.tri) < band.ids[i])) {
                    band.depth[i] = z;
                    band.ids[i] = static_cast<int32_t>(t.tri);
                }
            }
        }
    }
}

} // namespace

Image Rasterizer::render(const RasterScene &scene, const Camera &camera, core::ThreadPool *pool,
                         std::vector<int32_t> *surface, bool caller_runs, const GroundMarkers *markers,
                         GroundCache *ground_cache, const GroundMarkers *clear_around,
                         const std::vector<VehicleBox> *vehicles) const {
    Image image;
    std::vector<ScreenTriangle> tris;
    MarkerView marker_view;
    RasterScene::Clearings clear; // the docks no building stands on (TASK-3069)
    // Eight rows a band, at most 256 bands: enough to balance a small pilot frame across the
    // workers, few enough that each band's scan of the screen-triangle list stays cheap.
    const int bands = pool != nullptr ? std::clamp(cfg_.height / 8, 1, 256) : 1;
    // A survey scan in the scene (TASK-4134), and the markers, which then lie on its ground and are
    // laid over the finished picture (lay_plates) instead of being part of the plane z = 0.
    const ScanLayer *scan = scene.scan();
    std::optional<ScanView> scan_view;
    MarkerView plates;
    // Setup: the frame buffers and the pass over the whole world that picks what is in shot.
    // With caller_runs = false it runs on a pool worker like the rest, so the caller's thread
    // (an HTTP worker at normal priority) does none of the work.
    const auto setup = [&] {
        image.width = cfg_.width;
        image.height = cfg_.height;
        image.rgb.assign(static_cast<size_t>(cfg_.width) * cfg_.height * 3, 0);
        if (surface != nullptr) {
            surface->assign(static_cast<size_t>(cfg_.width) * cfg_.height, kSurfaceSky);
        }
        clear = dock_clearings(clear_around);
        transform(scene, camera, clear, tris);
        // The dock markers in shot, once a frame (a marker's texture is built here the first
        // time one is, so on a worker too).
        if (scan != nullptr) {
            plates = MarkerView(markers, camera, scan);
            scan_view.emplace(*scan, camera, clear, static_cast<int32_t>(scene.triangle_count()), bands,
                              vehicles);
        } else {
            marker_view = MarkerView(markers, camera);
        }
        if (ground_cache != nullptr) {
            ground_cache->set_clearings(clear);
            ground_cache->begin_frame();
        }
    };
    if (pool != nullptr && !caller_runs) {
        pool->parallel_for(1, [&](size_t, size_t) { setup(); }, false);
    } else {
        setup();
    }
    if (scan_view) {
        scan_view->project(pool, caller_runs);
    }

    const Vec3 eye = camera.position();
    const auto &normals = scene.normals();
    const auto &triangles = scene.triangles();

    // The pilot camera's ground fast path (with a ground cache, TASK-2661): a pixel no triangle
    // covers and that sees the ground plane is the commonest pixel of a camera looking down, and
    // for it the ray, the hit point and the footprint are closed forms of the pixel's position.
    // The ray, un-normalised, is forward + right * cx + down * cy (tangent-plane coordinates),
    // so its forward component is 1, and the ground (plane normal n = down, the camera h above
    // it) is hit at h / r_z along it. The footprint is Camera::footprint's for that plane, which
    // works out to (h / focal) * r_z^-1.5. The same numbers as the general path below to within
    // rounding; the stills, which have no cache, keep the general path exactly.
    //
    // A flat roof seen from above is the same with its own height in h's place (TASK-4039), and the
    // cache keeps its colour as it does the ground's.
    const bool fast_ground = ground_cache != nullptr && eye[2] < 0.0;
    struct Plane {
        int32_t id;       // what the fill left in the pixel
        int32_t cache_id; // the surface's name in the ground cache
        double below_m;   // how far below the eye the level plane it lies in is; 0: in none
        double footprint_k;
    };
    const auto plane_of = [&](int32_t id) -> Plane {
        double below_m = -eye[2];
        int32_t cache_id = kSurfaceGround;
        if (id >= 0) {
            const SurfaceFrame &f = scene.frame_of(static_cast<size_t>(id));
            below_m = f.flat_roof() ? std::max(f.z_top - eye[2], 0.0) : 0.0;
            cache_id = f.first_tri;
        }
        return {id, cache_id, below_m, below_m / camera.focal_px()};
    };
    const Plane ground_plane = plane_of(kSurfaceGround);
    const Vec3 &fwd = camera.forward();
    const Vec3 &right = camera.right();
    const Vec3 &down = camera.down();
    const double tan_x = camera.tan_half_x();
    const double step_x = 2.0 / cfg_.width * tan_x;

    // The pixel's ray, un-normalised as above: its forward component is 1, so a depth is how far along it.
    const auto ray_of = [&](double cx, double cy) -> Vec3 {
        return {fwd[0] + right[0] * cx + down[0] * cy, fwd[1] + right[1] * cx + down[1] * cy,
                fwd[2] + right[2] * cx + down[2] * cy};
    };
    // Whether the plane z = 0, met `t` along ray r, is the ground there: not where the scan has its own.
    const auto plane_there = [&](const Vec3 &r, double t) {
        return scan == nullptr || !scan->covers(eye[0] + r[0] * t, eye[1] + r[1] * t);
    };
    // Scanned ground in the made-up ground's colours, `z` deep: where it is, and a pixel's width on it.
    const auto made_up_at = [&](double cx, double cy, double z, double &footprint) -> Vec3 {
        const Vec3 r = ray_of(cx, cy);
        footprint = z / camera.focal_px() / std::sqrt(std::max(std::fabs(r[2]), 0.25));
        return {eye[0] + r[0] * z, eye[1] + r[1] * z, eye[2] + r[2] * z};
    };
    const auto shade_scan = [&](int x, int y, int32_t id, double z, ScanView::Shader &shader,
                                GroundCache::Sampler *sampler) {
        const double cx = (x + 0.5) * step_x - tan_x;
        const double cy = ((y + 0.5) / cfg_.height * 2.0 - 1.0) * camera.tan_half_y();
        double colour[3];
        if (scan_view->photo(id)) {
            shader.colour(id, cx, cy, colour); // sunlit already: the air between is all that is added
        } else if (scan_view->vehicle(id)) {
            scan_view->vehicle_colour(id, colour);
        } else {
            double footprint = 0.0;
            const Vec3 p = made_up_at(cx, cy, z, footprint);
            if (sampler != nullptr) {
                sampler->lit(p[0], p[1], footprint, colour);
            } else {
                scene.lit_colour(kSurfaceGround, p, footprint, colour, clear.empty() ? nullptr : &clear);
            }
        }
        const double haze =
            haze_at(z * std::sqrt(1.0 + cx * cx + cy * cy), cfg_.max_range_m, cfg_.haze_start);
        const size_t i = static_cast<size_t>(y) * cfg_.width + static_cast<size_t>(x);
        for (int c = 0; c < 3; ++c) {
            image.rgb[i * 3 + static_cast<size_t>(c)] = to_byte(mix(colour[c], kSkyHorizon[c], haze));
        }
        if (surface != nullptr) {
            (*surface)[i] = scan_view->photo(id)     ? kSurfaceScan
                            : scan_view->vehicle(id) ? kSurfaceUnknown
                                                     : kSurfaceGround;
        }
    };
    // The dock markers of a world with a scan, over the band's finished pixels. A plate lies flat at
    // the ground's height at its centre. Ground that stands a little proud of it does not hide it;
    // whatever else is in front of it does, a vehicle that stands on it too.
    const auto lay_plates = [&](const Band &band) {
        for (const MarkerView::Visible &v : plates.visible()) {
            const double above = v.down_m - eye[2];
            for (int y = std::max(v.y0, band.y0); y <= std::min(v.y1, band.y1 - 1); ++y) {
                const double cy = ((y + 0.5) / cfg_.height * 2.0 - 1.0) * camera.tan_half_y();
                for (int x = v.x0; x <= v.x1; ++x) {
                    const double cx = (x + 0.5) * step_x - tan_x;
                    const Vec3 r = ray_of(cx, cy);
                    if (!(r[2] > 1e-9)) {
                        continue;
                    }
                    const double z = above / r[2];
                    const Vec3 p{eye[0] + r[0] * z, eye[1] + r[1] * z, v.down_m};
                    const double footprint =
                        std::min(above / camera.focal_px() / (r[2] * std::sqrt(r[2])), 1e3);
                    double marker = 0.0;
                    const double covered = v.plate(p[0], p[1], footprint, marker);
                    if (!(covered > 0.0)) {
                        continue;
                    }
                    const size_t bi = static_cast<size_t>(y - band.y0) * cfg_.width + static_cast<size_t>(x);
                    const auto front = static_cast<double>(band.depth[bi]);
                    if (band.ids[bi] == kSurfaceGround) {
                        const double plane = -eye[2] / r[2];
                        if (plane > 0.0 && plane < z * (1.0 - 1e-6) && plane_there(r, plane)) {
                            continue;
                        }
                    } else if (front < z) {
                        const Vec3 q{eye[0] + r[0] * front, eye[1] + r[1] * front, eye[2] + r[2] * front};
                        constexpr double kBesideM = 2.0;
                        if (scan_view->vehicle(band.ids[bi]) ||
                            std::hypot(q[0] - p[0], q[1] - p[1]) > kBesideM ||
                            -q[2] - scene.ground_height(q[0], q[1]) > ScanLayer::kGroundToleranceM) {
                            continue;
                        }
                    }
                    double colour[3] = {marker, marker, marker};
                    scene.light(kSurfaceGround, p, colour, clear.empty() ? nullptr : &clear);
                    const double haze =
                        haze_at(z * std::sqrt(1.0 + cx * cx + cy * cy), cfg_.max_range_m, cfg_.haze_start);
                    const size_t i = static_cast<size_t>(y) * cfg_.width + static_cast<size_t>(x);
                    for (int c = 0; c < 3; ++c) {
                        uint8_t &out = image.rgb[i * 3 + static_cast<size_t>(c)];
                        out = to_byte(mix(out / 255.0, mix(colour[c], kSkyHorizon[c], haze), covered));
                    }
                    if (surface != nullptr) {
                        (*surface)[i] = kSurfaceGround;
                    }
                }
            }
        }
    };

    const auto shade_band = [&](Band &band, GroundCache::Sampler *sampler) {
        Plane plane = ground_plane;
        std::optional<ScanView::Shader> shader;
        if (scan_view) {
            shader.emplace(*scan_view);
        }
        for (int y = band.y0; y < band.y1; ++y) {
            const double cy = ((y + 0.5) / cfg_.height * 2.0 - 1.0) * camera.tan_half_y();
            const double row[3] = {fwd[0] + down[0] * cy, fwd[1] + down[1] * cy, fwd[2] + down[2] * cy};
            for (int x = 0; x < cfg_.width; ++x) {
                const size_t bi = static_cast<size_t>(y - band.y0) * cfg_.width + static_cast<size_t>(x);
                if (scan_view && scan_view->shows(band.ids[bi])) {
                    shade_scan(x, y, band.ids[bi], static_cast<double>(band.depth[bi]), *shader, sampler);
                    continue;
                }
                if (band.ids[bi] != plane.id) {
                    plane = plane_of(band.ids[bi]);
                }
                if (fast_ground && sampler != nullptr && plane.below_m > 0.0) {
                    const double cx = (x + 0.5) * step_x - tan_x;
                    const double rx = row[0] + right[0] * cx;
                    const double ry = row[1] + right[1] * cx;
                    const double rz = row[2] + right[2] * cx;
                    const double rn = std::sqrt(rx * rx + ry * ry + rz * rz);
                    if (rz > 1e-9 * rn) {
                        const double inv = 1.0 / rz;
                        const double along = plane.below_m * inv;
                        const double distance = along * rn;
                        if (distance <= kMaxGroundM) {
                            const double north = eye[0] + rx * along;
                            const double east = eye[1] + ry * along;
                            const double footprint = std::min(plane.footprint_k * inv * std::sqrt(inv), 1e3);
                            double marker = 0.0;
                            const double covered =
                                marker_view.empty() || plane.id >= 0 // a marker lies on the ground
                                    ? 0.0
                                    : marker_view.albedo(x, y, north, east, footprint, marker);
                            if (!(covered > 0.0)) {
                                double colour[3];
                                sampler->lit(north, east, footprint, colour, plane.cache_id);
                                const double haze = haze_at(distance, cfg_.max_range_m, cfg_.haze_start);
                                const size_t pi =
                                    (static_cast<size_t>(y) * cfg_.width + static_cast<size_t>(x)) * 3;
                                for (int c = 0; c < 3; ++c) {
                                    image.rgb[pi + static_cast<size_t>(c)] =
                                        to_byte(mix(colour[c], kSkyHorizon[c], haze));
                                }
                                if (surface != nullptr) {
                                    (*surface)[static_cast<size_t>(y) * cfg_.width + static_cast<size_t>(x)] =
                                        plane.id;
                                }
                                continue;
                            }
                        }
                    }
                }
                const Vec3 dir = camera.ray(x, y);
                int32_t id = band.ids[bi];
                double t = -1.0;
                // The ground plane, intersected on its own: geometry below it (a basement in
                // a scanned tile, say) is underground and must lose to it, however the fill
                // went. Ties go to the mesh — a face lying on the ground is drawn as itself.
                const double ground_t = dir[2] > 1e-9 && eye[2] < 0.0 ? -eye[2] / dir[2] : -1.0;
                if (id >= 0) {
                    // Exact hit on the winning triangle's plane.
                    const Vec3 &n = normals[static_cast<size_t>(id)];
                    const double denom = dot(n, dir);
                    if (std::fabs(denom) > 1e-9) {
                        t = dot(n, sub(triangles[static_cast<size_t>(id)].a, eye)) / denom;
                    }
                    if (!(t > 0.0)) { // grazing: fall back to the filled depth
                        t = static_cast<double>(band.depth[bi]) / std::max(dot(dir, camera.forward()), 1e-9);
                    }
                    if (ground_t > 0.0 && ground_t < t * (1.0 - 1e-9) && plane_there(dir, ground_t)) {
                        id = kSurfaceGround;
                        t = ground_t;
                    }
                } else if (ground_t > 0.0) {
                    id = kSurfaceGround;
                    t = ground_t;
                } else {
                    id = kSurfaceSky;
                }

                double colour[3];
                if (id == kSurfaceSky) {
                    sky_colour(dir, colour);
                } else {
                    const double tt = id == kSurfaceGround ? std::min(t, kMaxGroundM) : t;
                    Vec3 p{eye[0] + dir[0] * tt, eye[1] + dir[1] * tt, eye[2] + dir[2] * tt};
                    if (id == kSurfaceGround) {
                        p[2] = 0.0; // on the plane, not a rounding error off it
                    }
                    const Vec3 normal =
                        id == kSurfaceGround ? Vec3{0.0, 0.0, -1.0} : normals[static_cast<size_t>(id)];
                    const double footprint = camera.footprint(dir, tt, normal);
                    double marker = 0.0;
                    // On the ground plane or on a ground mesh lying on it (a scanned tile's): a
                    // dock marker lies on either. A raised face hides it.
                    const double covered = !marker_view.empty() && scene.ground_level(id)
                                               ? marker_view.albedo(x, y, p[0], p[1], footprint, marker)
                                               : 0.0;
                    if (covered > 0.0) {
                        // A dock marker's plate: its albedo, blended with the ground's along the
                        // plate's edge, lit like the ground it lies on.
                        double ground[3] = {marker, marker, marker};
                        if (covered < 1.0) {
                            scene.albedo(id, p, footprint, ground);
                        }
                        for (int c = 0; c < 3; ++c) {
                            colour[c] = mix(ground[c], marker, covered);
                        }
                        scene.light(id, p, colour, clear.empty() ? nullptr : &clear);
                    } else if (sampler != nullptr && id == kSurfaceGround) {
                        sampler->lit(p[0], p[1], footprint, colour);
                    } else {
                        scene.lit_colour(id, p, footprint, colour, clear.empty() ? nullptr : &clear);
                    }
                    const double haze = haze_at(t, cfg_.max_range_m, cfg_.haze_start);
                    for (int c = 0; c < 3; ++c) {
                        colour[c] = mix(colour[c], kSkyHorizon[c], haze);
                    }
                }
                const size_t pi = (static_cast<size_t>(y) * cfg_.width + static_cast<size_t>(x)) * 3;
                for (int c = 0; c < 3; ++c) {
                    image.rgb[pi + static_cast<size_t>(c)] = to_byte(colour[c]);
                }
                if (surface != nullptr) {
                    (*surface)[static_cast<size_t>(y) * cfg_.width + static_cast<size_t>(x)] = id;
                }
            }
        }
        lay_plates(band);
    };

    const auto make_band = [&](int b, Band &band) {
        band.y0 = cfg_.height * b / bands;
        band.y1 = cfg_.height * (b + 1) / bands;
        if (band.y0 >= band.y1) {
            return false;
        }
        const size_t n = static_cast<size_t>(cfg_.width) * static_cast<size_t>(band.y1 - band.y0);
        band.depth.assign(n, std::numeric_limits<float>::infinity());
        band.ids.assign(n, kSurfaceGround);
        fill(tris, cfg_.width, band);
        if (scan_view) {
            scan_view->fill(b, band.y0, band.y1, band.depth, band.ids);
            scan_view->settle(band.y0, band.y1, band.depth, band.ids);
        }
        return true;
    };
    // Runs fn(b) for every band, taken as threads come free (on the pool as caller_runs says).
    const auto each_band = [&](const auto &fn) {
        if (pool == nullptr) {
            for (int b = 0; b < bands; ++b) {
                fn(b);
            }
            return;
        }
        const size_t workers = pool->size() + (caller_runs ? 1 : 0);
        std::atomic<int> next_band{0};
        pool->parallel_for(
            workers,
            [&](size_t begin, size_t end) {
                for (size_t w = begin; w < end; ++w) {
                    for (int b = next_band.fetch_add(1, std::memory_order_relaxed); b < bands;
                         b = next_band.fetch_add(1, std::memory_order_relaxed)) {
                        fn(b);
                    }
                }
            },
            caller_runs);
    };

    if (!fast_ground) {
        // Fill and shade each band in one go, its buffers its own.
        each_band([&](int b) {
            Band band;
            if (make_band(b, band)) {
                std::optional<GroundCache::Sampler> sampler;
                if (ground_cache != nullptr) {
                    sampler.emplace(*ground_cache);
                }
                shade_band(band, sampler ? &*sampler : nullptr);
            }
        });
        return image;
    }

    // With a ground cache, three steps. Every band is filled first; then the ground tiles the frame
    // reads are gathered from every 8th pixel each way — the ground's where no geometry above it and no
    // dock marker covers it, so a roof filling the picture costs no ground (a flat one, its own tiles), and
    // nor does the marker a vehicle on its dock looks down at (most of that first frame, and half of its
    // cold cost) — and built
    // across the pool at once (GroundCache::prepare: left to the bands, the ones that reach a tile
    // another is building wait for it); then the bands are shaded. A tile only a pixel between the
    // samples needs is built by its band.
    std::vector<Band> filled(static_cast<size_t>(bands));
    std::vector<std::vector<GroundCache::Key>> required(static_cast<size_t>(bands));
    std::vector<std::vector<GroundCache::Key>> optional(static_cast<size_t>(bands));
    constexpr int kStride = 8;
    each_band([&](int b) {
        Band &band = filled[static_cast<size_t>(b)];
        if (!make_band(b, band)) {
            return;
        }
        Plane plane = ground_plane;
        for (int y = band.y0; y < band.y1; ++y) {
            if (y % kStride != kStride / 2) {
                continue;
            }
            const double cy = ((y + 0.5) / cfg_.height * 2.0 - 1.0) * camera.tan_half_y();
            for (int x = kStride / 2; x < cfg_.width; x += kStride) {
                const size_t bi = static_cast<size_t>(y - band.y0) * cfg_.width + static_cast<size_t>(x);
                const int32_t id = band.ids[bi];
                const double cx = (x + 0.5) * step_x - tan_x;
                if (scan_view && scan_view->shows(id)) {
                    if (id == ScanView::kMadeUpGround) {
                        double footprint = 0.0;
                        const Vec3 p = made_up_at(cx, cy, static_cast<double>(band.depth[bi]), footprint);
                        GroundCache::tiles_for(p[0], p[1], footprint, required[static_cast<size_t>(b)],
                                               optional[static_cast<size_t>(b)]);
                    }
                    continue;
                }
                const double rx = fwd[0] + down[0] * cy + right[0] * cx;
                const double ry = fwd[1] + down[1] * cy + right[1] * cx;
                const double rz = fwd[2] + down[2] * cy + right[2] * cx;
                const double rn = std::sqrt(rx * rx + ry * ry + rz * rz);
                if (!(rz > 1e-9 * rn)) {
                    continue;
                }
                if (id != plane.id) {
                    plane = plane_of(id);
                }
                const double inv = 1.0 / rz;
                const bool roof = id >= 0 && plane.below_m > 0.0;
                const Plane &read = roof ? plane : ground_plane;
                const double along = read.below_m * inv;
                if (id >= 0 && !roof) {
                    // Geometry in front: no ground read here. Unless the geometry is below the ground
                    // plane (a basement in a scanned tile): the plane wins there, as shade_band
                    // decides it — the same test, the ray here being along * |r| to the ground and t
                    // |r| to the triangle, so the ratio is the same. A roof above the plane skips.
                    const Vec3 r{rx, ry, rz};
                    const Vec3 &n = normals[static_cast<size_t>(id)];
                    const double denom = dot(n, r);
                    double t = -1.0;
                    if (std::fabs(denom) > 1e-9) {
                        t = dot(n, sub(triangles[static_cast<size_t>(id)].a, eye)) / denom;
                    }
                    if (!(t > 0.0)) {
                        t = static_cast<double>(band.depth[bi]); // grazing: the filled depth (r . fwd = 1)
                    }
                    if (!(along < t * (1.0 - 1e-9)) || !plane_there(r, along)) {
                        continue;
                    }
                }
                if (along * rn > kMaxGroundM) {
                    continue;
                }
                const double north = eye[0] + rx * along;
                const double east = eye[1] + ry * along;
                const double footprint = std::min(read.footprint_k * inv * std::sqrt(inv), 1e3);
                double marker = 0.0;
                if (!roof && !marker_view.empty() &&
                    marker_view.albedo(x, y, north, east, footprint, marker) > 0.0) {
                    continue; // a dock marker's plate: drawn without the cache (shade_band)
                }
                GroundCache::tiles_for(north, east, footprint, required[static_cast<size_t>(b)],
                                       optional[static_cast<size_t>(b)], read.cache_id);
            }
        }
    });
    std::vector<GroundCache::Key> all_required;
    std::vector<GroundCache::Key> all_optional;
    for (int b = 0; b < bands; ++b) {
        all_required.insert(all_required.end(), required[static_cast<size_t>(b)].begin(),
                            required[static_cast<size_t>(b)].end());
        all_optional.insert(all_optional.end(), optional[static_cast<size_t>(b)].begin(),
                            optional[static_cast<size_t>(b)].end());
    }
    ground_cache->prepare(all_required, all_optional, pool, caller_runs);
    // From here the lighter levels a pixel may blend in are the ones built now: shading builds
    // only tiles a pixel needs, and those do not change which pixels blend (GroundCache::seal).
    ground_cache->seal();
    each_band([&](int b) {
        Band &band = filled[static_cast<size_t>(b)];
        if (band.y0 < band.y1) {
            GroundCache::Sampler sampler(*ground_cache);
            shade_band(band, &sampler);
        }
    });
    return image;
}

void Rasterizer::transform(const RasterScene &scene, const Camera &camera,
                           const std::vector<core::ClearSquare> &clear,
                           std::vector<ScreenTriangle> &out) const {
    const Vec3 eye = camera.position();
    const Vec3 &fwd = camera.forward();
    const Vec3 &right = camera.right();
    const Vec3 &down = camera.down();
    const double half_w = cfg_.width * 0.5;
    const double half_h = cfg_.height * 0.5;
    const double focal = camera.focal_px();

    const auto &tris = scene.triangles();
    out.clear();
    out.reserve(1024);

    // Read straight off the packed centroid arrays: this reject runs over the whole world
    // every frame, so it is the one loop where the memory layout matters more than the
    // arithmetic.
    const float *cx = scene.centroid_x().data();
    const float *cy = scene.centroid_y().data();
    const float *cz = scene.centroid_z().data();
    const float *radius = scene.radius().data();
    const auto eye_x = static_cast<float>(eye[0]);
    const auto eye_y = static_cast<float>(eye[1]);
    const auto eye_z = static_cast<float>(eye[2]);
    const auto range_f = static_cast<float>(cfg_.max_range_m);

    const auto emit = [&](const CamVertex *v, uint32_t index) {
        ScreenTriangle st{};
        for (int k = 0; k < 3; ++k) {
            st.x[k] = static_cast<float>(half_w + v[k].x * focal / v[k].z);
            st.y[k] = static_cast<float>(half_h + v[k].y * focal / v[k].z);
            st.inv_w[k] = static_cast<float>(1.0 / v[k].z);
        }
        const float min_x = std::min({st.x[0], st.x[1], st.x[2]});
        const float max_x = std::max({st.x[0], st.x[1], st.x[2]});
        const float min_y = std::min({st.y[0], st.y[1], st.y[2]});
        const float max_y = std::max({st.y[0], st.y[1], st.y[2]});
        if (max_x < 0 || min_x >= cfg_.width || max_y < 0 || min_y >= cfg_.height) {
            return; // off screen
        }
        st.tri = index;
        st.min_y = std::max(0, static_cast<int>(std::floor(min_y)));
        st.max_y = std::min(cfg_.height - 1, static_cast<int>(std::ceil(max_y)));
        out.push_back(st);
    };

    // One world triangle (or a piece of one, in its plane) of scene triangle i, onto the screen.
    const auto project = [&](const Vec3 &p0, const Vec3 &p1, const Vec3 &p2, size_t i) {
        CamVertex v[3];
        int in_front = 0;
        for (int k = 0; k < 3; ++k) {
            const Vec3 &p = k == 0 ? p0 : (k == 1 ? p1 : p2);
            const Vec3 d = sub(p, eye);
            v[k] = {dot(d, right), dot(d, down), dot(d, fwd)};
            in_front += v[k].z >= kNear ? 1 : 0;
        }
        if (in_front == 3) {
            emit(v, static_cast<uint32_t>(i));
            return;
        }
        if (in_front == 0) {
            return;
        }
        // Clip against the near plane (Sutherland-Hodgman), leaving a triangle or a quad.
        // Dropping the whole triangle instead, as this used to, punched a hole in any wall
        // or roof that reached behind the camera — and in an oblique survey frame that is
        // most of the roofs along the bottom edge.
        CamVertex poly[4];
        int count = 0;
        for (int k = 0; k < 3; ++k) {
            const CamVertex &a = v[k];
            const CamVertex &b = v[(k + 1) % 3];
            const bool a_in = a.z >= kNear;
            const bool b_in = b.z >= kNear;
            if (a_in) {
                poly[count++] = a;
            }
            if (a_in != b_in) {
                const double s = (kNear - a.z) / (b.z - a.z);
                poly[count++] = {a.x + (b.x - a.x) * s, a.y + (b.y - a.y) * s, kNear};
            }
        }
        emit(poly, static_cast<uint32_t>(i));
        if (count == 4) {
            const CamVertex second[3] = {poly[0], poly[2], poly[3]};
            emit(second, static_cast<uint32_t>(i));
        }
    };

    // The box round every clearing: a triangle clear of it meets none of them, so the hot loop
    // below looks at the clearings one by one only near a dock.
    double clear_n0 = 1e300, clear_n1 = -1e300, clear_e0 = 1e300, clear_e1 = -1e300;
    for (const core::ClearSquare &c : clear) {
        clear_n0 = std::min(clear_n0, c.north_m - c.half_m);
        clear_n1 = std::max(clear_n1, c.north_m + c.half_m);
        clear_e0 = std::min(clear_e0, c.east_m - c.half_m);
        clear_e1 = std::max(clear_e1, c.east_m + c.half_m);
    }

    std::vector<Polygon> pieces;
    for (size_t i = 0; i < scene.drawn_count(); ++i) {
        const float dx = cx[i] - eye_x;
        const float dy = cy[i] - eye_y;
        const float dz = cz[i] - eye_z;
        // Against the triangle's near edge, not its middle: see RasterScene::radius().
        const float limit = range_f + radius[i];
        if (dx * dx + dy * dy + dz * dz > limit * limit) {
            continue;
        }
        const auto &t = tris[i];
        bool cut = false;
        if (cx[i] + radius[i] > clear_n0 && cx[i] - radius[i] < clear_n1 && cy[i] + radius[i] > clear_e0 &&
            cy[i] - radius[i] < clear_e1) {
            for (const core::ClearSquare &c : clear) {
                const double reach = c.half_m + radius[i];
                if (std::fabs(cx[i] - c.north_m) < reach && std::fabs(cy[i] - c.east_m) < reach) {
                    cut = true;
                    break;
                }
            }
        }
        if (!cut) {
            project(t.a, t.b, t.c, i);
            continue;
        }
        pieces.assign(1, Polygon{{t.a, t.b, t.c}});
        for (const core::ClearSquare &c : clear) {
            const double reach = c.half_m + radius[i];
            if (std::fabs(cx[i] - c.north_m) < reach && std::fabs(cy[i] - c.east_m) < reach) {
                pieces = outside(pieces, c);
            }
        }
        for (const Polygon &piece : pieces) {
            for (size_t k = 2; k < piece.size(); ++k) {
                project(piece[0], piece[k - 1], piece[k], i);
            }
        }
    }
}

} // namespace skysim::render
