#include "render/scan_raster.h"

#include "render/scene.h"
#include "render/shading.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <limits>

namespace skysim::render {
namespace {

// Clipped this near in front of the camera: a parked drone's is 7 cm above the scanned ground. (The
// scene's own geometry is at 25 cm, render/raster.cpp: the ground under it is a plane, never clipped.)
constexpr double kNear = 0.02;

// A pixel this far outside a triangle still counts as in it, pixels: two triangles that share an edge
// round it differently, and a pixel on it must not fall between them. The depths decide which has it.
constexpr double kEdgePx = 1.0 / 256.0;

// Below the plane z = 0 by less than this is on it.
constexpr double kOnPlaneM = 1e-3;

double dot(const Vec3 &a, const Vec3 &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

// The way face `face` of a box points, in the box's own axes: 0 back, 1 front, 2 left, 3 right, 4 top, 5
// bottom.
Vec3 face_normal(size_t face) {
    Vec3 n{};
    n[face / 2] = face % 2 == 0 ? -1.0 : 1.0;
    return n;
}

double log2_fast(double x) {
    // The exponent off the bits and the mantissa's log2 by a polynomial, as GroundCache::level_of: 2e-4
    // of a mip level is nothing. x is positive and normal.
    uint64_t bits = 0;
    std::memcpy(&bits, &x, sizeof(bits));
    const auto exponent = static_cast<double>(static_cast<int>((bits >> 52) & 0x7FF) - 1023);
    bits = (bits & 0x000FFFFFFFFFFFFFULL) | 0x3FF0000000000000ULL;
    double m = 0.0;
    std::memcpy(&m, &bits, sizeof(m));
    m -= 1.0;
    return exponent + m * (1.43854793 + m * (-0.67808946 + m * (0.32364631 + m * -0.08429466)));
}

} // namespace

bool in_shot(const Camera &camera, const core::Vec3 &centre_ned, double r) {
    const Vec3 &eye = camera.position();
    const Vec3 d{centre_ned[0] - eye[0], centre_ned[1] - eye[1], centre_ned[2] - eye[2]};
    const double x = dot(camera.right(), d);
    const double y = dot(camera.down(), d);
    const double z = dot(camera.forward(), d);
    const double range = camera.config().max_range_m + r;
    const double tx = camera.tan_half_x();
    const double ty = camera.tan_half_y();
    return !(z + r < kNear || x * x + y * y + z * z > range * range ||
             std::fabs(x) - z * tx > r * std::sqrt(1.0 + tx * tx) ||
             std::fabs(y) - z * ty > r * std::sqrt(1.0 + ty * ty));
}

ScanView::ScanView(const ScanLayer &scan, const Camera &camera, const std::vector<core::ClearSquare> &clear,
                   int32_t first_id, int bands, const std::vector<VehicleBox> *vehicles)
    : scan_(scan), camera_(camera), clear_(clear), vehicles_(vehicles), first_id_(first_id),
      width_(camera.config().width), height_(camera.config().height), bands_(bands),
      focal_(camera.focal_px()), band_of_row_(static_cast<size_t>(camera.config().height)) {
    for (int b = 0; b < bands_; ++b) {
        for (int y = height_ * b / bands_; y < height_ * (b + 1) / bands_; ++y) {
            band_of_row_[static_cast<size_t>(y)] = static_cast<uint16_t>(b);
        }
    }
}

ScanView::CamVertex ScanView::to_camera(double north, double east, double down) const {
    const Vec3 &eye = camera_.position();
    const Vec3 d{north - eye[0], east - eye[1], down - eye[2]};
    return {dot(camera_.right(), d), dot(camera_.down(), d), dot(camera_.forward(), d)};
}

void ScanView::project(core::ThreadPool *pool, bool caller_runs) {
    const size_t workers = pool != nullptr ? pool->size() + (caller_runs ? 1 : 0) : 1;
    shares_.resize(workers);
    std::atomic<uint32_t> next{0};
    const auto clusters = static_cast<uint32_t>(scan_.clusters().size());
    constexpr uint32_t kRun = 16;
    const auto work = [&](size_t begin, size_t end) {
        for (size_t w = begin; w < end; ++w) {
            Share &share = shares_[w];
            share.by_band.resize(static_cast<size_t>(bands_));
            for (uint32_t at = next.fetch_add(kRun, std::memory_order_relaxed); at < clusters;
                 at = next.fetch_add(kRun, std::memory_order_relaxed)) {
                for (uint32_t c = at; c < std::min(at + kRun, clusters); ++c) {
                    project_cluster(scan_.clusters()[c], c, share);
                }
            }
            for (size_t v = 0; w == 0 && vehicles_ != nullptr && v < vehicles_->size(); ++v) {
                project_vehicle(v, share);
            }
        }
    };
    if (pool != nullptr) {
        pool->parallel_for(workers, work, caller_runs);
    } else {
        work(0, 1);
    }
}

void ScanView::project_vehicle(size_t number, Share &out) const {
    const VehicleBox &box = (*vehicles_)[number];
    const Vec3 &half = box.half_extents_frd;
    if (!in_shot(camera_, box.position_ned, std::sqrt(dot(half, half)))) {
        return;
    }
    for (size_t face = 0; face < 6; ++face) {
        CamVertex v[4];
        for (size_t k = 0; k < 4; ++k) {
            Vec3 corner = face_normal(face);
            corner[(face / 2 + 1) % 3] = k == 1 || k == 2 ? 1.0 : -1.0;
            corner[(face / 2 + 2) % 3] = k >= 2 ? 1.0 : -1.0;
            const Vec3 at = core::quat_rotate(
                box.quat_ned_frd, {corner[0] * half[0], corner[1] * half[1], corner[2] * half[2]});
            v[k] = to_camera(box.position_ned[0] + at[0], box.position_ned[1] + at[1],
                             box.position_ned[2] + at[2]);
        }
        const auto id = kVehicle - static_cast<int32_t>(number * 6 + face);
        project_triangle({v[0], v[1], v[2]}, id, false, out);
        project_triangle({v[0], v[2], v[3]}, id, false, out);
    }
}

void ScanView::vehicle_colour(int32_t id, double out[3]) const {
    const auto n = static_cast<size_t>(kVehicle - id);
    plain_grey(core::quat_rotate((*vehicles_)[n / 6].quat_ned_frd, face_normal(n % 6)), out);
}

void ScanView::project_cluster(const ScanLayer::Cluster &c, uint32_t number, Share &out) const {
    const double r = static_cast<double>(c.radius);
    if (!in_shot(camera_, {c.centre[0], c.centre[1], c.centre[2]}, r)) {
        return;
    }
    bool cut = false;
    for (const core::ClearSquare &s : clear_) {
        cut = cut || (std::fabs(c.centre[0] - s.north_m) < s.half_m + r &&
                      std::fabs(c.centre[1] - s.east_m) < s.half_m + r);
    }
    CamVertex at[256];
    for (uint32_t k = 0; k < c.vertices; ++k) {
        const auto &p = scan_.positions()[c.first_vertex + k];
        at[k] = to_camera(p[0], p[1], p[2]);
    }
    const bool made_up = c.page == ScanLayer::kNoPage;
    for (uint32_t k = 0; k < c.triangles; ++k) {
        const auto &corner = scan_.corners()[c.first_triangle + k];
        const CamVertex v[3] = {at[corner[0]], at[corner[1]], at[corner[2]]};
        // The made-up ground is the ground: a clearing leaves it.
        project_triangle(v,
                         made_up
                             ? kMadeUpGround
                             : first_id_ + static_cast<int32_t>(number * ScanLayer::kClusterTriangles + k),
                         cut && !made_up, out);
    }
}

void ScanView::project_triangle(const CamVertex (&v)[3], int32_t id, bool cut, Share &out) const {
    const int in_front = (v[0].z >= kNear ? 1 : 0) + (v[1].z >= kNear ? 1 : 0) + (v[2].z >= kNear ? 1 : 0);
    if (in_front == 3) {
        emit(v, id, cut, out);
        return;
    }
    if (in_front == 0) {
        return;
    }
    // Clipped at the near plane, leaving a triangle or a quad.
    CamVertex poly[4];
    int count = 0;
    for (int k = 0; k < 3; ++k) {
        const CamVertex &a = v[k];
        const CamVertex &b = v[(k + 1) % 3];
        if (a.z >= kNear) {
            poly[count++] = a;
        }
        if ((a.z >= kNear) != (b.z >= kNear)) {
            const double s = (kNear - a.z) / (b.z - a.z);
            poly[count++] = {a.x + (b.x - a.x) * s, a.y + (b.y - a.y) * s, kNear};
        }
    }
    emit(poly, id, cut, out);
    if (count == 4) {
        const CamVertex second[3] = {poly[0], poly[2], poly[3]};
        emit(second, id, cut, out);
    }
}

void ScanView::emit(const CamVertex *v, int32_t id, bool cut, Share &out) const {
    Triangle t;
    for (int k = 0; k < 3; ++k) {
        const double inv = 1.0 / v[k].z;
        t.x[k] = static_cast<float>(width_ * 0.5 + v[k].x * focal_ * inv);
        t.y[k] = static_cast<float>(height_ * 0.5 + v[k].y * focal_ * inv);
        t.inv_z[k] = static_cast<float>(inv);
    }
    // The rows and columns whose pixel centres it can reach. A far triangle mostly falls between them.
    const float x0 = std::max(std::min({t.x[0], t.x[1], t.x[2]}), -1.0F);
    const float x1 = std::min(std::max({t.x[0], t.x[1], t.x[2]}), static_cast<float>(width_) + 1.0F);
    const float y0 = std::max(std::min({t.y[0], t.y[1], t.y[2]}), -1.0F);
    const float y1 = std::min(std::max({t.y[0], t.y[1], t.y[2]}), static_cast<float>(height_) + 1.0F);
    constexpr auto kEdge = static_cast<float>(kEdgePx);
    const int row0 = std::max(static_cast<int>(std::ceil(y0 - 0.5F - kEdge)), 0);
    const int row1 = std::min(static_cast<int>(std::floor(y1 - 0.5F + kEdge)), height_ - 1);
    if (row0 > row1 || std::max(std::ceil(x0 - 0.5F - kEdge), 0.0F) >
                           std::min(std::floor(x1 - 0.5F + kEdge), static_cast<float>(width_ - 1))) {
        return;
    }
    t.id = id;
    t.cut = cut;
    const auto index = static_cast<uint32_t>(out.triangles.size());
    out.triangles.push_back(t);
    for (int b = band_of_row_[static_cast<size_t>(row0)]; b <= band_of_row_[static_cast<size_t>(row1)]; ++b) {
        out.by_band[static_cast<size_t>(b)].push_back(index);
    }
}

bool ScanView::stands_on_a_dock(double cx, double cy, double z) const {
    const Vec3 &eye = camera_.position();
    const Vec3 &f = camera_.forward();
    const Vec3 &r = camera_.right();
    const Vec3 &d = camera_.down();
    const auto at = [&](size_t k) { return eye[k] + (f[k] + r[k] * cx + d[k] * cy) * z; };
    const double north = at(0);
    const double east = at(1);
    for (const core::ClearSquare &c : clear_) {
        if (c.contains(north, east)) {
            const double ground = scan_.covers(north, east) ? scan_.ground()->height(north, east) : 0.0;
            return -at(2) - ground > ScanLayer::kGroundToleranceM;
        }
    }
    return false;
}

void ScanView::fill(int b, int y0, int y1, std::vector<float> &depth, std::vector<int32_t> &ids) const {
    const double tan_x = camera_.tan_half_x();
    const double tan_y = camera_.tan_half_y();
    for (const Share &share : shares_) {
        for (const uint32_t index : share.by_band[static_cast<size_t>(b)]) {
            const Triangle &t = share.triangles[index];
            // Edge functions as barycentric weights: weight k is 1 at corner k and 0 on the edge
            // across from it, w = ax * x + ay * y + c, in doubles (a triangle clipped at the near
            // plane reaches thousands of pixels off the screen).
            const double px[3] = {t.x[0], t.x[1], t.x[2]};
            const double py[3] = {t.y[0], t.y[1], t.y[2]};
            const double area = (px[1] - px[0]) * (py[2] - py[0]) - (px[2] - px[0]) * (py[1] - py[0]);
            if (!(std::fabs(area) > 1e-9)) {
                continue; // edge-on
            }
            const double inv_area = 1.0 / area;
            double ax[3];
            double ay[3];
            double c[3];
            double slack[3];
            for (int k = 0; k < 3; ++k) {
                const int i = (k + 1) % 3;
                const int j = (k + 2) % 3;
                ax[k] = (py[i] - py[j]) * inv_area;
                ay[k] = (px[j] - px[i]) * inv_area;
                c[k] = (px[i] * py[j] - px[j] * py[i]) * inv_area;
                slack[k] = -kEdgePx * (std::fabs(ax[k]) + std::fabs(ay[k]));
            }
            const double iz[3] = {t.inv_z[0], t.inv_z[1], t.inv_z[2]};
            const double lo = std::min({iz[0], iz[1], iz[2]});
            const double hi = std::max({iz[0], iz[1], iz[2]});
            const auto first = [](double v, int limit) {
                return static_cast<int>(
                    std::clamp(std::ceil(v - 0.5 - kEdgePx), 0.0, static_cast<double>(limit)));
            };
            const auto last = [](double v, int limit) {
                return static_cast<int>(
                    std::clamp(std::floor(v - 0.5 + kEdgePx), -1.0, static_cast<double>(limit - 1)));
            };
            const int row0 = std::max(first(std::min({py[0], py[1], py[2]}), height_), y0);
            const int row1 = std::min(last(std::max({py[0], py[1], py[2]}), height_), y1 - 1);
            const int col0 = first(std::min({px[0], px[1], px[2]}), width_);
            const int col1 = last(std::max({px[0], px[1], px[2]}), width_);
            const double diz = ax[0] * iz[0] + ax[1] * iz[1] + ax[2] * iz[2];
            for (int y = row0; y <= row1; ++y) {
                const double yc = y + 0.5;
                double w[3];
                // The row's columns inside all three edges.
                double from = col0;
                double to = col1;
                for (int k = 0; k < 3; ++k) {
                    w[k] = ay[k] * yc + c[k] + ax[k] * 0.5; // at column 0
                    const double at = (slack[k] - w[k]) / ax[k];
                    if (ax[k] > 0.0) {
                        from = std::max(from, at);
                    } else if (ax[k] < 0.0) {
                        to = std::min(to, at);
                    } else if (w[k] < slack[k]) {
                        to = -1.0;
                    }
                }
                if (!(from <= to)) {
                    continue;
                }
                const int x0 = static_cast<int>(std::ceil(from));
                const int x1 = static_cast<int>(to);
                const double iz0 = w[0] * iz[0] + w[1] * iz[1] + w[2] * iz[2];
                const size_t row = static_cast<size_t>(y - y0) * static_cast<size_t>(width_);
                for (int x = x0; x <= x1; ++x) {
                    const auto z = static_cast<float>(1.0 / std::clamp(iz0 + diz * x, lo, hi));
                    const size_t i = row + static_cast<size_t>(x);
                    // Ties go to the lower number, as in the scene's own fill.
                    if (z < depth[i] || (z == depth[i] && t.id < ids[i])) {
                        if (t.cut && stands_on_a_dock((x + 0.5) * 2.0 / width_ * tan_x - tan_x,
                                                      yc * 2.0 / height_ * tan_y - tan_y, z)) {
                            continue;
                        }
                        depth[i] = z;
                        ids[i] = t.id;
                    }
                }
            }
        }
    }
}

void ScanView::settle(int y0, int y1, std::vector<float> &depth, std::vector<int32_t> &ids) const {
    const Vec3 &eye = camera_.position();
    if (!(eye[2] < 0.0)) {
        return; // the plane is seen from above only
    }
    const Vec3 &f = camera_.forward();
    const Vec3 &r = camera_.right();
    const Vec3 &d = camera_.down();
    const double tan_x = camera_.tan_half_x();
    const double tan_y = camera_.tan_half_y();
    for (int y = y0; y < y1; ++y) {
        const double cy = (y + 0.5) / height_ * 2.0 * tan_y - tan_y;
        const double row_down = f[2] + d[2] * cy;
        size_t i = static_cast<size_t>(y - y0) * static_cast<size_t>(width_);
        for (int x = 0; x < width_; ++x, ++i) {
            if (!shows(ids[i])) {
                continue;
            }
            const double cx = (x + 0.5) / width_ * 2.0 * tan_x - tan_x;
            const double down = row_down + r[2] * cx;
            if (!(eye[2] + down * static_cast<double>(depth[i]) > kOnPlaneM)) {
                continue; // above the plane
            }
            const double t = -eye[2] / down;
            if (!scan_.covers(eye[0] + (f[0] + d[0] * cy + r[0] * cx) * t,
                              eye[1] + (f[1] + d[1] * cy + r[1] * cx) * t)) {
                ids[i] = kSurfaceGround;
                depth[i] = std::numeric_limits<float>::infinity();
            }
        }
    }
}

const ScanView::Shader::Plane &ScanView::Shader::plane(int32_t id) {
    Plane &out = memo_[static_cast<size_t>(id) % memo_.size()];
    if (out.id == id) {
        return out;
    }
    const auto number = static_cast<uint32_t>(id - view_.first_id_);
    const ScanLayer::Cluster &c = view_.scan_.clusters()[number / ScanLayer::kClusterTriangles];
    const auto &corner = view_.scan_.corners()[c.first_triangle + number % ScanLayer::kClusterTriangles];
    double p[3][3];
    double uv[3][2];
    for (size_t k = 0; k < 3; ++k) {
        const auto &at = view_.scan_.positions()[c.first_vertex + corner[k]];
        const CamVertex v = view_.to_camera(at[0], at[1], at[2]);
        p[k][0] = v.x;
        p[k][1] = v.y;
        p[k][2] = v.z;
        uv[k][0] = static_cast<double>(view_.scan_.uvs()[c.first_vertex + corner[k]][0]);
        uv[k][1] = static_cast<double>(view_.scan_.uvs()[c.first_vertex + corner[k]][1]);
    }
    // The ray r meets the plane where corner k's weight is r . (p[k+1] x p[k+2]) over the sum of the
    // three, which is r . n: so u and v are each one dot product over another.
    double cross[3][3];
    for (size_t k = 0; k < 3; ++k) {
        const double *a = p[(k + 1) % 3];
        const double *b = p[(k + 2) % 3];
        cross[k][0] = a[1] * b[2] - a[2] * b[1];
        cross[k][1] = a[2] * b[0] - a[0] * b[2];
        cross[k][2] = a[0] * b[1] - a[1] * b[0];
    }
    for (size_t d = 0; d < 3; ++d) {
        out.n[d] = cross[0][d] + cross[1][d] + cross[2][d];
        out.u[d] = cross[0][d] * uv[0][0] + cross[1][d] * uv[1][0] + cross[2][d] * uv[2][0];
        out.v[d] = cross[0][d] * uv[0][1] + cross[1][d] * uv[1][1] + cross[2][d] * uv[2][1];
    }
    out.id = id;
    out.page = &view_.scan_.page(c.page);
    for (size_t d = 0; d < 2; ++d) {
        out.lo[d] = std::min({uv[0][d], uv[1][d], uv[2][d]});
        out.hi[d] = std::max({uv[0][d], uv[1][d], uv[2][d]});
    }
    // How much of the page a pixel covers (Camera::footprint, carried over to texels): the picture
    // plane's pixel, z^2 / f^2, over the slant r . n / |n|, times texels a square metre of triangle.
    const double depth =
        p[0][0] * cross[0][0] + p[0][1] * cross[0][1] + p[0][2] * cross[0][2]; // z = this / r.n
    const double area = std::fabs((uv[1][0] - uv[0][0]) * (uv[2][1] - uv[0][1]) -
                                  (uv[2][0] - uv[0][0]) * (uv[1][1] - uv[0][1])) *
                        out.page->width() * out.page->height();
    out.texels = depth * depth * area / (view_.focal_ * view_.focal_);
    return out;
}

void ScanView::Shader::colour(int32_t id, double cx, double cy, double out[3]) {
    const Plane &p = plane(id);
    const double rn = cx * p.n[0] + cy * p.n[1] + p.n[2];
    const double inv = 1.0 / rn;
    // Within the triangle's own part of the page: a pixel at its edge is a hair outside it.
    double u = std::min(std::max((cx * p.u[0] + cy * p.u[1] + p.u[2]) * inv, p.lo[0]), p.hi[0]);
    double v = std::min(std::max((cx * p.v[0] + cy * p.v[1] + p.v[2]) * inv, p.lo[1]), p.hi[1]);
    if (!std::isfinite(u) || !std::isfinite(v)) { // edge-on
        u = p.lo[0];
        v = p.lo[1];
    }
    const double texels = p.texels * std::fabs(inv * inv * inv);
    p.page->sample(u, v, texels > 1.0 ? 0.5 * log2_fast(std::min(texels, 1e30)) : 0.0, out);
}

} // namespace skysim::render
