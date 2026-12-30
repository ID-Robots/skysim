// The scan's ground as a height grid: sample the lowest upward-facing surface, take away what
// stands on it, continue the ground under that and over small holes. See scan_cook.h.
#include <algorithm>
#include <limits>
#include <utility>

#include "scan_cook.h"

namespace skysim::cooker {

namespace {

constexpr double kStepM = 0.5;
constexpr int kHoleReach = 10; // nodes: holes up to twice this wide (10 m) are closed
constexpr int kPad = kHoleReach + 2;
constexpr size_t kRoofEnd = 4000; // samples (1000 m2): the most a roof's end on the scan's rim can be
constexpr float kInf = std::numeric_limits<float>::infinity();

// A working copy of the grid, padded so that closing holes never leans on the border.
struct Field {
    int rows = 0, cols = 0;
    size_t size() const { return static_cast<size_t>(rows) * static_cast<size_t>(cols); }
    size_t index(int r, int c) const {
        return static_cast<size_t>(r) * static_cast<size_t>(cols) + static_cast<size_t>(c);
    }
    bool inside(int r, int c) const { return r >= 0 && c >= 0 && r < rows && c < cols; }
};

constexpr int kNext[4][2] = {{0, 1}, {1, 0}, {0, -1}, {-1, 0}};

// The least value within `reach` samples along a line of n, `stride` apart.
void slide_min(float *line, int n, size_t stride, int reach, std::vector<float> &in,
               std::vector<int> &window) {
    in.resize(static_cast<size_t>(n));
    window.resize(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) {
        in[i] = line[i * stride];
    }
    int head = 0, tail = 0, next = 0; // window[head, tail): indices of rising values
    for (int i = 0; i < n; ++i) {
        for (; next < n && next <= i + reach; ++next) {
            while (tail > head && in[window[tail - 1]] >= in[next]) {
                --tail;
            }
            window[tail++] = next;
        }
        while (window[head] < i - reach) {
            ++head;
        }
        line[i * stride] = in[window[head]];
    }
}

void lowest_within(const Field &f, std::vector<float> &z, int reach) {
    std::vector<float> in;
    std::vector<int> window;
    for (int r = 0; r < f.rows; ++r) {
        slide_min(&z[f.index(r, 0)], f.cols, 1, reach, in, window);
    }
    for (int c = 0; c < f.cols; ++c) {
        slide_min(&z[c], f.rows, static_cast<size_t>(f.cols), reach, in, window);
    }
}

void negate(std::vector<float> &z) {
    for (float &v : z) {
        v = -v;
    }
}

// Morphological opening (cuts off what is narrower than the window) of the finite samples, or
// closing (fills it) when `sign` is -1. Samples that are not finite stay out of it, and unless
// `past_rim` so do the windows centred on them.
std::vector<float> open_field(const Field &f, const std::vector<float> &z, int reach, float sign,
                              bool past_rim = true) {
    std::vector<float> out(z.size());
    for (size_t i = 0; i < z.size(); ++i) {
        out[i] = std::isfinite(z[i]) ? sign * z[i] : kInf;
    }
    lowest_within(f, out, reach);
    negate(out); // +inf (nothing in reach) becomes -inf; make that "ignore" again
    for (size_t i = 0; i < z.size(); ++i) {
        out[i] = out[i] == -kInf || !(past_rim || std::isfinite(z[i])) ? kInf : out[i];
    }
    lowest_within(f, out, reach);
    for (size_t i = 0; i < z.size(); ++i) {
        out[i] = std::isfinite(z[i]) ? -sign * out[i] : z[i];
    }
    return out;
}

// Marks what stands on the ground: a progressive morphological filter. The window grows from 1 m
// to `widest` samples either way; what an opening takes off by more than the window's threshold is
// an object.
std::vector<uint8_t> mark_objects(const Field &f, const std::vector<float> &low, int widest, bool past_rim) {
    std::vector<uint8_t> object(low.size(), 0);
    std::vector<float> surface = low;
    double before = 0.0;
    for (int reach = 1; reach <= widest; reach *= 2) {
        const double half = reach * kStepM;
        const auto limit = static_cast<float>(std::min(0.3 + 0.2 * (half - before), 2.5));
        std::vector<float> opened = open_field(f, surface, reach, 1.0f, past_rim);
        for (size_t i = 0; i < low.size(); ++i) {
            if (std::isfinite(low[i]) && surface[i] - opened[i] > limit) {
                object[i] = 1;
            }
        }
        surface = std::move(opened);
        before = half;
    }

    // Hilltops and rising ground at the scan's rim are cut off too. An object has steep sides; a
    // marked area without them gives back whatever runs smoothly into the ground around it. Only that
    // area: a building beside it, touching the same samples, is judged by its own sides.
    std::vector<uint32_t> number(low.size(), 0);
    uint32_t areas = 0;
    std::vector<size_t> area;
    std::vector<size_t> rim;
    for (size_t start = 0; start < low.size(); ++start) {
        if (!object[start] || number[start] != 0) {
            continue;
        }
        area.assign(1, start);
        rim.clear();
        number[start] = ++areas;
        size_t sides = 0, steep = 0;
        for (size_t k = 0; k < area.size(); ++k) {
            const int r = static_cast<int>(area[k] / static_cast<size_t>(f.cols));
            const int c = static_cast<int>(area[k] % static_cast<size_t>(f.cols));
            for (const auto &d : kNext) {
                const int rn = r + d[0], cn = c + d[1];
                if (!f.inside(rn, cn) || !std::isfinite(low[f.index(rn, cn)])) {
                    continue;
                }
                const size_t n = f.index(rn, cn);
                if (object[n]) {
                    if (number[n] == 0) {
                        number[n] = areas;
                        area.push_back(n);
                    }
                    continue;
                }
                rim.push_back(n);
                // The rise from 1 m outside to 1 m inside.
                float inner = low[area[k]], outer = low[n];
                if (f.inside(r - 2 * d[0], c - 2 * d[1]) && object[f.index(r - 2 * d[0], c - 2 * d[1])]) {
                    inner = low[f.index(r - 2 * d[0], c - 2 * d[1])];
                }
                if (f.inside(rn + d[0], cn + d[1]) && std::isfinite(low[f.index(rn + d[0], cn + d[1])])) {
                    outer = low[f.index(rn + d[0], cn + d[1])];
                }
                ++sides;
                steep += inner - outer > 1.0f;
            }
        }
        if (sides == 0 || steep * 5 >= sides) {
            continue;
        }
        while (!rim.empty()) {
            const size_t i = rim.back();
            rim.pop_back();
            const int r = static_cast<int>(i / static_cast<size_t>(f.cols));
            const int c = static_cast<int>(i % static_cast<size_t>(f.cols));
            for (const auto &d : kNext) {
                if (!f.inside(r + d[0], c + d[1])) {
                    continue;
                }
                const size_t n = f.index(r + d[0], c + d[1]);
                if (object[n] && number[n] == areas && std::fabs(low[n] - low[i]) <= 0.35f) {
                    object[n] = 0;
                    rim.push_back(n);
                }
            }
        }
    }
    return object;
}

// Calls visit(patch) with the samples of each connected patch of those that `in` marks.
template <typename Visit> void each_patch(const Field &f, std::vector<uint8_t> in, const Visit &visit) {
    std::vector<size_t> patch;
    for (size_t start = 0; start < in.size(); ++start) {
        if (!in[start]) {
            continue;
        }
        patch.assign(1, start);
        in[start] = 0;
        for (size_t k = 0; k < patch.size(); ++k) {
            const int r = static_cast<int>(patch[k] / static_cast<size_t>(f.cols));
            const int c = static_cast<int>(patch[k] % static_cast<size_t>(f.cols));
            for (const auto &d : kNext) {
                if (f.inside(r + d[0], c + d[1]) && in[f.index(r + d[0], c + d[1])]) {
                    in[f.index(r + d[0], c + d[1])] = 0;
                    patch.push_back(f.index(r + d[0], c + d[1]));
                }
            }
        }
        visit(patch);
    }
}

// What stands on the ground. A window that looks past the scan's rim may see nothing but the end of
// a roof there and take it for ground; one that may not takes a terrace on the rim for a building.
// So where only the second kind finds something, it is believed if that is too small for a terrace.
std::vector<uint8_t> find_objects(const Field &f, const std::vector<float> &low, int widest) {
    std::vector<uint8_t> object = mark_objects(f, low, widest, true);
    std::vector<uint8_t> doubtful = mark_objects(f, low, widest, false);
    for (size_t i = 0; i < object.size(); ++i) {
        doubtful[i] = doubtful[i] && !object[i];
    }
    each_patch(f, std::move(doubtful), [&object](const std::vector<size_t> &patch) {
        for (const size_t i : patch) {
            object[i] = patch.size() <= kRoofEnd;
        }
    });
    return object;
}

// Forgets patches of ground under 25 m2 cut off by objects, unless there is nothing larger: a few
// samples between two walls are more often the walls' foot than the ground.
void drop_islands(const Field &f, std::vector<float> &z) {
    const size_t small = 100;
    std::vector<uint8_t> known(z.size());
    for (size_t i = 0; i < z.size(); ++i) {
        known[i] = std::isfinite(z[i]);
    }
    std::vector<size_t> islands;
    bool larger = false;
    each_patch(f, std::move(known), [&](const std::vector<size_t> &patch) {
        if (patch.size() < small) {
            islands.insert(islands.end(), patch.begin(), patch.end());
        } else {
            larger = true;
        }
    });
    for (const size_t i : islands) {
        z[i] = larger ? NAN : z[i];
    }
}

// Gives every sample that is not finite a value: means of ever larger blocks, coarse to fine.
void fill_coarse(const Field &f, std::vector<float> &z) {
    if (f.rows <= 1 && f.cols <= 1) {
        z[0] = std::isfinite(z[0]) ? z[0] : 0.0f;
        return;
    }
    const Field half{(f.rows + 1) / 2, (f.cols + 1) / 2};
    std::vector<float> sum(half.size(), 0.0f), count(half.size(), 0.0f);
    for (int r = 0; r < f.rows; ++r) {
        for (int c = 0; c < f.cols; ++c) {
            if (std::isfinite(z[f.index(r, c)])) {
                sum[half.index(r / 2, c / 2)] += z[f.index(r, c)];
                count[half.index(r / 2, c / 2)] += 1.0f;
            }
        }
    }
    for (size_t i = 0; i < sum.size(); ++i) {
        sum[i] = count[i] > 0.0f ? sum[i] / count[i] : NAN;
    }
    fill_coarse(half, sum);
    for (int r = 0; r < f.rows; ++r) {
        for (int c = 0; c < f.cols; ++c) {
            float &v = z[f.index(r, c)];
            if (!std::isfinite(v)) {
                v = sum[half.index(r / 2, c / 2)];
            }
        }
    }
}

// The smoothest surface over the unknown samples of `mask` that meets the known ones around them.
void continue_ground(const Field &f, const std::vector<uint8_t> &mask, std::vector<float> &z) {
    std::vector<size_t> unknown;
    for (size_t i = 0; i < z.size(); ++i) {
        if (mask[i] && !std::isfinite(z[i])) {
            unknown.push_back(i);
        }
    }
    fill_coarse(f, z);
    // The mask never reaches the padded border, so all four neighbours exist.
    const size_t step[4] = {1, static_cast<size_t>(f.cols), static_cast<size_t>(-1),
                            static_cast<size_t>(-static_cast<ptrdiff_t>(f.cols))};
    for (int round = 0; round < 400; ++round) {
        for (const size_t i : unknown) {
            float sum = 0.0f;
            int n = 0;
            for (const size_t s : step) {
                if (mask[i + s]) {
                    sum += z[i + s];
                    ++n;
                }
            }
            if (n > 0) {
                z[i] += 1.8f * (sum / static_cast<float>(n) - z[i]);
            }
        }
    }
}

} // namespace

double GroundGrid::under(double east, double north) const {
    const double x = east / step, y = north / step;
    const int c = static_cast<int>(std::floor(x)), r = static_cast<int>(std::floor(y));
    for (int reach = 0; reach < 8; ++reach) {
        double sum = 0.0, weight = 0.0;
        for (int i = r - reach; i <= r + 1 + reach; ++i) {
            for (int j = c - reach; j <= c + 1 + reach; ++j) {
                const float h = at(i, j);
                const double w =
                    std::max(reach + 1 - std::fabs(y - i), 0.0) * std::max(reach + 1 - std::fabs(x - j), 0.0);
                if (std::isfinite(h) && w > 0.0) {
                    sum += w * h;
                    weight += w;
                }
            }
        }
        if (weight > 1e-9) {
            return sum / weight;
        }
    }
    return 0.0;
}

GroundGrid ground_grid(const Mesh &mesh, double tile_size) {
    GroundGrid out;
    out.per_tile = std::max(1, static_cast<int>(std::lround(tile_size / kStepM)));
    out.step = tile_size / out.per_tile;
    double lo[2] = {HUGE_VAL, HUGE_VAL}, hi[2] = {-HUGE_VAL, -HUGE_VAL};
    // Over the triangles: a dropped loose piece's vertices are still in the mesh.
    for (const Tri &t : mesh.tris) {
        for (const auto v : t) {
            const Vec3 &p = mesh.verts[v];
            lo[0] = std::min(lo[0], p.y);
            hi[0] = std::max(hi[0], p.y);
            lo[1] = std::min(lo[1], p.x);
            hi[1] = std::max(hi[1], p.x);
        }
    }
    // Whole tiles, both edges: a tile's last row is its neighbour's first.
    int first[2], count[2];
    for (int k = 0; k < 2; ++k) {
        const double a = std::floor(lo[k] / tile_size), b = std::floor(hi[k] / tile_size) + 1.0;
        if ((b - a) * out.per_tile > 40000.0 || std::fabs(a) * out.per_tile > 1e9) {
            throw ScanError("the scan is too far from the anchor or too large (over 20 km across)");
        }
        first[k] = static_cast<int>(a) * out.per_tile;
        count[k] = static_cast<int>(b - a) * out.per_tile + 1;
    }
    out.row0 = first[0];
    out.col0 = first[1];
    out.rows = count[0];
    out.cols = count[1];

    // The lowest upward-facing surface over each node, and where there is any surface at all.
    const Field f{out.rows + 2 * kPad, out.cols + 2 * kPad};
    const int r0 = out.row0 - kPad, c0 = out.col0 - kPad;
    std::vector<float> low(f.size(), NAN);
    std::vector<float> uncovered(f.size(), 1.0f);
    for (const Tri &t : mesh.tris) {
        const Vec3 &a = mesh.verts[t[0]], &b = mesh.verts[t[1]], &c = mesh.verts[t[2]];
        const double area = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        if (std::fabs(area) < 1e-12) {
            continue; // upright: over no node
        }
        const int rb = static_cast<int>(std::ceil(std::min({a.y, b.y, c.y}) / out.step - 1e-9));
        const int re = static_cast<int>(std::floor(std::max({a.y, b.y, c.y}) / out.step + 1e-9));
        const int cb = static_cast<int>(std::ceil(std::min({a.x, b.x, c.x}) / out.step - 1e-9));
        const int ce = static_cast<int>(std::floor(std::max({a.x, b.x, c.x}) / out.step + 1e-9));
        for (int r = rb; r <= re; ++r) {
            for (int j = cb; j <= ce; ++j) {
                const double x = j * out.step, y = r * out.step;
                const double u = ((c.x - b.x) * (y - b.y) - (c.y - b.y) * (x - b.x)) / area;
                const double v = ((a.x - c.x) * (y - c.y) - (a.y - c.y) * (x - c.x)) / area;
                const double w = 1.0 - u - v;
                if (std::min({u, v, w}) < -1e-6) {
                    continue;
                }
                const size_t i = f.index(r - r0, j - c0);
                uncovered[i] = 0.0f;
                const auto z = static_cast<float>(u * a.z + v * b.z + w * c.z);
                if (area > 0.0 && !(low[i] <= z)) {
                    low[i] = z;
                }
            }
        }
    }

    // Holes up to 10 m wide belong to the scan: the covered area dilated, then eroded again.
    std::vector<uint8_t> mask(f.size());
    lowest_within(f, uncovered, kHoleReach);
    negate(uncovered);
    lowest_within(f, uncovered, kHoleReach);
    for (size_t i = 0; i < mask.size(); ++i) {
        mask[i] = uncovered[i] == 0.0f;
    }

    // Objects up to 128 m wide; then, with ground under those, what little of them is left over. The
    // second time only up to 32 m, or the edge of a terrace would go too.
    for (const int widest : {128, 32}) {
        // Pits up to 2 m wide and over half a metre deep are the reconstruction's, not the ground's.
        const std::vector<float> closed = open_field(f, low, 2, -1.0f);
        for (size_t i = 0; i < low.size(); ++i) {
            if (closed[i] - low[i] > 0.5f) {
                low[i] = NAN;
            }
        }
        // Take away the objects, and the half metre around them, where a mesh runs up a wall's foot.
        std::vector<float> object_free(f.size());
        const std::vector<uint8_t> object = find_objects(f, low, widest);
        for (size_t i = 0; i < object.size(); ++i) {
            object_free[i] = object[i] ? 0.0f : 1.0f;
        }
        lowest_within(f, object_free, 1);
        for (size_t i = 0; i < low.size(); ++i) {
            if (object_free[i] == 0.0f || !mask[i]) {
                low[i] = NAN;
            }
        }
        drop_islands(f, low);
        continue_ground(f, mask, low);
    }

    out.height.resize(static_cast<size_t>(out.rows) * static_cast<size_t>(out.cols));
    for (int r = 0; r < out.rows; ++r) {
        for (int c = 0; c < out.cols; ++c) {
            const size_t i = f.index(r + kPad, c + kPad);
            out.height[static_cast<size_t>(r) * static_cast<size_t>(out.cols) + static_cast<size_t>(c)] =
                mask[i] ? low[i] : NAN;
        }
    }
    return out;
}

} // namespace skysim::cooker
