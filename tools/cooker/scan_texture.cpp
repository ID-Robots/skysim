// The scan's visual tiles: its triangles with their texture cut out of the source pages, scaled to
// the wanted resolution and packed into new pages with mip levels. See scan_cook.h.
//
// A "piece" is a rectangle of a new page and the triangles on it. The pieces are planned first;
// then each source page is decoded once, its pieces are written to a scratch file, and the new
// pages are put together from that, so one source page and one new page are in memory at a time.
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <tuple>
#include <unordered_map>

#define STB_IMAGE_IMPLEMENTATION
#define STB_IMAGE_STATIC
#define STBI_ONLY_JPEG
#define STBI_ONLY_PNG
#define STBI_NO_STDIO
#include <stb_image.h>
#define STB_IMAGE_WRITE_IMPLEMENTATION
#define STB_IMAGE_WRITE_STATIC
#define STBI_WRITE_NO_STDIO
#include <stb_image_write.h>

#include "scan_cook.h"

namespace skysim::cooker {

namespace {

constexpr int kPageSide = 4096;
constexpr double kCoarsestCm = 80.0; // the last mip level's texel, about
// How far a patch is scaled down at most. A sliver with next to no surface would ask for next to nothing,
// and the window of source texels behind one new texel would have no end.
constexpr double kLeastScale = 1.0 / 64.0;
// Over 90, stb writes full-resolution colour: halved, it would run from piece to piece.
constexpr int kJpegQuality = 92;

using Rgb = std::array<uint8_t, 3>;

struct Box {
    double x0 = HUGE_VAL, y0 = HUGE_VAL, x1 = -HUGE_VAL, y1 = -HUGE_VAL;
    void add(double x, double y) {
        x0 = std::min(x0, x);
        y0 = std::min(y0, y);
        x1 = std::max(x1, x);
        y1 = std::max(y1, y);
    }
};

// A patch of the source: triangles joined on their page, and its place there in source texels.
struct Chart {
    uint32_t page = 0;
    double scale = 1.0; // new texels per source texel, at most 1
    std::vector<uint32_t> tris;
};

struct Piece {
    uint32_t chart = 0;
    TileKey tile{};
    std::vector<uint32_t> tris;
    int from_x = 0, from_y = 0; // source texel at the content's corner
    int width = 0, height = 0;  // new texels, padding included
    int page = 0, x = 0, y = 0; // place in the tile's pages
    long long scratch = 0;      // place in the scratch file
};

struct NewPage {
    int width = 0, height = 0;
};

// A page being filled: how high each column (of `grain` texels) is taken.
struct Skyline {
    int width = 0;
    std::vector<int> top;
};

std::vector<uint8_t> read_page(const Scan &scan, uint32_t page) {
    std::ifstream in(scan.file, std::ios::binary);
    std::vector<uint8_t> bytes(scan.pages[page][1]);
    in.seekg(static_cast<std::streamoff>(scan.pages[page][0]));
    in.read(reinterpret_cast<char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    if (!in) {
        throw ScanError("cannot read texture page " + std::to_string(page));
    }
    return bytes;
}

class Texturer {
  public:
    Texturer(const Scan &scan, const std::filesystem::path &out_dir) : scan_(scan), out_dir_(out_dir) {}

    VisualStats run() {
        measure_pages();
        find_charts();
        choose_levels();
        cut_pieces();
        pack();
        const std::filesystem::path scratch = scan_.file.string() + ".texels";
        render_pieces(scratch);
        for (const auto &[tile, pieces] : tiles_) {
            write_tile(tile, pieces, scratch);
        }
        std::filesystem::remove(scratch);
        stats_.cm_per_texel = texel_cm(stats_area_, stats_used_);
        return stats_;
    }

  private:
    static double texel_cm(double area_m2, double texels) {
        return texels > 0.0 ? 100.0 * std::sqrt(area_m2 / texels) : 0.0;
    }

    // A corner of a triangle in its source page's texels.
    std::array<double, 2> texel(uint32_t corner, uint32_t page) const {
        return {static_cast<double>(scan_.uv[corner][0]) * size_[page][0],
                static_cast<double>(scan_.uv[corner][1]) * size_[page][1]};
    }

    void measure_pages() {
        for (uint32_t p = 0; p < scan_.pages.size(); ++p) {
            const std::vector<uint8_t> bytes = read_page(scan_, p);
            int w = 0, h = 0, channels = 0;
            if (stbi_info_from_memory(bytes.data(), static_cast<int>(bytes.size()), &w, &h, &channels) == 0) {
                throw ScanError("texture page " + std::to_string(p) +
                                " is not a readable JPEG or PNG: " + stbi_failure_reason());
            }
            size_.push_back({w, h});
        }
    }

    double surface(uint32_t t) const {
        const Tri &f = scan_.mesh.tris[t];
        const std::vector<Vec3> &v = scan_.mesh.verts;
        return 0.5 * length(cross(v[f[1]] - v[f[0]], v[f[2]] - v[f[0]]));
    }

    double source_texels(uint32_t t) const {
        const Tri &f = scan_.corner_tris[t];
        const auto a = texel(f[0], scan_.page_of[t]), b = texel(f[1], scan_.page_of[t]),
                   c = texel(f[2], scan_.page_of[t]);
        return 0.5 * std::fabs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]));
    }

    // Triangles that share a corner in space and on the page lie on one patch, however the file
    // repeats its vertices.
    void find_charts() {
        point_.resize(scan_.corners.size());
        std::map<std::tuple<uint32_t, uint32_t, long, long>, uint32_t> points;
        for (uint32_t t = 0; t < scan_.corner_tris.size(); ++t) {
            for (const uint32_t c : scan_.corner_tris[t]) {
                const auto at = texel(c, scan_.page_of[t]);
                const auto key = std::make_tuple(scan_.weld[c], scan_.page_of[t], std::lround(at[0] * 16.0),
                                                 std::lround(at[1] * 16.0));
                point_[c] = points.emplace(key, c).first->second;
            }
        }
        Sets sets(scan_.corners.size());
        for (const Tri &f : scan_.corner_tris) {
            sets.join(point_[f[0]], point_[f[1]]);
            sets.join(point_[f[0]], point_[f[2]]);
        }
        std::unordered_map<uint32_t, uint32_t> number;
        for (uint32_t t = 0; t < scan_.corner_tris.size(); ++t) {
            const uint32_t root = sets.find(point_[scan_.corner_tris[t][0]]);
            const auto [it, fresh] = number.emplace(root, static_cast<uint32_t>(charts_.size()));
            if (fresh) {
                charts_.emplace_back();
                charts_.back().page = scan_.page_of[t];
            }
            charts_[it->second].tris.push_back(t);
        }
        double area = 0.0, texels = 0.0;
        for (Chart &chart : charts_) {
            double chart_area = 0.0, chart_texels = 0.0;
            for (const uint32_t t : chart.tris) {
                chart_area += surface(t);
                chart_texels += source_texels(t);
            }
            const double cm = texel_cm(chart_area, chart_texels);
            chart.scale = cm > 0.0 ? std::clamp(cm / scan_.texel_cm, kLeastScale, 1.0) : 1.0;
            area += chart_area;
            texels += chart_texels;
        }
        source_cm_ = texel_cm(area, texels);
    }

    // As many halvings as lead to about kCoarsestCm. A piece's rectangle starts and ends on whole
    // texels of the last level (grain_), with half of one as padding: all a bilinear read needs.
    void choose_levels() {
        const double cm = std::max(scan_.texel_cm, source_cm_);
        halvings_ = std::clamp(static_cast<int>(std::ceil(std::log2(kCoarsestCm / cm) - 1e-6)), 1, 5);
        grain_ = 1 << halvings_;
        pad_ = grain_ / 2;
    }

    // The rectangle a set of a chart's triangles needs.
    void fit(Piece &piece) const {
        const Chart &chart = charts_[piece.chart];
        Box box;
        for (const uint32_t t : piece.tris) {
            for (const uint32_t c : scan_.corner_tris[t]) {
                const auto at = texel(c, chart.page);
                box.add(at[0], at[1]);
            }
        }
        piece.from_x = static_cast<int>(std::floor(box.x0));
        piece.from_y = static_cast<int>(std::floor(box.y0));
        const auto side = [&](double span) {
            const int content = std::max(1, static_cast<int>(std::ceil(span * chart.scale - 1e-6)));
            return (content + 2 * pad_ + grain_ - 1) / grain_ * grain_;
        };
        piece.width = side(box.x1 - piece.from_x);
        piece.height = side(box.y1 - piece.from_y);
    }

    // A long or ragged patch fills little of its rectangle: halve it as long as that saves texels.
    void split(Piece piece) {
        fit(piece);
        const bool wide = piece.width >= piece.height;
        if (piece.tris.size() > 1 && std::max(piece.width, piece.height) >= 8 * grain_) {
            Piece half[2];
            const Chart &chart = charts_[piece.chart];
            const double middle = (wide ? piece.from_x : piece.from_y) +
                                  0.5 * ((wide ? piece.width : piece.height) - 2 * pad_) / chart.scale;
            for (const uint32_t t : piece.tris) {
                double sum = 0.0;
                for (const uint32_t c : scan_.corner_tris[t]) {
                    sum += texel(c, chart.page)[wide ? 0 : 1];
                }
                half[sum / 3.0 >= middle].tris.push_back(t);
            }
            if (!half[0].tris.empty() && !half[1].tris.empty()) {
                double area = 0.0;
                for (Piece &h : half) {
                    h.chart = piece.chart;
                    h.tile = piece.tile;
                    fit(h);
                    area += static_cast<double>(h.width) * h.height;
                }
                const double whole = static_cast<double>(piece.width) * piece.height;
                if (area < 0.95 * whole || std::max(piece.width, piece.height) > kPageSide) {
                    split(std::move(half[0]));
                    split(std::move(half[1]));
                    return;
                }
            }
        }
        tiles_[piece.tile].push_back(static_cast<uint32_t>(pieces_.size()));
        pieces_.push_back(std::move(piece));
    }

    void cut_pieces() {
        for (uint32_t c = 0; c < charts_.size(); ++c) {
            std::map<TileKey, Piece> by_tile;
            for (const uint32_t t : charts_[c].tris) {
                const Tri &f = scan_.mesh.tris[t];
                const std::vector<Vec3> &v = scan_.mesh.verts;
                by_tile[tile_of(v[f[0]], v[f[1]], v[f[2]], scan_.tile_size)].tris.push_back(t);
            }
            for (auto &[tile, piece] : by_tile) {
                piece.chart = c;
                piece.tile = tile;
                split(std::move(piece));
            }
        }
    }

    // Lowest place first, on the first page with room; the tallest pieces go first.
    void pack() {
        for (auto &[tile, order] : tiles_) {
            double area = 0.0;
            for (const uint32_t p : order) {
                area += static_cast<double>(pieces_[p].width) * pieces_[p].height;
            }
            std::stable_sort(order.begin(), order.end(), [this](uint32_t a, uint32_t b) {
                const Piece &p = pieces_[a], &q = pieces_[b];
                return p.height != q.height ? p.height > q.height : p.width > q.width;
            });
            int common = grain_;
            while (common < kPageSide && static_cast<double>(common) * common < 1.1 * area) {
                common *= 2;
            }
            std::vector<Skyline> lines;
            std::vector<NewPage> &pages = pages_[tile];
            for (const uint32_t p : order) {
                Piece &piece = pieces_[p];
                size_t page = 0;
                while (page < lines.size() && !place(lines[page], piece)) {
                    ++page;
                }
                if (page == lines.size()) {
                    lines.push_back({std::max(common, piece.width), {}});
                    lines.back().top.assign(static_cast<size_t>(lines.back().width / grain_), 0);
                    pages.emplace_back();
                    place(lines.back(), piece);
                }
                piece.page = static_cast<int>(page);
                pages[page].width = std::max(pages[page].width, piece.x + piece.width);
                pages[page].height = std::max(pages[page].height, piece.y + piece.height);
            }
        }
    }

    bool place(Skyline &line, Piece &piece) const {
        const int columns = static_cast<int>(line.top.size()), need = piece.width / grain_;
        int best = -1, best_top = std::numeric_limits<int>::max();
        for (int c = 0; c + need <= columns; ++c) {
            const int top = *std::max_element(line.top.begin() + c, line.top.begin() + c + need);
            if (top < best_top) {
                best_top = top;
                best = c;
            }
        }
        if (best < 0 || (best_top > 0 && best_top + piece.height > kPageSide)) {
            return false;
        }
        piece.x = best * grain_;
        piece.y = best_top;
        std::fill_n(line.top.begin() + best, need, best_top + piece.height);
        return true;
    }

    void render_pieces(const std::filesystem::path &scratch) {
        std::ofstream out(scratch, std::ios::binary);
        std::vector<std::vector<uint32_t>> on_page(scan_.pages.size());
        for (uint32_t p = 0; p < pieces_.size(); ++p) {
            on_page[charts_[pieces_[p].chart].page].push_back(p);
        }
        std::vector<Rgb> texels;
        long long at = 0;
        for (uint32_t page = 0; page < on_page.size(); ++page) {
            if (on_page[page].empty()) {
                continue;
            }
            const std::vector<uint8_t> bytes = read_page(scan_, page);
            int w = 0, h = 0, channels = 0;
            const std::unique_ptr<stbi_uc, void (*)(void *)> image(
                stbi_load_from_memory(bytes.data(), static_cast<int>(bytes.size()), &w, &h, &channels, 3),
                stbi_image_free);
            if (image == nullptr || w != size_[page][0] || h != size_[page][1]) {
                throw ScanError("texture page " + std::to_string(page) + " is damaged");
            }
            for (const uint32_t p : on_page[page]) {
                render(pieces_[p], image.get(), texels);
                pieces_[p].scratch = at;
                const size_t size = texels.size() * sizeof(Rgb);
                out.write(reinterpret_cast<const char *>(texels.data()), static_cast<std::streamsize>(size));
                at += static_cast<long long>(size);
            }
        }
        out.close();
        if (!out) {
            throw ScanError("cannot write " + scratch.string() + " (disk full?)");
        }
    }

    // How much each source texel of a window counts: 1 inside the chart, next to nothing where
    // the chart only touches it (its neighbour on the page may own it), 0 elsewhere.
    void weigh(const Chart &chart, int x0, int y0, int w, int h) {
        weight_.assign(static_cast<size_t>(w) * static_cast<size_t>(h), 0.0f);
        for (const uint32_t t : chart.tris) {
            double x[3], y[3];
            for (int k = 0; k < 3; ++k) {
                const auto at = texel(scan_.corner_tris[t][k], chart.page);
                x[k] = at[0] - x0;
                y[k] = at[1] - y0;
            }
            const int left = std::max(0, static_cast<int>(std::floor(std::min({x[0], x[1], x[2]}))));
            const int right = std::min(w - 1, static_cast<int>(std::floor(std::max({x[0], x[1], x[2]}))));
            const int top = std::max(0, static_cast<int>(std::floor(std::min({y[0], y[1], y[2]}))));
            const int bottom = std::min(h - 1, static_cast<int>(std::floor(std::max({y[0], y[1], y[2]}))));
            if (left > right || top > bottom) {
                continue;
            }
            const double turn =
                (x[1] - x[0]) * (y[2] - y[0]) - (y[1] - y[0]) * (x[2] - x[0]) < 0.0 ? -1.0 : 1.0;
            double ex[3], ey[3], e0[3], reach[3];
            for (int k = 0; k < 3; ++k) { // positive inside; `reach` is half a texel's extent across it
                const int n = (k + 1) % 3;
                ex[k] = -turn * (y[n] - y[k]);
                ey[k] = turn * (x[n] - x[k]);
                e0[k] = -(ex[k] * x[k] + ey[k] * y[k]);
                reach[k] = 0.5 * (std::fabs(ex[k]) + std::fabs(ey[k]));
            }
            for (int j = top; j <= bottom; ++j) {
                float *row = &weight_[static_cast<size_t>(j) * static_cast<size_t>(w)];
                for (int i = left; i <= right; ++i) {
                    bool inside = true, touched = true;
                    for (int k = 0; k < 3; ++k) {
                        const double e = ex[k] * (i + 0.5) + ey[k] * (j + 0.5) + e0[k];
                        inside = inside && e >= 0.0;
                        touched = touched && e >= -reach[k];
                    }
                    if (touched) {
                        row[i] = std::max(row[i], inside ? 1.0f : 1.0f / 1024.0f);
                    }
                }
            }
        }
    }

    // One piece at its new resolution: each new texel is the mean of the chart's source texels
    // under it, and what the chart does not reach is filled with its nearest colours.
    void render(const Piece &piece, const stbi_uc *image, std::vector<Rgb> &out) {
        const Chart &chart = charts_[piece.chart];
        const int page_w = size_[chart.page][0], page_h = size_[chart.page][1];
        const double per = 1.0 / chart.scale; // source texels per new texel
        const int margin = static_cast<int>(std::ceil(pad_ * per)) + 1;
        const int x0 = piece.from_x - margin, y0 = piece.from_y - margin;
        const int w = static_cast<int>(std::ceil(piece.width * per)) + margin + 1;
        const int h = static_cast<int>(std::ceil(piece.height * per)) + margin + 1;
        weigh(chart, x0, y0, w, h);

        colour_.assign(static_cast<size_t>(piece.width) * static_cast<size_t>(piece.height), {});
        const auto wrap = [](int v, int n) {
            return v >= 0 && v < n ? v : ((v % n) + n) % n;
        }; // glTF's repeat
        for (int y = 0; y < piece.height; ++y) {
            const double sy0 = margin + (y - pad_) * per, sy1 = sy0 + per;
            const int j0 = std::max(0, static_cast<int>(std::floor(sy0 + 1e-6)));
            const int j1 = std::min(h, static_cast<int>(std::ceil(sy1 - 1e-6)));
            for (int x = 0; x < piece.width; ++x) {
                const double sx0 = margin + (x - pad_) * per, sx1 = sx0 + per;
                const int i0 = std::max(0, static_cast<int>(std::floor(sx0 + 1e-6)));
                const int i1 = std::min(w, static_cast<int>(std::ceil(sx1 - 1e-6)));
                Sum sum;
                for (int j = j0; j < j1; ++j) {
                    const double wy = std::min(sy1, j + 1.0) - std::max(sy0, static_cast<double>(j));
                    for (int i = i0; i < i1; ++i) {
                        const float own =
                            weight_[static_cast<size_t>(j) * static_cast<size_t>(w) + static_cast<size_t>(i)];
                        if (own <= 0.0f) {
                            continue;
                        }
                        const double wx = std::min(sx1, i + 1.0) - std::max(sx0, static_cast<double>(i));
                        const stbi_uc *rgb = image + 3 * (static_cast<size_t>(wrap(y0 + j, page_h)) *
                                                              static_cast<size_t>(page_w) +
                                                          static_cast<size_t>(wrap(x0 + i, page_w)));
                        sum.add(rgb, static_cast<float>(own * wx * wy));
                    }
                }
                colour_[static_cast<size_t>(y) * static_cast<size_t>(piece.width) + static_cast<size_t>(x)] =
                    sum;
            }
        }
        spread(piece.width, piece.height, colour_);
        out.resize(colour_.size());
        for (size_t i = 0; i < out.size(); ++i) {
            for (int k = 0; k < 3; ++k) {
                out[i][k] = static_cast<uint8_t>(std::clamp(std::lround(colour_[i].rgb[k]), 0L, 255L));
            }
        }
    }

    struct Sum {
        std::array<float, 3> rgb{};
        float weight = 0.0f;
        void add(const stbi_uc *c, float w) {
            for (int k = 0; k < 3; ++k) {
                rgb[k] += w * static_cast<float>(c[k]);
            }
            weight += w;
        }
    };

    // Turns weighted sums into colours, the empty ones taking the mean of ever larger blocks.
    static void spread(int w, int h, std::vector<Sum> &cells) {
        bool holes = false;
        for (Sum &c : cells) {
            if (c.weight > 0.0f) {
                for (float &v : c.rgb) {
                    v /= c.weight;
                }
                c.weight = 1.0f;
            } else {
                holes = true;
            }
        }
        if (!holes || cells.size() <= 1) {
            return;
        }
        const int hw = (w + 1) / 2, hh = (h + 1) / 2;
        std::vector<Sum> half(static_cast<size_t>(hw) * static_cast<size_t>(hh));
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                const Sum &c =
                    cells[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)];
                Sum &to =
                    half[static_cast<size_t>(y / 2) * static_cast<size_t>(hw) + static_cast<size_t>(x / 2)];
                if (c.weight > 0.0f) {
                    for (int k = 0; k < 3; ++k) {
                        to.rgb[k] += c.rgb[k];
                    }
                    to.weight += 1.0f;
                }
            }
        }
        spread(hw, hh, half);
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                Sum &c = cells[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)];
                if (c.weight <= 0.0f) {
                    c = half[static_cast<size_t>(y / 2) * static_cast<size_t>(hw) +
                             static_cast<size_t>(x / 2)];
                }
            }
        }
    }

    void write_tile(const TileKey &tile, const std::vector<uint32_t> &pieces,
                    const std::filesystem::path &scratch) {
        const std::vector<NewPage> &pages = pages_.at(tile);
        struct Vertex {
            float north, east, down, u, v;
        };
        struct Face {
            uint32_t a, b, c, page;
        };
        std::vector<Vertex> verts;
        std::vector<Face> faces;
        double area = 0.0, used = 0.0;
        std::unordered_map<uint32_t, uint32_t> number;
        for (const uint32_t p : pieces) {
            const Piece &piece = pieces_[p];
            const Chart &chart = charts_[piece.chart];
            number.clear();
            for (const uint32_t t : piece.tris) {
                uint32_t corner[3];
                for (int k = 0; k < 3; ++k) {
                    const uint32_t c = scan_.corner_tris[t][k];
                    const auto [it, fresh] = number.emplace(point_[c], static_cast<uint32_t>(verts.size()));
                    if (fresh) {
                        const Vec3 &at = scan_.mesh.verts[scan_.weld[c]];
                        const auto from = texel(c, chart.page);
                        const double x = piece.x + pad_ + (from[0] - piece.from_x) * chart.scale;
                        const double y = piece.y + pad_ + (from[1] - piece.from_y) * chart.scale;
                        verts.push_back(
                            {static_cast<float>(at.y), static_cast<float>(at.x), static_cast<float>(-at.z),
                             static_cast<float>(x / pages[static_cast<size_t>(piece.page)].width),
                             static_cast<float>(y / pages[static_cast<size_t>(piece.page)].height)});
                    }
                    corner[k] = it->second;
                }
                faces.push_back({corner[0], corner[1], corner[2], static_cast<uint32_t>(piece.page)});
                area += surface(t);
                used += source_texels(t) * chart.scale * chart.scale;
            }
        }

        CrcFile out(out_dir_ / ("scan_" + tile_name(scan_.id, tile) + ".visual"));
        out.bytes("SKYV", 4);
        out.put<uint32_t>(1);
        out.id(scan_.id);
        out.put(static_cast<float>(texel_cm(area, used)));
        out.put(static_cast<uint32_t>(verts.size()));
        out.put(static_cast<uint32_t>(faces.size()));
        out.put(static_cast<uint32_t>(pages.size()));
        out.bytes(verts.data(), verts.size() * sizeof(Vertex));
        out.bytes(faces.data(), faces.size() * sizeof(Face));
        std::ifstream texels(scratch, std::ios::binary);
        for (size_t n = 0; n < pages.size(); ++n) {
            write_page(out, pages[n], static_cast<int>(n), pieces, texels);
        }
        out.finish();

        stats_.triangles += faces.size();
        stats_.pages += pages.size();
        stats_.tiles.push_back(tile);
        stats_area_ += area;
        stats_used_ += used;
    }

    void write_page(CrcFile &out, const NewPage &page, int number, const std::vector<uint32_t> &pieces,
                    std::ifstream &texels) {
        std::vector<Rgb> image(static_cast<size_t>(page.width) * static_cast<size_t>(page.height),
                               {128, 128, 128});
        for (const uint32_t p : pieces) {
            const Piece &piece = pieces_[p];
            if (piece.page != number) {
                continue;
            }
            texels.seekg(piece.scratch);
            for (int y = 0; y < piece.height; ++y) {
                Rgb *row = &image[static_cast<size_t>(piece.y + y) * static_cast<size_t>(page.width) +
                                  static_cast<size_t>(piece.x)];
                texels.read(reinterpret_cast<char *>(row),
                            static_cast<std::streamsize>(static_cast<size_t>(piece.width) * sizeof(Rgb)));
            }
        }
        if (!texels) {
            throw ScanError("cannot read the scratch texels back");
        }
        out.put(static_cast<uint32_t>(page.width));
        out.put(static_cast<uint32_t>(page.height));
        out.put(static_cast<uint32_t>(halvings_ + 1));
        stats_.texels += static_cast<double>(image.size());
        int w = page.width, h = page.height;
        for (int level = 0; level <= halvings_; ++level) {
            if (level > 0) { // in place: the mean of each two by two
                for (int y = 0; y < h / 2; ++y) {
                    for (int x = 0; x < w / 2; ++x) {
                        const size_t from =
                            static_cast<size_t>(2 * y) * static_cast<size_t>(w) + static_cast<size_t>(2 * x);
                        const Rgb &a = image[from], &b = image[from + 1],
                                  &c = image[from + static_cast<size_t>(w)],
                                  &d = image[from + static_cast<size_t>(w) + 1];
                        Rgb mean{};
                        for (int k = 0; k < 3; ++k) {
                            mean[k] = static_cast<uint8_t>((a[k] + b[k] + c[k] + d[k] + 2) / 4);
                        }
                        image[static_cast<size_t>(y) * static_cast<size_t>(w / 2) + static_cast<size_t>(x)] =
                            mean;
                    }
                }
                w /= 2;
                h /= 2;
            }
            stats_.texture_bytes += 3.0 * w * h;
            std::vector<uint8_t> jpeg;
            const auto append = [](void *to, void *data, int size) {
                const auto *bytes = static_cast<const uint8_t *>(data);
                static_cast<std::vector<uint8_t> *>(to)->insert(
                    static_cast<std::vector<uint8_t> *>(to)->end(), bytes, bytes + size);
            };
            if (stbi_write_jpg_to_func(append, &jpeg, w, h, 3, image.data(), kJpegQuality) == 0) {
                throw ScanError("cannot write a texture page as JPEG");
            }
            out.put(static_cast<uint32_t>(jpeg.size()));
            out.bytes(jpeg.data(), jpeg.size());
        }
    }

    const Scan &scan_;
    const std::filesystem::path out_dir_;
    std::vector<std::array<int, 2>> size_; // of each source page
    std::vector<uint32_t> point_;          // corner -> the first corner at the same place and texel
    std::vector<Chart> charts_;
    std::vector<Piece> pieces_;
    std::map<TileKey, std::vector<uint32_t>> tiles_;
    std::map<TileKey, std::vector<NewPage>> pages_;
    double source_cm_ = 0.0;
    int halvings_ = 1, grain_ = 2, pad_ = 1;
    std::vector<float> weight_;
    std::vector<Sum> colour_;
    VisualStats stats_;
    double stats_area_ = 0.0, stats_used_ = 0.0;
};

} // namespace

VisualStats write_visual(const Scan &scan, const std::filesystem::path &out_dir) {
    return Texturer(scan, out_dir).run();
}

} // namespace skysim::cooker
