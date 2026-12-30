#include "render/scan_layer.h"

// JPEG only, from memory, and static, as render/dock_marker.cpp brings its PNG decoder.
#define STB_IMAGE_IMPLEMENTATION
#define STB_IMAGE_STATIC
#define STBI_ONLY_JPEG
#define STBI_NO_STDIO
#include <stb_image.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <iterator>
#include <limits>
#include <new>

namespace skysim::render {
namespace {

// The bits of v (16 of them) spread to every other place: two of these make a Morton code.
uint32_t spread(uint32_t v) {
    v = (v | (v << 8)) & 0x00FF00FFU;
    v = (v | (v << 4)) & 0x0F0F0F0FU;
    v = (v | (v << 2)) & 0x33333333U;
    return (v | (v << 1)) & 0x55555555U;
}

// Whether `side` is half of `last`, whichever way an odd one was rounded.
bool halved(int side, int last) { return side == std::max(last / 2, 1) || side == (last + 1) / 2; }

} // namespace

// --- PhotoPage ------------------------------------------------------------------------------------

void PhotoPage::Free::operator()(uint8_t *p) const { stbi_image_free(p); }

std::unique_ptr<const PhotoPage> PhotoPage::decode(const core::VisualFile::Page &page, std::string &error) {
    std::unique_ptr<PhotoPage> out(new PhotoPage());
    for (const auto &jpeg : page.levels) {
        const auto size = static_cast<int>(jpeg.size()); // a .visual is at most 2 GB
        int w = 0;
        int h = 0;
        int channels = 0;
        // Its size off the header first: only a picture of the size the page names is decoded.
        if (stbi_info_from_memory(jpeg.data(), size, &w, &h, &channels) == 0) {
            error = "has a picture that is not a readable JPEG";
            return nullptr;
        }
        const bool fits = out->levels_.empty()
                              ? w == static_cast<int>(page.width) && h == static_cast<int>(page.height)
                              : halved(w, out->levels_.back().width) && halved(h, out->levels_.back().height);
        if (!fits) {
            error = "has a picture of " + std::to_string(w) + " x " + std::to_string(h) +
                    " px where its page says otherwise";
            return nullptr;
        }
        Level level;
        level.width = w;
        level.height = h;
        level.rgb.reset(stbi_load_from_memory(jpeg.data(), size, &w, &h, &channels, 3));
        if (!level.rgb) {
            error = "has a picture that is not a readable JPEG";
            return nullptr;
        }
        out->levels_.push_back(std::move(level));
    }
    return out;
}

std::unique_ptr<const PhotoPage> PhotoPage::of(int width, int height, const std::vector<uint8_t> &rgb) {
    Level level;
    level.width = width;
    level.height = height;
    level.rgb.reset(static_cast<uint8_t *>(std::malloc(rgb.size()))); // stb frees as free() does
    if (!level.rgb) {
        throw std::bad_alloc();
    }
    std::copy(rgb.begin(), rgb.end(), level.rgb.get());
    std::unique_ptr<PhotoPage> out(new PhotoPage());
    out->levels_.push_back(std::move(level));
    return out;
}

size_t PhotoPage::bytes() const {
    size_t n = 0;
    for (const Level &l : levels_) {
        n += static_cast<size_t>(l.width) * static_cast<size_t>(l.height) * 3;
    }
    return n;
}

void PhotoPage::bilinear(const Level &level, double u, double v, int32_t out[3]) {
    // Texel centres sit at half-integers; off the edge is the edge.
    const double x = std::clamp(u * level.width - 0.5, 0.0, static_cast<double>(level.width - 1));
    const double y = std::clamp(v * level.height - 0.5, 0.0, static_cast<double>(level.height - 1));
    const auto x0 = static_cast<int>(x);
    const auto y0 = static_cast<int>(y);
    const auto wx = static_cast<int32_t>((x - x0) * 128.0 + 0.5);
    const auto wy = static_cast<int32_t>((y - y0) * 128.0 + 0.5);
    const size_t right = x0 + 1 < level.width ? 3 : 0;
    const size_t stride = static_cast<size_t>(level.width) * 3;
    const size_t below = y0 + 1 < level.height ? stride : 0;
    const uint8_t *p = level.rgb.get() + static_cast<size_t>(y0) * stride + static_cast<size_t>(x0) * 3;
    const int32_t w00 = (128 - wx) * (128 - wy);
    const int32_t w01 = wx * (128 - wy);
    const int32_t w10 = (128 - wx) * wy;
    const int32_t w11 = wx * wy;
    for (size_t c = 0; c < 3; ++c) {
        out[c] = w00 * p[c] + w01 * p[c + right] + w10 * p[c + below] + w11 * p[c + below + right];
    }
}

void PhotoPage::sample(double u, double v, double lod, double out[3]) const {
    constexpr double kNorm = 1.0 / (255.0 * 16384.0);
    const auto top = static_cast<int>(levels_.size()) - 1;
    const double l = std::clamp(lod, 0.0, static_cast<double>(top)); // (a NaN: the last level)
    const auto fine = std::isnan(l) ? top : static_cast<int>(l);
    const double blend = fine < top ? l - fine : 0.0;
    int32_t a[3];
    bilinear(levels_[static_cast<size_t>(fine)], u, v, a);
    if (!(blend > 1.0 / 256.0)) { // less than this would not change a byte
        for (int c = 0; c < 3; ++c) {
            out[c] = a[c] * kNorm;
        }
        return;
    }
    int32_t b[3];
    bilinear(levels_[static_cast<size_t>(fine) + 1], u, v, b);
    for (int c = 0; c < 3; ++c) {
        out[c] = (a[c] + (b[c] - a[c]) * blend) * kNorm;
    }
}

// --- ScanLayer ------------------------------------------------------------------------------------

std::shared_ptr<const ScanLayer> ScanLayer::load(const std::filesystem::path &tiles_dir,
                                                 std::shared_ptr<const core::GroundMap> ground) {
    auto layer = std::make_shared<ScanLayer>();
    layer->ground_ = std::move(ground);
    std::vector<std::string> names = core::scan_stems(tiles_dir, ".visual");
    for (const char *other : {".jshape", ".ground"}) { // a part of a scan without a picture lost it
        const auto more = core::scan_stems(tiles_dir, other);
        names.insert(names.end(), more.begin(), more.end());
    }
    std::sort(names.begin(), names.end());
    names.erase(std::unique(names.begin(), names.end()), names.end());
    for (const std::string &name : names) {
        std::string error;
        try {
            core::VisualFile file;
            std::vector<std::unique_ptr<const PhotoPage>> pages;
            bool ok = core::read_visual(tiles_dir / (name + ".visual"), file, error);
            for (size_t p = 0; ok && p < file.pages.size(); ++p) {
                pages.push_back(PhotoPage::decode(file.pages[p], error));
                ok = pages.back() != nullptr;
            }
            if (ok) {
                const auto first_page = static_cast<int32_t>(layer->pages_.size());
                std::move(pages.begin(), pages.end(), std::back_inserter(layer->pages_));
                layer->add_clusters(file.vertices, std::move(file.triangles), first_page);
                layer->photographed_.insert(name);
                layer->scan_ids_.insert(file.scan_id);
                continue;
            }
        } catch (const std::exception &e) { // out of memory
            error = std::string("cannot be loaded: ") + e.what();
        }
        std::fprintf(stderr,
                     "skysim: scan picture %s.visual %s; that part of the scan is drawn in made-up colours\n",
                     name.c_str(), error.c_str());
    }
    if (layer->ground_) {
        const size_t photos = layer->clusters_.size();
        for (size_t g = 0; g < layer->ground_->grids().size(); ++g) {
            layer->add_made_up(layer->ground_->skirt(g));
            if (layer->photographed(layer->ground_->grids()[g].name)) {
                layer->add_unphotographed(g, photos);
            } else {
                layer->add_made_up(layer->ground_->relief(g));
            }
        }
    }
    return layer->clusters_.empty() && (!layer->ground_ || layer->ground_->grids().empty()) ? nullptr : layer;
}

size_t ScanLayer::photo_bytes() const {
    size_t n = 0;
    for (const auto &p : pages_) {
        n += p->bytes();
    }
    return n;
}

void ScanLayer::add_unphotographed(size_t g, size_t photos) {
    const core::GroundGrid &grid = ground_->grids()[g];
    // Where the photo shows the ground: a surface of it at the grid's height or below, looked for at
    // every quarter of a step. A roof is none, so the ground goes on under it.
    constexpr uint32_t kPer = 4;
    const uint32_t rows = (grid.rows - 1) * kPer + 1;
    const uint32_t cols = (grid.cols - 1) * kPer + 1;
    const double step = grid.step / kPer;
    std::vector<uint8_t> seen(static_cast<size_t>(rows) * cols);
    const auto shown = [&](uint32_t r, uint32_t c) -> uint8_t & {
        return seen[static_cast<size_t>(r) * cols + c];
    };
    // How high the photo shows it at the grid's own points.
    std::vector<double> photo_up(static_cast<size_t>(grid.rows) * grid.cols,
                                 -std::numeric_limits<double>::infinity());
    // The mean colour of what it shows, in cells of 2 m, and how much of it went in.
    constexpr uint32_t kCell = 4 * kPer;
    const uint32_t cell_rows = (rows - 1) / kCell + 1;
    const uint32_t cell_cols = (cols - 1) / kCell + 1;
    std::vector<std::array<double, 4>> cells(static_cast<size_t>(cell_rows) * cell_cols);
    for (size_t number = 0; number < photos; ++number) {
        const Cluster &c = clusters_[number];
        for (uint32_t k = 0; k < c.triangles; ++k) {
            std::array<std::array<double, 3>, 3> p; // row, column, metres up
            for (size_t i = 0; i < 3; ++i) {
                const auto &at = positions_[c.first_vertex + corners_[c.first_triangle + k][i]];
                p[i] = {(static_cast<double>(at[0]) - grid.north0) / step,
                        (static_cast<double>(at[1]) - grid.east0) / step, -static_cast<double>(at[2])};
            }
            const double area =
                (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) - (p[2][0] - p[0][0]) * (p[1][1] - p[0][1]);
            if (!(std::fabs(area) > 1e-9)) {
                continue; // upright
            }
            constexpr double kEdge = 1e-6;
            // The samples it can reach, bounded before they are whole numbers: a corner may be anywhere.
            const auto from = [&p](size_t d, uint32_t count) {
                const double first = std::ceil(std::min({p[0][d], p[1][d], p[2][d]}) - kEdge);
                return static_cast<uint32_t>(std::clamp(first, 0.0, static_cast<double>(count)));
            };
            const auto end = [&p](size_t d, uint32_t count) {
                const double last = std::floor(std::max({p[0][d], p[1][d], p[2][d]}) + kEdge);
                return static_cast<uint32_t>(std::clamp(last + 1.0, 0.0, static_cast<double>(count)));
            };
            const uint32_t north = end(0, rows);
            const uint32_t east = end(1, cols);
            for (uint32_t r = from(0, rows); r < north; ++r) {
                for (uint32_t e = from(1, cols); e < east; ++e) {
                    const auto y = static_cast<double>(r);
                    const auto x = static_cast<double>(e);
                    const double b =
                        ((y - p[0][0]) * (p[2][1] - p[0][1]) - (p[2][0] - p[0][0]) * (x - p[0][1])) / area;
                    const double d =
                        ((p[1][0] - p[0][0]) * (x - p[0][1]) - (y - p[0][0]) * (p[1][1] - p[0][1])) / area;
                    if (std::min({b, d, 1.0 - b - d}) < -kEdge) {
                        continue;
                    }
                    const double up = p[0][2] + (p[1][2] - p[0][2]) * b + (p[2][2] - p[0][2]) * d;
                    // (No ground there: nothing to draw either.)
                    if (!(up - grid.height(grid.north0 + y * step, grid.east0 + x * step) >
                          kGroundToleranceM)) {
                        shown(r, e) = 1;
                        if (r % kPer == 0 && e % kPer == 0) {
                            double &top = photo_up[static_cast<size_t>(r / kPer) * grid.cols + e / kPer];
                            top = std::max(top, up);
                            const auto &corner = corners_[c.first_triangle + k];
                            const auto at = [&](size_t axis) {
                                const auto uv = [&](size_t i) {
                                    return static_cast<double>(uvs_[c.first_vertex + corner[i]][axis]);
                                };
                                return uv(0) + (uv(1) - uv(0)) * b + (uv(2) - uv(0)) * d;
                            };
                            double rgb[3];
                            page(c.page).sample(at(0), at(1), 2.0, rgb);
                            auto &cell = cells[static_cast<size_t>(r / kCell) * cell_cols + e / kCell];
                            for (size_t i = 0; i < 3; ++i) {
                                cell[i] += rgb[i];
                            }
                            cell[3] += 1.0;
                        }
                    }
                }
            }
        }
    }

    core::GroundMap::Mesh mesh = ground_->relief(g);
    // The halves of cells that are ground, 1 the south-east one and 2 the north-west one, and the cells
    // the photo does not show all of.
    std::vector<uint8_t> halves(mesh.vertices.size());
    std::vector<uint8_t> open(mesh.vertices.size());
    for (const std::array<uint32_t, 3> &t : mesh.triangles) {
        const uint32_t row = t[0] / grid.cols * kPer;
        const uint32_t col = t[0] % grid.cols * kPer;
        const bool south_east = t[1] == t[0] + 1;
        bool all = true;
        for (uint32_t i = 0; i <= kPer; ++i) {
            for (uint32_t k = 0; k <= i; ++k) {
                all = all && shown(row + (south_east ? k : i), col + (south_east ? i : k)) != 0;
            }
        }
        halves[t[0]] |= south_east ? 1 : 2;
        open[t[0]] |= all ? 0 : 1;
    }
    // Those are drawn, and the cells round them: they reach in under the photo, so that nobody looks
    // through between the two.
    for (uint32_t v = 0; v < halves.size(); ++v) {
        const uint32_t row = v / grid.cols;
        const uint32_t col = v % grid.cols;
        bool drawn = false;
        for (uint32_t r = row - (row > 0 ? 1 : 0); r <= std::min(row + 1, grid.rows - 1); ++r) {
            for (uint32_t c = col - (col > 0 ? 1 : 0); c <= std::min(col + 1, grid.cols - 1); ++c) {
                drawn = drawn || open[static_cast<size_t>(r) * grid.cols + c] != 0;
            }
        }
        halves[v] = drawn ? halves[v] : 0;
        // Where there is a photo, just below it, for the photo to hide them.
        if (shown(row * kPer, col * kPer) != 0) {
            double &down = mesh.vertices[v][2];
            down = std::min(-photo_up[v], down + kGroundToleranceM) + 0.05;
        }
    }
    // Most of it lies smooth and unseen under roofs and trees: a square of cells within 2 cm of two
    // triangles is those two.
    mesh.triangles.clear();
    const auto square = [&](const auto &self, uint32_t row, uint32_t col, uint32_t size) -> void {
        const uint32_t v = row * grid.cols + col;
        if (row + 1 >= grid.rows || col + 1 >= grid.cols) {
            return;
        }
        bool whole = row + size < grid.rows && col + size < grid.cols;
        const uint32_t north = size * grid.cols;
        for (uint32_t r = 0; whole && r < size; ++r) {
            for (uint32_t c = 0; whole && c < size; ++c) {
                whole = halves[v + r * grid.cols + c] == 3;
            }
        }
        const auto down = [&](uint32_t at) { return mesh.vertices[at][2]; };
        for (uint32_t r = 0; whole && size > 1 && r <= size; ++r) {
            for (uint32_t c = 0; whole && c <= size; ++c) {
                const double fr = static_cast<double>(r) / size;
                const double fc = static_cast<double>(c) / size;
                const double flat = down(v) + (c >= r ? fc * (down(v + size) - down(v)) +
                                                            fr * (down(v + north + size) - down(v + size))
                                                      : fr * (down(v + north) - down(v)) +
                                                            fc * (down(v + north + size) - down(v + north)));
                whole = std::fabs(down(v + r * grid.cols + c) - flat) <= 0.02;
            }
        }
        if (whole || size == 1) {
            if ((halves[v] & 1U) != 0U) {
                mesh.triangles.push_back({v, v + size, v + north + size});
            }
            if ((halves[v] & 2U) != 0U) {
                mesh.triangles.push_back({v, v + north + size, v + north});
            }
            return;
        }
        for (const uint32_t r : {row, row + size / 2}) {
            for (const uint32_t c : {col, col + size / 2}) {
                self(self, r, c, size / 2);
            }
        }
    };
    constexpr uint32_t kWidest = 32;
    for (uint32_t r = 0; r < grid.rows; r += kWidest) {
        for (uint32_t c = 0; c < grid.cols; c += kWidest) {
            square(square, r, c, kWidest);
        }
    }
    if (mesh.triangles.empty()) {
        return;
    }

    // A cell without a colour takes its neighbours', from the edge of the photo inwards.
    for (bool more = true; more;) {
        more = false;
        const std::vector<std::array<double, 4>> last = cells;
        for (uint32_t r = 0; r < cell_rows; ++r) {
            for (uint32_t c = 0; c < cell_cols; ++c) {
                auto &cell = cells[static_cast<size_t>(r) * cell_cols + c];
                if (cell[3] > 0.0) {
                    continue;
                }
                for (uint32_t y = r - (r > 0 ? 1 : 0); y <= std::min(r + 1, cell_rows - 1); ++y) {
                    for (uint32_t x = c - (c > 0 ? 1 : 0); x <= std::min(c + 1, cell_cols - 1); ++x) {
                        const auto &from = last[static_cast<size_t>(y) * cell_cols + x];
                        for (size_t i = 0; i < 4 && from[3] > 0.0; ++i) {
                            cell[i] += from[i] / from[3];
                        }
                    }
                }
                more = more || cell[3] > 0.0;
            }
        }
    }
    if (!(cells[0][3] > 0.0)) { // the photo shows no ground at all
        add_made_up(mesh);
        return;
    }
    std::vector<uint8_t> rgb;
    rgb.reserve(cells.size() * 3);
    for (const auto &cell : cells) {
        for (size_t i = 0; i < 3; ++i) {
            rgb.push_back(static_cast<uint8_t>(std::clamp(cell[i] / cell[3], 0.0, 1.0) * 255.0 + 0.5));
        }
    }
    pages_.push_back(PhotoPage::of(static_cast<int>(cell_cols), static_cast<int>(cell_rows), rgb));
    std::vector<core::VisualFile::Vertex> vertices;
    std::vector<core::VisualFile::Triangle> triangles;
    for (uint32_t v = 0; v < mesh.vertices.size(); ++v) {
        const core::Vec3 &at = mesh.vertices[v];
        vertices.push_back(
            {static_cast<float>(at[0]), static_cast<float>(at[1]), static_cast<float>(at[2]),
             static_cast<float>(v % grid.cols * kPer) / static_cast<float>(cell_cols * kCell),
             static_cast<float>(v / grid.cols * kPer) / static_cast<float>(cell_rows * kCell)});
    }
    for (const auto &t : mesh.triangles) {
        triangles.push_back({t[0], t[1], t[2], 0});
    }
    add_clusters(vertices, std::move(triangles), static_cast<int32_t>(pages_.size()) - 1);
}

void ScanLayer::add_made_up(const core::GroundMap::Mesh &mesh) {
    std::vector<core::VisualFile::Vertex> vertices;
    std::vector<core::VisualFile::Triangle> triangles;
    vertices.reserve(mesh.vertices.size());
    triangles.reserve(mesh.triangles.size());
    for (const core::Vec3 &v : mesh.vertices) {
        vertices.push_back(
            {static_cast<float>(v[0]), static_cast<float>(v[1]), static_cast<float>(v[2]), 0.0F, 0.0F});
    }
    for (const auto &t : mesh.triangles) {
        triangles.push_back({t[0], t[1], t[2], 0});
    }
    add_clusters(vertices, std::move(triangles), kNoPage);
}

void ScanLayer::add_clusters(const std::vector<core::VisualFile::Vertex> &vertices,
                             std::vector<core::VisualFile::Triangle> triangles, int32_t first_page) {
    if (triangles.empty()) {
        return;
    }
    // Neighbours beside each other: along a Morton curve over the ground, page by page.
    float n0 = std::numeric_limits<float>::max();
    float e0 = n0;
    float n1 = -n0;
    float e1 = -n0;
    for (const auto &v : vertices) {
        n0 = std::min(n0, v.north);
        n1 = std::max(n1, v.north);
        e0 = std::min(e0, v.east);
        e1 = std::max(e1, v.east);
    }
    const float scale = 65535.0F / std::max({n1 - n0, e1 - e0, 1e-3F});
    struct Order {
        uint32_t page, code, index;
    };
    std::vector<Order> order;
    order.reserve(triangles.size());
    for (uint32_t i = 0; i < triangles.size(); ++i) {
        const auto &t = triangles[i];
        const auto &a = vertices[t.a];
        const auto &b = vertices[t.b];
        const auto &c = vertices[t.c];
        const auto along = [scale](float at) {
            return static_cast<uint32_t>(std::clamp(at * scale, 0.0F, 65535.0F));
        };
        const uint32_t n = along((a.north + b.north + c.north) / 3.0F - n0);
        const uint32_t e = along((a.east + b.east + c.east) / 3.0F - e0);
        order.push_back({t.page, spread(n) << 1 | spread(e), i});
    }
    std::sort(order.begin(), order.end(), [](const Order &x, const Order &y) {
        return x.page != y.page ? x.page < y.page : (x.code != y.code ? x.code < y.code : x.index < y.index);
    });

    // Which vertex of the open cluster a vertex is: valid while `opened` is that cluster's number.
    struct Local {
        uint32_t opened{0};
        uint8_t index{0};
    };
    std::vector<Local> local(vertices.size());
    uint32_t opened = 0;
    uint32_t page = 0;
    const auto close = [this] { // the open cluster is whole: the ball round it
        Cluster &c = clusters_.back();
        std::array<float, 3> lo = positions_[c.first_vertex];
        std::array<float, 3> hi = lo;
        for (uint32_t k = 0; k < c.vertices; ++k) {
            for (size_t d = 0; d < 3; ++d) {
                lo[d] = std::min(lo[d], positions_[c.first_vertex + k][d]);
                hi[d] = std::max(hi[d], positions_[c.first_vertex + k][d]);
            }
        }
        for (size_t d = 0; d < 3; ++d) {
            c.centre[d] = (lo[d] + hi[d]) * 0.5F;
        }
        for (uint32_t k = 0; k < c.vertices; ++k) {
            const auto &p = positions_[c.first_vertex + k];
            c.radius =
                std::max(c.radius, std::hypot(p[0] - c.centre[0], p[1] - c.centre[1], p[2] - c.centre[2]));
        }
        c.radius *= 1.0001F;
    };
    for (const Order &o : order) {
        const auto &t = triangles[o.index];
        if (opened == 0 || o.page != page || clusters_.back().triangles == kClusterTriangles ||
            clusters_.back().vertices > 253) { // an index is a byte, and a triangle may bring three
            if (opened != 0) {
                close();
            }
            Cluster c;
            c.first_vertex = static_cast<uint32_t>(positions_.size());
            c.first_triangle = static_cast<uint32_t>(corners_.size());
            c.page = first_page == kNoPage ? kNoPage : first_page + static_cast<int32_t>(o.page);
            clusters_.push_back(c);
            page = o.page;
            ++opened;
        }
        Cluster &c = clusters_.back();
        std::array<uint8_t, 3> corner{};
        const uint32_t of[3] = {t.a, t.b, t.c};
        for (size_t k = 0; k < 3; ++k) {
            Local &l = local[of[k]];
            if (l.opened != opened) {
                l = {opened, static_cast<uint8_t>(c.vertices++)};
                const auto &v = vertices[of[k]];
                positions_.push_back({v.north, v.east, v.down});
                uvs_.push_back({std::clamp(v.u, 0.0F, 1.0F), std::clamp(v.v, 0.0F, 1.0F)});
            }
            corner[k] = l.index;
        }
        corners_.push_back(corner);
        ++c.triangles;
    }
    close();
}

} // namespace skysim::render
