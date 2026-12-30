#include "core/scan_files.h"

#include "core/world.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <exception>
#include <fstream>
#include <limits>

namespace skysim::core {
namespace {

constexpr uint32_t kVersion = 1;
// What a file may ask for. Far past any scan, and small enough that nothing below overflows.
constexpr uint64_t kMaxFileBytes = uint64_t{1} << 31;
constexpr uint32_t kMaxGridSide = 1U << 16;
constexpr uint32_t kMaxPageSide = 1U << 14;
constexpr uint32_t kMaxPages = 1U << 12;
constexpr uint32_t kMaxLevels = 15;
constexpr double kMaxCoordM = 1.0e6;
constexpr double kMaxHeightM = 1.0e4;

constexpr std::array<uint32_t, 256> kCrcTable = [] {
    std::array<uint32_t, 256> t{};
    for (uint32_t i = 0; i < 256; ++i) {
        uint32_t c = i;
        for (int k = 0; k < 8; ++k) {
            c = (c & 1U) != 0U ? 0xEDB88320U ^ (c >> 1) : c >> 1;
        }
        t[i] = c;
    }
    return t;
}();

// Takes values off the front of a buffer, never past its end.
class Cursor {
  public:
    explicit Cursor(std::span<const uint8_t> bytes) : rest_(bytes) {}
    template <typename T> bool take(T &out) { return take(&out, 1); }
    template <typename T> bool take(T *out, size_t n) {
        if (n > rest_.size() / sizeof(T)) {
            return false;
        }
        std::memcpy(out, rest_.data(), n * sizeof(T));
        rest_ = rest_.subspan(n * sizeof(T));
        return true;
    }
    bool take(std::span<const uint8_t> &out, size_t n) {
        if (n > rest_.size()) {
            return false;
        }
        out = rest_.first(n);
        rest_ = rest_.subspan(n);
        return true;
    }
    size_t left() const { return rest_.size(); }

  private:
    std::span<const uint8_t> rest_;
};

// The whole file, its magic, version and checksum good; `body` is what lies between version and
// checksum, and points into `bytes`.
bool read_file(const std::filesystem::path &path, const char *magic, std::vector<uint8_t> &bytes,
               std::span<const uint8_t> &body, std::string &error) {
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in) {
        error = "is missing or cannot be opened";
        return false;
    }
    const std::streamoff size = in.tellg();
    if (size < 12) {
        error = "is cut short";
        return false;
    }
    if (static_cast<uint64_t>(size) > kMaxFileBytes) {
        error = "is larger than 2 GB";
        return false;
    }
    bytes.resize(static_cast<size_t>(size));
    in.seekg(0);
    if (!in.read(reinterpret_cast<char *>(bytes.data()), size)) {
        error = "cannot be read";
        return false;
    }
    if (std::memcmp(bytes.data(), magic, 4) != 0) {
        error = std::string("is not a ") + magic + " file";
        return false;
    }
    uint32_t version = 0;
    std::memcpy(&version, bytes.data() + 4, 4);
    if (version != kVersion) {
        error = "is version " + std::to_string(version) + "; this build reads version " +
                std::to_string(kVersion);
        return false;
    }
    uint32_t crc = 0;
    std::memcpy(&crc, bytes.data() + bytes.size() - 4, 4);
    if (crc != crc32(bytes.data(), bytes.size() - 4)) {
        error = "is damaged or cut short: its checksum does not match";
        return false;
    }
    body = std::span<const uint8_t>(bytes).subspan(8, bytes.size() - 12);
    return true;
}

// The 64-byte id field as text that is safe to print.
std::string id_text(const char (&id)[64]) {
    std::string out;
    for (const char c : id) {
        if (c == '\0') {
            break;
        }
        out += c > 0x20 && c < 0x7F ? c : '?';
    }
    return out;
}

bool sane(double v, double limit) { return std::isfinite(v) && std::fabs(v) <= limit; }

} // namespace

uint32_t crc32(const uint8_t *data, size_t size) {
    uint32_t c = 0xFFFFFFFFU;
    for (size_t i = 0; i < size; ++i) {
        c = kCrcTable[(c ^ data[i]) & 0xFFU] ^ (c >> 8);
    }
    return c ^ 0xFFFFFFFFU;
}

bool read_ground(const std::filesystem::path &path, GroundGrid &out, std::string &error) {
    out = GroundGrid{};
    std::vector<uint8_t> bytes;
    std::span<const uint8_t> body;
    if (!read_file(path, "SKYG", bytes, body, error)) {
        return false;
    }
    Cursor in(body);
    char id[64];
    float step = 0.0F;
    if (!in.take(id, 64) || !in.take(out.north0) || !in.take(out.east0) || !in.take(step) ||
        !in.take(out.rows) || !in.take(out.cols)) {
        error = "is cut short";
        return false;
    }
    out.name = path.stem().string();
    out.scan_id = id_text(id);
    out.step = static_cast<double>(step);
    if (out.rows < 2 || out.cols < 2 || out.rows > kMaxGridSide || out.cols > kMaxGridSide ||
        !(out.step >= 0.01 && out.step <= 1000.0) || !sane(out.north0, kMaxCoordM) ||
        !sane(out.east0, kMaxCoordM) || !sane(out.north1(), kMaxCoordM) || !sane(out.east1(), kMaxCoordM)) {
        error = "has a grid that makes no sense (" + std::to_string(out.rows) + " x " +
                std::to_string(out.cols) + ")";
        return false;
    }
    const size_t count = static_cast<size_t>(out.rows) * out.cols;
    if (in.left() != count * sizeof(float)) {
        error = "does not hold the " + std::to_string(count) + " heights it names";
        return false;
    }
    out.heights.resize(count);
    in.take(out.heights.data(), count);
    for (const float h : out.heights) {
        if (!std::isnan(h) && !sane(static_cast<double>(h), kMaxHeightM)) {
            error = "has a height out of range";
            return false;
        }
    }
    return true;
}

bool read_visual(const std::filesystem::path &path, VisualFile &out, std::string &error) {
    out = VisualFile{};
    std::span<const uint8_t> body;
    if (!read_file(path, "SKYV", out.bytes, body, error)) {
        return false;
    }
    Cursor in(body);
    char id[64];
    uint32_t vertices = 0;
    uint32_t triangles = 0;
    uint32_t pages = 0;
    if (!in.take(id, 64) || !in.take(out.cm_per_texel) || !in.take(vertices) || !in.take(triangles) ||
        !in.take(pages)) {
        error = "is cut short";
        return false;
    }
    out.name = path.stem().string();
    out.scan_id = id_text(id);
    if (vertices < 3 || triangles == 0 || pages == 0) {
        error = "holds nothing to draw";
        return false;
    }
    // Against what is left of the file before anything is allocated for them.
    static_assert(sizeof(VisualFile::Vertex) == 20 && sizeof(VisualFile::Triangle) == 16);
    if (static_cast<uint64_t>(vertices) * 20 + static_cast<uint64_t>(triangles) * 16 +
                static_cast<uint64_t>(pages) * 12 >
            in.left() ||
        pages > kMaxPages) {
        error = "does not hold the " + std::to_string(vertices) + " vertices, " + std::to_string(triangles) +
                " triangles and " + std::to_string(pages) + " pages it names";
        return false;
    }
    out.vertices.resize(vertices);
    out.triangles.resize(triangles);
    in.take(out.vertices.data(), vertices);
    in.take(out.triangles.data(), triangles);
    for (const VisualFile::Vertex &v : out.vertices) {
        if (!sane(v.north, kMaxCoordM) || !sane(v.east, kMaxCoordM) || !sane(v.down, kMaxHeightM) ||
            !sane(v.u, 2.0) || !sane(v.v, 2.0)) {
            error = "has a vertex out of range";
            return false;
        }
    }
    for (const VisualFile::Triangle &t : out.triangles) {
        if (t.a >= vertices || t.b >= vertices || t.c >= vertices || t.page >= pages) {
            error = "has a triangle that names a vertex or a page it does not hold";
            return false;
        }
    }
    for (uint32_t p = 0; p < pages; ++p) {
        VisualFile::Page page;
        uint32_t levels = 0;
        if (!in.take(page.width) || !in.take(page.height) || !in.take(levels) || page.width == 0 ||
            page.height == 0 || page.width > kMaxPageSide || page.height > kMaxPageSide || levels == 0 ||
            levels > kMaxLevels) {
            error = "has a page whose size makes no sense";
            return false;
        }
        for (uint32_t l = 0; l < levels; ++l) {
            uint32_t size = 0;
            std::span<const uint8_t> jpeg;
            if (!in.take(size) || size == 0 || !in.take(jpeg, size)) {
                error = "has a page that runs past its end";
                return false;
            }
            page.levels.push_back(jpeg);
        }
        out.pages.push_back(std::move(page));
    }
    if (in.left() != 0) {
        error = "has " + std::to_string(in.left()) + " bytes too many";
        return false;
    }
    return true;
}

std::vector<std::string> scan_stems(const std::filesystem::path &dir, const std::string &extension) {
    std::vector<std::string> out;
    std::error_code ec;
    for (std::filesystem::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
        if (it->path().extension() == extension && it->path().stem().string().starts_with("scan_")) {
            out.push_back(it->path().stem().string());
        }
    }
    std::sort(out.begin(), out.end()); // a directory lists in any order; the world must not depend on it
    return out;
}

// --- GroundGrid and GroundMap ---------------------------------------------------------------------

double GroundGrid::height(double north, double east) const {
    constexpr double kNone = std::numeric_limits<double>::quiet_NaN();
    const double r = (north - north0) / step;
    const double c = (east - east0) / step;
    if (!(r >= 0.0 && c >= 0.0 && r <= rows - 1 && c <= cols - 1)) {
        return kNone;
    }
    const auto row = std::min(static_cast<uint32_t>(r), rows - 2);
    const auto col = std::min(static_cast<uint32_t>(c), cols - 2);
    const double fr = r - row;
    const double fc = c - col;
    const auto sw = static_cast<double>(at(row, col));
    const auto ne = static_cast<double>(at(row + 1, col + 1));
    if (fc >= fr) {
        const auto se = static_cast<double>(at(row, col + 1));
        return sw + fc * (se - sw) + fr * (ne - se);
    }
    const auto nw = static_cast<double>(at(row + 1, col));
    return sw + fr * (nw - sw) + fc * (ne - nw);
}

std::shared_ptr<const GroundMap> GroundMap::load(const std::filesystem::path &dir) {
    std::vector<GroundGrid> grids;
    std::vector<std::string> names = scan_stems(dir, ".ground");
    // A tile of a scan that has no ground file is one that lost it.
    for (const char *other : {".jshape", ".visual"}) {
        const auto more = scan_stems(dir, other);
        names.insert(names.end(), more.begin(), more.end());
    }
    std::sort(names.begin(), names.end());
    names.erase(std::unique(names.begin(), names.end()), names.end());
    for (const std::string &name : names) {
        GroundGrid grid;
        std::string error;
        bool ok = false;
        try {
            ok = read_ground(dir / (name + ".ground"), grid, error);
        } catch (const std::exception &e) { // out of memory
            error = std::string("cannot be loaded: ") + e.what();
        }
        if (ok) {
            grids.push_back(std::move(grid));
        } else {
            std::fprintf(stderr, "skysim: scan ground %s.ground %s; the ground stays flat at z = 0 there\n",
                         name.c_str(), error.c_str());
        }
    }
    return grids.empty() ? nullptr : std::make_shared<const GroundMap>(std::move(grids));
}

bool GroundMap::under_path(const std::vector<Vec3> &waypoints_ned) const {
    static constexpr double kStepM = 2.0;
    for (size_t i = 0; i < waypoints_ned.size(); ++i) {
        const Vec3 &a = waypoints_ned[i];
        const Vec3 &b = waypoints_ned[std::min(i + 1, waypoints_ned.size() - 1)];
        const double leg[2] = {b[0] - a[0], b[1] - a[1]};
        for (const GroundGrid &g : grids_) {
            // The part of the leg inside the grid's rectangle, from t0 to t1; only that is walked.
            const double lo[2] = {g.north0, g.east0}, hi[2] = {g.north1(), g.east1()};
            double t0 = 0.0, t1 = 1.0;
            for (size_t k = 0; k < 2; ++k) {
                if (leg[k] != 0.0) {
                    const double in = (lo[k] - a[k]) / leg[k], out = (hi[k] - a[k]) / leg[k];
                    t0 = std::max(t0, std::min(in, out));
                    t1 = std::min(t1, std::max(in, out));
                } else if (a[k] < lo[k] || a[k] > hi[k]) {
                    t1 = -1.0;
                }
            }
            if (!(t0 <= t1)) {
                continue;
            }
            const double steps = std::ceil((t1 - t0) * std::hypot(leg[0], leg[1]) / kStepM);
            for (double k = 0.0; k <= steps; k += 1.0) {
                const double t = steps > 0.0 ? t0 + (t1 - t0) * k / steps : t0;
                if (covers(a[0] + leg[0] * t, a[1] + leg[1] * t)) {
                    return true;
                }
            }
        }
    }
    return false;
}

double GroundMap::height_but(double north, double east, size_t skip) const {
    for (size_t g = 0; g < grids_.size(); ++g) {
        if (g != skip) {
            const double h = grids_[g].height(north, east);
            if (!std::isnan(h)) {
                return h;
            }
        }
    }
    return std::numeric_limits<double>::quiet_NaN();
}

namespace {

// The corners of a cell's triangle, as (row, column) steps from its south-west one: half 0 is the
// south-east triangle, 1 the north-west one. Both wound to face up.
constexpr int kCorner[2][3][2] = {{{0, 0}, {0, 1}, {1, 1}}, {{0, 0}, {1, 1}, {1, 0}}};
// Across each triangle's edge k (from corner k to the next): the cell the other half is in, as steps.
constexpr int kAcross[2][3][2] = {{{-1, 0}, {0, 1}, {0, 0}}, {{0, 0}, {1, 0}, {0, -1}}};

bool has_heights(const GroundGrid &grid, int64_t row, int64_t col, int half) {
    if (row < 0 || col < 0 || row >= static_cast<int64_t>(grid.rows) - 1 ||
        col >= static_cast<int64_t>(grid.cols) - 1) {
        return false;
    }
    for (const auto &c : kCorner[half]) {
        if (std::isnan(grid.at(static_cast<uint32_t>(row + c[0]), static_cast<uint32_t>(col + c[1])))) {
            return false;
        }
    }
    return true;
}

// The middle of a cell's triangle (north, east).
std::array<double, 2> middle(const GroundGrid &grid, int64_t row, int64_t col, int half) {
    const double in_row = half == 0 ? 1.0 / 3.0 : 2.0 / 3.0;
    return {grid.north0 + (static_cast<double>(row) + in_row) * grid.step,
            grid.east0 + (static_cast<double>(col) + 1.0 - in_row) * grid.step};
}

} // namespace

bool GroundMap::solid(size_t g, int64_t row, int64_t col, int half) const {
    if (!has_heights(grids_[g], row, col, half)) {
        return false;
    }
    const auto m = middle(grids_[g], row, col, half);
    for (size_t k = 0; k < g; ++k) { // a grid before this one that reaches here has the ground
        if (!std::isnan(grids_[k].height(m[0], m[1]))) {
            return false;
        }
    }
    return true;
}

GroundMap::Mesh GroundMap::relief(size_t g) const {
    const GroundGrid &grid = grids_[g];
    Mesh out;
    out.vertices.reserve(grid.heights.size());
    for (uint32_t r = 0; r < grid.rows; ++r) {
        for (uint32_t c = 0; c < grid.cols; ++c) {
            const auto h = static_cast<double>(grid.at(r, c));
            out.vertices.push_back(
                {grid.north0 + r * grid.step, grid.east0 + c * grid.step, std::isnan(h) ? 0.0 : -h});
        }
    }
    for (int64_t r = 0; r + 1 < grid.rows; ++r) {
        for (int64_t c = 0; c + 1 < grid.cols; ++c) {
            for (int half = 0; half < 2; ++half) {
                if (solid(g, r, c, half)) {
                    std::array<uint32_t, 3> t{};
                    for (size_t k = 0; k < 3; ++k) {
                        t[k] = static_cast<uint32_t>((r + kCorner[half][k][0]) * grid.cols + c +
                                                     kCorner[half][k][1]);
                    }
                    out.triangles.push_back(t);
                }
            }
        }
    }
    return out;
}

GroundMap::Mesh GroundMap::skirt(size_t g) const {
    const GroundGrid &grid = grids_[g];
    Mesh out;
    const auto add = [&out](const Vec3 &a, const Vec3 &b, const Vec3 &c) {
        const auto i = static_cast<uint32_t>(out.vertices.size());
        out.vertices.insert(out.vertices.end(), {a, b, c});
        out.triangles.push_back({i, i + 1, i + 2});
    };
    for (int64_t r = 0; r + 1 < grid.rows; ++r) {
        for (int64_t c = 0; c + 1 < grid.cols; ++c) {
            for (int half = 0; half < 2; ++half) {
                if (!solid(g, r, c, half)) {
                    continue;
                }
                const auto m = middle(grid, r, c, half);
                for (int k = 0; k < 3; ++k) {
                    if (has_heights(grid, r + kAcross[half][k][0], c + kAcross[half][k][1], 1 - half)) {
                        continue;
                    }
                    const auto corner = [&](int i) -> Vec3 {
                        const auto row = static_cast<uint32_t>(r + kCorner[half][i][0]);
                        const auto col = static_cast<uint32_t>(c + kCorner[half][i][1]);
                        return {grid.north0 + row * grid.step, grid.east0 + col * grid.step,
                                -static_cast<double>(grid.at(row, col))};
                    };
                    const Vec3 p = corner(k);
                    const Vec3 q = corner((k + 1) % 3);
                    // Just across the edge: a neighbouring grid's ground goes on from here.
                    const double mid_n = (p[0] + q[0]) * 0.5;
                    const double mid_e = (p[1] + q[1]) * 0.5;
                    if (!std::isnan(
                            height_but(mid_n + (mid_n - m[0]) * 0.05, mid_e + (mid_e - m[1]) * 0.05, g))) {
                        continue;
                    }
                    // Along the edge the other way round than its triangle, down (or up) to z = 0: it
                    // faces away from the ground where that is above the plane, over it where it is below.
                    const Vec3 p0{p[0], p[1], 0.0};
                    const Vec3 q0{q[0], q[1], 0.0};
                    if (p[2] * q[2] < 0.0) { // the edge crosses the plane on its way
                        const double s = p[2] / (p[2] - q[2]);
                        const Vec3 x{p[0] + (q[0] - p[0]) * s, p[1] + (q[1] - p[1]) * s, 0.0};
                        add(x, p, p0);
                        add(q, x, q0);
                        continue;
                    }
                    if (p[2] != 0.0) {
                        add(q, p, p0);
                    }
                    if (q[2] != 0.0) {
                        add(q, p0, q0);
                    }
                }
            }
        }
    }
    return out;
}

GroundMap::Mesh GroundMap::flat(size_t g) const {
    const GroundGrid &grid = grids_[g];
    Mesh out;
    const auto corner = [&](int64_t row, int64_t col) -> Vec3 {
        return {grid.north0 + static_cast<double>(row) * grid.step,
                grid.east0 + static_cast<double>(col) * grid.step, 0.0};
    };
    // A half cell, or the same half of a run of `run` whole cells drawn out to one triangle.
    const auto add = [&](int64_t row, int64_t col, int half, int64_t run) {
        const auto i = static_cast<uint32_t>(out.vertices.size());
        for (const auto &c : kCorner[half]) {
            out.vertices.push_back(corner(row + c[0], col + c[1] * run));
        }
        out.triangles.push_back({i, i + 1, i + 2});
    };
    const auto open = [&](int64_t row, int64_t col, int half) {
        const auto m = middle(grid, row, col, half);
        return !covers(m[0], m[1]);
    };
    for (int64_t r = 0; r + 1 < grid.rows; ++r) {
        for (int64_t c = 0; c + 1 < grid.cols;) {
            int64_t run = 0;
            while (c + run + 1 < grid.cols && open(r, c + run, 0) && open(r, c + run, 1)) {
                ++run;
            }
            if (run > 0) {
                add(r, c, 0, run);
                add(r, c, 1, run);
                c += run;
                continue;
            }
            for (int half = 0; half < 2; ++half) {
                if (open(r, c, half)) {
                    add(r, c, half, 1);
                }
            }
            ++c;
        }
    }
    return out;
}

} // namespace skysim::core
