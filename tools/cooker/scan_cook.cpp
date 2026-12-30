// The whole cook of one scan: read the hand-over, clean the mesh, find its ground, write the
// three layers. See scan_cook.h.
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <numeric>
#include <unordered_map>
#include <utility>

#include "scan_cook.h"

namespace skysim::cooker {

namespace {

constexpr double kWeldM = 0.02;    // Draco rounds each primitive on its own grid, ODM's to under 1 cm
constexpr size_t kLoosePiece = 50; // triangles: anything smaller is reconstruction litter
constexpr double kLevelNz = 0.9;   // scan_tiles.py's LEVEL_NZ and GROUND_PERCENTILE
constexpr double kGroundShare = 0.2;
constexpr double kSolidErrorM = 0.15; // how far a source vertex may end up from the solid mesh

template <typename T> void read_into(std::ifstream &in, T *to, size_t count) {
    in.read(reinterpret_cast<char *>(to), static_cast<std::streamsize>(count * sizeof(T)));
}
template <typename T> T read_one(std::ifstream &in) {
    T value{};
    read_into(in, &value, 1);
    return value;
}

Scan read_scan(const std::filesystem::path &file) {
    std::ifstream in(file, std::ios::binary);
    char magic[4] = {}, id[64] = {};
    read_into(in, magic, 4);
    const auto version = read_one<uint32_t>(in);
    if (!in || std::memcmp(magic, "SKSW", 4) != 0 || version != 1) {
        throw ScanError(file.string() + " is not scan_world.py's hand-over");
    }
    Scan scan;
    scan.file = file;
    read_into(in, id, sizeof(id));
    scan.id.assign(id, strnlen(id, sizeof(id) - 1));
    scan.tile_size = read_one<double>(in);
    scan.texel_cm = read_one<double>(in);
    scan.ground_z = read_one<double>(in);
    const auto verts = read_one<uint32_t>(in), tris = read_one<uint32_t>(in), pages = read_one<uint32_t>(in);
    if (!in || !(scan.tile_size > 0.0) || !(scan.texel_cm > 0.0)) {
        throw ScanError(file.string() + ": bad header");
    }
    scan.corners.resize(verts);
    scan.uv.resize(verts);
    std::vector<std::array<uint32_t, 4>> faces(tris);
    read_into(in, scan.corners.data(), verts);
    read_into(in, scan.uv.data(), verts);
    read_into(in, faces.data(), tris);
    for (uint32_t p = 0; p < pages; ++p) {
        const auto size = read_one<uint64_t>(in);
        scan.pages.push_back({static_cast<uint64_t>(in.tellg()), size});
        in.seekg(static_cast<std::streamoff>(size), std::ios::cur);
    }
    if (!in) {
        throw ScanError(file.string() + " is cut short");
    }
    for (const auto &f : faces) {
        if (std::max({f[0], f[1], f[2]}) >= verts || f[3] >= pages) {
            throw ScanError(file.string() + ": a triangle points past the vertices or pages");
        }
        scan.corner_tris.push_back({f[0], f[1], f[2]});
        scan.page_of.push_back(f[3]);
    }
    return scan;
}

// One vertex for all corners within kWeldM of its first one, whatever primitive they are in.
void weld(Scan &scan) {
    const double cell = 4.0 * kWeldM;
    std::unordered_map<uint64_t, std::vector<uint32_t>> cells;
    const auto key = [](long long x, long long y, long long z) {
        return static_cast<uint64_t>(x) * 73856093u ^ static_cast<uint64_t>(y) * 19349663u ^
               static_cast<uint64_t>(z) * 83492791u;
    };
    const auto at = [cell](double v) { return static_cast<long long>(std::floor(v / cell)); };
    scan.weld.resize(scan.corners.size());
    for (size_t i = 0; i < scan.corners.size(); ++i) {
        const Vec3 &p = scan.corners[i];
        uint32_t found = UINT32_MAX;
        for (long long x = at(p.x - kWeldM); x <= at(p.x + kWeldM); ++x) {
            for (long long y = at(p.y - kWeldM); y <= at(p.y + kWeldM); ++y) {
                for (long long z = at(p.z - kWeldM); z <= at(p.z + kWeldM); ++z) {
                    const auto it = cells.find(key(x, y, z));
                    if (it == cells.end()) {
                        continue;
                    }
                    for (const uint32_t v : it->second) {
                        if (v < found && length(scan.mesh.verts[v] - p) <= kWeldM) {
                            found = v;
                        }
                    }
                }
            }
        }
        if (found == UINT32_MAX) {
            found = static_cast<uint32_t>(scan.mesh.verts.size());
            scan.mesh.verts.push_back(p);
            cells[key(at(p.x), at(p.y), at(p.z))].push_back(found);
        }
        scan.weld[i] = found;
    }
}

struct Cleaned {
    size_t source = 0, loose_pieces = 0, loose = 0;
    bool flipped = false;
};

// Welds, drops the loose pieces, turns an inside-out mesh over and puts the ground at z = 0.
Cleaned clean_scan(Scan &scan) {
    Cleaned out;
    out.source = scan.corner_tris.size();
    weld(scan);
    Sets sets(scan.mesh.verts.size());
    const auto welded = [&scan](const Tri &f) {
        return Tri{scan.weld[f[0]], scan.weld[f[1]], scan.weld[f[2]]};
    };
    const auto line = [](const Tri &f) { return f[0] == f[1] || f[1] == f[2] || f[0] == f[2]; };
    for (const Tri &f : scan.corner_tris) {
        const Tri w = welded(f);
        sets.join(w[0], w[1]);
        sets.join(w[0], w[2]);
    }
    std::map<uint32_t, size_t> pieces;
    for (const Tri &f : scan.corner_tris) {
        if (!line(welded(f))) {
            ++pieces[sets.find(welded(f)[0])];
        }
    }
    for (const auto &[root, count] : pieces) {
        if (count < kLoosePiece) {
            ++out.loose_pieces;
            out.loose += count;
        }
    }
    size_t kept = 0;
    for (size_t t = 0; t < scan.corner_tris.size(); ++t) {
        const Tri w = welded(scan.corner_tris[t]);
        if (line(w) || pieces[sets.find(w[0])] < kLoosePiece) {
            continue;
        }
        scan.corner_tris[kept] = scan.corner_tris[t];
        scan.page_of[kept++] = scan.page_of[t];
        scan.mesh.tris.push_back(w);
    }
    scan.corner_tris.resize(kept);
    scan.page_of.resize(kept);
    if (kept == 0) {
        throw ScanError("nothing left of the scan: no connected piece has " + std::to_string(kLoosePiece) +
                        " triangles");
    }

    std::vector<Vec3> &v = scan.mesh.verts;
    double lowest = HUGE_VAL;
    for (const Tri &f : scan.mesh.tris) {
        lowest = std::min({lowest, v[f[0]].z, v[f[1]].z, v[f[2]].z});
    }
    double volume = 0.0; // over a plane below the mesh; negative when its faces look down and in
    for (const Tri &f : scan.mesh.tris) {
        const Vec3 n = cross(v[f[1]] - v[f[0]], v[f[2]] - v[f[0]]);
        volume += n.z * ((v[f[0]].z + v[f[1]].z + v[f[2]].z) / 3.0 - lowest + 1.0);
    }
    out.flipped = volume < 0.0;
    if (out.flipped) {
        for (size_t t = 0; t < kept; ++t) {
            std::swap(scan.mesh.tris[t][1], scan.mesh.tris[t][2]);
            std::swap(scan.corner_tris[t][1], scan.corner_tris[t][2]);
        }
    }

    if (std::isnan(scan.ground_z)) {                  // scan_tiles.py's ground_level()
        std::vector<std::pair<double, double>> level; // height, area
        double total = 0.0;
        for (const Tri &f : scan.mesh.tris) {
            const Vec3 n = cross(v[f[1]] - v[f[0]], v[f[2]] - v[f[0]]);
            if (n.z > 0.0 && n.z >= kLevelNz * length(n)) {
                level.emplace_back((v[f[0]].z + v[f[1]].z + v[f[2]].z) / 3.0, n.z);
                total += n.z;
            }
        }
        if (level.empty()) {
            throw ScanError("no level, upward-facing surface to find the ground from: give --ground-z");
        }
        std::sort(level.begin(), level.end());
        double run = 0.0;
        for (const auto &[z, area] : level) {
            scan.ground_z = z;
            run += area;
            if (run >= kGroundShare * total) {
                break;
            }
        }
    }
    for (Vec3 &p : v) {
        p.z -= scan.ground_z;
    }
    return out;
}

void write_ground(const Scan &scan, const GroundGrid &grid, const TileKey &tile,
                  const std::filesystem::path &out_dir) {
    CrcFile out(out_dir / ("scan_" + tile_name(scan.id, tile) + ".ground"));
    out.bytes("SKYG", 4);
    out.put<uint32_t>(1);
    out.id(scan.id);
    out.put(tile[1] * scan.tile_size);
    out.put(tile[0] * scan.tile_size);
    out.put(static_cast<float>(grid.step));
    out.put(static_cast<uint32_t>(grid.per_tile + 1));
    out.put(static_cast<uint32_t>(grid.per_tile + 1));
    for (int r = 0; r <= grid.per_tile; ++r) {
        for (int c = 0; c <= grid.per_tile; ++c) {
            out.put(grid.at(tile[1] * grid.per_tile + r, tile[0] * grid.per_tile + c));
        }
    }
    out.finish();
}

void write_scans_json(const Scan &scan, const VisualStats &visual, const std::filesystem::path &out_dir) {
    double lo[3] = {HUGE_VAL, HUGE_VAL, HUGE_VAL}, hi[3] = {-HUGE_VAL, -HUGE_VAL, -HUGE_VAL};
    for (const Tri &f : scan.mesh.tris) {
        for (const uint32_t v : f) {
            const double ned[3] = {scan.mesh.verts[v].y, scan.mesh.verts[v].x, -scan.mesh.verts[v].z};
            for (int k = 0; k < 3; ++k) {
                lo[k] = std::min(lo[k], ned[k]);
                hi[k] = std::max(hi[k], ned[k]);
            }
        }
    }
    std::string names;
    for (const TileKey &tile : visual.tiles) {
        names += (names.empty() ? "\"" : ", \"") + tile_name(scan.id, tile) + "\"";
    }
    std::FILE *f = std::fopen((out_dir / "scans.json").c_str(), "w");
    if (f == nullptr) {
        throw ScanError("cannot write " + (out_dir / "scans.json").string());
    }
    std::fprintf(f,
                 "{\n  \"version\": 1,\n  \"scans\": [\n    {\n      \"id\": \"%s\",\n"
                 "      \"bounds_ned\": {\"min\": [%.3f, %.3f, %.3f], \"max\": [%.3f, %.3f, %.3f]},\n"
                 "      \"cm_per_texel\": %.3f,\n      \"tiles\": [%s]\n    }\n  ]\n}\n",
                 scan.id.c_str(), lo[0], lo[1], lo[2], hi[0], hi[1], hi[2], visual.cm_per_texel,
                 names.c_str());
    if (std::fclose(f) != 0) {
        throw ScanError("cannot write scans.json (disk full?)");
    }
}

} // namespace

Sets::Sets(size_t n) : parent(n) { std::iota(parent.begin(), parent.end(), 0u); }

uint32_t Sets::find(uint32_t i) {
    while (parent[i] != i) {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    return i;
}

void Sets::join(uint32_t a, uint32_t b) {
    a = find(a);
    b = find(b);
    parent[std::max(a, b)] = std::min(a, b);
}

TileKey tile_of(const Vec3 &a, const Vec3 &b, const Vec3 &c, double tile_size) {
    return {static_cast<int>(std::floor((a.x + b.x + c.x) / 3.0 / tile_size)),
            static_cast<int>(std::floor((a.y + b.y + c.y) / 3.0 / tile_size))};
}

std::string tile_name(const std::string &id, const TileKey &tile) {
    std::string name = id;
    for (const int n : tile) {
        name += (n < 0 ? "_m" : "_") + std::to_string(std::abs(n));
    }
    return name;
}

CrcFile::CrcFile(const std::filesystem::path &path) : path_(path), file_(std::fopen(path.c_str(), "wb")) {
    if (file_ == nullptr) {
        throw ScanError("cannot write " + path.string());
    }
}

CrcFile::~CrcFile() {
    if (file_ != nullptr) {
        std::fclose(file_);
    }
}

void CrcFile::bytes(const void *data, size_t size) {
    static const std::array<uint32_t, 256> table = [] {
        std::array<uint32_t, 256> t{};
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t c = i;
            for (int k = 0; k < 8; ++k) {
                c = (c & 1u) != 0 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            }
            t[i] = c;
        }
        return t;
    }();
    const auto *p = static_cast<const uint8_t *>(data);
    for (size_t i = 0; i < size; ++i) {
        crc_ = table[(crc_ ^ p[i]) & 0xFFu] ^ (crc_ >> 8);
    }
    if (std::fwrite(data, 1, size, file_) != size) {
        throw ScanError("cannot write " + path_.string() + " (disk full?)");
    }
}

void CrcFile::id(const std::string &text) {
    char field[64] = {};
    std::memcpy(field, text.data(), std::min(text.size(), sizeof(field) - 1));
    bytes(field, sizeof(field));
}

void CrcFile::finish() {
    put(~crc_);
    std::FILE *file = std::exchange(file_, nullptr);
    if (std::fclose(file) != 0) {
        throw ScanError("cannot write " + path_.string() + " (disk full?)");
    }
}

void cook_scan(const std::filesystem::path &work, const std::filesystem::path &out_dir,
               std::vector<CookedTile> *tiles) {
    Scan scan = read_scan(work);
    const Cleaned cleaned = clean_scan(scan);
    std::printf("scan %s: %zu triangles, %zu in %zu loose pieces dropped%s, ground at model z %.3f m\n",
                scan.id.c_str(), cleaned.source, cleaned.loose, cleaned.loose_pieces,
                cleaned.flipped ? ", turned right side out" : "", scan.ground_z);

    const GroundGrid grid = ground_grid(scan.mesh, scan.tile_size);
    const Mesh standing = solid_mesh(scan.mesh, grid);
    const Mesh solid = simplify(standing, kSolidErrorM);
    std::map<TileKey, Mesh> cut; // a triangle goes whole to the tile holding its centroid
    std::map<TileKey, std::unordered_map<uint32_t, uint32_t>> numbers;
    for (const Tri &f : solid.tris) {
        const TileKey tile = tile_of(solid.verts[f[0]], solid.verts[f[1]], solid.verts[f[2]], scan.tile_size);
        Mesh &part = cut[tile];
        Tri tri{};
        for (int k = 0; k < 3; ++k) {
            const auto [it, fresh] = numbers[tile].emplace(f[k], static_cast<uint32_t>(part.verts.size()));
            if (fresh) {
                part.verts.push_back(solid.verts[f[k]]);
            }
            tri[k] = it->second;
        }
        part.tris.push_back(tri);
    }
    for (const auto &[tile, part] : cut) {
        std::vector<std::array<double, 3>> verts;
        for (const Vec3 &p : part.verts) {
            verts.push_back({p.x, p.y, p.z});
        }
        CookedTile cooked{"scan_" + tile_name(scan.id, tile) + ".jshape", {}};
        std::string error;
        if (!terrain::cook_mesh_tile(verts, part.tris, out_dir / cooked.file, &cooked.result, &error)) {
            throw ScanError(cooked.file + ": " + error);
        }
        tiles->push_back(std::move(cooked));
    }
    std::printf("  solid mesh: %zu triangles stand above the ground, %zu after simplification, %zu tiles\n",
                standing.tris.size(), solid.tris.size(), cut.size());

    const VisualStats visual = write_visual(scan, out_dir);
    size_t known = 0;
    for (const TileKey &tile : visual.tiles) {
        write_ground(scan, grid, tile, out_dir);
    }
    for (const float h : grid.height) {
        known += std::isfinite(h);
    }
    std::printf("  ground grid: %zu samples %.2f m apart over %.0f m2\n", known, grid.step,
                static_cast<double>(known) * grid.step * grid.step);
    std::printf("  visual mesh: %zu triangles, %zu tiles\n", visual.triangles, visual.tiles.size());
    std::printf(
        "  texture: %.1f cm per texel, %.1f million texels on %zu pages, %.0f MB in memory with mip levels\n",
        visual.cm_per_texel, visual.texels / 1e6, visual.pages, visual.texture_bytes / 1e6);
    write_scans_json(scan, visual, out_dir);
}

} // namespace skysim::cooker
