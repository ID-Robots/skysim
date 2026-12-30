#pragma once
// A textured survey scan -> its solid tiles, ground grids and visual tiles (TASK-4134): the C++
// half of tools/cooker/scan_world.py, run as `tile_cooker OUT --scan WORK`. The formats written,
// and what each step promises, are in docs/SCAN_WORLD.md.
//
// WORK is scan_world.py's hand-over, little-endian: 'SKSW', u32 version 1, char id[64], f64
// tile_size_m, f64 texel_cm, f64 ground_z (NaN: find it), u32 vertices, u32 triangles, u32 pages;
// per vertex f64 east, north, z (the model's own height); per vertex f32 u, v (v from the top);
// per triangle u32 a, b, c, page; per page u64 byte count and the JPEG or PNG as it was.
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

#include "terrain/cook.h"

namespace skysim::cooker {

// ENU metres about the anchor; z up from the scan's ground once clean_scan() has run.
struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;
};
inline Vec3 operator+(const Vec3 &a, const Vec3 &b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(const Vec3 &a, const Vec3 &b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(const Vec3 &a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double dot(const Vec3 &a, const Vec3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(const Vec3 &a, const Vec3 &b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double length(const Vec3 &a) { return std::sqrt(dot(a, a)); }

using Tri = std::array<uint32_t, 3>;

struct Mesh {
    std::vector<Vec3> verts;
    std::vector<Tri> tris;
};

struct ScanError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// The hand-over file. The pages stay on disk, to be decoded one at a time.
struct Scan {
    std::filesystem::path file;
    std::string id;
    double tile_size = 250.0;
    double texel_cm = 5.0;
    double ground_z = NAN;

    std::vector<Vec3> corners;                  // as read: one per vertex of a primitive ...
    std::vector<std::array<float, 2>> uv;       // ... with its place on its page
    std::vector<uint32_t> weld;                 // corner -> vertex of `mesh`
    std::vector<Tri> corner_tris;               // the kept triangles by corner ...
    std::vector<uint32_t> page_of;              // ... and the page each one is on
    std::vector<std::array<uint64_t, 2>> pages; // offset and byte count in `file`

    Mesh mesh; // the kept triangles, welded; mesh.tris[t] is corner_tris[t]
};

// The ground on a grid of nodes `step` apart, node (r, c) at north r*step, east c*step.
struct GroundGrid {
    double step = 0.5;
    int per_tile = 500; // steps in a tile's side
    int row0 = 0, col0 = 0, rows = 0, cols = 0;
    std::vector<float> height; // NaN: no scanned ground

    float at(int r, int c) const {
        const int i = r - row0, j = c - col0;
        return i < 0 || j < 0 || i >= rows || j >= cols
                   ? NAN
                   : height[static_cast<size_t>(i) * static_cast<size_t>(cols) + static_cast<size_t>(j)];
    }
    // The ground under a point; at the scan's rim, that of the nearest samples that have one.
    double under(double east, double north) const;
};

using TileKey = std::array<int, 2>; // column eastward, row northward

struct VisualStats {
    size_t triangles = 0;
    size_t pages = 0;
    double texels = 0.0;        // of level 0
    double texture_bytes = 0.0; // 8-bit RGB with every level
    double cm_per_texel = 0.0;
    std::vector<TileKey> tiles;
};

// Joins sets of indices; the root is always the lowest index, so results do not depend on order.
struct Sets {
    std::vector<uint32_t> parent;
    explicit Sets(size_t n);
    uint32_t find(uint32_t i);
    void join(uint32_t a, uint32_t b);
};

TileKey tile_of(const Vec3 &a, const Vec3 &b, const Vec3 &c, double tile_size);
std::string tile_name(const std::string &id, const TileKey &tile); // <id>_<i>_<j>

GroundGrid ground_grid(const Mesh &mesh, double tile_size);
Mesh solid_mesh(const Mesh &mesh, const GroundGrid &ground); // what stands above the ground
Mesh simplify(const Mesh &mesh, double max_error);           // see scan_solid.cpp
VisualStats write_visual(const Scan &scan, const std::filesystem::path &out_dir);

// One entry of index.json.
struct CookedTile {
    std::string file;
    terrain::CookResult result;
};

// The whole cook of one hand-over file; appends the scan's solid tiles to *tiles. Throws ScanError.
void cook_scan(const std::filesystem::path &work, const std::filesystem::path &out_dir,
               std::vector<CookedTile> *tiles);

// A file with a CRC-32 of everything written so far at its end.
class CrcFile {
  public:
    explicit CrcFile(const std::filesystem::path &path);
    ~CrcFile();
    CrcFile(const CrcFile &) = delete;
    CrcFile &operator=(const CrcFile &) = delete;

    void bytes(const void *data, size_t size);
    template <typename T> void put(T value) { bytes(&value, sizeof(value)); }
    void id(const std::string &text); // char[64], zero-filled
    void finish();                    // the CRC, then close

  private:
    std::filesystem::path path_;
    std::FILE *file_ = nullptr;
    uint32_t crc_ = 0xFFFFFFFFu;
};

} // namespace skysim::cooker
