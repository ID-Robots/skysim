#pragma once
// A survey scan's runtime files (TASK-4134), format v1 (docs/SCAN_WORLD.md): the one reader both the
// physics (core/world.cpp) and the renderer (render/scan_layer.cpp) take them from, so what a drone
// lands on and what its camera shows come out of the same numbers.
//
//   scan_<id>_<i>_<j>.ground   the scanned ground: a grid of heights (GroundGrid)
//   scan_<id>_<i>_<j>.visual   what the camera shows: a mesh with photo textures (VisualFile)
//   scan_<id>_<i>_<j>.jshape   what stands on the ground, solid: a tile like any other
//
// Every size, index and count is checked before it is used, and the files carry a CRC-32: a file that
// is missing, cut short, damaged or of another version is refused with a reason, never half read.
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "core/frames.h"

namespace skysim::core {

// One tile's scanned ground: rows (northward) x cols (eastward) heights, `step` metres apart, in
// metres up from the plane z = 0; NaN where the scan has no ground. A cell is two triangles, split
// from its south-west to its north-east corner, and one of them is ground when its three heights are.
struct GroundGrid {
    std::string name; // the file's stem
    std::string scan_id;
    double north0{0.0};
    double east0{0.0};
    double step{1.0};
    uint32_t rows{0};
    uint32_t cols{0};
    std::vector<float> heights;

    double north1() const { return north0 + step * (rows - 1); }
    double east1() const { return east0 + step * (cols - 1); }
    float at(uint32_t row, uint32_t col) const { return heights[static_cast<size_t>(row) * cols + col]; }
    // The ground's height there; NaN where there is none.
    double height(double north, double east) const;
};

// A .visual file as it lies on disk, checked but with its pictures still JPEGs. u and v run 0..1 across
// a page, v from the top.
struct VisualFile {
    struct Vertex {
        float north, east, down, u, v;
    };
    struct Triangle {
        uint32_t a, b, c, page;
    };
    struct Page {
        uint32_t width{0};
        uint32_t height{0};
        std::vector<std::span<const uint8_t>> levels; // JPEGs, in `bytes`; each half the last
    };
    std::string name;
    std::string scan_id;
    float cm_per_texel{0.0F};
    std::vector<Vertex> vertices;
    std::vector<Triangle> triangles;
    std::vector<Page> pages;
    std::vector<uint8_t> bytes; // the whole file
};

// Reads one file. False, with `error` a few words on what is wrong, when it cannot be used.
bool read_ground(const std::filesystem::path &path, GroundGrid &out, std::string &error);
bool read_visual(const std::filesystem::path &path, VisualFile &out, std::string &error);

// The CRC-32 the files end in (zlib's: polynomial 0xEDB88320), of `size` bytes.
uint32_t crc32(const uint8_t *data, size_t size);

// The stems of `dir`'s files called scan_*<extension>, in name order.
std::vector<std::string> scan_stems(const std::filesystem::path &dir, const std::string &extension);

// Every .ground of a tiles directory: where the world's ground is the scan's instead of the plane
// z = 0. Where two grids hold a height for one place, the first by name has it.
class GroundMap {
  public:
    // Null when the directory holds no usable grid. Says on stderr which files it could not use, one
    // line each; the plane z = 0 stays there.
    static std::shared_ptr<const GroundMap> load(const std::filesystem::path &dir);
    explicit GroundMap(std::vector<GroundGrid> grids) : grids_(std::move(grids)) {}

    const std::vector<GroundGrid> &grids() const { return grids_; }
    // The scanned ground's height, metres above z = 0; NaN where the plane is the ground.
    double height(double north, double east) const { return height_but(north, east, grids_.size()); }
    bool covers(double north, double east) const { return !std::isnan(height(north, east)); }
    // Whether a path of straight legs passes over scanned ground anywhere, looked at every 2 m.
    bool under_path(const std::vector<Vec3> &waypoints_ned) const;

    // Triangles in NED, wound so they face up (relief, flat) or into the air (skirt).
    struct Mesh {
        std::vector<Vec3> vertices;
        std::vector<std::array<uint32_t, 3>> triangles;
    };
    // Grid g's scanned ground. Vertex row * cols + col is that sample of the grid, and a triangle's
    // first corner is its cell's south-west one.
    Mesh relief(size_t g) const;
    // The step between it and the plane z = 0 beside it, wherever its edge is not at that height: an
    // upright wall, so the ground has no slit a drone could fly into or a camera look through.
    Mesh skirt(size_t g) const;
    // The plane z = 0 inside the grid's rectangle, where no grid has a height.
    Mesh flat(size_t g) const;

  private:
    double height_but(double north, double east, size_t skip) const;
    // Whether the cell's triangle (0: south-east, 1: north-west) is ground of grid g's own.
    bool solid(size_t g, int64_t row, int64_t col, int half) const;

    std::vector<GroundGrid> grids_;
};

} // namespace skysim::core
