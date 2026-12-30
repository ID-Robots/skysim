#pragma once
// What a survey scan looks like (TASK-4134): its mesh in its own photo colours, as the pilot camera,
// the stills and survey_still draw it in place of the made-up ground and the made-up buildings.
// Read once from a tiles directory's scan_*.visual files (core/scan_files.h), read-only afterwards.
//
// The photos were taken in sunlight, so nothing here is lit: a pixel is the photo's colour, hazed.
//
// Parts of a scan with no usable picture are drawn from what is solid there, in the made-up colours of
// the rest of the world: the scanned ground (core::GroundMap) as ground, the tile's solid mesh as
// buildings (RasterScene). So are the upright steps where the scanned ground ends (GroundMap::skirt),
// and the scanned ground where the photo has none: in the holes the reconstruction left, which the
// ground grid closes, and under what stands on it.
#include "core/scan_files.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <set>
#include <string>
#include <vector>

namespace skysim::render {

// One page of photo, mip-mapped. The mip level a pixel reads is the one whose texels are its own size,
// blended with the next, so a far view averages the photo instead of picking texels out of it.
class PhotoPage {
  public:
    // Decodes a page's JPEGs. Null with `error` set when they are not the pictures the page names.
    static std::unique_ptr<const PhotoPage> decode(const core::VisualFile::Page &page, std::string &error);

    // A page of these pixels, three bytes each, row by row.
    static std::unique_ptr<const PhotoPage> of(int width, int height, const std::vector<uint8_t> &rgb);

    int width() const { return levels_[0].width; }
    int height() const { return levels_[0].height; }
    size_t bytes() const;

    // The photo's colour, 0..1, at (u, v) in 0..1 across the page (v from the top), for a pixel
    // 2^lod texels across.
    void sample(double u, double v, double lod, double out[3]) const;

  private:
    PhotoPage() = default;
    struct Free {
        void operator()(uint8_t *p) const;
    };
    struct Level {
        int width{0};
        int height{0};
        std::unique_ptr<uint8_t[], Free> rgb;
    };
    // At (u, v), in 1/16384 of a grey level.
    static void bilinear(const Level &level, double u, double v, int32_t out[3]);

    std::vector<Level> levels_;
};

class ScanLayer {
  public:
    static constexpr uint32_t kClusterTriangles = 128;
    // A cluster drawn in the made-up ground's colours instead of a photo.
    static constexpr int32_t kNoPage = -1;
    // What lies further above the scanned ground than this stands on it; the rest is the ground.
    static constexpr double kGroundToleranceM = 0.3;

    // A patch of neighbouring triangles on one page: what the renderer takes or leaves whole. Triangle
    // k of cluster c is number c * kClusterTriangles + k.
    struct Cluster {
        uint32_t first_vertex{0};
        uint32_t first_triangle{0};
        uint32_t vertices{0};
        uint32_t triangles{0};
        int32_t page{kNoPage};
        float centre[3]{}; // NED
        float radius{0.0F};
    };

    // Everything `tiles_dir` holds of a scan; null when it holds none of it. `ground` is the directory's
    // scanned ground (null: none). Says on stderr which pictures it could not use, one line each.
    static std::shared_ptr<const ScanLayer> load(const std::filesystem::path &tiles_dir,
                                                 std::shared_ptr<const core::GroundMap> ground);

    const std::vector<Cluster> &clusters() const { return clusters_; }
    // Per vertex: north, east, down.
    const std::vector<std::array<float, 3>> &positions() const { return positions_; }
    const std::vector<std::array<float, 2>> &uvs() const { return uvs_; }
    // Per triangle: its corners, counted from its cluster's first vertex.
    const std::vector<std::array<uint8_t, 3>> &corners() const { return corners_; }
    const PhotoPage &page(int32_t p) const { return *pages_[static_cast<size_t>(p)]; }

    const core::GroundMap *ground() const { return ground_.get(); }
    bool covers(double north, double east) const { return ground_ && ground_->covers(north, east); }

    // Whether the tile of this name is drawn from its photo, so that its solid mesh is not.
    bool photographed(const std::string &tile) const { return photographed_.count(tile) != 0; }
    size_t photographed_tiles() const { return photographed_.size(); }
    size_t triangle_count() const { return corners_.size(); }
    size_t photo_bytes() const;
    const std::set<std::string> &scan_ids() const { return scan_ids_; }

  private:
    void add_made_up(const core::GroundMap::Mesh &mesh);
    // Grid g's scanned ground where the photos, the first `photos` clusters, do not show it: on a small
    // page of its own, in the colours of the ground they show nearest to it.
    void add_unphotographed(size_t g, size_t photos);
    // Sorts a mesh's triangles into clusters. Triangle::page is relative to `first_page`, or kNoPage.
    void add_clusters(const std::vector<core::VisualFile::Vertex> &vertices,
                      std::vector<core::VisualFile::Triangle> triangles, int32_t first_page);

    std::vector<Cluster> clusters_;
    std::vector<std::array<float, 3>> positions_;
    std::vector<std::array<float, 2>> uvs_;
    std::vector<std::array<uint8_t, 3>> corners_;
    std::vector<std::unique_ptr<const PhotoPage>> pages_;
    std::shared_ptr<const core::GroundMap> ground_;
    std::set<std::string> photographed_;
    std::set<std::string> scan_ids_;
};

} // namespace skysim::render
