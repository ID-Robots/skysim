#pragma once
// A survey scan in one frame (TASK-4134): its triangles onto the screen, into the depth buffer beside
// the rest of the scene's, and the photo colour of the pixels they win. Rasterizer::render drives it.
//
// A scan has a few hundred thousand triangles where a town has a few hundred, so it is taken a cluster
// at a time (ScanLayer::Cluster), over the pool, and each triangle is handed only to the bands of rows
// it reaches. The picture is the same whatever the thread count: which triangle wins a pixel depends on
// their depths and numbers alone.
#include "core/thread_pool.h"
#include "core/world.h"
#include "render/camera.h"
#include "render/raster.h"
#include "render/scan_layer.h"

#include <array>
#include <cstdint>
#include <vector>

namespace skysim::render {

// Whether any of a ball can be in the camera's picture: within its range and its field of view.
bool in_shot(const Camera &camera, const core::Vec3 &centre_ned, double radius_m);

class ScanView {
  public:
    // Filled into the ids of a pixel that shows scanned ground in made-up colours: its place is its
    // depth's. (Photo pixels hold first_id + the triangle's number.)
    static constexpr int32_t kMadeUpGround = -5;
    // Of a pixel that shows another vehicle: this less 6 * the vehicle's number + the face of its box.
    static constexpr int32_t kVehicle = -6;

    // `first_id` is the id of the scan's triangle 0: past every one of the scene's. `clear` are the
    // docks' clearings: what stands on the ground there is not drawn. `vehicles` (null: none) are drawn
    // with the scan. Everything given must outlive the view. bands: how many bands of rows the frame is
    // filled in, band b being rows height * b / bands up to height * (b + 1) / bands.
    ScanView(const ScanLayer &scan, const Camera &camera, const std::vector<core::ClearSquare> &clear,
             int32_t first_id, int bands, const std::vector<VehicleBox> *vehicles = nullptr);

    // Picks what is in shot and projects it: over the pool, once, before any fill().
    void project(core::ThreadPool *pool, bool caller_runs);

    // Band b's triangles into its buffers (rows y0 up to y1), after or before the scene's; then
    // settle(), once both are in: where the plane z = 0 lies in front of what won a pixel, and is the
    // ground there, the pixel is the plane's (kSurfaceGround).
    void fill(int b, int y0, int y1, std::vector<float> &depth, std::vector<int32_t> &ids) const;
    void settle(int y0, int y1, std::vector<float> &depth, std::vector<int32_t> &ids) const;

    // Whether a pixel's id is of what is filled here, whether it shows the photo, and whether a vehicle.
    bool shows(int32_t id) const { return id >= first_id_ || id <= kMadeUpGround; }
    bool photo(int32_t id) const { return id >= first_id_; }
    bool vehicle(int32_t id) const { return id <= kVehicle; }
    // A vehicle's pixel before the haze: plain and sunlit, as Renderer draws what has no look of its own.
    void vehicle_colour(int32_t id, double out[3]) const;

    // Colours one band's photo pixels; it remembers the triangles it met last. One per band.
    class Shader {
      public:
        explicit Shader(const ScanView &view) : view_(view) {}
        // The photo's colour where the ray fwd + right * cx + down * cy meets triangle `id`.
        void colour(int32_t id, double cx, double cy, double out[3]);

      private:
        // Of a triangle's plane, for the ray r (camera axes): u = r.u / r.n and v likewise.
        struct Plane {
            int32_t id{-1};
            const PhotoPage *page{nullptr};
            double n[3], u[3], v[3];
            double lo[2], hi[2]; // the triangle's own part of the page
            double texels;       // a pixel's width in texels, squared, is this / |r.n|^3
        };
        const Plane &plane(int32_t id);
        const ScanView &view_;
        std::array<Plane, 64> memo_{};
    };

  private:
    struct Triangle {
        float x[3];
        float y[3];
        float inv_z[3];
        int32_t id;
        bool cut; // reaches into a clearing: what stands on the dock is left out, pixel by pixel
    };
    struct CamVertex {
        double x, y, z; // right, down, forward
    };
    // What one worker projected, and which of it reaches each band.
    struct Share {
        std::vector<Triangle> triangles;
        std::vector<std::vector<uint32_t>> by_band;
    };

    void project_vehicle(size_t number, Share &out) const;
    void project_cluster(const ScanLayer::Cluster &c, uint32_t number, Share &out) const;
    void project_triangle(const CamVertex (&v)[3], int32_t id, bool cut, Share &out) const;
    void emit(const CamVertex *v, int32_t id, bool cut, Share &out) const;
    bool stands_on_a_dock(double cx, double cy, double z) const;
    CamVertex to_camera(double north, double east, double down) const;

    const ScanLayer &scan_;
    const Camera &camera_;
    const std::vector<core::ClearSquare> &clear_;
    const std::vector<VehicleBox> *vehicles_;
    int32_t first_id_;
    int width_;
    int height_;
    int bands_;
    double focal_;
    std::vector<uint16_t> band_of_row_;
    std::vector<Share> shares_;
};

} // namespace skysim::render
