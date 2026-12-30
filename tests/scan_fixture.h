#pragma once
// Small survey scans for the tests (TASK-4134), written byte by byte in format v1 (docs/SCAN_WORLD.md)
// rather than through anything of skysim's own: what the reader is held to is the format.
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <string>
#include <vector>

namespace scan_fixture {

using Bytes = std::vector<uint8_t>;

template <typename T> void put(Bytes &out, const T &v) {
    const auto *p = reinterpret_cast<const uint8_t *>(&v);
    out.insert(out.end(), p, p + sizeof(T));
}

inline void head(Bytes &out, const char *magic, uint32_t version, const std::string &id) {
    out.insert(out.end(), magic, magic + 4);
    put(out, version);
    for (size_t k = 0; k < 64; ++k) {
        out.push_back(k < id.size() ? static_cast<uint8_t>(id[k]) : 0);
    }
}

// The CRC-32 of everything before it, last.
inline Bytes seal(Bytes out) {
    uint32_t c = 0xFFFFFFFFU;
    for (const uint8_t b : out) {
        c ^= b;
        for (int k = 0; k < 8; ++k) {
            c = (c >> 1) ^ ((c & 1U) != 0U ? 0xEDB88320U : 0U);
        }
    }
    put(out, c ^ 0xFFFFFFFFU);
    return out;
}

inline void write(const std::filesystem::path &path, const Bytes &bytes) {
    std::ofstream f(path, std::ios::binary);
    f.write(reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
}

// A .ground: height(north, east) metres up at each sample, NaN where there is no ground.
inline Bytes ground(double north0, double east0, float step, uint32_t rows, uint32_t cols,
                    const std::function<double(double, double)> &height, uint32_t version = 1) {
    Bytes out;
    head(out, "SKYG", version, "test");
    put(out, north0);
    put(out, east0);
    put(out, step);
    put(out, rows);
    put(out, cols);
    for (uint32_t r = 0; r < rows; ++r) {
        for (uint32_t c = 0; c < cols; ++c) {
            put(out, static_cast<float>(height(north0 + r * static_cast<double>(step),
                                               east0 + c * static_cast<double>(step))));
        }
    }
    return seal(std::move(out));
}

struct Page {
    uint32_t width, height;
    std::vector<Bytes> levels; // JPEGs
};

struct Visual {
    std::vector<std::array<float, 5>> vertices; // north, east, down, u, v
    std::vector<std::array<uint32_t, 4>> triangles;
    std::vector<Page> pages;

    // A quad from corner a round to d; u, v of the four corners, on one page.
    void quad(const std::array<std::array<double, 3>, 4> &p, const std::array<std::array<double, 2>, 4> &uv,
              uint32_t page = 0) {
        const auto i = static_cast<uint32_t>(vertices.size());
        for (size_t k = 0; k < 4; ++k) {
            vertices.push_back({static_cast<float>(p[k][0]), static_cast<float>(p[k][1]),
                                static_cast<float>(p[k][2]), static_cast<float>(uv[k][0]),
                                static_cast<float>(uv[k][1])});
        }
        triangles.push_back({i, i + 1, i + 2, page});
        triangles.push_back({i, i + 2, i + 3, page});
    }

    Bytes bytes(uint32_t version = 1) const {
        Bytes out;
        head(out, "SKYV", version, "test");
        put(out, 5.0F);
        put(out, static_cast<uint32_t>(vertices.size()));
        put(out, static_cast<uint32_t>(triangles.size()));
        put(out, static_cast<uint32_t>(pages.size()));
        for (const auto &v : vertices) {
            put(out, v);
        }
        for (const auto &t : triangles) {
            put(out, t);
        }
        for (const Page &p : pages) {
            put(out, p.width);
            put(out, p.height);
            put(out, static_cast<uint32_t>(p.levels.size()));
            for (const Bytes &l : p.levels) {
                put(out, static_cast<uint32_t>(l.size()));
                out.insert(out.end(), l.begin(), l.end());
            }
        }
        return seal(std::move(out));
    }
};

// One made-up survey tile, 40 x 40 m (north 0..40, east -20..20): level ground 2 m above z = 0 in its
// east half and 3 m below it in the west one, a ramp between them (east -2..2), and on the high ground
// a block, north 30..36, east 4..16, its roof 10 m above z = 0. In the picture the ground is red where
// it is high, and blue (north of 20) or teal where it is low; the ramp is olive and the block yellow on
// every face. What is solid of the block is half a metre wider than its picture.
inline constexpr const char *kTile = "scan_test_0_0";
using Rgb = std::array<uint8_t, 3>;
inline constexpr Rgb kRed{190, 60, 50};
inline constexpr Rgb kBlue{50, 80, 190};
inline constexpr Rgb kTeal{40, 150, 140};
inline constexpr Rgb kOlive{120, 120, 40};
inline constexpr Rgb kYellow{220, 200, 60};
inline constexpr std::array<Rgb, 5> kColours{kRed, kBlue, kTeal, kOlive, kYellow};

inline double small_height(double, double east) {
    return east >= 2.0 ? 2.0 : (east <= -2.0 ? -3.0 : -0.5 + 1.25 * east);
}

inline Bytes small_ground() { return ground(0.0, -20.0, 1.0F, 41, 41, small_height); }

// The block as tile_cooker takes it: an OBJ, x east, y north, z up, reaching down into the ground.
inline void write_small_block(const std::filesystem::path &obj) {
    std::ofstream f(obj);
    for (const double z : {1.0, 10.0}) {
        f << "v 3.5 29.5 " << z << "\nv 16.5 29.5 " << z << "\nv 16.5 36.5 " << z << "\nv 3.5 36.5 " << z
          << "\n";
    }
    f << "f 1 2 6\nf 1 6 5\nf 2 3 7\nf 2 7 6\nf 3 4 8\nf 3 8 7\n"
      << "f 4 1 5\nf 4 5 8\nf 5 6 7\nf 5 7 8\nf 4 3 2\nf 4 2 1\n";
}

// Encodes width x height RGB pixels as a JPEG (render::encode_jpeg, which not every test links).
using Encode = std::function<Bytes(int width, int height, const Bytes &rgb)>;

// A page of colour swatches side by side, 32 x 32 texels each, and its mip levels.
inline Page swatches(const Encode &encode) {
    constexpr int kSide = 32;
    const int n = static_cast<int>(kColours.size());
    Page page{static_cast<uint32_t>(kSide * n), kSide, {}};
    for (int side = kSide; side >= 4; side /= 2) {
        Bytes rgb;
        for (int y = 0; y < side; ++y) {
            for (int x = 0; x < side * n; ++x) {
                const Rgb &c = kColours[static_cast<size_t>(x / side)];
                rgb.insert(rgb.end(), c.begin(), c.end());
            }
        }
        page.levels.push_back(encode(side * n, side, rgb));
    }
    return page;
}

// Two holes a reconstruction left in the picture, north 8..14: in the high ground, east 8..14, and in
// the low one, east -14..-8. The ground file knows the ground in them.
inline constexpr std::array<std::array<double, 4>, 2> kHoles{{{8, 14, 8, 14}, {8, 14, -14, -8}}};

inline Visual small_visual(const Encode &encode, bool holed = false) {
    Visual v;
    v.pages.push_back(swatches(encode));
    // A quad all of one colour: the middle of its swatch.
    const auto patch = [&v](const std::array<std::array<double, 3>, 4> &p, size_t colour) {
        const double n = static_cast<double>(kColours.size());
        const double u0 = (static_cast<double>(colour) + 0.3) / n;
        const double u1 = (static_cast<double>(colour) + 0.7) / n;
        v.quad(p, {{{u0, 0.3}, {u1, 0.3}, {u1, 0.7}, {u0, 0.7}}});
    };
    // Level ground, in four strips round a hole when there is one.
    const auto level = [&](double n0, double n1, double e0, double e1, double down, size_t hole,
                           size_t colour) {
        const auto strip = [&](double a, double b, double c, double d) {
            patch({{{a, c, down}, {a, d, down}, {b, d, down}, {b, c, down}}}, colour);
        };
        if (!holed) {
            strip(n0, n1, e0, e1);
            return;
        }
        const auto &[h0, h1, g0, g1] = kHoles[hole];
        strip(n0, h0, e0, e1);
        strip(h1, n1, e0, e1);
        strip(h0, h1, e0, g0);
        strip(h0, h1, g1, e1);
    };
    level(0, 40, 2, 20, -2, 0, 0);
    patch({{{20, -20, 3}, {20, -2, 3}, {40, -2, 3}, {40, -20, 3}}}, 1);
    level(0, 20, -20, -2, 3, 1, 2);
    patch({{{0, -2, 3}, {0, 2, -2}, {40, 2, -2}, {40, -2, 3}}}, 3);
    patch({{{30, 4, -10}, {30, 16, -10}, {36, 16, -10}, {36, 4, -10}}}, 4);
    patch({{{30, 4, -2}, {30, 16, -2}, {30, 16, -10}, {30, 4, -10}}}, 4);
    patch({{{36, 16, -2}, {36, 4, -2}, {36, 4, -10}, {36, 16, -10}}}, 4);
    patch({{{36, 4, -2}, {30, 4, -2}, {30, 4, -10}, {36, 4, -10}}}, 4);
    patch({{{30, 16, -2}, {36, 16, -2}, {36, 16, -10}, {30, 16, -10}}}, 4);
    return v;
}

} // namespace scan_fixture
