#include "render/resize.h"

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <vector>

#if defined(__SSE2__)
#include <emmintrin.h>
#endif

namespace skysim::render {
namespace {

// Where one destination column or row reads from: two source indices and the weight of the
// second, in 1/256 steps (so a pixel is an 8-bit value times two 1/256 weights, exact in 32 bits).
struct Tap {
    int a;
    int b;
    uint32_t w;
};

std::vector<Tap> taps(int src, int dst) {
    std::vector<Tap> out(static_cast<size_t>(dst));
    const double scale = static_cast<double>(src) / static_cast<double>(dst);
    for (int i = 0; i < dst; ++i) {
        const double x = std::clamp((i + 0.5) * scale - 0.5, 0.0, static_cast<double>(src - 1));
        const int a = std::min(static_cast<int>(x), src - 1);
        const int b = std::min(a + 1, src - 1);
        out[static_cast<size_t>(i)] = {a, b, static_cast<uint32_t>((x - a) * 256.0 + 0.5)};
    }
    return out;
}

// (top * (256 - w) + bottom * w + 32768) >> 16 for each of n values: a new row from two stretched ones.
void blend_rows(const uint16_t *top, const uint16_t *bottom, uint32_t w, size_t n, uint8_t *out) {
    size_t i = 0;
#if defined(__SSE2__)
    // Sixteen values at a time: 16 x 16 bit products put together from their halves, 32-bit sums.
    const __m128i wt = _mm_set1_epi16(static_cast<int16_t>(256 - w));
    const __m128i wb = _mm_set1_epi16(static_cast<int16_t>(w));
    const __m128i half = _mm_set1_epi32(32768);
    const auto eight = [&](size_t k) {
        const __m128i t = _mm_loadu_si128(reinterpret_cast<const __m128i *>(top + k));
        const __m128i b = _mm_loadu_si128(reinterpret_cast<const __m128i *>(bottom + k));
        const __m128i tl = _mm_mullo_epi16(t, wt), th = _mm_mulhi_epu16(t, wt);
        const __m128i bl = _mm_mullo_epi16(b, wb), bh = _mm_mulhi_epu16(b, wb);
        const __m128i lo = _mm_add_epi32(_mm_unpacklo_epi16(tl, th), _mm_unpacklo_epi16(bl, bh));
        const __m128i hi = _mm_add_epi32(_mm_unpackhi_epi16(tl, th), _mm_unpackhi_epi16(bl, bh));
        return _mm_packs_epi32(_mm_srli_epi32(_mm_add_epi32(lo, half), 16),
                               _mm_srli_epi32(_mm_add_epi32(hi, half), 16));
    };
    for (; i + 16 <= n; i += 16) {
        _mm_storeu_si128(reinterpret_cast<__m128i *>(out + i), _mm_packus_epi16(eight(i), eight(i + 8)));
    }
#endif
    for (; i < n; ++i) {
        out[i] = static_cast<uint8_t>((top[i] * (256 - w) + bottom[i] * w + 32768) >> 16);
    }
}

} // namespace

Image resize_bilinear(const Image &src, int width, int height, core::ThreadPool *pool) {
    Image out;
    if (src.empty() || src.width <= 0 || src.height <= 0 || width <= 0 || height <= 0) {
        return out;
    }
    out.width = width;
    out.height = height;
    out.rgb.resize(static_cast<size_t>(width) * static_cast<size_t>(height) * 3);
    const std::vector<Tap> cols = taps(src.width, width);
    const std::vector<Tap> rows = taps(src.height, height);
    const size_t stride = static_cast<size_t>(src.width) * 3;
    // One axis after the other: a source row is stretched to the new width once (its pixels' blends
    // in 1/256 steps, at most 255 * 256: exact in 16 bits), and each new row blends two stretched
    // ones. The same integer sum per pixel as four products of both weights, with the row's half of
    // the work shared by every new row that reads it.
    const size_t values = static_cast<size_t>(width) * 3;
    const auto stretch = [&](int row, uint16_t *to) {
        const uint8_t *from = src.rgb.data() + static_cast<size_t>(row) * stride;
        for (const Tap &c : cols) {
            const uint8_t *a = from + static_cast<size_t>(c.a) * 3;
            const uint8_t *b = from + static_cast<size_t>(c.b) * 3;
            const uint32_t wb = c.w;
            const uint32_t wa = 256 - wb;
            to[0] = static_cast<uint16_t>(wa * a[0] + wb * b[0]);
            to[1] = static_cast<uint16_t>(wa * a[1] + wb * b[1]);
            to[2] = static_cast<uint16_t>(wa * a[2] + wb * b[2]);
            to += 3;
        }
    };
    const auto do_rows = [&](int y0, int y1) {
        // The two stretched rows held, and which source rows they are.
        std::vector<uint16_t> held[2] = {std::vector<uint16_t>(values), std::vector<uint16_t>(values)};
        int held_row[2] = {-1, -1};
        const auto row = [&](int want, int keep) {
            int slot = held_row[0] == want ? 0 : 1;
            if (held_row[slot] != want) {
                slot = held_row[0] == keep ? 1 : 0;
                stretch(want, held[slot].data());
                held_row[slot] = want;
            }
            return held[slot].data();
        };
        for (int y = y0; y < y1; ++y) {
            const Tap &r = rows[static_cast<size_t>(y)];
            const uint16_t *top = row(r.a, r.b);
            const uint16_t *bottom = row(r.b, r.a);
            blend_rows(top, bottom, r.w, values, out.rgb.data() + static_cast<size_t>(y) * values);
        }
    };
    if (pool == nullptr) {
        do_rows(0, height);
        return out;
    }
    // Rows in blocks of 16, taken as threads come free.
    constexpr int kBlock = 16;
    const int blocks = (height + kBlock - 1) / kBlock;
    std::atomic<int> next{0};
    pool->parallel_for(pool->size() + 1, [&](size_t, size_t) {
        for (int b = next.fetch_add(1, std::memory_order_relaxed); b < blocks;
             b = next.fetch_add(1, std::memory_order_relaxed)) {
            do_rows(b * kBlock, std::min(height, (b + 1) * kBlock));
        }
    });
    return out;
}

} // namespace skysim::render
