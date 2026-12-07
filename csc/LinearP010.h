/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>

namespace exynos_csc {

struct P010Plane {
    size_t offset, stride, rows, fd;
};

struct P010Layout {
    P010Plane planes[2];
    size_t lengths[2];
    size_t count;
};

// Validate both plane extents before copying either plane. All dimensions
// describe 16-bit words, including interleaved U/V chroma words.
static inline bool validateP010(const P010Layout &l, size_t width, size_t height) {
    if (!width || !height || (width & 1) || (height & 1) ||
        width > SIZE_MAX / 2 || (l.count != 1 && l.count != 2))
        return false;
    const size_t bytes = width * 2;
    size_t end[2] = {};
    for (size_t i = 0; i < 2; ++i) {
        const auto &p = l.planes[i];
        if (p.fd != (l.count == 1 ? 0 : i) || (p.offset & 1) || (p.stride & 1) ||
            p.stride < bytes || p.rows < (i == 0 ? height : height / 2) ||
            p.rows > (SIZE_MAX - p.offset) / p.stride)
            return false;
        end[i] = p.offset + p.rows * p.stride;
        if (end[i] > l.lengths[p.fd])
            return false;
    }
    return l.count == 2 || end[0] <= l.planes[1].offset;
}

// Caller guarantees distinct backing allocations and exclusive CPU access.
// Padding is not copied, so a wider destination stride is handled correctly.
static inline bool copyP010(const P010Layout &src, const P010Layout &dst,
                           const uint8_t *const (&in)[2], uint8_t *const (&out)[2],
                           size_t width, size_t height) {
    if (!validateP010(src, width, height) || !validateP010(dst, width, height))
        return false;
    for (size_t i = 0; i < src.count; ++i)
        if (!in[i])
            return false;
    for (size_t i = 0; i < dst.count; ++i)
        if (!out[i])
            return false;
    for (size_t i = 0; i < 2; ++i) {
        const auto &s = src.planes[i];
        const auto &d = dst.planes[i];
        const size_t rows = i == 0 ? height : height / 2;
        for (size_t y = 0; y < rows; ++y)
            memcpy(out[d.fd] + d.offset + y * d.stride,
                   in[s.fd] + s.offset + y * s.stride, width * 2);
    }
    return true;
}

}  // namespace exynos_csc
