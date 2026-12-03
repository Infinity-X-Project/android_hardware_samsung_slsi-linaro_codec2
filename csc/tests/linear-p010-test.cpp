/* SPDX-License-Identifier: Apache-2.0 */
#include "../LinearP010.h"
#include <cassert>
#include <algorithm>
#include <array>
using namespace exynos_csc;
int main() {
    P010Layout m = {{{0, 12, 4, 0}, {0, 12, 2, 1}}, {48, 24}, 2};
    P010Layout s = {{{0, 16, 4, 0}, {80, 16, 2, 0}}, {112, 0}, 1};
    std::array<uint8_t,48> y{}; std::array<uint8_t,24> uv{};
    std::array<uint8_t,112> dst{};
    for (size_t i = 0; i < y.size(); ++i) y[i] = static_cast<uint8_t>(i + 1);
    for (size_t i = 0; i < uv.size(); ++i) uv[i] = static_cast<uint8_t>(i + 101);
    dst.fill(0xCC);
    const uint8_t *in[2] = {y.data(), uv.data()}; uint8_t *out[2] = {dst.data(), nullptr};
    assert(copyP010(m,s,in,out,4,4));
    for (size_t i = 0; i < 4; ++i) {
        assert(std::equal(y.begin()+i*12,y.begin()+i*12+8,dst.begin()+i*16));
        for (size_t j=8;j<16;++j) assert(dst[i*16+j]==0xCC);
    }
    for (size_t i=0;i<2;++i) assert(std::equal(uv.begin()+i*12,uv.begin()+i*12+8,dst.begin()+80+i*16));
    for (size_t i=64;i<80;++i) assert(dst[i]==0xCC);
    std::array<uint8_t,48> y2{}; std::array<uint8_t,24> uv2{};
    const uint8_t *reverseIn[2] = {dst.data(),nullptr}; uint8_t *reverseOut[2]={y2.data(),uv2.data()};
    assert(copyP010(s,m,reverseIn,reverseOut,4,4));
    for(size_t i=0;i<4;++i) assert(std::equal(y.begin()+i*12,y.begin()+i*12+8,y2.begin()+i*12));
    for(size_t i=0;i<2;++i) assert(std::equal(uv.begin()+i*12,uv.begin()+i*12+8,uv2.begin()+i*12));
    const auto before=dst;
    auto bad=s; bad.planes[1].offset=48; assert(!copyP010(m,bad,in,out,4,4));
    bad=s; bad.lengths[0]=111; assert(!copyP010(m,bad,in,out,4,4));
    bad=s; bad.planes[0].rows=SIZE_MAX; assert(!copyP010(m,bad,in,out,4,4));
    bad=s; bad.planes[1].fd=1; assert(!copyP010(m,bad,in,out,4,4));
    bad=s; bad.planes[0].stride=0; assert(!copyP010(m,bad,in,out,4,4));
    assert(!copyP010(m,s,in,out,3,4)); assert(!copyP010(m,s,in,out,4,3));
    assert(!copyP010(m,s,in,out,SIZE_MAX-1,4)); assert(dst==before);
}
