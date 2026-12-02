#include "hikrobot/fast_debayer.hpp"

#ifdef __aarch64__
#include <arm_neon.h>
#endif

namespace fast_debayer {
namespace {

inline int clampIndex(int value, int lo, int hi) {
    return value < lo ? lo : (value > hi ? hi : value);
}

// 单像素参考公式（边界 clamp），标量与 NEON 路径共享，保证逐字节一致。
inline void scalarPixel(const std::uint8_t *bayer, int width, int height, int x, int y,
                        std::uint8_t *out) {
    const std::uint8_t *row = bayer + y * width;
    const std::uint8_t *up = bayer + clampIndex(y - 1, 0, height - 1) * width;
    const std::uint8_t *down = bayer + clampIndex(y + 1, 0, height - 1) * width;
    const bool even_x = (x & 1) == 0;
    const bool even_y = (y & 1) == 0;
    const std::uint8_t l = row[clampIndex(x - 1, 0, width - 1)];
    const std::uint8_t r = row[clampIndex(x + 1, 0, width - 1)];
    const std::uint8_t u = up[x];
    const std::uint8_t d = down[x];
    const std::uint8_t ul = up[clampIndex(x - 1, 0, width - 1)];
    const std::uint8_t ur = up[clampIndex(x + 1, 0, width - 1)];
    const std::uint8_t dl = down[clampIndex(x - 1, 0, width - 1)];
    const std::uint8_t dr = down[clampIndex(x + 1, 0, width - 1)];
    std::uint8_t red, green, blue;
    if (even_y && even_x) { // R 位置：R=raw，G/B 插值
        red = row[x];
        green = static_cast<std::uint8_t>((u + d + l + r + 2) >> 2);
        blue = static_cast<std::uint8_t>((ul + ur + dl + dr + 2) >> 2);
    } else if (even_y) { // 偶行奇列 = G：G=raw
        red = static_cast<std::uint8_t>((l + r + 1) >> 1);
        green = row[x];
        blue = static_cast<std::uint8_t>((u + d + 1) >> 1);
    } else if (even_x) { // 奇行偶列 = G：G=raw
        red = static_cast<std::uint8_t>((u + d + 1) >> 1);
        green = row[x];
        blue = static_cast<std::uint8_t>((l + r + 1) >> 1);
    } else { // B 位置：B=raw，R/G 插值
        red = static_cast<std::uint8_t>((ul + ur + dl + dr + 2) >> 2);
        green = static_cast<std::uint8_t>((u + d + l + r + 2) >> 2);
        blue = row[x];
    }
    out[0] = blue;
    out[1] = green;
    out[2] = red;
}

void scalarBayerRG8ToBGR8Impl(const std::uint8_t *bayer, int width, int height,
                              std::uint8_t *bgr) {
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            scalarPixel(bayer, width, height, x, y, bgr + 3 * (y * width + x));
        }
    }
}

#ifdef __aarch64__

inline uint8x16_t interp2(uint8x16_t a, uint8x16_t b) {
    // (a + b + 1) >> 1，逐 lane
    uint16x8_t lo = vaddl_u8(vget_low_u8(a), vget_low_u8(b));
    uint16x8_t hi = vaddl_u8(vget_high_u8(a), vget_high_u8(b));
    const uint16x8_t one = vdupq_n_u16(1);
    lo = vaddq_u16(lo, one);
    hi = vaddq_u16(hi, one);
    return vcombine_u8(vshrn_n_u16(lo, 1), vshrn_n_u16(hi, 1));
}

inline uint8x16_t interp4(uint8x16_t a, uint8x16_t b, uint8x16_t c, uint8x16_t d) {
    // (a + b + c + d + 2) >> 2，逐 lane
    uint16x8_t lo = vaddl_u8(vget_low_u8(a), vget_low_u8(b));
    uint16x8_t hi = vaddl_u8(vget_high_u8(a), vget_high_u8(b));
    lo = vaddw_u8(lo, vget_low_u8(c));
    hi = vaddw_u8(hi, vget_high_u8(c));
    lo = vaddw_u8(lo, vget_low_u8(d));
    hi = vaddw_u8(hi, vget_high_u8(d));
    const uint16x8_t two = vdupq_n_u16(2);
    lo = vaddq_u16(lo, two);
    hi = vaddq_u16(hi, two);
    return vcombine_u8(vshrn_n_u16(lo, 2), vshrn_n_u16(hi, 2));
}

// 16 字节掩码：偶数 lane 为 0xFF。vbsl(mask, a, b) → lane 偶取 a、奇取 b。
inline uint8x16_t evenLaneMask() {
    return vreinterpretq_u8_u64(vdupq_n_u64(0x00FF00FF00FF00FFULL));
}

// 处理 [x, x+16) 共 16 个内部像素（要求 x>=1 且 x+16<=width-1）。
void neonChunk(const std::uint8_t *up, const std::uint8_t *row, const std::uint8_t *down,
               int x, bool even_row, std::uint8_t *out_row) {
    // 掩码按 lane 奇偶选择：lane0 对应列 x，因此块起点为奇列时掩码要取反。
    const uint8x16_t even_mask = evenLaneMask();
    const uint8x16_t mask = (x & 1) == 0 ? even_mask : vmvnq_u8(even_mask);
    const uint8x16_t c = vld1q_u8(row + x);
    const uint8x16_t u = vld1q_u8(up + x);
    const uint8x16_t d = vld1q_u8(down + x);
    const uint8x16_t l = vld1q_u8(row + x - 1);
    const uint8x16_t r = vld1q_u8(row + x + 1);
    const uint8x16_t ul = vld1q_u8(up + x - 1);
    const uint8x16_t ur = vld1q_u8(up + x + 1);
    const uint8x16_t dl = vld1q_u8(down + x - 1);
    const uint8x16_t dr = vld1q_u8(down + x + 1);
    const uint8x16_t g4 = interp4(u, d, l, r);
    const uint8x16_t r_lr = interp2(l, r);
    const uint8x16_t r_ud = interp2(u, d);
    const uint8x16_t diag = interp4(ul, ur, dl, dr);

    uint8x16_t green, red, blue;
    if (even_row) {
        // 偶行：偶列=R(raw)、奇列=G(raw)；R 偶=raw、R 奇=(l+r+1)>>1；
        //       B 偶=对角4、B 奇=(u+d+1)>>1。
        green = vbslq_u8(mask, g4, c);
        red = vbslq_u8(mask, c, r_lr);
        blue = vbslq_u8(mask, diag, r_ud);
    } else {
        // 奇行：偶列=G(raw)、奇列=B(raw)；R 偶=(u+d+1)>>1、R 奇=对角4；
        //       B 偶=(l+r+1)>>1（同奇行左右邻是 B）、B 奇=raw。
        green = vbslq_u8(mask, c, g4);
        red = vbslq_u8(mask, r_ud, diag);
        blue = vbslq_u8(mask, r_lr, c);
    }
    // vst3q 交错写 {b0,g0,r0,b1,g1,r1,...}，与 BGR8 紧凑布局一致。
    const uint8x16x3_t pixel = {blue, green, red};
    vst3q_u8(out_row + 3 * x, pixel);
}

void neonBayerRG8ToBGR8(const std::uint8_t *bayer, int width, int height,
                        std::uint8_t *bgr) {
    // 首行与末行整行标量（上/下邻居需要 clamp）。
    for (int x = 0; x < width; ++x) {
        scalarPixel(bayer, width, height, x, 0, bgr + 3 * x);
        scalarPixel(bayer, width, height, x, height - 1,
                    bgr + 3 * ((height - 1) * width + x));
    }
    // 中间行：首列标量、内部 NEON、尾列标量。
    for (int y = 1; y < height - 1; ++y) {
        const std::uint8_t *row = bayer + y * width;
        const std::uint8_t *up = bayer + (y - 1) * width;
        const std::uint8_t *down = bayer + (y + 1) * width;
        std::uint8_t *out_row = bgr + 3 * y * width;
        const bool even_row = (y & 1) == 0;
        scalarPixel(bayer, width, height, 0, y, out_row);
        int x = 1;
        for (; x + 16 <= width - 1; x += 16) {
            neonChunk(up, row, down, x, even_row, out_row);
        }
        for (; x < width; ++x) {
            scalarPixel(bayer, width, height, x, y, out_row + 3 * x);
        }
    }
}

#endif // __aarch64__

} // namespace

void scalarBayerRG8ToBGR8(const std::uint8_t *bayer, int width, int height,
                          std::uint8_t *bgr) {
    scalarBayerRG8ToBGR8Impl(bayer, width, height, bgr);
}

void bayerRG8ToBGR8(const std::uint8_t *bayer, int width, int height, std::uint8_t *bgr) {
#ifdef __aarch64__
    neonBayerRG8ToBGR8(bayer, width, height, bgr);
#else
    scalarBayerRG8ToBGR8Impl(bayer, width, height, bgr);
#endif
}

} // namespace fast_debayer
