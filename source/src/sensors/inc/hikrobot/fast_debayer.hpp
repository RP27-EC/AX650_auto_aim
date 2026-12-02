#ifndef FAST_DEBAYER_HPP_
#define FAST_DEBAYER_HPP_

#include <cstdint>

// 快速双线性去拜耳（BayerRG8 / RGGB → BGR8 紧凑存储）。
// 与 MVS MV_CC_ConvertPixelType 同类的双线性插值，边界按最近像素复制（clamp）。
// 优化目标：A55 上 1440x1080 单帧从 ~30ms 降到数毫秒，解除接收线程吞吐瓶颈。
namespace fast_debayer {

// 平台最优实现（aarch64 上为 NEON，其余为标量参考实现）。
// bayer: width*height 字节；bgr: width*height*3 字节输出（B,G,R 交错）。
// 要求 width>=3 且 height>=3。
void bayerRG8ToBGR8(const std::uint8_t *bayer, int width, int height, std::uint8_t *bgr);

// 标量参考实现（单元测试基准；与 NEON 实现逐字节一致）。
void scalarBayerRG8ToBGR8(const std::uint8_t *bayer, int width, int height,
                          std::uint8_t *bgr);

} // namespace fast_debayer

#endif // FAST_DEBAYER_HPP_
