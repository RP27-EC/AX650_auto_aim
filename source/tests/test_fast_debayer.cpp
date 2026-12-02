// 快速去拜耳内核测试：
// - 合成 RGGB 马赛克 → 解码 → 与原始图像比较（平坦/平滑区域容差内一致）
// - 红/蓝/绿单色块的颜色通道正确性
// - 多种尺寸（含 NEON 向量边界 3/4/17/18 与真实 1440x1080）下
//   bayerRG8ToBGR8 与 scalarBayerRG8ToBGR8 逐字节一致（aarch64 上验证 NEON）
#include "hikrobot/fast_debayer.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

void require(bool condition, const std::string &message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

// 从 RGB 图像生成 RGGB Bayer 马赛克（x 偶 y 偶取 R，其余按 CFA 取）。
void rgbToBayerRGGB(const std::vector<std::uint8_t> &rgb, int width, int height,
                    std::vector<std::uint8_t> &bayer) {
    bayer.assign(width * height, 0);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const bool even_x = (x & 1) == 0;
            const bool even_y = (y & 1) == 0;
            int channel;
            if (even_y && even_x) {
                channel = 0; // R（RGB 存储）
            } else if (!even_y && !even_x) {
                channel = 2; // B
            } else {
                channel = 1; // G
            }
            bayer[y * width + x] = rgb[3 * (y * width + x) + channel];
        }
    }
}

bool bitExact(const std::vector<std::uint8_t> &a, const std::vector<std::uint8_t> &b) {
    return a == b;
}

void testSyntheticRoundTrip() {
    // 平滑渐变图像：双线性去拜耳后应接近原始（容差内）。
    const int width = 640;
    const int height = 480;
    std::vector<std::uint8_t> rgb(width * height * 3);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            rgb[3 * (y * width + x) + 0] = static_cast<std::uint8_t>(80 + 60 * x / width);
            rgb[3 * (y * width + x) + 1] = static_cast<std::uint8_t>(120 + 80 * y / height);
            rgb[3 * (y * width + x) + 2] = static_cast<std::uint8_t>(150 + 40 * x / width);
        }
    }
    std::vector<std::uint8_t> bayer;
    rgbToBayerRGGB(rgb, width, height, bayer);
    std::vector<std::uint8_t> bgr(width * height * 3);
    fast_debayer::bayerRG8ToBGR8(bayer.data(), width, height, bgr.data());
    for (int y = 1; y < height - 1; ++y) {
        for (int x = 1; x < width - 1; ++x) {
            const int i = 3 * (y * width + x);
            // B/G/R 通道与原始比较，平滑区域容差小
            require(std::abs(bgr[i + 0] - rgb[i + 2]) <= 2 &&
                            std::abs(bgr[i + 1] - rgb[i + 1]) <= 2 &&
                            std::abs(bgr[i + 2] - rgb[i + 0]) <= 2,
                    "synthetic roundtrip channel mismatch (BGR order or CFA pattern wrong)");
        }
    }
}

void testColorPatterns() {
    const int width = 64;
    const int height = 64;
    std::vector<std::uint8_t> rgb(width * height * 3, 0);
    // 左半红、右半蓝、中带绿
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            int i = 3 * (y * width + x);
            if (x < 20) {
                rgb[i + 0] = 200; // R
            } else if (x >= 44) {
                rgb[i + 2] = 200; // B
            } else {
                rgb[i + 1] = 200; // G
            }
        }
    }
    std::vector<std::uint8_t> bayer;
    rgbToBayerRGGB(rgb, width, height, bayer);
    std::vector<std::uint8_t> bgr(width * height * 3);
    fast_debayer::bayerRG8ToBGR8(bayer.data(), width, height, bgr.data());
    const auto center = [&](int x, int y, int c) {
        return bgr[3 * (y * width + x) + c];
    };
    require(center(10, 32, 2) > center(10, 32, 0), "red patch must have R > B");
    require(center(54, 32, 0) > center(54, 32, 2), "blue patch must have B > R");
    require(center(32, 32, 1) > center(32, 32, 0) && center(32, 32, 1) > center(32, 32, 2),
            "green patch must have G > R and G > B");
}

void testScalarNeonExactness(int width, int height, unsigned seed) {
    std::srand(seed);
    std::vector<std::uint8_t> bayer(width * height);
    for (auto &v : bayer) {
        v = static_cast<std::uint8_t>(std::rand() & 0xFF);
    }
    std::vector<std::uint8_t> fast(width * height * 3);
    std::vector<std::uint8_t> ref(width * height * 3);
    fast_debayer::bayerRG8ToBGR8(bayer.data(), width, height, fast.data());
    fast_debayer::scalarBayerRG8ToBGR8(bayer.data(), width, height, ref.data());
    require(bitExact(fast, ref),
            "optimized debayer must be byte-identical to the scalar reference");
}

void testAllSizes() {
    for (int size : {3, 4, 5, 16, 17, 18, 19, 33, 640, 1440}) {
        testScalarNeonExactness(size, 1080 < size ? 60 : size, 12345 + size);
        testScalarNeonExactness(size, 5, 999 + size);
    }
    // 真实规模：1440x1080
    testScalarNeonExactness(1440, 1080, 20261201);
}

void testRealSizeTiming() {
    // 信息性耗时打印（非断言）：帮助评估 A55 上是否满足接收吞吐目标。
    const int width = 1440;
    const int height = 1080;
    std::srand(7);
    std::vector<std::uint8_t> bayer(width * height);
    for (auto &v : bayer) {
        v = static_cast<std::uint8_t>(std::rand() & 0xFF);
    }
    std::vector<std::uint8_t> bgr(width * height * 3);
    const int repeats = 20;
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < repeats; ++i) {
        fast_debayer::bayerRG8ToBGR8(bayer.data(), width, height, bgr.data());
    }
    const auto t1 = std::chrono::steady_clock::now();
    const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count() / repeats;
    std::cout << "[DEBAYER] 1440x1080 avg " << ms << " ms/frame (" << repeats
              << " runs)" << std::endl;
}

} // namespace

int main() {
    try {
        testAllSizes();
        testSyntheticRoundTrip();
        testColorPatterns();
        testRealSizeTiming();
        std::cout << "All fast debayer tests passed" << std::endl;
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "Test failed: " << error.what() << std::endl;
        return 1;
    }
}
