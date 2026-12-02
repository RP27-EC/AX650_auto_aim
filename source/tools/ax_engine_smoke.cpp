#include "ax_engine/AxEngineInfer.hpp"

#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

cv::Mat readBgr640x480(const std::string &path) {
    constexpr std::size_t expected_bytes = 640 * 480 * 3;
    std::ifstream stream(path, std::ios::binary | std::ios::ate);
    if (!stream || static_cast<std::size_t>(stream.tellg()) != expected_bytes) {
        throw std::runtime_error("Raw input must be exactly 921600 bytes (640x480 BGR U8): " +
                                 path);
    }
    cv::Mat image(480, 640, CV_8UC3);
    stream.seekg(0);
    if (!stream.read(reinterpret_cast<char *>(image.data), expected_bytes)) {
        throw std::runtime_error("Cannot read raw BGR input: " + path);
    }
    return image;
}

void checkReferenceSample(const std::vector<armor_infer::Armor> &armors) {
    if (armors.size() != 1 || armors[0].id != 4 || armors[0].color != 1 ||
        armors[0].score < 0.85 || armors[0].score > 0.97) {
        throw std::runtime_error(
                "Reference check failed: expected one class-4 blue armor with score in [0.85,0.97]");
    }
    const double expected[8] = {256.459686, 312.755737, 253.332138, 322.138397,
                                275.225037, 322.138397, 275.225037, 312.755737};
    for (int point = 0; point < 4; ++point) {
        if (std::abs(armors[0].landmarks[point].x - expected[2 * point]) > 4.0 ||
            std::abs(armors[0].landmarks[point].y - expected[2 * point + 1]) > 4.0) {
            throw std::runtime_error("Reference check failed: landmark error exceeds 4 pixels");
        }
    }
}

} // namespace

int main(int argc, char **argv) {
    if (argc < 3 || argc > 4) {
        std::cerr << "Usage: " << argv[0]
                  << " <model.axmodel> <raw_bgr_640x480.bin> [--check-sample]" << std::endl;
        return 2;
    }
    try {
        AxPostprocessParams params;
        AxEngineInfer infer(argv[1], params);
        const cv::Mat image = readBgr640x480(argv[2]);
        const auto armors = infer.infer(image, 1); // 参考样帧为蓝色装甲，工程蓝色 my_color=1。
        std::cout << std::fixed << std::setprecision(6)
                  << "Detected armors after NMS: " << armors.size() << std::endl;
        for (std::size_t i = 0; i < armors.size(); ++i) {
            const auto &armor = armors[i];
            std::cout << "armor[" << i << "] id=" << armor.id << " score=" << armor.score
                      << " size=" << armor.size << " public_color=" << armor.color << " points=";
            for (int point = 0; point < 4; ++point) {
                std::cout << '(' << armor.landmarks[point].x << ','
                          << armor.landmarks[point].y << ") ";
            }
            std::cout << std::endl;
        }
        if (argc == 4) {
            if (std::string(argv[3]) != "--check-sample") {
                throw std::invalid_argument("Unknown optional argument: " + std::string(argv[3]));
            }
            checkReferenceSample(armors);
            std::cout << "REFERENCE SAMPLE CHECK PASSED" << std::endl;
        }
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "AX_ENGINE smoke test failed: " << error.what() << std::endl;
        return 1;
    }
}
