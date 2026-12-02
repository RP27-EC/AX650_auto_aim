#include "InferCommon.hpp"
#include "ax_engine/AsyncTwoSlot.hpp"
#include "ax_engine/AxPostprocess.hpp"

#include <opencv2/imgproc.hpp>

#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

void require(bool condition, const std::string &message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void setCandidate(std::vector<float> &colors, std::vector<float> &classes,
                  std::vector<float> &points, std::size_t count, std::size_t index,
                  int color, int klass, float score, double x, double y) {
    colors[color * count + index] = 1.0F;
    classes[klass * count + index] = score;
    const double landmarks[8] = {x, y, x, y + 20, x + 30, y + 20, x + 30, y};
    for (int channel = 0; channel < 8; ++channel) {
        points[channel * count + index] = static_cast<float>(landmarks[channel]);
    }
}

void testDecodeAndNms() {
    require(publicColorFromAxModel(0) == 1 && publicColorFromAxModel(1) == 0 &&
                    publicColorFromAxModel(2) == 2 && publicColorFromAxModel(3) == 3,
            "AX model color IDs must map from [blue,red,white,purple] to public [red,blue]");
    constexpr std::size_t count = 8;
    std::vector<float> colors(4 * count, 0.0F);
    std::vector<float> classes(9 * count, 0.0F);
    std::vector<float> points(8 * count, 0.0F);
    setCandidate(colors, classes, points, count, 0, 1, 4, 0.90F, 10, 10); // model red
    setCandidate(colors, classes, points, count, 1, 1, 4, 0.80F, 12, 12); // NMS duplicate
    setCandidate(colors, classes, points, count, 2, 1, 1, 0.95F, 150, 100); // large red armor
    setCandidate(colors, classes, points, count, 3, 0, 4, 0.94F, 250, 100); // model blue
    setCandidate(colors, classes, points, count, 4, 1, 8, 0.99F, 350, 100); // ignored class
    setCandidate(colors, classes, points, count, 5, 1, 4, 0.99F, 450, 100);
    points[5] = std::numeric_limits<float>::quiet_NaN();
    setCandidate(colors, classes, points, count, 6, 3, 4, 0.99F, 500, 100); // purple
    setCandidate(colors, classes, points, count, 7, 0, 4, 0.20F, 550, 100); // low score

    AxPostprocessParams params;
    std::vector<cv::Vec<cv::Point2d, 4>> last_points;
    auto result = decodeAxEngineOutput(colors.data(), classes.data(), points.data(), count,
                                       0, params, last_points);
    require(result.size() == 2, "NMS/class/color filtering should retain exactly two armors");
    require(last_points.size() == result.size(), "last_points must match current NMS output");
    bool found_large = false;
    bool found_normal = false;
    for (const auto &armor : result) {
        if (armor.id == 1) {
            found_large = true;
            require(armor.size == 1.0, "class 1 must be a large armor");
        } else if (armor.id == 4) {
            found_normal = true;
            require(armor.size == 0.0, "class 4 must be a normal armor");
            require(std::abs(armor.landmarks[0].x - 10.0) < 1e-6,
                    "channel-first point indexing is incorrect");
        }
    }
    require(found_large && found_normal, "expected class IDs were not preserved");

    auto blue_result = decodeAxEngineOutput(colors.data(), classes.data(), points.data(), count,
                                            1, params, last_points);
    require(blue_result.size() == 1 && blue_result[0].id == 4,
            "my_color=1 should retain the blue target only");
    require(blue_result[0].color == 1, "retained armor must expose its predicted color");

    params.strict_color_filter = true;
    auto strict_red = decodeAxEngineOutput(colors.data(), classes.data(), points.data(), count,
                                           0, params, last_points);
    auto strict_blue = decodeAxEngineOutput(colors.data(), classes.data(), points.data(), count,
                                            1, params, last_points);
    require(strict_red.size() == 2 && strict_blue.size() == 1,
            "strict color mode must preserve only the selected red/blue candidates");
    for (const auto &armor : strict_red) {
        require(armor.color == 0, "strict red mode accepted a non-red candidate");
    }
    require(strict_blue[0].color == 1, "strict blue mode accepted a non-blue candidate");
}

void testWhiteTemporalAssociation() {
    constexpr std::size_t count = 1;
    std::vector<float> colors(4 * count, 0.0F);
    std::vector<float> classes(9 * count, 0.0F);
    std::vector<float> points(8 * count, 0.0F);
    setCandidate(colors, classes, points, count, 0, 2, 4, 0.90F, 50, 50);
    AxPostprocessParams params;
    std::vector<cv::Vec<cv::Point2d, 4>> last_points;
    auto first = decodeAxEngineOutput(colors.data(), classes.data(), points.data(), count, 0,
                                      params, last_points);
    require(first.empty(), "white armor without previous association must be rejected");
    cv::Vec<cv::Point2d, 4> previous = {cv::Point2d(50, 50), cv::Point2d(50, 70),
                                       cv::Point2d(80, 70), cv::Point2d(80, 50)};
    last_points.push_back(previous);
    auto second = decodeAxEngineOutput(colors.data(), classes.data(), points.data(), count, 0,
                                       params, last_points);
    require(second.size() == 1, "white armor with previous association must be retained");
    params.strict_color_filter = true;
    auto strict = decodeAxEngineOutput(colors.data(), classes.data(), points.data(), count, 0,
                                       params, last_points);
    require(strict.empty(), "strict color mode must reject the white special channel");
}

void testPixelColorClassification() {
    const cv::Vec<cv::Point2d, 4> landmarks = {
            cv::Point2d(100, 100), cv::Point2d(100, 180),
            cv::Point2d(300, 180), cv::Point2d(300, 100)};
    cv::Mat image(480, 640, CV_8UC3, cv::Scalar(0, 0, 0));
    require(classifyArmorPixelColor(image, landmarks) == 2,
            "an unlit armor must not acquire a red/blue pixel color");

    cv::rectangle(image, cv::Rect(70, 90, 30, 110), cv::Scalar(0, 0, 255), cv::FILLED);
    cv::rectangle(image, cv::Rect(310, 90, 30, 110), cv::Scalar(0, 0, 255), cv::FILLED);
    require(classifyArmorPixelColor(image, landmarks) == 0,
            "bright red light bars must be classified as public red");

    image.setTo(cv::Scalar(0, 0, 0));
    cv::rectangle(image, cv::Rect(70, 90, 30, 110), cv::Scalar(255, 0, 0), cv::FILLED);
    cv::rectangle(image, cv::Rect(310, 90, 30, 110), cv::Scalar(255, 0, 0), cv::FILLED);
    require(classifyArmorPixelColor(image, landmarks) == 1,
            "bright blue light bars must be classified as public blue");

    constexpr std::size_t count = 1;
    std::vector<float> colors(4 * count, 0.0F);
    std::vector<float> classes(9 * count, 0.0F);
    std::vector<float> points(8 * count, 0.0F);
    setCandidate(colors, classes, points, count, 0, 0, 4, 0.90F, 100, 100);
    cv::Mat red_image(480, 640, CV_8UC3, cv::Scalar(0, 0, 0));
    cv::rectangle(red_image, cv::Rect(75, 80, 70, 80), cv::Scalar(0, 0, 255), cv::FILLED);
    AxPostprocessParams params;
    params.strict_color_filter = true;
    params.pixel_color_filter = true;
    std::vector<cv::Vec<cv::Point2d, 4>> last_points;
    auto red = decodeAxEngineOutput(colors.data(), classes.data(), points.data(), count,
                                    0, params, last_points, &red_image);
    auto blue = decodeAxEngineOutput(colors.data(), classes.data(), points.data(), count,
                                     1, params, last_points, &red_image);
    require(red.size() == 1 && red[0].color == 0 && blue.empty(),
            "pixel mode must override an opposing model color before strict filtering");

    // 大 ROI 步长采样路径（面积 > 131072 → step=4）：近距大装甲场景，
    // 红蓝判定必须与小 ROI 逐像素路径结论一致。
    const cv::Vec<cv::Point2d, 4> large_landmarks = {
            cv::Point2d(60, 120), cv::Point2d(60, 360),
            cv::Point2d(580, 360), cv::Point2d(580, 120)};
    cv::Mat large_red(480, 640, CV_8UC3, cv::Scalar(10, 10, 10));
    cv::rectangle(large_red, cv::Rect(80, 140, 100, 200), cv::Scalar(0, 0, 255), cv::FILLED);
    cv::rectangle(large_red, cv::Rect(460, 140, 100, 200), cv::Scalar(0, 0, 255), cv::FILLED);
    require(classifyArmorPixelColor(large_red, large_landmarks) == 0,
            "large-ROI stride sampling must keep red classification");
    cv::Mat large_blue(480, 640, CV_8UC3, cv::Scalar(10, 10, 10));
    cv::rectangle(large_blue, cv::Rect(80, 140, 100, 200), cv::Scalar(255, 0, 0), cv::FILLED);
    cv::rectangle(large_blue, cv::Rect(460, 140, 100, 200), cv::Scalar(255, 0, 0), cv::FILLED);
    require(classifyArmorPixelColor(large_blue, large_landmarks) == 1,
            "large-ROI stride sampling must keep blue classification");
    cv::Mat large_dark(480, 640, CV_8UC3, cv::Scalar(10, 10, 10));
    require(classifyArmorPixelColor(large_dark, large_landmarks) == 2,
            "large-ROI stride sampling must keep unlit rejection");
}

void testDecodeTileBoundaries() {
    // 6300 候选（真实模型规模）：验证块转置在 tile 边界（511/512、1023/1024）
    // 与首尾（0/6299）处不丢、不错位。通过者分属不同 tile，且框互不重叠
    //（避免被 NMS 合并，NMS 正确性由 testDecodeAndNms 覆盖）。
    constexpr std::size_t count = 6300;
    std::vector<float> colors(4 * count, 0.0F);
    std::vector<float> classes(9 * count, 0.0F);
    std::vector<float> points(8 * count, 0.0F);
    const std::size_t indices[6] = {0, 511, 512, 1023, 1024, 6299};
    for (std::size_t k = 0; k < 6; ++k) {
        const std::size_t index = indices[k];
        setCandidate(colors, classes, points, count, index, 0, 4, 0.5F + 0.05F * k,
                     50.0 + 100.0 * k, 30.0);
    }
    AxPostprocessParams params;
    params.score_threshold = 0.3;
    params.score_threshold_white = 0.3;
    params.strict_color_filter = true;
    std::vector<cv::Vec<cv::Point2d, 4>> last_points;
    auto result = decodeAxEngineOutput(colors.data(), classes.data(), points.data(), count,
                                       1, params, last_points);
    require(result.size() == 6,
            "tile-transposed decode must keep exactly the 6 planted candidates");
    std::vector<bool> seen(6, false);
    for (const auto &armor : result) {
        bool matched = false;
        for (std::size_t k = 0; k < 6; ++k) {
            if (std::abs(armor.landmarks[0].x - (50.0 + 100.0 * k)) < 1e-6 &&
                std::abs(armor.landmarks[0].y - 30.0) < 1e-6) {
                require(!seen[k], "duplicate candidate in tile decode output");
                seen[k] = true;
                matched = true;
                break;
            }
        }
        require(matched, "tile decode lost or corrupted a candidate's landmarks");
    }
    for (bool found : seen) {
        require(found, "one of the planted tile-boundary candidates was dropped");
    }
}

void testLetterboxAndRestore() {
    cv::Mat source(720, 1280, CV_8UC3, cv::Scalar(1, 2, 3));
    auto resized = armor_infer::letterBox(source, cv::Size2d(640, 480));
    require(resized.resized_image.cols == 640 && resized.resized_image.rows == 480,
            "letterbox output size mismatch");
    require(resized.dw == 0 && resized.dh == 60, "letterbox padding mismatch");
    require(resized.resized_image.at<cv::Vec3b>(0, 0) == cv::Vec3b(128, 128, 128),
            "letterbox must use gray 128 padding");

    std::vector<armor_infer::Armor> armors(1);
    armors[0].landmarks[0] = cv::Point2d(50, 110); // original (100,100), scale=0.5
    armor_infer::fitRec(armors, cv::Size2d(1280, 720), cv::Size2d(640, 480));
    require(std::abs(armors[0].landmarks[0].x - 100.0) < 1e-6 &&
                    std::abs(armors[0].landmarks[0].y - 100.0) < 1e-6,
            "fitRec did not restore original image coordinates");
}

void testAsyncTwoSlotPipeline() {
    struct Slot {
        int payload = 0;
    };
    std::vector<Slot> slots(2);
    AsyncTwoSlot<Slot, int> pipeline(slots.data(), slots.size());
    pipeline.start([](Slot &slot) {
        // 模拟 NPU 耗时抖动（50~90us），覆盖"worker 快于/慢于提交侧"两种调度形态。
        std::this_thread::sleep_for(std::chrono::microseconds(50 + (slot.payload % 3) * 20));
        return slot.payload * 2;
    });

    // 1) 首帧只有提交、没有历史结果。
    auto first = pipeline.submit([](Slot &slot) { slot.payload = 1; });
    require(!first.has_value(), "first submit must return nullopt (no history yet)");

    // 2) 连续 2000 帧：每次 submit 必须返回"上一帧"的结果，且不丢帧、不卡死。
    constexpr int kFrames = 2000;
    int expected = 2; // 上一帧 payload=1 的结果
    for (int i = 2; i <= kFrames; ++i) {
        const auto result = pipeline.submit([i](Slot &slot) { slot.payload = i; });
        require(result.has_value(), "pipeline must return a result after the first frame");
        require(result.value() == expected,
                "async pipeline must return the previous frame's result");
        expected = i * 2;
    }

    // 3) fill 抛异常：必须向上抛出，且 slot 自动归还，流水线继续可用。
    bool threw = false;
    try {
        pipeline.submit([](Slot &) { throw std::runtime_error("fill boom"); });
    } catch (const std::runtime_error &) {
        threw = true;
    }
    require(threw, "fill exception must propagate to the submit caller");
    const auto after = pipeline.submit([](Slot &slot) { slot.payload = 777; });
    require(after.has_value() && after.value() == kFrames * 2,
            "pipeline must keep working after a fill exception (slot returned)");

    pipeline.stop();

    // 4) worker 抛异常：单帧失败返回默认结果（0），流水线继续不卡死。
    std::vector<Slot> slots2(2);
    AsyncTwoSlot<Slot, int> failing(slots2.data(), slots2.size());
    failing.start([](Slot &slot) {
        if (slot.payload == 42) {
            throw std::runtime_error("worker boom");
        }
        return slot.payload * 10;
    });
    require(!failing.submit([](Slot &slot) { slot.payload = 1; }).has_value(),
            "failing pipeline first submit must return nullopt");
    auto boom = failing.submit([](Slot &slot) { slot.payload = 42; }); // 返回上一帧(1)→10
    require(boom.has_value() && boom.value() == 10,
            "worker failure of a later frame must not corrupt earlier results");
    auto next = failing.submit([](Slot &slot) { slot.payload = 3; }); // 返回 42 帧→失败→0
    require(next.has_value() && next.value() == 0,
            "worker failure must yield an empty/default result for that frame");
    auto alive = failing.submit([](Slot &slot) { slot.payload = 4; }); // 返回 3 帧→30
    require(alive.has_value() && alive.value() == 30,
            "pipeline must keep producing correct results after a worker failure");
    failing.stop();
}

void testLetterBoxReuse() {
    // 用非均匀图像避免纯色掩盖拷贝/偏移错误。
    cv::RNG rng(20261201);
    cv::Mat source(1080, 1440, CV_8UC3);
    rng.fill(source, cv::RNG::UNIFORM, 0, 256);

    cv::Mat resized, canvas;

    // 1) 4:3 -> 4:3 精确匹配（真实相机 1440x1080 -> 640x480 场景）：
    //    INTER_CUBIC 下必须与旧 letterBox 逐像素一致，且 dx=dy=0。
    auto legacy = armor_infer::letterBox(source, cv::Size2d(640, 480));
    auto reused = armor_infer::letterBoxReuse(source, cv::Size2d(640, 480), resized, canvas,
                                              cv::INTER_CUBIC);
    require(reused.dw == 0 && reused.dh == 0, "exact-fit reuse must report zero padding");
    require(cv::norm(legacy.resized_image, reused.resized_image, cv::NORM_INF) == 0,
            "exact-fit reuse must be pixel-identical to legacy letterbox (INTER_CUBIC)");

    // 2) 缓冲复用：第二次调用后 resized.data 指针保持不变（无每帧重新分配）。
    const uchar *first_data = resized.data;
    (void) armor_infer::letterBoxReuse(source, cv::Size2d(640, 480), resized, canvas,
                                       cv::INTER_CUBIC);
    require(resized.data == first_data, "reuse variant must not reallocate its buffers");

    // 3) 非等比输入（1280x720 -> 640x480）走灰色画布路径，与旧 letterBox 逐像素一致。
    cv::Mat source2(720, 1280, CV_8UC3);
    rng.fill(source2, cv::RNG::UNIFORM, 0, 256);
    cv::Mat resized2, canvas2;
    auto legacy2 = armor_infer::letterBox(source2, cv::Size2d(640, 480));
    auto reused2 = armor_infer::letterBoxReuse(source2, cv::Size2d(640, 480), resized2, canvas2,
                                               cv::INTER_CUBIC);
    require(reused2.dw == legacy2.dw && reused2.dh == legacy2.dh,
            "padded reuse must report identical offsets");
    require(cv::norm(legacy2.resized_image, reused2.resized_image, cv::NORM_INF) == 0,
            "padded reuse must be pixel-identical to legacy letterbox (INTER_CUBIC)");

    // 4) 板端默认 INTER_LINEAR：尺寸与连续性正确（内容为双线性插值，不做逐像素断言）。
    cv::Mat resized3, canvas3;
    auto linear = armor_infer::letterBoxReuse(source, cv::Size2d(640, 480), resized3, canvas3,
                                              cv::INTER_LINEAR);
    require(linear.resized_image.cols == 640 && linear.resized_image.rows == 480 &&
                    linear.resized_image.isContinuous(),
            "INTER_LINEAR exact-fit reuse must produce a continuous 640x480 image");
}

} // namespace

int main() {
    try {
        testDecodeAndNms();
        testDecodeTileBoundaries();
        testWhiteTemporalAssociation();
        testPixelColorClassification();
        testLetterboxAndRestore();
        testLetterBoxReuse();
        testAsyncTwoSlotPipeline();
        std::cout << "All AX postprocess tests passed" << std::endl;
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "Test failed: " << error.what() << std::endl;
        return 1;
    }
}
