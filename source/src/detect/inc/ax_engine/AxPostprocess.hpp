#ifndef AX_POSTPROCESS_HPP_
#define AX_POSTPROCESS_HPP_

#include "InferCommon.hpp"

#include <opencv2/imgproc.hpp>

#include <cstddef>
#include <vector>

struct AxPostprocessParams {
    double score_threshold = 0.65;
    double score_threshold_white = 0.65;
    double nms_threshold = 0.45;
    bool strict_color_filter = false; // true 时禁用白色特殊通道，仅保留 my_color 对应颜色。
    bool pixel_color_filter = false;  // true 时用灯条高亮像素决定红蓝，模型颜色仅保留用于诊断。
    int width = 640;
    int height = 480;
    // letterbox resize 插值方式：默认 INTER_LINEAR（板端比 INTER_CUBIC 快 2~3 倍）。
    int interp = cv::INTER_LINEAR;
    // 异步双缓冲流水：CPU 预处理与 NPU 执行重叠，结果与上一帧配对（延迟 +1 帧）。
    // 默认关闭；可用环境变量 RP_ASYNC_INFER=1 临时开启（配置开启后 RP_ASYNC_INFER=0 可关）。
    bool async_infer = false;
};

// 该 ONNX/AXModel 的原始颜色通道经清晰红蓝实拍及校准集验证为 [蓝, 红, 白/灰, 紫]。
// 工程 my_color/Armor.color 使用 [红=0, 蓝=1]，白色和紫色编号保持不变。
inline constexpr int publicColorFromAxModel(int model_color) noexcept {
    return model_color == 0 ? 1 : (model_color == 1 ? 0 : model_color);
}

// 返回工程颜色：红=0、蓝=1；灭灯、白色或证据不足返回 2。
int classifyArmorPixelColor(const cv::Mat &model_input_bgr,
                            const cv::Vec<cv::Point2d, 4> &landmarks);

std::vector<armor_infer::Armor> decodeAxEngineOutput(
        const float *color_output,
        const float *class_output,
        const float *points_output,
        std::size_t candidate_count,
        int my_color,
        const AxPostprocessParams &params,
        std::vector<cv::Vec<cv::Point2d, 4>> &last_points,
        const cv::Mat *model_input_bgr = nullptr);

#endif // AX_POSTPROCESS_HPP_
