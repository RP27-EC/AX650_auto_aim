#include "InferCommon.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>

namespace armor_infer {

Resize letterBox(cv::Mat &src, const cv::Size2d &dst_size) {
    const int w = src.cols;
    const int h = src.rows;
    if (w <= 0 || h <= 0 || dst_size.width <= 0 || dst_size.height <= 0) {
        return {};
    }

    const double r = std::min(dst_size.width / w, dst_size.height / h);
    const int new_w = static_cast<int>(w * r);
    const int new_h = static_cast<int>(h * r);

    cv::Mat resized;
    cv::resize(src, resized, cv::Size(new_w, new_h), 0.0, 0.0, cv::INTER_CUBIC);

    cv::Mat canvas(dst_size, CV_8UC3, cv::Scalar(128, 128, 128));
    const int dx = static_cast<int>((dst_size.width - new_w) / 2.0);
    const int dy = static_cast<int>((dst_size.height - new_h) / 2.0);
    resized.copyTo(canvas(cv::Rect(dx, dy, new_w, new_h)));
    return Resize{canvas, dx, dy};
}

Resize letterBoxReuse(cv::Mat &src, const cv::Size2d &dst_size, cv::Mat &resized,
                      cv::Mat &canvas, int interpolation) {
    const int w = src.cols;
    const int h = src.rows;
    if (w <= 0 || h <= 0 || dst_size.width <= 0 || dst_size.height <= 0) {
        return {};
    }

    const double r = std::min(dst_size.width / w, dst_size.height / h);
    const int new_w = static_cast<int>(w * r);
    const int new_h = static_cast<int>(h * r);
    if (new_w <= 0 || new_h <= 0) {
        return {};
    }

    // cv::resize 写入尺寸一致的预分配 Mat 时会直接复用其缓冲区。
    cv::resize(src, resized, cv::Size(new_w, new_h), 0.0, 0.0, interpolation);

    const int dx = static_cast<int>((dst_size.width - new_w) / 2.0);
    const int dy = static_cast<int>((dst_size.height - new_h) / 2.0);
    if (new_w == dst_size.width && new_h == dst_size.height) {
        // 宽高比一致：无需灰色画布，resized 本身就是模型输入尺寸。
        return Resize{resized, dx, dy};
    }

    if (canvas.rows != dst_size.height || canvas.cols != dst_size.width ||
        canvas.type() != CV_8UC3) {
        canvas.create(dst_size.height, dst_size.width, CV_8UC3);
    }
    canvas.setTo(cv::Scalar(128, 128, 128));
    resized.copyTo(canvas(cv::Rect(dx, dy, new_w, new_h)));
    return Resize{canvas, dx, dy};
}

void fitRec(std::vector<Armor> &bboxes, cv::Size2d ori_size, cv::Size2d now_size) {
    const double scale = std::max(ori_size.width / now_size.width,
                                  ori_size.height / now_size.height);
    for (auto &bbox : bboxes) {
        for (int i = 0; i < 4; ++i) {
            bbox.landmarks[i].x =
                (bbox.landmarks[i].x - now_size.width / 2) * scale + ori_size.width / 2;
            bbox.landmarks[i].y =
                (bbox.landmarks[i].y - now_size.height / 2) * scale + ori_size.height / 2;
        }
    }
}

} // namespace armor_infer
