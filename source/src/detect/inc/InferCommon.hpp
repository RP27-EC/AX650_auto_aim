#ifndef INFER_COMMON_HPP_
#define INFER_COMMON_HPP_

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <vector>

namespace armor_infer {

struct Resize {
    cv::Mat resized_image;
    int dw = 0;
    int dh = 0;
};

struct Armor {
    int id = -1;
    double score = 0.0;
    double size = 0.0;
    cv::Vec<cv::Point2d, 4> landmarks;
    int color = -1; // 工程颜色：红=0、蓝=1、白/灰=2、紫=3；旧后端保持 -1。
};

Resize letterBox(cv::Mat &src, const cv::Size2d &dst_size);
// 与 letterBox 语义等价，但复用调用方提供的 cv::Mat 缓冲，避免每帧 malloc/mmap 抖动。
// 当源图与目标宽高比一致（本工程 1440x1080 -> 640x480 即 4:3 精确匹配）时，
// 不再创建灰色画布，直接返回 resize 结果，dx/dy 为 0。
// interpolation 默认 INTER_LINEAR：A55 上比 INTER_CUBIC 快约 2~3 倍，检测精度影响很小；
// 如需恢复 bicubic 可传 cv::INTER_CUBIC（对应 detect.json 的 ax_engine.interp）。
Resize letterBoxReuse(cv::Mat &src, const cv::Size2d &dst_size, cv::Mat &resized,
                      cv::Mat &canvas, int interpolation = cv::INTER_LINEAR);
void fitRec(std::vector<Armor> &bboxes, cv::Size2d ori_size, cv::Size2d now_size);

} // namespace armor_infer

#endif // INFER_COMMON_HPP_
