#include "ax_engine/AxPostprocess.hpp"

#include <opencv2/dnn.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace {

bool isRightDrop(const cv::Vec<cv::Point2d, 4> &points,
                 const std::vector<cv::Vec<cv::Point2d, 4>> &last_points) {
    std::vector<double> xs;
    std::vector<double> ys;
    xs.reserve(8);
    ys.reserve(8);
    for (int i = 0; i < 4; ++i) {
        xs.push_back(points[i].x);
        ys.push_back(points[i].y);
    }
    for (const auto &previous : last_points) {
        xs.resize(4);
        ys.resize(4);
        for (int i = 0; i < 4; ++i) {
            xs.push_back(previous[i].x);
            ys.push_back(previous[i].y);
        }
        std::sort(xs.begin(), xs.end());
        std::sort(ys.begin(), ys.end());
        const double union_area = std::abs(xs.front() - xs.back()) *
                                  std::abs(ys.front() - ys.back());
        const double intersection_area = std::abs(xs[3] - xs[4]) *
                                         std::abs(ys[3] - ys[4]);
        if (intersection_area > std::numeric_limits<double>::epsilon() &&
            union_area / intersection_area > 0.67) {
            return true;
        }
    }
    return false;
}

} // namespace

int classifyArmorPixelColor(const cv::Mat &model_input_bgr,
                            const cv::Vec<cv::Point2d, 4> &landmarks) {
    if (model_input_bgr.empty() || model_input_bgr.type() != CV_8UC3) {
        return 2;
    }
    double min_x = landmarks[0].x;
    double min_y = landmarks[0].y;
    double max_x = landmarks[0].x;
    double max_y = landmarks[0].y;
    for (int i = 0; i < 4; ++i) {
        if (!std::isfinite(landmarks[i].x) || !std::isfinite(landmarks[i].y)) {
            return 2;
        }
        min_x = std::min(min_x, landmarks[i].x);
        min_y = std::min(min_y, landmarks[i].y);
        max_x = std::max(max_x, landmarks[i].x);
        max_y = std::max(max_y, landmarks[i].y);
    }
    const double width = std::max(
            std::hypot(landmarks[3].x - landmarks[0].x, landmarks[3].y - landmarks[0].y),
            std::hypot(landmarks[2].x - landmarks[1].x, landmarks[2].y - landmarks[1].y));
    // AX 近距角点可能偏向装甲内部，按装甲宽度扩边以覆盖两侧实际灯条。
    const double margin = std::max(28.0, width * 0.24);
    const int x0 = std::max(0, static_cast<int>(std::floor(min_x - margin)));
    const int y0 = std::max(0, static_cast<int>(std::floor(min_y - margin)));
    const int x1 = std::min(model_input_bgr.cols - 1, static_cast<int>(std::ceil(max_x + margin)));
    const int y1 = std::min(model_input_bgr.rows - 1, static_cast<int>(std::ceil(max_y + margin)));
    if (x1 <= x0 || y1 <= y0) {
        return 2;
    }

    std::uint64_t red_energy = 0;
    std::uint64_t blue_energy = 0;
    int red_count = 0;
    int blue_count = 0;
    // 大 ROI 按步长采样：红蓝能量判别对采样密度不敏感，而近距大装甲 ROI 可达
    // 十几万像素，逐像素遍历是解码耗时的主要来源（板上实测 ~2.8ms/帧）。
    // 小目标（远距）保持逐像素，行为与旧实现完全一致。
    const int area = (x1 - x0 + 1) * (y1 - y0 + 1);
    const int step = area > 131072 ? 4 : (area > 32768 ? 2 : 1);
    for (int y = y0; y <= y1; y += step) {
        const auto *row = model_input_bgr.ptr<cv::Vec3b>(y);
        for (int x = x0; x <= x1; x += step) {
            const int blue = row[x][0];
            const int green = row[x][1];
            const int red = row[x][2];
            const int value = std::max({red, green, blue});
            const int chroma = value - std::min({red, green, blue});
            if (value < 60 || chroma < 25) {
                continue;
            }
            const int difference = red - blue;
            if (difference > 0) {
                red_energy += static_cast<unsigned int>(difference);
            } else {
                blue_energy += static_cast<unsigned int>(-difference);
            }
            if (difference >= 20) {
                ++red_count;
            } else if (difference <= -20) {
                ++blue_count;
            }
        }
    }
    if (red_count >= 8 && red_energy > blue_energy * 2) {
        return 0;
    }
    if (blue_count >= 8 && blue_energy > red_energy * 2) {
        return 1;
    }
    return 2;
}

std::vector<armor_infer::Armor> decodeAxEngineOutput(
        const float *color_output,
        const float *class_output,
        const float *points_output,
        std::size_t candidate_count,
        int my_color,
        const AxPostprocessParams &params,
        std::vector<cv::Vec<cv::Point2d, 4>> &last_points,
        const cv::Mat *model_input_bgr) {
    if (params.pixel_color_filter &&
        (model_input_bgr == nullptr || model_input_bgr->empty() ||
         model_input_bgr->type() != CV_8UC3)) {
        throw std::invalid_argument("Pixel color filtering requires a CV_8UC3 model-input BGR image");
    }
    if (color_output == nullptr || class_output == nullptr || points_output == nullptr ||
        candidate_count == 0) {
        last_points.clear();
        return {};
    }

    std::vector<int> class_ids;
    std::vector<float> confidences;
    std::vector<double> sizes;
    std::vector<cv::Rect2d> boxes;
    std::vector<armor_infer::Armor> armors;

    // 预取颜色/点通道行指针（类别通道在下面的块转置中处理）。
    const float *color_rows[4];
    const float *point_rows[8];
    for (int c = 0; c < 4; ++c) {
        color_rows[c] = color_output + c * candidate_count;
    }
    for (int c = 0; c < 8; ++c) {
        point_rows[c] = points_output + c * candidate_count;
    }
    const double score_threshold = params.score_threshold;
    const double score_threshold_white = params.score_threshold_white;
    const int model_width = params.width;
    const int model_height = params.height;

    // 阶段 1：类别通道扫描。class_output 是 [9][6300] 通道优先布局，逐候选直接
    // argmax 会产生 9 路 25KB 步进的访存流，超过 A55 L2 容量导致每候选都 cache
    // miss（板上实测解码 ~2.8ms）。改为按 tile 转置：每通道顺序拷贝（顺序读+写），
    // tile 内的 argmax 全部命中 cache（512×9×4B=18KB）。语义与旧实现完全一致。
    struct Pass {
        std::size_t index = 0;
        int class_id = 0;
        float score = 0.0F;
    };
    constexpr std::size_t kTile = 512;
    std::vector<float> tile_classes(9 * kTile);
    std::vector<Pass> passes;
    passes.reserve(64);
    for (std::size_t base = 0; base < candidate_count; base += kTile) {
        const std::size_t n = std::min(kTile, candidate_count - base);
        for (int c = 0; c < 9; ++c) {
            std::memcpy(tile_classes.data() + c * kTile, class_output + c * candidate_count + base,
                        n * sizeof(float));
        }
        for (std::size_t j = 0; j < n; ++j) {
            int class_id = 0;
            float best = tile_classes[j];
            for (int c = 1; c < 9; ++c) {
                const float value = tile_classes[c * kTile + j];
                if (value > best) {
                    best = value;
                    class_id = c;
                }
            }
            // 阈值早退 + NaN 拦截（NaN >= x 恒为 false，语义与原 isfinite 检查一致）。
            if (!(best >= score_threshold_white) || class_id == 8) {
                continue;
            }
            passes.push_back(Pass{base + j, class_id, best});
        }
    }

    // 阶段 2：仅对通过者（实拍通常 1~5 个）做颜色/点读取与过滤，逻辑与旧实现逐条件一致。
    for (const Pass &pass : passes) {
        const std::size_t i = pass.index;

        int model_color_id = 0;
        float best_color = color_rows[0][i];
        for (int c = 1; c < 4; ++c) {
            const float value = color_rows[c][i];
            if (value > best_color) {
                best_color = value;
                model_color_id = c;
            }
        }
        int color_id = publicColorFromAxModel(model_color_id);
        if (!params.pixel_color_filter && color_id == 3) {
            continue;
        }

        armor_infer::Armor armor;
        double min_x = std::numeric_limits<double>::max();
        double min_y = std::numeric_limits<double>::max();
        double max_x = std::numeric_limits<double>::lowest();
        double max_y = std::numeric_limits<double>::lowest();
        bool valid = true;
        for (int point = 0; point < 4; ++point) {
            const float x = point_rows[2 * point][i];
            const float y = point_rows[2 * point + 1][i];
            if (!std::isfinite(x) || !std::isfinite(y) || x < 0 || y < 0 ||
                x > model_width || y > model_height) {
                valid = false;
                break;
            }
            armor.landmarks[point] = cv::Point2d(x, y);
            min_x = std::min(min_x, static_cast<double>(x));
            min_y = std::min(min_y, static_cast<double>(y));
            max_x = std::max(max_x, static_cast<double>(x));
            max_y = std::max(max_y, static_cast<double>(y));
        }
        if (!valid || max_x <= min_x || max_y <= min_y) {
            continue;
        }

        if (params.pixel_color_filter) {
            color_id = classifyArmorPixelColor(*model_input_bgr, armor.landmarks);
        }
        // 工程颜色统一为 my_color=0 红色、my_color=1 蓝色；严格模式关闭白色特殊通道。
        const int expected_color = my_color == 1 ? 1 : 0;
        if (params.strict_color_filter) {
            if (color_id != expected_color) {
                continue;
            }
        } else if ((color_id == 0 && my_color == 1) || (color_id == 1 && my_color == 0)) {
            continue;
        }

        if (!params.strict_color_filter && color_id == 2) {
            if (!isRightDrop(armor.landmarks, last_points)) {
                continue;
            }
        } else if (pass.score < score_threshold) {
            continue;
        }

        armor.id = pass.class_id;
        armor.score = pass.score;
        armor.color = color_id;
        armor.size = (pass.class_id == 1 || pass.class_id == 7) ? 1.0 : 0.0;
        class_ids.push_back(pass.class_id);
        confidences.push_back(pass.score);
        sizes.push_back(armor.size);
        boxes.emplace_back(min_x, min_y, max_x - min_x, max_y - min_y);
        armors.push_back(armor);
    }

    std::vector<int> nms_indices;
    if (!boxes.empty()) {
        cv::dnn::NMSBoxes(boxes, confidences, static_cast<float>(params.score_threshold),
                          static_cast<float>(params.nms_threshold), nms_indices);
    }

    std::vector<armor_infer::Armor> result;
    result.reserve(nms_indices.size());
    last_points.clear();
    for (int index : nms_indices) {
        auto armor = armors[index];
        armor.id = class_ids[index];
        armor.score = confidences[index];
        armor.size = sizes[index];
        result.push_back(armor);
        last_points.push_back(armor.landmarks);
    }
    return result;
}
