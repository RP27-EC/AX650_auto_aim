#include "ArmorDetect.hpp"

#include "function/function.hpp"

#include <Eigen/Core>
#include <Eigen/Dense>

#include <chrono>
ArmorDetect::ArmorDetect(std::string &mode) : mode_(mode) {
    std::string backend = (std::string) J_DETECT.config_["path"]["backend"];
    if (backend.empty() || backend == "auto") {
#ifdef RP_WITH_AX_ENGINE
        backend = "ax_engine";
#else
        backend = "openvino";
#endif
    }

    if (backend == "ax_engine") {
#ifndef RP_WITH_AX_ENGINE
        throw std::runtime_error("detect.json 请求 ax_engine，但当前程序未编译 AX_ENGINE 后端");
#else
        AxPostprocessParams params;
        params.width = (int) J_DETECT.config_["ax_engine"]["width"];
        params.height = (int) J_DETECT.config_["ax_engine"]["height"];
        params.score_threshold = (double) J_DETECT.config_["ax_engine"]["score_threshold"];
        params.score_threshold_white =
                (double) J_DETECT.config_["ax_engine"]["score_threshold_white"];
        params.nms_threshold = (double) J_DETECT.config_["ax_engine"]["nms_threshold"];
        const auto strict_color = J_DETECT.config_["ax_engine"]["strict_color_filter"];
        params.strict_color_filter = strict_color.empty() ? false : (int) strict_color != 0;
        const auto pixel_color = J_DETECT.config_["ax_engine"]["pixel_color_filter"];
        params.pixel_color_filter = pixel_color.empty() ? false : (int) pixel_color != 0;
        const auto interp = J_DETECT.config_["ax_engine"]["interp"];
        // 默认 INTER_LINEAR(1)：A55 上比 INTER_CUBIC(2) 快 2~3 倍；
        // 若远距离检测精度下降可改回 2。
        params.interp = interp.empty() ? cv::INTER_LINEAR : (int) interp;
        const auto async_infer = J_DETECT.config_["ax_engine"]["async_infer"];
        // 异步双缓冲流水默认关闭；RP_ASYNC_INFER 环境变量可在运行期覆盖。
        params.async_infer = async_infer.empty() ? false : (int) async_infer != 0;
        const std::string model_path = (std::string) J_DETECT.config_["path"]["axmodel"];
        this->ax_engine_infer_ = new AxEngineInfer(model_path, params);
        this->use_ax_engine_ = true;
        this->inference_width_ = params.width;
        this->inference_height_ = params.height;
#endif
    } else if (backend == "openvino") {
#ifndef RP_WITH_OPENVINO
        throw std::runtime_error("detect.json 请求 openvino，但当前程序未编译 OpenVINO 后端");
#else
        std::map<std::string, std::string> path;
        path.insert(std::pair<std::string, std::string>("XML", J_DETECT.config_["path"]["xml"]));
        path.insert(std::pair<std::string, std::string>("BIN", J_DETECT.config_["path"]["bin"]));
        path.insert(std::pair<std::string, std::string>("DEVICE", J_DETECT.config_["path"]["device"]));
        this->openvino_infer_ = new OpenvinoInfer(path);
        this->inference_width_ = this->openvino_width_;
        this->inference_height_ = this->openvino_height_;
#endif
    } else {
        throw std::runtime_error("未知推理后端: " + backend + "，可选 auto/ax_engine/openvino");
    }
    buff_processor.setShareData(&_share_data);
    buff_predictor.setShareData(&_share_data);
}

ArmorDetect::~ArmorDetect() {
#ifdef RP_WITH_OPENVINO
    delete this->openvino_infer_;
#endif
#ifdef RP_WITH_AX_ENGINE
    delete this->ax_engine_infer_;
#endif
}

cv::Point2d ArmorDetect::getLineIntersection(cv::Vec<cv::Point2d, 4> &landmarks) {
    cv::Point2d o2lt = landmarks[0];
    cv::Point2d o2lb = landmarks[1];
    cv::Point2d o2rb = landmarks[2];
    cv::Point2d o2rt = landmarks[3];

    cv::Point2d error = cv::Point2d(-1, -1);
    cv::Point2d success;
    cv::Point2d lt2rb = o2rb - o2lt;
    cv::Point2d rt2lb = o2lb - o2rt;
    cv::Point2d lb2rb = o2rb - o2lb;
    cv::Point2d rb2lb = o2lb - o2rb;
    double denom = lt2rb.x * (-rt2lb.y) - (-lt2rb.y) * rt2lb.x;
    if (denom == 0) {// 平行或共线
        return error;// Collinear
    }

    bool denomPositive = denom > 0;
    double s_numer = lt2rb.x * (-lb2rb.y) - (-lt2rb.y) * lb2rb.x;
    if ((s_numer > 0) == denomPositive) {// 参数是大于等于0且小于等于1的，分子分母必须同号且分子小于等于分母
        return error;                    // No collision
    }

    double t_numer = rt2lb.x * (-rb2lb.y) - (-rt2lb.y) * rb2lb.x;
    if ((t_numer < 0) == denomPositive) {
        return error;// No collision
    }

    if (std::fabs(s_numer) > std::fabs(denom) || std::fabs(t_numer) > std::fabs(denom)) {
        return error;// No collision
    }

    // Collision detected
    double t = t_numer / denom;
    success.x = o2rb.x + (t * rt2lb.x);
    success.y = o2rb.y - (t * rt2lb.y);
    return success;
}

bool ArmorDetect::checkIntersection(cv::Point2d &point) {
    return point.x >= 0. && point.y >= 0.;
}

bool ArmorDetect::optimizeLight(cv::Vec<cv::Point2d, 2> &light,
                                int color,
                                const cv::Mat &frame) {
    std::vector<std::vector<cv::Point>> light_contours;
    cv::Point2d center = (light[0] + light[1]) / 2;
    double max_x = 0.;
    double max_y = 0.;
    double min_x = 1e9;
    double min_y = 1e9;
    bool optimize_ = false;
    for (int i = 0; i < 2; ++i) {
        max_x = std::max(max_x, light[i].x);
        max_y = std::max(max_y, light[i].y);
        min_x = std::min(min_x, light[i].x);
        min_y = std::min(min_y, light[i].y);
    }
    double rect_height = 1.4 * (max_y - min_y);
    double rect_width = 0.4 * rect_height;
    double point_lt_x = center.x - rect_width / 2;
    double point_lt_y = center.y - rect_height / 2;
    if (point_lt_x <= 0 || point_lt_y <= 0 ||
        point_lt_x + rect_width >= frame.cols ||
        point_lt_y + rect_height >= frame.rows) {
        return optimize_;
    }

    cv::Rect rect_(point_lt_x, point_lt_y, rect_width, rect_height);
    cv::Mat roi = frame(rect_);
    cv::Mat roi_gray, roi_binary;
    cv::cvtColor(roi, roi_gray, cv::COLOR_BGR2GRAY);
    int binary_thresh = color == 0 ? this->blue_thresh_ : this->red_thresh_;
    cv::threshold(roi_gray, roi_binary, binary_thresh, 255, cv::THRESH_BINARY);
    std::vector<std::vector<cv::Point>> roi_contours;
    cv::findContours(roi_binary, roi_contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

    for (size_t i = 0; i < roi_contours.size(); ++i) {
        // 大轮廓均匀降采样到 ≤1024 点：近距大装甲的 CHAIN_APPROX_NONE 轮廓可达
        // 十几万点，颜色求和 / fitEllipse / minAreaRect / pointPolygonTest 全部
        // 随轮廓点数线性增长，是全帧精修耗时的主要来源。均匀子集对椭圆拟合与
        // 多边形判定语义不变，颜色估计保持无偏。
        const auto &contour = roi_contours[i];
        const std::vector<cv::Point> *pts = &contour;
        std::vector<cv::Point> sampled;
        if (contour.size() > 1024) {
            const std::size_t stride = contour.size() / 1024 + 1;
            sampled.reserve(contour.size() / stride + 1);
            for (std::size_t j = 0; j < contour.size(); j += stride) {
                sampled.push_back(contour[j]);
            }
            pts = &sampled;
        }
        int pixelvalue_blue_sum = 0;
        int pixelvalue_red_sum = 0;
        int pixelvalue_green_sum = 0;
        for (const cv::Point &point : *pts) {
            if (point.x < 0 || point.x >= roi.cols || point.y < 0 || point.y >= roi.rows) {
                continue;
            }
            // 行指针直接取色，替代逐点 .at<Vec3b>（含边界检查，板上精修耗时大头之一）。
            const cv::Vec3b pixel = roi.ptr<cv::Vec3b>(point.y)[point.x];
            pixelvalue_blue_sum += pixel[0];
            pixelvalue_green_sum += pixel[1];
            pixelvalue_red_sum += pixel[2];
        }
        if (color == 0) {// detect red
            if (pixelvalue_red_sum == std::max({pixelvalue_blue_sum, pixelvalue_green_sum, pixelvalue_red_sum})) {
                light_contours.emplace_back(*pts);
            }
        } else if (color == 1) {// blue
            if (pixelvalue_blue_sum == std::max({pixelvalue_red_sum, pixelvalue_green_sum, pixelvalue_blue_sum}) &&
                pixelvalue_blue_sum > pixelvalue_green_sum) {
                light_contours.emplace_back(*pts);
            }
        } else {
            return optimize_;
        }
    }
    cv::Point2d light_top;
    cv::Point2d light_bottom;
    double min_error_ = J_DETECT.config_["optimizelight"]["min_error_"];
    for (size_t i = 0; i < light_contours.size(); ++i)
    {
        if (light_contours[i].size() < 5)
        {
            continue;
        }
        cv::RotatedRect elli = cv::fitEllipse(light_contours[i]);
        if (elli.size.height < 0 || elli.size.width < 0)
        {
            continue;
        }
        double elli_angle_short = 180.0 - elli.angle;
        double elli_angle_long;

        if (elli_angle_short > 90.0)
        {
            elli_angle_long = elli_angle_short - 90.0;
        }
        else if (elli_angle_short < 90.0 || elli_angle_short > 0.)
        {
            elli_angle_long = elli_angle_short + 90.0;
        }

        if (elli_angle_long > 30.0 && elli_angle_long < 150.0)
        {
            cv::RotatedRect rect = cv::minAreaRect(light_contours[i]);
            if (rect.size.width > rect.size.height)
            {
                rect.angle = 180.0 - rect.angle;
                std::swap(rect.size.height, rect.size.width);
            }
            else if (rect.size.width < rect.size.height)
            {
                rect.angle = 90.0 - rect.angle;
            }
            else
            {
            }
            if (cv::pointPolygonTest(light_contours[i], rect.center, false) >= 0.0 &&
                cv::pointPolygonTest(light_contours[i], elli.center, false) >= 0.0 &&
                rect.size.width * rect.size.height > 0.) {

                double elli_slope = elli_angle_long * CV_PI / 180.0;
                light_top.x = elli.center.x + rect.size.height / 2 * std::cos(elli_slope);
                light_top.y = elli.center.y - rect.size.height / 2 * std::sin(elli_slope);
                light_bottom.x = elli.center.x - rect.size.height / 2 * std::cos(elli_slope);
                light_bottom.y = elli.center.y + rect.size.height / 2 * std::sin(elli_slope);
                double error_ = 100;
                cv::Point2d top_tmp = light_top + cv::Point2d(point_lt_x, point_lt_y);
                cv::Point2d bottom_tmp = light_bottom + cv::Point2d(point_lt_x, point_lt_y);
                // double height_1 = cv::norm(light[0] - light[1]);
                double height_ = cv::norm(top_tmp - bottom_tmp);
                ;
                if (rect.size.height > 0) {
                    if (light[0].y < light[1].y) {
                        error_ = (cv::norm(top_tmp - light[0]) + cv::norm(bottom_tmp - light[1])) / height_;
                        if (error_ < min_error_)
                            min_error_ = error_;
                        if (error_ > min_error_) {
                            continue;
                        }
                        light[0] = top_tmp;
                        light[1] = bottom_tmp;
                    } else {
                        error_ = (cv::norm(top_tmp - light[1]) + cv::norm(bottom_tmp - light[0])) / height_;
                        if (error_ < min_error_)
                            min_error_ = error_;
                        if (error_ > min_error_) {
                            continue;
                        }
                        light[0] = bottom_tmp;
                        light[1] = top_tmp;
                    }
                    optimize_ = true;
                } else {
                    continue;
                }
            }
        }
    }
    return optimize_;
}

void ArmorDetect::detect(LfStack<InputFrame> &message_stack, LfStack<InputFrameWithNNResults> &image_info_stack) {
    std::optional<InputFrame> opt_message_ = message_stack.pop();// 最新的数据

    while (!opt_message_.has_value()) {// 没有就阻塞
        opt_message_ = message_stack.pop();
    }

    if (this->mode_ == "debug") {
        J_DETECT.updateJson();
    }
    auto message = std::move(opt_message_.value());
    InputFrameWithNNResults i_i;

    if (message.cd.mode == AIM) {
        std::vector<armor_infer::Armor> infer_results;
        InputFrame *result_message = &message;
        if (this->use_ax_engine_) {
#ifdef RP_WITH_AX_ENGINE
            infer_results = this->ax_engine_infer_->infer(message.img, message.cd.my_color);
            if (this->ax_engine_infer_->asyncEnabled()) {
                // 异步流水：本次提交的是本帧、返回的是上一帧的结果。
                // 首帧只有提交没有结果，直接记录 last_message_ 后返回（与 OpenVINO 路径同款）。
                if (this->startup_) {
                    this->startup_ = false;
                    this->last_message_ = std::move(message);
                    return;
                }
                armor_infer::fitRec(
                        infer_results,
                        cv::Size(this->last_message_.img.cols, this->last_message_.img.rows),
                        cv::Size(this->inference_width_, this->inference_height_));
                result_message = &this->last_message_;
            } else {
                armor_infer::fitRec(
                        infer_results,
                        cv::Size(message.img.cols, message.img.rows),
                        cv::Size(this->inference_width_, this->inference_height_));
                this->startup_ = false;
            }
#endif
        } else {
#ifdef RP_WITH_OPENVINO
            auto openvino_results = this->openvino_infer_->infer(
                    message.img,
                    cv::Size(openvino_width_, openvino_height_),
                    message.cd.my_color,
                    this->startup_);
            if (this->startup_) {
                this->startup_ = false;
                this->last_message_ = std::move(message);
                return;
            }
            OpenvinoInfer::fitRec(
                    openvino_results,
                    cv::Size(this->last_message_.img.cols, this->last_message_.img.rows),
                    cv::Size(openvino_width_, openvino_height_));
            infer_results.reserve(openvino_results.size());
            for (const auto &armor : openvino_results) {
                infer_results.push_back(
                        armor_infer::Armor{armor.id, armor.score, armor.size, armor.landmarks});
            }
            result_message = &this->last_message_;
#endif
        }

        if (this->mode_ == "debug") {
            static unsigned long frame_count = 0;
            static auto window_start = std::chrono::steady_clock::now();
            ++frame_count;
            if (frame_count % 60 == 0) {
                const auto now = std::chrono::steady_clock::now();
                const double seconds = std::chrono::duration<double>(now - window_start).count();
                std::cout << "[VISION] frames=" << frame_count
                          << " fps=" << (seconds > 0 ? 60.0 / seconds : 0.0)
                          << " armors=" << infer_results.size() << std::endl;
                window_start = now;
            }
        }

        // TODO::delete -> armor.id = 3 && add -> armor.id != 0;
        // 精修环节耗时打点（RP_PERF=1）：infer 之外的时间主要花在 optimizeLight 上，
        // 每 60 帧输出一次平均值，用于区分"推理慢"与"精修慢"。
        static std::uint64_t refine_us = 0;
        static unsigned long refine_frames = 0;
        const auto refine_begin = std::chrono::steady_clock::now();
        for (auto &armor: infer_results) {
            NNArmorInfo _armor_info;
            cv::Point2d intersection = ArmorDetect::getLineIntersection(armor.landmarks);

            if (!ArmorDetect::checkIntersection(intersection)) {
                continue;
            }

            int success_count_ = 0;
            for (int k = 0; k < 2; ++k) {
                cv::Vec<cv::Point2d, 2> light;
                light[0] = armor.landmarks[2 * k];
                light[1] = armor.landmarks[2 * k + 1];
                if (ArmorDetect::optimizeLight(light, result_message->cd.my_color == true,
                                               result_message->img)) {
                    success_count_++;
                };
                armor.landmarks[2 * k] = light[0];
                armor.landmarks[2 * k + 1] = light[1];
            }

            _armor_info.success_count = success_count_;
            _armor_info.end_points = armor.landmarks;
            _armor_info.num = armor.id;
            _armor_info.size = armor.size;
            _armor_info.center_point = intersection;
            i_i.armor_infos.emplace_back(_armor_info);
        }
        if (std::getenv("RP_PERF") != nullptr) {
            refine_us += static_cast<std::uint64_t>(
                    std::chrono::duration_cast<std::chrono::microseconds>(
                            std::chrono::steady_clock::now() - refine_begin).count());
            ++refine_frames;
            if (refine_frames % 60 == 0) {
                std::cout << "[DETECT] refine_avg_us=" << refine_us / refine_frames
                          << " armors=" << infer_results.size() << std::endl;
                refine_us = 0;
                refine_frames = 0;
            }
        }
        i_i.timestamp = result_message->timestamp;
        i_i.cd = result_message->cd;
        i_i.ori_mat = result_message->img;
        
        image_info_stack.pop();
        image_info_stack.push(i_i);

        this->last_message_ = std::move(message);
    } else if (message.cd.mode == SMALL_BUFF || message.cd.mode == BIG_BUFF) {
        if (this->last_mode == AIM || this->last_mode == OUTPOST || this->last_mode == HITHERO) {
            this->last_mode = message.cd.mode;
            this->buff_processor.reset();
            this->buff_predictor.reset();
        }

        now_buff_time_ = std::chrono::steady_clock::now();
        while (std::chrono::duration_cast<std::chrono::milliseconds>(now_buff_time_ - last_buff_time_).count() < 8) {
            now_buff_time_ = std::chrono::steady_clock::now();
        }
        last_buff_time_ = std::chrono::steady_clock::now();

        buff_frame_cnt++;
        center_yaw_count++;// 记录car_yaw求平均
        if (center_yaw_count <= center_yaw_num) {
            center_yaw += message.cd.yaw;
            if (center_yaw_count == center_yaw_num) {
                this->buff_predictor.setCenterYaw(center_yaw / center_yaw_num);
            }
        }

        cv::Mat mask;
        this->buff_processor.setIsRed(1 - message.cd.my_color);

        this->buff_predictor.setValueAboutCompensate(message.cd.yaw, message.cd.pitch, (double) J_TRACK.config_["trajectory"]["shoot_speed"]);
        this->buff_predictor.is_big = (message.cd.mode == BIG_BUFF) ? 1 : 0;
        this->buff_processor.videoProcess(message.img, mask, this->present, this->former, this->Fancontour, this->former_fan);
        this->buff_predictor.runePrediction(this->present, message.img);
        i_i.bd.is_find_buff = _share_data.is_find;
        i_i.bd.shoot_enable = buff_frame_cnt > ((message.cd.mode == BIG_BUFF) ? buff_predictor._train_point_num + 50 : 50);

        i_i.bd.yaw = this->buff_predictor.pre_yaw;
        i_i.bd.pitch = this->buff_predictor.pre_pitch;

        cout << "--------------------------------------buff : " << i_i.bd.is_find_buff << "------------------------" << '\n';
        cout << "i_i.bd.yaw : " << i_i.bd.yaw << " i_i.bd.pitch : " << i_i.bd.pitch << '\n';

        i_i.cd = message.cd;

        std::cout << " i_i.cd.pitch : " << i_i.cd.pitch << std::endl;

        std::cout << " i_i.cd.yaw : " << i_i.cd.yaw << std::endl;

        i_i.ori_mat = std::move(message.img);

        image_info_stack.pop();
        image_info_stack.push(i_i);
    }
}