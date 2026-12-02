#ifndef ARMOR_DETECT_HPP_
#define ARMOR_DETECT_HPP_

#include <opencv2/opencv.hpp>

#include "global/Config.hpp"
#include "global/Struct.hpp"
#include "lockfree/LockFree.hpp"
#include "InferCommon.hpp"
#ifdef RP_WITH_OPENVINO
#include "openvino/OpenvinoInfer.hpp"
#endif
#ifdef RP_WITH_AX_ENGINE
#include "ax_engine/AxEngineInfer.hpp"
#endif

#include "buffdetect/DataProcessor.h"
#include "buffdetect/SingleChannel.h"
#include "buffdetect/VideoProcessor.h"


class ArmorDetect {
public:
    explicit ArmorDetect(std::string &mode);

    ArmorDetect() = delete;
    ~ArmorDetect();

    void detect(LfStack<InputFrame> &message_stack, LfStack<InputFrameWithNNResults> &image_info_stack);
    std::string mode_;

private:
    static cv::Point2d getLineIntersection(cv::Vec<cv::Point2d, 4> &landmarks);
    static bool checkIntersection(cv::Point2d &point);
    bool optimizeLight(cv::Vec<cv::Point2d, 2> &light,
                       int color,
                       const cv::Mat &frame);

#ifdef RP_WITH_OPENVINO
    OpenvinoInfer *openvino_infer_ = nullptr;
#endif
#ifdef RP_WITH_AX_ENGINE
    AxEngineInfer *ax_engine_infer_ = nullptr;
#endif
    bool use_ax_engine_ = false;
    cv::FileStorage config_;
    std::string path_;

    ShareDataForProPred _share_data;
    VideoProcessor buff_processor;
    DataProcessor buff_predictor;
    ArmorRect present, former, Fancontour, former_fan;
    SingleChannel single_channel;
    float center_yaw = 0;
    int center_yaw_count = 0;
    int center_yaw_num = 10;
    int buff_frame_cnt = 0;
    int last_switch_frame = 0;
    int last_mode = 0;

    std::chrono::steady_clock::time_point now_buff_time_ = std::chrono::steady_clock::now();
    std::chrono::steady_clock::time_point last_buff_time_ = std::chrono::steady_clock::now();
    InputFrame last_message_;
    std::deque<double> time_minus_queue_;
    bool startup_ = true;
    double openvino_width_ = (double) J_DETECT.config_["openvino"]["width"];
    double openvino_height_ = (double) J_DETECT.config_["openvino"]["height"];
    double inference_width_ = openvino_width_;
    double inference_height_ = openvino_height_;
    int blue_thresh_ = (int) J_DETECT.config_["optimizelight"]["blue_thresh_"];
    int red_thresh_ = (int) J_DETECT.config_["optimizelight"]["red_thresh_"];
};

#endif// ARMOR_DETECT_HPP_