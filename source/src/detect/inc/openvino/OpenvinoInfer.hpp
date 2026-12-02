#ifndef OPENVINO_INFER_HPP_
#define OPENVINO_INFER_HPP_
#include "global/Config.hpp"
#include <opencv2/dnn.hpp>
#include <opencv2/opencv.hpp>
#include <openvino/openvino.hpp>

class OpenvinoInfer {
public:
    struct Resize {
        cv::Mat resized_image;
        int dw;
        int dh;
        Resize(cv::Mat &resized_image, int dw, int dh) : resized_image(resized_image), dw(dw), dh(dh) {}
    };

    struct Armor {
        int id = -1;
        double score = 0.;
        double size = 0.;
        // cv::Point2d center_point;
        cv::Vec<cv::Point2d, 4> landmarks;
    };

    explicit OpenvinoInfer(std::map<std::string, std::string> &path);
    ~OpenvinoInfer() = default;

    static void fitRec(std::vector<OpenvinoInfer::Armor> &bboxes, cv::Size2d ori_size, cv::Size2d now_size);
    static OpenvinoInfer::Resize letterBox(cv::Mat &src, const cv::Size2d &dst_size);
    std::vector<OpenvinoInfer::Armor> infer(cv::Mat &src, const cv::Size2d &dst_size, const int &my_color, const bool &startup);
    bool isRightDrop(std::vector<cv::Point2d>& whitePoints);
    inline double sigmoid(double x) {
        if (x > 0) {
            return 1 / (1 + exp(-x));
        } else {
            return exp(x) / (1 + exp(x));
        }
    };

private:
    enum {
        CURR = true,
        NEXT = false
    };
    enum COLOR {
        BLUE = 0,
        RED,
        NONE,
        PURPLE,
    };

    ov::Core core_;
    ov::CompiledModel compiled_model_;
    ov::CompiledModel compiled_model_next_;
    std::shared_ptr<ov::Model> model_;
    std::map<bool, ov::InferRequest> infer_requests_;
    std::vector<cv::Vec<cv::Point2d, 4>>lastPoints;
    double score_threshold_ = (double) J_DETECT.config_["openvino"]["score_threshold"];
    double score_threshold_white = (double) J_DETECT.config_["openvino"]["score_threshold_white"];
    double nms_threshold_ = (double) J_DETECT.config_["openvino"]["nms_threshold"];
    double openvino_width_ = (double) J_DETECT.config_["openvino"]["width"];
    double openvino_height_ = (double) J_DETECT.config_["openvino"]["height"];
};


#endif