#include "openvino/OpenvinoInfer.hpp"

OpenvinoInfer::OpenvinoInfer(std::map<std::string, std::string> &path) {
    this->model_ = this->core_.read_model(path["XML"], path["BIN"]);

    ov::preprocess::PrePostProcessor ppp = ov::preprocess::PrePostProcessor(this->model_);

    ppp.input().tensor().set_element_type(ov::element::u8).set_layout("NHWC").set_color_format(ov::preprocess::ColorFormat::BGR);

    ppp.input().preprocess().convert_element_type(ov::element::f32).convert_color(ov::preprocess::ColorFormat::RGB).scale({255.f, 255.f, 255.f});

    ppp.input().model().set_layout("NCHW");

    ppp.output().tensor().set_element_type(ov::element::f32);

    this->model_ = ppp.build();
    this->compiled_model_ = this->core_.compile_model(this->model_, path["DEVICE"]);
    this->compiled_model_next_ = this->core_.compile_model(this->model_, path["DEVICE"]);

    this->infer_requests_.insert(std::pair<bool, ov::InferRequest>(CURR, this->compiled_model_.create_infer_request()));
    this->infer_requests_.insert(std::pair<bool, ov::InferRequest>(NEXT, this->compiled_model_next_.create_infer_request()));
}

std::vector<OpenvinoInfer::Armor> OpenvinoInfer::infer(cv::Mat &src, const cv::Size2d &dst_size, const int &my_color, const bool &startup) {
    OpenvinoInfer::Resize resize = OpenvinoInfer::letterBox(src, dst_size);
    auto *input_data = (uint8_t *) resize.resized_image.data;

    ov::Tensor input_tensor = ov::Tensor(
            this->compiled_model_.input().get_element_type(),
            this->compiled_model_.input().get_shape(),
            input_data);

    if (startup) {
        this->infer_requests_[CURR].set_input_tensor(input_tensor);
        this->infer_requests_[CURR].start_async();
        return {};
    }

    this->infer_requests_[NEXT].set_input_tensor(input_tensor);
    this->infer_requests_[NEXT].start_async();
    this->infer_requests_[CURR].wait();

    std::vector<int> _class_ids;
    std::vector<float> _confidences;
    std::vector<double> _sizes;
    std::vector<int> _colors;
    std::vector<cv::Rect> _boxes;
    std::vector<OpenvinoInfer::Armor> Armors;
    std::vector<int> nms_result;
    const ov::Tensor &outputTensor = this->infer_requests_[CURR].get_output_tensor(0);
    ov::Shape outputShape = outputTensor.get_shape();

    auto *outputData = outputTensor.data<float>();
    cv::Mat output_buffer(outputShape[1], outputShape[2], CV_32F, outputTensor.data());
    for (size_t i = 0; i < output_buffer.rows; ++i) {
        float confidence = output_buffer.at<float>(i, 8);
        confidence = sigmoid(confidence);
        if (confidence < score_threshold_white) {
            continue;
        }
        cv::Mat color_scores = output_buffer.row(i).colRange(9, 12);
        cv::Mat classes_scores = output_buffer.row(i).colRange(13, 22);
        cv::Point class_id, color_id;
        int _class_id, _color_id;
        double score_color, score_num;
        cv::minMaxLoc(classes_scores, NULL, &score_num, NULL, &class_id);
        cv::minMaxLoc(color_scores, NULL, &score_color, NULL, &color_id);
        if (class_id.x == 8)
            continue;
        if (color_id.x == 3) // purple
            continue;
        // 模型颜色通道为 [蓝=0, 红=1, 白/灰=2, 紫=3]，my_color 则为 [红=0, 蓝=1]。
        const int expected_model_color = my_color == 1 ? 0 : 1;
        if ((color_id.x == 0 || color_id.x == 1) && color_id.x != expected_model_color) {
            continue;
        }

        OpenvinoInfer::Armor Armor_;
        bool throw_flag = false;
        for (int point = 0; point < 4; point++) {
            if (output_buffer.at<float>(i, point * 2 + 0) > openvino_width_ || output_buffer.at<float>(i, point * 2 + 0) < 0 ||
                output_buffer.at<float>(i, point * 2 + 1) > openvino_height_ || output_buffer.at<float>(i, point * 2 + 1) < 0) {
                throw_flag = true;
                break;
            }
            Armor_.landmarks[point] = cv::Point2d(output_buffer.at<float>(i, point * 2 + 0), output_buffer.at<float>(i, point * 2 + 1));
        }
        if (throw_flag) {
            continue;
        }

        std::vector<cv::Point2d> points;
        points.push_back(Armor_.landmarks[0]);
        points.push_back(Armor_.landmarks[1]);
        points.push_back(Armor_.landmarks[2]);
        points.push_back(Armor_.landmarks[3]);

        float min_x = points[0].x;
        float max_x = points[0].x;
        float min_y = points[0].y;
        float max_y = points[0].y;

        for (int j = 1; j < 4; j++) {
            if (points[j].x < min_x) {
                min_x = points[j].x;
            }
            if (points[j].x > max_x) {
                max_x = points[j].x;
            }
            if (points[j].y < min_y) {
                min_y = points[j].y;
            }
            if (points[j].y > max_y) {
                max_y = points[j].y;
            }
        }

        if(color_id.x == 2)
            if(!isRightDrop(points)) 
                continue;
        else 
            if (confidence < score_threshold_) 
                continue;

        if (class_id.x == 1 || class_id.x == 7) {
            _sizes.emplace_back(1);
        } else {
            _sizes.emplace_back(0);
        }
        _confidences.emplace_back(confidence);
        _colors.emplace_back(color_id.x);
        _class_ids.emplace_back(class_id.x);
        _boxes.emplace_back(cv::Rect2d(min_x, min_y, max_x - min_x, max_y - min_y));
        Armors.emplace_back(Armor_);
    }

    cv::dnn::NMSBoxes(
            _boxes,
            _confidences,
            score_threshold_,
            nms_threshold_, nms_result);
    std::vector<OpenvinoInfer::Armor> result;
    lastPoints.clear();
    for (const int &idx: nms_result) {
        result.emplace_back(OpenvinoInfer::Armor{
                _class_ids[idx],
                _confidences[idx],
                _sizes[idx],
                Armors[idx].landmarks});
        lastPoints.emplace_back(Armors[idx].landmarks);
    }
    auto change = this->infer_requests_[CURR];
    this->infer_requests_[CURR] = this->infer_requests_[NEXT];
    this->infer_requests_[NEXT] = change;
    return result;
}

OpenvinoInfer::Resize OpenvinoInfer::letterBox(cv::Mat &src, const cv::Size2d &dst_size) {
    int w = src.cols;
    int h = src.rows;

    double r_w = (double) dst_size.width / w;
    double r_h = (double) dst_size.height / h;
    double r = std::min(r_w, r_h);

    int new_w = (int) (w * r);
    int new_h = (int) (h * r);

    cv::Mat resized_image;

    cv::resize(src, resized_image, cv::Size(new_w, new_h), cv::INTER_CUBIC);

    cv::Mat canvas(dst_size, CV_8UC3, cv::Scalar(128, 128, 128));

    int dx = (int) ((dst_size.width - new_w) / 2.);
    int dy = (int) ((dst_size.height - new_h) / 2.);

    resized_image.copyTo(canvas(cv::Rect(dx, dy, new_w, new_h)));
    // cv::imshow("resized_image", canvas);
    // cv::waitKey(1);
    return OpenvinoInfer::Resize(canvas, dx, dy);
}

void OpenvinoInfer::fitRec(std::vector<OpenvinoInfer::Armor> &bboxes, cv::Size2d ori_size, cv::Size2d now_size) {
    double scale = std::max((double) ori_size.width / now_size.width, (double) ori_size.height / now_size.height);

    for (auto &bbox: bboxes) {
        for (int i = 0; i < 4; i++) {
            bbox.landmarks[i].x = (bbox.landmarks[i].x - now_size.width / 2) * scale + ori_size.width / 2;
            bbox.landmarks[i].y = (bbox.landmarks[i].y - now_size.height / 2) * scale + ori_size.height / 2;
        }
    }
}

bool GIOU(std::vector<cv::Point2d>& Points1, cv::Vec<cv::Point2d, 4>& Points2){
    std::vector<double> Points_X;
    std::vector<double> Points_Y;
    for(int j = 0; j < 4; j++){
        Points_X.emplace_back(Points1[j].x);
        Points_Y.emplace_back(Points1[j].y);
    }
    for(int j = 0; j < 4; j++){
        Points_X.emplace_back(Points2[j].x);
        Points_Y.emplace_back(Points2[j].y);
    }
    std::sort(Points_X.begin(), Points_X.end());
    std::sort(Points_Y.begin(), Points_Y.end());
    double G = abs(Points_X[0] - Points_X[7]) * abs(Points_Y[0] - Points_Y[7]);
    double A = abs(Points_X[3] - Points_X[4]) * abs(Points_Y[3] - Points_Y[4]);
    return (G / A) > 0.67; // no test
}

bool OpenvinoInfer::isRightDrop(std::vector<cv::Point2d>& Points){
    for(int x = 0; x < lastPoints.size(); x++){
        if(GIOU(Points, lastPoints[x])) return true;
    }
    return false;
}

