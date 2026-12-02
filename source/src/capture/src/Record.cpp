#include "Record.hpp"
#include "function/function.hpp"
#include "global/Config.hpp"
#include <fstream>
#include <filesystem>


Record::Record() {
    this->video_path_ = function::getBagPath();
    this->img_size_ = cv::Size2i(J_SENSORS.config_["camera"]["width"],
                                     J_SENSORS.config_["camera"]["height"]);
}

Record::~Record() {
    this->filelog_->close();
    delete this->filelog_;
}

void Record::writeMsg(CaptureInformation &c_i) {
    if (!this->create_path_) {
        std::cout << "video path: " << this->video_path_ << std::endl;
        if (!std::filesystem::exists(video_path_)) {
            std::filesystem::create_directories(video_path_);
            std::cout << "目录创建成功: " << video_path_ << std::endl;
        }
        this->videowriter_.open(this->video_path_ + "video.avi",
                                cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), 60, this->img_size_, true);
        this->filelog_ = new std::ofstream(this->video_path_ + "log.txt");
        this->create_path_ = true;
    }
    if (c_i.cd.dune == 1) {
        this->videowriter_.write(std::move(c_i.img));   
    }
    std::string time = function::getLocalTime();
    std::map cd_ = this->convertToOrderedMap(c_i.cd);
    std::map vd_ = this->convertToOrderedMap(c_i.vd);
    *this->filelog_ << "--------------------------------------------------------time:    " << time << "     --------------------------------------------------------" << std::endl;
    for (const auto &entry: cd_) {
        *this->filelog_ << std::string(J_CAPTURE.config_["debug_info"]["car_data"][entry.first - 1]) << ": " << entry.second << " ";
    }
    *this->filelog_ << std::endl;
    for (const auto &entry: vd_) {
        *this->filelog_ << std::string(J_CAPTURE.config_["debug_info"]["vision_data"][entry.first - 1]) << ": " << entry.second << " ";
    }
    *this->filelog_ << std::endl;
}

std::map<int, std::string> Record::convertToOrderedMap(const SendData &data) {
    std::map<int, std::string> orderedMap;

    orderedMap[1] = std::to_string(data.mode);
    orderedMap[2] = std::to_string(data.yaw);
    orderedMap[3] = std::to_string(data.pitch);
    orderedMap[4] = std::to_string(data.is_find_target);
    orderedMap[5] = std::to_string(data.fire_cnt);
    orderedMap[6] = std::to_string(data.is_find_buff);
    orderedMap[7] = std::to_string(data.uix);
    orderedMap[8] = std::to_string(data.uiy);
    orderedMap[9] = std::to_string(data.detect_num);

    return orderedMap;
}


std::map<int, std::string> Record::convertToOrderedMap(const ECSData &data) {
    std::map<int, std::string> orderedMap;

    orderedMap[1] = std::to_string(data.mode);
    orderedMap[2] = std::to_string(data.yaw);
    orderedMap[3] = std::to_string(data.pitch);
    orderedMap[4] = std::to_string(data.roll);
    orderedMap[5] = std::to_string(data.v_yaw);
    orderedMap[6] = std::to_string(data.v_pitch);
    orderedMap[7] = std::to_string(data.v_x);
    orderedMap[8] = std::to_string(data.v_y);
    orderedMap[9] = std::to_string(data.my_color);
    orderedMap[10] = std::to_string(data.blood[0]);
    orderedMap[11] = std::to_string(data.blood[1]);
    orderedMap[12] = std::to_string(data.blood[2]);
    orderedMap[13] = std::to_string(data.blood[3]);
    orderedMap[14] = std::to_string(data.blood[4]);
    orderedMap[15] = std::to_string(data.blood[5]);
    orderedMap[16] = std::to_string(data.blood[6]);
    orderedMap[17] = std::to_string(data.blood[7]);
    orderedMap[18] = std::to_string(data.dune);

    return orderedMap;
}