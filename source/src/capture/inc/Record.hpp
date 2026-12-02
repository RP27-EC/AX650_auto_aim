#ifndef __RECORD_HPP__
#define __RECORD_HPP__

#include <iostream>
#include <opencv2/opencv.hpp>
#include "global/Struct.hpp"

class Record {
public:
    Record();
    ~Record();

    void writeMsg(CaptureInformation &);
    std::map<int, std::string> convertToOrderedMap(const SendData& data);
    std::map<int, std::string> convertToOrderedMap(const ECSData& data);
    

private:
    std::string video_path_;
    cv::VideoWriter videowriter_;
    std::ofstream *filelog_;
    bool create_path_ = false;
    cv::Size2i img_size_;
};

#endif //__RECORD_HPP__