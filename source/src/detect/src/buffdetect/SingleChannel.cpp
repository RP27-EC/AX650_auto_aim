#include "buffdetect/SingleChannel.h"
using namespace cv;
using namespace std;
void SingleChannel::_setParameters() {
    //现在这两个参数不用了,而且gray比br通道阈值低，没意义
    _THRESH_GRAY = 50;
    _THRESH_BR = 78;
}

SingleChannel::SingleChannel() {
    _setParameters();
}


void SingleChannel::getMaskNew(Mat frame, Mat &mask, bool anti_buff) {
    #ifdef IN_HOME
        //--Param--
        int blue_gray_thre = (int) J_BUFF.config_["buff"]["single_channel"]["BLUE_GRAY_THRE_IN_HOME"];
        int blue_minus_thre = (int) J_BUFF.config_["buff"]["single_channel"]["BLUE_MINUS_THRE_IN_HOME"];
        int blue_open_size = (int) J_BUFF.config_["buff"]["single_channel"]["BLUE_OPEN_SIZE_IN_HOME"];
        int blue_dilate_size = (int) J_BUFF.config_["buff"]["single_channel"]["BLUE_DILATE_SIZE_IN_HOME"];
        int red_gray_thre = (int) J_BUFF.config_["buff"]["single_channel"]["RED_GRAY_THRE_IN_HOME"];
        int red_minus_thre = (int) J_BUFF.config_["buff"]["single_channel"]["RED_MINUS_THRE_IN_HOME"];
        int red_open_size = (int) J_BUFF.config_["buff"]["single_channel"]["RED_OPEN_SIZE_IN_HOME"];
        int red_dilate_size = (int) J_BUFF.config_["buff"]["single_channel"]["RED_DILATE_SIZE_IN_HOME"];
    #else
        //     --Param in bisai
        cv::GaussianBlur(frame, frame, cv::Size(5, 5), 0, 0);
        int blue_gray_thre = (int) J_BUFF.config_["buff"]["single_channel"]["BLUE_GRAY_THRE"];
        int blue_minus_thre = (int) J_BUFF.config_["buff"]["single_channel"]["BLUE_MINUS_THRE"];
        int blue_open_size = (int) J_BUFF.config_["buff"]["single_channel"]["BLUE_OPEN_SIZE"];
        int blue_dilate_size = (int) J_BUFF.config_["buff"]["single_channel"]["BLUE_DILATE_SIZE"];
        int red_gray_thre = (int) J_BUFF.config_["buff"]["single_channel"]["RED_GRAY_THRE"];
        int red_minus_thre = (int) J_BUFF.config_["buff"]["single_channel"]["RED_MINUS_THRE"];
        int red_open_size = (int) J_BUFF.config_["buff"]["single_channel"]["RED_OPEN_SIZE"];
        int red_dilate_size = (int) J_BUFF.config_["buff"]["single_channel"]["RED_DILATE_SIZE"];
    #endif

    Mat BR, gray, gray_mask, BR_dialte, gray_erode;
    std::vector<Mat> BGR;
    static Mat open_element, dilate_element;
    if (is_red == 1) {
        open_element = getStructuringElement(MORPH_RECT, cv::Size(red_open_size, red_open_size));      //3
        dilate_element = getStructuringElement(MORPH_RECT, cv::Size(red_dilate_size, red_dilate_size));//3
    } else {
        open_element = getStructuringElement(MORPH_RECT, cv::Size(blue_open_size, blue_open_size));      //3
        dilate_element = getStructuringElement(MORPH_RECT, cv::Size(blue_dilate_size, blue_dilate_size));//3
    }

    split(frame, BGR);
    //用单通道
    gray = (is_red == 1) ? (BGR[2]) : (BGR[0]);
    if (is_red == 1) {
        threshold(gray, gray_mask, red_gray_thre, 255, cv::THRESH_BINARY);
        // morphologyEx(gray_mask, gray_mask, cv::MORPH_OPEN, open_element);
    } else {
        threshold(gray, gray_mask, blue_gray_thre, 255, cv::THRESH_BINARY);
        // morphologyEx(gray_mask, gray_mask, cv::MORPH_OPEN, open_element);
    }

    BR = (is_red == 1) ? (BGR[2] - BGR[0]) : (BGR[0] - BGR[2]);
    if (is_red == 1) {
        threshold(BR, mask, red_minus_thre, 255, cv::THRESH_BINARY);// 通过红蓝通道相减识别
        // morphologyEx(mask, mask, cv::MORPH_OPEN, open_element);
    } else {
        threshold(BR, mask, blue_minus_thre, 255, cv::THRESH_BINARY);// 通过红蓝通道相减识别
        // morphologyEx(mask, mask, cv::MORPH_OPEN, open_element);
    }

#ifdef showing
    namedWindow("gray_mask",cv::WINDOW_NORMAL);
    namedWindow("minus",cv::WINDOW_NORMAL);
    namedWindow("combine",cv::WINDOW_NORMAL);

    imshow("gray_mask",gray_mask);
    imshow("minus",mask);
#endif
#ifdef IN_HOME
    mask = gray_mask;
#else
    mask &= gray_mask;//使用与操作
#endif
    morphologyEx(mask, mask, cv::MORPH_DILATE, dilate_element);
    cv::erode(mask, mask, open_element);
#ifdef showing
    imshow("combine", mask);
    waitKey(1);

#endif
}