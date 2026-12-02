#ifndef MINDVISION_HPP_
#define MINDVISION_HPP_

#include <iostream>
#include <opencv2/opencv.hpp>

#include "inc/CameraApi.h"
#include "sensors.hpp"

class Mindvision : public virtual sensors::BaseCamera {
public:
    explicit Mindvision(SerialPort &sp);
    ~Mindvision();

    void cameraInit() override {};
    void cameraInit_(int trigger_mode);
    bool is_hard_trigger_success();
    void set_trigger_mode(int trigger_mode);


private:
    void getImage() override;
    void assertSuccess(uint32_t status) override;
    void cameraModeChange(int now_mode, int my_color);
    void closeCamera();

    int camera_handle_;
    tSdkCameraCapbility camera_capbility_;
    tSdkFrameHead sFrameInfo_;
    BYTE *pbyBuffer = NULL;
    int channel = 3;
    unsigned char *g_pRgbBuffer = NULL;//处理后数据缓存区
    int now_mode = -1;
    int now_color = -1;
    bool camera_error = false;
};

#endif// MINDVISION_HPP_