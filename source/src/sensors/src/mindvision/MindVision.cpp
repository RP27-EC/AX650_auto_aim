#include <thread>

#include "mindvision/MindVision.hpp"

#include "function/function.hpp"

Mindvision::Mindvision(SerialPort &sp) : sensors::BaseCamera(sp) {}

Mindvision::~Mindvision() {
    this->closeCamera();
}

void Mindvision::closeCamera() {
    std::cout << "Camera close." << std::endl;
    CameraUnInit(this->camera_handle_);
    free(g_pRgbBuffer);
}

void Mindvision::cameraInit_(int trigger_mode) {
    CameraSdkInit(1);
    tSdkCameraDevInfo camera_enum_lister;
    int camera_count = 1;
    int camera_status = -1;

    camera_status = CameraEnumerateDevice(&camera_enum_lister, &camera_count);
    std::cout << "Camera counts: " << camera_count << std::endl;

    if (camera_count == 0) {
        std::cout << "No camera found." << std::endl;
        return;
    }

    // init camera
    camera_status = CameraInit(&camera_enum_lister, -1, -1, &this->camera_handle_);
    std::cout << "Camera status: " << camera_status << std::endl;
    if (camera_status != CAMERA_STATUS_SUCCESS) {
        std::cout << "Camera init failed." << std::endl;
        return;
    }

    // get camera capability
    CameraGetCapability(this->camera_handle_, &this->camera_capbility_);

    g_pRgbBuffer = (unsigned char *) malloc(this->camera_capbility_.sResolutionRange.iHeightMax *
                                            this->camera_capbility_.sResolutionRange.iWidthMax *
                                            3);

    CameraSetTriggerMode(this->camera_handle_, trigger_mode);
    if (trigger_mode == 2) {
        CameraSetExtTrigSignalType(this->camera_handle_, 0);
    }

    double exposure = 0;
    double ExposureTime = J_SENSORS.config_["camera"]["mindvision"]["exposure"]["normal"];
    // set exposure time
    CameraSetAeState(this->camera_handle_, FALSE);
    CameraSetExposureTime(this->camera_handle_, ExposureTime);
    camera_status = CameraGetExposureTime(this->camera_handle_, &exposure);
    std::cout << "曝光时间为:  " << exposure << std::endl;
    // set gamma
    int gama = 0;
    camera_status = CameraSetGamma(this->camera_handle_, 100);
    camera_status = CameraGetGamma(this->camera_handle_, &gama);
    std::cout << "伽马值为:  " << gama << std::endl;

    int r = J_SENSORS.config_["camera"]["mindvision"]["gain"]["r"];
    int g = J_SENSORS.config_["camera"]["mindvision"]["gain"]["g"];
    int b = J_SENSORS.config_["camera"]["mindvision"]["gain"]["b"];
    CameraSetGain(this->camera_handle_, r, g, b);

    // set saturation
    int width = (int) J_SENSORS.config_["camera"]["width"];
    int height = (int) J_SENSORS.config_["camera"]["height"];
    std::cout << "width : " << width << " height : " << height << std::endl;
    tSdkImageResolution pImageResolution = *camera_capbility_.pImageSizeDesc;
    pImageResolution.iIndex = 0xff;// 表示自定义分辨率（roi）
    pImageResolution.iHeight = height;
    pImageResolution.iHeightFOV = height;
    pImageResolution.iVOffsetFOV = 0;
    pImageResolution.iHOffsetFOV = 0;
    pImageResolution.iWidth = width;
    pImageResolution.iWidthFOV = width;
    camera_status = CameraSetImageResolution(this->camera_handle_, &pImageResolution);

    if (camera_capbility_.sIspCapacity.bMonoSensor) {
        channel = 1;
        CameraSetIspOutFormat(this->camera_handle_, CAMERA_MEDIA_TYPE_MONO8);
    } else {
        channel = 3;
        CameraSetIspOutFormat(this->camera_handle_, CAMERA_MEDIA_TYPE_BGR8);
    }

    CameraPlay(this->camera_handle_);
    struct tm *newtime;
    char tmpbuf[128];
    time_t test;
    time(&test);
    newtime = localtime(&test);
    strftime(tmpbuf, 128, "%c", newtime);
    std::cout << "起始时间: " << tmpbuf << std::endl;
}

extern bool camera_error;
void Mindvision::getImage() {
    ECSData car_data;
    while (1) {
        now_time_ = std::chrono::high_resolution_clock::now();
        receive_dt = now_time_ - last_time_;
        if (receive_dt.count() > 4.0) {
            last_time_ = now_time_;
            break;
        }
    }
    while (!this->sp_.receive(car_data)) {
        std::cout << "------------------------------------";
    }
    std::cout << "yaw: " << car_data.yaw << std::endl;
    std::cout << "pitch: " << car_data.pitch << std::endl;
    std::cout << "roll: " << car_data.roll << std::endl;
    // std::cout << "yaw: " << car_data.yaw << std::endl;
    // std::cout << "yaw: " << car_data.yaw << std::endl;
    // car_data.pitch = 4096.0;
    // car_data.yaw = 4096.0;
    // car_data.roll = 4096.0;
    // car_data.v_pitch = 0;
    // car_data.v_yaw = 0;
    car_data.mode = 3;
    // car_data.my_color = 1;
    // car_data.dune = 1;
    this->message_.cd = car_data;
    this->message_.timestamp = function::getNowTimestamp();

There:
    int status = -1;
    status = CameraGetImageBufferPriority(this->camera_handle_, &sFrameInfo_, &pbyBuffer, 1000, 2);
    if (status == CAMERA_STATUS_SUCCESS) {
        status = CameraImageProcess(this->camera_handle_, pbyBuffer, g_pRgbBuffer, &sFrameInfo_);
        if (status != CAMERA_STATUS_SUCCESS) {
            std::cout << "API: CameraImageProcess failed: " << status << std::endl;
        }
        this->message_.img = cv::Mat(
                                     cv::Size(sFrameInfo_.iWidth, sFrameInfo_.iHeight),
                                     sFrameInfo_.uiMediaType == CAMERA_MEDIA_TYPE_MONO8 ? CV_8UC1 : CV_8UC3,
                                     g_pRgbBuffer)
                                     .clone();

        status = CameraReleaseImageBuffer(this->camera_handle_, pbyBuffer);
        if (status != CAMERA_STATUS_SUCCESS) {
            std::cout << "API: CameraReleaseImageBuffer failed: " << status << std::endl;
        }
        sFrameInfo_.uiTimeStamp;
    } else {
        std::cout << "API: CameraGetImageBuffer failed: " << status << std::endl;
        struct tm *newtime;
        char tmpbuf[128];
        time_t test;
        time(&test);
        newtime = localtime(&test);
        strftime(tmpbuf, 128, "%c", newtime);
        std::cout << tmpbuf << "相机异常状态" << std::endl;
        CameraUnInit(this->camera_handle_);
        free(g_pRgbBuffer);
        cv::waitKey(200);
        if (status == -12) {
            camera_error = true;
            int trigger_mode = 0;
            cameraInit_(trigger_mode);
            if (!is_hard_trigger_success()) {
                trigger_mode = 0;
                CameraSetAeState(this->camera_handle_, FALSE);
                CameraSetTriggerMode(this->camera_handle_, 0);
            }
            int tmp_mode;
            CameraGetTriggerMode(this->camera_handle_, &tmp_mode);
            CameraSetExtTrigSignalType(this->camera_handle_, 0);
            goto There;
        } else {
            printf("相机异常状态\n");
            return;
        }
    }
}

void Mindvision::cameraModeChange(int now_mode, int my_color) {
    if (now_mode == now_mode && my_color == now_color) {
        return;
    }

    if ((now_mode == AIM || now_mode == OUTPOST || now_mode == HITHERO) && (now_mode != this->pre_mode_ || my_color != this->pre_my_color_)) {
        CameraSetTriggerMode(this->camera_handle_, 0);
        CameraSetAeState(this->camera_handle_, FALSE);
        CameraSetExtTrigSignalType(this->camera_handle_, 0);
        if (my_color == 0) {
            std::cout << "Detect Red." << std::endl;
            double val = J_SENSORS.config_["camera"]["mindvision"]["exposure"]["normal"];
            CameraSetExposureTime(this->camera_handle_, val);
        } else if (my_color == 1) {
            std::cout << "Detect Blue." << std::endl;
            double val = J_SENSORS.config_["camera"]["mindvision"]["exposure"]["blue_exposure"];
            CameraSetExposureTime(this->camera_handle_, val);
        }
    } else if ((now_mode == SMALL_BUFF || now_mode == BIG_BUFF) && (now_mode != this->pre_mode_ || my_color != this->pre_my_color_)) {
        CameraSetTriggerMode(this->camera_handle_, 0);
        CameraSetAeState(this->camera_handle_, FALSE);
        CameraSetExtTrigSignalType(this->camera_handle_, 0);
        if (my_color == 0) {
            std::cout << "Detect Red." << std::endl;
            float val = J_SENSORS.config_["camera"]["mindvision"]["exposure"]["red_buff_exposure"];
            std::cout << "val = " << val << std::endl;
            CameraSetExposureTime(this->camera_handle_, val);
        } else if (my_color == 1) {
            std::cout << "Detect Blue." << std::endl;
            float val = J_SENSORS.config_["camera"]["mindvision"]["exposure"]["blue_buff_exposure"];
            std::cout << "val = " << val << std::endl;
            CameraSetExposureTime(this->camera_handle_, val);
        }
    } else {
        CameraSetTriggerMode(this->camera_handle_, 0);
        CameraSetAeState(this->camera_handle_, FALSE);
        CameraSetExtTrigSignalType(this->camera_handle_, 0);
        if (my_color == 0) {
            std::cout << "Detect Red." << std::endl;
            double val = J_SENSORS.config_["camera"]["mindvision"]["exposure"]["normal"];
            CameraSetExposureTime(this->camera_handle_, val);
        } else if (my_color == 1) {
            std::cout << "Detect Blue." << std::endl;
            double val = J_SENSORS.config_["camera"]["mindvision"]["exposure"]["blue_exposure"];
            CameraSetExposureTime(this->camera_handle_, val);
        }
    }
    this->pre_mode_ = now_mode;
    this->pre_my_color_ = my_color;
}

bool Mindvision::is_hard_trigger_success() {
    int status = -1;
    status = CameraGetImageBufferPriority(this->camera_handle_, &sFrameInfo_, &pbyBuffer, 1000, 2);
    status = CameraReleaseImageBuffer(this->camera_handle_, pbyBuffer);
    if (status != CAMERA_STATUS_SUCCESS) {
        std::cout << "API: CameraReleaseImageBuffer failed: " << status << std::endl;
    }
    return status == CAMERA_STATUS_SUCCESS;
}

void Mindvision::assertSuccess(uint32_t status) {
    if (status != CAMERA_STATUS_SUCCESS) {
        std::cout << "API: CameraImageProcess failed: " << status << std::endl;
    }
}

void Mindvision::set_trigger_mode(int trigger_mode) {
    CameraSetTriggerMode(this->camera_handle_, trigger_mode);
    if (trigger_mode == 2) {
        // 设置硬触发的触发方式
        CameraSetExtTrigSignalType(this->camera_handle_, 0);
    }
}