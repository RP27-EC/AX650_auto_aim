#include <thread>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstring>

#include "hikrobot/HikRobot.hpp"
#include "hikrobot/fast_debayer.hpp"

#include <opencv2/opencv.hpp>

#include "function/function.hpp"

HikRobot::HikRobot(SerialPort &sp) : sensors::BaseCamera(sp) {}

HikRobot::~HikRobot() {
    this->closeCamera();
}

void HikRobot::cameraInit() {
    auto n_ret = MV_OK;

    memset(&this->stDeviceList_, 0, sizeof(MV_CC_DEVICE_INFO_LIST));

    n_ret = MV_CC_EnumDevices(MV_USB_DEVICE, &this->stDeviceList_);

    if (n_ret != MV_OK) {
        printf("MV_CC_EnumDevices fail for n_ret = [%x].\n", n_ret);
        return;
    }

    if (this->stDeviceList_.nDeviceNum > 0) {
        for (size_t i = 0; i < this->stDeviceList_.nDeviceNum; i++) {
            this->pDeviceInfo_ = this->stDeviceList_.pDeviceInfo[i];

            if (this->pDeviceInfo_ == nullptr) {
                break;
            }

            if (!this->createHandle()) {
                return;
            }

            if (!this->openCamera()) {
                return;
            }

            this->setEnumValue("TriggerMode", MV_TRIGGER_MODE_OFF);
            // 像素格式：bayer（默认，板端去拜耳）/ rgb（相机片上转 BGR8，若机型支持）。
            // 相机不支持 RGB 输出时设置失败，getImage 按实际帧格式回退处理。
            const auto pixel_format_node = J_SENSORS.config_["camera"]["hikrobot"]["pixel_format"];
            const std::string pixel_format = pixel_format_node.empty() ? "bayer" : (std::string) pixel_format_node;
            const auto debayer_node = J_SENSORS.config_["camera"]["hikrobot"]["debayer"];
            const std::string debayer_mode = debayer_node.empty() ? "mvs" : (std::string) debayer_node;
            std::cout << "[CAMERA] pixel_format=" << pixel_format << " debayer=" << debayer_mode
                      << std::endl;
            if (pixel_format == "rgb") {
                this->setEnumValue("PixelFormat", PixelType_Gvsp_BGR8_Packed);
            } else {
                this->setEnumValue("PixelFormat", PixelType_Gvsp_BayerRG8);
            }
            this->setEnumValue("ADCBitDepth", 0);
            // 显式设置采集帧率：相机自由模式会跑默认低帧率（板上实测仅 ~25.7fps），
            // 直接卡死整条检测链路。config/json/sensors.json 的 camera.hikrobot.fps 可调。
            const auto fps_node = J_SENSORS.config_["camera"]["hikrobot"]["fps"];
            const double fps = fps_node.empty() ? 150.0 : (double) fps_node;
            this->setBoolValue("AcquisitionFrameRateEnable", true);
            this->setFloatValue("AcquisitionFrameRate", fps);
            // 解除 USB 带宽限制（部分相机默认限速会压低帧率）；不支持该节点时仅打印警告。
            this->setIntValue("DeviceLinkThroughputLimit", 0);
            // 固定成像参数，避免自动曝光/白平衡随装甲颜色改变模型输入分布。
            this->setEnumValue("ExposureAuto", 0);
            this->setEnumValue("GainAuto", 0);
            this->setEnumValue("BalanceWhiteAuto", 0);
            // this->setFloatValue("AcquisitionFrameRate", 250.0);
            this->setResolution(-1, J_SENSORS.config_["camera"]["width"],
                                J_SENSORS.config_["camera"]["hikrobot"]["offset"]["width_offset"], -1,
                                J_SENSORS.config_["camera"]["height"],
                                J_SENSORS.config_["camera"]["hikrobot"]["offset"]["height_offset"]);
            setFloatValue("ExposureTime", J_SENSORS.config_["camera"]["hikrobot"]["exposure"]["normal"]);
            setFloatValue("Gain", J_SENSORS.config_["camera"]["hikrobot"]["gain"]["value"]);//0~16

            // 这些机型没有 BalanceRatioRed/Green/Blue 通用节点，必须使用 SDK 专用接口。
            MVCC_INTVALUE red_ratio{};
            MVCC_INTVALUE green_ratio{};
            MVCC_INTVALUE blue_ratio{};
            int red_ret = MV_CC_GetBalanceRatioRed(this->handle_, &red_ratio);
            int green_ret = MV_CC_GetBalanceRatioGreen(this->handle_, &green_ratio);
            int blue_ret = MV_CC_GetBalanceRatioBlue(this->handle_, &blue_ratio);
            if (green_ret == MV_OK && green_ratio.nCurValue > 0) {
                const auto &white_balance = J_SENSORS.config_["camera"]["hikrobot"]["white_balance"];
                const auto scaled_ratio = [&green_ratio](const MVCC_INTVALUE &info, double multiplier) {
                    double target = std::clamp(green_ratio.nCurValue * multiplier,
                                               static_cast<double>(info.nMin),
                                               static_cast<double>(info.nMax));
                    if (info.nInc > 0) {
                        target = info.nMin + std::round((target - info.nMin) / info.nInc) * info.nInc;
                        target = std::clamp(target, static_cast<double>(info.nMin),
                                            static_cast<double>(info.nMax));
                    }
                    return static_cast<unsigned int>(target);
                };
                if (red_ret == MV_OK) {
                    red_ret = MV_CC_SetBalanceRatioRed(this->handle_, scaled_ratio(
                            red_ratio, (double) white_balance["red"]));
                    if (red_ret != MV_OK) {
                        printf("MV_CC_SetBalanceRatioRed fail for n_ret = [%x].\n", red_ret);
                    }
                }
                if (blue_ret == MV_OK) {
                    blue_ret = MV_CC_SetBalanceRatioBlue(this->handle_, scaled_ratio(
                            blue_ratio, (double) white_balance["blue"]));
                    if (blue_ret != MV_OK) {
                        printf("MV_CC_SetBalanceRatioBlue fail for n_ret = [%x].\n", blue_ret);
                    }
                }
            } else {
                printf("MV_CC_GetBalanceRatioGreen fail or zero for n_ret = [%x], value = [%u].\n",
                       green_ret, green_ratio.nCurValue);
            }
            red_ret = MV_CC_GetBalanceRatioRed(this->handle_, &red_ratio);
            green_ret = MV_CC_GetBalanceRatioGreen(this->handle_, &green_ratio);
            blue_ret = MV_CC_GetBalanceRatioBlue(this->handle_, &blue_ratio);
            std::cout << "[CAMERA] ExposureAuto=" << this->getEnumValue("ExposureAuto")
                      << " GainAuto=" << this->getEnumValue("GainAuto")
                      << " BalanceWhiteAuto=" << this->getEnumValue("BalanceWhiteAuto")
                      << " ExposureTime=" << this->getFloatValue("ExposureTime")
                      << " Gain=" << this->getFloatValue("Gain")
                      << " FrameRate=" << this->getFloatValue("AcquisitionFrameRate")
                      << " FrameRateEnable=" << this->getBoolValue("AcquisitionFrameRateEnable")
                      << " ThroughputLimit=" << this->getIntValue("DeviceLinkThroughputLimit");
            if (red_ret == MV_OK && green_ret == MV_OK && blue_ret == MV_OK) {
                std::cout << " BalanceRatio[R/G/B]=" << red_ratio.nCurValue << '/'
                          << green_ratio.nCurValue << '/' << blue_ratio.nCurValue << std::endl;
            } else {
                std::cout << " BalanceRatioStatus[R/G/B]=[" << std::hex << red_ret << '/'
                          << green_ret << '/' << blue_ret << std::dec << ']' << std::endl;
            }
            if (!this->grapImage()) {
                return;
            }

            ++this->camera_size_;
        }
    } else {
        printf("No Devices Found.\n");
        return;
    }

    printf("Initialize %d camera(s).\n", this->camera_size_);
}

bool HikRobot::createHandle() {
    auto n_ret = MV_CC_CreateHandle(&this->handle_, this->pDeviceInfo_);

    if (n_ret != MV_OK) {
        printf("MV_CC_CreateHandle fail for n_ret = [%x].\n", n_ret);
        return false;
    }

    return true;
}

bool HikRobot::openCamera() {
    if (this->handle_ == nullptr) {
        return false;
    }

    auto n_ret = MV_CC_OpenDevice(this->handle_);

    if (n_ret != MV_OK) {
        printf("MV_CC_OpenDevice fail for n_ret = [%x].\n", n_ret);
        return false;
    }

    return true;
}

void HikRobot::closeCamera() {
    free(this->pData_);
    this->pData_ = nullptr;
    free(this->pBGR_);
    this->pBGR_ = nullptr;
    this->pBGR_capacity_ = 0;

    auto n_ret = MV_CC_StopGrabbing(this->handle_);

    if (n_ret != MV_OK) {
        printf("MV_CC_StopGrabbing fail for n_ret = [%x].\n", n_ret);
    }

    n_ret = MV_CC_CloseDevice(this->handle_);
    if (n_ret != MV_OK) {
        printf("MV_CC_CloseDevice fail for n_ret = [%x].\n", n_ret);
    }

    n_ret = MV_CC_DestroyHandle(this->handle_);
    if (n_ret != MV_OK) {
        printf("MV_CC_DestroyHandle fail for n_ret = [%x].\n", n_ret);
    }
}

unsigned int HikRobot::getIntValue(const char *key) {
    MVCC_INTVALUE value;
    auto n_ret = MV_CC_GetIntValue(this->handle_, key, &value);

    if (n_ret != MV_OK) {
        printf("MV_CC_GetIntValue fail for n_ret = [%x].\n", n_ret);
        return 0;
    }

    return value.nCurValue;
}

float HikRobot::getFloatValue(const char *key) {
    MVCC_FLOATVALUE value;
    auto n_ret = MV_CC_GetFloatValue(this->handle_, key, &value);

    if (n_ret != MV_OK) {
        printf("MV_CC_GetFloatValue fail for n_ret = [%x].\n", n_ret);
        return 0;
    }

    return value.fCurValue;
}

unsigned int HikRobot::getEnumValue(const char *key) {
    MVCC_ENUMVALUE value;
    auto n_ret = MV_CC_GetEnumValue(this->handle_, key, &value);

    if (n_ret != MV_OK) {
        printf("MV_CC_GetEnumValue fail for n_ret = [%x].\n", n_ret);
        return 0;
    }

    return value.nCurValue;
}

bool HikRobot::getBoolValue(const char *key) {
    bool value;
    auto n_ret = MV_CC_GetBoolValue(this->handle_, key, &value);

    if (n_ret != MV_OK) {
        printf("MV_CC_GetBoolValue fail for n_ret = [%x].\n", n_ret);
        return false;
    }

    return value;
}

MVCC_STRINGVALUE HikRobot::getStringValue(const char *key) {
    MVCC_STRINGVALUE value;
    auto n_ret = MV_CC_GetStringValue(this->handle_, key, &value);

    if (n_ret != MV_OK) {
        printf("MV_CC_GetStringValue fail for n_ret = [%x].\n", n_ret);
        return value;
    }

    return value;
}

void HikRobot::setTriggerMode() {
    auto n_ret = MV_CC_SetEnumValue(this->handle_, "TriggerMode", 0);

    if (n_ret != MV_OK) {
        printf("MV_CC_SetEnumValue fail for n_ret = [%x].\n", n_ret);
    }
}

void HikRobot::setIntValue(const char *key, unsigned int value) {
    auto n_ret = MV_CC_SetIntValue(this->handle_, key, value);

    if (n_ret != MV_OK) {
        printf("MV_CC_SetIntValue fail for n_ret = [%x].\n", n_ret);
    }
}

void HikRobot::setFloatValue(const char *key, float value) {
    auto n_ret = MV_CC_SetFloatValue(this->handle_, key, value);

    if (n_ret != MV_OK) {
        printf("MV_CC_SetFloatValue fail for n_ret = [%x].\n", n_ret);
    }
}

void HikRobot::setEnumValue(const char *key, unsigned int value) {
    auto n_ret = MV_CC_SetEnumValue(this->handle_, key, value);

    if (n_ret != MV_OK) {
        printf("MV_CC_SetEnumValue fail for n_ret = [%x].\n", n_ret);
    }
}

void HikRobot::setBoolValue(const char *key, bool value) {
    auto n_ret = MV_CC_SetBoolValue(this->handle_, key, value);

    if (n_ret != MV_OK) {
        printf("MV_CC_SetBoolValue fail for n_ret = [%x].\n", n_ret);
    }
}

void HikRobot::setResolution(
        int max_width,
        int roi_width,
        int roi_width_offset,
        int max_height,
        int roi_height,
        int roi_height_offset) {
    auto n_ret = MV_OK;
    if (this->camera_state_ >= Camera_State::GRABBING) {
        printf("Stop grabbing first.\n");

        if (this->pData_ != nullptr)
            free(this->pData_);


        n_ret = MV_CC_StopGrabbing(this->handle_);

        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    if (n_ret != MV_OK) {
        printf("MV_CC_StopGrabbing fail for n_ret = [%x].\n", n_ret);
        return;
    }

    this->setIntValue("Width", roi_width);
    this->setIntValue("OffsetX", roi_width_offset);

    this->setIntValue("Height", roi_height);
    this->setIntValue("OffsetY", roi_height_offset);

    if (this->camera_state_ >= Camera_State::GRABBING) {
        this->grapImage();
    }
}

bool HikRobot::grapImage() {
    auto n_ret = MV_CC_StartGrabbing(this->handle_);
    if (n_ret != MV_OK) {
        printf("MV_CC_StartGrabbing fail for n_ret = [%x].\n", n_ret);
        return false;
    }

    MV_FRAME_OUT stOutFrame;
    memset(&stOutFrame, 0, sizeof(MV_FRAME_OUT));

    n_ret = MV_CC_GetIntValue(this->handle_, "PayloadSize", &this->stParam_);
    if (n_ret != MV_OK) {
        printf("MV_CC_GetIntValue fail for n_ret = [%x].\n", n_ret);
        return false;
    }

    memset(&this->stImageInfo_, 0, sizeof(MV_FRAME_OUT_INFO_EX));

    this->pData_ = (unsigned char *) malloc(sizeof(unsigned char) * this->stParam_.nCurValue);

    this->nDataSize_ = this->stParam_.nCurValue;

    this->camera_state_ = Camera_State::GRABBING;

    return true;
}

void HikRobot::cameraModeChange(int now_mode, int my_color) {
    if (now_mode == this->pre_mode_ && my_color == this->pre_my_color_) {
        return;
    }
    if ((now_mode == AIM || now_mode == OUTPOST || now_mode == HITHERO) && (now_mode != this->pre_mode_ || my_color != this->pre_my_color_)) {
        if (my_color == 0) {
            std::cout << "Target color filter: RED (my_color=0)." << std::endl;
            float val = J_SENSORS.config_["camera"]["hikrobot"]["exposure"]["red_exposure"];
            setFloatValue("Gain", J_SENSORS.config_["camera"]["hikrobot"]["gain"]["value"]);//0~16
            std::cout << "val = " << val << std::endl;
            this->setFloatValue("ExposureTime", val);
        } else if (my_color == 1) {
            std::cout << "Target color filter: BLUE (my_color=1)." << std::endl;
            float val = J_SENSORS.config_["camera"]["hikrobot"]["exposure"]["blue_exposure"];
            setFloatValue("Gain", J_SENSORS.config_["camera"]["hikrobot"]["gain"]["value"]);//0~16
            std::cout << "val = " << val << std::endl;
            this->setFloatValue("ExposureTime", val);
        }
    } else if ((now_mode == SMALL_BUFF || now_mode == BIG_BUFF) && (now_mode != this->pre_mode_ || my_color != this->pre_my_color_)) {
        if (my_color == 0) {
            std::cout << "Target color filter: RED (my_color=0)." << std::endl;
            float val = J_SENSORS.config_["camera"]["hikrobot"]["exposure"]["red_buff_exposure"];
            setFloatValue("Gain", 0);//0~16
            std::cout << "val = " << val << std::endl;
            this->setFloatValue("ExposureTime", val);
        } else if (my_color == 1) {
            std::cout << "Target color filter: BLUE (my_color=1)." << std::endl;
            float val = J_SENSORS.config_["camera"]["hikrobot"]["exposure"]["blue_buff_exposure"];
            setFloatValue("Gain", 0);//0~16
            std::cout << "val = " << val << std::endl;
            this->setFloatValue("ExposureTime", val);
        }
    } else {
        if (my_color == 0) {
            std::cout << "Target color filter: RED (my_color=0)." << std::endl;
            float val = J_SENSORS.config_["camera"]["hikrobot"]["exposure"]["red_exposure"];
            setFloatValue("Gain", J_SENSORS.config_["camera"]["hikrobot"]["gain"]["value"]);//0~16
            std::cout << "val = " << val << std::endl;
            this->setFloatValue("ExposureTime", val);
        } else if (my_color == 1) {
            std::cout << "Target color filter: BLUE (my_color=1)." << std::endl;
            float val = J_SENSORS.config_["camera"]["hikrobot"]["exposure"]["blue_exposure"];
            setFloatValue("Gain", J_SENSORS.config_["camera"]["hikrobot"]["gain"]["value"]);//0~16
            std::cout << "val = " << val << std::endl;
            this->setFloatValue("ExposureTime", val);
        }
    }
    this->pre_mode_ = now_mode;
    this->pre_my_color_ = my_color;
}

void HikRobot::assertSuccess(uint32_t status) {
    if (status != MV_OK) {
        printf("Camera_Error: %x\n", status);
        this->closeCamera();
        return;
    }
}

void HikRobot::getImage() {
    ECSData car_data{};
    if (this->sp_.enabled()) {
        while (!this->sp_.receive(car_data)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        car_data.roll += 83.0;
    } else {
        const auto debug = J_SENSORS.config_["offline_debug"];
        car_data.mode = debug.empty() ? AIM : (int) debug["mode"];
        car_data.my_color = debug.empty() ? 0 : (int) debug["my_color"];
        car_data.yaw = debug.empty() ? 4096.0 : (double) debug["yaw"];
        car_data.pitch = debug.empty() ? 4096.0 : (double) debug["pitch"];
        car_data.roll = debug.empty() ? 4096.0 : (double) debug["roll"];
    }

    this->cameraModeChange(car_data.mode, (int) car_data.my_color);
    // std::cout << "car_yaw: " << car_data.yaw << "  "
    // << "car_pitch: " << car_data.pitch << "  "
    // << "car_roll: " << car_data.roll << "  "
    // << "mode: " << (int)car_data.mode << "  "
    // << "v_yaw: " << car_data.v_yaw << "  "
    // << "v_pitch: " << car_data.v_pitch << "  "
    // << "car_vx: " << car_data.v_x << "  "
    // << "car_vy: " << car_data.v_y << "  "
    // << "my_color: " << (int)car_data.my_color << "  "
    // << "blood0: : " << (int)car_data.blood[0] << "  "
    // << "blood1: " << (int)car_data.blood[1] << "  "
    // << "blood2: " << (int)car_data.blood[2] << "  "
    // << "blood3: " << (int)car_data.blood[3] << "  "
    // << "blood4: " << (int)car_data.blood[4] << "  "
    // << "blood5: " << (int)car_data.blood[5] << "  "
    // << "blood6: " << (int)car_data.blood[6] << "  "
    // << "blood7: " << (int)car_data.blood[7] << "  "
    // << "dune: " << (int)car_data.dune << std::endl;


    this->message_.cd = car_data;
    this->message_.timestamp = function::getNowTimestamp();
    const bool perf_enabled = std::getenv("RP_PERF") != nullptr;
    static std::uint64_t wait_us = 0, convert_us = 0, clone_us = 0;
    static unsigned long stat_frames = 0;
    static auto stat_start = std::chrono::steady_clock::now();
    const auto t_wait_begin = std::chrono::steady_clock::now();
    while (MV_CC_GetOneFrameTimeout(this->handle_, this->pData_, this->nDataSize_, &this->stImageInfo_, 1000) != MV_OK) {
        this->message_.timestamp = function::getNowTimestamp();
    }
    const auto t_wait_end = std::chrono::steady_clock::now();

    // 缓冲按需分配一次并复用，消除每帧 free/malloc（4.6MB 级）造成的
    // mmap 抖动与页故障——延迟抖动的常见来源。
    const size_t need =
            static_cast<size_t>(this->stImageInfo_.nWidth) * this->stImageInfo_.nHeight * 4 +
            2048;
    if (this->pBGR_ == nullptr || this->pBGR_capacity_ < need) {
        free(this->pBGR_);
        this->pBGR_capacity_ = need;
        this->pBGR_ = static_cast<unsigned char *>(malloc(need));
        if (this->pBGR_ == nullptr) {
            this->pBGR_capacity_ = 0;
            printf("Failed to malloc for pBGR_.\n");
            return;
        }
    }

    if (this->stImageInfo_.enPixelType == PixelType_Gvsp_BGR8_Packed) {
        // 相机直出 RGB（config 的 camera.hikrobot.pixel_format="rgb"）：
        // 跳过去拜耳，直接拷贝。不支持 RGB 输出的机型设置会失败，落回 Bayer 分支。
        std::memcpy(this->pBGR_, this->pData_,
                    static_cast<size_t>(this->stImageInfo_.nWidth) * this->stImageInfo_.nHeight *
                            3);
    } else if (this->stImageInfo_.enPixelType == PixelType_Gvsp_BayerRG8) {
        const auto debayer_node = J_SENSORS.config_["camera"]["hikrobot"]["debayer"];
        const std::string debayer_mode = debayer_node.empty() ? "mvs" : (std::string) debayer_node;
        if (debayer_mode == "neon") {
            // 快速 NEON 双线性去拜耳（RGGB→BGR8），比 MVS 软件转换快数倍。
            fast_debayer::bayerRG8ToBGR8(this->pData_, this->stImageInfo_.nWidth,
                                         this->stImageInfo_.nHeight, this->pBGR_);
        } else {
            MV_CC_PIXEL_CONVERT_PARAM stConvertParam;
            stConvertParam.nWidth = this->stImageInfo_.nWidth;
            stConvertParam.nHeight = this->stImageInfo_.nHeight;
            stConvertParam.pSrcData = this->pData_;
            stConvertParam.nSrcDataLen = this->stImageInfo_.nFrameLen;
            stConvertParam.enSrcPixelType = this->stImageInfo_.enPixelType;
            stConvertParam.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
            stConvertParam.pDstBuffer = this->pBGR_;
            stConvertParam.nDstBufferSize = static_cast<unsigned int>(this->pBGR_capacity_);
            auto n_ret = MV_CC_ConvertPixelType(this->handle_, &stConvertParam);
            if (n_ret != MV_OK) {
                printf("MV_CC_ConvertPixelType fail for n_ret = [%x].\n", n_ret);
                return;
            }
        }
    } else {
        printf("Unsupported PixelType.\n");
        return;
    }
    const auto t_convert_end = std::chrono::steady_clock::now();
    this->message_.img = cv::Mat(this->stImageInfo_.nHeight, this->stImageInfo_.nWidth, CV_8UC3, this->pBGR_).clone();
    const auto t_clone_end = std::chrono::steady_clock::now();

    // 接收路径分阶段打点（RP_PERF=1）：wait=等相机帧，convert=去拜耳/直出拷贝，
    // clone=深拷贝进消息。首帧打印实际尺寸与像素格式，便于核对 ROI 与 RGB 直出是否生效。
    static bool printed_frame_info = false;
    if (perf_enabled && !printed_frame_info) {
        printf("[CAMERA] frame=%ux%u len=%u pixel_type=%d\n", this->stImageInfo_.nWidth,
               this->stImageInfo_.nHeight, this->stImageInfo_.nFrameLen,
               static_cast<int>(this->stImageInfo_.enPixelType));
        printed_frame_info = true;
    }
    if (perf_enabled) {
        const auto us = [](const auto &a, const auto &b) {
            return std::chrono::duration_cast<std::chrono::microseconds>(b - a).count();
        };
        wait_us += static_cast<std::uint64_t>(us(t_wait_begin, t_wait_end));
        convert_us += static_cast<std::uint64_t>(us(t_wait_end, t_convert_end));
        clone_us += static_cast<std::uint64_t>(us(t_convert_end, t_clone_end));
        ++stat_frames;
        if (stat_frames % 60 == 0) {
            const auto now = std::chrono::steady_clock::now();
            const double seconds = std::chrono::duration<double>(now - stat_start).count();
            printf("[CAMERA] frames=%lu fps=%.1f wait_ms=%.2f convert_ms=%.2f clone_ms=%.2f\n",
                   stat_frames, seconds > 0 ? 60.0 / seconds : 0.0,
                   wait_us / 1000.0 / stat_frames, convert_us / 1000.0 / stat_frames,
                   clone_us / 1000.0 / stat_frames);
            wait_us = convert_us = clone_us = 0;
            stat_frames = 0;
            stat_start = now;
        }
    }
}
