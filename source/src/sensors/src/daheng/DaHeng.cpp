// #include <thread>

// #include "daheng/inc/DxImageProc.h"

// #include "daheng/DaHeng.hpp"
// #include "function/function.hpp"
// #include "global/Config.hpp"
// DaHeng::DaHeng(SerialPort &sp) : BaseCamera(sp) {}

// DaHeng::~DaHeng() {
//     GXCloseDevice(this->hDevice_);
//     GXCloseLib();
// }

// void DaHeng::cameraInit() {
//     GX_STATUS status = GX_STATUS_SUCCESS;
//     this->assertSuccess(status);

//     GX_OPEN_PARAM stOpenParam;
//     uint32_t nDeviceNum = 0;

//     std::cout << "主相机初始化中......" << std::endl;

//     status = GXCloseLib();
//     this->assertSuccess(status);

//     status = GXInitLib();


//     if (status != GX_STATUS_SUCCESS) {
//         std::cout << "初始化失败" << std::endl;
//         return;
//     }

//     status = GXUpdateDeviceList(&nDeviceNum, 1000);

//     if ((status != GX_STATUS_SUCCESS) || (nDeviceNum <= 0)) {
//         std::cout << "没有找到设备" << std::endl;
//         return;
//     }

//     stOpenParam.accessMode = GX_ACCESS_EXCLUSIVE;
//     stOpenParam.openMode = GX_OPEN_INDEX;
//     stOpenParam.pszContent = (char *) "1";

//     status = GXOpenDevice(&stOpenParam, &this->hDevice_);

//     if (status == GX_STATUS_SUCCESS) {
//         //设置采集模式为连续采集
//         status = GXSetEnum(this->hDevice_, GX_ENUM_ACQUISITION_MODE, GX_ACQ_MODE_CONTINUOUS);
//         this->assertSuccess(status);
//         ////DUBUG_CHANGE_EXPOSURE
//         float val = J_SENSORS.config_["camera"]["daheng"]["exposure"]["normal"];
//         std::cout << "val = " << val << std::endl;
//         status = GXSetFloat(this->hDevice_, GX_FLOAT_EXPOSURE_TIME, val);
//         if (status == GX_STATUS_SUCCESS) {
//             std::cout << "设置后曝光值：" << val << std::endl;
//             this->assertSuccess(status);
//         } else {
//             std::cout << "SET_EXPOSURE_FAIL: " << status << std::endl;
//         }

//         status = GXSetInt(
//                 this->hDevice_,
//                 GX_INT_HEIGHT,
//                 (int) J_SENSORS.config_["camera"]["height"]);
//         this->assertSuccess(status);

//         status = GXSetInt(
//                 this->hDevice_,
//                 GX_INT_WIDTH,
//                 (int) J_SENSORS.config_["camera"]["width"]);

//         this->assertSuccess(status);

//         status = GXSetInt(
//                 this->hDevice_,
//                 GX_INT_OFFSET_Y,
//                 (int) J_SENSORS.config_["camera"]["daheng"]["offset"]["v_offset"]);

//         this->assertSuccess(status);

//         //GAIN_SET
//         status = GXSetEnum(this->hDevice_, GX_ENUM_GAIN_SELECTOR, GX_GAIN_SELECTOR_ALL);
//         if (status == GX_STATUS_SUCCESS) {
//             std::cout << "set_gain_succeed " << std::endl;
//             this->assertSuccess(status);
//         } else {
//             std::cout << "增益_SELECT_fail:  " << status << std::endl;
//         }

//         status = GXSetFloat(
//                 this->hDevice_,
//                 GX_FLOAT_GAIN,
//                 J_SENSORS.config_["camera"]["daheng"]["gain"]["value"]);

//         if (status == GX_STATUS_SUCCESS) {
//             std::cout << "set_gain_succeed_ggg " << std::endl;
//             this->assertSuccess(status);
//         } else {
//             std::cout << "增益 fail:  " << status << std::endl;
//         }


//         status = GXSetEnum(this->hDevice_, GX_ENUM_BALANCE_RATIO_SELECTOR, GX_BALANCE_RATIO_SELECTOR_RED);
//         if (status == GX_STATUS_SUCCESS) {
//             std::cout << "set_whitebalance_succeed " << std::endl;
//             this->assertSuccess(status);
//         } else {
//             std::cout << "whitebalance_SELECT_fail:  " << status << std::endl;
//         }

//         status = GXSetFloat(
//                 this->hDevice_,
//                 GX_FLOAT_BALANCE_RATIO,
//                 J_SENSORS.config_["camera"]["daheng"]["white_balance"]["red"]);

//         if (status == GX_STATUS_SUCCESS) {
//             std::cout << "set_whitebalance_succeed_ggg " << std::endl;
//             this->assertSuccess(status);
//         } else {
//             std::cout << "whitebalance fail:  " << status << std::endl;
//         }


//         //设置触发开关为OFF
//         status = GXSetEnum(this->hDevice_, GX_ENUM_TRIGGER_MODE, GX_TRIGGER_MODE_OFF);

//         this->assertSuccess(status);
//         //发送开采命令
//         status = GXSendCommand(this->hDevice_, GX_COMMAND_ACQUISITION_START);

//         if (status != GX_STATUS_SUCCESS) {
//             //发送停采命令
//             std::cout << "Camera_Error: " << status << std::endl;
//             status = GXSendCommand(this->hDevice_, GX_COMMAND_ACQUISITION_STOP);
//             this->assertSuccess(status);

//             //注销采集回调
//             status = GXUnregisterCaptureCallback(this->hDevice_);
//             this->assertSuccess(status);

//             //在结束的时候调用GXCLoseLib()释放资源
//             status = GXCloseDevice(this->hDevice_);
//             this->assertSuccess(status);

//             status = GXCloseLib();
//             this->assertSuccess(status);

//             close(-1);
//             exit(-1);
//         }
//     }
// }

// void DaHeng::cameraModeChange(int now_mode, int my_color) {
//     float val = 0.f;
//     if ((now_mode == 1 || now_mode == 0) && (now_mode != this->pre_mode_ || my_color != this->pre_my_color_)) {
//         if (my_color == 0) {
//             std::cout << "Detect Red." << std::endl;
//             J_SENSORS.config_["camera"]["daheng"]["exposure"]["red_exposure"] >> val;
//             std::cout << "val = " << val << std::endl;
//             int status = GXSetFloat(this->hDevice_, GX_FLOAT_EXPOSURE_TIME, val);
//             if (status == GX_STATUS_SUCCESS) {
//                 std::cout << "设置后曝光值：" << val << std::endl;
//                 //                this->assertSuccess(status);
//             } else {
//                 std::cout << "SET_EXPOSURE_FAIL: " << status << std::endl;
//             }
//         } else if (my_color == 1) {
//             std::cout << "Detect Blue." << std::endl;
//             J_SENSORS.config_["camera"]["daheng"]["exposure"]["blue_exposure"] >> val;
//             std::cout << "val = " << val << std::endl;
//             int status = GXSetFloat(this->hDevice_, GX_FLOAT_EXPOSURE_TIME, val);
//             if (status == GX_STATUS_SUCCESS) {
//                 std::cout << "设置后曝光值：" << val << std::endl;
//                 //                this->assertSuccess(status);
//             } else {
//                 std::cout << "SET_EXPOSURE_FAIL: " << status << std::endl;
//             }
//         }
//     }
// }

// void DaHeng::assertSuccess(uint32_t status) {
//     if (status != GX_STATUS_SUCCESS) {
//         std::cout << "Camera_Error: " << status << std::endl;
//         status = GXCloseDevice(this->hDevice_);
//         if (this->hDevice_ != nullptr) {
//             std::cout << "close_device_fail: " << status << std::endl;
//         }

//         GXCloseLib();

//         return;
//     }
// }

// void DaHeng::getImage() {
//     CarData car_data;
//     while (1) {
//         now_time_ = std::chrono::high_resolution_clock::now();
//         receive_dt = now_time_ - last_time_;
//         if (receive_dt.count() > 4.0) {
//             last_time_ = now_time_;
//             break;
//         }
//     }
//     while (!this->sp_.receive(car_data)) {
//         std::this_thread::sleep_for(std::chrono::milliseconds(1));
//     }

//     this->message_.cd = car_data;

//     this->cameraModeChange(car_data.mode, car_data.my_color);

//     int width = J_SENSORS.config_["camera"]["width"];
//     int height = J_SENSORS.config_["camera"]["height"];
//     int channels = J_SENSORS.config_["camera"]["channels"];

//     int64_t nPayLoadSize = 0;
//     GX_FRAME_DATA stFrameData;
//     GX_STATUS status = GXGetInt(this->hDevice_, GX_INT_PAYLOAD_SIZE, &nPayLoadSize);

//     if (status == GX_STATUS_SUCCESS && nPayLoadSize > 0) {
//         stFrameData.pImgBuf = malloc((size_t) nPayLoadSize * channels);
//     }

//     while ((status = GXGetImage(this->hDevice_, &stFrameData, 100))) {
//         this->assertSuccess(status);
//     }

//     this->message_.timestamp = function::getNowTimestamp();

//     cv::Mat img = cv::Mat(height, width, CV_8UC3);
//     auto m_pBufferRaw = new uchar[height * width * channels];///< 原始图像数据（内存空间）
//     auto pRGB24Buf = new uchar[height * width * channels];   ///< RGB图像数据（内存空间）
//     memcpy(m_pBufferRaw, stFrameData.pImgBuf, stFrameData.nImgSize);
//     DxRaw8toRGB24(m_pBufferRaw, pRGB24Buf, (VxUint32) (stFrameData.nWidth), (VxUint32) (stFrameData.nHeight), RAW2RGB_NEIGHBOUR, DX_PIXEL_COLOR_FILTER(1), false);
//     memcpy(img.data, pRGB24Buf, height * width * channels);

//     cv::cvtColor(img, img, cv::COLOR_RGB2BGR);

//     GXFlushQueue(this->hDevice_);
//     free(stFrameData.pImgBuf);
//     delete[] m_pBufferRaw;
//     delete[] pRGB24Buf;
//     this->pre_mode_ = car_data.mode;
//     this->pre_my_color_ = car_data.my_color;

//     this->message_.img = img;
// }
