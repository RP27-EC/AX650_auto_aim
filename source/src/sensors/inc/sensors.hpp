#ifndef SENSOR_HPP_
#define SENSOR_HPP_

#include "lockfree/LockFree.hpp"

#include "serialport/SerialPort.h"

#include "global/Struct.hpp"

#include "global/Config.hpp"

namespace sensors {
    class BaseCamera {
    public:
        explicit BaseCamera(SerialPort &sp) : sp_(sp) {};
        ~BaseCamera() = default;

        virtual void cameraInit() = 0;

        template<class... Args>
        void refreshImage(Args &&...args);

    protected:
        template<typename T, class... Args>
        void unpackArgs(T &&t, Args &&...args);

        void unpackArgs() {}

        virtual void cameraModeChange(int now_mode, int my_color) = 0;
        virtual void assertSuccess(uint32_t status) = 0;
        virtual void getImage() = 0;
        InputFrame message_;
        SerialPort &sp_;
        int pre_my_color_ = -2;
        int pre_mode_ = -2;
        cv::Mat src = cv::Mat();
        std::chrono::high_resolution_clock::time_point now_time_ = std::chrono::high_resolution_clock::now();
        std::chrono::high_resolution_clock::time_point last_time_ = std::chrono::high_resolution_clock::now();
        std::chrono::duration<float, std::milli> receive_dt;

    private:
    };

}// namespace sensors

#include "sensors.inl"
#endif// SENSOR_HPP_