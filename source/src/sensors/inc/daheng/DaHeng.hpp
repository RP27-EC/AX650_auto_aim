#ifndef DAHENG_HPP_
#define DAHENG_HPP_

#include "sensors.hpp"

#include "daheng/inc/GxIAPI.h"

class DaHeng : public virtual sensors::BaseCamera {
public:
    explicit DaHeng(SerialPort &sp);
    ~DaHeng();

    void cameraInit() override;

private:
    void getImage() override;
    void cameraModeChange(int now_mode, int my_color) override;
    void assertSuccess(uint32_t status);
    GX_DEV_HANDLE hDevice_ = nullptr;
};

#endif