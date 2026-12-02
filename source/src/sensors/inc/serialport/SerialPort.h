#ifndef __SERIAL_PORT_H__
#define __SERIAL_PORT_H__

#include "global/Struct.hpp"

class SerialPort {
public:
    explicit SerialPort();
    ~SerialPort();

    bool init();
    bool receive(ECSData &cd);
    void send(SendData &vd);
    void closePort();
    bool checkData(SendData &vd);
    bool checkData(const ECSData &cd);
    bool enabled() const { return enabled_; }

private:
    void setBrate();
    int setBit();
    int fd_ = -1;
    bool enabled_ = false;
    bool error_reported_ = false;
    int baudrate_;
    int databits_;
    int stopbits_;
    int parity_;
    unsigned char r_data_[4096];
    unsigned char t_data_[80];
};
#endif