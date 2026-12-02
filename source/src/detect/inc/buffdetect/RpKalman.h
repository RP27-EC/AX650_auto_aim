#ifndef RPKALMAN_H
#define RPKALMAN_H
#include<iostream>
#include<opencv2/opencv.hpp>

class RpKalman
{
public:
    int _state_num;
    int _measure_num;
    int _control_param;
    // 系统噪声方差
    double _q;
    // 测量噪声方差
    double _R;

    cv::Mat _measurement;
    cv::KalmanFilter _KF;

    RpKalman(int state_num = 1, int measure_num = 1, int control_param = 0, double q = 1e-6, double R = 1e-3);//决定权重
    void init_kalman_filter(double first_value);
    double correct_value(double value);
    void init_kalman_filter(cv::Mat first_value,cv::Mat transitionMatrix = cv::Mat());
    cv::Mat correct_value(cv::Mat value);

};
#endif // RPKALMAN_H
