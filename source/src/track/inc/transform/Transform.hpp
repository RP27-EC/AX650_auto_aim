#pragma once

#include <iostream>
#include <vector>

#include <Eigen/Core>
#include <opencv2/opencv.hpp>

class TransformTools{
public:
    template<typename T>
    auto returnEigen(T &&x);

    template<typename T, typename V>
    auto returnValue(T &&, V &&x);

    template<typename T>
    auto transform_c2ui(
            T &&x,
            const cv::Vec<double, 3> &car_pose,
            const bool &&offset = true,
            const bool &&fix = false) -> cv::Point2d;

    template<typename T>
    auto transform_c2w(T &&x, cv::Vec<double, 3> &car_pose);

    template<typename T>
    auto transform_w2c(T &&pw, cv::Vec<double, 3> &car_pose);

    template<typename T>
    auto transform_c2i(T &&x, cv::Vec<double, 3> &car_pose);

    template<typename T>
    double bulletModel(T &&x, cv::Vec<double, 3> &car_pose, double &shoot_speed);

    void initWorld(cv::Vec<double, 3> &car_pose);

    double transform_yaw_c2w_rad(const double &yaw_c, const double &yaw_of_car, const double &armor_count);
    double transform_yaw_w2c_rad(const  double &yaw_w, const double &yaw_of_car) const;

    double delta_y_ = 0.;

    double world_yaw_;
    double world_pitch_ = 8192. / 2.;
    double world_roll_ = 8192. / 2.;
    bool init_world_flag_ = false;
    void curbImuYaw(double &imu_yaw);

private:
    auto generateTransformEigen(double &yaw, double &pitch, double &roll);
    auto forward(Eigen::Vector3d &v, double &yaw, double &pitch, double &roll);
    auto backward(Eigen::Vector3d &v, double &yaw, double &pitch, double &roll);
};

#include "transform/Transform.inl"

