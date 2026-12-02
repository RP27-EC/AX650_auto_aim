#ifndef DRAW_PIXEL_HPP_
#define DRAW_PIXEL_HPP_

#include <opencv2/opencv.hpp>

class Painting {
public:
    Painting() = default;
    ~Painting() = default;

    struct Bullet {
        cv::Point3d aim_center;
        cv::Point3d sphere_origin_point;
        cv::Point3d sphere_radius_point;
        cv::Vec<double, 2> shoot_angle;
        double time_from_begin;
        double aim_time;
        double shoot_speed;
    };
    static cv::Point3d getBulletPosition(
            cv::Point3d &start_position,
            cv::Vec<double, 2> &shoot_angle,
            double &shoot_speed,
            double &tof);

    void updateBullets(
            cv::Point3d &armor_center,
            cv::Vec<double, 2> &theta_speed,
            double &shoot_speed,
            double &tof,
            double &time_interval,
            double &delta_y);

    void drawBullets(cv::Mat &img);
    void drawArmors(
            cv::Mat &img,
            cv::Vec<double, 3> &car_pose,
            const cv::Point3d &predict_car_center,
            const std::vector<cv::Point3d> &predict_armor,
            const std::vector<double> &predict_yaw,
            const int &size,
            const int &num,
            const double &dy);
    std::vector<Painting::Bullet> bullets_;

private:
    enum COLOR{
        RED,
        GREEN,
        BLUE,
        YELLOW,
        PURPLE,
        GREY
    };

    enum MODE {
        VISION = 0,
        CONTROL
    };
    void updateBullets(double &time_interval, cv::Vec<double, 2> &theta_speed);
    void createBulletAndPush(
            cv::Point3d &aim_center,
            cv::Vec<double, 2> &shoot_angle,
            double &radius,
            double &time_from_begin,
            double &aim_time,
            double &shoot_speed);
    double time_of_interval_ = 0.;
    cv::Scalar color_[6] = {cv::Scalar(0, 0, 255),
                            cv::Scalar(0, 255, 0),
                            cv::Scalar(255, 0, 0),
                            cv::Scalar(255, 255, 0),
                            cv::Scalar(255, 0, 255),
                            cv::Scalar(128, 128, 128)};
};
#endif

