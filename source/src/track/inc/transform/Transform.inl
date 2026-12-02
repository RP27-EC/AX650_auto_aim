#include "transform/Transform.hpp"

#include "global/Config.hpp"

#include "global/PnPVariable.hpp"

#include <opencv2/core/eigen.hpp>
inline auto TransformTools::generateTransformEigen(double &yaw, double &pitch, double &roll) {
    Eigen::Matrix<double, 3, 3> Ry;
    Ry << std::cos(yaw), 0, std::sin(yaw),
            0, 1, 0,
            -std::sin(yaw), 0, std::cos(yaw);

    Eigen::Matrix<double, 3, 3> Rx;
    Rx << 1, 0, 0,
            0, std::cos(pitch), -std::sin(pitch),
            0, std::sin(pitch), std::cos(pitch);

    Eigen::Matrix<double, 3, 3> Rz;
    Rz << std::cos(roll), -std::sin(roll), 0,
            std::sin(roll), std::cos(roll), 0,
            0, 0, 1;

    return std::make_tuple(Rx, Ry, Rz);
}

inline auto TransformTools::forward(Eigen::Vector3d &v, double &yaw, double &pitch, double &roll) {
    auto [Rx, Ry, Rz] = this->generateTransformEigen(yaw, pitch, roll);
    Eigen::Vector3d _v = Rz * Ry * Rx * v;
    return _v;
}

inline auto TransformTools::backward(Eigen::Vector3d &v, double &yaw, double &pitch, double &roll) {
    auto [Rx, Ry, Rz] = this->generateTransformEigen(yaw, pitch, roll);
    Eigen::Vector3d _v = Rx * Ry * Rz * v;
    return _v;
}


template<typename T>
auto TransformTools::returnEigen(T &&x) {
    if constexpr (
            std::is_same_v<T, cv::Vec<double, 3> &> ||
            std::is_same_v<T, cv::Vec<float, 3> &>) {
        return Eigen::Vector3d(x[0], x[1], x[2]);
    } else if constexpr (
            std::is_same_v<T, cv::Point3d &> ||
            std::is_same_v<T, cv::Point3f &>) {
        return Eigen::Vector3d(x.x, x.y, x.z);
    } else if constexpr (
            std::is_same_v<T, Eigen::Vector3d &> ||
            std::is_same_v<T, Eigen::Vector3f &>) {
        return x;
    } else {
        std::cout << "returnEigen:" << typeid(T).name() << std::endl;
        CV_Assert(false);
    }
}

template<typename T, typename V>
auto TransformTools::returnValue(T &&, V &&x) {
    if constexpr (std::is_same_v<T, V>) {
        return x;
    } else {
        auto eig = this->returnEigen(x);
        if constexpr (
                std::is_same_v<T, cv::Vec<double, 3> &> ||
                std::is_same_v<T, cv::Vec<float, 3> &>) {
            return cv::Vec<double, 3>{eig[0], eig[1], eig[2]};
        } else if constexpr (
                std::is_same_v<T, cv::Point3d &> ||
                std::is_same_v<T, cv::Point3f &>) {
            return cv::Point3f(eig[0], eig[1], eig[2]);
        } else {
            std::cout << "returnValue: " << typeid(T).name() << std::endl;
            CV_Assert(false);
        }
    }
}

template<typename T>
auto TransformTools::transform_c2ui(
        T &&x,
        const cv::Vec<double, 3> &car_pose,
        const bool &&offset,
        const bool &&fix) -> cv::Point2d {

    Eigen::Vector3d v = this->returnEigen(x);

    if (offset) {
        v[0] += (double) J_TRACK.config_["transmission"]["uix_offset"];
        v[1] += (double) J_TRACK.config_["transmission"]["uiy_offset"];
        v[2] += (double) J_TRACK.config_["transmission"]["uiz_offset"];
    }

    double delta_yaw = 0.;
    double delta_pitch = 0.;
    double delta_roll = 0.;

    if (fix) {
        delta_roll = (-car_pose[2] + this->world_roll_) / (8192.0 / 360.0) / 180.0 * M_PI;
    }

    Eigen::Vector3d pc = this->forward(v, delta_yaw, delta_pitch, delta_roll);

    cv::Mat pc_mat;
    cv::eigen2cv(pc, pc_mat);

    cv::Mat pu;
    if (offset) {
        cv::Mat cam;
        J_TRACK.config_["transmission"]["cam"] >> cam;
        pu = cam * pc_mat;
    } else {
        pu = CAM * pc_mat;
    }

    return cv::Point2d(
            pu.at<double>(0) / pc_mat.at<double>(2),
            pu.at<double>(1) / pc_mat.at<double>(2));
}

template<typename T>
auto TransformTools::transform_c2w(T &&point_in_camera_coord, cv::Vec<double, 3> &car_pose) {
    this->initWorld(car_pose);

    Eigen::Vector3d v = this->returnEigen(point_in_camera_coord);

    v[0] += (double) J_TRACK.config_["transform"]["x_offset"];
    v[1] += (double) J_TRACK.config_["transform"]["y_offset"];
    v[2] += (double) J_TRACK.config_["transform"]["z_offset"];

    double delta_yaw = (-car_pose[0] + this->world_yaw_) / (8192.0 / 360.0) / 180.0 * M_PI;
    double delta_pitch = (-car_pose[1] + this->world_pitch_) / (8192.0 / 360.0) / 180.0 * M_PI;
    double delta_roll = (-car_pose[2] + this->world_roll_) / (8192.0 / 360.0) / 180.0 * M_PI;
    Eigen::Vector3d pw = this->forward(v, delta_yaw, delta_pitch, delta_roll);
    return this->returnValue(point_in_camera_coord, pw);
}

template<typename T>
auto TransformTools::transform_w2c(T &&pw, cv::Vec<double, 3> &car_pose) {
    Eigen::Vector3d v = this->returnEigen(pw);

    double delta_yaw = -(-car_pose[0] + this->world_yaw_) / (8192.0 / 360.0) / 180.0 * M_PI;
    double delta_pitch = -(-car_pose[1] + this->world_pitch_) / (8192.0 / 360.0) / 180.0 * M_PI;
    double delta_roll = -(-car_pose[2] + this->world_roll_) / (8192.0 / 360.0) / 180.0 * M_PI;

    Eigen::Vector3d pc = this->backward(v, delta_yaw, delta_pitch, delta_roll);

    pc[0] -= (double) J_TRACK.config_["transform"]["x_offset"];
    pc[1] -= (double) J_TRACK.config_["transform"]["y_offset"];
    pc[2] -= (double) J_TRACK.config_["transform"]["z_offset"];

    return this->returnValue(pw, pc);
}

template<typename T>
auto TransformTools::transform_c2i(T &&x, cv::Vec<double, 3> &car_pose) {
    Eigen::Vector3d v = this->returnEigen(x);

    v[0] += (double) J_TRACK.config_["transform"]["x_offset"];
    v[1] += (double) J_TRACK.config_["transform"]["y_offset"];
    v[2] += (double) J_TRACK.config_["transform"]["z_offset"];

    double delta_yaw = 0.;
    double delta_pitch = (-car_pose[1] + this->world_pitch_) / (8192.0 / 360.0) / 180.0 * M_PI;
    double delta_roll = (-car_pose[2] + this->world_roll_) / (8192.0 / 360.0) / 180.0 * M_PI;
    delta_roll = 0;

    Eigen::Vector3d w = this->forward(v, delta_yaw, delta_pitch, delta_roll);

    double offset = this->delta_y_;
    w[1] -= offset;

    double pitch_error = std::atan2(w[1], std::sqrt(std::pow(w[0], 2) + std::pow(w[2], 2))) * 180. / M_PI;
    double imu_pitch = this->world_pitch_ + (8192.0 / 360.0) * pitch_error * std::cos(delta_roll)\
     + (double) J_TRACK.config_["transform_c2i"]["pitch_offset"];

    double yaw_error = std::atan2(w[0], w[2]) * 180. / M_PI;
    double imu_yaw = car_pose[0] - (8192. / 360.) * yaw_error + (8192.0 / 360.0) * pitch_error * std::sin(delta_roll)\
     + (double) J_TRACK.config_["transform_c2i"]["yaw_offset"];

    this->curbImuYaw(imu_yaw);

    return this->returnValue(x, cv::Vec<double, 3>{imu_yaw, imu_pitch, 0.});
}

template<typename T>
double TransformTools::bulletModel(T &&x, cv::Vec<double, 3> &car_pose, double &shoot_speed) {
    Eigen::Vector3d w = this->returnEigen(x);

    // v[0] += (double) J_TRACK.config_["transform"]["x_offset"];
    // v[1] += (double) J_TRACK.config_["transform"]["y_offset"];
    // v[2] += (double) J_TRACK.config_["transform"]["z_offset"];

    // double delta_yaw = (-car_pose[0] + this->world_yaw_) / (8192.0 / 360.0) / 180.0 * M_PI;
    // double delta_pitch = (-car_pose[1] + this->world_pitch_) / (8192.0 / 360.0) / 180 * M_PI;
    // double delta_roll = -(-car_pose[2] + this->world_roll_) / (8192.0 / 360.0) / 180.0 * M_PI;

    // Eigen::Vector3d w = this->transform_w2c(v, car_pose);
    // w[0] += (double) J_TRACK.config_["transform_c2g"]["x_offset"];
    // w[1] += (double) J_TRACK.config_["transform_c2g"]["y_offset"];
    // w[2] += (double) J_TRACK.config_["transform_c2g"]["z_offset"];
    // std::cout << "w" << w << std::endl;


    const double GRAVITY = (double) J_TRACK.config_["ballistic"]["gravity"];
    const double mass_kg = (double) J_TRACK.config_["ballistic"]["mass"] / 1e3;
    const double init_k = (double) J_TRACK.config_["ballistic"]["init_k"] * 17.0 / (mass_kg * 1e3);

    double y = w[1] / 1000.;
    double y_temp = y;
    double y_actual, dy, t, angle;
    // std::cout << radius << std::endl;
    double dis = std::sqrt(std::pow(w[0], 2) + std::pow(w[2], 2)) / 1000.;

    for (int i = 0; i < 20; i++) {
        angle = atan2(y_temp, dis);
        auto vx = shoot_speed * std::cos(angle);
        auto vy = shoot_speed * std::sin(angle);
        t = ((std::exp(init_k * dis) - 1) / (init_k * vx));
        //        y_actual = (shoot_speed * std::sin(angle) * t - GRAVITY * t * t / 2.);
        y_actual = ((mass_kg * GRAVITY / init_k / vx) + vy / vx) * dis -
                   std::pow(mass_kg, 2) * GRAVITY / std::pow(init_k, 2) * std::log(mass_kg * vx / (mass_kg * vx - init_k * dis));
        //        y_actual = -(mass_kg / init_k) *
        //                                std::log(std::sqrt(mass_kg * GRAVITY / (mass_kg * GRAVITY + init_k * std::pow(vy, 2))) /
        //                                (std::cos(-1.0 / vx) *
        //                                std::sqrt(mass_kg  * GRAVITY / init_k) *
        //                                (std::exp(init_k * dis / mass_kg ) - 1.0)));
        dy = y - y_actual;
        y_temp = y_temp + dy;
        if (std::fabs(dy) < 0.001) {
            break;
        }
    }

    this->delta_y_ = y_temp * 1000. - w[1];
    // std::cout << "this->delta_y_" << this->delta_y_ << std::endl;
    return t;
}