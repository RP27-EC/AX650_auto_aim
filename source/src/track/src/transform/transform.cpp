#include "transform/Transform.hpp"

void TransformTools::curbImuYaw(double &imu_yaw) {
    if (imu_yaw > 8192.) {
        imu_yaw -= 8192.;
    }

    if (imu_yaw < 0.) {
        imu_yaw += 8192.;
    }
}


void TransformTools::initWorld(cv::Vec<double, 3> &car_pose) {
    if (!this->init_world_flag_) {
        this->world_yaw_ = car_pose[0];
        this->init_world_flag_ = true;
    }
}

double TransformTools:: transform_yaw_c2w_rad(const double &yaw_c, const double &yaw_of_car, const double &armor_count) {
    return  yaw_c - (yaw_of_car - this->world_yaw_) / (8192.0 / 360.0) / 180.0 * M_PI;;
}

double TransformTools::transform_yaw_w2c_rad(const double &yaw_w, const double &yaw_of_car) const {
    return yaw_w + (yaw_of_car - this->world_yaw_) / (8192.0 / 360.0) / 180.0 * M_PI;
}


