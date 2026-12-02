#include "painting/Painting.hpp"

#include "function/function.hpp"
#include "global/PnPVariable.hpp"

cv::Point3d Painting::getBulletPosition(
        cv::Point3d &start_position,
        cv::Vec<double, 2> &shoot_angle,
        double &shoot_speed,
        double &tof) {
    cv::Point3d end;

    if (tof < 0.) {
        tof = 0.;
    }


    const double GRAVITY = (double)J_TRACK.config_["ballistic"]["gravity"];
    const double mass_kg = (double)J_TRACK.config_["ballistic"]["mass"] / 1e3;
    const double init_k = (double)J_TRACK.config_["ballistic"]["init_k"] * 42 / (mass_kg * 1e3);



    double distance = std::log(tof * (init_k * shoot_speed * std::cos(shoot_angle[1])) + 1.0) / init_k;
    end.z = distance * std::cos(shoot_angle[0]) + start_position.z;
    end.x = distance * std::sin(shoot_angle[0]) + start_position.x;
    end.y = -shoot_speed * std::sin(shoot_angle[1]) * tof - 0.5 * GRAVITY * tof * tof + start_position.y;

    return end;
}

void Painting::updateBullets(double &time_interval, cv::Vec<double, 2> &theta_speed) {
    for (auto it = this->bullets_.begin() ; it != this->bullets_.end() ; ) {
        it->time_from_begin += time_interval;
        if (it->time_from_begin > it->aim_time) {
            it = this->bullets_.erase(it);
        } else {
            it->shoot_angle[0] -= theta_speed[0] * time_interval;
            it->shoot_angle[1] -= theta_speed[1] * time_interval;
            it++;
        }
    }
}

void Painting::createBulletAndPush(cv::Point3d &aim_center,
                                      cv::Vec<double, 2> &shoot_angle,
                                      double &radius,
                                      double &time_from_begin,
                                      double &aim_time,
                                      double &shoot_speed) {
    Painting::Bullet bullet;
    bullet.aim_center = aim_center;
    bullet.sphere_origin_point = cv::Point3d(0.f, 0.f, 0.f);
    bullet.sphere_radius_point = cv::Point3d(radius, 0.f, 0.f);
    bullet.shoot_angle = shoot_angle;
    bullet.aim_time = aim_time;
    bullet.shoot_speed = shoot_speed;
    bullet.time_from_begin = time_from_begin;
    this->bullets_.emplace_back(bullet);
}
void Painting::updateBullets(cv::Point3d &armor_center,
                              cv::Vec<double, 2> &theta_speed,
                              double &shoot_speed,
                              double &tof,
                              double &time_interval,
                              double &delta_y) {
    double aim_yaw = std::atan2(armor_center.x, armor_center.z + (double)J_TRACK.config_["transform"]["z_offset"]);
    double aim_pitch = std::atan2(armor_center.y - delta_y + (double)J_TRACK.config_["transform"]["y_offset"],
                                  std::sqrt(std::pow(armor_center.x, 2) + std::pow(armor_center.z + (double)J_TRACK.config_["transform"]["z_offset"], 2)));
    cv::Vec<double, 2> shoot_angle = {aim_yaw, aim_pitch};
    this->updateBullets(time_interval, theta_speed);

    double shoot_interval = (double)J_TRACK.config_["trajectory"]["bullet_shoot_interval"];

    double bullet_size = (double)J_TRACK.config_["trajectory"]["bullet_size"];
    double time_from_begin = time_of_interval_ - shoot_interval;
    if (this->time_of_interval_ > shoot_interval) {
        this->createBulletAndPush(
                armor_center,
                shoot_angle,
                bullet_size,
                time_from_begin,
                tof,
                shoot_speed);
        this->time_of_interval_ = 0.;
    } else {
        this->time_of_interval_ += time_interval;
    }
}

void Painting::drawBullets(cv::Mat &img) {
    for(auto &bullet : this->bullets_) {
        std::vector<cv::Point2d> image_bullet_points;

        cv::Point3d start_position = cv::Point3d((double)J_TRACK.config_["transform"]["x_offset"] / 1000.f,
                                                 (double)J_TRACK.config_["transform"]["y_offset"] / 1000.f,
                                                 (double)J_TRACK.config_["transform"]["z_offset"] / 1000.f);

        auto end_of_bullet = Painting::getBulletPosition(
                start_position,
                bullet.shoot_angle,
                bullet.shoot_speed,
                bullet.time_from_begin);
        cv::Vec<double, 3> bullet_tvec = {end_of_bullet.x * 1000.,
                                          -end_of_bullet.y * 1000.,
                                          end_of_bullet.z * 1000.};
        cv::Mat bullet_rvec = cv::Mat::zeros(3, 1, CV_64FC1);

        cv::projectPoints(std::vector<cv::Point3d>{bullet.sphere_origin_point, bullet.sphere_radius_point},
                          bullet_rvec,
                          bullet_tvec,
                          CAM,
                          DIS,
                          image_bullet_points);

        double sphere_radius = std::sqrt(std::pow(image_bullet_points[0].x - image_bullet_points[1].x, 2) +
                                         std::pow(image_bullet_points[0].y - image_bullet_points[1].y, 2));

        if(image_bullet_points[0].x > 0 && image_bullet_points[0].x < img.cols &&
           image_bullet_points[0].y > 0 && image_bullet_points[0].y < img.rows) {
            cv::circle(img, image_bullet_points[0], static_cast<int>(sphere_radius), this->color_[GREY], 2);
            cv::putText(img, std::to_string(bullet.time_from_begin), image_bullet_points[1], cv::FONT_HERSHEY_SIMPLEX, 0.5, this->color_[1], 1);
        }
    }
}

void Painting::drawArmors(cv::Mat &img,
                           cv::Vec<double, 3> &car_pose,
                           const cv::Point3d &predict_car_center,
                           const std::vector<cv::Point3d> &predict_armor,
                           const std::vector<double> &predict_yaw,
                           const int &size,
                           const int &num,
                           const double &dy) {
    std::vector<cv::Point3d> object_armor_center;
    std::vector<cv::Point2d> image_armor_points;
    std::vector<cv::Point2d> image_car_center;

    object_armor_center.emplace_back(cv::Point3d(0.0, dy / 2., 0.0));
    std::vector<double> car_tvec{predict_car_center.x, predict_car_center.y, predict_car_center.z};

    for (size_t i = 0; i < predict_armor.size(); ++i) {

        object_armor_center.emplace_back(
                predict_armor[i].x - predict_car_center.x,
                predict_armor[i].y - predict_car_center.y,
                predict_armor[i].z - predict_car_center.z);

        cv::Vec<double, 3> _t_vec{predict_armor[i].x, predict_armor[i].y, predict_armor[i].z};

        double pitch_r = num == 6 ?
                -(double)J_TRACK.config_["pnp"]["fixed_pitch"] :
                (double)J_TRACK.config_["pnp"]["fixed_pitch"];
        // if (i == 0) {
        //     std::cout << "p_y: " << predict_yaw[i] << std::endl;
        // }
        cv::Vec<double, 3> _r_vec = function::returnRvec(
                pitch_r / (180.0 / M_PI),
                predict_yaw[i],
                0.,
                car_pose);

        cv::projectPoints(WORLD_POINTS[size], _r_vec, _t_vec, CAM, DIS, image_armor_points);


        for (int j = 0 ; j < 4 ; j++) {
            if (!i) {
                cv::line(img, image_armor_points[j], image_armor_points[(j + 1) % 4], this->color_[j], 1);
            } else {
                cv::line(img, image_armor_points[j], image_armor_points[(j + 1) % 4], this->color_[RED], 1);
            }
        }
    }

    cv::Mat zeros = cv::Mat::zeros(3, 1, CV_64FC1);
    
    cv::projectPoints(object_armor_center, zeros, car_tvec, CAM, DIS, image_car_center);
    for (size_t i = 0 ; i < predict_armor.size() + 1 ; i++) {
        if (!i) {
            cv::line(img, image_car_center[i], cv::Point((int)image_car_center[i].x, 0), this->color_[RED], 2);
        } else {
            cv::putText(img, std::to_string(predict_yaw[i - 1]), image_car_center[i], cv::FONT_HERSHEY_COMPLEX, 1., this->color_[i], 1);
        }
        cv::circle(img, image_car_center[i], 7, this->color_[i], -1);
    }
}