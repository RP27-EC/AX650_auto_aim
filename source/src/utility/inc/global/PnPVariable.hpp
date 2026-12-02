#ifndef __PNPVARIABLE_HPP__
#define __PNPVARIABLE_HPP__

#include "global/Config.hpp"

inline float S_ARMOR_W = J_TRACK.config_["pnp"]["small_armor_width"];

inline float S_ARMOR_H = J_TRACK.config_["pnp"]["small_armor_height"];

inline float B_ARMOR_W = J_TRACK.config_["pnp"]["big_armor_width"];

inline float B_ARMOR_H = J_TRACK.config_["pnp"]["big_armor_height"];

// 左上->左下->右下->右上
inline std::vector<cv::Point3d> WORLD_POINTS[] ={
        {cv::Point3d(-S_ARMOR_W / 2.f, -S_ARMOR_H / 2.f, 0.),
                cv::Point3d(-S_ARMOR_W / 2.f, S_ARMOR_H / 2.f, 0.),
                cv::Point3d(S_ARMOR_W / 2.f, S_ARMOR_H / 2.f, 0.),
                cv::Point3d(S_ARMOR_W / 2.f, -S_ARMOR_H / 2.f, 0.)},
        {cv::Point3d(-B_ARMOR_W / 2.f, -B_ARMOR_H / 2.f, 0.),
                cv::Point3d(-B_ARMOR_W / 2.f, B_ARMOR_H / 2.f, 0.),
                cv::Point3d(B_ARMOR_W / 2.f, B_ARMOR_H / 2.f, 0.),
                cv::Point3d(B_ARMOR_W / 2.f, -B_ARMOR_H / 2.f, 0.)}};

inline cv::Matx<double, 3, 3> CAM;
inline cv::Matx<double, 1, 5> DIS;

inline auto initCamAndDis = []() {
    J_SENSORS.config_["camera"]["cam"] >> CAM;
    J_SENSORS.config_["camera"]["dis"] >> DIS;
    return 0;
};

inline auto INIT_CAM_AND_DIS = initCamAndDis();

#endif // __PNPVARIABLE_HPP__