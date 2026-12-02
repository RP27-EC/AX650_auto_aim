#pragma once

#include "Time_generated.h"
#include "ekf/ExtendedKalmanFilter.h"
#include "transform/Transform.hpp"
#include <transform/transform_tools.h>

// Xc, Vx, Yc, Vy, Za, Vz, Theta, Vw, R
enum STATE { XC = 0,
             VX,
             YA,
             VY,
             ZC,
             VZ,
             THETA,
             VW,
             R };
struct Armor_Attribute
{
    double x;
    double y;
    double z;
    RM2026::transform_tools::Angle direction_angle = RM2026::transform_tools::Angle::from_rad(0);
};

class EkfTracker {
public:
    EkfTracker();
    ~EkfTracker() = default;
    void initEkf();
    void resetEkf();

    void setBastArmorInWorld(
        const Eigen::Vector3d &armor_centre_in_unbiased_frame,
        double armor_yaw,
        const RM2026::transform_tools::TFTree &tf_tree
    );

    void handleArmorJump();

    void update_dt(const foxglove::Time &timestamp);

    static double insertDequeReturn(
            std::deque<double> &dqueue,
            const int &max, const double &num);

    bool update(cv::Vec<double, 3> &armor_centre,
             cv::Vec<double, 3> &car_pose,
             int target_state,
             int mode,
             int num);
    
    const std::vector<Armor_Attribute>& getPosteriorArmors() const;

    void setEnemyArmorCount(const int &num, const int &size);
    static Eigen::Vector3d getArmorPositionFromState(const Eigen::VectorXd &x);

protected:
    bool update(const int &num);

public:
    bool is_init_ = false;
    bool use_slow_gyro_judge_ = false;
    bool use_fast_gyro_judge_ = false;
    bool use_gyro_judge_ = false;
    double slow_gyro_frame_ = 0.;
    double fast_gyro_frame_ = 0.;
    double tof_s_;     //子弹飞行时间 + 上弹间隔
    double tof_bullet_;//子弹飞行时间
    double position_diff_ = DBL_MAX;
    double dt_ = 0.01;
    foxglove::Time last_timestamp_;
    foxglove::Time last_interval_;
    foxglove::Time now_interval_;
    double m_diff_this_y_2_previous_y, another_r_;

    Eigen::VectorXd measurement_;
    Eigen::VectorXd armor_state_;

    Armor_Attribute best_armor_;
    Armor_Attribute aim_armor_;
    Eigen::Vector3d m_armor_centre_in_world_frame;
    std::vector<Armor_Attribute> m_posterior_armors;
    double relative_yaw_fix_ = 0.;
    TransformTools tf_;
    ExtendedKalmanFilter ekf_;

    int armor_count_ = 4;

    // 识别到的装甲板在敌方车系下的方位角与滤波器预测方位角的差值（绝对值） \
    该值总是为正，但+180无法被Angle类记录，所以使用double
    double m_direction_angle_diff = 0.0;
    // outpost
    std::deque<double> x_w_;
    std::deque<double> y_w_;
    std::deque<double> z_w_;
    std::deque<double> x_w_hat_;
    std::deque<double> y_w_hat_;
    std::deque<double> z_w_hat_;
    double theta_d_ = 0.;

    double x_pri_ = 0.;

    bool init_outpost_ = false;
    bool init_interval_ = false;
};