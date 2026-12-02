#include <numeric>
#include <cstdlib>

#include "ekf/EkfTracker.hpp"

#include "global/PnPVariable.hpp"

#include "function/function.hpp"

#include <transform/frame_id.hpp>
using namespace RM2026::transform_tools;
using namespace RM2026::transform_tools::literals;

void EkfTracker::initEkf() {
    double xa = best_armor_.x;
    double ya = best_armor_.y;
    double za = best_armor_.z;
    Angle direction_angle = best_armor_.direction_angle;
    double r = 0.25;
    double xc = xa - r * std::sin(direction_angle.to_rad());
    double zc = za - r * std::cos(direction_angle.to_rad());

    this->armor_state_ = Eigen::VectorXd::Zero(9);
    this->armor_state_ << xc, 0, ya, 0, zc, 0, direction_angle.to_rad(), 0, r;
    this->m_diff_this_y_2_previous_y = 0.;
    this->another_r_ = r;
    this->ekf_.setState(this->armor_state_);
    this->slow_gyro_frame_ = 0.;
    this->fast_gyro_frame_ = 0.;
    this->is_init_ = true;

    //outpost
}

double EkfTracker::insertDequeReturn(
        std::deque<double> &dqueue,
        const int &max,
        const double &num) {
    if (dqueue.size() < max) {
        dqueue.emplace_back(num);
    } else {
        dqueue.pop_front();
        dqueue.emplace_back(num);
    }

    return std::accumulate(dqueue.begin(), dqueue.end(), 0.0) / static_cast<double>(dqueue.size());
}

void EkfTracker::resetEkf() {
    double r = 0.25;
    this->another_r_ = r;
    this->m_diff_this_y_2_previous_y = 0;
    this->armor_state_ = Eigen::VectorXd::Zero(9);
    this->armor_state_ << 0, 0, 0, 0, 0, 0, 0, 0, r;
    this->ekf_.setState(this->armor_state_);
    //    this->ekf_.init_r_ = false;
    //    this->ekf_.k_  = 0;
    this->slow_gyro_frame_ = 0.;
    this->fast_gyro_frame_ = 0.;
    this->is_init_ = false;
    this->tf_.init_world_flag_ = false;

    // outpost
    this->x_w_.clear();
    this->y_w_.clear();
    this->z_w_.clear();
    this->x_w_hat_.clear();
    this->y_w_hat_.clear();
    this->z_w_hat_.clear();
    this->init_outpost_ = false;
    this->init_interval_ = false;
    this->x_pri_ = 0.;
}

void EkfTracker::update_dt(const foxglove::Time &timestamp) {
    if (!this->is_init_) {
        this->last_timestamp_ = timestamp;
        this->dt_ = 0.020;
    } else {
        this->dt_ = function::timestampMinus(timestamp, this->last_timestamp_) / 1e3;

        if (this->dt_ < 0.) {
            this->dt_ = 0.020;
        }

        this->last_timestamp_ = timestamp;
    }
}

/**
 * 23、24遗留，有平衡步兵
*/
void EkfTracker::setEnemyArmorCount(const int &enemy_num, const int &armor_size) {
    if (enemy_num >= 3 && enemy_num <= 5) {
        if (armor_size == 1) {
            this->armor_count_ = 2;
        } else {
            this->armor_count_ = 4;
        }
    } else if (enemy_num == 6) {
        this->armor_count_ = 3;
    } else {
        this->armor_count_ = 4;
    }
}

void EkfTracker::setBastArmorInWorld(
    const Eigen::Vector3d &armor_centre_in_unbiased_frame,
    double armor_yaw,
    const RM2026::transform_tools::TFTree &tf_tree)
{
    TF tf_u_from_w = tf_tree.calculate_absolute_TF(unbiased_camera_frame_id);

    m_armor_centre_in_world_frame = tf_u_from_w.inversed() * armor_centre_in_unbiased_frame;
    Angle yaw_u2a = Angle::from_rad(armor_yaw);
    // yaw_world_2_armor = yaw_world_2_unbiased + yaw_unbiased_2_armor
    // yaw_world_2_armor + 180度，转到敌方车系下的方向角
    Angle direction_angle = (tf_u_from_w.calculate_yaw() + yaw_u2a) + 180_deg;
    // std::cout << direction_angle.to_degree() << std::endl;

    this->armor_state_ = this->ekf_.predict();
    Eigen::Matrix<double, 3, 1> predict_position = this->getArmorPositionFromState(this->armor_state_);
    Eigen::Vector3d position_vec_m = m_armor_centre_in_world_frame / 1000.0;

    this->m_direction_angle_diff = std::abs(Angle::limit_rad(direction_angle.to_rad() - this->armor_state_(THETA)));
    m_direction_angle_diff = m_direction_angle_diff * 180.0 / std::numbers::pi_v<double>;
    this->position_diff_ = (predict_position - position_vec_m).norm();
    if (std::getenv("RP_DEBUG_TRACK") != nullptr) {
        std::cout << "[TRACK] ekf_distance_m=" << predict_position.norm()
                  << " pnp_distance_m=" << position_vec_m.norm()
                  << " match_error_m=" << position_diff_ << std::endl;
    }

    this->best_armor_.x = position_vec_m[0];
    this->best_armor_.y = position_vec_m[1];
    this->best_armor_.z = position_vec_m[2];
    this->best_armor_.direction_angle = direction_angle;
}

bool EkfTracker::update(const int &num)
{
    bool is_armor_jump = false;
    double max_radius = (double)J_TRACK.config_["ekf"]["max_radius"];
    double min_radius = (double)J_TRACK.config_["ekf"]["min_radius"];
    double max_match_distance = (double)J_TRACK.config_["ekf"]["max_match_distance"];
    double max_match_yaw_diff = (double)J_TRACK.config_["ekf"]["max_match_yaw_diff"];
    double max_dy = (double)J_TRACK.config_["ekf"]["max_match_dy"];
    if (this->position_diff_ <= max_match_distance &&
        this->m_direction_angle_diff <= max_match_yaw_diff)
    {
        this->measurement_ = Eigen::Vector4d(this->best_armor_.x, this->best_armor_.y, this->best_armor_.z, this->best_armor_.direction_angle.to_rad());
        this->armor_state_ = this->ekf_.update(this->measurement_);
    }
    else// if (this->m_direction_angle_diff > max_match_yaw_diff)
    {
        //    std::cout << "Armor Jumped [yaw_diff]: " << this->yaw_diff_ << std::endl;
        this->handleArmorJump();
        is_armor_jump = true;
    }
    // else
    // {
    //     //    std::cout << "No Match Armor [dis_diff]: " << this->position_diff_ << std::endl;
    //     //    std::cout << "No Match Armor [yaw_diff]: " << this->yaw_diff_ << std::endl;
    // }

    this->armor_state_(R) = this->armor_state_(R) < min_radius ? min_radius : this->armor_state_(R) > max_radius ? max_radius
                                                                                                                 : this->armor_state_(R);

    // std::cout << "dy1: " << this->dy_ << std::endl;
    this->m_diff_this_y_2_previous_y = std::fabs(this->m_diff_this_y_2_previous_y) < max_dy ? this->m_diff_this_y_2_previous_y : std::signbit(this->m_diff_this_y_2_previous_y) == false ? max_dy
                                                                                             : -max_dy;

    // std::cout << "dy2: " << this->m_diff_previous_y_2_this_y << std::endl;
    this->ekf_.setState(this->armor_state_);

    return is_armor_jump;
}

void EkfTracker::handleArmorJump()
{
    double direction_angle = this->best_armor_.direction_angle.to_rad();
    this->armor_state_(THETA) = direction_angle;
    this->m_diff_this_y_2_previous_y = this->armor_state_(YA) - this->best_armor_.y;
    this->armor_state_(YA) = this->best_armor_.y;
    std::swap(this->armor_state_(R), this->another_r_);

    Eigen::Vector3d current_p(this->best_armor_.x, this->best_armor_.y, this->best_armor_.z);
    Eigen::Vector3d infer_p = EkfTracker::getArmorPositionFromState(this->armor_state_);
    double _distance_diff = (current_p - infer_p).norm();
    if (_distance_diff > (double) J_TRACK.config_["ekf"]["max_match_distance"])
    {
        double r = this->armor_state_(R);
        this->armor_state_(XC) = this->best_armor_.x + r * std::sin(direction_angle);
        this->armor_state_(VX);
        this->armor_state_(YA) = this->best_armor_.y;
        this->armor_state_(VY);
        this->armor_state_(ZC) = this->best_armor_.z + r * std::cos(direction_angle);
        this->armor_state_(VZ);
        std::cout << "Reset Ekf due to [_distance_diff]: " << _distance_diff << std::endl;
    }

    this->ekf_.setState(this->armor_state_);
}

Eigen::Vector3d EkfTracker::getArmorPositionFromState(const Eigen::VectorXd &x) {
    double xc = x(XC);
    double ya = x(YA);
    double zc = x(ZC);
    double theta = x(THETA);
    double r = x(R);

    double xa = xc + r * sin(theta);
    double za = zc + r * cos(theta);

    return Eigen::Vector3d(xa, ya, za);
}

bool EkfTracker::update(
    cv::Vec<double, 3> &armor_centre,
    cv::Vec<double, 3> &car_pose,
    int target_state,
    int mode,
    int num)
{
    bool is_armor_jump = false;
    // 2 代表未丢失
    if (target_state == 2 && num != 6)
    {
        this->measurement_ = Eigen::Vector4d(
            this->best_armor_.x,
            this->best_armor_.y,
            this->best_armor_.z,
            this->best_armor_.direction_angle.to_rad());
        is_armor_jump = this->update(num);
    }
    // 如果识别到前哨站
    else if (num == 6)
    {

        double outpost_vw = (double)J_TRACK.config_["ekf"]["outpost_vw"];

        this->armor_state_(R) = (double)J_TRACK.config_["ekf"]["outpost_radius"];

        if (target_state == 2)
        {
            if (this->init_outpost_)
            {
                double delta_x = this->best_armor_.x - this->x_pri_;
                if (std::fabs(delta_x) < (double)J_TRACK.config_["ekf"]["limit_minus_x"])
                {
                    if (std::fabs(this->theta_d_ + delta_x) < (double)J_TRACK.config_["ekf"]["limit_theta"])
                    {
                        this->theta_d_ += delta_x;
                    }
                    this->now_interval_ = this->last_timestamp_;
                }
                else
                {
                    if (this->init_interval_)
                    {
                        auto time_minus = function::timestampMinus(this->now_interval_, this->last_interval_) / 1e3;
                        std::cout << time_minus << std::endl;
                        this->last_interval_ = this->last_timestamp_;
                        this->now_interval_ = this->last_timestamp_;
                        if (time_minus < (double)J_TRACK.config_["ekf"]["limit_time_minus"] && time_minus > 0.2)
                        {
                            int outpost_deque_size;
                            J_TRACK.config_["ekf"]["limit_deque_size"] >> outpost_deque_size;
                            this->armor_state_(THETA) = this->tf_.transform_yaw_c2w_rad(0. - time_minus / 2. * armor_state_(VW), car_pose[0], this->armor_count_);
                            double outpost2armor_x = -this->armor_state_(R) * std::sin(armor_state_(THETA));
                            double outpost2armor_z = -this->armor_state_(R) * std::cos(armor_state_(THETA));

                            this->armor_state_(XC) = EkfTracker::insertDequeReturn(this->x_w_, outpost_deque_size, m_armor_centre_in_world_frame.x() / 1e3 - outpost2armor_x);
                            this->armor_state_(YA) = EkfTracker::insertDequeReturn(this->y_w_, outpost_deque_size, m_armor_centre_in_world_frame.y() / 1e3);
                            this->armor_state_(ZC) = EkfTracker::insertDequeReturn(this->z_w_, outpost_deque_size, m_armor_centre_in_world_frame.z() / 1e3 - outpost2armor_z);
                        }

                        std::cout << "theta: " << this->armor_state_(THETA) << " " << "vw: " << this->armor_state_(VW) << std::endl;
                    }
                    else
                    {
                        this->init_interval_ = true;
                        this->last_interval_ = this->last_timestamp_;
                    }
                }

                if (mode == 1)
                {
                    this->armor_state_(XC) = EkfTracker::insertDequeReturn(this->x_w_hat_, 200, m_armor_centre_in_world_frame.x() / 1e3);
                    this->armor_state_(YA) = EkfTracker::insertDequeReturn(this->y_w_hat_, 200, m_armor_centre_in_world_frame.y() / 1e3);
                    this->armor_state_(ZC) = EkfTracker::insertDequeReturn(this->z_w_hat_, 200, m_armor_centre_in_world_frame.z() / 1e3);
                }
                else
                {
                    EkfTracker::insertDequeReturn(this->x_w_hat_, 200, m_armor_centre_in_world_frame.x() / 1e3);
                    EkfTracker::insertDequeReturn(this->y_w_hat_, 200, m_armor_centre_in_world_frame.y() / 1e3);
                    EkfTracker::insertDequeReturn(this->z_w_hat_, 200, m_armor_centre_in_world_frame.z() / 1e3);
                }
                x_pri_ = this->best_armor_.x;
            }
            else
            {
                this->armor_state_(THETA) = this->best_armor_.direction_angle.to_rad();
                this->init_outpost_ = true;
            }
        }

        this->armor_state_(VW) = this->theta_d_ < 0 ? outpost_vw : -outpost_vw;
        this->armor_state_(VX) = 0;
        this->armor_state_(VY) = 0;
        this->armor_state_(VZ) = 0;
        this->m_diff_this_y_2_previous_y = 0.;
        this->ekf_.setState(this->armor_state_);
    }
    //    std::cout << "Armor_State: " << armor_state_(YA) << std::endl<< " state: " << state << std::endl;

    double this_radius = this->armor_state_(R);
    double other_radius = this->another_r_;

    // std::cout << armor_state_.transpose() << std::endl;

    double car_x = this->armor_state_(XC);
    double car_y = this->armor_state_(YA);
    double car_z = this->armor_state_(ZC);
    double car_vx = 0;
    double car_vz = 0;
    double car_vy = 0;
    double car_vw = this->armor_state_(VW);

    Angle direction_angle = Angle::from_rad(armor_state_(THETA));

    double y1 = this->armor_state_(YA);
    double y2 = this->armor_state_(YA) + this->m_diff_this_y_2_previous_y;

    m_posterior_armors.clear();
    for (int i = 0; i < this->armor_count_; ++i)
    {
        Armor_Attribute armor;
        Angle armor_direction_angle = direction_angle + i * 90_deg;
        armor.direction_angle = armor_direction_angle;
        double armor_radius;
        if (this->armor_count_ != 4)
            armor_radius = this_radius;
        else
            armor_radius = i % 2 == 0 ? this_radius : other_radius;

        armor.x = car_x + armor_radius * std::sin(armor_direction_angle.to_rad());
        armor.z = car_z + armor_radius * std::cos(armor_direction_angle.to_rad());

        if (this->armor_count_ != 4)
            armor.y = y1;
        else
            armor.y = i % 2 == 0 ? y1 : y2;
        
        armor.x *= 1000.0;
        armor.y *= 1000.0;
        armor.z *= 1000.0;
        m_posterior_armors.emplace_back(armor);
    }
    return is_armor_jump;
}

const std::vector<Armor_Attribute> &EkfTracker::getPosteriorArmors() const
{
    return m_posterior_armors;
}

EkfTracker::EkfTracker()
{
    this->measurement_ = Eigen::VectorXd::Zero(4);
    this->armor_state_ = Eigen::VectorXd::Zero(9);

    // 状态转移函数
    auto F = [this](const Eigen::VectorXd &x) {
        Eigen::VectorXd x_new = x;
        x_new(XC) += x(VX) * this->dt_;
        x_new(YA) += x(VY) * this->dt_;
        x_new(ZC) += x(VZ) * this->dt_;
        x_new(THETA) += x(VW) * this->dt_;

        // 角度归一化：
        x_new(THETA) = Angle::from_rad(x_new(THETA)).to_rad();

        return x_new;
    };

    // 状态转移函数雅可比矩阵
    auto calc_jacobian_F = [this](const Eigen::VectorXd &x_post)
    {
        Eigen::MatrixXd jacobian_F(9, 9);
        jacobian_F << 1, this->dt_, 0, 0, 0, 0, 0, 0, 0,
            0, 1, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 1, this->dt_, 0, 0, 0, 0, 0,
            0, 0, 0, 1, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 1, this->dt_, 0, 0, 0,
            0, 0, 0, 0, 0, 1, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 1, this->dt_, 0,
            0, 0, 0, 0, 0, 0, 0, 1, 0,
            0, 0, 0, 0, 0, 0, 0, 0, 1;
        return jacobian_F;
    };

    // 观测函数
    auto H = [](const Eigen::VectorXd &x) {
        Eigen::VectorXd z(4);
        double xc = x(XC);
        double ya = x(YA);
        double zc = x(ZC);
        double theta = x(THETA);
        double r = x(R);

        z(0) = xc + r * std::sin(theta);
        z(1) = ya;
        z(2) = zc + r * std::cos(theta);
        z(3) = theta;

        return z;
    };

    // 观测函数雅可比矩阵
    auto calc_jacobian_H = [](const Eigen::VectorXd &x) {
        double theta = x(THETA);
        double r = x(R);

        Eigen::MatrixXd jacobian_H(4, 9);
        jacobian_H << 1, 0, 0, 0, 0, 0, r * std::cos(theta), 0, std::sin(theta),
             0, 0, 1, 0, 0, 0, 0, 0, 0,
             0, 0, 0, 0, 1, 0, -r * std::sin(theta), 0, std::cos(theta),
             0, 0, 0, 0, 0, 0, 1, 0, 0;

        return jacobian_H;
    };

    // 过程噪声函数
    auto calc_Q = [this]() {
        double t = this->dt_;
        double x = (double) J_TRACK.config_["ekf"]["sigma2_q_xyz"];
        double y = (double) J_TRACK.config_["ekf"]["sigma2_yaw"];
        double r = (double) J_TRACK.config_["ekf"]["sigma2_q_r"];

        double q_x_x = std::pow(t, 4) / 4. * x;
        double q_x_vx = std::pow(t, 3) / 2. * x;
        double q_vx_vx = std::pow(t, 2) * x;

        double q_y_y = std::pow(t, 4) / 4. * y;
        double q_y_vy = std::pow(t, 3) / 2. * y;
        double q_vy_vy = std::pow(t, 2) * y;

        double q_r = std::pow(t, 2) * r;

        Eigen::MatrixXd q(9, 9);

        q << q_x_x, q_x_vx, 0, 0, 0, 0, 0, 0, 0,
                q_x_vx, q_vx_vx, 0, 0, 0, 0, 0, 0, 0,
                0, 0, q_x_x, q_x_vx, 0, 0, 0, 0, 0,
                0, 0, q_x_vx, q_vx_vx, 0, 0, 0, 0, 0,
                0, 0, 0, 0, q_x_x, q_x_vx, 0, 0, 0,
                0, 0, 0, 0, q_x_vx, q_vx_vx, 0, 0, 0,
                0, 0, 0, 0, 0, 0, q_y_y, q_y_vy, 0,
                0, 0, 0, 0, 0, 0, q_y_vy, q_vy_vy, 0,
                0, 0, 0, 0, 0, 0, 0, 0, q_r;

        return q;
    };

    // 
    auto calc_R = [this](const Eigen::VectorXd &z) {
        double x = (double) J_TRACK.config_["ekf"]["r_xz"];
        double y = (double) J_TRACK.config_["ekf"]["r_yaw"];
        //        double d = std::sqrt(z[0] * z[0] + z[1] * z[1] + z[2] * z[2]);
        Eigen::DiagonalMatrix<double, 4> r;
        r.diagonal() << std::fabs(x * z[0]), std::fabs(x * z[1]), std::fabs(x * z[2]), y;
        return r;
    };

    auto modify_error = [this](const Eigen::VectorXd &error) {
        Eigen::VectorXd modified = error;
        modified(3) = Angle::limit_rad(error(3));
        return modified;
    };

    Eigen::DiagonalMatrix<double, 9> p0;
    p0.setIdentity();

    this->is_init_ = false;
    this->ekf_ = ExtendedKalmanFilter(
        F,
        calc_jacobian_F,
        H,
        calc_jacobian_H,
        calc_Q,
        calc_R,
        modify_error,
        p0
    );
}
