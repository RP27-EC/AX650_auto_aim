#pragma once
#include <Eigen/Core>
#include <Eigen/Dense>
#include <functional>
#include <iostream>
#include <vector>
class ExtendedKalmanFilter
{
public:
    ExtendedKalmanFilter() = default;
    using VecVecFunc = std::function<Eigen::VectorXd(const Eigen::VectorXd &)>;
    using VecMatFunc = std::function<Eigen::MatrixXd(const Eigen::VectorXd &)>;
    using VoidMatFunc = std::function<Eigen::MatrixXd()>;

    explicit ExtendedKalmanFilter(
            const VecVecFunc &F,
            const VecMatFunc &calc_jacobian_F,
            const VecVecFunc &H,
            const VecMatFunc &calc_jacobian_H,
            const VoidMatFunc &calc_Q,
            const VecMatFunc &calc_R,
            const VecVecFunc &modify_error,
            const Eigen::MatrixXd &P0);
    /*****
     超参数解释：
     F:非线性向量函数，相当于状态转移方程，根据当前状态预测下一个状态
     H:非线性向量函数，定义了观测模型，将系统状态映射到观测值
     calc_jacobian_F:用于计算当前状态f的雅可比矩阵
     calc_jacobian_H:用于计算观测模型h的雅可比矩阵
     calc_Q:建模过程噪声的协方差矩阵
     u_r:传感器观测噪声的协方差矩阵
     P0:初始状态的协方差矩阵
     *****/

    // Set the initial state
    void setState(const Eigen::VectorXd &x0);

    // Compute a predicted state
    Eigen::MatrixXd predict();

    // Update the estimated state based on measurement
    Eigen::MatrixXd update(const Eigen::VectorXd &observe_z);

private:
    // Process nonlinear vector function
    // 状态转移函数
    VecVecFunc m_F;
    // Observation nonlinear vector function
    // 观测函数
    VecVecFunc m_H;
    // Jacobian of f()
    // 状态转移函数雅可比矩阵计算函数
    VecMatFunc m_calc_jacobian_F;
    // Jacobian of H()
    // 观测函数雅可比矩阵计算函数
    VecMatFunc m_calc_jacobian_H;
    // Process noise covariance matrix
    // 过程噪声矩阵计算函数
    VoidMatFunc m_calc_Q;
    // Measurement noise covariance matrix
    // 观测噪声矩阵计算函数
    VecMatFunc m_calc_R;
    VecVecFunc m_modify_error;

    // Priori error estimate covariance matrix
    // 先验误差协方差
    Eigen::MatrixXd m_priori_P;
    // Posteriori error estimate covariance matrix
    // 后验误差协方差
    Eigen::MatrixXd m_posterior_P;

    // System dimensions
    unsigned int m_system_dim;

    // N-size identity
    Eigen::MatrixXd I;
    Eigen::MatrixXd I_R;
    // 先验估计的状态向量
    Eigen::VectorXd m_priori_x;

    // 后验估计的状态向量
    Eigen::VectorXd m_posterior_x;
};

