#include "ekf/ExtendedKalmanFilter.h"
#include <transform/transform_tools.h>

ExtendedKalmanFilter::ExtendedKalmanFilter(
    const VecVecFunc &F,
    const VecMatFunc &calc_jacobian_F,
    const VecVecFunc &H,
    const VecMatFunc &calc_jacobian_H,
    const VoidMatFunc &calc_Q,
    const VecMatFunc &calc_R,
    const VecVecFunc &modify_error,
    const Eigen::MatrixXd &P0)
    : m_F(F)
    , m_H(H)
    , m_calc_jacobian_F(calc_jacobian_F)
    , m_calc_jacobian_H(calc_jacobian_H)
    , m_calc_Q(calc_Q)
    , m_calc_R(calc_R)
    , m_modify_error(modify_error)
    , m_posterior_P(P0)
    , m_system_dim(P0.rows())
    , I(Eigen::MatrixXd::Identity(m_system_dim, m_system_dim))
    , I_R(Eigen::MatrixXd::Identity(4, 4))
    , m_priori_x(m_system_dim)
    , m_posterior_x(m_system_dim)
{
}



Eigen::MatrixXd ExtendedKalmanFilter::predict ()
{
    Eigen::MatrixXd F = m_calc_jacobian_F(m_posterior_x);
    Eigen::MatrixXd Q = m_calc_Q();

    m_priori_x = m_F(m_posterior_x);
    m_priori_P = F * m_posterior_P * F.transpose() + Q;

    m_posterior_x = m_priori_x;
    m_posterior_P = m_priori_P;
    return m_priori_x;
}

Eigen::MatrixXd ExtendedKalmanFilter::update(const Eigen::VectorXd &observe_z)
{
    Eigen::MatrixXd H = m_calc_jacobian_H(m_priori_x);
    Eigen::VectorXd observe_error = observe_z - m_H(m_priori_x);
    observe_error = m_modify_error(observe_error);

    Eigen::MatrixXd R = m_calc_R(observe_z);

    Eigen::MatrixXd K = m_priori_P * H.transpose() * (H * m_priori_P * H.transpose() + R).inverse();
    m_posterior_x = m_priori_x + K * observe_error;
    m_posterior_P = (I - K * H) * m_priori_P;

    return m_posterior_x;
}

void ExtendedKalmanFilter::setState (const Eigen::VectorXd & x0)
{
    m_posterior_x = x0;
}
