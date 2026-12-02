#ifndef PNP_ALGS_H
#define PNP_ALGS_H
#include <Eigen/Core>
#include <Eigen/Dense>

#include <opencv2/opencv.hpp>
#include <opencv2/core/eigen.hpp>

#include <sophus/se3.hpp>

#include <g2o/core/base_vertex.h>
#include <g2o/core/base_unary_edge.h>
#include <g2o/core/sparse_optimizer.h>
#include <g2o/core/block_solver.h>
#include <g2o/core/solver.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/core/optimization_algorithm_gauss_newton.h>
#include <g2o/solvers/dense/linear_solver_dense.h>

#include <transform/transform_tools.h>
#include <global/Struct.hpp>

#ifndef GLOG_USE_GLOG_EXPORT
#define GLOG_USE_GLOG_EXPORT
#endif

#include <ceres/ceres.h>
#include <ceres/rotation.h>

#include <any>
#include <future>
#include "global/PnPVariable.hpp"
namespace pnp_solver
{
    typedef std::vector<Eigen::Vector2d, Eigen::aligned_allocator<Eigen::Vector2d>> VecVector2d;
    typedef std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>> VecVector3d;
    typedef std::tuple<double, double> TupleVec;
    typedef std::vector<std::future<TupleVec>> VecFuture;
    typedef std::tuple<cv::Matx<double, 3, 3>, cv::Vec<double, 3>> MatXVector;

    /// vertex and edges used in g2o ba
    class VertexPose : public g2o::BaseVertex<6, Sophus::SE3d>
    {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        virtual void setToOriginImpl() override;

        /// left multiplication on SE3
        virtual void oplusImpl(const double *update) override;

        bool read(std::istream &in) override;

        bool write(std::ostream &out) const override;
    };

    class EdgeProjection : public g2o::BaseUnaryEdge<2, Eigen::Vector2d, VertexPose>
    {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        EdgeProjection(Eigen::Vector3d pos, Eigen::Matrix3d K);

        void computeError() override;

        void linearizeOplus() override;

        bool read(std::istream &in) override;

        bool write(std::ostream &out) const override;

    private:
        Eigen::Vector3d _pos3d;
        Eigen::Matrix3d K;
    };

    class CeresFunction
    {
    public:
        CeresFunction(
            const cv::Point3d &pw,
            const cv::Point2d &pi,
            const cv::Vec3d &t_vec,
            const RM2026::transform_tools::TF &u_from_c,
            const double &pitch,
            const double &roll);

        template <typename T>
        bool operator()(const T *const euler, T *residuals) const
        {
            Eigen::Matrix3<T> R_yaw = Eigen::AngleAxis<T>(euler[0], Eigen::Vector3d::UnitY().cast<T>()).matrix();
            Eigen::Matrix3<T> R_a2u = R_yaw * R_p_r_const_.cast<T>();
            Eigen::Matrix3<T> R_c2a = transfer_R_c2u_const_.cast<T>() * R_a2u;

            T r_vec[3];
            T R_c2a_arr[9];
            Eigen::Map<Eigen::Matrix3<T>>(R_c2a_arr, 3, 3) = R_c2a;
            ceres::RotationMatrixToAngleAxis(R_c2a_arr, r_vec);

            T pt1[3] = { T(pw_.x), T(pw_.y), T(pw_.z) };
            T pt2[3];
            ceres::AngleAxisRotatePoint(r_vec, pt1, pt2);

            pt2[0] += this->t_vec_[0];
            pt2[1] += this->t_vec_[1];
            pt2[2] += this->t_vec_[2];

            const T fx = T(CAM(0, 0));
            const T fy = T(CAM(1, 1));
            const T cx = T(CAM(0, 2));
            const T cy = T(CAM(1, 2));

            const T k1 = T(DIS(0));
            const T k2 = T(DIS(1));
            const T p1 = T(DIS(2));
            const T p2 = T(DIS(3));
            const T k3 = T(DIS(4));

            const T x = pt2[0] / pt2[2];
            const T y = pt2[1] / pt2[2];

            const T r2 = x * x + y * y;
            const T r4 = r2 * r2;
            const T r6 = r4 * r2;

            const T x_distorted = x * (T(1) + k1 * r2 + k2 * r4 + k3 * r6) + T(2) * p1 * x * y + p2 * (r2 + T(2) * x * x);
            const T y_distorted = y * (T(1) + k1 * r2 + k2 * r4 + k3 * r6) + p1 * (r2 + T(2) * y * y) + T(2) * p2 * x * y;

            const T pix = T(fx * x_distorted + cx);
            const T piy = T(fy * y_distorted + cy);

            const T u = T(pi_.x);
            const T v = T(pi_.y);

            residuals[0] = u - pix;
            residuals[1] = v - piy;
            return true;
        }

    private:
        cv::Point3d pw_;
        cv::Point2d pi_;
        cv::Vec3d t_vec_;
        RM2026::transform_tools::TF m_u_from_c;
        double pitch_;
        double roll_;

        Eigen::Matrix3d transfer_R_c2u_const_;
        Eigen::Matrix3d R_p_r_const_;
    };

    class YawPriorCost
    {
    public:
        YawPriorCost(double weight) : weight_(weight) {}
        template <typename T>
        bool operator()(const T* const params, T* residuals) const
        {
            // params[0] 是 yaw
            residuals[0] = T(weight_) * params[0];
            residuals[1] = T(0);
            return true;
        }
    private:
        const double weight_;
    };

    class CeresSolver
    {
    public:
        CeresSolver() = default;
        ~CeresSolver() = default;

        static auto solver(
            const std::vector<cv::Point3d> &world_points,
            const cv::Vec<cv::Point2d, 4> &image_points,
            const cv::Vec<double, 3> &t_vec,
            const RM2026::transform_tools::TF &tf_unbiased_camera_frame_2_camera_frame,
            const double &pitch,
            const double &roll,
            const int &div_size) -> VecFuture;
    };

    class PnPAlgs
    {
    public:
        PnPAlgs();
        void landmarksFunc(
            const cv::Vec<cv::Point2d, 4> &landmarks,
            const RM2026::transform_tools::TFTree &tf_tree,
            const int &size,
            const int &num,
            ArmorPosture &armor_posture
        );

    private:
        std::shared_ptr<pnp_solver::CeresSolver> ceres_solver_;

        static cv::Vec<double, 3> rotationMatrixToEulerAngles(const cv::Matx<double, 3, 3> &R);

        double BA_cost(const VecVector3d &points_3d,
                       const VecVector2d &points_2d,
                       const cv::Matx<double, 3, 3> &K,
                       Sophus::SE3d &pose);

        [[maybe_unused]] static void bundleAdjustmentGaussNewton(
            const VecVector3d &points_3d,
            const VecVector2d &points_2d,
            const cv::Matx<double, 3, 3> &K,
            Sophus::SE3d &pose);

        static auto bundleAdjustmentG2O(
            const VecVector3d &points_3d,
            const VecVector2d &points_2d,
            const cv::Matx<double, 3, 3> &K,
            Sophus::SE3d &pose,
            const Eigen::Matrix3d &R,
            const Eigen::Vector3d &t) -> MatXVector;
        std::unordered_map<std::string, std::any> func_map_;
    };
}

#endif // PNP_ALGS_H
