#include "pnp/PnPAlgs.hpp"

#include <future>
#include <thread>

#include "global/PnPVariable.hpp"

#include "function/function.hpp"

#include "transform/frame_id.hpp"

using namespace RM2026::transform_tools;

pnp_solver::PnPAlgs::PnPAlgs()
{
    this->ceres_solver_ = std::make_shared<pnp_solver::CeresSolver>();
}

void pnp_solver::PnPAlgs::landmarksFunc(
    const cv::Vec<cv::Point2d, 4> &landmarks,
    const TFTree &tf_tree,
    const int &size,
    const int &num,
    ArmorPosture &armor_posture
)
{
    // PNP 算距离
    cv::Vec3d cv_c2a_rotation = cv::Vec<double, 3>{0., 0., 0.};
    cv::Vec3d cv_c2a_offset = cv::Vec<double, 3>{0., 0., 0.};
    cv::solvePnP(WORLD_POINTS[size], landmarks, CAM, DIS, cv_c2a_rotation, cv_c2a_offset, false, cv::SOLVEPNP_IPPE);
    armor_posture.pnp_src_c2a_rotation = cv_c2a_rotation;
    armor_posture.pnp_src_c2a_offset = cv_c2a_offset;

    // 带约束的 PNP
    TF u_from_c = tf_tree.calculate_relative_TF(camera_frame_id, unbiased_camera_frame_id);
    double pitch = num == 6 ? (-(double)J_TRACK.config_["pnp"]["fixed_pitch"]) / 180.0 * M_PI : ((double)J_TRACK.config_["pnp"]["fixed_pitch"]) / 180 * M_PI;
    double roll = 0.;
    auto ress = ceres_solver_->solver(
        WORLD_POINTS[size],
        landmarks,
        cv_c2a_offset,
        u_from_c,
        pitch,
        roll,
        (int)J_TRACK.config_["pnp"]["filter_div_size"]
    );

    //同步返回的结果，在不同迭代起点中，选择成本最小的那一个
    double min_cost_yaw_u2a = 0;
    double min_cost = std::numeric_limits<double>::max();
    for (auto &res : ress)
    {
        auto [yaw_u2a, cost] = res.get();
        if (cost < min_cost)
        {
            min_cost_yaw_u2a = yaw_u2a;
            min_cost = cost;
        }
    }
    TF a_tf_u(u_from_c * cv2eigen(cv_c2a_offset), Yaw(Angle::from_rad(min_cost_yaw_u2a)), Pitch(Angle::from_rad(pitch)), Roll(Angle::from_rad(roll)));
    TF a_tf_c = a_tf_u * u_from_c;

    // 储存pnp结果（相机坐标系原点到装甲板坐标系原点的偏移）
    armor_posture.constrained_pnp_cost = min_cost;
    armor_posture.armor_centre_in_unbiased_camera_frame = a_tf_u.get_cv_offset();

    // 对旋转矩阵与平移向量进行BA优化
    VecVector3d pts_3d_eigen;
    VecVector2d pts_2d_eigen;
    for (size_t i = 0; i < WORLD_POINTS[size].size(); ++i)
    {
        pts_3d_eigen.emplace_back(WORLD_POINTS[size][i].x, WORLD_POINTS[size][i].y, WORLD_POINTS[size][i].z);
        pts_2d_eigen.emplace_back(landmarks[static_cast<int>(i)].x, landmarks[static_cast<int>(i)].y);
    }

    Sophus::SE3d pose_gn = a_tf_c.get_transfer();
    Sophus::SE3d pose_g2o;
    auto [
        cv_optimal_c2a_rotation,
        cv_optimal_c2a_offset
    ] = PnPAlgs::bundleAdjustmentG2O(
        pts_3d_eigen,
        pts_2d_eigen,
        CAM,
        pose_g2o,
        a_tf_c.get_rotation(),
        a_tf_c.get_offset());
    armor_posture.constrained_pnp_cost += BA_cost(pts_3d_eigen, pts_2d_eigen, CAM, pose_gn);

    // 组成最优相机到装甲板TF
    TF optimal_a_from_c;
    optimal_a_from_c.set_rotation(cv2eigen(cv_optimal_c2a_rotation));
    optimal_a_from_c.set_offset(cv2eigen(cv_optimal_c2a_offset));

    // 转换到最优无偏相机系到装甲板系TF
    TF optimal_a_from_u = optimal_a_from_c * u_from_c.inversed();

    armor_posture.armor_centre_in_unbiased_camera_frame_ba = optimal_a_from_u.get_cv_offset();
    armor_posture.rvec_ba = optimal_a_from_c.get_cv_rotation();
    armor_posture.tvec_ba = optimal_a_from_c.get_cv_offset();
    armor_posture.yaw_unbiased_camera_2_armor = optimal_a_from_u.calculate_yaw().to_rad();
}

cv::Vec<double, 3> pnp_solver::PnPAlgs::rotationMatrixToEulerAngles(const cv::Matx<double, 3, 3> &R)
{
    double sy = std::sqrt(R(0, 0) * R(0, 0) + R(1, 0) * R(1, 0));
    bool singular = sy < 1e-6;
    double x, y, z;
    if (!singular)
    {
        x = std::atan2(R(2, 1), R(2, 2));
        y = std::atan2(-R(2, 0), sy);
        z = std::atan2(R(1, 0), R(0, 0));
    }
    else
    {
        x = std::atan2(-R(1, 2), R(1, 1));
        y = std::atan2(-R(2, 0), sy);
        z = 0;
    }
    return {x, y, z};
}


pnp_solver::CeresFunction::CeresFunction(
    const cv::Point3d &pw,
    const cv::Point2d &pi,
    const cv::Vec3d &t_vec,
    const RM2026::transform_tools::TF &u_from_c,
    const double &pitch,
    const double &roll)
    : pw_(pw)
    , pi_(pi)
    , t_vec_(t_vec)
    , m_u_from_c(u_from_c)
    , pitch_(pitch)
    , roll_(roll)
{
    Eigen::AngleAxisd R_pitch(pitch, Eigen::Vector3d::UnitX());
    Eigen::AngleAxisd R_roll(roll, Eigen::Vector3d::UnitZ());
    R_p_r_const_ = R_pitch.toRotationMatrix() * R_roll.toRotationMatrix();
    transfer_R_c2u_const_ = u_from_c.get_rotation();
}

auto pnp_solver::CeresSolver::solver(
    const std::vector<cv::Point3d> &world_points,
    const cv::Vec<cv::Point2d, 4> &image_points,
    const cv::Vec<double, 3> &t_vec,
    const RM2026::transform_tools::TF &u_from_c,
    const double &pitch,
    const double &roll,
    const int &div_size) -> VecFuture

{
    CV_Assert(div_size != 0);
    std::vector<double> yaw;
    yaw.resize(div_size);

    double div = M_PI / (div_size + 1.);
    for (int i = 0; i < div_size; ++i)
    {
        yaw[i] = -M_PI / 2. + div * (i + 1);
    }

    auto solve_function = [&](double yaw)
    {
        ceres::Problem problem;
        for (size_t i = 0; i < world_points.size(); ++i)
        {
            auto cost_function = new ceres::AutoDiffCostFunction<pnp_solver::CeresFunction, 2, 1>(
                new pnp_solver::CeresFunction(
                    world_points[i], image_points[i], t_vec,
                    u_from_c,
                    pitch, roll
                )
            );
            problem.AddResidualBlock(cost_function, nullptr, &yaw);
        }
        // auto cost_function2 = new ceres::AutoDiffCostFunction<pnp_solver::YawPriorCost, 2, 2>(
        //         new pnp_solver::YawPriorCost(
        //             2.0
        //         )
        //     );
        // problem.AddResidualBlock(cost_function2, nullptr, euler);

        ceres::Solver::Options options;
        options.linear_solver_type = ceres::DENSE_QR;
        options.max_num_iterations = 100;
        options.trust_region_strategy_type = ceres::LEVENBERG_MARQUARDT;
        options.minimizer_progress_to_stdout = false;
        //
        ceres::Solver::Summary summary;
        ceres::Solve(options, &problem, &summary);

        return std::make_tuple(yaw, summary.final_cost);
    };

    VecFuture res;
    res.resize(div_size);
    for (int i = 0; i < div_size; ++i)
    {
        try
        {
            res[i] = std::async(
                std::launch::async,
                solve_function,
                yaw[i]);
        }
        catch (const std::exception &e)
        {
            std::cerr << "ceres-solver: " << e.what() << std::endl;
        }
    }

    //返回结果
    return res;
}

double pnp_solver::PnPAlgs::BA_cost(
    const VecVector3d &points_3d,
    const VecVector2d &points_2d,
    const cv::Matx<double, 3, 3> &K,
    Sophus::SE3d &pose)
{
    double fx = K.val[0];
    double fy = K.val[4];
    double cx = K.val[2];
    double cy = K.val[5];
    double cost = 0;

    for (size_t i = 0; i < points_3d.size(); i++)
    {
        Eigen::Vector3d pc = pose * points_3d[i];
        Eigen::Vector2d proj(fx * pc[0] / pc[2] + cx, fy * pc[1] / pc[2] + cy);
        Eigen::Vector2d e = points_2d[i] - proj;
        cost += e.squaredNorm();
    }
    return cost;
}

auto pnp_solver::PnPAlgs::bundleAdjustmentG2O(
    const VecVector3d &points_3d,
    const VecVector2d &points_2d,
    const cv::Matx<double, 3, 3> &K,
    Sophus::SE3d &pose,
    const Eigen::Matrix3d &R,
    const Eigen::Vector3d &t) -> MatXVector
{
    Sophus::SE3d init_pose(R, t);

    double fx = K.val[0];
    double fy = K.val[4];
    double cx = K.val[2];
    double cy = K.val[5];

    double init_cost = 0.;

    for (size_t i = 0; i < points_3d.size(); i++)
    {
        Eigen::Vector3d pc = init_pose * points_3d[i];
        Eigen::Vector2d proj(fx * pc[0] / pc[2] + cx, fy * pc[1] / pc[2] + cy);
        Eigen::Vector2d e = points_2d[i] - proj;
        init_cost += e.squaredNorm();
    }

    typedef g2o::BlockSolver<g2o::BlockSolverTraits<6, 3>> BlockSolverType;           // pose is 6, landmark is 3
    typedef g2o::LinearSolverDense<BlockSolverType::PoseMatrixType> LinearSolverType; // 线性求解器类型

    auto solver = new g2o::OptimizationAlgorithmGaussNewton(
        g2o::make_unique<BlockSolverType>(g2o::make_unique<LinearSolverType>()));

    g2o::SparseOptimizer optimizer;
    optimizer.setAlgorithm(solver);
    optimizer.setVerbose(false);

    auto *vertex_pose = new VertexPose();
    vertex_pose->setId(0);
    vertex_pose->setEstimate(Sophus::SE3d(R, t));
    optimizer.addVertex(vertex_pose);

    Eigen::Matrix3d K_eigen;
    K_eigen << K.val[0], K.val[1], K.val[2],
        K.val[3], K.val[4], K.val[5],
        K.val[6], K.val[7], K.val[8];

    int index = 1;
    for (size_t i = 0; i < points_2d.size(); ++i)
    {
        const auto &p2d = points_2d[i];
        const auto &p3d = points_3d[i];
        auto edge = new EdgeProjection(p3d, K_eigen);
        edge->setId(index);
        edge->setVertex(0, vertex_pose);
        edge->setMeasurement(p2d);
        edge->setInformation(Eigen::Matrix2d::Identity());
        optimizer.addEdge(edge);
        ++index;
    }
    optimizer.setVerbose(false);
    optimizer.initializeOptimization();
    optimizer.optimize(10);
    pose = vertex_pose->estimate();

    // test
    double now_cost = 0;
    // compute cost
    for (size_t i = 0; i < points_3d.size(); i++)
    {
        Eigen::Vector3d pc = pose * points_3d[i];
        Eigen::Vector2d proj(fx * pc[0] / pc[2] + cx, fy * pc[1] / pc[2] + cy);
        Eigen::Vector2d e = points_2d[i] - proj;
        now_cost += e.squaredNorm();
    }
    // test
    //     std::cout << "pnp_cost: " << now_cost << " " << init_cost <<std::endl;
    cv::Vec<double, 3> t_vec;
    cv::Matx<double, 3, 3> r_matrix;
    auto res = now_cost < init_cost ? pose : init_pose;

    for (int i = 0; i < 3; ++i)
    {
        t_vec(i) = res.matrix()(i, 3);
        for (int j = 0; j < 3; ++j)
        {
            r_matrix(i, j) = res.matrix()(i, j);
        }
    }

    return std::make_tuple(r_matrix, t_vec);
}

void pnp_solver::PnPAlgs::bundleAdjustmentGaussNewton(
    const VecVector3d &points_3d,
    const VecVector2d &points_2d,
    const cv::Matx<double, 3, 3> &K,
    Sophus::SE3d &pose)
{
    typedef Eigen::Matrix<double, 6, 1> Vector6d;
    const int iterations = 10;

    double cost = 0.;
    double last_cost = 0.;

    double fx = K.val[0];
    double fy = K.val[4];
    double cx = K.val[2];
    double cy = K.val[5];

    for (int iter = 0; iter < iterations; ++iter)
    {
        Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
        Vector6d b = Vector6d::Zero();

        cost = 0.;

        for (size_t i = 0; i < points_3d.size(); ++i)
        {
            Eigen::Vector3d pc = pose * points_3d[i];

            double inv_z = 1. / pc[2];
            double inv_z_2 = inv_z * inv_z;

            Eigen::Vector2d proj(fx * pc[0] * inv_z + cx, fy * pc[1] * inv_z + cy);
            Eigen::Vector2d e = points_2d[i] - proj;

            cost += e.squaredNorm();

            Eigen::Matrix<double, 2, 6> J;
            J << -fx * inv_z,
                0,
                fx * pc[0] * inv_z_2,
                fx * pc[0] * pc[1] * inv_z_2,
                -fx - fx * pc[0] * pc[0] * inv_z_2,
                fx * pc[1] * inv_z,
                0,
                -fy * inv_z,
                fy * pc[1] * inv_z_2,
                fy + fy * pc[1] * pc[1] * inv_z_2,
                -fy * pc[0] * pc[1] * inv_z_2,
                -fy * pc[0] * inv_z;

            H += J.transpose() * J;
            b += -J.transpose() * e;
        }

        Vector6d dx;
        dx = H.ldlt().solve(b);

        if (std::isnan(dx[0]))
        {
            std::cout << "result is nan!" << std::endl;
            return;
        }

        if (iter > 0 && cost >= last_cost)
        {
            //            std::cout << "cost: " << cost << ", last cost: " << last_cost << std::endl;
            break;
        }

        pose = Sophus::SE3d::exp(dx) * pose;
        last_cost = cost;

        if (dx.norm() < 1e-6)
        {
            break;
        }
    }
}

void pnp_solver::VertexPose::setToOriginImpl()
{
    _estimate = Sophus::SE3d();
}

void pnp_solver::VertexPose::oplusImpl(const double *update)
{
    Eigen::Matrix<double, 6, 1> update_eigen;
    update_eigen << update[0], update[1], update[2], update[3], update[4], update[5];
    _estimate = Sophus::SE3d::exp(update_eigen) * _estimate;
}

bool pnp_solver::VertexPose::read(std::istream &in) {}

bool pnp_solver::VertexPose::write(std::ostream &out) const {}

pnp_solver::EdgeProjection::EdgeProjection(Eigen::Vector3d pos, Eigen::Matrix3d K) : _pos3d(std::move(pos)), K(std::move(K)) {}

void pnp_solver::EdgeProjection::computeError()
{
    const VertexPose *v = dynamic_cast<VertexPose *>(_vertices[0]);
    Sophus::SE3d T = v->estimate();
    Eigen::Vector3d pos_pixel = K * (T * _pos3d);
    pos_pixel /= pos_pixel[2];
    _error = _measurement - pos_pixel.head<2>();
}

void pnp_solver::EdgeProjection::linearizeOplus()
{
    const VertexPose *v = dynamic_cast<VertexPose *>(_vertices[0]);
    Sophus::SE3d T = v->estimate();
    Eigen::Vector3d pos_cam = T * _pos3d;
    double fx = K(0, 0);
    double fy = K(1, 1);
    //        double cx = _K(0, 2);
    //        double cy = _K(1, 2);
    double X = pos_cam[0];
    double Y = pos_cam[1];
    double Z = pos_cam[2];
    double Z2 = Z * Z;
    _jacobianOplusXi
        << -fx / Z,
        0, fx * X / Z2, fx * X * Y / Z2, -fx - fx * X * X / Z2, fx * Y / Z,
        0, -fy / Z, fy * Y / (Z * Z), fy + fy * Y * Y / Z2, -fy * X * Y / Z2, -fy * X / Z;
}

bool pnp_solver::EdgeProjection::read(std::istream &in) {}

bool pnp_solver::EdgeProjection::write(std::ostream &out) const {}