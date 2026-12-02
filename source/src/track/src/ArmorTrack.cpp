#include "ArmorTrack.hpp"

#include "transform/Transform.hpp"

#include "function/function.hpp"

#include <cstdlib>

using namespace RM2026::transform_tools;
using namespace RM2026::transform_tools::literals;

void ArmorTrack::updateInfo(LfStack<InputFrameWithNNResults> &input_stack, LfStack<cv::Mat> &result_stack)
{
    std::optional<InputFrameWithNNResults> src_input_with_nnresult = input_stack.pop();

    while (!src_input_with_nnresult)
        src_input_with_nnresult = input_stack.pop();

    if (this->mode_ == "debug")
    {
        J_TRACK.updateJson();
    }
    this->track_input_.timestamp = src_input_with_nnresult->timestamp;
    this->track_input_.cd = src_input_with_nnresult->cd;
    this->track_mat_ = std::move(src_input_with_nnresult->ori_mat);
    int mode = this->track_input_.cd.mode;

    m_tf_tree[gimbal_frame_id].set_rotation(
        Yaw(-Angle::from_ECS_degree(src_input_with_nnresult->cd.yaw)),
        Pitch(-Angle::from_ECS_degree(src_input_with_nnresult->cd.pitch)),
        Roll(-Angle::from_ECS_degree(src_input_with_nnresult->cd.roll))
    );
    m_tf_tree[unbiased_camera_frame_id].setTF(
        m_tf_tree.calculate_absolute_TF(camera_frame_id).get_offset(),
        Yaw(-Angle::from_ECS_degree(src_input_with_nnresult->cd.yaw))
    );

    if (mode == AIMMODE::AIM || mode == AIMMODE::OUTPOST || mode == AIMMODE::HITHERO)
    {

        this->updatePosture(*src_input_with_nnresult);

        this->updateTimeInterval(src_input_with_nnresult->timestamp);

        this->chooseTarget();

        this->aimStrategy();

        // foxglove::Time timestamp_now = function::getNowTimestamp();
        // int fps = (1.f/(timestamp_now.nsec() - debug_timestamp.nsec())) * 1e+09 ;
        // debug_timestamp =  timestamp_now;
        // std::cout<<"FPS"  <<fps<<std::endl;
        // result_stack.push(track_mat_);
    }
    else
    {

        // std::cout << "Reset Ekf due to Mode Change \n";
        // for (int x = 0; x < 7; x++) {
        //     this->reset(x);
        // }

        if (mode == SMALL_BUFF || mode == BIG_BUFF)
        {

            m_send_data.yaw = src_input_with_nnresult->bd.yaw;
            m_send_data.pitch = src_input_with_nnresult->bd.pitch;
            m_send_data.fire_cnt = src_input_with_nnresult->bd.shoot_enable;
            m_send_data.is_find_buff = src_input_with_nnresult->bd.is_find_buff;
            sp_.send(m_send_data);
        }
    }
}

ArmorTrack::ArmorTrack(SerialPort &sp, std::string &mode) : mode_(mode), sp_(sp), m_tf_tree(world_frame_id)
{
    this->last_dune_ = -1;
    this->last_image_timestamp_ = function::getNowTimestamp();

    m_tf_tree.add_TF(RM2026::transform_tools::TF(), world_frame_id, gimbal_frame_id);
    m_tf_tree.add_TF(
        RM2026::transform_tools::TF(Eigen::Vector3d(
            J_TRACK.config_["transform"]["x_offset"],
            J_TRACK.config_["transform"]["y_offset"],
            J_TRACK.config_["transform"]["z_offset"]
        )),
        gimbal_frame_id,
        camera_frame_id
    );
    m_tf_tree.add_TF(RM2026::transform_tools::TF(), world_frame_id, unbiased_camera_frame_id);
}

void ArmorTrack::update_but_no_send(LfStack<InputFrameWithNNResults> &i_i,LfStack<SendData> &vd_stack)
{
    std::optional<InputFrameWithNNResults> opt_i_f = i_i.pop();

    while (!opt_i_f.has_value())
    {
        opt_i_f = i_i.pop();
    }
    if (this->mode_ == "debug")
    {
        J_TRACK.updateJson();
    }
    this->track_input_.timestamp = opt_i_f.value().timestamp;
    this->track_input_.cd = opt_i_f.value().cd;
    this->track_mat_ = std::move(opt_i_f.value().ori_mat);
    int mode = this->track_input_.cd.mode;
    if (mode == AIMMODE::AIM || mode == AIMMODE::OUTPOST || mode == AIMMODE::HITHERO)
    {

        this->updatePosture(opt_i_f.value());

        this->updateTimeInterval(opt_i_f.value().timestamp);

        this->chooseTarget();

        // this->aimStrategy(vd_stack);

    }
    else
    {

        // std::cout << "Reset Ekf due to Mode Change \n";
        // for (int x = 0; x < 7; x++) {
        //     this->reset(x);
        // }

        if (mode == SMALL_BUFF || mode == BIG_BUFF)
        {

            m_send_data.yaw = opt_i_f.value().bd.yaw;
            m_send_data.pitch = opt_i_f.value().bd.pitch;
            m_send_data.fire_cnt = opt_i_f.value().bd.shoot_enable;
            m_send_data.is_find_buff = opt_i_f.value().bd.is_find_buff;
            sp_.send(m_send_data);
        }
    }
}

void ArmorTrack::updateTimeInterval(const foxglove::Time &image_timestamp)
{
    this->detect_interval_ = function::timestampMinus(function::getNowTimestamp(), image_timestamp) / 1e3;
    this->time_interval_ = function::timestampMinus(image_timestamp, this->last_image_timestamp_) / 1e3 /* + this->detect_interval_*/;
    // std::cout << "this->detect_interval_" << this->detect_interval_ <<std::endl;
    // std::cout << "this->time_interval_" << this->time_interval_ <<std::endl;
    this->last_image_timestamp_ = image_timestamp;
}

void ArmorTrack::reset(const int &num)
{
    m_targets[num].target_info.state = LOST;
    m_targets[num].drop_frame = 0.;
    m_targets[num].found_frame = 0.;
    m_targets[num].historical_armor_pos.clear();

    this->ui_[num].bullets_.clear();

    this->ekf_predictors_[num].resetEkf();
}

void ArmorTrack::insertTargetVec(std::vector<ArmorPosture> &target_vec,
                                 const ArmorPosture &armor_cache,
                                 const size_t &&max_length)
{
    if (target_vec.size() >= max_length)
    {
        target_vec.erase(target_vec.begin());
        target_vec.emplace_back(armor_cache);
    }
    else
    {
        target_vec.emplace_back(armor_cache);
    }
}

auto ArmorTrack::frameLimit(const double &frame, const double &plus, const double &limit) -> double
{
    return frame + plus > limit ? limit : frame + plus;
}

double ArmorTrack::forStaticClassify(const int &num, const double &size)
{
    this->toStoreClassifyData(num, size);
    return this->toClassifyInfantry(num);
}

void ArmorTrack::toStoreClassifyData(const int &num, const double &size)
{
    static long long k = 0;

    if (k < (long long)(double)J_TRACK.config_["pnp"]["limit_of_size"])
    {
        this->classify_infantry_[num - 3] = this->classify_infantry_[num - 3] + (size - this->classify_infantry_[num - 3]) / (double)(k + 1);
        ++k;
    }
    //    std::cout <<  "num: " << num << " " << this->classify_infantry_[num - 3] << std::endl;
}

double ArmorTrack::toClassifyInfantry(const int &num)
{
    //    std::cout << num << ": " << this->classify_infantry_[num - 3] << std::endl;
    return this->classify_infantry_[num - 3] <= 0.5 ? 0.0 : 1.0;
}

/**
 * @brief 计算装甲板位姿
 * @param i_i
 */
void ArmorTrack::updatePosture(InputFrameWithNNResults &src_input_with_nnresult)
{
    // 车更新位姿
    this->car_pose_ = cv::Vec<double, 3>{
        src_input_with_nnresult.cd.yaw,
        src_input_with_nnresult.cd.pitch,
        src_input_with_nnresult.cd.roll
    };

    #ifdef DEBUG
    {
        // 绘制无偏相机坐标系，方便 Debug
        TF u_from_c = m_tf_tree.calculate_relative_TF(camera_frame_id, unbiased_camera_frame_id);
        u_from_c.set_offset(Eigen::Vector3d(0, 0, 5));
        Eigen::Vector3d pt0(0.0, 0.0, 0.0);
        Eigen::Vector3d pt1(1.0, 0.0, 0.0);
        Eigen::Vector3d pt2(0.0, 1.0, 0.0);
        Eigen::Vector3d pt3(0.0, 0.0, 1.0);
        Eigen::Vector3d pt0_in_camera = u_from_c.inversed() * pt0;
        Eigen::Vector3d pt1_in_camera = u_from_c.inversed() * pt1;
        Eigen::Vector3d pt2_in_camera = u_from_c.inversed() * pt2;
        Eigen::Vector3d pt3_in_camera = u_from_c.inversed() * pt3;
        cv::Vec<cv::Point3d, 4> unbiased_pts{
            {pt0_in_camera.x(), pt0_in_camera.y(), pt0_in_camera.z()},
            {pt1_in_camera.x(), pt1_in_camera.y(), pt1_in_camera.z()},
            {pt2_in_camera.x(), pt2_in_camera.y(), pt2_in_camera.z()},
            {pt3_in_camera.x(), pt3_in_camera.y(), pt3_in_camera.z()}};
        cv::Vec<cv::Point2d, 4> unbiased_pts_proj;
        cv::projectPoints(
            unbiased_pts,
            cv::Vec3d::zeros(),
            cv::Vec3d::zeros(),
            CAM, DIS,
            unbiased_pts_proj);
        // 蓝色是x轴，绿色是y轴
        cv::line(this->track_mat_, unbiased_pts_proj[0], unbiased_pts_proj[1], cv::Scalar(255, 0, 0), 1);
        cv::line(this->track_mat_, unbiased_pts_proj[0], unbiased_pts_proj[2], cv::Scalar(0, 255, 0), 1);
        cv::line(this->track_mat_, unbiased_pts_proj[0], unbiased_pts_proj[3], cv::Scalar(0, 0, 255), 1);
    }
    #endif

    if (this->last_dune_ != src_input_with_nnresult.cd.dune)
    {
        this->ekf_predictors_[OUTPOST].theta_d_ = 0.;
        this->last_dune_ = src_input_with_nnresult.cd.dune;
    }

    //根据模式过滤装甲板信息
    auto infos = std::move(src_input_with_nnresult.armor_infos);
    // 前哨站模式： mode = 4
    if (this->track_input_.cd.mode == 4)
    {
        for (auto &armor_info : infos)
        {
            if (armor_info.num == OUTPOST)
            {
                if (armor_info.center_point.x < (double)J_TRACK.config_["outpost"]["boundary"][0] ||
                    armor_info.center_point.x > (double)J_TRACK.config_["outpost"]["boundary"][1])
                {
                    continue;
                }
                armor_info.size = 0.;
                src_input_with_nnresult.armor_infos.emplace_back(armor_info);
            }
            else
            {
                continue;
            }
        }
    }
    else if (this->track_input_.cd.mode == 5)
    { // 英雄模式： mode = 5
        for (auto &armor_info : infos)
        {
            if (armor_info.num == HERO)
            {
                armor_info.size = 1.;
                src_input_with_nnresult.armor_infos.emplace_back(armor_info);
            }
            else
            {
                continue;
            }
        }
    }
    else
    {
        for (auto &armor_info : infos)
        {
            if (armor_info.num == OUTPOST)
            { // 除了前哨都打
                continue;
            }
            src_input_with_nnresult.armor_infos.emplace_back(armor_info);
        }
    }

    
    // armors size: big->1 small->0
    // 同时每个装甲板进行pnp求解
    track_input_.all_armor_postures.resize(src_input_with_nnresult.armor_infos.size());
    for (size_t i = 0; i < src_input_with_nnresult.armor_infos.size(); ++i)
    {   
        //获取角点
        cv::Vec<cv::Point2d, 4> landmarks(src_input_with_nnresult.armor_infos[i].end_points);
        int num = src_input_with_nnresult.armor_infos[i].num;
        switch (num)
        {
        case SENTRY:
            src_input_with_nnresult.armor_infos[i].size = 0.0;
            break;
        case HERO:
            src_input_with_nnresult.armor_infos[i].size = 1.0;
            break;
        case ENGINEER:
            src_input_with_nnresult.armor_infos[i].size = 0.0;
            break;
        case INFANTRY_3:
        case INFANTRY_4:
        case INFANTRY_5:
            src_input_with_nnresult.armor_infos[i].size = 0.0;
            break;
        case OUTPOST:
            src_input_with_nnresult.armor_infos[i].size = 0.0;
            break;
        case BASE:
            src_input_with_nnresult.armor_infos[i].size = double(int(src_input_with_nnresult.armor_infos[i].size + 0.5));
            break;
        default:
            std::cerr << "error num in update_posture: " << num << std::endl;
            CV_Assert(false);
        }
        int size = (int)src_input_with_nnresult.armor_infos[i].size;
        
        track_input_.all_armor_postures[i].armor = src_input_with_nnresult.armor_infos[i];
        // pnp，优化yaw
        pnp_solver_.landmarksFunc(
            landmarks,
            m_tf_tree,
            size,
            src_input_with_nnresult.armor_infos[i].num,
            track_input_.all_armor_postures[i]
        );

        //可视化重投影
        #ifdef DEBUG
        {
            cv::Vec<cv::Point2d, 4> fix_points;
            cv::projectPoints(
                WORLD_POINTS[size],
                track_input_.all_armor_postures[i].rvec_ba,
                track_input_.all_armor_postures[i].tvec_ba,
                CAM, DIS,
                fix_points
            );
            for (int j = 0; j < 4; ++j)
            {
                // 投影点（白色）
                cv::line(this->track_mat_, fix_points[j], fix_points[(j + 1) % 4], cv::Scalar(255, 255, 255), 1);
                // 识别点（红色）
                // cv::line(this->track_mat_, landmarks[j], landmarks[(j + 1) % 4], cv::Scalar(0, 0, 255), 1);
            }
            
            cv::Vec<cv::Point3d, 4> axis_3d_points{
                {0.0, 0.0, 0.0},
                {100, 0.0, 0.0},
                {0.0, 100, 0.0},
                {0.0, 0.0, 100}
            };
            cv::Vec<cv::Point2d, 4> axis_proj_points;
            cv::projectPoints(
                axis_3d_points,
                track_input_.all_armor_postures[i].rvec_ba,
                track_input_.all_armor_postures[i].tvec_ba,
                CAM, DIS,
                axis_proj_points
            );
            cv::line(this->track_mat_, axis_proj_points[0], axis_proj_points[1], cv::Scalar(255, 0, 0), 1);
            cv::line(this->track_mat_, axis_proj_points[0], axis_proj_points[2], cv::Scalar(0, 255, 0), 1);
            cv::line(this->track_mat_, axis_proj_points[0], axis_proj_points[3], cv::Scalar(0, 0, 255), 1);

            cv::Point2d text_pos = axis_proj_points[0];
            text_pos.y -= 10;
            cv::putText(
                track_mat_,
                std::to_string((int)(Angle::from_rad(track_input_.all_armor_postures[i].yaw_unbiased_camera_2_armor)).to_degree()),
                // std::to_string(size),
                text_pos,
                cv::FONT_HERSHEY_COMPLEX, 1, cv::Scalar(255, 255, 255), 2
            );
        }
        #endif
    }
}

void ArmorTrack::updateState(const int &num)
{
    if (num == 1 && std::getenv("RP_DEBUG_TRACK") != nullptr)
        std::cout << num << " found_frame:" << m_targets[num].found_frame << std::endl;
    if (!this->m_same_type_armor_posture[num].empty() && m_targets[num].target_info.state == LOST)
    { // first time
        m_targets[num].drop_frame = 0.;
        m_targets[num].found_frame = ArmorTrack::frameLimit(
            m_targets[num].found_frame,
            time_interval_,
            (double)J_TRACK.config_["selection"]["limit_found_frame"]
        );
        
        if (m_targets[num].found_frame >= (double)J_TRACK.config_["selection"]["min_found_frame"])
        {
            m_targets[num].target_info.state = FOUND;
            auto min_dis = DBL_MAX;
            ArmorPosture min_dis_armor;
            // 选择与无偏相机坐标系最对齐的那个装甲板
            for (auto &armor : this->m_same_type_armor_posture[num])
            {
                double armor_dis = cv::abs(armor.yaw_unbiased_camera_2_armor);
                if (armor_dis < min_dis)
                {
                    min_dis = armor_dis;
                    min_dis_armor = armor;
                }
            }
            ArmorTrack::insertTargetVec(this->m_targets[num].historical_armor_pos, min_dis_armor, 5);
        }
    }
    else if (this->m_targets[num].target_info.state != LOST)
    {
        if (!this->m_same_type_armor_posture[num].empty())
        {
            auto min_dis = DBL_MAX;
            ArmorPosture min_dis_armor;
            for (auto &armor : this->m_same_type_armor_posture[num])
            {
                double armor_dis = cv::norm(armor.yaw_unbiased_camera_2_armor);
                if (armor_dis < min_dis)
                {
                    min_dis = armor_dis;
                    min_dis_armor = armor;
                }
            }
            // if (this->cache_by_num_[num].size() == 2) {
            //     if (this->cache_by_num_[num][0].light_success != this->cache_by_num_[num][1].light_success) {
            //         if (this->cache_by_num_[num][0].light_success > this->cache_by_num_[num][1].light_success) {
            //             min_dis_armor = this->cache_by_num_[num][0];
            //         } else {
            //             min_dis_armor = this->cache_by_num_[num][1];
            //         }
            //     }
            // }
            m_targets[num].target_info.state = FOUND;
            m_targets[num].drop_frame = 0.;
            m_targets[num].found_frame = ArmorTrack::frameLimit(
                m_targets[num].found_frame,
                this->time_interval_,
                (double)J_TRACK.config_["selection"]["limit_found_frame"]
            );
            ArmorTrack::insertTargetVec(m_targets[num].historical_armor_pos, min_dis_armor, 5);
        }
        else
        {
            m_targets[num].target_info.state = DROP;
            m_targets[num].drop_frame = ArmorTrack::frameLimit(
                m_targets[num].drop_frame,
                this->time_interval_,
                (double)J_TRACK.config_["selection"]["limit_drop_frame"]
            );
            m_targets[num].found_frame = 0.;
        }
    }
    else if (this->m_same_type_armor_posture[num].empty() && m_targets[num].target_info.state == LOST && m_targets[num].found_frame != 0.)
    {
        m_targets[num].found_frame = 0.;
    }

    if (num == OUTPOST)
    {
        if (m_targets[num].drop_frame >= (double)J_TRACK.config_["selection"]["max_outpost_drop_frame"])
        {
            // std::cout << "Reset: " << num << std::endl;
            this->reset(num);
        }
    }
    else
    {
        if (m_targets[num].drop_frame >= (double)J_TRACK.config_["selection"]["max_drop_frame"])
        {
            // std::cout << "Reset: " << num << std::endl;
            this->reset(num);
        }
    }
}

TargetCache ArmorTrack::getBestTarget()
{
    if (m_targets[OUTPOST].target_info.state != LOST && this->track_input_.cd.mode == 4)
    {
        return m_targets[OUTPOST];
    }
    else if (m_targets[HERO].target_info.state != LOST && this->track_input_.cd.blood[HERO] > 0)
    {
        return m_targets[HERO]; // 优先打英雄
    }

    auto min_value = DBL_MAX;
    TargetCache min_value_target;
    for (int i = 0; i < INFANTRY_5; ++i)
    {
        if (m_targets[i].historical_armor_pos.empty())
        {
            continue;
        }
        ArmorPosture &armor = m_targets[i].historical_armor_pos.back();
        double position_gain = (double)J_TRACK.config_["strategy"]["position_gain"];
        double yaw_gain = (double)J_TRACK.config_["strategy"]["yaw_gain"];
        double value = cv::norm(armor.armor_centre_in_unbiased_camera_frame_ba) * position_gain + std::fabs(armor.yaw_unbiased_camera_2_armor) * yaw_gain;

        if (value < min_value)
        {
            min_value = value;
            min_value_target = m_targets[i];
        }
    }
    if (m_targets[BASE].target_info.state != LOST && (int)this->track_input_.cd.blood[BASE] < 1000)
    { // 基地两千血开花
        return m_targets[BASE];
    }

    if (min_value_target.historical_armor_pos.empty())
    {
        return {};
    }

    return min_value_target;
}

void ArmorTrack::chooseTarget()
{
    for (auto &armor_posture : m_same_type_armor_posture)
        armor_posture.clear();
    for (auto &armor_posture : this->track_input_.all_armor_postures)
        this->m_same_type_armor_posture[armor_posture.armor.num].emplace_back(armor_posture);
    
    for (int i = 0; i < ENEMY_NUM; ++i)
    {
        this->updateState(i);

        if (m_targets[i].target_info.state != LOST)
        {
            Eigen::Vector3d v;

            v << m_targets[i].historical_armor_pos.back().armor_centre_in_unbiased_camera_frame_ba[0] + (double)J_TRACK.config_["transform"]["x_offset"],
                 m_targets[i].historical_armor_pos.back().armor_centre_in_unbiased_camera_frame_ba[1] + (double)J_TRACK.config_["transform"]["y_offset"],
                 m_targets[i].historical_armor_pos.back().armor_centre_in_unbiased_camera_frame_ba[2] + (double)J_TRACK.config_["transform"]["z_offset"];

            m_targets[i].to_target_dis = v.norm() / 1e3;

            this->ekf_predictors_[i].update_dt(this->track_input_.timestamp);

            ArmorPosture &latest_armor_posture = this->m_targets[i].historical_armor_pos.back();

            this->ekf_predictors_[i].setEnemyArmorCount(i, int(latest_armor_posture.armor.size));

            this->ekf_predictors_[i].setBastArmorInWorld(
                cv2eigen(latest_armor_posture.armor_centre_in_unbiased_camera_frame_ba),
                latest_armor_posture.yaw_unbiased_camera_2_armor,
                m_tf_tree
            );

            // if (latest_armor_posture.armor.num == 1)
            //     std::cout << "Hero angle diff: " << ekf_predictors_[i].m_direction_angle_diff << std::endl;

            if (!this->ekf_predictors_[i].is_init_)
            {
                this->ekf_predictors_[i].initEkf();
            }

            double shoot_speed = (double)J_TRACK.config_["trajectory"]["shoot_speed"];
            // double speed_gun = sqrt(pow((double) J_TRACK.config_["trajectory"]["shoot_speed"], 2) - pow(i_c_.cd.v_y, 2));
            // double shoot_speed = speed_gun + i_c_.cd.v_x;

            bool is_armor_jump = this->ekf_predictors_[i].update(
                latest_armor_posture.armor_centre_in_unbiased_camera_frame_ba,
                this->car_pose_,
                m_targets[i].target_info.state,
                track_input_.cd.mode,
                latest_armor_posture.armor.num
            );

            // std::cout << ekf_predictors_->armor_state_(R) << std::endl;

            cv::Point2d draw_point;
            int index = 0;
            const std::vector<Armor_Attribute> &car_all_armors = ekf_predictors_[i].getPosteriorArmors();
            for (const auto &armor : car_all_armors)
            {
                Angle yaw_w2a = armor.direction_angle - 180_deg;
                Angle yaw_w2u = m_tf_tree.calculate_absolute_TF(unbiased_camera_frame_id).calculate_yaw();
                // yaw_w2a = yaw_w2u + yaw_u2a
                Angle yaw_u2a = yaw_w2a - yaw_w2u;

                Eigen::Vector3d w_armor_centre(armor.x, armor.y, armor.z);
                TF tf_u_from_w = m_tf_tree.calculate_absolute_TF(unbiased_camera_frame_id);
                Eigen::Vector3d u_armor_centre = tf_u_from_w * w_armor_centre;

                TF tf_a_from_u(
                    u_armor_centre,
                    Yaw(yaw_u2a),
                    Pitch(Angle::from_degree(
                        latest_armor_posture.armor.num == 6 ? 
                        (-(double)J_TRACK.config_["pnp"]["fixed_pitch"]) : 
                        ((double)J_TRACK.config_["pnp"]["fixed_pitch"]))
                    )
                );

                TF tf_u_from_c = m_tf_tree.calculate_relative_TF(camera_frame_id, unbiased_camera_frame_id);
                TF tf_a_from_c = tf_a_from_u * tf_u_from_c;

                cv::Vec<cv::Point2d, 4> fix_points;
                cv::projectPoints(
                    WORLD_POINTS[(int)latest_armor_posture.armor.size],
                    tf_a_from_c.get_cv_rotation(),
                    tf_a_from_c.get_cv_offset(),
                    CAM, DIS,
                    fix_points);
                for (int j = 0; j < 4; ++j)
                    cv::line(this->track_mat_, fix_points[j], fix_points[(j + 1) % 4], cv::Scalar(0, 255, 0), 1);
                
                if (index == 0)
                    draw_point = fix_points[3];
                index += 1;
            }

            Eigen::Vector3d car_cantre;
            car_cantre << ekf_predictors_[i].armor_state_(XC), ekf_predictors_[i].armor_state_(YA), ekf_predictors_[i].armor_state_(ZC);
            car_cantre *= 1000;
            TF c_from_w = m_tf_tree.calculate_absolute_TF(camera_frame_id);
            cv::Vec<cv::Point3d, 1> cv_car_centre;
            cv_car_centre[0] = eigen2cv(c_from_w * car_cantre);
            cv::Vec<cv::Point2d, 1> fix_points;
                cv::projectPoints(
                    cv_car_centre,
                    cv::Vec3d::zeros(),
                    cv::Vec3d::zeros(),
                    CAM, DIS,
                    fix_points);
            // cv::circle(track_mat_, fix_points[0], 20, cv::Scalar(0, 0, 255), -1);

            // if (is_armor_jump)
            //     cv::putText(
            //         track_mat_,
            //         std::to_string(i) + " armor jump!",
            //         draw_point,
            //         cv::FONT_HERSHEY_COMPLEX, 1, cv::Scalar(255, 255, 255), 2);
            Eigen::Vector3d w_armor_centre(car_all_armors[0].x, car_all_armors[0].y, car_all_armors[0].z);
            // cv::putText(
            //         track_mat_,
            //         std::to_string(w_armor_centre.norm()),
            //         draw_point,
            //         cv::FONT_HERSHEY_COMPLEX, 1, cv::Scalar(255, 255, 255), 2);
        }
    }

    if (m_best_target.target_info.state == LOST)
    {
        m_best_target = this->getBestTarget();
    }
    else
    {
        ArmorPosture target_last_frame = m_best_target.historical_armor_pos.back();
        if (m_targets[target_last_frame.armor.num].target_info.state == LOST)
        {
            m_best_target = this->getBestTarget();
        }
        else
        {
            m_best_target = m_targets[target_last_frame.armor.num];
        }
    }
}

auto ArmorTrack::calculateBulletNums(
    const double &beatable_theta,
    const double &vw,
    const double &max_bullets) -> double
{
    double life_time;
    if (vw < 0)
    {
        life_time = -(m_best_target.target_yaw + beatable_theta) / vw;
    }
    else if (vw > 0)
    {
        life_time = -(m_best_target.target_yaw - beatable_theta) / vw;
    }
    life_time = life_time < 0 ? 0 : life_time;
    double bullet_nums = life_time / (double)J_TRACK.config_["strategy"]["fire_interval"];
    return bullet_nums > max_bullets - 1 ? max_bullets - 1 : bullet_nums;
}

auto ArmorTrack::aimEnable(const EkfTracker &ekf) -> std::tuple<double, int>
{
    auto result = std::make_tuple(0.0, 0); // time nums

    double beatable_x = (double)J_TRACK.config_["strategy"]["beatable_x_slow"];
    double beatable_y = (double)J_TRACK.config_["strategy"]["beatable_y_slow"];
    double beatable_yaw = std::atan2(beatable_x, m_best_target.to_target_dis) / M_PI * 180. * (8192.0 / 360.0);
    double beatable_pitch = std::atan2(beatable_y, m_best_target.to_target_dis) / M_PI * 180. * (8192.0 / 360.0);

    double yaw_pose = this->car_pose_[0] + this->track_input_.cd.v_yaw * this->detect_interval_ / 360.0 * 8192.0;
    double pitch_pose = this->car_pose_[1] + this->track_input_.cd.v_pitch * this->detect_interval_ / 360.0 * 8192.0;
    auto aim_yaw = m_best_target.target_info.aim_res[0];
    auto aim_pitch = m_best_target.target_info.aim_res[1];

    double yaw_minus = std::fabs(yaw_pose - aim_yaw);
    double pitch_minus = std::fabs(pitch_pose - aim_pitch);

    double max_bullets = (double)J_TRACK.config_["strategy"]["max_bullets"];
    // double beatable_theta = (double) J_TRACK.config_["strategy"]["beatable_theta"] / 180.0 * M_PI;
    if (yaw_minus < beatable_yaw && pitch_minus < beatable_pitch)
    {
        if (m_best_target.target_info.mode != NORMAL)
        {
            // double life_time;
            // if (ekf.armor_state_(VW) < 0) {
            //     life_time = -(this->target_.target_yaw + beatable_theta) / ekf.armor_state_(VW);
            // } else if (ekf.armor_state_(VW) > 0) {
            //     life_time = -(this->target_.target_yaw - beatable_theta) / ekf.armor_state_(VW);
            // }
            // life_time = life_time < 0 ? 0 : life_time;
            // double bullet_nums = life_time / (double)J_TRACK.config_["strategy"]["fire_interval"];
            // bullet_nums = bullet_nums > max_bullets - 1 ? max_bullets - 1 : bullet_nums;
            if (m_best_target.target_info.mode == H_GYRO)
            {
                double high_beatable_theta = (double)J_TRACK.config_["strategy"]["high_beatable_theta"] / 180.0 * M_PI;
                double bullet_nums = this->calculateBulletNums(
                    high_beatable_theta,
                    ekf.armor_state_(VW),
                    (double)J_TRACK.config_["strategy"]["max_bullets"]);
                if (std::fabs(m_best_target.target_yaw) < high_beatable_theta)
                {
                    std::get<1>(result) = bullet_nums + 1.0;
                }
                else
                {
                    if (ekf.armor_state_(VW) * m_best_target.target_yaw < 0)
                    {
                        if (std::fabs(m_best_target.target_yaw) < high_beatable_theta * 2)
                        {
                            std::get<1>(result) = 1.0;
                            std::get<0>(result) = std::fabs(m_best_target.target_yaw / ekf.armor_state_(VW)) * 1e3;
                            // bool sign = std::signbit(ekf.armor_state_(VW));
                            // double bullet_nums = std::fabs(2 * beatable_theta / ekf.armor_state_(VW) / (double)J_TRACK.config_["strategy"]["fire_interval"]);
                            // std::cout << "---" << bullet_nums << std::endl;
                            // bullet_nums = bullet_nums > 3 ? 3 : int(bullet_nums + 0.5);
                            // std::get<1>(result) = bullet_nums + 1.0;
                            // double fix_target_yaw = sign == true ? this->target_.target_yaw - beatable_theta : -beatable_theta - this->target_.target_yaw;
                            // std::get<0>(result) = std::fabs(fix_target_yaw / ekf.armor_state_(VW)) * 1e3;
                            // std::cout << std::get<0>(result) << std::endl;
                        }
                    }
                    else
                    {
                        // std::get<1>(result) = 1.0;
                        // double fix_target_yaw = std::signbit(ekf.armor_state_(VW)) == true ? this->target_.target_yaw + M_PI / 2 : this->target_.target_yaw - M_PI / 2;
                        // std::get<0>(result) = std::fabs(fix_target_yaw / ekf.armor_state_(VW)) * 1e3;
                    }
                }
            }
            else
            {
                double slow_beatable_theta = (double)J_TRACK.config_["strategy"]["slow_beatable_theta"] / 180.0 * M_PI;
                if (std::fabs(m_best_target.target_yaw) < slow_beatable_theta)
                {
                    double bullet_nums = this->calculateBulletNums(
                        slow_beatable_theta,
                        ekf.armor_state_(VW),
                        (double)J_TRACK.config_["strategy"]["max_bullets"]);
                    std::get<1>(result) = bullet_nums + 1.0;
                }
            }
        }
        else if (m_best_target.target_info.mode == NORMAL)
        {
            std::get<1>(result) = max_bullets;
        }
    }
    return result;
}

void ArmorTrack::aimStrategy()
{
    if (m_best_target.target_info.state != LOST)
    {
        int num = m_best_target.historical_armor_pos.back().armor.num;
        int size = (int)m_best_target.historical_armor_pos.back().armor.size;
        auto &ekf = this->ekf_predictors_[num];
        auto &tf = ekf.tf_;

        m_send_data.yaw = m_best_target.target_info.aim_res[0];
        m_send_data.pitch = m_best_target.target_info.aim_res[1];

        if (m_best_target.historical_armor_pos.back().armor.num == OUTPOST)
        {
            auto yaw_offset = (double)J_TRACK.config_["strategy"]["yaw_offset"];
            auto pitch_offset = (double)J_TRACK.config_["strategy"]["pitch_offset"];
            auto roll_cos = std::fabs(std::cos((this->car_pose_[2] - 4096.0) / (8192.0 / 360.0) / 180.0 * M_PI));
            auto roll_sin = std::fabs(std::sin((this->car_pose_[2] - 4096.0) / (8192.0 / 360.0) / 180.0 * M_PI));
            m_send_data.yaw += yaw_offset * roll_cos + pitch_offset * roll_sin;
            m_send_data.pitch += yaw_offset * roll_sin + pitch_offset * roll_cos;
        }

        m_send_data.mode = 1;
        m_send_data.is_find_target = 1;

        auto ui_point = tf.transform_c2ui(m_best_target.historical_armor_pos.back().armor_centre_in_unbiased_camera_frame_ba, this->car_pose_);
        m_send_data.uix = ui_point.x;
        m_send_data.uiy = ui_point.y;

        m_send_data.detect_num = m_best_target.historical_armor_pos.back().armor.num;
        auto [timing, fire_cnt] = this->aimEnable(ekf);
        m_send_data.fire_cnt = fire_cnt;
        m_send_data.timing = timing;
        if (this->mode_ == "debug")
        {
            // cv::Point3d car_center_c = tf.transform_w2c(
            //     cv::Point3d(
            //         (ekf.armor_state_(XC) + ekf.armor_state_(VX) * ekf.tof_bullet_) * 1e3,
            //         (ekf.armor_state_(YA) * 1e3),
            //         (ekf.armor_state_(ZC) + ekf.armor_state_(VZ) * ekf.tof_bullet_) * 1e3
            //     ),
            //     this->car_pose_
            // );

            // std::vector<cv::Point3d> predict_armor_c;
            // std::vector<double> predict_armor_yaw_c;
            // for (auto &predict_armor : ekf.predict_armors_)
            // {
            //     predict_armor_c.emplace_back(tf.transform_w2c(cv::Point3d(
            //                                                       predict_armor.x * 1e3,
            //                                                       predict_armor.y * 1e3,
            //                                                       predict_armor.z * 1e3),
            //                                                   this->car_pose_));

            //     predict_armor_yaw_c.emplace_back(predict_armor.yaw + ekf.relative_yaw_fix_);
            // }

            // this->ui_[num].drawArmors(
            //     this->track_mat_,
            //     this->car_pose_,
            //     car_center_c,
            //     predict_armor_c,
            //     predict_armor_yaw_c,
            //     size,
            //     num,
            //     ekf.m_diff_this_y_2_previous_y);

            // cv::line(
            //     this->track_mat_,
            //     cv::Point(track_mat_.cols / 2, 0),
            //     cv::Point(track_mat_.cols / 2, track_mat_.rows),
            //     cv::Scalar(128, 128, 128));

            // cv::putText(
            //     this->track_mat_,
            //     std::to_string(m_send_data.fire_cnt),
            //     cv::Point(20, 70),
            //     cv::FONT_HERSHEY_COMPLEX,
            //     3,
            //     cv::Scalar(255, 255, 0));

            // cv::putText(
            //     this->track_mat_,
            //     std::to_string(m_best_target.historical_armor_pos.back().armor.num),
            //     cv::Point(20, 90),
            //     cv::FONT_HERSHEY_COMPLEX,
            //     3,
            //     cv::Scalar(255, 255, 0));

            if (std::getenv("RP_HEADLESS") == nullptr)
            {
                cv::namedWindow("track", cv::WINDOW_NORMAL);
                cv::imshow("track", this->track_mat_);
                cv::waitKey(1);
            }
        }
    }
    else
    {
        m_send_data.yaw = this->car_pose_[0];
        m_send_data.pitch = this->car_pose_[1];
        m_send_data.mode = 1;
        m_send_data.is_find_target = 0;
        m_send_data.fire_cnt = 0;
    }

    if (std::fabs(this->debug_yaw - m_send_data.yaw) > 200.f)
    {
        debug_int += 1;
        // std::cout << "yaw跳变!!!" << debug_int << std::endl;
    }

    debug_yaw = m_send_data.yaw;

    // this->sp_.send(this->vd_);
}

void ArmorTrack::aimStrategy(LfStack<SendData> &vd_stack)
{
     if (m_best_target.target_info.state != LOST)
    {
        int num = m_best_target.historical_armor_pos.back().armor.num;
        int size = (int)m_best_target.historical_armor_pos.back().armor.size;
        auto &ekf = this->ekf_predictors_[num];
        auto &tf = ekf.tf_;

        m_send_data.yaw = m_best_target.target_info.aim_res[0];
        m_send_data.pitch = m_best_target.target_info.aim_res[1];

        if (m_best_target.historical_armor_pos.back().armor.num == OUTPOST)
        {
            auto yaw_offset = (double)J_TRACK.config_["strategy"]["yaw_offset"];
            auto pitch_offset = (double)J_TRACK.config_["strategy"]["pitch_offset"];
            auto roll_cos = std::fabs(std::cos((this->car_pose_[2] - 4096.0) / (8192.0 / 360.0) / 180.0 * M_PI));
            auto roll_sin = std::fabs(std::sin((this->car_pose_[2] - 4096.0) / (8192.0 / 360.0) / 180.0 * M_PI));
            m_send_data.yaw += yaw_offset * roll_cos + pitch_offset * roll_sin;
            m_send_data.pitch += yaw_offset * roll_sin + pitch_offset * roll_cos;
        }

        m_send_data.mode = 1;
        m_send_data.is_find_target = 1;

        auto ui_point = tf.transform_c2ui(m_best_target.historical_armor_pos.back().armor_centre_in_unbiased_camera_frame_ba, this->car_pose_);
        m_send_data.uix = ui_point.x;
        m_send_data.uiy = ui_point.y;

        m_send_data.detect_num = m_best_target.historical_armor_pos.back().armor.num;
        auto [timing, fire_cnt] = this->aimEnable(ekf);
        m_send_data.fire_cnt = fire_cnt;
        m_send_data.timing = timing;
        if (this->mode_ == "debug")
        {
            cv::Point3d car_center_c = tf.transform_w2c(cv::Point3d(
                                                            (ekf.armor_state_(XC) + ekf.armor_state_(VX) * ekf.tof_bullet_) * 1e3,
                                                            (ekf.armor_state_(YA) * 1e3),
                                                            (ekf.armor_state_(ZC) + ekf.armor_state_(VZ) * ekf.tof_bullet_) * 1e3),
                                                        this->car_pose_);

            std::vector<cv::Point3d> predict_armor_c;
            std::vector<double> predict_armor_yaw_c;
            // for (auto &predict_armor : ekf.predict_armors_)
            // {
            //     predict_armor_c.emplace_back(tf.transform_w2c(cv::Point3d(
            //                                                       predict_armor.x * 1e3,
            //                                                       predict_armor.y * 1e3,
            //                                                       predict_armor.z * 1e3),
            //                                                   this->car_pose_));

            //     predict_armor_yaw_c.emplace_back(predict_armor.yaw + ekf.relative_yaw_fix_);
            // }

            this->ui_[num].drawArmors(
                this->track_mat_,
                this->car_pose_,
                car_center_c,
                predict_armor_c,
                predict_armor_yaw_c,
                size,
                num,
                ekf.m_diff_this_y_2_previous_y);

            cv::line(
                this->track_mat_,
                cv::Point(track_mat_.cols / 2, 0),
                cv::Point(track_mat_.cols / 2, track_mat_.rows),
                cv::Scalar(128, 128, 128));

            cv::putText(
                this->track_mat_,
                std::to_string(m_send_data.fire_cnt),
                cv::Point(20, 70),
                cv::FONT_HERSHEY_COMPLEX,
                3,
                cv::Scalar(255, 255, 0));

            cv::putText(
                this->track_mat_,
                std::to_string(m_best_target.historical_armor_pos.back().armor.num),
                cv::Point(20, 90),
                cv::FONT_HERSHEY_COMPLEX,
                3,
                cv::Scalar(255, 255, 0));

            if (std::getenv("RP_HEADLESS") == nullptr)
            {
                cv::namedWindow("track", cv::WINDOW_NORMAL);
                cv::imshow("track", this->track_mat_);
                cv::waitKey(1);
            }
        }
    }
    else
    {
        m_send_data.yaw = this->car_pose_[0];
        m_send_data.pitch = this->car_pose_[1];
        m_send_data.mode = 1;
        m_send_data.is_find_target = 0;
        m_send_data.fire_cnt = 0;
    }

    if (std::fabs(this->debug_yaw - m_send_data.yaw) > 200.f)
    {
        debug_int += 1;
        // std::cout << "yaw跳变!!!" << debug_int << std::endl;
    }

    debug_yaw = m_send_data.yaw;

    vd_stack.pop();
    vd_stack.push(m_send_data);
    
}

void ArmorTrack::sendBuffData()
{
}

void ArmorTrack::foxgloveInfosUpdate(LfStack<PlotInfo> &p_i)
{
    PlotInfo plot_info;

    auto &ekf = this->ekf_predictors_[m_best_target.historical_armor_pos.back().armor.num];
    auto &tf = ekf.tf_;

    std::vector<cv::Point3d> predict_armor_c;
    std::vector<double> predict_armor_yaw_c;
    // for (auto &predict_armor : ekf.predict_armors_)
    // {
    //     predict_armor_c.emplace_back(
    //         tf.transform_w2c(cv::Point3d(predict_armor.x * 1e3,
    //                                      predict_armor.y * 1e3,
    //                                      predict_armor.z * 1e3),
    //                          this->car_pose_));

    //     predict_armor_yaw_c.emplace_back(
    //         predict_armor.yaw);
    // }

    // for (size_t i = 0; i < ekf.predict_armors_.size(); ++i)
    // {
    //     auto q = function::createArmorQuaternion(-predict_armor_yaw_c[i]);

    //     plot_info.cubes.cube_posture.emplace_back(
    //         cv::Vec<double, 7>{
    //             predict_armor_c[i].x / 1e3, predict_armor_c[i].z / 1e3, -predict_armor_c[i].y / 1e3,
    //             q[0], q[1], q[2], q[3]});

    //     plot_info.cubes.cube_size.emplace_back(
    //         cv::Vec<double, 3>{S_ARMOR_W / 1e3, S_ARMOR_H / 1e3, 0.01});

    //     if (!i)
    //     {
    //         plot_info.cubes.cube_color.emplace_back(
    //             cv::Vec<double, 4>{1.0, 0.1, 0.1, 1.0});
    //     }
    //     else
    //     {
    //         plot_info.cubes.cube_color.emplace_back(
    //             cv::Vec<double, 4>{0.5, 0.5, 0.5, 0.5});
    //     }
    // }

    plot_info.vec.emplace_back(m_best_target.target_yaw);

    plot_info.debug_infos.vd = m_send_data;
    plot_info.debug_infos.cd = this->track_input_.cd;
    p_i.pop();

    p_i.push(plot_info);
}