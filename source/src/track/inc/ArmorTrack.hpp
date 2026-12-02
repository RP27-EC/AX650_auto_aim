#ifndef ARMOR_TRACK_HPP_
#define ARMOR_TRACK_HPP_
#include "pnp/PnPAlgs.hpp"

#include "ekf/EkfTracker.hpp"

#include "painting/Painting.hpp"

#include "lockfree/LockFree.hpp"

#include "serialport/SerialPort.h"

#include "transform/transform_tools.h"
#include "transform/frame_id.hpp"

class ArmorTrack {
public:
    ArmorTrack(SerialPort &sp, std::string &mode);
    ArmorTrack() = delete;
    ~ArmorTrack() = default;

    void update_but_no_send(LfStack<InputFrameWithNNResults> &i_i, LfStack<SendData> &vd_stack);
    

    template<typename T, class... Args>
    void unpackArgs(T &&t, Args &&...args);

    void unpackArgs() {};

    template<class... Args>
    void update(Args &&...args);

private:
    static constexpr int ENEMY_NUM = 8;
    enum STATUS {
        LOST = 0,
        DROP,
        FOUND
    };
    enum CLASS {
        SENTRY = 0,
        HERO,
        ENGINEER,
        INFANTRY_3,
        INFANTRY_4,
        INFANTRY_5,
        OUTPOST,
        BASE,
    };
    enum MODE {
        NORMAL = 0,
        S_GYRO,
        H_GYRO
    };
    void updateInfo(LfStack<InputFrameWithNNResults> &input_stack, LfStack<cv::Mat> &result_stack);

    void updateTimeInterval(const foxglove::Time &now_timestamp);

    void reset(const int &num);

    double forStaticClassify(const int &num, const double &size);

    void toStoreClassifyData(const int &num, const double &size);

    double toClassifyInfantry(const int &num);

    void updatePosture(InputFrameWithNNResults &src_input_with_nnresult);

    void updateState(const int &num);

    void chooseTarget();

    TargetCache getBestTarget();

    auto aimEnable(const EkfTracker &ekf) -> std::tuple<double, int>;

    void aimStrategy();
    void aimStrategy(LfStack<SendData> &vd_stack);

    void foxgloveInfosUpdate(LfStack<PlotInfo> &p_i);

    auto calculateBulletNums(
        const double &beatable_theta, 
        const double &vw, 
        const double &bullet_nums) -> double;
        
    static void insertTargetVec(
            std::vector<ArmorPosture> &target_vec,
            const ArmorPosture &armor_cache,
            const size_t &&max_length);

    static auto frameLimit(
            const double &frame,
            const double &plus,
            const double &limit) -> double;

    RM2026::transform_tools::TFTree m_tf_tree;

    TrackInput track_input_;

    pnp_solver::PnPAlgs pnp_solver_;

    cv::Vec<double, 3> car_pose_;

    TargetCache m_best_target;
    TargetCache m_targets[ENEMY_NUM];

    std::vector<ArmorPosture> m_same_type_armor_posture[ENEMY_NUM];

    Painting ui_[ENEMY_NUM];

    double classify_infantry_[3] = {0.5, 0.5, 0.5};

    EkfTracker ekf_predictors_[ENEMY_NUM];
    //    EkfTracker  last_ekf_;

    bool fit_center = false;

    std::string mode_;

    cv::Mat track_mat_;

    SerialPort &sp_;

    foxglove::Time last_image_timestamp_;
    
    foxglove::Time debug_timestamp;
    int debug_int=0;
    float debug_yaw;
    SendData m_send_data;

    double time_interval_ = 0.0;
    double detect_interval_ = 0.;

    //outpost
    int last_dune_;
    cv::Point2d outpost_roi_[6];

    double beatable_x_slow = (double) J_TRACK.config_["strategy"]["beatable_x_slow"];
    double beatable_y_slow = (double) J_TRACK.config_["strategy"]["beatable_y_slow"];

    double beatable_x_fast = (double) J_TRACK.config_["strategy"]["beatable_x_fast"];
    double beatable_y_fast = (double) J_TRACK.config_["strategy"]["beatable_y_fast"];

    void sendBuffData();
};

#include "ArmorTrack.inl"
#endif// ARMOR_TRACK_HPP_