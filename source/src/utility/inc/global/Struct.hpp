#ifndef __GLOBAL_STRUCT_HPP__
#define __GLOBAL_STRUCT_HPP__

#include "Time_generated.h"
#include <opencv2/opencv.hpp>

struct SendData {
    uint8_t header = 0xA5;
    uint8_t mode; // aim: 1   small_buuf: 2   big_buff: 3  outpost: 4   hero: 5
    uint8_t CRC8 = 0;

    float yaw;
    float pitch;

    uint8_t is_find_target;
    uint8_t fire_cnt;
    uint16_t timing;
    uint8_t is_find_buff;

    uint8_t uix;
    uint8_t uiy;

    uint8_t detect_num;

    uint16_t CRC16 = 0;
} __attribute__((packed));

// publish
struct ECSData {
    uint8_t header = 0xA5;
    uint8_t mode;
    uint8_t CRC8;

    float yaw;
    float pitch;
    float roll;

    float v_yaw;
    float v_pitch;
    float v_x;
    float v_y;

    uint8_t my_color;// 0: red 1: bule

    uint8_t blood[8];

    uint8_t dune; // start: 1
    uint16_t CRC16;

} __attribute__((packed));

typedef struct
{
    ECSData cd;
    foxglove::Time timestamp;
    cv::Mat img;
} InputFrame;

typedef struct
{
    bool shoot_enable;
    bool is_find_buff;
    double yaw;
    double pitch;
    int uix = 0;
    int uiy = 0;
} buffData;

typedef struct
{
    cv::Vec<cv::Point2d, 4> end_points;
    cv::Point2d center_point;
    double size;
    int success_count;
    int num;
    bool white = false;
} NNArmorInfo;

typedef struct
{
    std::vector<NNArmorInfo> armor_infos;
    foxglove::Time timestamp;

    cv::Mat ori_mat;
    ECSData cd;

    buffData bd;
} InputFrameWithNNResults;

typedef struct
{
    cv::Vec<double, 3> aim_res;
    int state;
    int uix;
    int uiy;
    int mode;
    bool beatable;
} TargetInfo;

typedef struct
{
    NNArmorInfo armor;
    cv::Vec<double, 3> pnp_src_c2a_offset;
    cv::Vec<double, 3> pnp_src_c2a_rotation;
    double constrained_pnp_cost;
    cv::Vec3d armor_centre_in_unbiased_camera_frame;
    cv::Vec3d armor_centre_in_unbiased_camera_frame_ba;
    cv::Vec<double, 3> rvec_ba;
    cv::Vec<double, 3> tvec_ba;
    double yaw_unbiased_camera_2_armor;
} ArmorPosture;

typedef struct
{
    std::vector<ArmorPosture> all_armor_postures;

    foxglove::Time timestamp;

    ECSData cd;

} TrackInput;

typedef struct
{
    std::vector<ArmorPosture> historical_armor_pos;
    TargetInfo target_info;
    double target_yaw;
    double to_target_dis;
    double drop_frame;
    double found_frame;
} TargetCache;

typedef struct
{
    ECSData cd;
    SendData vd;
    cv::Mat img;
    // double buff_theta;
} CaptureInformation;

typedef struct
{
    ECSData cd;
    SendData vd;
} DebugInformation;

typedef struct
{
    std::vector<cv::Vec<double, 7>> cube_posture;

    std::vector<cv::Vec<double, 3>> cube_size;

    std::vector<cv::Vec<double, 4>> cube_color;
} CubeInfo;

typedef struct
{
    DebugInformation debug_infos;
    CubeInfo cubes;
    std::vector<double> vec;
} PlotInfo;

enum AIMMODE {
    AIM = 1,
    SMALL_BUFF,
    BIG_BUFF,
    OUTPOST,
    HITHERO,
};

#endif// __GLOBAL_STRUCT_HPP__