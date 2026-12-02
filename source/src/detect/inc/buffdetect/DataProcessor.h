#ifndef DATAPROCESSOR_H
#define DATAPROCESSOR_H
#include "DataProcessorUtils.h"
#include "PredictorRelativeStruct.h"
#include "RpKalman.h"
#include "ShareStruct.h"
#include "global/Struct.hpp"
#include <eigen3/Eigen/Dense>
#include <eigen3/unsupported/Eigen/NonLinearOptimization>
#include <fstream>
#include <opencv2/opencv.hpp>
#include <sys/stat.h>
#include <unistd.h>

// #define showing
//#define print  //是否打印信息到控制台
//#define log //是否将速度值等记录到文件中
#define Log(n, str) std::cout << "\033[" << n << ";40H" << str << "\033[0m" << std::endl
//#define speed_from_file //从文本中读取速度

//#define debug_assert //用于开发过程中检测异常（发现异常是退出）

/*
 * 电控那边水平向左转yaw逐渐增大，竖直向下转pitch逐渐增大
*/
class DataProcessor {
public://  	私有数据
    /*调参用的-begin*/
    /*卡尔曼滤波的预测误差和测量误差没有放在这里，因为卡尔曼滤波在大幅里只是起平滑作用，不需要怎么调参*/
    double _best_a;
    double _a_max_interval, _middle_a;
    double _best_w;
    double _w_max_interval, _middle_w;
    double _best_c;
    double _c_max_interval, _middle_c;
    double _lda;
    double _w_lda;

    /*很少会调的参数-begin*/
    int _train_point_num;
    int _use_foulier_th;// 当有多少帧数据时，才使用傅里叶计算大幅参数
    /*很少会调的参数-end*/
    /*调参用的-end*/

    /*非调参用的*/
    int _first_frame = 0;             // 用于决定带有有意义速度值的第一帧
    int _valid_speed_num = 0;         // 可用于求速度平均值   每次调用前先++
    double _mean_speed = 1 * 60 / 125;// 平均速度
    RpKalman _speed_kf;               // 速度校正(大小符用的同一个卡尔曼滤波器)
    RpKalman _C_kf;
    RpKalman _W_kf;
    RpKalman _A_kf;
    RpKalman _CX_kf;
    RpKalman _CY_kf;
    RpKalman _angle_kf;// 预测角度的校正(大小符用的同一个卡尔曼滤波器)

    // 下面几个大符相关参数在构造函数中根据LM算法中的best_params赋值
    // todo: 下面关于大符的参数要根据今年的规则来修改
    double _TOTAL_TA = 0, _TOTAL_TC = 0, _TOTAL_TW = 0;
    int _COUNT = 0;
    // true_A=_TA/180*pi/0.008
    double _TA = 0.785 * 0.008 / PI * 180;// 0.3                      //振幅
    // true_C=_TC/180*pi/0.008
    double _TC = 1.305 * 0.008 / PI * 180;// 0.5
    // true_w=_TW*125 因为程序以帧为时间单位，而官方的true_w是以秒为时间单位
    double _TW = 1.884 / 125;// 0.0157
    //    int _BIAS = -60;                        //bong:整型偏置
    // true_bias=_BIAS/125 这里的bias延迟的时间（程序的时间单位为帧，官方的时间单位为秒），不是相位。也就是说是sin(w(t-bias))而不是sin(wt-bias)
    double _BIAS = 0;//-60                       //bong:浮点数偏置，不要使用卡尔曼滤波，因为bias会有陡崖状的变化
    //_rune_measure_speed中的速度值只是角度差,且是角度制。没有除以时间。因此真正的true_speed=speed/180*pi/0.008
    std::vector<float> _list_frame;
    std::deque<double> _rune_measure_speed;// 速度队列
    int _speed_max_num = 500;              // 速度队列元素的最大长度
    int _cal_w_threshold;                  // 与速度数组size作比较 //傅里叶中计算w的时机
    int _big_frame_threshold;              // 击打大幅时，决定到达第几帧后开启大幅模式，与速度数组size作比较
    double _best_params[4];
    LMFunctor _lm_fun;
    Eigen::LevenbergMarquardt<LMFunctor, double> *_lm = nullptr;
    DataProcessorUtils _utils;
    ShareDataForProPred *_share_data = nullptr;
    RpKalman _yaw_kf;
    RpKalman _pitch_kf;

    // anti buff
    cv::Point2f _disturb_point;
    bool _first_disturb = 1;

public://    公有数据
    /*调参用的-begin*/
    // todo
    float shoot_comsum_frame;// pnp测距从枪口到打幅消耗的时间帧数
    /*调参用的-end*/

    /*非调参用的*/
    bool is_big = 0;// 外部传入的参数，是否为大幅，0为小幅，1为大幅
    // 需要返回给电控的值
    float pre_x = SCREEN_MAX_X / 2;// 预测击打的x坐标
    float pre_y = SCREEN_MAX_Y / 2;// 预测击打的y坐标
    // 发的是绝对坐标，并且是8192单位
    double pre_yaw;  // 击打点在相机坐标系下的yaw
    double pre_pitch;// 击打点在相机坐标系下的pitch
    double temp_pitch;

    bool is_predict = 0;// 是否满足进行预测击打点的条件
    float bullet_v;
    // 8192制的云台角度
    float gimbal_yaw;// send_data
    float gimbal_pitch;
    int anti_buff = 0;

public://   	私有方法
    /*设置调参所用的参数值的方法-begin*/
    void _setParameters();
    /*设置调参所用的参数值的方法-end*/

    // 滑动平均法求速度均值
    void _meanOfSpeed(double sp);
    void _predictLocation(ArmorRect &present, bool is_big);
    void _getLocation(ArmorRect &present);
    void fitCenter(ArmorRect &present);
    // 大能量机关预测
    double bigPredictAssist(double frame_num);
    // 使用该函数默认数组数量达到_train_points_num
    // 先写个粗糙版，不考虑优化
    // 初始值使用上一次拟合的值
    void _bigRuneParamsPredictLM();
    void _bigRuneParamsPredictFoulier();

public://   	公有方法
#ifdef log
    ofstream f8, lm_f;
#endif
#ifdef speed_from_file
    ifstream speed_f_f;
#endif
    DataProcessor();
    void setShareData(ShareDataForProPred *share_data);
    // 运动预测部分
    void runePrediction(ArmorRect &present, cv::Mat &frame);
    void setCenterYaw(float yaw) {
        _utils.center_yaw = yaw;
        _utils.init_world = true;
    };
    void setValueAboutCompensate(float yaw, float pitch, float speed) {
        gimbal_yaw = yaw;
        gimbal_pitch = pitch;
        bullet_v = speed;
    }
    void reset();
    ~DataProcessor();
};

#endif// DATAPROCESSOR_H
