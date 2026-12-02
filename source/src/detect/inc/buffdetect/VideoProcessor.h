#ifndef VIDEOPROCESSOR_H
#define VIDEOPROCESSOR_H
#include <opencv2/opencv.hpp>
#include <limits>
#include "RpKalman.h"
#include <utility>
#include <fstream>
#include"SingleChannel.h"
#include"VideoProcessorUtils.h"
#include"ShareStruct.h"
#include"ProcessorRelativeStruct.h"
// #define showing //是否显示图像
// #define testing
#define use_outer_contour
class VideoProcessor
{
public://  	私有数据      /*不知道是不是写错了，但是能跑*/
    /*调参用的-begin*/
    int _min_area;// 所有可识别物的最小接受面积

    /*很少会调的参数-begin*/
    int _max_abs_angle_diff;              // 相邻_armor_frames_window帧之间的角度差的最大值，角度值
    int _min_cut_abs_angle;                // if angle-diff is larger than _min_cut_abs_angle, it may be a Cut  //bong：切换装甲板
    /*很少会调的参数-end*/
    /*调参用的-end*/

    /*非调参用的*/
    int _mode_status = 0;        // 0: none, 1: normal, 2: lose_frame_1, 3: lose_frame_2, 4: lose target
    int _is_cut = 0;              // if armor change    相当于一个bool值
    SingleChannel _single_channel;
    int _last_status=0;  //上一帧的寻找结果
    cv::Point2f _roi_offset;
    double _rune_radius;
    VideoProcessorUtils _utils;
    std::queue<ArmorRect> _armor_frames;      // 存储最新的连续识别到装甲板和圆心的num_threshs帧
    int _positive_shun = 0;
    int _negative_shun = 0;
    bool is_change = 1; //弹道分区
    RpKalman _r_kf; //半径
    ShareDataForProPred *_share_data=nullptr;
    double t1 = cv::getTickCount();//获取当前时间
    double t2 = cv::getTickCount();
    int is_cut= 0;
    bool _game_start = 0; // 游戏开始标志位

public://    公有数据
    /*调参用的-begin*/  
    /*调参用的-end*/

    /*非调参用的*/
    int anti_buff;
public://   	私有方法

    /*设置调参所用的参数值的方法-begin*/
    void _setParameters();
    /*设置调参所用的参数值的方法-end*/

    void _initBeforeProcessFrame();
    //参数frame只是用来画图
    //target_armor的与装甲板和扇叶相关的参数，只有_is_find_armor时才会设置
    void _getTargetArmor(cv::Mat& mask, cv::Mat& frame, ArmorRect& target_armor, const ArmorRect& former);
    void _getTargetArmor2(cv::Mat& mask, cv::Mat& frame, ArmorRect& target_armor, const ArmorRect& former);
    void _getTargetArmorNew(cv::Mat &mask, cv::Mat &frame, ArmorRect &target_armor, const ArmorRect &former, ArmorRect &target_fan);
    void _getInnerAndOuter(std::vector<cv::Point2i> contour, std::vector<cv::Point2f> &inner, std::vector<cv::Point2f> &outer, cv::Mat &frame);
    void _getDivideLineByContour(const std::vector<cv::Point2i>& contour, float &a, float &b, float &c, cv::Point2f (&vertices)[4]);
    void _filterFan(std::vector<std::vector<cv::Point2i>> &contours_candid, cv::Mat &frame);
    void _filterTail(std::vector<std::vector<cv::Point2i>> &contours_candid, cv::Mat &frame);
    void _judgeSwitch(ArmorRect &target_armor, ArmorRect &former);
    //judge is contour1 contain contour2
    bool _isContain(std::vector<cv::Point2i> contour1, std::vector<cv::Point2i> contour2);
    bool _isContain2(std::vector<cv::Point2i> contour1, std::vector<cv::Point2i> contour2); //less strict
    //get intersection_dis between contour and line
    double _getIntersectionDis(std::vector<cv::Point2i> contour, cv::Vec3i line, cv::Mat& frame);
    double _getIntersectionDis(cv::RotatedRect rotatedRect, cv::Vec3f line);
    //separator contour by _line
    void _separatorContourByLine(std::vector<cv::Point2i> contour, cv::Vec3f _line, std::vector<cv::Point2i> &res_contour1,
                                 std::vector<cv::Point2i> &res_contour2, cv::Mat &frame);
    //get ax+by+c=0 by line
    void _getAbcOfLine(std::pair<cv::Point2f,cv::Point2f> line, float &a, float &b, float &c);
    //filter contour point to get armor
    bool _separateFanContour(std::vector<cv::Point2i> fan_contour, cv::Mat &frame, std::vector<cv::Point2i> &armor_contour);
    bool _separateTailContour(std::vector<cv::Point2i> tail_contour, cv::Mat &frame, std::vector<cv::Point2i> &tail_outer_contour, std::vector<cv::Point2i> &tail_inner_contour);
    //frame只是用来画图
    //在满足筛选条件中的候选集中挑选面积最大的作为圆心
    void _getCenterR(cv::Mat& mask, cv::Mat& frame,ArmorRect& target_armor);
    void _getArmorAndCenterR(cv::Mat& frame, cv::Mat& mask, ArmorRect& present, ArmorRect& former, ArmorRect& Fancontour,ArmorRect& former_fan);
    //控制状态转移的函数
    void _modeControl(ArmorRect& present, ArmorRect& former);
    void _measureSpeed(ArmorRect& present, ArmorRect& former);
    // buggy: among two and many frames. angle will be changed
    //返回的速度值只是角度差,且是角度制。没有除以时间。因此真正的true_speed=speed/180*pi/0.008
    double _calculateSpeed(ArmorRect& present, ArmorRect& former);
    void _voteDirection(ArmorRect& present, ArmorRect& former);

public://   	公有方法
    VideoProcessor();
    void setShareData(ShareDataForProPred *share_data);
    void videoProcess(cv::Mat& frame, cv::Mat& mask, ArmorRect& present, ArmorRect& former,ArmorRect &Fancontours, ArmorRect& former_fan);
    void setIsRed(bool _is_red);
    void reset();
};

#endif // VIDEOPROCESSOR_H
