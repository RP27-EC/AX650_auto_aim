#ifndef SINGLECHANNEL_H
#define SINGLECHANNEL_H
#include<opencv2/opencv.hpp>
#include <fstream>
#include "global/Config.hpp"
// #define showing
// #define IN_HOME
enum
{
    SINGEL_C,   // single channel
    BR_C_MINUS, // blue - red channel
    HSV_C,       // hsv channel
    TEST
};

class SingleChannel
{
public://  	私有数据
    /*调参用的-begin*/
    //BR阈值用于筛选BR通道相减，GRAY阈值用于筛选BGR2GRAY的灰度图，然后灰度图与BR通道相减取交集（这是默认的处理图的方式，其它的还有提取单通道，HSV颜色空间）
    int _THRESH_GRAY;
    int _THRESH_BR;
    /*调参用的-end*/

    /*非调参用的*/
    int _channel_mode=BR_C_MINUS;

public://    公有数据
    /*调参用的-begin*/
    /*调参用的-end*/

    /*非调参用的*/
    int is_red=1; // 敌方装甲板颜色为红色则为1
public://   	私有方法
    /*设置调参所用的参数值的方法-begin*/
    void _setParameters();
    /*设置调参所用的参数值的方法-end*/
public://   	公有方法
    SingleChannel();
    // 或许识别上可以加入更多有用的特征？
    void getMaskNew(cv::Mat frame, cv::Mat &mask,bool anti_buff=0);
};

#endif // SINGLECHANNEL_H
