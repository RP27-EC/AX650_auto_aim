#ifndef ENERGY_H
#define ENERGY_H
#include <iostream>
#include "VideoProcessor.h"
#include "DataProcessor.h"
#include "ShareStruct.h"



class Energy
{
public://  	私有数据
    /*调参用的-begin*/

    /*很少会调的参数-begin*/
    /*很少会调的参数-end*/
    /*调参用的-end*/

    /*非调参用的*/
    ShareDataForProPred _share_data;
    VideoProcessor _processor;
    DataProcessor _predictor;
public://    公有数据
    /*调参用的-begin*/
    /*调参用的-end*/

    /*非调参用的*/
public://   	私有方法
    /*设置调参所用的参数值的方法-begin*/
    void _setParameters(){
        /*很少会调的参数-begin*/
        /*很少会调的参数-end*/
    }
    /*设置调参所用的参数值的方法-end*/

public://   	公有方法
    Energy();
    void setIsRed(int is_red);
    void setIsBig(bool is_big);
    void videoProcess(cv::Mat& frame, cv::Mat& mask, ArmorRect& present, ArmorRect& former, ArmorRect &Fancontours, ArmorRect &former_fan);
    void runePrediction(ArmorRect& present, cv::Mat& frame);
    float getPreX();
    float getPreY();
    bool getIsFind();
    bool getIsSwitch();
    bool getIsFindCenter();
    bool getIsFindArmor();
    void setPreX(float pre_x);
    void setPreY(float pre_y);
    bool getIsPredict();
    void reset();
    bool get_is_adjust();
    void setValueAboutCompensate(float yaw,float pitch,float speed){
        _predictor.gimbal_yaw=yaw;
        _predictor.gimbal_pitch=pitch;
        _predictor.bullet_v=speed;
    }
    void set_anti_buff(int anti_buff){
        _processor.anti_buff=anti_buff;
        _predictor.anti_buff=anti_buff;
    }
};

#endif // ENERGY_H
