#include "buffdetect/Energy.h"
using namespace cv;
using namespace std;
//
// int SCREEN_MAX_X = 960; //打符对应图像分辨率
// int SCREEN_MAX_Y = 1024;//打符对应图像分辨率
int SCREEN_MAX_X = 1440; //打符对应图像分辨率                          //haikang//todo
int SCREEN_MAX_Y = 1080;//打符对应图像分辨率
//  int SCREEN_MAX_X = 1920; //打符对应图像分辨率
//  int SCREEN_MAX_Y = 1080;//打符对应图像分辨率
// int SCREEN_MAX_X = 1280; //打符对应图像分辨率                       //maide
// int SCREEN_MAX_Y = 1024;//打符对应图像分辨率
const double PI = acos(-1);

Energy::Energy(){//初始化构造函数
    _setParameters();
    _processor.setShareData(&_share_data);
    _predictor.setShareData(&_share_data);
}

void Energy::setIsRed(int is_red){
    _processor.setIsRed(is_red);
}

void Energy::setIsBig(bool is_big){//通过mode调整大小符
    _predictor.is_big=is_big;
}

void Energy::videoProcess(Mat &frame, Mat &mask, ArmorRect &present, ArmorRect &former, ArmorRect &Fancontours, ArmorRect &former_fan){
    _processor.videoProcess(frame,mask,present,former,Fancontours,former_fan);
}

void Energy::runePrediction(ArmorRect &present, Mat &frame){
    _predictor.runePrediction(present,frame);
}

float Energy::getPreX(){
    return _predictor.pre_x;
}

float Energy::getPreY(){
    return _predictor.pre_y;
}

bool Energy::getIsFind(){
    return _share_data.is_find_armor && _share_data.is_find_center;
}

bool Energy::getIsSwitch() {
    return _share_data.is_switch;
}

void Energy::setPreX(float pre_x){
    _predictor.pre_x=pre_x;
}

void Energy::setPreY(float pre_y){
    _predictor.pre_y=pre_y;
}

bool Energy::getIsPredict(){
    return _predictor.is_predict;
}

bool Energy::get_is_adjust(){
    return _share_data.is_adjust;
}

bool Energy::getIsFindCenter(){
    return _share_data.is_find_center;
}

bool Energy::getIsFindArmor(){
    return _share_data.is_find_armor;
}

void Energy::reset(){
    _processor.reset();
    _predictor.reset();
}

