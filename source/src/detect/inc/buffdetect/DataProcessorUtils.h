#ifndef DATAPROCESSORUTILS_H
#define DATAPROCESSORUTILS_H

#include<opencv2/opencv.hpp>
#include<Eigen/Geometry>
#include<Eigen/Dense>
#include<Eigen/Core>
#include <fstream>
#include"ShareStruct.h"
#include"PredictorRelativeStruct.h"
#include"RpKalman.h"
#include <utility>
#include <sys/stat.h>
#include <unistd.h>
#include "global/Config.hpp"

//#define print  //其中包括角度解算结果是否与电控发送的yaw和pitch相差太大的信息提示
//#define log //是否将相关值记录在文件中
//#define debug_assert //用于开发过程中检测异常（发现异常是退出）
#define ANGLE_RANGE 8192
#define GRAVITY_ 9.78
class DataProcessorUtils
{
public://  	私有数据
    /*调参用的-begin*/

    /*很少会调的参数-begin*/
    /*很少会调的参数-end*/
    /*调参用的-end*/

    /*非调参用的*/
    int _speed_max_num;
    int _w_candidate_num = 40;                 //bong:有多少个候选频率值     计算转动
    double _base_w = 0.01;  //起始频率值
    double _gap_w = 0.001;  //相邻候选w的间隔
    std::vector<WStorage> _candidate_w_data;   //WStorage 结构，该结构包含了正弦和余弦值的数组，这些值用于快速计算与频率相关的数学运算

    /*与标定相关的-begin*/
    //armor_outer_width是装甲板外圈宽
    double _armor_width,_armor_length,_armor_outer_width;
    double _fan_width,_fan_length;
    double dis; //装甲板中心到能量机关中心的距离
    std::vector<cv::Point3f> _objs;
    /*与标定相关的-end*/
    
    float _bullet_radius;  //半径
    float _C; //球体在空气中的摩擦系数
    float _p; //空气密度
    float _bullet_quality; //球的质量
    float _init_k;//空气阻力加速度
    float _horizontal_dis; //车到大幅的水平距离
    cv::Mat rvec, tvec;
public://    公有数据
    /*调参用的-begin*/
    /*调参用的-end*/

    /*非调参用的*/
    cv::Mat cameraMatrix;
    cv::Mat disCoeffs;
    cv::Mat buff_world_pointsMatix;
    float center_yaw,center_pitch; //以ANGLE_RANGE为单位
    bool init_world=false;
    double distance2armor = 0;
// #ifdef log
//     ofstream f1,f2,f3;
// #endif
public://   	私有方法
    /*设置调参所用的参数值的方法-begin*/
    /*设置调参所用的参数值的方法-end*/
    //初始化频率值
    void _wValue();
    void _setParameters();
    float _bulletModel(float x,float v,float angle){
        float t, y;
          t = (float)((exp(_init_k * x) - 1) / (_init_k * v * cos(angle)));
          y = (float)(v * sin(angle) * t - GRAVITY_ * t * t / 2);
          return y;
    }
    float _getPitch(float x,float y,float v){
        float y_temp, y_actual, dy;
        float a;
        y_temp = y;
        // by iteration
        for (int i = 0; i < 20; i++) {
            a = (float) atan2(y_temp, x);
            y_actual = _bulletModel(x, v, a);
            dy = y - y_actual;
            y_temp = y_temp + dy;
            if (fabsf(dy) < 0.001) {
                break;
            }
            //printf("iteration num %d: angle %f,temp target y:%f,err of y:%f\n",i+1,a*180/3.1415926535,yTemp,dy);
        }
        return a;
    }
    /*用于求YXZ顺序的欧拉角（也就是yaw, pitch, roll）
     * 参考：https://en.wikipedia.org/wiki/Euler_angles#Rotation_matrix。
     * 适用范围yaw:(-180,180), pitch:(-90,90)。
    */
    void _getEulers(Eigen::MatrixXf &matrix,float &yaw,float &pitch,float &roll){
        yaw=atan2(matrix(0,2),matrix(2,2));
        pitch=atan2(-matrix(1,2),sqrt(1-matrix(1,2)*matrix(1,2)));
        roll=atan2(matrix(1,0),matrix(1,1));
    }
public://   	公有方法
    float pnp_DataProcessorUtils(cv::Mat image_Armor , ShareDataForProPred*);
    float GetPreVecPNP(ShareDataForProPred *_shared_data, double x_offset, double y_offset);

    DataProcessorUtils(int speed_max_num); 
    DataProcessorUtils();//这个函数只是为了声明实例对象时不报错
    int find_maxline1(std::vector<cv::Point2f>& Fanpoints, ShareDataForProPred* _shared_data);
    void setYawAndPitch(float yaw,float pitch);
    //    利用opencv自带的点积加快计算速度
    double calculateW3(RMarray &arr);
    void calculateBiasAndA(RMarray& arr,double measure_w,double &bias,double &A);
    double newton(int idx, double frame_num, double A, double W, double B, double C);
    float _median_filter(std::vector<float>&_list, float num);
    //使用小孔成像原理计算yaw和pitch
    //还未测试过
    void calAngle(float x,float y,float gimbal_yaw,float gimbal_pitch,float bullet_v,double &yaw,double &pitch);
    void reset(){
        init_world=false;
    }
    template<typename T>
    double bulletModel(T &&x, cv::Vec<double, 3> &car_pose, double &shoot_speed);
};

#endif // DATAPROCESSORUTILS_H
