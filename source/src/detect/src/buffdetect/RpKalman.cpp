#include "buffdetect/RpKalman.h"
using namespace std;
using namespace cv;
// 构造函数
// 参数：状态值数目，测量值数目，控制系数，q是预测误差，R是测量误差
// 注意：_q和_R的大小比例会影响预测结果，一般两者的比值不可以超过10^4，否则会过分相信矫正值而忽略了真实值
// 一般设置_q/_R在1~100之间
RpKalman::RpKalman(int state_num, int measure_num, int control_param, double q, double R)
{
    _q = q;
    _R = R;
    _state_num = state_num;
    _measure_num = measure_num;
    _control_param = control_param;
    _KF.init(_state_num, _measure_num, _control_param);
}
// 对一个值矫正的初始化函数接口
// 参数：输入矫正对象的初始值
void RpKalman::init_kalman_filter(double first_value)
{
    setIdentity(_KF.transitionMatrix,Scalar::all(1)); //modify
    setIdentity(_KF.measurementMatrix);                                           //测量矩阵H
    setIdentity(_KF.processNoiseCov, Scalar::all(_q));                            //系统噪声方差矩阵Q
    setIdentity(_KF.measurementNoiseCov, Scalar::all(_R));                        //测量噪声方差矩阵R
    setIdentity(_KF.errorCovPost, Scalar::all(1));
    _measurement = Mat::zeros(_measure_num, 1, CV_32F);
    _KF.statePost = (Mat_<float>(1, 1) << first_value);
}
// 对一个值的矫正函数
// 参数：输入矫正对象的值
// 返回值：矫正过后的值
double RpKalman::correct_value(double value)
{
    _KF.predict();//根据上一帧预测
    _measurement.at<float>(0) = value;
    _KF.correct(_measurement);//修正
    return _KF.statePost.at<float>(0);
}
// 对多个值矫正的初始化函数接口
// 参数：输入矫正对象的初始值（Mat数组）
void RpKalman::init_kalman_filter(Mat first_value,Mat transitionMatrix)
{
    if(transitionMatrix.rows==0){
        setIdentity(_KF.transitionMatrix,Scalar::all(1));
    }else{
        _KF.transitionMatrix=transitionMatrix;
    }
    setIdentity(_KF.measurementMatrix);                                           //测量矩阵H
    setIdentity(_KF.processNoiseCov, Scalar::all(_q));                            //系统噪声方差矩阵Q
    setIdentity(_KF.measurementNoiseCov, Scalar::all(_R));                        //测量噪声方差矩阵R
    setIdentity(_KF.errorCovPost, Scalar::all(1));
    _measurement = Mat::zeros(_measure_num, 1, CV_32F);
    _KF.statePost = first_value;
}
// 对多个值的矫正函数
// 参数：输入矫正对象的值（Mat数组）
// 返回值：矫正过后的值
Mat RpKalman::correct_value(Mat value)
{
    _KF.predict();
    _measurement = value;
    _KF.correct(_measurement);
    return _KF.statePost;
}

