#include "buffdetect/PredictorRelativeStruct.h"
using namespace cv;
using namespace std;
using namespace Eigen;

RMarray::RMarray()
{
    len=0;
    data.push_back(0);// 防止出bug
}

RMarray::RMarray(int length)
{
    if (length == 0){ data.push_back(0); }// 防止出bug
    len = length;
    for (int i = 0; i < len; i++)
    {
        data.push_back(0);
    }
}

RMarray::RMarray(std::vector<double> &data_flow)
{
    if(data_flow.size() == 0) data.push_back(0);
    len = data_flow.size();
    for (int i = 0; i < len; ++i)
    {
        data.push_back(data_flow[i]);
    }
}

RMarray::RMarray(std::deque<double> &data_flow, int max_len)
{
    if (data_flow.size() == 0){
        data.push_back(0);
        len=0;
        return;
    }
    data.resize(max_len,0);
    len = data_flow.size();
    int i=0;
    for(double &x:data_flow){
        data[i++]=x;
    }
    while(i<max_len){
        data[i++]=0;
    }
}

void RMarray::copyDeque(std::deque<double> &data_flow, int max_len){
    if (data_flow.size() == 0){
        data.push_back(0);
        len=0;
        return;
    }
    data.resize(max_len,0);
    len = data_flow.size();
    int i=0;
    for(double &x:data_flow){
        data[i++]=x;
    }
    while(i<max_len){
        data[i++]=0;
    }
}

double &RMarray::operator[](int i)
{
    return data[i];
}

int RMarray::size()
{
    return len;
}

double RMarray::dot(RMarray &arr)
{
    if (arr.size() != len) return 0;
    double sum = 0;
    for (int i = 0; i < len; i++)
    {
        sum += arr[i] * data[i];
    }
    return sum;
}

double RMarray::dotWithVector(std::vector<double> &d)
{
    //这里没有判断vector长度和data长度一致，因为在计算w时用到了该方法，而那时不能保证两者长度一致
    double sum = 0;
    for (int i = 0; i < len; i++)
    {
        sum += d[i] * data[i];
    }
    return sum;
}

WStorage::WStorage() {}

void WStorage::initArrayValue(double ww, int len)
{
    w = ww;
    w_cos_data.resize(len);
    w_sin_data.resize(len);
    for (int j = 0; j < len; j++) // it can count at first, and store in memory
    {
        double value = cos(w * j);
        double value2 = sin(w * j);
        w_cos_data[j] = value;
        w_sin_data[j] = value2;
    }
}

int LMFunctor::operator()(const VectorXd &x, VectorXd &fvec) const
{
    double ta=x(0);
    double tw=x(1);
    double tb=x(2);
    double tc=x(3);
    int i;
    for(i=0;i<points_num;i++){
        fvec(i)=data[ind+i]-(ta*sin(tw*i+tb)+tc);
    }
    //正则化
    fvec(i++)=lda*(best_params[0]-ta);
    fvec(i++)=lda*w_lda*(best_params[1]-tw);
    fvec(i++)=lda*(best_params[2]-tc);
    fvec(i++)=lda*(best_params[3]-(ta+tc));
    return 0;
}

int LMFunctor::df(const VectorXd &x, MatrixXd &fjac) const
{
    _analytic_df(x,fjac);
    // _numerial_df(x,fjac);
    return 0;
}

int LMFunctor::values() const { return m; }

int LMFunctor::inputs() const { return n; }

void LMFunctor::setup(int _n, int _ind, int _points_num, double *_data, double _lda, double *_best_params, double _w_lda){
    ind=_ind;
    points_num=_points_num;
    m=points_num+4;
    data=_data;
    lda=_lda;
    w_lda=_w_lda;
    best_params=_best_params;
    n=_n;
}

LMFunctor::LMFunctor(int _n){
    n=_n;
}

LMFunctor::LMFunctor(){

}
