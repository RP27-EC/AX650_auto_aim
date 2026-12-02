#ifndef PREDICTORRELATIVESTRUCT_H
#define PREDICTORRELATIVESTRUCT_H
#include<opencv2/opencv.hpp>
#include<vector>
#include<Eigen/Dense>
#include<eigen3/unsupported/Eigen/NonLinearOptimization>

class RMarray
{
private:
    int len;
public:
    std::vector<double> data; // 如果可以写成类模板形式，可以但没必要
    RMarray();
    RMarray(int length);//data全部初始化为0
    RMarray(std::vector<double> &data_flow);//装载
    RMarray(std::deque<double>& data_flow,int max_len);
    void copyDeque(std::deque<double>& data_flow,int max_len);
    double& operator[](int i);
    int size();
    double dot(RMarray& arr);
    double dotWithVector(std::vector<double>& d);
};
//频率为w的sin数列值和cos数列值
struct WStorage
{
    double w;   
    std::vector<double> w_cos_data;
    std::vector<double> w_sin_data;
    WStorage();//空函数
    void initArrayValue(double ww, int len);//计算每个索引对应的sin与cos
};

struct LMFunctor
{
    // Compute 'm' errors, one for each data point, for the given parameter values in 'x'
    int operator()(const Eigen::VectorXd &x, Eigen::VectorXd &fvec) const;

    // Compute the jacobian of the functions
    int df(const Eigen::VectorXd &x, Eigen::MatrixXd &fjac) const;
    int _analytic_df(const Eigen::VectorXd &x, Eigen::MatrixXd &fjac) const{
        double ta=x(0);
        double tw=x(1);
        double tb=x(2);
        double tc=x(3);
        int i=0;
        for(i=0;i<points_num;i++){
            fjac(i,0)=-sin(tw*i+tb);
            double tmp=ta*cos(tw*i+tb);
            fjac(i,1)=-i*tmp;
            fjac(i,2)=-tmp;
            fjac(i,3)=-1;
        }
//        MatrixXd d;
        fjac.block<4,4>(i,0)=Eigen::MatrixXd::Zero(4,x.size());

        fjac(i++,0)=-lda;
        fjac(i++,1)=-lda*w_lda;
        fjac(i++,3)=-lda;
        fjac(i,0)=-lda;
        fjac(i,3)=-lda;
        return 0;
    }
    int _numerial_df(const Eigen::VectorXd &x, Eigen::MatrixXd &fjac) const{
        //先使用数值积分
        // 'x' has dimensions n x 1
        // It contains the current estimates for the parameters.

        // 'fjac' has dimensions m x n
        // It will contain the jacobian of the errors, calculated numerically in this case.

        double epsilon;
        epsilon = 4e-6f;

        Eigen::VectorXd fvecPlus(values());
        Eigen::VectorXd fvecMinus(values());
        Eigen::VectorXd fvecDiff(values());
        for (int i = 0; i < x.size(); i++) {
            Eigen::VectorXd xPlus(x);
            xPlus(i) += epsilon;
            Eigen::VectorXd xMinus(x);
            xMinus(i) -= epsilon;

            operator()(xPlus, fvecPlus);

            operator()(xMinus, fvecMinus);

            fvecDiff = (fvecPlus - fvecMinus) / (2.0f * epsilon);

            fjac.block(0, i, values(), 1) = fvecDiff;
        }

        return 0;

    }

    // Number of data points, i.e. values.
    int m;

    // Returns 'm', the number of values.
    int values() const;

    // The number of parameters, i.e. inputs.
    int n;

    // Returns 'n', the number of inputs.
    int inputs() const;
    int ind;
    int points_num;
    double *data;
    double lda;
    double w_lda;
    double *best_params;
    void setup(int _n,int _ind,int _points_num,double *_data,double _lda,double *_best_params,double _w_lda);
    LMFunctor(int _n);
    LMFunctor();
};

#endif // PREDICTORRELATIVESTRUCT_H
