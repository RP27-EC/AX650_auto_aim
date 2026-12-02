#ifndef SHARESTRUCT_H
#define SHARESTRUCT_H

#include <opencv2/opencv.hpp>
#include <vector>
#include <utility>

extern int SCREEN_MAX_X,SCREEN_MAX_Y;
extern const double PI;

class RMvector
{
public:
    double x;							// 以原点为中心的x坐标
    double y;							// 以原点为中心的y坐标
    //angle范围[-pi,pi]，意义可参照atan2，idle:angle没多大用处
    double angle;						// 向量的角度，以横向为基准
    RMvector();
    RMvector(const cv::Point2f& start, const cv::Point2f& end);
    RMvector(const double a);
    double getNorm() const;
    double dot(const RMvector& new_vector)const;
//   u \times v，u是本向量，v是new_vector
    double cross(const RMvector& new_vector)const;
};
class ArmorRect
{
    //装甲板的定义是内轮廓包围的
    //todo 这个可以改成旋转矩形的派生类
private:
    void setAngel();
    void setTangent();
public:
    cv::Point2f center;				// 旋转矩形的中心
    double width;					// 旋转矩形的width
    double height;					// 旋转矩形的height
    //长短边可以用来筛选合适装甲板
    double long_edge;				// 长边
    double short_edge;				// 短边 //idle
    double rotatedrect_angle;		// 旋转矩形原有的角度(-90, 0]  //idle
    //bong:angle[-90,90]是装甲板短边的角度，tangent_angle[-90,90]是长边的角度:都是与x轴的夹角，夹角(注意夹角绝对值小于90度)在x轴上方为负，下方为正
    //由这两个角度就可以计算切线和法线的向量了
    double angle;					// 装甲板的角度，
    double tangent_angle;			// 装甲板切线角度
    RMvector to_center_vector;				// 向心向量
    RMvector tangent_vector;				// 切线
    double speed;					// 装甲板的角速度，每帧多少rad
    RMvector vertex2center_vector[4];		// 装甲板的四个顶点到R中心的四个向量  //idle
    cv::Point2f vertices[4];			// 装甲板的四个顶点的坐标  //idle//todo
    cv::Point2f fan_center;				// 大扇叶的中心，也就是黄色那个质心
    RMvector fan2center_vector;            // fan_center to R_center
    cv::Point2f center_R_point;
    cv::Point2f _Points[4];			// 装甲板的四个顶点的坐标  //idle//todo
    ArmorRect();
    void setParam(cv::RotatedRect& rect);
    void setParam(cv::RotatedRect &rect, double _angle, double _tangent);
    void setSpeed(double w);
    void setToCenterVector(cv::RotatedRect& center_R);
};
struct ShareDataForProPred{ //图像处理和做数据处理与预测共享的数据，用于通信//todo
    int is_find_armor = 0;      // if find the armor
    int is_find_center = 0;     // if find the R_center
    int is_find = 0;            // whether data sended to controler can be used
    bool may_under = 0;
    //armor_frames_window用于共享主要是在Predictor中用于确定具有有意义速度的第一帧
    int armor_frames_window=3;  //用第b帧和第a帧计算速度时，b-a=armor_frames_window，主要是为了稳定性
    int shun=0;// 判断是顺逆时针，0检测不出，1为顺，2为逆
    int cumsum_loseframe=0; //丢帧统计，predictor需要用来确定往前预测多少帧
    int frame_time = 0;
    bool is_switch = false;
    bool is_loss = false; // loss_R
    bool beginToPre = false;
    cv::RotatedRect center_R; //predictor需要用它来确定击打点的绝对像素坐标（向量+center_R）
    cv::RotatedRect fan_rotate_rect; //pnp测距       todo
    std::pair<int,int> _offset;
    bool is_adjust = 1;
    std::deque<cv::Point2f> tempPrePoints;
    ShareDataForProPred();
};

#endif // SHARESTRUCT_H
