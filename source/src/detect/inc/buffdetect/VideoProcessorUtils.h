#ifndef VIDEOPROCESSORUTILS_H
#define VIDEOPROCESSORUTILS_H

#include <opencv2/opencv.hpp>
#include <fstream>
#include <vector>
#include <utility>
#include"ShareStruct.h"

using namespace std;
using namespace cv;

class VideoProcessorUtils
{
public://  	私有数据
    /*调参用的-begin*/
    struct _FilterContour{
        float max_area;
        float min_area;
        float max_length;
        float min_length;
        float max_width;
        float min_width;
        float max_lw_ratio; //长宽比上界
        float min_lw_ratio; //长宽比下界
        float max_area_occupy_ratio; //轮廓面积占旋转矩形面积比的上界
        float min_area_occupy_ratio; //轮廓面积占旋转矩形面积比的下界
    } _f_a,_f_f,_f_r,_f_h,_f_t; //_f_a是armor的filter，_f_f是fan的filter, _f_r是圆心R的filter

    struct _FilterRByArmor{
        //下面的点积的意义都是归一化的，也就是除以向量的norm了
        float max_r2armor_absdot_t; //R指向装甲板中心的向量(r2armor)与圆的切向向量(tangent)（装甲板较长的边）的点积绝对值(abs dot)的最大值
        float min_r2armor_absdot_r; //R指向装甲板中心的向量(r2armor)与圆的径向向量(radial)（装甲板较短的边）的点积绝对值(abs dot)的最小值
        float max_r2armor_le_norm_r;//R指向装甲板中心的向量(r2armor)的长度(norm)与装甲板长边(long edge)之比(ratio)的最大值
        float min_r2armor_le_norm_r;//R指向装甲板中心的向量(r2armor)的长度(norm)与装甲板长边(long edge)之比(ratio)的最小值
        float max_f2a_dot_f2r;//扇叶中心指向装甲板中心的向量(fan 2 armor)与扇叶中心指向圆心(fan 2 centerR)点积的最大值
        float max_rwh_ratio;//R的长宽比
        float min_rwh_ratio;
    }_f_rByA; // _f_rByA是通过已经确定的armor(ByA)来筛选(filter:f)centerR(center:r)的参数集合

    /*调参用的-end*/

    /*非调参用的*/
public://    公有数据
    /*调参用的-begin*/
    /*调参用的-end*/

    
    /*非调参用的*/
public://   	私有方法
    /*设置调参所用的参数值的方法-begin*/
    void _set_f_a();
    void _set_f_f();
    void _set_f_r();
    void _set_f_h();
    void _set_f_t();
    void _set_f_rByA();
    void _setParameters();
    /*设置调参所用的参数值的方法-end*/

public://   	公有方法
   VideoProcessorUtils();
   cv::Point2f getCoutourCenter(const std::vector<cv::Point>& coutour);
   //内轮廓筛选
   bool isValidArmorContour(const std::vector<cv::Point>& contour, Mat& frame);
   //外轮廓筛选
   bool isValidFansContour(const std::vector<cv::Point>& contour);
   bool isValidHeadsContour(const std::vector<cv::Point>& contour);
   bool isValidTailsContour(const std::vector<cv::Point>& contour);
   float _get_k_ByLine(Point2f fan_contour, Point2f armor_contour);
   int find_maxline1(vector<cv::Point2f> Fanpoints);
    // 这个还可以调调
   bool isValidCenterRContour(const std::vector<cv::Point>& center_R_contour,cv::RotatedRect &fit_rotate_rect);
   //还可以加个圆心R与装甲板面积之比或者边长之比
   bool judgeRByArmor(cv::RotatedRect &R, ArmorRect &present, cv::Mat &frame);
   bool judgeRByArmor2(cv::RotatedRect &R, ArmorRect &present);
   int  judgeDirect(ArmorRect& present, ArmorRect& former);
   void iscompare(vector<vector<Point2i>>& fan_contour, vector<vector<Point2i>>& armor_contour , Mat& img);
   bool isValidTrapezoid(std::vector<cv::Point> &contour){
       //后面要放进isValidTrapezoid函数里
       double cur_contour_area = contourArea(contour);
       cv::RotatedRect cur_rect = minAreaRect(contour);
       cv::Size2f cur_size = cur_rect.size;
       float length = cur_size.height > cur_size.width ? cur_size.height : cur_size.width;//将矩形的长边设置为长
       float width = cur_size.height < cur_size.width ? cur_size.height : cur_size.width;//将矩形的短边设置为宽

       //长宽比不合适
       float length_width_ratio = length / width;//计算矩形长宽比
    //    std::cout<<"lw_ratio: "<<length_width_ratio<<std::endl;
       if (length_width_ratio > 6 || length_width_ratio < 2.7){
           return false;
       }

       // 轮廓对矩形的面积占有率不合适
       float occupy_ratio = cur_contour_area / cur_size.area();
    //    std::cout<<"occupy_ratio:"<<occupy_ratio<<std::endl;
       if (occupy_ratio < 0.6 || occupy_ratio > 0.92){
           return false;
       }
       return true;
   }
   bool isBlack(cv::Mat &mask,std::vector<cv::Point> &contour){ //还没测试这个函数
       cv::Rect roi_rect=boundingRect(contour);
       cv::Mat roi_mask=mask(roi_rect);
       std::vector<cv::Point> convex_points;
       convexHull(contour,convex_points);
       cv::Mat roi(roi_mask.rows,roi_mask.cols,CV_8U,cv::Scalar(0));
       fillConvexPoly(roi,convex_points,cv::Scalar(255));
       float non_zero_num=countNonZero(roi_mask&roi);
       float contour_area=contourArea(contour);
       if(non_zero_num/contour_area<0.1){
           return true;
       }
       return false;
   }
};

#endif // VIDEOPROCESSORUTILS_H
