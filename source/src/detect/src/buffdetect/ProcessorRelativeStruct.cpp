#include "buffdetect/ProcessorRelativeStruct.h"
using namespace cv;
using namespace std;

void RuneRoi::getAnchor()//左上角
{
    Anchor.x = center.x - width / 2;
    Anchor.y = center.y - height / 2;
}

RuneRoi::RuneRoi()
{
    center = Point(SCREEN_MAX_X / 2, SCREEN_MAX_Y / 2);
    width = SCREEN_MAX_X; height = SCREEN_MAX_Y;
    Anchor = Point(0, 0);
}

RuneRoi::RuneRoi(double radius, RotatedRect &center_R)//返回打符图像内的轮廓点
{
    center = center_R.center;
    width = scale * 2.0 * radius;
    height = scale * 2.0 * radius;
    getAnchor();
    static cv::Rect img_rect(cv::Point(0,0),cv::Point(SCREEN_MAX_X,SCREEN_MAX_Y));
    cv::Rect target(Anchor,cv::Point(Anchor.x+width,Anchor.y+height));
    target&=img_rect;//按位与
    Anchor.x=target.x;//左上角的点
    Anchor.y=target.y;//右下角的点
    width=target.width;
    height=target.height;
}
