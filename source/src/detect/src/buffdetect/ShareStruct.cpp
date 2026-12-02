#include "buffdetect/ShareStruct.h"
using namespace cv;
using namespace std;
RMvector::RMvector()
{
    x = 0; y = 0;
    angle = 0;
}

RMvector::RMvector(const Point2f &start, const Point2f &end)
{
    Point2f vec = end - start;
    x = vec.x; y = vec.y;
    angle = atan2(y,x);// 误差的可能来源 //bong:modify
}

RMvector::RMvector(const double a)// 由角度计算单位向量
{
    //bong:modify
    angle=a * PI / 180;
    x = cos(angle); y = sin(angle);
}

double RMvector::getNorm() const// 计算向量的长度
{
    return sqrt(x * x + y * y);
}

double RMvector::dot(const RMvector &new_vector) const// 向量点乘另外一个向量
{
    return x * new_vector.x + y * new_vector.y;
}

double RMvector::cross(const RMvector &new_vector) const// 向量叉乘另外一个向量，注意顺序
{
    return x* new_vector.y - y * new_vector.x;
}

void ArmorRect::setAngel()
{
    angle = width > height ? (rotatedrect_angle + 90) : rotatedrect_angle;
}
void ArmorRect::setTangent()
{// 未稳
    tangent_angle = width < height ? (rotatedrect_angle + 90) : rotatedrect_angle;
}

ArmorRect::ArmorRect() {
    //初始值都给个合理值，避免第一帧出现问题。其中与长度有关的都不要给0，不然在求余弦值时可能会出现除以0的情况
    speed=0;
    center={0,0};
    fan_center={1,0};
    rotatedrect_angle=0;
    angle=0;
    tangent_angle=0;
    width=0.1;
    height=0.1;
    long_edge=0.1;
    short_edge=0.1;
}

void ArmorRect::setParam(RotatedRect &rect)// 用于更新新的装甲板
{
    center = rect.center;
    width = rect.size.width;
    height = rect.size.height;
    long_edge = max(width, height);
    short_edge = min(width, height);
    rotatedrect_angle = rect.angle;
    setAngel(); // 设置角度
    setTangent();
    speed = 0;    // Attention!!! once setParam, new armor speed is to be set zero
    rect.points(vertices);
}

void ArmorRect::setParam(RotatedRect &rect, double _angle, double _tangent)// 用于更新新的装甲板
{
    center = rect.center;
    width = rect.size.width;
    height = rect.size.height;
    long_edge = max(width, height);
    short_edge = min(width, height);
    angle = _angle;
    tangent_angle = _tangent;
    speed = 0;    // Attention!!! once setParam, new armor speed is to be set zero
    rect.points(vertices);
}

void ArmorRect::setSpeed(double w)
{
    speed = w;
}

void ArmorRect::setToCenterVector(RotatedRect &center_R)//todo
{
    //计算装甲板四个顶点，装甲板中心，扇叶中心指向中心的向量
    for (int i = 0; i < 4; i++)
    {
        RMvector vec1(vertices[i], center_R.center);
        vertex2center_vector[i] = vec1; // 可以直接赋值，值传递
    }
    RMvector vec(center, center_R.center);//todo 这里可以重载()运算符来简化代码，一个小优化，不是必要
    to_center_vector = vec;
    RMvector vec2(fan_center, center_R.center);
    fan2center_vector = vec2;
}

ShareDataForProPred::ShareDataForProPred(){
    is_find_armor = 0;
    is_find_center = 0;
    is_find = 0;
    armor_frames_window=3;
    shun=0;
    cumsum_loseframe=0;
    center_R.center = Point(SCREEN_MAX_X/2, SCREEN_MAX_Y/2);
}
