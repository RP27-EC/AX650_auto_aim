#include "buffdetect/VideoProcessorUtils.h"
using namespace cv;
using namespace std;

void VideoProcessorUtils::_set_f_a(){
    _f_a.max_area=800000;
    _f_a.min_area=2000;
    _f_a.max_length=1000;
    _f_a.min_length=10;
    _f_a.max_width=1000;
    _f_a.min_width=10;
    _f_a.max_lw_ratio=1.5;
    _f_a.min_lw_ratio=0.8; //1.2
    //armor的筛选不需要max_area_occupy_ratio（越大越好）
    _f_a.min_area_occupy_ratio=0.6; //0.6
}

void VideoProcessorUtils::_set_f_f(){
    _f_f.max_area=6000;
    _f_f.min_area=500;
    _f_f.max_length=360;
    _f_f.min_length=30;
    _f_f.max_width=200;
    _f_f.min_width=10;
    _f_f.max_lw_ratio=7;
    _f_f.min_lw_ratio=2;
    _f_f.max_area_occupy_ratio=1;
    _f_f.min_area_occupy_ratio=0.8;
}

void VideoProcessorUtils::_set_f_r(){
    _f_r.max_area=7000;
    _f_r.min_area=100;
    _f_r.max_length=100;
    _f_r.min_length=10;
    _f_r.max_width=100;
    _f_r.min_width=10;
    _f_r.max_lw_ratio=2;
    _f_r.min_lw_ratio=1;
    //center_R的筛选不需要max_area_occupy_ratio（越大越好）
    _f_r.min_area_occupy_ratio=0.45;
}

void VideoProcessorUtils::_set_f_h(){
    _f_h.max_area=4000;
    _f_h.min_area=1000;
    _f_h.max_length=100;
    _f_h.min_length=10;
    _f_h.max_width=100;
    _f_h.min_width=10;
    _f_h.max_lw_ratio=4;
    _f_h.min_lw_ratio=1.5;
    //center_R的筛选不需要max_area_o erode(gray_mask,gray_erode,(7,7),cv::Point(-1,-1),2);
    _f_h.min_area_occupy_ratio=0.3;
    _f_h.max_area_occupy_ratio=0.65;
}

void VideoProcessorUtils::_set_f_t(){
    _f_t.max_area=6000;
    _f_t.min_area=2000;
    _f_t.max_length=100;
    _f_t.min_length=10;
    _f_t.max_width=100;
    _f_t.min_width=10;
    _f_t.max_lw_ratio=1.8;
    _f_t.min_lw_ratio=1;
    //center_R的筛选不需要max_area_occupy_ratio（越大越好）
    _f_t.min_area_occupy_ratio=0.15;
    _f_t.max_area_occupy_ratio=0.5;
}


void VideoProcessorUtils::_set_f_rByA(){
    _f_rByA.max_r2armor_absdot_t=0.17; //0.15
    _f_rByA.min_r2armor_absdot_r=0.95;
    // 长度比值为3.2左右
    _f_rByA.max_r2armor_le_norm_r=2.8; //4.5  4.7
    _f_rByA.min_r2armor_le_norm_r=0.7; //last_year: 2.62
    _f_rByA.max_f2a_dot_f2r=-abs(cos(1.0*145/180*PI));
}

void VideoProcessorUtils::_setParameters(){
    _set_f_a();
    _set_f_f();
    _set_f_r();
    _set_f_h();
    _set_f_t();
    _set_f_rByA();
}

VideoProcessorUtils::VideoProcessorUtils(){
    _setParameters();
}

Point2f VideoProcessorUtils::getCoutourCenter(const std::vector<Point> &coutour)//遍历每一个点累加，找平均
{
    int n = coutour.size();
    double x_sum = 0, y_sum = 0;
    if (n <= 0)
        return Point2f(0, 0);
    for (auto& c : coutour)
    {
        x_sum += c.x; y_sum += c.y;
    }
    return Point2f(x_sum / n, y_sum / n);
}

bool VideoProcessorUtils::isValidArmorContour(const std::vector<Point> &contour, Mat& frame)
{
    if(contour.size() >= 5){
#ifdef showing
        drawContours(frame,contour,-1,Scalar(255,255,155),1,8);
#endif
        double cur_contour_area = contourArea(contour);
        // cv::putText(frame, to_string(cur_contour_area) + "                      ", contour[0], 1, 1, (255,0,255), 1, 8, 0);
        RotatedRect aaa = cv::fitEllipseDirect(contour);
        float aspectRatio = aaa.size.width / aaa.size.height;
        // 检查长宽比，接近1表示圆形 
        if (fabs(aspectRatio-1) > 0.15) {
            // cv::putText(frame, to_string(aspectRatio) + "          ", contour[0], 1, 1, (255,0,255), 1, 8, 0);
            // cout<<"aem:aspectRatio-----"<<aspectRatio<<endl;
            return false;
        }

        if (cur_contour_area < _f_a.min_area) // 7000~8000 // if dilicate, it will enlarge
        {     
            if(cur_contour_area > 500)  
            // cout<<"armor_area_fail: "<<cur_contour_area<<" thred: "<<_f_a.min_area<<endl;
            return false;
        }
        //矩形边长不合适
        RotatedRect cur_rect = minAreaRect(contour);
        Size2f cur_size = cur_rect.size;
        float length = cur_size.height > cur_size.width ? cur_size.height : cur_size.width;//将矩形的长边设置为长
        float width = cur_size.height < cur_size.width ? cur_size.height : cur_size.width;//将矩形的短边设置为宽
        if (length < _f_a.min_length || width < _f_a.min_width || length >  _f_a.max_length || width > _f_a.max_width)// 60, 30
        { 
        // cv::putText(frame, to_string(length) + "2222222222222222", contour[0], 1, 1, (255,0,255), 3, 8, 0);
        // cv::putText(frame, to_string(width) + "3333333333333333333", contour[0], 1, 1, (255,0,255), 3, 8, 0);
            // cout<<"ratio lenght: "<<length<<" max_threshold: "<<_f_a.max_length<<" min_threshold: "<<_f_a.min_length<<endl;
            // cout<<"ratio width: "<<width<<" max_threshold: "<<_f_a.max_width<<" min_threshold: "<<_f_a.min_width<<endl;
            return false;
        }

        //长宽比不合适
        float length_width_ratio = length / width;//计算矩形长宽比

        if (length_width_ratio > _f_a.max_lw_ratio || length_width_ratio < _f_a.min_lw_ratio)
        { 
            // cv::putText(frame, to_string(length_width_ratio) + "444444444444444444444444", contour[0], 1, 1, (255,0,255), 3, 8, 0);
            // cout<<"ratio fail: "<<length_width_ratio<<" max_threshold: "<<_f_a.max_lw_ratio<<" min_threshold: "<<_f_a.min_lw_ratio<<endl;
            return false;
        }
        if (cur_contour_area / cur_size.area() < _f_a.min_area_occupy_ratio)
        {
        //    cout<<"center contour_area fail: "<<cur_contour_area / cur_size.area()<<" thred: "<<_f_a.min_area_occupy_ratio<<endl;
            return false;
        }

    }

    // cout<<"-------------------------yes---------------------------"<<endl;
    return true;
}

bool VideoProcessorUtils::isValidFansContour(const std::vector<Point> &contour)
{
    RotatedRect Fan_rotated = minAreaRect(contour);
    double cur_contour_area = Fan_rotated.size.area();

    if (cur_contour_area > _f_f.max_area || cur_contour_area < _f_f.min_area) 
    {
        // cout<<"-1-----------"<<cur_contour_area<<endl;
        return false;
    }

    float length = Fan_rotated.size.height > Fan_rotated.size.width ? Fan_rotated.size.height : Fan_rotated.size.width;//将矩形的长边设置为长
    float width = Fan_rotated.size.height < Fan_rotated.size.width ? Fan_rotated.size.height : Fan_rotated.size.width;//将矩形的短边设置为宽

    if(length / width > _f_f.max_lw_ratio || length / width < _f_f.min_lw_ratio) {
        // cout<<"-2-----------"<<length / width<<endl;
        return false;
    } //长宽比
    
    if(length > _f_f.max_length || length < _f_f.min_length) { 
        // cout<<"-3-----------"<<length<<endl;
        return false;
    }
    if(width > _f_f.max_width || length < _f_f.min_width) { 
        // cout<<"-4-----------"<<width<<endl;
        return false;
    }
    // cout<<"-------------------------yes---------------------------"<<endl;
        // cout<<"-1-----------"<<cur_contour_area<<endl;
        // cout<<"-2-----------"<<length / width<<endl;
        // cout<<"-3-----------"<<length<<endl;
        // cout<<"-4-----------"<<width<<endl;

    return true;
}

float VideoProcessorUtils::_get_k_ByLine(Point2f fan_contour, Point2f armor_contour){
    float x1 = fan_contour.x, y1 = fan_contour.y, x2 = armor_contour.x, y2 = armor_contour.y;
    return (y2 - y1) / (x1 - x2);
}

int VideoProcessorUtils::find_maxline1(vector<cv::Point2f> Fanpoints){
    int index = 0;
    int max = 0;
    if((Fanpoints[0].x- Fanpoints[1].x)  * (Fanpoints[0].x- Fanpoints[1].x) + pow((Fanpoints[0].y - Fanpoints[1].y),2) > (Fanpoints[1].x- Fanpoints[2].x)  * (Fanpoints[1].x- Fanpoints[2].x) + pow((Fanpoints[1].y - Fanpoints[2].y),2) )
        return 0;
    else 
        return 1;    
}

bool VideoProcessorUtils::isValidCenterRContour(const std::vector<Point> &center_R_contour, RotatedRect &fit_rotate_rect) {
    //选区面积大小不合适
    double cur_contour_area = contourArea(center_R_contour);
    // cout<<"center area fail: "<<cur_contour_area<<" thred: "<<_f_r.max_area<<" "<<_f_r.min_area<<endl;
       if (cur_contour_area > _f_r.max_area || cur_contour_area < _f_r.min_area)
       {
        //   cout<<"center area fail: "<<cur_contour_area<<" thred: "<<_f_r.max_area<<" "<<_f_r.min_area<<endl;
           return false;
       }

    //矩形边长不合适
    Size2f cur_size = fit_rotate_rect.size;
    float length = cur_size.height > cur_size.width ? cur_size.height : cur_size.width;//将矩形的长边设置为长
    float width = cur_size.height < cur_size.width ? cur_size.height : cur_size.width;//将矩形的短边设置为宽
          if (length < _f_r.min_length || width < _f_r.min_width || length >  _f_r.max_length || width > _f_r.max_width)
              return false;

    //长宽比不合适
    float length_width_ratio = length / width;//计算矩形长宽比
//    cout<<"center ratio fail: "<<length_width_ratio<<" thred: "<<_f_r.max_lw_ratio<<" "<<_f_r.min_lw_ratio<<endl;
    if (length_width_ratio > _f_r.max_lw_ratio || length_width_ratio < _f_r.min_lw_ratio)
    {
    //    cout<<"center ratio fail: "<<length_width_ratio<<" thred: "<<_f_r.max_lw_ratio<<" "<<_f_r.min_lw_ratio<<endl;
        return false;
    }

    // 轮廓对矩形的面积占有率不合适
    if (cur_contour_area / cur_size.area() < _f_r.min_area_occupy_ratio)
    {
    //    cout<<"center contour_area fail: "<<cur_contour_area / cur_size.area()<<" thred: "<<_f_r.min_area_occupy_ratio<<endl;
        return false;
    }
    // cout<<"-111111111111111111111------------------------yes---------------------------"<<endl;

    return true;
}

void VideoProcessorUtils::iscompare(vector<vector<Point2i>>& fan_contours, vector<vector<Point2i>>& armor_contours , Mat& frame){
    if(armor_contours.size() == 0 || fan_contours.size() == 0) return;
    for(int i = armor_contours.size() - 1; i >= 0 ; i--){
        bool compared = false;
        if(armor_contours[i].size() == 0) continue;
        RotatedRect ArmorRotatedRect = minAreaRect(armor_contours[i]);
        Point2f vertices[4];
        ArmorRotatedRect.points(vertices);
        Point2f armor_center = ArmorRotatedRect.center;
        for(int x = 0; x < fan_contours.size(); x++){
            RotatedRect FanRotatedRect = minAreaRect(fan_contours[x]);
            vector<cv::Point2f>Fanpoints;
            Point2f Fanpoints_[4];
            float ratio_ = ArmorRotatedRect.size.area() / FanRotatedRect.size.area() ;
            FanRotatedRect.points(Fanpoints_);
            for(int x = 0; x < 4; x++)
            {
                Fanpoints.push_back(Fanpoints_[x]);
            }
            float index = find_maxline1(Fanpoints);
            Point2f fan_center = FanRotatedRect.center;
            int dis = pow(pow((fan_center.x - armor_center.x),2) + pow((fan_center.y - armor_center.y),2) , 0.5);
            float line1 = abs(_get_k_ByLine(fan_center , armor_center));
            float line2 = abs(_get_k_ByLine(Fanpoints[index] , Fanpoints[index + 1]));
            // line(frame, Fanpoints[index], Fanpoints[index + 1], cv::Scalar(255,255,0), 10, 8, 0);
            float longside = pow(pow((Fanpoints[index].x - Fanpoints[index + 1].x), 2) + pow((Fanpoints[index].y - Fanpoints[index + 1].y),2) , 0.5);
#ifdef showing
            line(frame, fan_center , armor_center, (255,0,0),5);
            line(frame, Fanpoints[index] , Fanpoints[index + 1], (0,0,0),10);
#endif
            //artio = 2.5
            //line1 / line2 = 1
            //longside / dis = 1.1 
            float com_k;
            if(line1 < line2){
                com_k = line2 / line1;
            }
            else {
                com_k = line1 / line2;
            }

            if(com_k == INFINITY || com_k > 500 || com_k > 500 || (line1 < 0.1 && line2 < 0.1) || (line1 > 20 && line2 > 20) || com_k == NAN || line1 == NAN || line2 == NAN)
            {
                // cout<<ratio_<<"----------"<<endl;
                // cout<<abs(longside / dis)<<"----------"<<endl;
                // cout<<"have not--------------------"<<endl;
                if(ratio_ > 1.3 && ratio_ < 5.5 && abs(longside / dis ) < 1.5 && abs(dis / longside) < 1.5) 
                {
                    compared = true;
                    fan_contours.erase(fan_contours.begin(), fan_contours.begin() + x);
                }
            }
            else
            {
                // cout<<com_k <<"---"<<line1<<"---"<<line2<<"---"<<endl;
                // cout<<ratio_<<"----------"<<endl;
                // cout<<abs(abs(longside / dis))<<"----------"<<endl;
                // cout<<"have--------------------"<<endl;
                if(com_k < 2 && ratio_ > 1.3 && ratio_ < 5.5 && abs(longside / dis) < 1.5 && abs(dis / longside) < 1.5){ 

                    compared = true;
                    fan_contours.erase(fan_contours.begin(), fan_contours.begin() + x);
                }
            }

        }
        if(!compared) armor_contours.erase(armor_contours.begin() + i);
    }
    if(armor_contours.size() > 1){
        sort(armor_contours.begin(), armor_contours.end(), [](auto &a, auto &b){return contourArea(a) > contourArea(b);});
    }
    return ;
}


//装甲板中心指向R的向量分别与装甲板外接旋转矩形径向和切向向量的余弦角
//装甲板中心指向R的向量长度与装甲板外接旋转矩形长边之比
//扇叶中心指向R的向量和扇叶中心指向装甲板中心的向量的余弦角
bool VideoProcessorUtils::judgeRByArmor(RotatedRect &R, ArmorRect &present, Mat &frame)
{
    // R.center 与 present连线之间的距离
    RMvector R2armor_vec(R.center, present.center);
    RMvector armor_nvec(present.angle); //径向向量
    RMvector armor_tvec(present.tangent_angle); //切向向量
    RMvector fan2R_vec(present.fan_center, R.center);// 感觉还有利用空间
    RMvector fan2armor_vec(present.fan_center, present.center);

    float a1=fabs(R2armor_vec.dot(armor_nvec) / R2armor_vec.getNorm());
    float a2=fabs(R2armor_vec.dot(armor_tvec) / R2armor_vec.getNorm());
    float b1=R2armor_vec.getNorm() / present.long_edge;
    float c1=fan2armor_vec.dot(fan2R_vec)/fan2armor_vec.getNorm()/fan2R_vec.getNorm();
    //装甲板切向和径向分别与径向向量vec的归一化（除以长度）绝对点积
    // 判断角度是否符合条件
    // cout <<"angle : " << armor_nvec.angle << endl ;
    if ( a1> _f_rByA.max_r2armor_absdot_t || a2 < _f_rByA.min_r2armor_absdot_r)
    {
        // cout<<"a1 a2 fail: "<<a1<<" "<<a2<<endl;
        return false;
    }
    //圆心R到装甲板（内轮廓）的距离与装甲板长边的比值
    if ( b1> _f_rByA.max_r2armor_le_norm_r || b1 < _f_rByA.min_r2armor_le_norm_r)
    {
    //    cout<<"b1 fail b1_value: "<<b1<<endl;
        return false;
    }
    //外轮廓中心分别指向装甲板中心和R中心的向量的点积（归一化）
    if ( c1 >= _f_rByA.max_f2a_dot_f2r)
    {
    //    cout<<"c1 fail"<<c1<<" "<<_f_rByA.max_f2a_dot_f2r<<endl;
        return false;
    }
    return true;
}

bool VideoProcessorUtils::judgeRByArmor2(RotatedRect &R, ArmorRect &present){
    // R.center 与 present连线之间的距离
    RMvector R2armor_vec(R.center, present.center);
    RMvector armor_nvec(present.angle); //径向向量
    RMvector armor_tvec(present.tangent_angle); //切向向量
   
    float a1=fabs(R2armor_vec.dot(armor_tvec) / R2armor_vec.getNorm());
    float a2=fabs(R2armor_vec.dot(armor_nvec) / R2armor_vec.getNorm());
    float b1=R2armor_vec.getNorm() / present.long_edge;
    //装甲板切向和径向分别与径向向量vec的归一化（除以长度）绝对点积
    // 判断角度是否符合条件
    if ( a1> _f_rByA.max_r2armor_absdot_t || a2 < _f_rByA.min_r2armor_absdot_r)
    {    

        return false;
    }
    //圆心R到装甲板（内轮廓）的距离与装甲板长边的比值
    if ( b1> _f_rByA.max_r2armor_le_norm_r || b1 < _f_rByA.min_r2armor_le_norm_r)
    {
        return false;
    }
    float R_area=R.size.width*R.size.height;
    vector<Point> tmp_points(4);
    for(int i=0;i<4;i++){
        tmp_points[i]=present.vertices[i];
    }
    float armor_area=contourArea(tmp_points);
    cout<<"ratio_area: "<<R_area/armor_area<<endl;

    if(R_area/armor_area< 0.1 ||R_area/armor_area > 0.34){
        return false;
    }
    return true;
}

int VideoProcessorUtils::judgeDirect(ArmorRect &present, ArmorRect &former)
{
    //   当present和former向心相邻的夹角太大时，认为是异常值
    int ret = 0;
    float res = former.to_center_vector.cross(present.to_center_vector);
    float Cos = former.to_center_vector.dot(present.to_center_vector) / (former.to_center_vector.getNorm() * present.to_center_vector.getNorm());
    if (res && fabs(Cos) > 0.9)
    {
        if (res > 0){
            ret = 1;
        }else{
            ret = 2;
        }
    }
    else{
        ret = 0; // 这种情况一般是因为扇叶突然变成其他地方亮了，所以此时不该计入，是异常值
    }
    // 在调车的时候，扇叶是静止的，这个时候叉乘为0
    return ret;
}