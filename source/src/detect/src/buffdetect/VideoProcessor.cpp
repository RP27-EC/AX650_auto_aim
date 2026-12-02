#include "buffdetect/VideoProcessor.h"
using namespace std;
using namespace cv;

void VideoProcessor::_setParameters()
{
    _min_area = 400;
    _max_abs_angle_diff = 15;
    _min_cut_abs_angle = 40;
}

void VideoProcessor::_initBeforeProcessFrame()
{
    _mode_status = 0;
    _share_data->is_find = 0;
    _is_cut = 0;
    _share_data->is_find_armor = 0;
    _share_data->is_find_center = 0;
}

void VideoProcessor::_getTargetArmorNew(Mat &mask, Mat &frame, ArmorRect &target_armor, const ArmorRect &former, ArmorRect &target_fan)
{
    double t0 = cv::getTickCount();

    vector<vector<Point>> contours;
    findContours(mask, contours, cv::RETR_TREE, cv::CHAIN_APPROX_NONE);
    for (int i = 0; i < contours.size(); i++)
    {
        for (int j = 0; j < contours[i].size(); j++)
        {
            contours[i][j] += Point2i(_roi_offset);
        }
    }

    double t1 = cv::getTickCount();

    vector<vector<Point2i>> armor_contour;
    vector<vector<Point2i>> fan_contour;
    for (int i = 0; i < contours.size(); i++)
    {
        if (_utils.isValidArmorContour(contours[i], frame))
        {
            armor_contour.push_back(contours[i]);
            // contours.erase(contours.begin() + i);
        }
        if (_utils.isValidFansContour(contours[i]))
        {
            fan_contour.push_back(contours[i]);
            //  contours.erase(contours.begin() + i);
        }
    }
    double t2 = cv::getTickCount();
    // cout<< "t2 -t1:------------"<<t2 -t1<<endl;

    // cout << armor_contour.size() << " :befor--------------------------------" << endl;
    // cout << fan_contour.size() << " :befor--------------------------------" << endl;

#ifdef showing
    cv::drawContours(frame, armor_contour, -1, cv::Scalar(0, 0, 255), 2);
    cv::drawContours(frame, fan_contour, -1, cv::Scalar(0, 255, 0), 1);
    waitKey(1);
#endif

    if (armor_contour.size() > 0 && fan_contour.size() > 0)
    {
        _utils.iscompare(fan_contour, armor_contour, frame);
        // cout<<"------------------"<<endl;
    }

    // cout << armor_contour.size() << ": after--------------------------------" << endl;
    // cout << fan_contour.size() << ": after--------------------------------" << endl;

    if (armor_contour.size() == 0 || fan_contour.size() == 0)
    {
        _share_data->is_find_armor = 0;
        cout << endl
             << "-------------------------------------------danm----------------------------------------------" << endl
             << endl;
        return;
    }
    double t3 = cv::getTickCount();
    // cout<< "t3 -t2:------------"<<t3 -t2 <<endl;

    RotatedRect ArmorRotatedRect;
    RotatedRect FanRotatedRect;
    // if(!(armor_contour.size() > 0 && fan_contour.size() > 0)){_share_data->is_find_armor = 0; return; }
    ArmorRotatedRect = minAreaRect(armor_contour[0]);
    FanRotatedRect = minAreaRect(fan_contour[0]);
    float offset_x = (ArmorRotatedRect.center.x - FanRotatedRect.center.x);
    float offset_y = (ArmorRotatedRect.center.y - FanRotatedRect.center.y);
    pair(offset_x, offset_y);
    Point2f Fancontours[4];
    FanRotatedRect.points(Fancontours);

    target_armor.setParam(ArmorRotatedRect);
    target_fan.setParam(FanRotatedRect);
    target_fan.fan_center = FanRotatedRect.center;
    target_fan.center = ArmorRotatedRect.center;

    _share_data->fan_rotate_rect = FanRotatedRect;
    _share_data->is_find_armor = 1;
    _share_data->_offset = pair(offset_x, offset_y);
#ifdef showing
    putText(frame, "Armor!", ArmorRotatedRect.center, FONT_HERSHEY_COMPLEX, 1, Scalar(0, 255, 255), 2);
    putText(frame, "Fan!", FanRotatedRect.center, FONT_HERSHEY_COMPLEX, 1, Scalar(0, 255, 255), 2);
#endif
#ifdef showingt; // pnp测距       todo
    std::pair<int, int> _offset;

    circle(frame, ArmorRotatedRect.center, 5, Scalar(0, 0, 0), 5);
    circle(frame, FanRotatedRect.center, 5, Scalar(0, 255, 0), 5);
    Point2f vertices[4]; // 为了展示中间结果
    ArmorRotatedRect.points(vertices);
    // armorEllipse.points(vertices);
    // 绘制旋转矩形Debug
    for (int j = 0; j < 4; j++)
    {
        line(frame, vertices[j], vertices[(j + 1) % 4], Scalar(0, 0, 255), 2);
        //      putText(frame,to_string(j),vertices[j],1,1,Scalar(0,255,255));
    }

    // circle(frame, armorEllipse.center, 1, Scalar(0, 255, 0), 2);       //使用静态类的方法来管理数据，放在这里仅供学习
    // circle(frame, fanEllipse.center, 1, Scalar(0, 255, 0), 2);
    // static CShareMemory csm("txh", 128);
    // csm.Data2Memory(armorCenter.y);
    // static CShareMemory csm2("txh2", 128);
    // csm2.Data2Memory(target_armor.center.y);
    // std::cout<<armorCenter.x<<" "<<target_armor.center.x<<endl;

    FanRotatedRect.points(vertices);
    // fanEllipse.points(vertices);
    for (int j = 0; j < 4; j++)
    {
        line(frame, vertices[j], vertices[(j + 1) % 4], Scalar(0, 0, 255), 2);
    }
#endif
    double t4 = cv::getTickCount();
    // cout<< "t4 -t3:------------"<<t4 -t3<<endl;
    return;
}

void VideoProcessor::_getAbcOfLine(pair<Point2f, Point2f> line, float &a, float &b, float &c)
{ // 通过解算方程得到直线的三个系数， 即Ax + By + c = 0 中的A，B，C
    float x1 = line.first.x, y1 = line.first.y, x2 = line.second.x, y2 = line.second.y;
    a = y2 - y1;
    b = x1 - x2;
    c = x2 * y1 - x1 * y2;
}

// 先通过轮廓面积，长度和宽度，长宽比，轮廓面积与矩形面积比的筛选
// 再通过扇柄来判断R的合理性 ：
// 简单来说就是通过扇柄的径向向量与切向向量和两个中心之间的连线是否平行（垂直）来判定

void VideoProcessor::_getCenterR(Mat &mask, Mat &frame, ArmorRect &target_armor) // 注：这里的armor指的是符柄
{
    RotatedRect tmp_R;
    vector<RotatedRect> candid_R;
    std::vector<std::vector<Point>> R_contours;
    findContours(mask, R_contours, RETR_EXTERNAL, CHAIN_APPROX_NONE);
    RotatedRect true_center_R = _share_data->center_R; // save the R
    RMvector fan2armor_vec(target_armor.fan_center, target_armor.center);
    double max_area_R_contour = 0; // search for the maxium contour
    double min_dot_value = -0.9;
    int i = 0;

#ifdef showing

    // drawContours(frame,R_contours,-1,Scalar(0,255,0));
    line(frame, target_armor.fan_center, target_armor.center, Scalar(0, 0, 255), 3);

#endif

    for (auto &R_contour : R_contours)
    {
        i++;
        tmp_R = minAreaRect(R_contour);
        tmp_R.center += _roi_offset;

        // 通过轮廓面积，长度和宽度，长宽比，轮廓面积与矩形面积比的筛选
        if (!_utils.isValidCenterRContour(R_contour, tmp_R))
        { // 判断轮廓
            continue;
        }
        RMvector fan2R_vec(target_armor.fan_center, tmp_R.center); // 感觉还有利用空间
        double dot_value = fan2armor_vec.dot(fan2R_vec) / fan2armor_vec.getNorm() / fan2R_vec.getNorm();
        // cout<<"***dot: "<<dot_value<<endl;

#ifdef showing
        Point2f tmp[4];
        tmp_R.points(tmp);
        for (int j = 0; j < 4; j++)
        {
            line(mask, tmp[j] - _roi_offset, tmp[(j + 1) % 4] - _roi_offset, Scalar(255, 255, 0), 3, 8, 0);
        }
        putText(mask, to_string(i), tmp_R.center, 1, 2, 127, 3);
#endif
#ifdef use_outer_contour

        if (_utils.judgeRByArmor(tmp_R, target_armor, frame) && dot_value < min_dot_value)

#else
        if (_utils.judgeRByArmor2(tmp_R, target_armor) && dot_value < min_dot_value)
#endif
        {
            candid_R.push_back(tmp_R);
            //            min_dot_value=dot_value;
            //            true_center_R = tmp_R;
            //            _share_data->is_find_center=1;
        }
    }
    int max_area = 0;
    for (int i = 0; i < candid_R.size(); i++)
    {
        if ((candid_R[i].size.width * candid_R[i].size.height) > max_area)
        {
            max_area = candid_R[i].size.width * candid_R[i].size.height;
            true_center_R = candid_R[i];
            _share_data->is_find_center = 1;
        }
    }
    _share_data->center_R = true_center_R;
#ifdef showing
    // circle(frame,_share_data->center_R.center,5,Scalar(255,255,255),-1);
    Point2f vertices[4];
    _share_data->center_R.points(vertices);
    if (_share_data->is_find_center)
        for (int j = 0; j < 4; j++)
        {
            // 原来还可以单颜色
            //             line(mask, vertices[j] - _roi_offset, vertices[(j + 1) % 4] - _roi_offset, 127, 4);
            line(frame, vertices[j], vertices[(j + 1) % 4], Scalar(0, 255, 0), 3);
        }
#endif
}

void VideoProcessor::_judgeSwitch(ArmorRect &target_armor, ArmorRect &former)
{
    _share_data->is_switch = false;
    // only judgeSwitch when find both armor and center and former is not empty!
    if (_share_data->is_find_armor && _share_data->is_find_center && former.center.x != 0 && former.center.y != 0)
    {
        double delta_theta = 0, delta_dis = 0;
        delta_dis = cv::norm(former.center - target_armor.center);
        delta_theta = acos(((former.center.x - _share_data->center_R.center.x) * (target_armor.center.x - _share_data->center_R.center.x) + (former.center.y - _share_data->center_R.center.y) * (target_armor.center.y - _share_data->center_R.center.y)) / (cv::norm(Point2f(former.center.x - _share_data->center_R.center.x, former.center.y - _share_data->center_R.center.y)) * cv::norm(Point2f(target_armor.center.x - _share_data->center_R.center.x, target_armor.center.y - _share_data->center_R.center.y)))) * 180 / 3.14;
        //        cout<<"delta_theta: "<<delta_theta<<" delta_dis: "<<delta_dis<<endl;
        if (delta_dis > 30 && delta_theta > 30)
            _share_data->is_switch = true;
    }
    else if (_share_data->is_find_armor && _share_data->is_find_center && former.center.x == 0 && former.center.y == 0)
    {
        _share_data->is_switch = true;
    }
    return;
}

extern double plot1_b;
extern double plot2_r;
void VideoProcessor::_getArmorAndCenterR(Mat &frame, Mat &mask, ArmorRect &present, ArmorRect &former, ArmorRect &Fan_contours, ArmorRect &former_fan)
{
    // setting roi
    // std::cout<<frame.size()<<endl;
    Mat frame_roi;
    if (!_last_status || _share_data->cumsum_loseframe || anti_buff) // 如果上一帧没有找到符叶或者中心R标，那么这一次的roi就会置零
    // if(1)
    {
        frame_roi = frame; // head pointer
        _roi_offset = Point2f(0, 0);
        // plot1_b = 10;
    }
    else
    {
        // plot1_b = 100;
        // cout<<frame.cols<<" "<<frame.rows<<endl;
        RuneRoi roi(_rune_radius, _share_data->center_R);

        _roi_offset = roi.Anchor;
        if (roi.Anchor.x + roi.width > frame.cols)
            cout << roi.Anchor.x + roi.width << endl;
        if (roi.Anchor.y + roi.height > frame.rows)
            cout << roi.Anchor.y + roi.height << endl;

        frame_roi = frame(Rect(roi.Anchor.x, roi.Anchor.y, roi.width, roi.height));

        if (abs(_share_data->center_R.center.y - SCREEN_MAX_Y) < 50)
        {
            _share_data->is_loss = true;
        }
        else
            _share_data->is_loss = false;
    }
#ifdef use_outer_contour
    _single_channel._channel_mode = BR_C_MINUS;
#else
    _single_channel._channel_mode = TEST;
#endif
    double t44 = cv::getTickCount();
    _single_channel.getMaskNew(frame_roi, mask, anti_buff);
    double t55 = cv::getTickCount();

    /* ------从mask中找出轮廓确定present------- */
#ifdef use_outer_contour
    _getTargetArmorNew(mask, frame, present, former, Fan_contours); // 1.todo:更改面积与长宽比

    // double t66 = cv::getTickCount();
    // std::cout <<"time33: "<< (t55 - t44) / cv::getTickFrequency() * 1000 << " "<<std::endl;
    // std::cout <<"time44: "<< (t66 - t55) / cv::getTickFrequency() * 1000 << " "<<std::endl;
#else
    _getTargetArmor2(mask, frame, present, former);
#endif
    // 用当前找到的装甲板或最近找到的装甲板来确定圆心
    if (_share_data->is_find_armor)
        _getCenterR(mask, frame, Fan_contours); // 得到中心R	// 圆心需要装甲板来确定 // 确定装甲版的向心向量
    else
        _getCenterR(mask, frame, former_fan);

    _judgeSwitch(present, former);
    //**test-add**//
    //    imshow("test-frame_roi",frame_roi);
    //    imshow("test-mask",mask);
    std::cout << "is_find_armor: " << _share_data->is_find_armor << " is_find_center: " << _share_data->is_find_center << " shun: " << _share_data->shun << " is_switch: " << _share_data->is_switch << std::endl;
    //    <<"former: "<<former.center<<std::endl
    //    <<"present: "<<present.center<<std::endl;
    //**test-add**//
}

void VideoProcessor::_modeControl(ArmorRect &present, ArmorRect &former) // 先分为找到和没有找到两类，然后再根据
{
    if (_share_data->is_find_armor && _share_data->is_find_center)
        _share_data->is_find = 1;

    if (_last_status && !_share_data->is_find) // may loseframe  //之前找到了，现在没有
    {
        if (_share_data->cumsum_loseframe < 50) // loseframe status protection  //15以内
        {
            // bong:丢帧后在15帧内用上一次找到的装甲板做补偿，然后设置is_find=1
            ArmorRect compensate_armor = present;
            if(_share_data->cumsum_loseframe > 25)
                _share_data->may_under = 1;
            if (!_share_data->is_find_armor)
                compensate_armor = former;
            present = compensate_armor;
            _share_data->is_find = 1;
            present.setToCenterVector(_share_data->center_R); // 确定present to_center_vector
            present.setSpeed(former.speed);                   // simple but useful
            _share_data->cumsum_loseframe++;
        }
        else
        { // 当连续丢15帧时(++之前是14)，is_find还是1,因此_last_status还是1，要等第16帧丢失时才会进来这里设置is_find=0
            // bong:丢帧超过15，代表没找到
            _share_data->is_find = 0; // lose target
            _share_data->cumsum_loseframe = 0;
        }
    }
    else // other normal status   之前没找到，现在找到了
    {
        if (_share_data->is_find) // 当前帧确确实实地找到了（包括装甲板和圆心R）
        {
            present.setToCenterVector(_share_data->center_R);
            if (!_last_status || _share_data->cumsum_loseframe) // lose target or lose frame exceed limits
            {
                present.setSpeed(former.speed);
                while (!_armor_frames.empty())
                    _armor_frames.pop(); // clear speed buffer queue 有跳变装甲板或者是之前有掉帧，清空历史速度队列
                _armor_frames.push(present);
            }
            else
            {
                _measureSpeed(present, former); // bong:只有连续找到时才这样计算速度
            }
            _voteDirection(present, former); // 只要这帧找到了，就与最近找到的一帧匹配计算转动方向
            if (!_last_status || _share_data->cumsum_loseframe >= 15)
            { //>=15在临界点，也就是上一帧是第15帧丢失时，这个判断条件是有用的
                _is_cut = 1;
            }
        }
        _share_data->cumsum_loseframe = 0;
    }
    _last_status = _share_data->is_find; // 保留上一帧的识别结果（当前帧放到下一次跑时也就是下一帧了）
}

void VideoProcessor::_measureSpeed(ArmorRect &present, ArmorRect &former)
{
    // input: the first and the last one
    int queue_length = _armor_frames.size();              // queue : 一种先进先出的标准库容器
    if (queue_length >= _share_data->armor_frames_window) // 这里的armor_frames_window被设定为1， 意思是保证速度队列中始终有一个元素， 应该是为了稳定性保证， 虽然不知到为什么不直接写1
    {
        _armor_frames.push(present);
        ArmorRect last = std::move(_armor_frames.front());
        _armor_frames.pop();
        double sp = _calculateSpeed(present, last);
        if (sp > 0)
            present.setSpeed(sp / (double)(_share_data->armor_frames_window)); // 计算角速度
        if (_is_cut)
        {
            // todo:装甲板的切换有个时间间隙，需不需要考虑这个，还是直接用上一个装甲板的速度赋值
            present.setSpeed(former.speed); // cut may cause big angle and no speed
        }
    }
    else
    {
        _armor_frames.push(present);
    }
}

double VideoProcessor::_calculateSpeed(ArmorRect &present, ArmorRect &former)
{
    // bong: 若返回-1，代表是异常值，或者切换了装甲板
    double cos_theta = present.to_center_vector.dot(former.to_center_vector) / (present.to_center_vector.getNorm() * former.to_center_vector.getNorm());
    // std::cout << "present.to_center_vector.getNorm() : " << present.to_center_vector.getNorm();
    // std::cout << " former.to_center_vector.getNorm() : " << former.to_center_vector.getNorm();
    double angle = fabs(acos(cos_theta) * 180 / PI);
    double measure_speed = -1;
    // 防止NaN的问题，以及随机的跳变    注 ：cos = -nan
    if (cos_theta >= -1) // 保证数据是能用的
    {
        if (angle < _max_abs_angle_diff)
        {
            RMvector vec1 = present.fan2center_vector;
            RMvector vec2 = former.fan2center_vector;
            double dot_product = vec1.dot(vec2) / (vec1.getNorm() * vec2.getNorm());
            dot_product = std::max(-1.0, std::min(1.0, dot_product));
            double fan_theta = acos(dot_product);
            // std::cout << "\nvec1.getNorm() : " << vec1.getNorm();
            // std::cout << " vec2.getNorm( : " << vec2.getNorm();
            // std::cout << " vec1.dot(vec2) : " << vec1.dot(vec2);
            // std::cout << " fan_theta : " << fan_theta;
            // std::cout << " cos : " << acos(cos_theta);
            // cout << "\n";
            measure_speed = (fan_theta + acos(cos_theta)) * 180 / PI;
        }
        else if (angle > _min_cut_abs_angle)
        {
            _is_cut = 1;
            if(_game_start == 0) _game_start = 1;
        }
    }
    return measure_speed;
}

void VideoProcessor::_voteDirection(ArmorRect &present, ArmorRect &former)
{
    //    if(_share_data->shun!=0){
    //        return;
    //    }
    int direction = _utils.judgeDirect(present, former);
    if (direction == 1)
        ++_positive_shun;
    else if (direction == 2)
        ++_negative_shun;
    if (_positive_shun + _negative_shun >= 20)
    {
        // int no_direction_num = 20 - positive_SHUN - negative_SHUN;
        if (_positive_shun > _negative_shun)
        {
            _share_data->shun = 1;
        }
        else
        {
            _share_data->shun = 2;
        }
        //        _share_data->shun = 2;

        // 每20帧就重新投票一次
            _positive_shun = 0;
            _negative_shun = 0;
    }
    //    std::cout<<"pos_num: "<<_positive_shun<<" neg_num: "<<_negative_shun<<endl<<endl;
}

VideoProcessor::VideoProcessor()
{
    _last_status = 0;
    _setParameters();
    _r_kf = RpKalman(1, 1, 0, 1e-3, 1e-4);
    _r_kf.init_kalman_filter(160);
}

void VideoProcessor::setShareData(ShareDataForProPred *share_data)
{
    _share_data = share_data;
}

void VideoProcessor::videoProcess(Mat &frame, Mat &mask, ArmorRect &present, ArmorRect &former, ArmorRect &Fancontours, ArmorRect &Former_fan)
{
    t1 = cv::getTickCount();   // 获取当前时间
    _initBeforeProcessFrame(); // 初始化
    std::cout << "t1 - t2 : " << (t2 - t1) / cv::getTickFrequency() * 1000 << std::endl;
    t2 = cv::getTickCount();
    _getArmorAndCenterR(frame, mask, present, former, Fancontours, Former_fan);
    double t3 = cv::getTickCount();
    _modeControl(present, former); // 处理掉帧
    double t4 = cv::getTickCount();
    cout << "1: " << (t2 - t1) / cv::getTickFrequency() * 1000 << " " << "2: " << (t3 - t2) / cv::getTickFrequency() * 1000 << " " << (t4 - t3) / cv::getTickFrequency() * 1000 << endl;
    //    std::cout<<"is_find_armor: "<<_share_data->is_find_armor<<" is_find_center: "<<_share_data->is_find_center<<std::endl;
    if (_share_data->is_find)
    {                             // 将当前帧赋值给前一帧
        former = present;         // 保留装甲版信息
        Former_fan = Fancontours; // 保留扇柄信息
        _rune_radius = _r_kf.correct_value(present.to_center_vector.getNorm());
        //    #ifdef showing
        //            putText(frame, "direction: " + std::to_string(_shun), Point(100, 60), FONT_HERSHEY_SIMPLEX, 1, Scalar(0, 255, 0), 2);
        //            circle(frame, _center_R.center, _rune_radius, Scalar(240, 240, 100), 2);
        //            cout<<"radius:"<<_rune_radius<<endl;
        //            putText(frame, "Speed: " + std::to_string(present.speed), Point(100, 100), FONT_HERSHEY_SIMPLEX, 1, Scalar(0, 255, 0), 2);
        //    #endif
    }
}

void VideoProcessor::setIsRed(bool is_red)
{
    _single_channel.is_red = is_red;
}

void VideoProcessor::reset()
{
    _positive_shun = 0;
    _negative_shun = 0;
    _share_data->is_loss = false;
    _share_data->cumsum_loseframe = 0;
    _last_status = 0;
    while (!_armor_frames.empty())
    {
        _armor_frames.pop();
    }
}