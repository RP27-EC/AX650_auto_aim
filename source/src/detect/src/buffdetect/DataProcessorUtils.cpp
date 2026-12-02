#include "buffdetect/DataProcessorUtils.h"
using namespace cv;
using namespace std;
using namespace Eigen;
   

void DataProcessorUtils::_wValue()//初始化频率值
{
    for (int i = 0; i < _w_candidate_num; i++)
    {
        double W = _base_w + i * _gap_w;
        _candidate_w_data[i].initArrayValue(W, _speed_max_num);
    }
}

void DataProcessorUtils::_setParameters(){//感觉像防报错
    /*很少会调的参数-begin*/
    /*很少会调的参数-end*/
}

float DataProcessorUtils::pnp_DataProcessorUtils(Mat Armor, ShareDataForProPred *_shared_data) {//初始化
    //pnp相关
    _armor_width = 200;//todo    毫米
    _armor_length = 200;
    _armor_outer_width = 165;
    _fan_width = 60; //符柄部分
    _fan_length = 340;//
    dis = 700;
    _objs.resize(5);//pnp有关点阵
    // _objs[0]=cv::Point3f(0,0,0);
    // _objs[1]=cv::Point3f(-_armor_length/2,_armor_width/2,0);
    // _objs[2]=cv::Point3f(_armor_length/2,_armor_width/2,0);
    // _objs[3]=cv::Point3f(_armor_length/2,-_armor_width/2,0);
    // _objs[4]=cv::Point3f(-_armor_length/2,-_armor_width/2,0);
    _objs[0] = cv::Point3f(_fan_width / 2, -_fan_length / 2, 0);
    _objs[1] = cv::Point3f(_fan_width / 2, _fan_length / 2, 0);
    _objs[2] = cv::Point3f(-_fan_width / 2, _fan_length / 2, 0);
    _objs[3] = cv::Point3f(-_fan_width / 2, -_fan_length / 2, 0);
    _objs[4] = cv::Point3f(0, 0, 0);
    // _objs[5] = cv::Point3f(,,0)
    // // _objs[9]=cv::Point3f(0,dis,0);
    cv::Mat distCoeffs = cv::Mat::zeros(4, 1, CV_64F);
    Point2f imgpoints[4];
    _shared_data->fan_rotate_rect.points(imgpoints);

    float off_x = _shared_data->_offset.first;
    float off_y = _shared_data->_offset.second;

    vector<Point2f> imgPoints;
    for (int i = 0; i < 4; i++) {
        imgpoints[i].x += off_x;
        imgpoints[i].y += off_y;
        imgPoints.push_back(imgpoints[i]);
    }
    vector<Point2f> _imgPoints(5);
    int max1 = find_maxline1(imgPoints, _shared_data);

    for (int x = 0; x < 4; x++) {
        _imgPoints[x] = imgPoints[(x + max1) % 4];//注意这是两个东西
    }
    _imgPoints[4] = _shared_data->fan_rotate_rect.center;
    _imgPoints[4].x += off_x;
    _imgPoints[4].y += off_y;
    solvePnP(_objs, _imgPoints, cameraMatrix, disCoeffs, rvec, tvec, false, SOLVEPNP_IPPE);
    for (int i = 1; i < tvec.rows; ++i) {
        distance2armor += tvec.at<double>(i) * tvec.at<double>(i);
    }
#ifdef showing
    circle(Armor, _imgPoints[0], 2, Scalar(255,255,155), 5, 8, 0);
    circle(Armor, _imgPoints[1], 2, Scalar(0,255,155), 5, 8, 0);
    circle(Armor, _imgPoints[2], 2, Scalar(255,0,155), 5, 8, 0);
    circle(Armor, _imgPoints[3], 2, Scalar(255,255,0), 5, 8, 0);
#endif
    // std::cout << "--------------------------------------tvec: "<<tvec <<std::endl;
    distance2armor = sqrt(distance2armor) / 1000;//todo    转米

    center_pitch = 1.0 * ANGLE_RANGE / 2;//4096
    center_yaw = 1.0 * ANGLE_RANGE / 2;  //这个值是没用的，只是为了初始化

    //重力模型
    _bullet_radius = 16.8 / 2 * 1e-3;//将毫米转换为米//子弹半径
    _bullet_quality = 3.2 * 1e-3;
    _C = 0.47;
    _p = 1.293;
    float _v = 24;
    float bullet_S = PI * _bullet_radius * _bullet_radius;//截面面积
    float k0 = _C * _p * bullet_S / 2 * (_v * _v);        //阻力Fd
    _init_k = k0 / _bullet_quality;
    // _horizontal_dis=6439*1e-3;

    double time = 2 * (_v - sqrt(_v * _v - k0 * distance2armor)) / k0;//解二次方程
    return time / 0.008 + 18;
    // return 40;                                              //加了上弹时间
}

float DataProcessorUtils::GetPreVecPNP(ShareDataForProPred *_shared_data, double x_offset, double y_offset){
    _armor_width = 200;//todo    毫米
    _armor_length = 200;
    _armor_outer_width = 165;
    _fan_width = 170; //符柄部分
    _fan_length = 340;//
    dis = 700;
    _objs.resize(5);//pnp有关点阵
    _objs[0] = cv::Point3f(_fan_width / 2, -_fan_length / 2, 0);
    _objs[1] = cv::Point3f(_fan_width / 2, _fan_length / 2, 0);
    _objs[2] = cv::Point3f(-_fan_width / 2, _fan_length / 2, 0);
    _objs[3] = cv::Point3f(-_fan_width / 2, -_fan_length / 2, 0);
    _objs[4] = cv::Point3f(0, 0, 0);
    cv::Mat distCoeffs = cv::Mat::zeros(4, 1, CV_64F);
    Point2f imgpoints[4];
    _shared_data->fan_rotate_rect.points(imgpoints);

    float off_x = _shared_data->_offset.first;
    float off_y = _shared_data->_offset.second;

    vector<Point2f> imgPoints;
    for (int i = 0; i < 4; i++) {
        imgpoints[i].x += off_x;
        imgpoints[i].y += off_y;
        imgPoints.push_back(imgpoints[i]);
    }
    vector<Point2f> _imgPoints(5);
    int max1 = find_maxline1(imgPoints, _shared_data);

    for (int x = 0; x < 4; x++) {
        _imgPoints[x] = imgPoints[(x + max1) % 4];//注意这是两个东西
    }
    _imgPoints[4] = _shared_data->fan_rotate_rect.center;
    _imgPoints[4].x += off_x + x_offset;
    _imgPoints[4].y += off_y + y_offset;
    solvePnP(_objs, _imgPoints, cameraMatrix, disCoeffs, rvec, tvec, false, SOLVEPNP_ITERATIVE);
    return 1;
}

float DataProcessorUtils::_median_filter(vector<float> &_list, float num) {
    int max_list_num = 5;
    if (_list.size() == max_list_num) {
        float _sum = 0;
        for (int x = 0; x < _list.size(); x++) {
            _sum += _list[x];
        }
        if (abs(num - _sum / max_list_num) > 3) num = _list[0];
        for (int x = 0; x < max_list_num; x++) {
            _list[x] = _list[x + 1];
        }
        _list[max_list_num - 1] = num;
    }
    if (_list.size() < max_list_num) {
        _list.push_back(num);
    }
    float sum = 0;
    for (int x = 0; x < _list.size(); x++) {
        sum += _list[x];
    }
    return sum / _list.size();
}

int DataProcessorUtils::find_maxline1(vector<cv::Point2f> &Fanpoints, ShareDataForProPred *_shared_data) {
    cv::Point2f center_R = _shared_data->center_R.center;
    sort(Fanpoints.begin(), Fanpoints.end(), [&center_R](auto &a, auto &b) { return hypot((a.x - center_R.x), (a.y - center_R.y)) > hypot((b.x - center_R.x), (b.y - center_R.y)); });
    if (abs(hypot((Fanpoints[1].x - Fanpoints[2].x), (Fanpoints[1].y - Fanpoints[2].y))) > abs(hypot((Fanpoints[1].x - Fanpoints[3].x), (Fanpoints[1].y - Fanpoints[3].y)))) {
        cv::Point2f change = Fanpoints[3];
        Fanpoints[3] = Fanpoints[2];
        Fanpoints[2] = change;
        // swap(Fanpoints[2],Fanpoints[3]);
    }
    if (hypot((Fanpoints[0].x - Fanpoints[1].x), (Fanpoints[0].y - Fanpoints[1].y)) > hypot((Fanpoints[1].x - Fanpoints[2].x), (Fanpoints[1].y - Fanpoints[2].y)))
        return 0;
    else
        return 1;
}

DataProcessorUtils::DataProcessorUtils(int speed_max_num) {//声明实例
    _candidate_w_data.resize(_w_candidate_num);            //resize一下
    _wValue();                                             //这个最后执行
    _setParameters();
    _speed_max_num = speed_max_num;              //传数据，初始化
    cameraMatrix = (Mat_<float>(3, 3) << J_SENSORS.config_["camera"]["cam"]["data"][0], J_SENSORS.config_["camera"]["cam"]["data"][1], J_SENSORS.config_["camera"]["cam"]["data"][2],//内参矩阵
            J_SENSORS.config_["camera"]["cam"]["data"][3], J_SENSORS.config_["camera"]["cam"]["data"][4], J_SENSORS.config_["camera"]["cam"]["data"][5],//内参矩阵
            J_SENSORS.config_["camera"]["cam"]["data"][6], J_SENSORS.config_["camera"]["cam"]["data"][7], J_SENSORS.config_["camera"]["cam"]["data"][8]);//内参矩阵
}
DataProcessorUtils::DataProcessorUtils() {}
double DataProcessorUtils::calculateW3(RMarray &arr) {
    double measure_w = 0;                        // 测出来正确的W   W：频率
    std::vector<double> result(_w_candidate_num);//候选嘉宾
    Mat arr_mat(arr.data, false);                //将arr设为Mat类型，false：浅拷贝
    static Mat sin_mat(_speed_max_num, 1, arr_mat.type()), cos_mat(_speed_max_num, 1, arr_mat.type());
    for (int i = 0; i < _w_candidate_num; i++) {
        cos_mat.data = (uchar *) _candidate_w_data[i].w_cos_data.data();
        sin_mat.data = (uchar *) _candidate_w_data[i].w_sin_data.data();
        double dot1 = arr_mat.dot(cos_mat);
        double dot2 = arr_mat.dot(sin_mat);
        result[i] = sqrt(dot1 * dot1 + dot2 * dot2);
    }
    // 找值最大的那个下标
    int max_idx = max_element(result.begin(), result.end()) - result.begin();
    measure_w = _base_w + max_idx * _gap_w;
    return measure_w;
}

void DataProcessorUtils::calculateBiasAndA(RMarray &arr, double measure_w, double &bias, double &A) {
    int points_num = arr.data.size();
    /*******生成正弦序列和余弦序列********/
    //使用静态变量，只初始化一次
    //因为arr的最大长度为_speed_max_num，+5只是为了更安全
    static Mat sin_data(1, _speed_max_num + 5, CV_64F);
    static Mat cos_data(1, _speed_max_num + 5, CV_64F);
    double *sin_iter = (double *) sin_data.data;
    double *cos_iter = (double *) cos_data.data;
    for (int i = 0; i < points_num; i++) {
        sin_iter[i] = sin(measure_w * i);
        cos_iter[i] = cos(measure_w * i);
    }
    Mat arr_mat(arr.data, false);

    arr_mat = arr_mat.t();
    Rect roi(0, 0, points_num, 1);
    double a = sin_data(roi).dot(arr_mat);
    double b = cos_data(roi).dot(arr_mat);
    bias = -atan2(b, a) / measure_w;
    A = sqrt(a * a + b * b) * 2.0 / points_num;
}

double DataProcessorUtils::newton(int idx, double frame_num, double A, double W, double B, double C)//牛顿积分法//求积分的，用来预估下一时刻的状态
{
    //牛顿积分法
    //原函数： (-TA/W * cos(TW * (idx + i - BIAS)) + TC*i)
    double res = C * frame_num;
    double offset = idx - B;
    res -= A / W * (cos(W * (offset + frame_num)) - cos(W * offset));
    return res;
}

void DataProcessorUtils::calAngle(float x, float y, float gimbal_yaw, float gimbal_pitch, float bullet_v, double &yaw, double &pitch)//最后一步
{ // 加旋转矩阵
    double fx = cameraMatrix.at<float>(0, 0);
    double fy = cameraMatrix.at<float>(1, 1);
    double cx = cameraMatrix.at<float>(0, 2);
    double cy = cameraMatrix.at<float>(1, 2);
    Point2f pnt;
    // no use
    if (disCoeffs.size().height > 0) {
        vector<cv::Point2f> in;
        vector<cv::Point2f> out;
        in.push_back(Point2f(x, y));
        //对像素点去畸变,返回图像坐标toRotationMatrix
        x = pnt.x;
        y = pnt.y;

    }//todo
    // 小孔成像得到角度
    double rx = (x - cx) / fx;//计算归一化图像坐标
    double ry = (cy - y) / fy;//pitch向上转时角度为正
#ifdef print

    cout << "rx:" << rx << " ry:" << ry << endl;
#endif
    yaw = atan(rx);
    pitch = atan(sqrt(ry * ry) / (1 + rx * rx));
    if (ry < 0) {
        pitch = -pitch;
    }
#ifdef print
    cout << "center_yaw:" << center_yaw << " center_pitch:" << center_pitch << endl;
    cout << "gimbal_yaw:" << gimbal_yaw << " gimbal_pitch:" << gimbal_pitch << endl;
#endif
    float diff_gimbal_yaw = (-gimbal_yaw + center_yaw) / ANGLE_RANGE * 2 * PI;//- car.yaw + center_yaw
    float diff_gimbal_pitch = (-gimbal_pitch + center_pitch) / ANGLE_RANGE * 2 * PI;
    AngleAxisf gimbal_yaw_r(diff_gimbal_yaw, Vector3f(0, 1, 0));//使用 AngleAxisf 和 Quaternionf 类构建旋转矩阵
    AngleAxisf gimbal_pitch_r(diff_gimbal_pitch, Vector3f(1, 0, 0));
    AngleAxisf target_yaw_r(yaw, Vector3f(0, 1, 0));
    AngleAxisf target_pitch_r(pitch, Vector3f(1, 0, 0));
    Quaternionf final_r = gimbal_yaw_r * gimbal_pitch_r * target_yaw_r * target_pitch_r;

    float absolute_yaw, absolute_pitch, absolute_roll;
    MatrixXf rot = final_r.toRotationMatrix();

    _getEulers(rot, absolute_yaw, absolute_pitch, absolute_roll);

    /*上面都是以x轴指向右，y轴指向下建模的*/

    pitch = -absolute_pitch / PI / 2 * ANGLE_RANGE + center_pitch;
    yaw = -absolute_yaw / PI / 2 * ANGLE_RANGE + center_yaw;
    // cout<<"center_pitch: "<<center_pitch<<" center_yaw:"<<center_yaw<<" gambal_pitch: "<<gimbal_pitch<<" gimbal_yaw: "<<gimbal_yaw<<" pitch: "<<pitch<<" yaw: "<<yaw<<endl;
    if (1) {
        if (fabs(gimbal_yaw - yaw) >= 30 / 360.0 * ANGLE_RANGE || fabs(gimbal_pitch - pitch) >= 30 / 360.0 * ANGLE_RANGE) {
#ifdef print
            cout << "yaw or pitch difference is too large" << endl;
            cout << "final_yaw:" << (yaw - gimbal_yaw) / ANGLE_RANGE * 360 << " final_pitch:" << (pitch - gimbal_pitch) / ANGLE_RANGE * 360 << endl;
#endif
            // #ifdef log
            //         struct tm *newtime;
            //         char tmpbuf[128];
            //         time_t test;
            //         time(&test);
            //         newtime=localtime(&test);
            //         strftime(tmpbuf, 128, "%c", newtime);
            //         f1<<tmpbuf<<endl;
            //         f1<<yaw<<" "<<gimbal_yaw<<endl;
            //         f1<<pitch<<" "<<gimbal_pitch<<endl;
            //         f1<<endl<<endl;
            // #endif
            yaw = gimbal_yaw;
            pitch = gimbal_pitch;
            center_yaw = gimbal_yaw;//避免yaw转过的角度太大，不方便欧拉角转换
#ifdef debug_assert
            exit(-1);
#endif
        }
    }
}

// template<typename T>
// double DataProcessorUtils::bulletModel(T &&x, cv::Vec<double, 3> &car_pose, double &shoot_speed) {
//     Eigen::Vector3d v = this->returnEigen(x);

//     // v[0] += (double) J_TRACK.config_["transform"]["x_offset"];
//     // v[1] += (double) J_TRACK.config_["transform"]["y_offset"];
//     // v[2] += (double) J_TRACK.config_["transform"]["z_offset"];

//     // double delta_yaw = (-car_pose[0] + this->world_yaw_) / (8192.0 / 360.0) / 180.0 * M_PI;
//     // double delta_pitch = (-car_pose[1] + this->world_pitch_) / (8192.0 / 360.0) / 180 * M_PI;
//     // double delta_roll = -(-car_pose[2] + this->world_roll_) / (8192.0 / 360.0) / 180.0 * M_PI;

//     Eigen::Vector3d w = this->transform_w2c(v, car_pose);
//     w[0] += (double) J_TRACK.config_["transform_c2g"]["x_offset"];
//     w[1] += (double) J_TRACK.config_["transform_c2g"]["y_offset"];
//     w[2] += (double) J_TRACK.config_["transform_c2g"]["z_offset"];
//     // std::cout << "w" << w << std::endl;


//     const double GRAVITY = (double) J_TRACK.config_["ballistic"]["gravity"];
//     const double mass_kg = (double) J_TRACK.config_["ballistic"]["mass"] / 1e3;
//     const double init_k = (double) J_TRACK.config_["ballistic"]["init_k"] * 17.0 / (mass_kg * 1e3); //17

//     double y = w[1] / 1000.;
//     double y_temp = y;
//     double y_actual, dy, t, angle;
//     double dis = std::sqrt(std::pow(w[0], 2) + std::pow(w[2], 2)) / 1000.;

//     for (int i = 0; i < 20; i++) {
//         angle = atan2(y_temp, dis);
//         auto vx = shoot_speed * std::cos(angle);
//         auto vy = shoot_speed * std::sin(angle);
//         t = ((std::exp(init_k * dis) - 1) / (init_k * vx));
//         //        y_actual = (shoot_speed * std::sin(angle) * t - GRAVITY * t * t / 2.);
//         y_actual = ((mass_kg * GRAVITY / init_k / vx) + vy / vx) * dis -
//                    std::pow(mass_kg, 2) * GRAVITY / std::pow(init_k, 2) * std::log(mass_kg * vx / (mass_kg * vx - init_k * dis));
//         //        y_actual = -(mass_kg / init_k) *
//         //                                std::log(std::sqrt(mass_kg * GRAVITY / (mass_kg * GRAVITY + init_k * std::pow(vy, 2))) /
//         //                                (std::cos(-1.0 / vx) *
//         //                                std::sqrt(mass_kg  * GRAVITY / init_k) *
//         //                                (std::exp(init_k * dis / mass_kg ) - 1.0)));
//         dy = y - y_actual;
//         y_temp = y_temp + dy;
//         if (std::fabs(dy) < 0.001) {
//             break;
//         }
//     }

//     this->delta_y_ = y_temp * 1000. - w[1];
//     // std::cout << "this->delta_y_" << this->delta_y_ << std::endl;
//     return t;
// }