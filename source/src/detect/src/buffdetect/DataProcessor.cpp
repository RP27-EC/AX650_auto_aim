#include "buffdetect/DataProcessor.h"
#ifdef PLOT_SHOW
extern double plot1_b;
extern double plot2_r;
#endif
using namespace cv;
using namespace std;
using namespace Eigen;
// extern double w;

void DataProcessor::_setParameters()
{ // 初始化
    double frame_interval = 0.008;
    _lda = J_BUFF.config_["buff"]["lda"];      // 0.9   6
    _w_lda = J_BUFF.config_["buff"]["_w_lda"]; // 180/PI   //156

    _best_a = (0.785 + 1.045) / 2 * frame_interval / PI * 180; //(0.785,1.045)
                                                               //    _best_a=0.785*frame_interval/PI*180;

    _best_w = (1.884 + 2) / 2 * frame_interval; //(1.884,2)
                                                //    _best_w=1.884*frame_interval;

    _best_c = (1.045 + 1.305) / 2 * frame_interval / PI * 180; //(1.045,1.305)
                                                               //    _best_c=1.305*frame_interval/PI*180;
    // 各个大fu参数和_best_params不会进行调参
    _TA = _best_a;
    _TW = _best_w;
    _TC = _best_c;
    _BIAS = 0;
    _best_params[0] = _best_a;
    _best_params[1] = _best_w;
    _best_params[2] = _best_c;
    _best_params[3] = 2.09 * frame_interval / PI * 180;
    /*很少会调的参数-begin*/
    _train_point_num = 160;
    //_big_frame_threshold基本不会调，放在这里只是因为与_train_point_num这些有一定的关系而已
    _big_frame_threshold = _train_point_num; // 与速度数组size作比较
    _use_foulier_th = 200;                   // 与速度数组size作比较
    //_cal_w_threshold基本不会调，放在这里只是因为与_use_foulier_th这些有一定的关系而已
    _cal_w_threshold = 200; // 与速度数组size作比较  //傅里叶中计算w的时机

    // 设置LM算法解算出来的参数的最大范围
    _middle_a = (0.785 + 1.045) / 2 * frame_interval / PI * 180;       //(0.785,1.045)
    _a_max_interval = (1.045 - 0.785) / 2 * frame_interval / PI * 180; // 官方的最大范围
    _a_max_interval *= 5;

    _middle_w = (1.884 + 2) / 2 * frame_interval;       //(1.884,2)
    _w_max_interval = (2 - 1.884) / 2 * frame_interval; // 官方的最大范围
    _w_max_interval *= 5;

    _middle_c = (1.045 + 1.305) / 2 * frame_interval / PI * 180;       //(1.045,1.305)
    _c_max_interval = (1.305 - 1.045) / 2 * frame_interval / PI * 180; // 官方的最大范围
    _c_max_interval *= 5;
    /*很少会调的参数-end*/
}

void DataProcessor::_meanOfSpeed(double sp) // 计算平均速度
{
    double len = _valid_speed_num;
    // std::cout << _valid_speed_num << "---------------------valid_speed" << std::endl;
    _mean_speed = ((len - 1) * _mean_speed + sp) / len; // 滑动平均法
    // _mean_speed = sp;
}

void DataProcessor::_predictLocation(ArmorRect &present, bool is_big)
{ // todo
    double theta;
    if (!is_big)
    {
        theta = (_share_data->cumsum_loseframe + shoot_comsum_frame) * 0.48 * PI / 180;
        cout << "mean_speed : " << _mean_speed << " _share_data->cumsum_loseframe : " << _share_data->cumsum_loseframe << std::endl;
    }
    else
    {
        double res = bigPredictAssist((shoot_comsum_frame + _share_data->cumsum_loseframe));
        theta = (res * PI / 180);
    }
    std::cout << "----------------------------------------------------------------------------------theta:" << theta << std::endl;
    theta *= 1.2;

    // theta=_angle_kf.correct_value(theta);
    // theta = 0;//测试静态偏置使用         !!!!!!!!!!!!!!!!!!!!!!!!!!一定要注释掉!!!!!!!!!!!!!!!!!!!!!!!!!!
    RMvector vec = present.to_center_vector;
    double pre_y_offset = pre_y - _share_data->fan_rotate_rect.center.y;
    vec.x *= 1.025;
    vec.y *= 1.025;
    if (_share_data->shun == 1)
        theta = -theta;
    double x_offset = vec.x * cos(theta) + vec.y * sin(theta);
    double y_offset = -vec.x * sin(theta) + vec.y * cos(theta);
    pre_x = _share_data->center_R.center.x - x_offset;
    pre_y = _share_data->center_R.center.y - y_offset;

    _utils.calAngle(pre_x, pre_y, gimbal_yaw, gimbal_pitch, bullet_v, pre_yaw, pre_pitch);

    pre_yaw -= (double)J_BUFF.config_["buff"]["bullet_yaw"];
    pre_pitch -= (double)J_BUFF.config_["buff"]["bullet_pitch"];
    pre_pitch -= (shoot_comsum_frame - 47) / 3;

    // std::cout << "pre_y_offset : " << pre_y_offset << std::endl;
    if (pre_y_offset < 0)
        pre_pitch += pre_y_offset / 43;
    else
        pre_pitch += pre_y_offset / 13;
    // std::cout << "pre_y_offset : " << pre_y_offset << ' ';

    // cout << "pre_pitch : " << pre_pitch << " pre_yaw : " << pre_yaw;

    // double pre_x_offset = pre_x - _share_data->fan_rotate_rect.center.x;
    // double pre_y_offset = pre_y - _share_data->fan_rotate_rect.center.y;

    // _utils.GetPreVecPNP(_share_data, pre_x_offset, pre_y_offset);

    // double tvec_x = _utils.tvec.at<double>(0) / 1000;
    // double tvec_y = _utils.tvec.at<double>(1) / 1000;
    // double tvec_z = _utils.tvec.at<double>(2) / 1000;

    // // std::cout << "tvec_x : " << tvec_x << " tvec_y : " << tvec_y << " tvec_z : " << tvec_z << '\n';

    // const double GRAVITY = (double) J_TRACK.config_["ballistic"]["gravity"];
    // const double mass_kg = (double) J_TRACK.config_["ballistic"]["mass"] / 1e3;
    // const double init_k = (double) J_TRACK.config_["ballistic"]["init_k"] * 17.0 / (mass_kg * 1e3);

    // double y = tvec_y;
    // double y_temp = y;
    // double y_actual, dy, t, angle;
    // double dis = std::sqrt(std::pow(tvec_x, 2) + std::pow(tvec_z, 2));

    // for (int i = 0; i < 20; i++) {
    //     angle = atan2(y_temp, dis);
    //     // cout << "y_temp : " << y_temp << '\n';
    //     // cout << "angle : " << angle << '\n';
    //     auto vx = bullet_v * std::cos(angle);
    //     auto vy = bullet_v * std::sin(angle);
    //     t = ((std::exp(init_k * dis) - 1) / (init_k * vx));
    //     //        y_actual = (shoot_speed * std::sin(angle) * t - GRAVITY * t * t / 2.);
    //     y_actual = ((mass_kg * GRAVITY / init_k / vx) + vy / vx) * dis -
    //                std::pow(mass_kg, 2) * GRAVITY / std::pow(init_k, 2) * std::log(mass_kg * vx / (mass_kg * vx - init_k * dis));
    //     ;
    //     dy = y - y_actual;
    //     y_temp = y_temp + dy;
    //     // std::cout << "dy: " << y_actual << std::endl;
    //     if (std::fabs(dy) < 0.001) {
    //         break;
    //     }
    // }

    // double y_tmp = y_temp - tvec_y;

    // double bullet_drop_angle = atan2(y_tmp, tvec_z);// 子弹下坠角度

    // cout << "bullet_y : " << bullet_drop_angle * 4096 / M_PI << '\n';

    // // 修正 pre_pitch
    // pre_pitch -= bullet_drop_angle * 4096 / M_PI;

    // //    pre_yaw=_yaw_kf.correct_value(pre_yaw);
    // //    pre_pitch=_pitch_kf.correct_value(pre_pitch);
    // cout << "pre_pitch_after : " << pre_pitch << " pre_yaw_after : " << pre_yaw;
}

void DataProcessor::_getLocation(ArmorRect &present)
{
    RMvector vec = present.to_center_vector;
    double theta = 0;
    pre_x = _share_data->center_R.center.x - (vec.x * cos(theta) + vec.y * sin(theta));
    pre_y = _share_data->center_R.center.y - (-vec.x * sin(theta) + vec.y * cos(theta));
    _utils.calAngle(pre_x, pre_y, gimbal_yaw, gimbal_pitch, bullet_v, pre_yaw, pre_pitch);
    return;
}

void DataProcessor::fitCenter(ArmorRect &present)
{
    pre_x = _share_data->center_R.center.x;
    pre_y = _share_data->center_R.center.y;
    _utils.calAngle(pre_x, pre_y, gimbal_yaw, gimbal_pitch, bullet_v, pre_yaw, pre_pitch);
    std::cout << "pitch : " << pre_pitch << " yaw : " << pre_yaw << std::endl;
    return;
}

/**
 * @param frame_num 需要预测的帧数
 * @return 转角
 */
double DataProcessor::bigPredictAssist(double frame_num)
{
    static int offset = 0;
    int idx;
    if (1)
    { // 使用LM算法
        _bigRuneParamsPredictLM();
        idx = _train_point_num;
    }
    else
    {
        if (_valid_speed_num % 20 == 0)
        {
            // todo:每10帧更新一次参数(计算量应该会很大),且前面更新时计算的点积又会重新计算，是不是可以优化是可以优化
            _bigRuneParamsPredictFoulier();
            offset = 0;
        }
        else if (_rune_measure_speed.size() == _speed_max_num)
        {
            offset++;
        }
        idx = _rune_measure_speed.size() + offset; // 对这个区间的角速度进行积分得到转角
    }
    double sum = _utils.newton(idx, frame_num, _TA, _TW, _BIAS, _TC);

#ifdef print
    std::cout << "pre_angle: " << sum << std::endl;
    std::cout << "TW: " << _TW << std::endl;
    std::cout << "BIAS: " << _BIAS << std::endl;
    std::cout << "meanSpeed:. " << _mean_speed << std::endl;
    std::cout << "A: " << _TA << std::endl;
    std::cout << "C: " << _TC << std::endl;
#endif
    return sum;
}

void DataProcessor::_bigRuneParamsPredictLM()
{
    static int is_init = 0;

    // 记得用卡尔曼平滑参数
    static RMarray arr;
    arr.copyDeque(_rune_measure_speed, _speed_max_num);
    int points_num = arr.size();
    VectorXd x(4);
    x << _TA, _TW, -_TW * _BIAS, _TC;
    // x << _TA, _TW, 0, _TC;//角度，角速度，偏差，周期
    if (_TW > 1e-4)
    { // 防止除数过小导致异常
        x(2) = -_BIAS * _TW;
    }

    int ind = points_num - _train_point_num;
    _lm_fun.setup(4, ind, _train_point_num, arr.data.data(), _lda, _best_params, _w_lda);

    _lm->minimize(x); // 执行LM算法，核心

    // 对LM参数拟合结果范围进行限制
    if (fabs(x(0) - _middle_a) <= _a_max_interval &&
        fabs(x(1) - _middle_w) <= _w_max_interval &&
        fabs(x(3) - _middle_c) <= _c_max_interval)
    {
        _TA = x(0);
        _TW = x(1);
        if (_TW > 1e-4)
        { // 防止除数过小导致异常
            _BIAS = -x(2) / _TW;
        }
        _TC = x(3);
    }
    else
    {
        cout << "LM fit too bad\n";

        //  cout<<Map<RowVector4d>(x.data())<<"\n\n\n";
        // #ifdef log
        //         struct tm *newtime;
        //         char tmpbuf[128];
        //         time_t test;
        //         time(&test);
        //         newtime=localtime(&test);
        //         strftime(tmpbuf, 128, "%c", newtime);
        //         lm_f<<tmpbuf<<endl;
        //         lm_f<<Map<RowVector4d>(x.data())<<endl<<endl<<endl;
        // #endif

#ifdef debug_assert
        exit(-1);
#endif
    }
    _TA = _A_kf.correct_value(_TA); // 修正
    _TW = _W_kf.correct_value(_TW);
    _TC = _C_kf.correct_value(_TC);

    // plot1_b = _TW;//todo

    // _COUNT++;
    // _TOTAL_TA += _TA;
    // _TOTAL_TW += _TW;
    // _TOTAL_TC += _TC;
    cout << "W: " << _TW << " A: " << _TA << " C: " << _TC << endl;
    //    cout<<"AW: "<<_TOTAL_TW/_COUNT<<" AA: "<<_TOTAL_TA/_COUNT<<" AC: "<<_TOTAL_TC/_COUNT<<endl;
    if (0)
    {
        _TA = _TOTAL_TA / _COUNT;
        _TW = _TOTAL_TW / _COUNT;
        _TC = _TOTAL_TC / _COUNT;
    }
    is_init++;
}

void DataProcessor::_bigRuneParamsPredictFoulier()
{
    static RMarray arr;
    arr.copyDeque(_rune_measure_speed, _speed_max_num);
    int points_num = arr.size();
    _TC = _C_kf.correct_value(_mean_speed);
    /********数据预处理*******/
    for (int i = 0; i < points_num; i++) // todo: it can be do before
        arr[i] -= _TC;
    /********计算频率*******/
    /********计算时延*******/
    /********计算幅度*******/
    if (_rune_measure_speed.size() < _cal_w_threshold)
    {
        //        TW = wkf.correct_value(1.884 * TC/ (1.305 * 180 / PI));
    }
    else
    {
        // 超过200帧才更新w
        double measure_w = _utils.calculateW3(arr);
        _TW = _W_kf.correct_value(measure_w);
    }

    //        2021年的计算方式
    //        double AA = calculateA(arr, _TW);
    //        _TA = _A_kf.correct_value(AA);
    //        int max_idx = calculateBias(arr, _TW);
    //        _BIAS = max_idx;
    //        2022年的计算方式
    double max_bias, AA;
    _utils.calculateBiasAndA(arr, _TW, max_bias, AA);
    _TA = _A_kf.correct_value(AA);
    _BIAS = max_bias;
}

DataProcessor::DataProcessor()
{
#ifdef log
    char path[20] = "buff";
    if (access(path, F_OK))
    {
        mkdir(path, S_IRWXU | S_IRWXG | S_IROTH | S_IXOTH);
    }
    struct tm *newtime;
    char tmpbuf[128], tmpbuf2[128];
    time_t test;
    time(&test);
    newtime = localtime(&test);
    strftime(tmpbuf, 128, "%c", newtime);
    sprintf(tmpbuf2, "%s/lm_%s.txt", path, tmpbuf);
    // lm_f.open(tmpbuf2,ios::out);
    sprintf(tmpbuf2, "%s/f8_%s.txt", path, tmpbuf);
    f8.open(tmpbuf2, ios::out); // 原始速度
#endif
#ifdef speed_from_file
    speed_f_f.open("debug_file/tmp16.txt", ios::in);
#endif
    _setParameters();
    _utils = DataProcessorUtils(_speed_max_num); // 必须要这样实例化对象
    /*卡尔曼初始化设置-begin*/
    _speed_kf = RpKalman(2, 1, 0, 1e-6, 1e-4);
    _speed_kf.init_kalman_filter((Mat_<float>(2, 1) << _TC, 0.1), (Mat_<float>(2, 2) << 1, 1, 0, 1));
    _speed_kf._KF.measurementMatrix = (Mat_<float>(1, 2) << 1, 0);

    _C_kf = RpKalman(1, 1, 0, 1e-3, 1e-4);
    _C_kf.init_kalman_filter(_TC);

    _W_kf = RpKalman(1, 1, 0, 1e-4, 1e-4);
    _W_kf.init_kalman_filter(_TW);

    _A_kf = RpKalman(1, 1, 0, 1e-3, 1e-4);
    _A_kf.init_kalman_filter(_TA);

    _CX_kf = RpKalman(1, 1, 0, 1e-3, 1e-4);
    _CX_kf.init_kalman_filter(480);

    _CY_kf = RpKalman(1, 1, 0, 1e-3, 1e-4);
    _CY_kf.init_kalman_filter(512);

    _angle_kf = RpKalman(2, 1, 0, 1e-3, 1e-4);
    _angle_kf.init_kalman_filter((Mat_<float>(2, 1) << 1, 0.1), (Mat_<float>(2, 2) << 1, 1, 0, 1));
    _angle_kf._KF.measurementMatrix = (Mat_<float>(1, 2) << 1, 0);

    _yaw_kf = RpKalman(2, 1, 0, 1e-5, 1e-4);
    _yaw_kf.init_kalman_filter((Mat_<float>(2, 1) << 4096, 1), (Mat_<float>(2, 2) << 1, 1, 0, 1));
    _yaw_kf._KF.measurementMatrix = (Mat_<float>(1, 2) << 1, 0);

    _pitch_kf = RpKalman(2, 1, 0, 1e-5, 1e-4);
    _pitch_kf.init_kalman_filter((Mat_<float>(2, 1) << 4096, 1), (Mat_<float>(2, 2) << 1, 1, 0, 1));
    _pitch_kf._KF.measurementMatrix = (Mat_<float>(1, 2) << 1, 0);
    /*卡尔曼初始化设置-end*/
    _lm = new LevenbergMarquardt<LMFunctor, double>(_lm_fun);
    bullet_v = 30;
}

void DataProcessor::setShareData(ShareDataForProPred *share_data)
{
    _share_data = share_data;
}

void DataProcessor::runePrediction(ArmorRect &present, Mat &frame)
{
    is_predict = 0;
    if (anti_buff)
    {
        if (_first_disturb && _utils.init_world)
        {
            if (_share_data->is_find_armor && _share_data->is_find_center)
            {
                Point2f r_center = _share_data->center_R.center;
                float diff_x = present.center.x - r_center.x;
                float diff_y = present.center.y - r_center.y;
                float rune_radius = sqrt(diff_x * diff_x + diff_y * diff_y);
                _disturb_point.x = r_center.x;
                _disturb_point.y = r_center.y + rune_radius;
                _utils.calAngle(_disturb_point.x, _disturb_point.y, gimbal_yaw, gimbal_pitch, bullet_v, pre_yaw, pre_pitch);
                _first_disturb = 0;
            }
        }
#ifdef showing
        circle(frame, _disturb_point, 6, Scalar(0, 255, 0), -1);
#endif
        is_predict = !_first_disturb;
        return;
    }

    if (!_share_data->is_find)
    { // 掉帧超15则重置预测参数,认为是没有找到
        _valid_speed_num = 0;
        _mean_speed = 1.0 * 60 / 125;
        _first_frame = 0;
        _TA = _best_a;
        _TC = _best_c;
        _TW = _best_w;
        _COUNT = 0;
        _BIAS = 0;
        while (!_rune_measure_speed.empty())
        {
            _rune_measure_speed.pop_front();
        }
        _first_disturb = 1;
        cout << " Bad observations!!! " << endl;

        return;
    }

    //  当能连续识别armor_frames_window+1帧时才开始预测（这样才能计算速度）
    //  cout<<"first_frame: "<<_first_frame<<std::endl;
    if (_first_frame <= _share_data->armor_frames_window)
    {
        if (_share_data->is_find_armor && _share_data->is_find_center)
        {
            _first_frame++;
        }
        else
        {
            _first_frame = 0;
        }
        if (_first_frame <= _share_data->armor_frames_window)
        {
            return;
        }
    }
    // 下面两个条件都不成立的话则不预测位置
    if (!_share_data->is_find_armor && !_share_data->is_find_center)
        return; // 只要找到一个就做预测
#ifdef speed_from_file
    speed_f_f >> present.speed;
#endif
#ifdef log
    f8 << present.speed << endl;
#endif
    // static CShareMemory csm("txh", 128);
    // static CShareMemory csm2("txh2", 128);
    // csm.Data2Memory(present.center.x);
    // csm2.Data2Memory(speed);

    // cout<<"speed: "<<present.speed<<endl;
    shoot_comsum_frame = _utils._median_filter(_list_frame, _utils.pnp_DataProcessorUtils(frame, _share_data));
    cout << "-----------------shut " << shoot_comsum_frame << "-------------------num " << _utils.pnp_DataProcessorUtils(frame, _share_data) << endl;
    double speed = present.speed;
    ++_valid_speed_num;  // todo：没有最大值吗
    _meanOfSpeed(speed); // 速度平滑
    // speed = _speed_kf.correct_value(speed);//卡尔曼滤波矫正
    present.speed = speed;
    // center smooth
    //  present.center.x = _CX_kf.correct_value(present.center.x);
    //  present.center.y = _CY_kf.correct_value(present.center.y);

    if (is_big)
    {
        _rune_measure_speed.push_back(speed); // silding window
        if ((int)_rune_measure_speed.size() > _speed_max_num)
        {
            _rune_measure_speed.pop_front();
        }
    }

    if (!_share_data->shun)
    {
        _getLocation(present);
        return; // 起码要20帧后才开始预测
    }

    is_predict = 1;

    if (!is_big)
    {
        _predictLocation(present, false);
    }
    else
    { // 大符预测
        // std::cout << "_big_frame_threshold : " << _rune_measure_speed.size() << std::endl;
        // 预测部分
        if (_rune_measure_speed.size() < _big_frame_threshold)
        { // 为了预测不跳变   _big_frame_threshold=train_points_num
            _predictLocation(present, false);
        }
        else
        { // bong:检测帧数过少时不进行这个方案
            _predictLocation(present, true);
        }
    }
    circle(frame, Point(pre_x, pre_y), 5, Scalar(255, 255, 255), -1);
#ifdef showing
    namedWindow("---", cv::WINDOW_NORMAL);
    imshow("---", frame);
    waitKey(1);
#endif
}

void DataProcessor::reset()
{
    _valid_speed_num = 0;
    _mean_speed = 1.0 * 60 / 125;
    _first_frame = 0;
    _TA = _best_a;
    _TC = _best_c;
    _TW = _best_w;
    _TOTAL_TA = 0;
    _TOTAL_TC = 0;
    _TOTAL_TW = 0;
    _COUNT = 0;
    _BIAS = 0;
    while (!_rune_measure_speed.empty())
    {
        _rune_measure_speed.pop_front();
    }
    _first_disturb = 1;
    _utils.reset();
}

DataProcessor::~DataProcessor()
{
    if (_lm != nullptr)
    {
        delete _lm;
    }
}
