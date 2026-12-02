#include "function/function.hpp"

#include <fstream>
#include <filesystem>

cv::Vec<double, 3> function::returnRvec(
        const double &pitch,
        const double &yaw,
        const double &roll,
        const cv::Vec<double, 3> &car_pose) {
//    double cam_yaw = 0.;
    double imu_pitch = (car_pose[1] - 4096.) / (8192. / 360.) / 180. * M_PI;
    double imu_roll = (car_pose[2] - 4096.) / (8192. / 360.) / 180. * M_PI;

    cv::Mat rotation_matrixX = (cv::Mat_<double>(3, 3) <<
            1, 0, 0,
            0, std::cos(pitch), -std::sin(pitch),
            0, std::sin(pitch), std::cos(pitch)
    );

    cv::Mat rotation_matrixX_fix = (cv::Mat_<double>(3, 3) <<
            1, 0, 0,
            0, std::cos(imu_pitch), -std::sin(imu_pitch),
            0, std::sin(imu_pitch), std::cos(imu_pitch)
    );

    cv::Mat rotation_matrixY = (cv::Mat_<double>(3, 3) <<
            std::cos(yaw), 0, std::sin(yaw),
            0, 1, 0,
            -std::sin(yaw), 0, std::cos(yaw)
    );

//
//    cv::Mat rotation_matrixY_fix = (cv::Mat_<double>(3, 3) <<
//            std::cos(cam_yaw), 0, std::sin(cam_yaw),
//            0, 1, 0,
//            -std::sin(cam_yaw), 0, std::cos(cam_yaw)
//    );

    cv::Mat rotation_matrixZ = (cv::Mat_<double>(3, 3) <<
            std::cos(roll), -std::sin(roll), 0,
            std::sin(roll), std::cos(roll), 0,
            0, 0, 1
    );

    cv::Mat rotation_matrixZ_fix = (cv::Mat_<double>(3, 3) <<
            std::cos(imu_roll), -std::sin(imu_roll), 0,
            std::sin(imu_roll), std::cos(imu_roll), 0,
            0, 0, 1
    );

    cv::Mat rotation_matrix =
            rotation_matrixX_fix *
//            rotation_matrixY_fix *
            rotation_matrixZ_fix *
            rotation_matrixZ *
            rotation_matrixY *
            rotation_matrixX;

    cv::Vec<double, 3> _r_vec;

    cv::Rodrigues(rotation_matrix, _r_vec);

    return _r_vec;
}

uint64_t function::nanosecondsSinceEpoch() {
    return uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());
}


foxglove::Time function::getNowTimestamp() {
    auto now = function::nanosecondsSinceEpoch();
    return foxglove::Time(now / 1'000'000'000, now % 1'000'000'000);
}

double function::timestampMinus(
        const foxglove::Time &timestamp1,
        const foxglove::Time &timestamp2) {
    return (double)(((double)timestamp1.sec() - (double)timestamp2.sec()) * 1e3 +
                    ((double)timestamp1.nsec() - (double)timestamp2.nsec()) / 1e6);
}

std::string function::getFileContents(std::string_view path) {
    std::ifstream infile;
    infile.open(path.data(), std::ios::binary | std::ios::in);

    if (!infile) {
        throw std::runtime_error("Could not open file " + std::string(path));
    }

    infile.seekg(0, std::ios::end);
    int length = infile.tellg();
    infile.seekg(0, std::ios::beg);
    std::string result(length, '\0');
    infile.read(result.data(), length);
    infile.close();
    return result;
}

cv::Vec<double, 4> function::createQuaternionFromXYZTheta(cv::Vec<double, 4> &p) {
    return cv::Vec<double, 4>{
            std::sin(p[3] / 2) * p[0],
            std::sin(p[3] / 2) * p[1],
            std::sin(p[3] / 2) * p[2],
            std::cos(p[3] / 2)
    };
}

cv::Vec<double, 4> function::quaternionMultiplication(
        const cv::Vec<double, 4> &q1,
        const cv::Vec<double, 4> &q2) {
    return cv::Vec<double, 4>{
            q1[3] * q2[0] + q1[0] * q2[3] + q1[1] * q2[2] - q1[2] * q2[1],
            q1[3] * q2[1] - q1[0] * q2[2] + q1[1] * q2[3] + q1[2] * q2[0],
            q1[3] * q2[2] + q1[0] * q2[1] - q1[1] * q2[0] + q1[2] * q2[3],
            q1[3] * q2[3] - q1[0] * q2[0] - q1[1] * q2[1] - q1[2] * q2[2]
    };
}

cv::Vec<double, 4> function::createArmorQuaternion(const double &yaw) {
    cv::Vec<double, 4> q1_{1, 0, 0, 75. / 180. * M_PI};
    cv::Vec<double, 4> q2_{0, std::sin(q1_[3]), 1 * std::cos(q1_[3]), yaw};

    auto q1 = createQuaternionFromXYZTheta(q1_);
    auto q2 =createQuaternionFromXYZTheta(q2_);

    return quaternionMultiplication(q1, q2);
}

void function::tryToCreateAimFile(std::string &path) {
    std::filesystem::path file(path);

    if (!std::filesystem::exists(file)) {
        std::cout << "["<< file << "] does not exit, try to create" << std::endl;
        try {
            std::filesystem::create_directories(file.parent_path());
            std::ofstream outfile(file);
            outfile.close();
        } catch (std::exception &e) {
            std::cout << "create [" << file << "] failed: " << e.what() << std::endl;
        }
    }
}

std::string function::getLocalTime() {
    time_t now_time;
    time(&now_time);
    tm *p = localtime(&now_time);
    std::string now_time_str = std::to_string(p->tm_year + 1900) + "_" +
                               std::to_string(p->tm_mon + 1) + "_" +
                               std::to_string(p->tm_mday) + "_" +
                               std::to_string(p->tm_hour) + "_" +
                               std::to_string(p->tm_min) + "_" +
                               std::to_string(p->tm_sec);
    return now_time_str;
}

std::string function::getBagPath() {
    auto now_time_str = function::getLocalTime();
    return "../bag/" + now_time_str + "/" ;
}