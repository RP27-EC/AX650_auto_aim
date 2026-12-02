#ifndef __INLINE_FUNCTION_HPP__
#define __INLINE_FUNCTION_HPP__


#include <opencv2/opencv.hpp>

#include "Time_generated.h"

namespace function {
    cv::Vec<double, 3>  returnRvec(
            const double &pitch,
            const double &yaw,
            const double &roll,
            const cv::Vec<double, 3> &car_pose);

    uint64_t nanosecondsSinceEpoch();

    foxglove::Time getNowTimestamp();

    double timestampMinus(
            const foxglove::Time &timestamp1,
            const foxglove::Time &timestamp2);

    std::string getFileContents(std::string_view path);

    cv::Vec<double, 4> createQuaternionFromXYZTheta(cv::Vec<double, 4> &p);

    cv::Vec<double, 4> quaternionMultiplication(
            const cv::Vec<double, 4> &q1,
            const cv::Vec<double, 4> &q2);

    cv::Vec<double, 4> createArmorQuaternion(const double &yaw);

    void tryToCreateAimFile(std::string &path);

    std::string getLocalTime();

    std::string getBagPath();
}

#endif