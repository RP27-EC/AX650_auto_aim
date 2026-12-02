#ifndef PROCESSORRELATIVESTRUCT_H
#define PROCESSORRELATIVESTRUCT_H

#include<opencv2/opencv.hpp>
#include<vector>
extern int SCREEN_MAX_X,SCREEN_MAX_Y;

struct RuneRoi
{
    cv::Point center;
    int width;
    int height;
    cv::Point Anchor;
    double scale = 2.5;//2.5
    void getAnchor();
    RuneRoi();
    RuneRoi(double radius, cv::RotatedRect& center_R);
};

#endif // PROCESSORRELATIVESTRUCT_H
