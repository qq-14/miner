#ifndef DEPOSIT_DETECTOR_H
#define DEPOSIT_DETECTOR_H

#include "common.hpp"
#include <opencv2/opencv.hpp>

// 兑矿目标检测类：黄色兑矿区域检测、放置状态判断、绘制
class DepositDetector {
public:
    DepositDetector(cv::Mat K, cv::Mat D, float deposit_size);

    // 预处理：提取黄色区域（HSV范围：20~40，S>100，V>100）
    cv::Mat preprocess(const cv::Mat& img);
    // 检测兑矿区域，返回Object3D（包含中心、角度，但不计算3D位置，因为兑矿是地面区域）
    Object3D detect(const cv::Mat& img);
    // 判断兑矿目标是否已放置（根据位置、面积、角度等条件）
    bool isPlaced(const cv::Mat& img, const cv::Point2f& center);
    // 绘制兑矿区域框和状态文字
    void draw(cv::Mat& img, const Object3D& deposit, bool placed);

private:
    cv::Mat K_;
    cv::Mat D_;
    float deposit_size_;   // 兑矿区域实际宽度（米）
};

#endif