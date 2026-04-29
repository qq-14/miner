//矿物检测类的声明
#ifndef MINE_DETECTOR_H
#define MINE_DETECTOR_H

#include "object3d.hpp"
#include <opencv2/opencv.hpp>
#include <vector>

// 矿物检测类：负责预处理、PnP解算获得矿物3D位姿
class MineDetector {
public:
    // 构造函数：K 是相机内参矩阵（3x3），D 是畸变系数向量（通常 4 或 5 个元素），mine_size 是矿物的实际物理宽度
    MineDetector(cv::Mat K, cv::Mat D, float mine_size);

    // 预处理：HSV颜色空间提取红色/蓝色区域，返回二值掩膜
    cv::Mat preprocess(const cv::Mat& img);
    // 检测主函数：返回包含3D位置、距离等信息的Object3D
    Object3D detect(const cv::Mat& img);
    // 绘制检测结果：轮廓、中心点、文字标签   参数 mine 是检测结果，contour 是矿物的轮廓点集。
    void draw(cv::Mat& img, const Object3D& mine, const std::vector<cv::Point>& contour);

private:
    cv::Mat K_;          // 相机内参
    cv::Mat D_;          // 畸变系数
    float mine_size_;    // 矿物宽度（米），用于构建3D模型点
};

#endif