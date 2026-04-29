#ifndef CAMERA_CALIB_H
#define CAMERA_CALIB_H

#include <opencv2/opencv.hpp>
#include <string>

// 相机标定类：加载离线标定结果，并提供访问接口
class CameraCalib {
public:
    // 构造函数：初始化标定板参数和文件路径
    // board_w, board_h : 棋盘格内角点数（列，行）
    // square_size      : 棋盘格边长（米）
    // image_path       : 标定图像存放路径
    // calib_path       : 标定结果文件路径（YAML/XML）
    CameraCalib(int board_w, int board_h, float square_size,
                const std::string& image_path, const std::string& calib_path);

    // 从文件加载标定结果（内参、畸变系数、重投影误差、图像尺寸）
    bool loadCalibResult();

    // 获取相机矩阵 3x3
    cv::Mat getCameraMatrix() const;
    // 获取畸变系数 (5x1 或 8x1)
    cv::Mat getDistCoeffs() const;
    // 获取标定平均重投影误差
    double getReprojectError() const;
    // 获取原始图像尺寸
    cv::Size getImgSize() const;

private:
    int board_w_, board_h_;
    float square_size_;
    std::string image_path_;
    std::string calib_path_;
    cv::Mat camera_matrix_;   // 相机内参
    cv::Mat dist_coeffs_;     // 畸变系数
    double rep_err_;          // 重投影误差
    cv::Size img_size_;       // 图像尺寸
};

#endif