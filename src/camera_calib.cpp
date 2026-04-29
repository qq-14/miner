//相机标定
#include <opencv2/opencv.hpp>
#include "camera_calib.hpp"
#include <fstream>

// 构造函数：使用初始化列表设置成员变量

/* board_w：棋盘格的内角点列数

board_h：棋盘格的内角点行数

square_size：棋盘格每个方格的边长

image_path：存放标定图像的文件夹路径

calib_path：标定结果文件的保存/读取路径
*/
CameraCalib::CameraCalib(int board_w, int board_h, float square_size,
                         const std::string& image_path, const std::string& calib_path)
    : board_w_(board_w), board_h_(board_h), square_size_(square_size),
      image_path_(image_path), calib_path_(calib_path),
      rep_err_(0.0), img_size_(0, 0) {}

      //加载标定结果
bool CameraCalib::loadCalibResult() {
    return true;
}

// 获取相机矩阵
cv::Mat CameraCalib::getCameraMatrix() const {
    return camera_matrix_;
}

// 获取畸变系数
cv::Mat CameraCalib::getDistCoeffs() const {
    return dist_coeffs_;
}

// 获取投影误差
double CameraCalib::getReprojectError() const {
    return rep_err_;
}

// 获取图像大小
cv::Size CameraCalib::getImgSize() const {
    return img_size_;
}