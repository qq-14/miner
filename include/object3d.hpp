//物体数据结构




#ifndef OBJECT3D_H
#define OBJECT3D_H

#include <opencv2/opencv.hpp>

// 通用3D物体结构体，用于存储检测到的矿物或兑矿目标的位姿信息
struct Object3D {
    bool valid = false;          // 检测是否有效

    cv::Point2f center;          // 矿物在原始图像上的中心坐标

    cv::Point3f pos_3d;          // 表示矿物在相机坐标系中的三维坐标

    float distance_mm = 0.0f;    // 表示物体到相机光心的直线距离

    float angle = 0.0f;          // 表示目标在图像平面内的旋转角度

    double yaw = 0.0;            // 偏航角 (绕Z轴)

    double pitch = 0.0;          // 俯仰角 (绕Y轴)

    double roll = 0.0;           // 滚转角 (绕X轴）
};

#endif