//矿物检测

#include "mine_detector.hpp"
#include <algorithm> // max_element  在一个区间 [first, last) 中，返回指向最大元素的迭代器
#include <iostream>
#include <cmath> //数学函数库

using namespace cv;

// 构造函数
MineDetector::MineDetector(Mat K, Mat D, float mine_size) {
    K_ = K;
    D_ = D;
    mine_size_ = mine_size;
}

// 预处理：合并红色和蓝色矿物区域
Mat MineDetector::preprocess(const Mat& img) {

    /*
    hsv 存放转换后的 HSV 图像，其余存放不同颜色范围的掩膜。
    注：因色调是环状的，分两段，所以定义两个红色的言掩膜 mask_red1 和 mask_red2，最后合并成 mask_red。
    mask_combined是合并红和蓝后的掩膜
    */
    Mat hsv, mask_blue, mask_red1, mask_red2, mask_red, mask_combined;
    
    // 转换到 HSV 颜色空间
    cvtColor(img, hsv, COLOR_BGR2HSV);

    // 蓝色范围
    inRange(hsv, Scalar(100, 80, 50), Scalar(130, 255, 200), mask_blue);

    // 红色范围
    inRange(hsv, Scalar(0, 100, 100), Scalar(10, 255, 255), mask_red1);
    inRange(hsv, Scalar(160, 100, 100), Scalar(180, 255, 255), mask_red2);
    mask_red = mask_red1 | mask_red2;

    // 合并蓝色和红色掩膜（按位或运算）
    mask_combined = mask_blue | mask_red;

    // 形态学处理，消除噪点、连接断裂区域
    Mat kernel = getStructuringElement(MORPH_RECT, Size(7, 7));
    morphologyEx(mask_combined, mask_combined, MORPH_CLOSE, kernel);
    morphologyEx(mask_combined, mask_combined, MORPH_OPEN, kernel);

    return mask_combined;
}

// 检测矿物 ：提取最大轮廓 -> 获取最小外接矩形角点 -> PnP解算3D位姿
Object3D MineDetector::detect(const Mat& img) {
    Object3D res;   //默认初始化为 false
    Mat mask = preprocess(img);  // 调用预处理，获得二值掩膜

    std::vector<std::vector<Point>> contours;  //用于存放找到的所有轮廓
    // RETR_EXTERNAL：只提取最外层轮廓，忽略内部孔洞    CHAIN_APPROX_SIMPLE：压缩水平、垂直和对角线段，仅保留端点
    findContours(mask, contours, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE);

    if (contours.empty()) return res;

    // 取最大轮廓（矿物主体）
    //max_element 返回的是迭代器（指向最大元素的指针）
    auto max_contour = *std::max_element(contours.begin(), contours.end(),
        [](const auto& a, const auto& b)   
        {   
            //lambda匿名函数,比较两个轮廓的面积大小
            return contourArea(a) < contourArea(b); //OpenCV中的contourArea 函数计算轮廓的面积
        });

    // 提取最小外接矩形的4个角点（2D图像点）
    RotatedRect r = minAreaRect(max_contour);
    std::vector<Point2f> pts_2d(4);
    r.points(pts_2d.data());  //data() 返回一个指向这 4 个连续 Point2f 对象的指针

    // 定义矿物的3D模型点（以矿物中心为原点）
    float half_w = mine_size_ / 2.0f;
    float half_h = 0.0895f / 2.0f; 
    std::vector<Point3f> pts_3d = {
        Point3f(-half_w, -half_h, 0), // 左上
        Point3f( half_w, -half_h, 0), // 右上
        Point3f( half_w,  half_h, 0), // 右下
        Point3f(-half_w,  half_h, 0)  // 左下
    };

    // PnP 解算位姿（已知3D-2D对应点，求相机外参（旋转向量rvec，平移向量tvec）
    Mat rvec, tvec;
    bool pnp_ok = solvePnP(pts_3d, pts_2d, K_, D_, rvec, tvec, false, SOLVEPNP_IPPE);

    if (!pnp_ok) {
        res.valid = false;
        return res;
    }

    // 提取3D坐标
    res.pos_3d = Point3f(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));

    // 计算距离（毫米）
    double distance_m = sqrt(
        pow(tvec.at<double>(0), 2) +
        pow(tvec.at<double>(1), 2) +
        pow(tvec.at<double>(2), 2)
    );
    res.distance_mm = distance_m * 1000.0f;

    //提取旋转信息（yaw, pitch, roll）
    Mat R;
    Rodrigues(rvec, R);  // 旋转向量 -> 旋转矩阵

    // 从旋转矩阵中提取欧拉角（按 ZYX 顺序：yaw, pitch, roll）
    // 坐标系为 X右, Y下, Z前（OpenCV相机坐标系）
    double sy = sqrt(R.at<double>(0,0) * R.at<double>(0,0) + R.at<double>(1,0) * R.at<double>(1,0));
    bool singular = sy < 1e-6;

    double yaw, pitch, roll;
    if (!singular) {
        yaw   = atan2(R.at<double>(1,0), R.at<double>(0,0));
        pitch = atan2(-R.at<double>(2,0), sy);
        roll  = atan2(R.at<double>(2,1), R.at<double>(2,2));
    } else {
        yaw   = atan2(-R.at<double>(1,2), R.at<double>(1,1));
        pitch = atan2(-R.at<double>(2,0), sy);
        roll  = 0;
    }

    // 弧度转角度
    res.yaw   = yaw   * 180.0 / CV_PI;
    res.pitch = pitch * 180.0 / CV_PI;
    res.roll  = roll  * 180.0 / CV_PI;

    // 填充其他信息
    res.valid = true;
    res.center = r.center;
    res.angle = r.angle;

    return res;
}
    
// 绘制函数，显示 yaw/pitch/roll 角度，绿色轮廓、红色中心点、文字标签
void MineDetector::draw(Mat& img, const Object3D& mine, const std::vector<Point>& contour) {
    if (!mine.valid) return;

    // 绘制矿物轮廓和最小外接矩形
    if (!contour.empty()) {
        std::vector<std::vector<Point>> contours{contour};
        drawContours(img, contours, -1, Scalar(0, 255, 0), 2);

        RotatedRect rect = minAreaRect(contour);
        Point2f pts[4];
        rect.points(pts);
        for (int i = 0; i < 4; ++i) {
            line(img, pts[i], pts[(i + 1) % 4], Scalar(0, 255, 0), 2);
        }
    }

    // 绘制红色中心点
    rectangle(img, mine.center - Point2f(5, 5), mine.center + Point2f(5, 5), Scalar(0, 0, 255), -1);
    circle(img, mine.center, 5, Scalar(0, 0, 255), -1);

    // 准备显示的文字
    std::stringstream ss;
    ss << "mine";
    putText(img, ss.str(), mine.center + Point2f(0, 20),
            FONT_HERSHEY_SIMPLEX, 0.6, Scalar(0, 255, 0), 2);

    // 显示 yaw, pitch, roll (单位: 度)
    std::stringstream angle_ss;
    angle_ss.precision(2);
    angle_ss << std::fixed << "yaw:" << mine.yaw << "   pitch:" << mine.pitch << "   roll:" << mine.roll;
    putText(img, angle_ss.str(), mine.center + Point2f(0, 40),
            FONT_HERSHEY_SIMPLEX, 0.5, Scalar(255, 255, 0), 2);
}