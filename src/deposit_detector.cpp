//兑矿区域检测

#include "deposit_detector.hpp"

DepositDetector::DepositDetector(cv::Mat K, cv::Mat D, float deposit_size) {
    K_ = K;
    D_ = D;
    deposit_size_ = deposit_size;
}

cv::Mat DepositDetector::preprocess(const cv::Mat& img) {
    cv::Mat hsv,mask_red, mask_red1, mask_red2, mask_blue, mask_combined;
    cv::cvtColor(img, hsv, cv::COLOR_BGR2HSV);
    
    // 红蓝兑矿区域的HSV范围（可根据实际灯光微调）
    inRange(hsv, cv::Scalar(0, 100, 100), cv::Scalar(10, 255, 255), mask_red1);
    inRange(hsv, cv::Scalar(160, 100, 100), cv::Scalar(180, 255, 255), mask_red2);
    mask_red = mask_red1 | mask_red2;
    cv::inRange(hsv, cv::Scalar(100, 80, 50), cv::Scalar(130, 255, 200), mask_blue);
    mask_combined = mask_blue | mask_red;
    
    // 形态学闭运算，连接邻近区域
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(7,7));
    cv::morphologyEx(mask_combined, mask_combined, cv::MORPH_CLOSE, kernel);
    return mask_combined;
    //先膨胀后腐蚀。作用：填充区域内部的小孔、连接邻近的断裂区域，使检测到的区域更完整。
}
//检测兑矿区域
Object3D DepositDetector::detect(const cv::Mat& img) {
    Object3D res;   //默认初始化为 false
    cv::Mat mask = preprocess(img);  // 调用预处理，获得二值掩膜
    std::vector<std::vector<cv::Point>> contours;//用于存放找到的所有轮廓
    // RETR_EXTERNAL：只提取最外层轮廓，忽略内部孔洞    CHAIN_APPROX_SIMPLE：压缩水平、垂直和对角线段，仅保留端点
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    if (contours.empty()) return res;

    // 找到面积最小的轮廓（作为兑矿区域）
    auto min_it = std::min_element(contours.begin(), contours.end(),
        [](const auto& a, const auto& b) {
            return cv::contourArea(a) < cv::contourArea(b);
        });
    
    // 解引用得到轮廓本身
    const auto& smallest_contour = *min_it;
    cv::RotatedRect r = cv::minAreaRect(smallest_contour);
    std::vector<cv::Point2f> pts(4);
    r.points(pts.data());

    // 使用PnP计算兑矿区域3D位姿
    std::vector<cv::Point3f> obj_pts;
    obj_pts.emplace_back(-deposit_size_/2, -deposit_size_/2, 0);
    obj_pts.emplace_back( deposit_size_/2, -deposit_size_/2, 0);
    obj_pts.emplace_back( deposit_size_/2,  deposit_size_/2, 0);
    obj_pts.emplace_back(-deposit_size_/2,  deposit_size_/2, 0);

    //旋转向量 rvec 和平移向量 tvec
    cv::Mat rvec, tvec;
    bool ok = cv::solvePnP(obj_pts, pts, K_, D_, rvec, tvec, false, cv::SOLVEPNP_IPPE);
    if (ok) {
        res.valid = true;
        res.center = r.center;
        res.angle = r.angle;
        // 如需3D位置，可将 tvec 赋值给 res.pos_3d
    }
    return res;
}

// 放置判断逻辑（示例：简单返回true，实际可根据位置阈值、面积变化等）检测矿物是否放置到兑矿区域内
bool DepositDetector::isPlaced(const cv::Mat& img, const cv::Point2f& center) {
    // 可在此实现：比较当前帧与上一帧中心点位移，或检测矿物是否进入兑矿区域等
    return true;
}

void DepositDetector::draw(cv::Mat& img, const Object3D& deposit, bool placed) {
    if (!deposit.valid) return;
    cv::Scalar color = placed ? cv::Scalar(0, 255, 0) : cv::Scalar(255, 0, 0);
    cv::circle(img, deposit.center, 8, color, 2);
    cv::putText(img, placed ? "PLACED" : "DEPOSIT",
                deposit.center + cv::Point2f(0, 20),
                cv::FONT_HERSHEY_SIMPLEX, 0.8, color, 2);
}