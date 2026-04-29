#include <opencv2/opencv.hpp>
#include <iostream>
#include "camera_calib.hpp"
#include "mine_detector.hpp"
#include "deposit_detector.hpp"
#include "task_fsm.hpp"
#include "serial_port.hpp"      // 新增头文件

using namespace std;
using namespace cv;

int main() {
    // --- 1. 初始化串口 ---
    SerialPort sp;
    if (!sp.open("/dev/ttyAMA0", 115200)) {
        cout << "串口打开失败，程序将继续运行但不会发送数据" << endl;
        
    }

    // 示例相机内参...
    Mat K = (Mat_<double>(3,3) << 1000, 0, 500,
                                   0, 1000, 300,
                                   0, 0, 1);
    Mat D = Mat::zeros(5, 1, CV_64F);

    MineDetector mine_det(K, D, 0.02385f); //矿物检测器
    DepositDetector depo_det(K, D, 0.15f); // 兑矿区域检测器
    TaskFSM fsm; //任务状态机，初始状态为 STATE_MINE

    VideoCapture cap("../video/test.mp4");
    if (!cap.isOpened()) {
        cerr << "视频打开失败" << endl;
        return -1;
    }

    double fps = cap.get(CAP_PROP_FPS); //获取视频的帧率
    int delay = cvRound(1000.0 / (fps > 0 ? fps : 30)); //如果无法获取帧率,则默认使用 30 FPS。

    Mat frame; //存储每一帧图像
    int frame_count = 0;
    while (true) {
        if (!cap.read(frame)) break;

        // 检测矿物和兑矿区域
        Mat mask = mine_det.preprocess(frame);
        vector<vector<Point>> contours;
        findContours(mask, contours, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE);
        vector<vector<Point>> valid_contours;
        for (auto& c : contours) {
            if (contourArea(c) > 1000) valid_contours.push_back(c);
        }
        vector<Point> max_contour;
        if (!valid_contours.empty()) {
            max_contour = *max_element(valid_contours.begin(), valid_contours.end(),
                [](const auto& a, const auto& b) { return contourArea(a) < contourArea(b); });
        }

        Object3D mine = mine_det.detect(frame);
        Object3D deposit = depo_det.detect(frame);
        bool placed = depo_det.isPlaced(frame, deposit.center);
        TaskFSM::TaskResult res = fsm.update(mine, deposit, placed);

        // 绘制...
        if (mine.valid && !max_contour.empty()) {
            mine_det.draw(frame, mine, max_contour);
        }
        depo_det.draw(frame, deposit, placed);

        // --- 2. 通过串口发送数据（示例：每30帧发送一次矿物坐标）---
        frame_count++;
        if (sp.isOpen() && mine.valid && (frame_count % 30 == 0)) {
            char buf[128];
            // 自定义通信协议，例如： "MINE,X,Y,Z,DIST\n"
            snprintf(buf, sizeof(buf), "MINE,%.1f,%.1f,%.1f,%.1f\n",
                     mine.pos_3d.x * 1000, mine.pos_3d.y * 1000,
                     mine.pos_3d.z * 1000, mine.distance_mm);
            sp.write(buf);
        }

        imshow("MINE+DEPOSIT VIDEO TEST", frame);
        if (waitKey(delay) == 27) break;
    }

    sp.close();  // 关闭串口
    cap.release();
    destroyAllWindows();
    return 0;
}