#ifndef TASK_FSM_H
#define TASK_FSM_H

#include "common.hpp"  // 引入Object3D

// 任务状态机：控制寻矿 -> 兑矿的整体流程
class TaskFSM {
public:
    // 状态枚举
    enum State {
        STATE_MINE,        // 寻找矿物阶段
        STATE_MINE_DONE,   // 矿物已稳定检测到，准备切换至兑矿
        STATE_DEPOSIT,     // 兑矿检测阶段（等待放置）
        STATE_ALL_DONE     // 全部任务完成
    };

    // 状态机返回的结果，包含当前状态及目标信息
    struct TaskResult {
        State state;
        Object3D mine;
        Object3D deposit;
        bool deposit_placed;
        bool is_all_done;
    };

    TaskFSM();
    void reset();   // 重置状态机
    // 核心更新函数：输入当前检测到的矿物、兑矿区域、放置标志，输出新状态及结果
    TaskResult update(const Object3D& mine, const Object3D& deposit, bool placed);

private:
    State state_;
    int mine_stable_;      // 矿物稳定计数器（连续检测到帧数）
    int deposit_stable_;   // 兑矿放置稳定计数器
};

#endif