//任务状态机
#include "task_fsm.hpp"

TaskFSM::TaskFSM() {
    state_ = STATE_MINE;
    mine_stable_ = 0;
    deposit_stable_ = 0;
}

void TaskFSM::reset() {
    state_ = STATE_MINE;
    mine_stable_ = 0;
    deposit_stable_ = 0;
}

TaskFSM::TaskResult TaskFSM::update(const Object3D& mine, const Object3D& deposit, bool placed) {
    TaskResult res;

    switch (state_) {
        case STATE_MINE://取矿阶段
            // 连续10帧检测到有效矿物，则认为矿物定位稳定，切换状态
            if (mine.valid) mine_stable_++;// 矿物稳定计数器（连续检测到帧数）
            else mine_stable_ = 0;
            if (mine_stable_ > 10) state_ = STATE_MINE_DONE;
            break;

        case STATE_MINE_DONE://矿物已稳定检测到，准备切换至兑矿
            // 立即切换到兑矿阶段（可增加延时或外部确认）
            state_ = STATE_DEPOSIT;
            break;

        case STATE_DEPOSIT://兑矿检测阶段
            // 连续10帧兑矿区域有效且已放置，认为兑矿完成
            if (deposit.valid && placed) deposit_stable_++;
            else deposit_stable_ = 0;
            if (deposit_stable_ > 10) state_ = STATE_ALL_DONE;
            break;

        case STATE_ALL_DONE://任务完成
            // 不再进行状态转移
            break;
    }

    res.state = state_; //当前状态
    res.mine = mine; //矿物检测结果
    res.deposit = deposit; //兑矿检测结果
    res.deposit_placed = placed; //兑矿放置状态
    res.is_all_done = (state_ == STATE_ALL_DONE); //是否全部完成
    return res;
}