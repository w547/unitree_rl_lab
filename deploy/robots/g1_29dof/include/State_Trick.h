#pragma once

#include "FSM/State_RLBase.h"
#include "JointLogger.h"
#include "BmMotionController.h"

#include <Eigen/Dense>
#include <atomic>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

/**
 * @brief BM（BeyondMimic）特技策略的 FSM 状态（薄胶水层）。
 *
 * 推理/参考轨迹/end_stand 全部由 BmMotionController 按官方
 * motion_tracking_controller 的语义实现；本状态只负责：
 *  - 进入时用 standby 增益把关节平滑摆到参考首帧姿态；
 *  - 以 50 Hz（仿真时间）驱动 env->step()，把动作写入 lowcmd；
 *  - 动作结束后继续闭环保持 end-stand 姿态（与官方 motion_tracking_controller
 *    一致，不自动切走），由手柄 RB+X 手动切回 Velocity。
 */
class State_Trick : public FSMState
{
public:
    State_Trick(int state_mode, std::string state_string);

    void enter();

    void run();

    void exit();

    static BmMotionController *active_controller; // for observation terms

private:
    void update_base_state();

    /// 当前仿真时间（秒）。MuJoCo 的 wall-clock 速率远低于实时，
    /// 参考轨迹必须按仿真时间推进，否则动作会被物理引擎“快进”而失衡。
    double sim_time_now();

    /// 起跳前把关节从当前姿态平滑过渡到参考首帧姿态。
    void update_pre_pose();

    void start_policy();

    /// 末帧后把刚度从训练值平滑升到 standby 值（官方 standby_controller 的 kp/kd）
    void update_standby_gains();

    void write_joint_targets(const Eigen::VectorXf &q);

    /// 一次性写入 29 个关节的 kp/kd（SDK 序）。
    void write_pd_gains(const std::vector<float> &kp, const std::vector<float> &kd);

    std::unique_ptr<isaaclab::ManagerBasedRLEnv> env;
    std::unique_ptr<BmMotionController> controller_;
    std::shared_ptr<unitree::robot::go2::subscription::SportModeState> highstate;
    std::unique_ptr<g1log::JointLog> joint_log_;

    // 预过渡阶段使用的高刚度（BM standby），策略接管后切回训练刚度
    std::vector<float> standby_stiffness_;
    std::vector<float> standby_damping_;

    std::thread policy_thread;
    std::atomic<bool> policy_thread_running{false};
    bool policy_started_ = false;
    bool hold_logged_ = false;

    bool prep_active_ = false;
    double prep_t0_ = 0.0;
    double prep_duration_ = 0.8;
    Eigen::VectorXf prep_start_q_;
    Eigen::VectorXf prep_target_q_;

    double next_step_sim_ = 0.0;
    bool nonfinite_warned_ = false;
    bool debug_obs_ = false;

    // 动作播完之后：按官方 motion_tracking_controller 的做法交出保持权
    // （那边是由独立的 standby_controller 接管：default_position + standby kp/kd）。
    // 策略线程写、FSM 线程读，故用原子量。
    std::atomic<bool> motion_finished_{false};
    std::atomic<bool> request_velocity_{false};
    std::atomic<bool> standby_gains_final_{false};
    double motion_finished_t0_ = 0.0;
    double hold_ramp_ = 2.0;      // 末帧实测姿态 -> standby 站姿的过渡时间（官方 totalTime_）
    double hold_gain_ramp_ = 0.0; // 训练刚度 -> standby 刚度的过渡时间（官方是立即切换）
    float hold_max_error_ = 0.34f;// 起始姿态与 standby 站姿的最大允许偏差（官方 maxError_）
    double hold_dwell_ = 0.2;     // 播完后多久交回 Velocity
    bool auto_velocity_ = true;   // 默认播完就交回 Velocity（唯一验证过的闭环平衡器）
    bool hold_crouch_ = false;    // true=插值到 standby 下蹲站姿；false=冻结落地姿态
    int hold_log_counter_ = 0;

    Eigen::VectorXf standby_pose_;   // 策略序，= deploy.yaml actions.offset（standby 下蹲站姿）
    Eigen::VectorXf hold_start_q_;   // 末帧那一刻的实测关节角（策略序）

    // 基座状态（sportmodestate；超时则 anchor 观测置零）
    bool base_valid_ = false;
    Eigen::Vector3f base_pos_w_ = Eigen::Vector3f::Zero();
    Eigen::Vector3f base_lin_vel_w_ = Eigen::Vector3f::Zero();

    std::mutex target_mutex_;
    Eigen::VectorXf target_q_;

    float fps_ = 50.0f;
};

REGISTER_FSM(State_Trick)
