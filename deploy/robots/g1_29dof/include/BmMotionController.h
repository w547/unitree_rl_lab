#pragma once

#include <Eigen/Dense>

#include <atomic>
#include <vector>

#include "isaaclab/envs/manager_based_rl_env.h"

/**
 * @brief BeyondMimic 动作跟踪控制器（官方 motion_tracking_controller 的移植）。
 *
 * 与官方 MotionOnnxPolicy / MotionCommandTerm / RlController 保持相同的时序：
 *  - 模型以 time_step 为索引内嵌参考轨迹；
 *  - 每次 forward 用 time_step=step 推理，输出的是动作帧 step+1 的参考，
 *    在下一个控制周期作为 command / anchor 观测使用；
 *  - 动作结束后用 end_stand_frames 帧把参考过渡回首帧站立姿态。
 *
 * 观测本身仍由 g1_ctrl 的 ObservationManager 组装，本类只负责提供
 * command / anchor / time_step / base_lin_vel 这些与参考相关的量。
 */
class BmMotionController
{
public:
    BmMotionController(isaaclab::ManagerBasedRLEnv *env,
                       int start_step,
                       int end_stand_frames,
                       float fps,
                       int num_frames_hint,
                       int anchor_pos_body_index,
                       int anchor_quat_body_index);

    /// 官方 MotionOnnxPolicy::detectEndStand：找出 ONNX 输出的末帧并缓存首/末帧参考
    void detectEndStand();

    /// 官方 MotionOnnxPolicy::reset：time_step 复位 + 零观测 warm-up 前向
    void reset();

    /// env->step() 之后调用：更新缓存的参考输出、执行 end_stand 过渡、推进 time_step
    void updateCachedOutputs();

    /// 官方 MotionCommandTerm::reset：把参考整体对齐到当前机器人（仅 yaw）
    void alignToRobot(isaaclab::ManagerBasedRLEnv *env);

    void setBaseState(const Eigen::Vector3f &pos_w, const Eigen::Vector3f &lin_vel_w, bool valid);

    bool done() const { return done_.load(); }
    int timeStep() const { return time_step_; }
    /// 动作末帧序号（detectEndStand 的结果；0 表示未检测到）
    int lastFrame() const { return last_frame_; }
    int referenceIndex() const;

    std::vector<float> command() const;
    std::vector<float> anchorPosB(isaaclab::ManagerBasedRLEnv *env) const;
    std::vector<float> anchorOriB(isaaclab::ManagerBasedRLEnv *env) const;
    std::vector<float> baseLinVelB(isaaclab::ManagerBasedRLEnv *env) const;

    const Eigen::VectorXf &currentJointPosition() const { return joint_position_; }
    const Eigen::VectorXf &standJointPosition() const { return stand_joint_position_; }

private:
    struct Sample
    {
        Eigen::VectorXf joint_pos;
        Eigen::VectorXf joint_vel;
        Eigen::Vector3f anchor_pos = Eigen::Vector3f::Zero();
        Eigen::Quaternionf anchor_ori = Eigen::Quaternionf::Identity();
    };

    /// 直接按 time_step 查询 ONNX 内嵌参考（不推进内部 time_step）
    Sample queryReference(int step) const;
    void forwardWarmup();
    void parseOutputs();
    void applyEndStand(int step);

    static Eigen::Quaternionf robotTorsoQuatW(isaaclab::ManagerBasedRLEnv *env);
    static Eigen::Vector3f robotTorsoPosW(isaaclab::ManagerBasedRLEnv *env, const Eigen::Vector3f &base_pos_w);

    isaaclab::ManagerBasedRLEnv *env_;
    int start_step_;
    int end_stand_frames_;
    float fps_;
    int num_frames_hint_;
    int anchor_pos_body_index_;
    int anchor_quat_body_index_;

    int time_step_ = 0;
    int last_frame_ = 0;

    std::vector<Eigen::Vector3f> body_positions_;
    std::vector<Eigen::Quaternionf> body_orientations_;
    Eigen::VectorXf joint_position_;
    Eigen::VectorXf joint_velocity_;

    Eigen::VectorXf stand_joint_position_;
    Eigen::VectorXf last_joint_position_;
    Eigen::VectorXf last_joint_velocity_;
    Eigen::Vector3f last_anchor_position_ = Eigen::Vector3f::Zero();
    Eigen::Quaternionf last_anchor_orientation_ = Eigen::Quaternionf::Identity();
    Eigen::Quaternionf last_anchor_orientation_yaw_ = Eigen::Quaternionf::Identity();

    bool aligned_ = false;
    Eigen::Matrix3f R_init_ = Eigen::Matrix3f::Identity();
    Eigen::Vector3f t_init_ = Eigen::Vector3f::Zero();

    // 动作结束后把保持位置重新锚定到机器人实际落点，避免因跟踪滞后产生的
    // 前向锚点误差持续把机器人往参考位置“拽”，导致保持阶段后倾摔倒。
    bool hold_anchor_offset_set_ = false;
    Eigen::Vector3f hold_anchor_pos_offset_ = Eigen::Vector3f::Zero();

    // 同理，姿态也从机器人落地时的实际躯干姿态出发再 slerp 到直立，
    // 避免沿用末帧参考姿态（带俯仰/yaw 偏差）在保持阶段产生额外扭转。
    bool hold_ori_override_ = false;
    Eigen::Quaternionf hold_ori_start_w_ = Eigen::Quaternionf::Identity();
    Eigen::Quaternionf hold_ori_target_w_ = Eigen::Quaternionf::Identity();
    Eigen::Quaternionf hold_ori_ref_w_ = Eigen::Quaternionf::Identity();

    bool base_valid_ = false;
    Eigen::Vector3f base_pos_w_ = Eigen::Vector3f::Zero();
    Eigen::Vector3f base_lin_vel_w_ = Eigen::Vector3f::Zero();

    std::atomic<bool> done_{false};
};
