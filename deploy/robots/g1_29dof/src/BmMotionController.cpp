#include "BmMotionController.h"

#include "Types.h"
#include "unitree_articulation.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cmath>
#include <mutex>
#include <stdexcept>
#include <unordered_map>

namespace
{

constexpr int kMaxProbe = 1 << 20;

float yaw_of(const Eigen::Quaternionf &q)
{
    return std::atan2(2.0f * (q.w() * q.z() + q.x() * q.y()),
                      1.0f - 2.0f * (q.y() * q.y() + q.z() * q.z()));
}

// 官方 MotionOnnxPolicy.cpp 的 yawOnly：仅保留 yaw 的姿态
Eigen::Quaternionf yaw_only(const Eigen::Quaternionf &q)
{
    const float yaw = yaw_of(q);
    return Eigen::Quaternionf(Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()));
}

} // namespace

BmMotionController::BmMotionController(isaaclab::ManagerBasedRLEnv *env,
                                       int start_step,
                                       int end_stand_frames,
                                       float fps,
                                       int num_frames_hint,
                                       int anchor_pos_body_index,
                                       int anchor_quat_body_index)
: env_(env),
  start_step_(std::max(0, start_step)),
  end_stand_frames_(std::max(0, end_stand_frames)),
  fps_(fps > 0.0f ? fps : 50.0f),
  num_frames_hint_(num_frames_hint),
  anchor_pos_body_index_(anchor_pos_body_index),
  anchor_quat_body_index_(anchor_quat_body_index)
{
    const int n = static_cast<int>(env_->robot->data.joint_ids_map.size());
    joint_position_ = Eigen::VectorXf::Zero(n);
    joint_velocity_ = Eigen::VectorXf::Zero(n);
    last_joint_position_ = Eigen::VectorXf::Zero(n);
    last_joint_velocity_ = Eigen::VectorXf::Zero(n);
    stand_joint_position_ = Eigen::VectorXf::Zero(n);
}

BmMotionController::Sample BmMotionController::queryReference(int step) const
{
    std::unordered_map<std::string, std::vector<float>> inputs;
    inputs["obs"] = std::vector<float>(env_->alg->input_size("obs"), 0.0f);
    inputs["time_step"] = {static_cast<float>(step)};
    env_->alg->act(inputs);

    auto joint_pos = env_->alg->get_output("joint_pos");
    auto joint_vel = env_->alg->get_output("joint_vel");
    auto body_pos = env_->alg->get_output("body_pos_w");
    auto body_quat = env_->alg->get_output("body_quat_w");

    const int n = static_cast<int>(env_->robot->data.joint_ids_map.size());
    if (static_cast<int>(joint_pos.size()) < n || static_cast<int>(joint_vel.size()) < n ||
        body_pos.size() < static_cast<size_t>(3 * (anchor_pos_body_index_ + 1)) ||
        body_quat.size() < static_cast<size_t>(4 * (anchor_quat_body_index_ + 1))) {
        throw std::runtime_error("BmMotionController: unexpected policy reference outputs");
    }

    Sample s;
    s.joint_pos = Eigen::Map<Eigen::VectorXf>(joint_pos.data(), n);
    s.joint_vel = Eigen::Map<Eigen::VectorXf>(joint_vel.data(), n);
    s.anchor_pos = Eigen::Map<Eigen::Vector3f>(body_pos.data() + 3 * anchor_pos_body_index_, 3);
    s.anchor_ori = Eigen::Quaternionf(body_quat[4 * anchor_quat_body_index_ + 0],
                                      body_quat[4 * anchor_quat_body_index_ + 1],
                                      body_quat[4 * anchor_quat_body_index_ + 2],
                                      body_quat[4 * anchor_quat_body_index_ + 3]);
    return s;
}

void BmMotionController::detectEndStand()
{
    last_frame_ = 0;
    done_.store(false);

    const int n = static_cast<int>(env_->robot->data.joint_ids_map.size());

    auto fallback = [this, n](const char *why) {
        last_frame_ = num_frames_hint_ > 0 ? num_frames_hint_ : 0;
        stand_joint_position_ = queryReference(0).joint_pos;
        last_joint_position_ = queryReference(last_frame_).joint_pos;
        spdlog::warn("[BM] {}; fallback to num_frames={}, standing tail disabled", why, last_frame_);
    };

    if (end_stand_frames_ <= 0) {
        stand_joint_position_ = queryReference(0).joint_pos;
        last_frame_ = num_frames_hint_ > 0 ? num_frames_hint_ : 0;
        spdlog::info("[BM] end_stand disabled, num_frames hint={}", last_frame_);
        return;
    }

    try {
        // 导出的 ONNX 会把 time_step 钳在末帧，之后参考不再变化：
        // 指数搜索找到平台区，再二分出首个平台帧（与官方实现一致）。
        auto signature = [this](int step) {
            const Sample s = queryReference(step);
            Eigen::VectorXf sig(s.joint_pos.size() + s.joint_vel.size() + 7);
            sig << s.joint_pos, s.joint_vel, s.anchor_pos,
                s.anchor_ori.w(), s.anchor_ori.x(), s.anchor_ori.y(), s.anchor_ori.z();
            return sig;
        };

        Eigen::VectorXf plateau;
        int upper = 0;
        for (int shift = 0; shift < 21; ++shift) {
            const int lower = 1 << shift;
            const int higher = 1 << (shift + 1);
            if (higher > kMaxProbe) {
                break;
            }
            const Eigen::VectorXf ref_lower = signature(lower);
            const Eigen::VectorXf ref_higher = signature(higher);
            if ((ref_lower - ref_higher).norm() == 0.0f) {
                plateau = ref_higher;
                upper = higher;
                break;
            }
        }
        if (upper == 0) {
            fallback("no clamped end frame found");
            return;
        }

        int lo = 0;
        int hi = upper; // 不变式：ref(lo) != plateau，ref(hi) == plateau
        while (lo + 1 < hi) {
            const int mid = lo + (hi - lo) / 2;
            if ((signature(mid) - plateau).norm() == 0.0f) {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        if (hi <= 1) {
            fallback("motion has no moving end frame");
            return;
        }

        last_frame_ = hi;
        stand_joint_position_ = queryReference(0).joint_pos;

        const Sample last = queryReference(last_frame_);
        last_joint_position_ = last.joint_pos;
        last_joint_velocity_ = last.joint_vel;
        last_anchor_position_ = last.anchor_pos;
        last_anchor_orientation_ = last.anchor_ori;
        last_anchor_orientation_yaw_ = yaw_only(last.anchor_ori);

        spdlog::info("[BM] last frame {}, standing tail {} frames", last_frame_, end_stand_frames_);
    } catch (const std::exception &e) {
        fallback(e.what());
    }
}

void BmMotionController::forwardWarmup()
{
    std::unordered_map<std::string, std::vector<float>> inputs;
    inputs["obs"] = std::vector<float>(env_->alg->input_size("obs"), 0.0f);
    inputs["time_step"] = {static_cast<float>(start_step_)};
    env_->alg->act(inputs);

    parseOutputs();
    if (last_frame_ > 0 && end_stand_frames_ > 0 && start_step_ + 1 >= last_frame_) {
        applyEndStand(start_step_ + 1);
    }
}

void BmMotionController::reset()
{
    time_step_ = start_step_;
    done_.store(false);
    aligned_ = false;
    hold_anchor_offset_set_ = false;
    hold_anchor_pos_offset_.setZero();
    hold_ori_override_ = false;
    hold_ori_ref_w_.setIdentity();
    forwardWarmup();
    // 官方 reset 在 warm-up 后把 timeStep_ 恢复到 startStep_
    time_step_ = start_step_;
}

void BmMotionController::updateCachedOutputs()
{
    parseOutputs();

    const int used = time_step_;
    if (last_frame_ > 0 && end_stand_frames_ > 0 && used + 1 >= last_frame_) {
        applyEndStand(used + 1);
    }
    time_step_ = used + 1;

    if (last_frame_ > 0 && end_stand_frames_ > 0) {
        done_.store(time_step_ >= last_frame_ + end_stand_frames_ + 1);
    } else if (num_frames_hint_ > 0) {
        done_.store(time_step_ >= num_frames_hint_);
    }
}

void BmMotionController::parseOutputs()
{
    const int n = static_cast<int>(env_->robot->data.joint_ids_map.size());
    const auto joint_pos = env_->alg->get_output("joint_pos");
    const auto joint_vel = env_->alg->get_output("joint_vel");
    const auto body_pos = env_->alg->get_output("body_pos_w");
    const auto body_quat = env_->alg->get_output("body_quat_w");

    if (static_cast<int>(joint_pos.size()) < n || static_cast<int>(joint_vel.size()) < n ||
        body_pos.size() % 3 != 0 || body_quat.size() % 4 != 0 ||
        body_pos.size() / 3 != body_quat.size() / 4) {
        throw std::runtime_error("BmMotionController: unexpected policy outputs");
    }

    joint_position_ = Eigen::Map<const Eigen::VectorXf>(joint_pos.data(), n);
    joint_velocity_ = Eigen::Map<const Eigen::VectorXf>(joint_vel.data(), n);

    const size_t bodies = body_pos.size() / 3;
    body_positions_.resize(bodies);
    body_orientations_.resize(bodies);
    for (size_t i = 0; i < bodies; ++i) {
        body_positions_[i] = Eigen::Vector3f(body_pos[3 * i + 0], body_pos[3 * i + 1], body_pos[3 * i + 2]);
        body_orientations_[i] = Eigen::Quaternionf(body_quat[4 * i + 0], body_quat[4 * i + 1],
                                                   body_quat[4 * i + 2], body_quat[4 * i + 3]);
    }
}

void BmMotionController::applyEndStand(int step)
{
    if (last_frame_ <= 0 || end_stand_frames_ <= 0 ||
        stand_joint_position_.size() != joint_position_.size() ||
        last_joint_position_.size() != joint_position_.size()) {
        return;
    }

    const double k = static_cast<double>(step - last_frame_);
    const double frames = static_cast<double>(end_stand_frames_);
    const float alpha = static_cast<float>(std::min(1.0, k / frames));
    joint_position_ = (1.0f - alpha) * last_joint_position_ + alpha * stand_joint_position_;
    if (k < frames) {
        joint_velocity_ = (stand_joint_position_ - last_joint_position_) / static_cast<float>(frames / fps_);
    } else {
        joint_velocity_.setZero();
    }

    // anchor 位置固定在末帧，朝向从末帧 slerp 到仅保留 yaw 的直立姿态
    if (anchor_pos_body_index_ >= 0 && anchor_pos_body_index_ < static_cast<int>(body_positions_.size())) {
        body_positions_[anchor_pos_body_index_] = last_anchor_position_;
    }
    if (!hold_anchor_offset_set_ && base_valid_) {
        // 首个 end-stand 帧：把保持锚点平移到机器人当前躯干位置。
        // 实测跟踪会滞后参考 10~25cm，若继续用末帧参考位置，策略会持续前倾
        // “够”锚点，踝关节饱和后向后摔倒。
        const Eigen::Vector3f robot_pos = robotTorsoPosW(env_, base_pos_w_);
        const Eigen::Vector3f ref_pos_w = R_init_ * last_anchor_position_ + t_init_;
        hold_anchor_pos_offset_ = robot_pos - ref_pos_w;
        hold_anchor_offset_set_ = true;
        hold_ori_start_w_ = robotTorsoQuatW(env_).normalized();
        hold_ori_target_w_ = yaw_only(hold_ori_start_w_);
        hold_ori_override_ = true;
        spdlog::info("[BM] hold anchor re-anchored: offset=({:.3f}, {:.3f}, {:.3f})",
                     hold_anchor_pos_offset_.x(), hold_anchor_pos_offset_.y(), hold_anchor_pos_offset_.z());
    }
    if (anchor_quat_body_index_ >= 0 && anchor_quat_body_index_ < static_cast<int>(body_orientations_.size())) {
        body_orientations_[anchor_quat_body_index_] =
            last_anchor_orientation_.slerp(alpha, last_anchor_orientation_yaw_);
    }
    if (hold_ori_override_) {
        hold_ori_ref_w_ = hold_ori_start_w_.slerp(alpha, hold_ori_target_w_).normalized();
    }
}

void BmMotionController::alignToRobot(isaaclab::ManagerBasedRLEnv *env)
{
    if (body_orientations_.size() <= static_cast<size_t>(anchor_quat_body_index_) ||
        body_positions_.size() <= static_cast<size_t>(anchor_pos_body_index_)) {
        throw std::runtime_error("BmMotionController: reference not ready before alignment");
    }

    const Eigen::Quaternionf q_robot = robotTorsoQuatW(env);
    const Eigen::Quaternionf &q_ref = body_orientations_[anchor_quat_body_index_];
    const float robot_yaw = yaw_of(q_robot);
    const float ref_yaw = yaw_of(q_ref);
    R_init_ = Eigen::AngleAxisf(robot_yaw - ref_yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix();

    Eigen::Vector3f robot_pos = Eigen::Vector3f::Zero();
    if (base_valid_) {
        robot_pos = robotTorsoPosW(env, base_pos_w_);
    } else {
        spdlog::warn("[BM] base position unavailable at alignment");
    }
    t_init_ = robot_pos - R_init_ * body_positions_[anchor_pos_body_index_];
    aligned_ = true;

    spdlog::info("[BM] aligned: robot_yaw={:.3f} ref_yaw={:.3f} base_valid={}",
                 robot_yaw, ref_yaw, base_valid_);
}

void BmMotionController::setBaseState(const Eigen::Vector3f &pos_w,
                                      const Eigen::Vector3f &lin_vel_w,
                                      bool valid)
{
    base_pos_w_ = pos_w;
    base_lin_vel_w_ = lin_vel_w;
    base_valid_ = valid;
}

int BmMotionController::referenceIndex() const
{
    int index = std::max(0, time_step_ - 1);
    if (last_frame_ > 0 && end_stand_frames_ > 0) {
        index = std::min(index, last_frame_ + end_stand_frames_);
    }
    return index;
}

std::vector<float> BmMotionController::command() const
{
    const int n = static_cast<int>(joint_position_.size());
    std::vector<float> data(2 * n, 0.0f);
    for (int i = 0; i < n; ++i) {
        data[i] = joint_position_[i];
        data[n + i] = joint_velocity_[i];
    }
    return data;
}

std::vector<float> BmMotionController::anchorPosB(isaaclab::ManagerBasedRLEnv *env) const
{
    std::vector<float> data(3, 0.0f);
    if (!aligned_ || !base_valid_) {
        return data;
    }

    const Eigen::Quaternionf q_robot = robotTorsoQuatW(env);
    const Eigen::Vector3f robot_pos = robotTorsoPosW(env, base_pos_w_);
    const Eigen::Vector3f ref_pos_w =
        R_init_ * body_positions_[anchor_pos_body_index_] + t_init_ + hold_anchor_pos_offset_;
    const Eigen::Vector3f pos_b = q_robot.conjugate() * (ref_pos_w - robot_pos);

    data[0] = pos_b.x();
    data[1] = pos_b.y();
    data[2] = pos_b.z();
    return data;
}

std::vector<float> BmMotionController::anchorOriB(isaaclab::ManagerBasedRLEnv *env) const
{
    std::vector<float> data(6, 0.0f);
    if (!aligned_) {
        return data;
    }

    const Eigen::Quaternionf q_robot = robotTorsoQuatW(env);
    const Eigen::Matrix3f rot = hold_ori_override_
        ? Eigen::Matrix3f(q_robot.toRotationMatrix().transpose() * hold_ori_ref_w_.toRotationMatrix())
        : Eigen::Matrix3f(q_robot.toRotationMatrix().transpose() * R_init_
                          * body_orientations_[anchor_quat_body_index_].toRotationMatrix());

    data[0] = rot(0, 0);
    data[1] = rot(0, 1);
    data[2] = rot(1, 0);
    data[3] = rot(1, 1);
    data[4] = rot(2, 0);
    data[5] = rot(2, 1);
    return data;
}

std::vector<float> BmMotionController::baseLinVelB(isaaclab::ManagerBasedRLEnv *env) const
{
    std::vector<float> data(3, 0.0f);
    if (!base_valid_) {
        return data;
    }

    const Eigen::Vector3f vel_b = env->robot->data.root_quat_w.conjugate() * base_lin_vel_w_;
    data[0] = vel_b.x();
    data[1] = vel_b.y();
    data[2] = vel_b.z();
    return data;
}

Eigen::Quaternionf BmMotionController::robotTorsoQuatW(isaaclab::ManagerBasedRLEnv *env)
{
    using G1Type = unitree::BaseArticulation<LowState_t::SharedPtr>;
    G1Type *robot = dynamic_cast<G1Type *>(env->robot.get());

    // 持锁读取 waist 三关节：DDS 回调线程持锁整包覆写 msg_（motor_state 序列会被
    // resize/搬移），裸读可能读到已释放内存，得到 1e9 级垃圾值直接污染 anchor 观测。
    float waist[3] = {0.0f, 0.0f, 0.0f};
    {
        std::lock_guard<std::mutex> lock(robot->lowstate->mutex_);
        auto &motors = robot->lowstate->msg_.motor_state();
        waist[0] = motors[12].q();
        waist[1] = motors[13].q();
        waist[2] = motors[14].q();
    }

    return env->robot->data.root_quat_w
        * Eigen::AngleAxisf(waist[0], Eigen::Vector3f::UnitZ())
        * Eigen::AngleAxisf(waist[1], Eigen::Vector3f::UnitX())
        * Eigen::AngleAxisf(waist[2], Eigen::Vector3f::UnitY());
}

Eigen::Vector3f BmMotionController::robotTorsoPosW(isaaclab::ManagerBasedRLEnv *env,
                                                   const Eigen::Vector3f &base_pos_w)
{
    using G1Type = unitree::BaseArticulation<LowState_t::SharedPtr>;
    G1Type *robot = dynamic_cast<G1Type *>(env->robot.get());

    float waist_yaw = 0.0f;
    {
        std::lock_guard<std::mutex> lock(robot->lowstate->mutex_);
        waist_yaw = robot->lowstate->msg_.motor_state()[12].q();
    }

    // 腰部三关节原点重合，平移量取 URDF waist_roll_joint 的 origin
    static const Eigen::Vector3f kPelvisToTorso(-0.0039635f, 0.0f, 0.044f);
    const Eigen::Quaternionf q_yaw(Eigen::AngleAxisf(waist_yaw, Eigen::Vector3f::UnitZ()));
    return base_pos_w + env->robot->data.root_quat_w * (q_yaw * kPelvisToTorso);
}
