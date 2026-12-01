#include "State_Trick.h"

#include "unitree_articulation.h"
#include "isaaclab/envs/mdp/observations/observations.h"
#include "isaaclab/envs/mdp/actions/joint_actions.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

BmMotionController *State_Trick::active_controller = nullptr;

namespace isaaclab
{
namespace mdp
{

// 观测的定义顺序与 deploy.yaml 中 observations.obs 的顺序一致。
// 除参考量外（command/anchor/time_step），其余项直接复用 g1_ctrl 的常规观测。
REGISTER_OBSERVATION(trick_command)
{
    if (!State_Trick::active_controller) {
        return std::vector<float>(58, 0.0f);
    }
    return State_Trick::active_controller->command();
}

REGISTER_OBSERVATION(trick_anchor_pos_b)
{
    if (!State_Trick::active_controller) {
        return std::vector<float>(3, 0.0f);
    }
    return State_Trick::active_controller->anchorPosB(env);
}

REGISTER_OBSERVATION(trick_anchor_ori_b)
{
    if (!State_Trick::active_controller) {
        return std::vector<float>(6, 0.0f);
    }
    return State_Trick::active_controller->anchorOriB(env);
}

REGISTER_OBSERVATION(trick_base_lin_vel)
{
    if (!State_Trick::active_controller) {
        return std::vector<float>(3, 0.0f);
    }
    return State_Trick::active_controller->baseLinVelB(env);
}

REGISTER_OBSERVATION(trick_time_step)
{
    const int step = State_Trick::active_controller ? State_Trick::active_controller->timeStep() : 0;
    return std::vector<float>{static_cast<float>(step)};
}

} // namespace mdp
} // namespace isaaclab

State_Trick::State_Trick(int state_mode, std::string state_string)
: FSMState(state_mode, state_string)
{
    auto cfg = param::config["FSM"][state_string];
    auto policy_dir = param::parser_policy_dir(cfg["policy_dir"].as<std::string>());

    env = std::make_unique<isaaclab::ManagerBasedRLEnv>(
        YAML::LoadFile(policy_dir / "params" / "deploy.yaml"),
        std::make_shared<unitree::BaseArticulation<LowState_t::SharedPtr>>(FSMState::lowstate)
    );
    env->alg = std::make_unique<isaaclab::OrtRunner>(policy_dir / "exported" / "policy.onnx");

    fps_ = cfg["fps"] ? cfg["fps"].as<float>() : 50.0f;
    prep_duration_ = cfg["prep_duration"] ? cfg["prep_duration"].as<double>() : 0.8;
    debug_obs_ = cfg["debug_obs"] ? cfg["debug_obs"].as<bool>() : false;
    hold_ramp_ = cfg["hold_ramp"] ? cfg["hold_ramp"].as<double>() : 2.0;
    hold_gain_ramp_ = cfg["hold_gain_ramp"] ? cfg["hold_gain_ramp"].as<double>() : 0.0;
    hold_max_error_ = cfg["hold_max_error"] ? cfg["hold_max_error"].as<float>() : 0.34f;
    hold_dwell_ = cfg["hold_dwell"] ? cfg["hold_dwell"].as<double>() : 0.2;
    auto_velocity_ = cfg["auto_velocity"] ? cfg["auto_velocity"].as<bool>() : true;
    hold_crouch_ = cfg["hold_crouch"] ? cfg["hold_crouch"].as<bool>() : false;
    const int start_step = cfg["start_step"] ? cfg["start_step"].as<int>() : 0;
    const int end_stand_frames = cfg["end_stand_frames"] ? cfg["end_stand_frames"].as<int>() : 50;
    // detectEndStand 失败时的兜底帧数（官方导出的 ONNX 会自动检测被钳住的末帧）
    const int num_frames_hint = cfg["num_frames"] ? cfg["num_frames"].as<int>() : 600;
    const int anchor_pos_index = cfg["anchor_pos_body_index"] ? cfg["anchor_pos_body_index"].as<int>() : 7;
    const int anchor_quat_index = cfg["anchor_quat_body_index"] ? cfg["anchor_quat_body_index"].as<int>() : 7;
    if (fps_ <= 0.0f) {
        throw std::runtime_error("State_Trick: fps must be positive for " + state_string);
    }

    // 预过渡使用的高刚度（deploy.yaml 的 standby_*，缺省则退回策略刚度）
    standby_stiffness_ = env->cfg["standby_stiffness"]
        ? env->cfg["standby_stiffness"].as<std::vector<float>>()
        : env->robot->data.joint_stiffness;
    standby_damping_ = env->cfg["standby_damping"]
        ? env->cfg["standby_damping"].as<std::vector<float>>()
        : env->robot->data.joint_damping;
    if (standby_stiffness_.size() != env->robot->data.joint_stiffness.size() ||
        standby_damping_.size() != env->robot->data.joint_damping.size()) {
        throw std::runtime_error("State_Trick: standby_stiffness/standby_damping size mismatch");
    }

    // standby 站姿：官方 standby_controller 的 default_position，这里等价于
    // deploy.yaml 的 actions.offset（策略序），也就是动作的默认关节角。
    {
        const auto offset = env->cfg["actions"]["JointPositionAction"]["offset"];
        if (!offset || offset.size() != env->robot->data.joint_ids_map.size()) {
            throw std::runtime_error("State_Trick: actions.offset (standby pose) missing or size mismatch");
        }
        standby_pose_.resize(offset.size());
        for (size_t i = 0; i < standby_pose_.size(); ++i) {
            standby_pose_[i] = offset[static_cast<int>(i)].as<float>();
        }
    }

    controller_ = std::make_unique<BmMotionController>(
        env.get(), start_step, end_stand_frames, fps_, num_frames_hint,
        anchor_pos_index, anchor_quat_index);
    State_Trick::active_controller = controller_.get();

    // 构造时完成末帧检测与一次 warm-up，使参考缓存和观测维度立即可用
    controller_->detectEndStand();
    controller_->reset();

    highstate = std::make_shared<unitree::robot::go2::subscription::SportModeState>();
    highstate->set_timeout_ms(200);
    joint_log_ = std::make_unique<g1log::JointLog>(state_string);

    const int n = static_cast<int>(env->robot->data.joint_ids_map.size());
    target_q_ = Eigen::VectorXf::Zero(n);
    prep_start_q_ = target_q_;
    prep_target_q_ = controller_->standJointPosition();
    if (prep_target_q_.size() != n) {
        throw std::runtime_error("State_Trick: reference joint count does not match joint_ids_map");
    }

    auto obs = env->observation_manager->compute();
    if (static_cast<int64_t>(obs["obs"].size()) != env->alg->input_size("obs") ||
        static_cast<int64_t>(obs["time_step"].size()) != env->alg->input_size("time_step")) {
        throw std::runtime_error("State_Trick: observation size does not match ONNX input");
    }

    // 注意：空翻过程机体必然大幅倾斜，不能沿用 bad_orientation 判据，
    // 否则起跳瞬间就会被切到 Passive；安全退出依赖 LT+B / RB+X 手柄。
    // 这里保留 FSMState 注册的配置转移动与 lowstate 超时保护。

    if (auto_velocity_) {
        // 追加一条自动转移：动作播完 + 落地余速收掉后交回 Velocity。
        // registered_checks 是"先命中先生效"，追加在末尾 => 手柄指令仍然优先。
        // 站姿必须由行走策略（真正的平衡控制器）维持，见 run() 里的说明。
        registered_checks.emplace_back(std::make_pair(
            [this]() -> bool { return request_velocity_.load(); },
            FSMStringMap.right.at("Velocity")));
        spdlog::info("State_Trick: auto_velocity on, hand over to Velocity {:.2f}s after motion end",
                     hold_dwell_);
    }
}

void State_Trick::enter()
{
    // 只在进入本状态后暴露全局指针（构造时设置过，退出时清空）
    State_Trick::active_controller = controller_.get();

    // 预过渡用高刚度，把机器人稳稳摆到参考首帧姿态；策略接管时再切回训练刚度
    write_pd_gains(standby_stiffness_, standby_damping_);

    env->robot->update();
    prep_start_q_ = env->robot->data.joint_pos;
    prep_target_q_ = controller_->standJointPosition();
    prep_t0_ = sim_time_now();
    prep_active_ = true;
    policy_started_ = false;
    hold_logged_ = false;
    nonfinite_warned_ = false;
    base_valid_ = false;
    motion_finished_ = false;
    request_velocity_ = false;
    standby_gains_final_ = false;
    motion_finished_t0_ = 0.0;
    hold_log_counter_ = 0;
    hold_start_q_ = prep_start_q_;

    {
        std::lock_guard<std::mutex> lock(target_mutex_);
        target_q_ = prep_start_q_;
    }

    spdlog::info("State_Trick: enter, pre-pose {:.2f}s, knee {:.3f} -> {:.3f}, hip {:.3f} -> {:.3f}",
                 prep_duration_, prep_start_q_[9], prep_target_q_[9],
                 prep_start_q_[0], prep_target_q_[0]);
}

void State_Trick::run()
{
    if (prep_active_) {
        update_pre_pose();
        return;
    }
    if (!policy_started_) {
        return;
    }

    // 末帧之后怎么处理 —— 实测结论（logs/lab_run_20261130_165348）：
    //  末帧时机器人其实还站得很好（idx=208 tilt=0.062 且在下降，gyro_y=-0.34 正在回正），
    //  一旦按官方 standby 的做法插值到 default_position（下蹲 hip -0.312/knee 0.669/
    //  ankle -0.363），脚掌不动而骨盆后移，1 s 内 base 后退 0.26 m、tilt 0.062→0.357，
    //  2 s 倒地。原因：官方的 standby 是在"机器人已经站在 default_position 上"时激活的
    //  （bringup_hold.py 先 activate standby 再松吊带），那个 totalTime_=2 s 插值等于空操作，
    //  它从来不是"从落地姿态蹲过去"的工具；而 BM 策略保持同样会发散（踝指令顶到限位）。
    // 所以本工程走第三条路：末帧后短暂交回行走策略（Velocity）——它是唯一在本仿真里
    // 被验证过的闭环平衡器，且落地姿态对它是分布内输入（就是"急停站住"）。
    // auto_velocity=false 时才留在本状态做开环保持，且默认冻结落地姿态（hold_crouch=false），
    // 不主动改变 CoM。
    if (motion_finished_.load()) {
        const double t = sim_time_now() - motion_finished_t0_;
        const float a = hold_crouch_
            ? (hold_ramp_ > 0.0
                   ? static_cast<float>(std::clamp(t / hold_ramp_, 0.0, 1.0))
                   : 1.0f)
            : 1.0f;
        const Eigen::VectorXf &tgt = hold_crouch_ ? standby_pose_ : hold_start_q_;
        {
            std::lock_guard<std::mutex> lock(target_mutex_);
            target_q_ = hold_start_q_ + a * (tgt - hold_start_q_);
        }

        // 先把目标摆到实测姿态再切刚度：避免刚度阶跃叠加在上一拍策略目标上
        update_standby_gains();

        if (auto_velocity_ && !request_velocity_.load() && t >= hold_dwell_) {
            request_velocity_.store(true);
            spdlog::info("State_Trick: hold {:.2f}s done, switch to Velocity", hold_dwell_);
        }
    }

    Eigen::VectorXf q;
    {
        std::lock_guard<std::mutex> lock(target_mutex_);
        q = target_q_;
    }
    write_joint_targets(q);
}

void State_Trick::update_standby_gains()
{
    if (standby_gains_final_.load()) {
        return;
    }

    const double t = sim_time_now() - motion_finished_t0_;
    const float a = hold_gain_ramp_ > 0.0
        ? static_cast<float>(std::clamp(t / hold_gain_ramp_, 0.0, 1.0))
        : 1.0f;

    if (a >= 1.0f) {
        write_pd_gains(standby_stiffness_, standby_damping_);
        standby_gains_final_.store(true);
        spdlog::info("State_Trick: standby kp/kd in place (官方 standby_controller 刚度)");
        return;
    }

    // 训练刚度 -> standby 刚度线性过渡，避免刚度阶跃造成力矩冲击
    const auto &bm_kp = env->robot->data.joint_stiffness;
    const auto &bm_kd = env->robot->data.joint_damping;
    std::vector<float> kp(bm_kp.size());
    std::vector<float> kd(bm_kd.size());
    for (size_t i = 0; i < kp.size(); ++i) {
        kp[i] = (1.0f - a) * bm_kp[i] + a * standby_stiffness_[i];
        kd[i] = (1.0f - a) * bm_kd[i] + a * standby_damping_[i];
    }
    write_pd_gains(kp, kd);
}

void State_Trick::exit()
{
    policy_thread_running.store(false);
    if (policy_thread.joinable()) {
        policy_thread.join();
    }
    prep_active_ = false;
    policy_started_ = false;
    motion_finished_ = false;
    request_velocity_ = false;
    standby_gains_final_ = false;

    // 全局指针只在本状态存活期间有效：退出后清空，避免 trick_* 观测
    // 继续读一个已经不该被使用的控制器。
    if (State_Trick::active_controller == controller_.get()) {
        State_Trick::active_controller = nullptr;
    }
}

void State_Trick::update_pre_pose()
{
    const double t = sim_time_now() - prep_t0_;
    const float u = prep_duration_ > 0.0
        ? static_cast<float>(std::clamp(t / prep_duration_, 0.0, 1.0))
        : 1.0f;
    const float alpha = u * u * (3.0f - 2.0f * u); // smoothstep

    write_joint_targets(prep_start_q_ + alpha * (prep_target_q_ - prep_start_q_));

    if (u >= 1.0f) {
        prep_active_ = false;
        start_policy();
    }
}

void State_Trick::start_policy()
{
    // 策略接管：切回训练时的刚度（deploy.yaml 的 stiffness/damping）
    write_pd_gains(env->robot->data.joint_stiffness, env->robot->data.joint_damping);

    env->robot->update();
    env->reset();

    update_base_state();
    controller_->setBaseState(base_pos_w_, base_lin_vel_w_, base_valid_);
    controller_->reset();            // 官方 MotionOnnxPolicy::reset（含 warm-up 前向）
    controller_->alignToRobot(env.get()); // 官方 MotionCommandTerm::reset（yaw-only 对齐）

    // 首个控制周期开跑前，先让目标等于动作 offset（参考首帧姿态），
    // 与预过渡结束时的姿态无缝衔接。
    env->action_manager->process_action(
        std::vector<float>(env->robot->data.joint_ids_map.size(), 0.0f));
    {
        auto q = env->action_manager->processed_actions();
        std::lock_guard<std::mutex> lock(target_mutex_);
        target_q_ = Eigen::Map<Eigen::VectorXf>(q.data(), q.size());
    }

    next_step_sim_ = sim_time_now();
    policy_started_ = true;
    policy_thread_running.store(true);

    policy_thread = std::thread([this]{
        while (policy_thread_running.load())
        {
            update_base_state();
            controller_->setBaseState(base_pos_w_, base_lin_vel_w_, base_valid_);

            // 参考帧按仿真时间推进：MuJoCo 实际速率可能远低于实时，
            // 用 wall-clock 会把 5 s 的动作压缩播放，机器人必然失衡。
            const double now = sim_time_now();
            if (now + 1e-9 < next_step_sim_) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
            next_step_sim_ += 1.0 / fps_;

            if (motion_finished_.load()) {
                // standby 保持阶段：策略闭环已停用（站姿由 run() 的位置伺服给出），
                // 这里只按 1 Hz 记录目标和实测，方便核对是否真的站住了。
                const int fps_i = std::max(1, static_cast<int>(fps_));
                if (++hold_log_counter_ % fps_i == 0) {
                    std::vector<float> zeros(env->robot->data.joint_ids_map.size(), 0.0f);
                    std::vector<float> cmd;
                    {
                        std::lock_guard<std::mutex> lock(target_mutex_);
                        cmd.assign(target_q_.data(), target_q_.data() + target_q_.size());
                    }
                    const Eigen::VectorXf &ref = hold_crouch_ ? standby_pose_ : hold_start_q_;
                    joint_log_->log(lowstate, env->robot->data.joint_ids_map, zeros, cmd,
                                    ref.data(), 0);
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }

            // 官方 RlController::step 的顺序：观测 -> ONNX 推理 -> 动作
            env->step();
            controller_->updateCachedOutputs();

            const bool finished = controller_->done();

            // 末帧：记下末帧时刻和当时的实测关节角，之后由 run() 按官方 standby 的
            // 做法接管（末帧实测姿态 -> standby 站姿 + standby 刚度）。
            const bool end_stand = controller_->lastFrame() > 0 &&
                                   controller_->timeStep() > controller_->lastFrame();
            if (end_stand || finished) {
                hold_start_q_ = env->robot->data.joint_pos; // 策略序
                motion_finished_t0_ = sim_time_now();
                motion_finished_.store(true);
                if (!hold_logged_) {
                    hold_logged_ = true;
                    // 官方 StandbyController 的 maxError_ 检查（0.34 rad）：起始姿态离
                    // standby 站姿太远时说明不该在此刻交棒。这里只看腿部（手臂差得多是正常的，
                    // 空翻末帧肘部离默认值常有 1 rad 以上），并放宽到 2 倍才告警。
                    static const int kLegIdx[] = {0, 1, 3, 4, 6, 7, 9, 10, 13, 14, 17, 18};
                    float max_err = 0.0f;
                    int max_idx = 0;
                    for (int i : kLegIdx) {
                        if (i >= hold_start_q_.size() || i >= standby_pose_.size()) {
                            break;
                        }
                        const float e = std::fabs(hold_start_q_[i] - standby_pose_[i]);
                        if (e > max_err) {
                            max_err = e;
                            max_idx = i;
                        }
                    }
                    spdlog::info("State_Trick: motion finished at frame {} (time_step={}), "
                                 "leg max|q-default|={:.2f} rad @ policy idx {} (official maxError {:.2f}), "
                                 "hold mode: {}, auto_velocity: {}, dwell {:.2f}s",
                                 controller_->lastFrame(), controller_->timeStep(),
                                 max_err, max_idx, hold_max_error_,
                                 hold_crouch_ ? "crouch->standby" : "freeze landing pose",
                                 auto_velocity_ ? "on" : "off", hold_dwell_);
                    if (max_err > 2.0f * hold_max_error_) {
                        spdlog::warn("State_Trick: legs are {:.2f} rad away from standby stance, "
                                     "takeover from an unusual pose", max_err);
                    }
                }
            }

            auto processed = env->action_manager->processed_actions();
            Eigen::Map<Eigen::VectorXf> q(processed.data(), processed.size());
            const bool finite = q.allFinite();
            if (!finite && !nonfinite_warned_) {
                spdlog::error("State_Trick: non-finite joint target, holding previous command");
                nonfinite_warned_ = true;
            }
            if (finite) {
                std::lock_guard<std::mutex> lock(target_mutex_);
                target_q_ = q;
            }

            // 诊断：参考轨迹 vs 实际关节，用于判断策略是否跟上参考；
            // end-stand 保持阶段降频到 1 Hz，避免长时间站立刷爆日志
            if (!finished || controller_->timeStep() % static_cast<int>(fps_) == 0) {
                joint_log_->log(lowstate, env->robot->data.joint_ids_map,
                                env->action_manager->action(), processed,
                                controller_->currentJointPosition().data(),
                                controller_->referenceIndex());
            }

            // 诊断：前 40 帧把完整的 160 维观测打出来，逐项和训练约定对照。
            // 注意 compute() 会再往每个 obs term 的历史里 push 一次，
            // history_length>1 的配置下会破坏历史，所以默认关闭（config 里 debug_obs）。
            if (debug_obs_ && controller_->timeStep() <= 40) {
                auto obs_dbg = env->observation_manager->compute();
                const auto &o = obs_dbg["obs"];
                static const int seg[] = {58, 3, 6, 3, 3, 29, 29, 29};
                static const char *nm[] = {"cmd", "anp", "ano", "blv", "bav", "jpr", "jvr", "act"};
                std::ostringstream os;
                os << std::fixed << std::setprecision(3)
                   << "[OBS] Trick ts=" << controller_->timeStep() << " n=" << o.size();
                int off = 0;
                for (int s = 0; s < 8 && off + seg[s] <= (int)o.size(); ++s) {
                    os << " " << nm[s] << "=[";
                    for (int i = 0; i < seg[s]; ++i) {
                        if (i) os << ",";
                        os << o[off + i];
                    }
                    os << "]";
                    off += seg[s];
                }
                spdlog::info("{}", os.str());
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });
}

void State_Trick::write_joint_targets(const Eigen::VectorXf &q)
{
    const bool finite = q.allFinite();
    if (!finite && !nonfinite_warned_) {
        spdlog::error("State_Trick: non-finite joint target, holding previous command");
        nonfinite_warned_ = true;
    }

    for (int i = 0; i < q.size(); ++i) {
        int sdk_id = static_cast<int>(env->robot->data.joint_ids_map[i]);
        if (finite) {
            lowcmd->msg_.motor_cmd()[sdk_id].q() = q[i];
        }
    }
}

void State_Trick::write_pd_gains(const std::vector<float> &kp, const std::vector<float> &kd)
{
    for (size_t i = 0; i < kp.size(); ++i) {
        lowcmd->msg_.motor_cmd()[i].kp() = kp[i];
        lowcmd->msg_.motor_cmd()[i].kd() = kd[i];
        lowcmd->msg_.motor_cmd()[i].dq() = 0;
        lowcmd->msg_.motor_cmd()[i].tau() = 0;
    }
}

double State_Trick::sim_time_now()
{
    std::lock_guard<std::mutex> lock(lowstate->mutex_);
    return static_cast<double>(lowstate->msg_.tick()) * 1e-3;
}

void State_Trick::update_base_state()
{
    if (highstate->isTimeout()) {
        base_valid_ = false;
        return;
    }

    std::lock_guard<std::mutex> lock(highstate->mutex_);
    base_pos_w_ = highstate->position();
    base_lin_vel_w_ = highstate->velocity();
    base_valid_ = true;
}
