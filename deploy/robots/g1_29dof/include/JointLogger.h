#pragma once

#include "Types.h"

#include <Eigen/Dense>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

namespace g1log
{

/**
 * @brief 把全部关节的实测 / 指令 / 参考状态打到日志，用于定位
 *        「策略输出错」还是「观测喂错 / 关节映射不一致」。
 *
 * 所有关节数组统一按 SDK 顺序输出，便于直接和 MuJoCo / 真机对照。
 * 标题行里的列含义：
 *   pos/tilt/quat/gyro  基座（rt/sportmodestate 的 imu site）位置、倾角、姿态、角速度
 *   q      实测关节位置      dq  实测关节速度
 *   des    策略下发的目标角  ref 参考轨迹关节角
 *   a      策略网络原始输出（未乘 scale / 未加 offset）
 */
class JointLog
{
public:
    JointLog(std::string tag, int decimation = 1)
    : tag_(std::move(tag)), decimation_(std::max(1, decimation))
    {
        highstate_ = std::make_shared<unitree::robot::go2::subscription::SportModeState>();
        highstate_->set_timeout_ms(500);
    }

    /// raw_action / desired 为策略序；ref 为策略序（可传 nullptr）；joint_ids_map 为 策略序 -> SDK 序
    void log(const std::shared_ptr<LowState_t> &lowstate,
             const std::vector<float> &joint_ids_map,
             const std::vector<float> &raw_action,
             const std::vector<float> &desired,
             const float *ref,
             long ref_index)
    {
        if (++count_ % decimation_ != 0) {
            return;
        }

        const int n = static_cast<int>(joint_ids_map.size());
        std::vector<float> q(n, 0.0f), dq(n, 0.0f), q_des(n, 0.0f), q_ref(n, 0.0f);

        Eigen::Quaternionf quat = Eigen::Quaternionf::Identity();
        Eigen::Vector3f gyro = Eigen::Vector3f::Zero();
        double t = 0.0;

        {
            std::lock_guard<std::mutex> lock(lowstate->mutex_);
            auto &msg = lowstate->msg_;
            t = static_cast<double>(msg.tick()) * 1e-3;
            quat = Eigen::Quaternionf(msg.imu_state().quaternion()[0],
                                      msg.imu_state().quaternion()[1],
                                      msg.imu_state().quaternion()[2],
                                      msg.imu_state().quaternion()[3]);
            for (int i(0); i < 3; ++i) {
                gyro[i] = msg.imu_state().gyroscope()[i];
            }
            for (int i(0); i < n; ++i) {
                const int sdk = static_cast<int>(joint_ids_map[i]);
                if (sdk < 0 || sdk >= n) {
                    continue;
                }
                q[sdk] = msg.motor_state()[sdk].q();
                dq[sdk] = msg.motor_state()[sdk].dq();
            }
        }

        for (int i(0); i < n && i < static_cast<int>(desired.size()); ++i) {
            q_des[joint_ids_map[i]] = desired[i];
        }
        if (ref) {
            for (int i(0); i < n; ++i) {
                q_ref[joint_ids_map[i]] = ref[i];
            }
        }

        Eigen::Vector3f pg = quat.conjugate() * Eigen::Vector3f(0.0f, 0.0f, -1.0f);
        const float tilt = std::acos(std::clamp(-pg.z(), -1.0f, 1.0f));

        Eigen::Vector3f base_pos = Eigen::Vector3f::Zero();
        bool base_valid = !highstate_->isTimeout();
        if (base_valid) {
            std::lock_guard<std::mutex> lock(highstate_->mutex_);
            base_pos = highstate_->position();
        }

        std::ostringstream os;
        os << std::fixed << std::setprecision(3);
        os << "[JLOG] " << tag_
           << " t=" << t
           << " step=" << count_
           << " idx=" << ref_index
           << " pos=[" << base_pos.x() << "," << base_pos.y() << "," << base_pos.z() << "]"
           << " tilt=" << tilt
           << " quat=[" << quat.w() << "," << quat.x() << "," << quat.y() << "," << quat.z() << "]"
           << " gyro=[" << gyro.x() << "," << gyro.y() << "," << gyro.z() << "]";

        append_array(os, "q", q);
        append_array(os, "dq", dq);
        append_array(os, "des", q_des);
        if (ref) {
            append_array(os, "ref", q_ref);
        }
        append_array(os, "a", raw_action);

        spdlog::info("{}", os.str());
    }

private:
    static void append_array(std::ostringstream &os, const char *name, const std::vector<float> &v)
    {
        os << " " << name << "=[";
        for (size_t i(0); i < v.size(); ++i) {
            if (i) os << ",";
            os << v[i];
        }
        os << "]";
    }

    std::string tag_;
    int decimation_ = 1;
    long count_ = 0;
    std::shared_ptr<unitree::robot::go2::subscription::SportModeState> highstate_;
};

} // namespace g1log
