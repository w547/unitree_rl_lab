# unitree_rl_lab 变更日志

记录 `unitree_rl_lab` 工程的代码、脚本与配置改动。构建运行日志保存在 `logs/`，不写入本文件。`unitree_rl_mjlab` 工程见 `unitree_rl_mjlab/CHANGELOG.md`。

## 写日志规则

1. 每条记录以 `## YYYY-MM-DD` 开头，日期下先写 1–2 句总结，句式：`因为 <需求/问题>，从 <原状态> 修改为 <新状态>。`
2. 总结之后依次写：背景、改动表、验证、已知限制（无内容可省略）。
3. 改动表固定四列：`类型 | 文件 | 说明`；类型只用 新增 / 修改 / 删除 / 生成。
4. 只记事实：改了什么、为什么改、怎么验证的；不写过程叙述，不重复背景。
5. `logs/` 下的构建运行日志属于产物，不写入本文件；配置项若只是运行期临时修改，需注明是否恢复。

## 2026-12-01

1. 现象：跳舞和空翻同时部署后，偶发一进入就动作失控（关节目标瞬间到 1e10 量级），同一份程序时好时坏。
   原因：机器人的状态数据由通信线程整包覆盖写入，其它地方读取时没加锁，可能读到正在被搬移的内存；推理前也没校验观测长度，长度不一致时会越界读取。
   定位：躯干朝向观测被 1e9 量级垃圾值污染 → 策略输出爆炸。
   增/删/改：状态读取加互斥锁（三处）；推理前校验观测长度、输出非有限时拒绝下发并保持上一动作；观测缩放支持"一个系数作用于整段"并校验长度。
   效果：跳舞与空翻共存不再随机失控；数据异常时只会保持上一拍动作，不再把机器人打飞。

2. 现象：空翻落地后进入站立保持，1.3~2 s 内向后仰倒地。
   原因：动作播完后仍由空翻策略自己保持，而它只学过"跟着一段会动的参考动作走"，没学过"站着不动"；参考不再变化、参考锚点却固定在世界里，机器人一后仰，位置误差就以 0.3 m/s 累积。
   定位：误差正反馈，踝关节目标一路顶到关节限位（-0.894，限位 -0.87），重心被压到脚跟，向后坐倒。
   增/删/改：动作播完 0.2 s 后自动交回行走策略（此时机器人刚开始回正，倾角 0.062 且在下降），由行走策略刹住落地残余的后退速度。
   效果：不再倒地；落地瞬间只有两次向后小步调整。

3. 现象：照搬官方"站到下蹲站姿再保持"的做法后，落地 1 s 内后退 0.26 m，2 s 倒地。
   原因：从落地直腿姿态插值到下蹲站姿时脚掌钉在地面、骨盆后移，重心跟着后移；官方那套是在机器人"本来就站在该站姿上"时启用的，2 s 插值实际是空操作。
   定位：这套站姿过渡不适用于"从落地直腿姿态起步"。
   增/删/改：新增保持方式配置，默认只冻结落地姿态、不做站姿过渡；交接延时、过渡时间、刚度切换、姿态偏差上限均做成可配项。
   效果：保持阶段不再主动把重心往后送。

4. 需求：同一台机器人既能走路、跳舞，又能做空翻，且互不影响。
   方案：保留官方空翻推理链路的算法部分（参考动作驱动整段动作、末帧自动识别、收尾尾段、躯干锚点观测），但不引入官方那套 ROS2 控制器框架；把这条推理链路整体移植成本工程 FSM 里的一个新状态，与走路、跳舞并列，由现有 FSM 做外层切换（手柄长按 F + → 进入、RB+X 退出），四个状态共用同一套 DDS 通信、关节映射、手柄解析与看门狗。
   效果：走路与跳舞的状态代码零改动，空翻只是并列新增的一个状态，进出都不影响其它功能；仍是一套程序、一个启动入口。

5. 现象：接连第二次进入同一支舞会原地拧；策略偶尔吐出异常动作时机器人被打飞。
   原因：进场时先用上一次残留的参考帧算朝向对齐、再切换参考；异常动作没有兜底，直接下发电机。
   定位：朝向基准取错 + 缺少异常动作保护。
   增/删/改：先切换参考再算朝向对齐；动作非有限或超限时保持上一拍有效目标。
   效果：重复进入同一支舞不再拧，异常动作不再下发电机。

6. 验证：MuJoCo 前空翻落地后 0.2 s 自动交回行走策略，腿部与标准站姿最大偏差 0.47 rad，倾角不再单调增长、站立不再倒地（仅落地瞬间向后小步调整两次）。

## 2026-11-26

因为 G1 29DoF 速度策略迭代出两版、sim2sim 摔倒排查已结束，从「`velocity/v0` 单版本 + 常驻姿态/偏航诊断日志」修改为「`velocity/v01`、`v02` 两版并存、默认加载 `v02`，诊断日志撤除」。

### 背景

`config/config.yaml` 的 `Velocity.policy_dir` 指向 `config/policy/velocity`；`param::parser_policy_dir`（`deploy/include/param.h`）在该目录下按目录名排序，取最后一个含 `exported` 的子目录，因此新增 `v02` 后不改 `config.yaml` 即默认加载 `v02`。

### 改动

| 类型 | 文件 | 说明 |
|---|---|---|
| 删除 | `deploy/robots/g1_29dof/config/policy/velocity/v0/` | 旧版目录整体移除（`policy.onnx`、`deploy.yaml`），内容迁入 `v01` |
| 新增 | `deploy/robots/g1_29dof/config/policy/velocity/v01/exported/policy.onnx` | 与旧 `v0` 的 `policy.onnx` 二进制一致（sha256 `610c27e4…51406f`），属迁移 |
| 新增 | `deploy/robots/g1_29dof/config/policy/velocity/v01/exported/policy_deploy.onnx` | 用于 BM（BeyondMimic）部署层的 FSM 部署：该层从 ONNX 元数据读关节顺序/增益/默认位姿/观测与命令布局，而 `policy.onnx` 不含元数据，故由 `policy.onnx` + `params/deploy.yaml` 生成——注入 `joint_names`、`joint_stiffness`/`joint_damping`（按 `joint_ids_map` 重排为策略序）、`default_joint_pos`、`action_scale`、`observation_names`/`observation_history_lengths`/`command_names`，并把训练期观测缩放（`base_ang_vel*0.2`、`joint_vel*0.05`）并入计算图（多出 `obs_scale` 输入与 `obs_scaled` 节点）。本仓库 `State_RLBase` 不读它，仍加载 `policy.onnx` |
| 新增 | `deploy/robots/g1_29dof/config/policy/velocity/v01/params/deploy.yaml` | 数值与旧 `v0` 完全相同，仅补充逐字段注释 |
| 新增 | `deploy/robots/g1_29dof/config/policy/velocity/v02/exported/policy.onnx` | 新版速度策略（sha256 `5aaab514…eb6376`） |
| 新增 | `deploy/robots/g1_29dof/config/policy/velocity/v02/params/deploy.yaml` | 无注释；Kp 0 基索引 13、14 由 200 降为 40，Kd 0 基索引 15–28 由 10 降为 1；观测、动作、命令段与 v01 相同 |
| 修改 | `deploy/include/isaaclab/envs/mdp/terminations.h` | 撤除 10-29 引入的 `log_orientation`（4 Hz 倾角/四元数诊断），`bad_orientation` 恢复为回退前的单行判断 |
| 修改 | `deploy/robots/g1_29dof/src/State_Mimic.cpp` | 撤除 `enter()` 中的偏航对齐诊断打印 |
| 新增 | `doc/QA/2026-11-12_七层运行时清单_逐层文件版.md` | 七层运行时逐层文件清单 |
| 新增 | `doc/QA/2026-11-12_协同控制闭环流程代码对照.md` | 50 Hz 闭环流程各环节与代码位置对照 |
| 新增 | `doc/QA/2026-11-12_机器人契约检查表评审.md`、`2026-11-12_机器人契约检查表评审_2.md` | 契约检查表评审与整合版 |
| 新增 | `doc/QA/2026-11-12_算法交付与部署校验交接表.md` | 算法交付 → 部署动作 → 校验判定三列交接表 |

### 验证

- 两份 `deploy.yaml` 经 YAML 解析通过，`stiffness`/`damping`/`action.scale`/`action.offset` 均 29 维；v01 与 v02 逐项比对，差异仅 Kp 索引 13、14 与 Kd 索引 15–28
- `v01/exported/policy.onnx` 与 `HEAD` 的 `v0/exported/policy.onnx` sha256 相同；两个被改动的 C++ 文件与 `35e6a1f^` 一致，属干净回退
- `policy_deploy.onnx` 的图内元数据（`joint_stiffness`/`joint_damping`/`action_scale`/`default_joint_pos`）与 v01 `deploy.yaml` 按 `joint_ids_map` 重排后的数值逐项一致
- `git fetch origin` 后本地 `da083fd` 与 `origin/main` 一致

### 已知限制

- 未重新编译 `g1_ctrl`、未跑 MuJoCo 闭环；默认策略已变为 `v02`，联调前需确认 `v02` 即目标版本
- `policy_deploy.onnx` 只按 v01（与 v0 同一套增益）生成，`v02` 尚无对应文件；改用 `v02` 做 ROS2 sim2sim 前需另行生成

## 2026-10-29

因为要用官方 `unitree_mujoco` 给 lab 工程做无手柄 sim2sim，从“官方仿真器不支持键盘、缺少 MuJoCo 引擎、lab 只能借 mjlab 的入口手动分步启动”修改为“官方仿真器支持键盘手柄，双击 `unitree_rl_lab_编译并运行.desktop` 即完成编译并启动 G1 仿真闭环”。

### 背景

lab 的 `deploy` 只提供控制器，不含仿真器。官方 `unitree_mujoco` 原状：`simulate/mujoco` 引擎目录缺失；`physics_joystick.h` 只有 `XBoxJoystick` / `SwitchJoystick`，`main.cc` 无键盘映射；`config.yaml` 为 `robot: go2`、`domain_id: 1`、`use_joystick: 0`、`enable_elastic_band: 0`。当前环境没有 `/dev/input/js*`，无键盘映射时 FSM 只能停在 Passive。

依赖仍复用根目录 `env.sh` 的 `~/.local/deps/usr` 前缀（`unitree_sdk2`、ddscxx、yaml-cpp 等），本次未改 `env.sh`。lab 的 `deploy` 源码、FSM 配置与策略文件均未改动，改动集中在仿真器输入层与启动脚本。

### 改动

| 类型 | 文件 | 说明 |
|---|---|---|
| 新增 | `unitree_mujoco/simulate/mujoco/` | 补入 MuJoCo 3.3.6 引擎（`include/`、`lib/`、`bin/`），与 mjlab 的 `simulate/mujoco` 同版本，`mjVERSION_HEADER 336` |
| 修改 | `unitree_mujoco/simulate/src/physics_joystick.h` | 新增 `KeyboardJoystick`：从 GLFW 按键状态生成 `lx/ly/rx`、A/B/X/Y、十字键、LB/RB、LT/RT；键盘模式把 LT/RT 的 `smooth` 设为 1，按下即生效 |
| 修改 | `unitree_mujoco/simulate/src/main.cc` | `user_key_cb` 把按键按下/松开写入 `KeyboardJoystick`；新增 `glfwSetWindowFocusCallback`，窗口失焦时清空按键状态 |
| 修改 | `unitree_mujoco/simulate/src/unitree_sdk2_bridge.h` | `joystick_type` 增加 `keyboard` 分支，错误提示列出 `xbox` / `switch` / `keyboard` |
| 修改 | `unitree_mujoco/simulate/config.yaml` | `robot: g1`、`robot_scene: scene.xml`、`domain_id: 0`、`use_joystick: 1`、`joystick_type: keyboard`、`print_scene_information: 0`、`enable_elastic_band: 1` |
| 新增 | `scripts/run_lab.sh` | lab 一键编译（`unitree_mujoco` + `unitree_rl_lab/deploy/robots/g1_29dof`）并启动仿真闭环；支持 `--no-build`、`-j N`；日志写入 `logs/lab_run_YYYYmmdd_HHMMSS/` 的 `sim.log` / `ctrl.log` |
| 新增 | `scripts/run_lab_click.sh` | 双击入口；调用 `run_lab.sh`，结束后保留终端窗口 |
| 新增 | `unitree_rl_lab_编译并运行.desktop` | GNOME 桌面启动器；`Terminal=true`；`Exec` 指向 `scripts/run_lab_click.sh` |
| 修改 | `scripts/run_all.sh` → `scripts/run_mjlab.sh`、`scripts/run_all_click.sh` → `scripts/run_mjlab_click.sh`、`编译并运行.desktop` → `unitree_rl_mjlab_编译并运行.desktop` | mjlab 侧入口加工程前缀，避免与 lab 入口同名；详见 `CHANGELOG_unitree_rl_mjlab.md` |

`run_lab.sh` 复用 mjlab 脚本的健壮逻辑：`config.yaml` 先备份、退出时恢复；无手柄且非 keyboard 模式时临时 `use_joystick: 0`；`DISPLAY` 不含冒号时从 `/tmp/.X11-unix/X*` 校正；仿真器 3 次启动重试；`trap` 清理仿真器、控制器与 `tail` 进程。

### 键位（lab 的 `g1_29dof/config/config.yaml`）

| 键盘 | 手柄 | 作用 |
|---|---|---|
| `F` + `↑` | LT + up | Passive → FixStand |
| `T` + `U` | RB + X | FixStand → Velocity；Mimic → Velocity |
| 按住 `F` 2 秒 + `↓` | LT(2s) + down | Velocity → Mimic_Dance_102 |
| 按住 `F` 2 秒 + `←` | LT(2s) + left | Velocity → Mimic_Gangnam_Style |
| `F` + `K` | LT + B | 回到 Passive |
| `W` / `S`、`A` / `D`、`Q` / `E` | 左摇杆、右摇杆 | 前后 / 横移 / 转向 |
| `7` / `8` / `9` | — | 收紧 / 下放 / 松开吊带 |

操作前先点击 MuJoCo 窗口获取焦点；组合键先按住扳机键，再按动作键。

### 验证

- `bash -n` 通过（`run_lab.sh`、`run_lab_click.sh`）；三个新文件已 `chmod +x`
- 带编译模式实跑：`unitree_mujoco` 与 `g1_ctrl` 均 `Built target`；`logs/lab_run_20261029_110328/sim.log` 打印 `MuJoCo version 3.3.6`、`Mujoco data is prepared`、`Using unitree_hg DDS IDL for robot g1`；`ctrl.log` 输出 `Connected to robot.`、五个状态初始化完成、`FSM: Start Passive`
- `--no-build` 实跑（`logs/lab_run_20261029_110218`）同样启动成功；SIGINT 退出后无残留 `unitree_mujoco` / `g1_ctrl`，`config.yaml` 保持 `use_joystick: 1`、`joystick_type: "keyboard"`
- 桌面入口实跑 3 次（`logs/lab_run_20261029_110724`、`110858`、`111139`）均启动到 `FSM: Start Passive`
- 键盘联调（吊带悬空状态）触达 Passive → FixStand → Velocity → Mimic_Dance_102 → Velocity → Mimic_Gangnam_Style

### 已知限制

- G1 的 `scene.xml` 没有站立 keyframe，机器人初始由吊带吊起；下放高度需目视按 `8` 逐次调整，脚本无法自动判断脚触地
- 着地后 `bad_orientation`（倾角 > 1.0 rad）会把 Velocity 切回 Passive，着地行走的稳定性尚未解决
- 键盘摇杆只有 -1/0/+1 三档，速度指令不如物理摇杆细腻；按键只在 MuJoCo 窗口聚焦时有效
- 删除 mjlab 后，`env.sh` 里的 mjlab onnxruntime 路径、`编译全部工程.desktop` / `scripts/build_all.sh`（目前只编译 mjlab 产物）会失效，需要另行整理

## 2026-10-28

因为 lab 工程要脱离 mjlab 的 `g1` 控制器独立做 sim2sim，从“lab 只有部署源码、无构建产物”修改为“`g1_29dof` 的 `g1_ctrl` 编译完成”。

### 背景

`unitree_rl_lab/deploy/robots/g1_29dof` 自带 `config/policy`（velocity、dance_102、gangnam_style 的 `policy.onnx` 与参数），需要先确认能在本机按 `CMakeLists.txt` 编出控制器，才能接仿真器联调。

### 改动

| 类型 | 文件 | 说明 |
|---|---|---|
| 生成 | `unitree_rl_lab/deploy/robots/g1_29dof/build/g1_ctrl` | 用 `cmake` 直接构建 `deploy/robots/g1_29dof`，产物约 5.5 MB |

未修改 lab 源码、`CMakeLists.txt` 与策略配置。

### 验证

- 产物存在且可执行；10-29 与官方 `unitree_mujoco` 联调时输出 `Connected to robot.`、五个状态初始化完成、`FSM: Start Passive`

## 2026-10-29

因为要把工程纳入 Git 版本管理、将散落在工作区根目录的文件收进对应工程，从「运行脚本、日志、.desktop 入口、变更日志放在 robot_rl 工作区根目录」修改为「全部移入 `unitree_rl_lab` 工程内，脚本按新位置自适应路径」。

### 改动

| 类型 | 文件 | 说明 |
|---|---|---|
| 移动 | `scripts/run_lab.sh` | 从工作区 `scripts/` 移入本工程 `scripts/`；`ROOT` 拆为 `LAB_ROOT`（工程根）与 `WS_ROOT`（工作区根），`env.sh` 与 `unitree_mujoco` 走 `WS_ROOT`，控制器与日志走 `LAB_ROOT` |
| 移动 | `scripts/run_lab_click.sh` | 从工作区 `scripts/` 移入本工程，内部 `./scripts/run_lab.sh` 相对调用不变 |
| 移动 | `unitree_rl_lab_编译并运行.desktop` | 移入本工程根目录，`Exec`/`Path` 更新为本工程 `scripts/run_lab_click.sh` 与工程根 |
| 移动 | `CHANGELOG_unitree_rl_lab.md` | 重命名并移入本工程根目录 `CHANGELOG.md` |
| 移动 | `logs/lab_run_*` | 工作区 `logs/` 下 10 个 lab 运行日志目录移入本工程 `logs/`（`.gitignore` 已有 `**/logs/*`，不进入版本库） |
| 移动 | `doc/QA/2026-10-29_工程文件归置与GitHub同步.md` | 工作区 `QA/` 下跨工程的 Git 同步与文件归置记录归入本工程 `doc/QA/` |

### 验证

- `bash -n` 语法检查通过；`$LAB_ROOT/logs`、`$WS_ROOT/unitree_mujoco/simulate` 路径均存在。

### 已知限制

- 未实际启动仿真闭环，仅做了路径与语法静态校验。
