> Later same-day update: the new paired map is reviewed in [PAIRED_MAP_REVIEW_20261113.md](PAIRED_MAP_REVIEW_20261113.md). Statements below about zero usable cells refer to the two older maps; retain this report as earlier evidence.

# Keran／Kieran 导航模块续作记录 — 2026-11-13

本轮按已有实现续作，没有重写 MDP，也没有修改、上传或合并 GitHub 内容。当前主源码仍是 `/home/ir/桌面/MDP-KERAN/src/mdp_keran`；旧的 `MDP-KERAN-handoff/` 解压副本不参与构建。用户已确认正式地图、起点及预对接目标尚未批准，本轮完成可独立验证的部分，所有候选目标保持未批准。

## 代码、构建与远程核对

开始时，顶层 Python 源码、planner.yaml、候选目标配置及两个生产 launch 与原 local_integration 安装副本一致，复现原 **78 passed**。完成本轮修复后为 **95 passed**。新增源文件和构建对应关系见 `evidence/review_20261113/` 中的审计清单；交付包内的 HANDOFF_MANIFEST.json 可核对全部文件 SHA-256。

2026-11-13 只读下载并固定以下分支，完整逐文件摘要见 `references/upstream-20261113/MANIFEST.json`：

| 分支 | 固定提交 |
|---|---|
| main | 4350449092ef54176515e9fea897b080d69cf59f |
| mdp | 826815ce2a9b41e3b05a380a00b914432ada979c |
| docs/geometry-handoff | 37b37da5e60ede9a8887dcbe3eaccab4522eff75 |
| feature/Imi-Detection | 3c510baaacbe106144855f1a41c8fac15f15aff7 |
| feature/task-manager | d4d26c81cf9d92afbd92dcfe2ae28838a105d17b |
| sushma-localisation-slam | 810d77e4d999be111c4da8be98a737dea0686d04 |

任务管理器核心与原下载快照相同；视觉节点已有明显更新；远程 SLAM 分支的两套地图文件与原下载快照字节相同。远程 mdp 仍是旧交付版本，本地 95 项测试及本轮功能没有上传。这里没有重新核实 PR #1 的审核或合并状态。

本轮另新增 docking_abort_node，收到 TIMEOUT／IDLE／DONE 时只调用 docking 禁用服务；不发布速度、不启用 docking，未确认应答时保留请求并报告 unconfirmed。这样补足当前上游 docking 不订阅任务 TIMEOUT 的接口缺口。

本轮修复了三类边界：收到任何非 NAVIGATE 任务状态时释放控制权；路径清空后清除任务桥的旧 tracking 记录；拒绝非有限位置和非单位／零四元数，避免无效位姿继续规划或行驶。新的几何工具不依赖 ROS。

## 空载、载货与余量

配置：`src/mdp_keran/config/footprint_profiles.json`。参考坐标为 base_footprint，几何来源为固定的 geometry-handoff 分支。

| 项目 | 空载 | 载货 |
|---|---:|---:|
| 固定凸包的中心外接圆半径 | 0.926499 m | 1.052856 m |
| 暂定综合工程余量 | 0.10 m | 0.10 m |
| 向上取整后的导航半径 | **1.03 m** | **1.16 m** |
| 本轮实际载货路线验收 | 未完成 | 未完成 |

0.10 m 是跟踪、定位、载荷变化等误差的暂定综合预算，尚未分项标定或证明足够。它不等于已验证的安全距离。规划时另加 `planning_resolution / sqrt(2)` 的栅格覆盖量；0.15 m 规划网格下，两种有效膨胀半径约为 1.1361 m 和 1.2661 m。不要重复加这项。

外接圆包含所提供固定凸包的任意 yaw 转动，空载资料包含脚轮转动范围；它不能保证滑移、定位漂移、载荷相对车体旋转或移动后的包络，也不是任意连续运动的实测扫掠验证。跟踪默认容差 0.08 m 不能视为实际误差上限。

生产 launch 新增 `footprint_profile:=unloaded|loaded`，默认空载；`robot_radius` 只能覆盖为不小于所选配置的值。载货配置与 `robot_radius:=1.03` 组合会在启动前被拒绝。直接运行 planner 节点或 demo 属于独立接口／测试入口，不提供生产 launch 的半径下限检查；实际导航请使用生产 launch。不要在行驶中只改参数，载荷阶段切换需要停车后按控制权协议重新启动或部署相应规划器。

## 保存地图与候选目标

`improved_test_map` 为 118×109、0.05 m，未知比例 **76.33%**；`test_map` 未知比例 **94.32%**。未知区域禁止进入、保持障碍及当前保守膨胀时，两套地图在空载／载货配置下的可用中心单元都为 **0**。

新分析在 `evidence/review_20261113/geometry/review.json`，配有两张覆盖图。这里检查的是保存的 SLAM 快照，不能代表当前实时地图，也不能通过减小尺寸、允许未知区域或删除障碍来宣告路线通过。

旧预对接 A=(0.55,0,0)、B=(0.25,0,0) 均未批准。若暂假设地图与 world 对齐，A 的叉尖已越过托盘入口约 0.20 m；B 虽有约 0.10 m 叉尖间隙，但不满足当前圆形膨胀检查。几何资料另有 world (0.15,0,0)、叉尖间隙 0.20 m 的静态候选，本轮没有把它新增为正式目标。`selected_goal` 保持 null。

## Point B 的车体目标计算

使用 `T_world_base = T_world_pallet_target × inverse(T_base_pallet)`，再用当前 `T_map_world` 变换到 map。本轮实现并测试了侧向偏移、载荷相对 yaw 及旋转地图的通用平面换算。

按资料中的托盘目的地 world (0,-1,0)，载货偏移 (0.673913,0,0)：

| 阶段 | 车体 world (x,y,yaw) |
|---|---|
| 预放置，距放置点 0.30 m | (-0.973913,-1,0) |
| 放置参考 | (-0.673913,-1,0) |
| 倒退撤叉 0.70 m 后 | (-1.373913,-1,0) |

这些都是候选计算结果，不是已批准车体目标。旧 world→map 变换仅对应仿真时间 7025.859 s 的历史快照，新报告单独标注历史候选，不将它当作当前变换。没有当前 map 变换时，通用工具的 map_candidates 返回 null。

尚需确认当前载荷偏移、是否发生移动、已知空闲走廊、转弯、放置／撤叉空间和真实过程。SLAM 中可能仍保留已搬起托盘的占用痕迹；这需要由地图和场景状态核实，本轮未删图中障碍。当前任务管理器只到 VERIFY_PICKUP→DONE，没有运输／放置阶段，因此第二段不能通过现有状态机直接宣称已联通。

## 算法与接口验证

- **95 项本地测试通过**：离线算法、地图适配、坐标、跟踪、控制权、任务桥和视觉守护。
- **确定性校验**：p=1、gamma=1，关闭未知／近障惩罚，18 张网格上 596 个可达起点的策略最短步数与同一八邻域、等步长 A* 一致；96 个不可达起点正确报告。1×5 手算值为 [97,98,99,100,0]。
- **随机校验**：每种算法、每个可达场景 1,000 次，共 6,000 次滚动。转移、奖励、折扣、随机种子和碰撞停留模型一致；记录每次 delta、独立 Bellman 残差、原始滚动及置信区间。三种场景的平均折扣回报均通过既定三标准误差诊断；窄通道 MDP 与 A* 的碰撞尝试相同，不支持“MDP 总是更好”。
- **ROS 人工地图回归**：开放和绕障成功，不可达输出 blocked_route；均使用合成运动模型。
- **最终朝向和交接回归**：位置误差约 0.07766 m，yaw 误差约 0.09764 rad；docking stub 接管期间 follower 发布次数为 0，计入零速度消息。新地图、新目标、关闭 follower、显式重新接管及行驶中释放均检查过。
- **最新真实 docking 源码接口**：使用生成的 ROS 消息、DDS 和实际 SetBool 服务，合成位姿／图像／融合健康输入。本地 follower 在对方接管期间发布次数 0；模拟融合故障停止 docking；真实 docking 包装节点在任务 TIMEOUT 后通过本地中止桥禁用；失败需显式 disable 后重置，下一段导航显式 acquire；已禁用 docking 在下一段发布次数 0。
- **最新视觉源码**：合成标记图像可产出 fork 坐标标记位姿，图像消失和节点停止会失效；输出时间戳来自测试图像。首次检测不发布 pickup_ok。本机 OpenCV 4.6 的 DetectorParameters 构造后写属性发生原生崩溃；验证脚本在版本 <4.7 时显式换用支持的 DetectorParameters_create 工厂，快照源文件未改动。这是本地运行时兼容条件，不能称为最新视觉源码无修改直接适配 Jazzy。
- **最新任务管理器**：mock_inputs=false 时验证 NAVIGATE→DOCK→TIMEOUT，以及 NAVIGATE 中超时。真实对接完成未在该任务测试中提供，超时是预期结果，不能标成完整任务成功。
- **生产 launch**：空载／载货在 enabled=false 下启动、从安装产物读取半径，并检查不安全的载货半径覆盖被拒绝。

上述新测试没有运行实际 Gazebo、真实 EKF 或真实 SLAM 路线。原先实际 Gazebo 的短距空载跟踪、相机检测和静止输入联通记录保持历史身份，不外推成本轮通过，也不假设旧进程仍在运行。

## 最新接口与控制顺序

导航继续使用 `/map`、`/drive_controller/odom`、`/goal_pose` 和原 SLAM TF 链。Sushma 的新 `/localisation/odometry/filtered` 在 **docking_odom** 私有坐标系，供局部 docking 使用；它不发布该私有 TF，不能直接替代导航的全局 odom 或当作地图目标。

最新 docking 默认 `require_navigation_release=true`，通过 `/mdp/follower/set_control=false` 等待释放应答，然后再取得速度控制权。`/docking/set_enabled=true` 的成功响应只表示激活请求被接受，必须观察 `/docking/status`；需要健康的 `/localisation/fusion_status` 和融合里程计。上游默认关闭，任务管理器目前不会自动调用启用服务。`/task/docking_done` 表示对齐阶段完成，插入另由 `/task/insertion_ok` 表示。

可选 `team_interfaces.launch.py` 同时启动 task_bridge、vision_guard 和 docking_abort。应先启动这些桥，再启动只在状态变化时发布 `/task/state` 的当前任务管理器，避免迟订阅漏掉状态。中止桥以禁用服务应答为确认；服务不可用或应答挂起时只报告停止未确认，它不是硬实时急停，也不能约束其他速度发布者。

下一段必须先调用 `/docking/set_enabled=false` 并确认禁用／释放，再使任务进入 NAVIGATE、显式 `/mdp/follower/set_control=true`，然后发送本段新目标。当前没有覆盖全部控制器的全局 mux；follower 的服务本身无法证明所有外部控制器已经停发。任务桥仍是当前 goal/path/tracking 的局部关联，不是跨进程的任务 ID 协议；需要 goal 与 path 在同一 map 坐标系，并在 NAVIGATE 后重新发送本段目标。零距离立即到达但没有 tracking/alignment 事件会保守拒绝 completion，现场流程要单独处理，不能沿用旧完成状态。

## 准确复现命令

在主要目录构建，不扫描旧交付副本：

```bash
cd ~/桌面/MDP-KERAN
source scripts/local_env.sh
colcon --log-base local_integration/log build --base-paths src \
  --build-base local_integration/build --install-base local_integration/install
source scripts/local_env.sh
```

独立测试使用隔离域；按顺序运行，停止本域其他测试程序后再启动下一项：

```bash
export ROS_DOMAIN_ID=191
PYTHONPATH="$PWD/src/mdp_keran:$PYTHONPATH" python3 -m pytest -q src/mdp_keran/test offline
python3 offline/validate_mdp.py --trials 1000 --output evidence/review_20261113/algorithm
python3 offline/compare_planners.py --output evidence/review_20261113/algorithm/paths
python3 scripts/review_navigation_geometry.py
python3 scripts/validate_team_interfaces.py
python3 scripts/validate_current_docking.py
python3 scripts/validate_launch_profiles.py
python3 scripts/validate_docking_handoff.py
python3 scripts/validate_safety.py
python3 scripts/validate_ros.py
```

最后三项沿用旧脚本，会写入原 evidence 默认路径。**本轮交付已经将旧证据恢复，新运行结果保存在 review_20261113/regenerated 下**；再次复现前请备份原证据，或在隔离副本运行。不要把历史日志的时间和本轮结果混写。

真实仿真域应与团队现有栈一致；脚本 local_env.sh 默认 87。本轮没有启用下列真实路线命令，也没有发送任何正式目标：

```bash
# Inspect current real inputs with no follower velocity publications.
ros2 launch mdp_keran navigation.launch.py use_sim_time:=true enabled:=false footprint_profile:=unloaded
# Only after map/start/goal and external ownership are approved:
# ros2 launch mdp_keran navigation.launch.py use_sim_time:=true enabled:=true footprint_profile:=unloaded
# Loaded navigation uses footprint_profile:=loaded, with a new verified envelope and route.
```

更新交付包：`python3 scripts/package_handoff.py`。包中包含源码、配置、地图来源、证据、图片和 SHA-256 清单；不包含 local_integration 构建目录或旧解压副本。

## 仍未完成与下一步输入

1. **地图／目标阻塞**：需要确认地图版本、map 坐标下起点和预对接 x/y/yaw、当前 world→map 关系，保存已知空闲覆盖。用户本轮确认这些尚未批准。
2. **真实 SLAM＋Gazebo 验收**：确认相机可见性、真实 docking 处于可接管状态，在同一运行中验收位置、最终 yaw、停发所有 follower 速度消息、失败与超时。
3. **载货与第二段**：校准综合余量、载荷变化、转弯和地图；重新测量携带偏移，验证 Point B 车体目标、放置、撤叉及控制阶段。计算候选不能代替路线或物理验收。
4. **项目最终实验**：开放、静态障碍、杂乱环境各约 20 次完整任务；静态障碍完整运输成功率 ≥80% 的目标尚未验收。现有离线 1,000 次滚动与人工地图回归不替代它。
5. **接口局限**：全局速度 mux、TF 年龄／定位协方差门控、持续回调求解的实时性、任务 ID 协议、放置区域定位和完整任务状态机仍待联调。新视觉／融合分支在本机的实际 Gazebo 运行也没有通过本轮验收。

## 主目录同步确认

已同步回 `/home/ir/桌面/MDP-KERAN` 并使用指定的 local_integration 构建布局重建。主目录实际导入路径为 local_integration/install/mdp_keran/lib/python3.12/site-packages/mdp_keran；以安装版本再次复测 **95 passed**。22 项源码／安装文件核对一致；原团队克隆保持原状态，旧解压交付副本和历史证据未改写。详见 primary_build.log、primary_installed_tests.log、primary_install_audit.json。
