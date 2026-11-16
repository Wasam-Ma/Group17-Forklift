Current verified status and commands: [CONTINUATION_20261113.md](CONTINUATION_20261113.md). The material below is the historical 2026-11-10 record; use the current report for footprint profiles, updated docking interfaces and blockers.

后续控制权交接更新请优先查看 [DOCKING_HANDOFF.md](DOCKING_HANDOFF.md)。下文中的静止联调次数属于先前版本记录；最新版 enabled=false 完全不发布速度，已加入回归测试。

# 本地集成更新 — 2026-11-10

本轮只修改桌面 MDP-KERAN 和其中的独立集成副本。没有提交或推送 GitHub；桌面 Group17-Forklift 保持原状。
团队参考提交：04793ae2546325d13fd3c5736de3d15845a0f842（sushma-localisation-slam）。

## 已完成的修改

- ROS 地图输入自动选择整数合并倍数，使规划地图不超过 max_cells=2500。当前队友地图使用 3×3 合并，0.05 m → 0.15 m。
- 合并优先级为占用 > 未知 > 空闲；边缘不完整合并块设为占用。保留地图原点和旋转，输出仍为原地图坐标系中的米制坐标。
- allow_unknown 默认 false：未知格作为障碍参与膨胀。探索实验可显式开启，但未知惩罚不能保证安全。
- 暂定空载半径 1.03 m：当前已知叉臂外角约 0.927 m，加约 0.10 m 余量。它不是载货安全认证，仍需对完整碰撞几何及跟踪误差校准。
- ROS 层额外加半格对角线的膨胀余量，以保守覆盖相邻航点间直线段。0.15 m 分辨率时有效膨胀半径约 1.136 m。控制偏差仍需实测。
- live 配置 map_timeout=15 s；静态地图场景可在配置中改为 0。收到相同地图也会刷新接收时间。
- 修复无效地图之后再次收到原有效地图时无法恢复的问题；保留 invalid_map 错误状态。
- 新增本地集成启动文件，默认 enabled=false。保持 /drive_controller/odom 及现有 TF 发布结构，没有替换为 EKF 位姿或增加重复 TF。
- 本地模型兼容脚本处理 Jazzy 的 LogError、SDF 版本和中文路径 URI 问题。只调整复制出来的模型，不编辑团队源码。

## 本轮已测试

1. 全部离线、地图适配、跟踪、ROS 地图回调与坐标测试：53 passed。
2. ROS 人工地图：正常和绕障均到达；不可达输出 blocked_route，保持停车。
3. 单独 ROS 安全验证：定位超时、空路径、缺失 TF 均停车。
4. 保守包络下约 2 m 通道被判定不可达；更宽绕障用例通过。测试同时覆盖 MDP 和 A*。
5. MDP、Jazzy 兼容叉车、定位包均成功构建。slam_toolbox、robot_localization 已安装。
6. Gazebo + 真正传感器话题 + SLAM + EKF + MDP 静止联调通过：30 s 收到 128 条 scan、319 条原始里程计、384 条滤波里程计、4 条地图；TF map→base_footprint 可用，MDP 等待目标，528 条控制消息全部为零。这个测试不是自主导航验收。
7. 两张队友保存地图均可解析及降采样；在未知禁行和当前包络下，均为 0 个可通行车体中心格。

实际记录以 evidence/local_integration 中 JSON 和日志为准。Gazebo 在工具只读环境中出现默认日志目录不可写提示，但第二次联调正常运行；结束时的 SIGINT 为测试脚本主动关闭；最后一次关闭日志还出现 launch adapter 重复关闭异常，发生在通过检查之后，启动/运行通过不代表关闭流程已经无告警。

## 当前限制与下一步

- test_map 未知约 94.32%；improved_test_map 未知约 76.33%。已探索空间不能容纳当前保守包络。需要扩大建图覆盖，或基于真实碰撞几何验证更精确的车体模型；不能为了生成路径随意调小半径。
- 圆形包络可能拒绝实际可通过的窄通道。要利用车身长宽及方向，需要后续引入朝向状态/足迹碰撞检查，不能把当前二维位置 MDP 当成完整运动学规划器。
- 更新后的路径会在末尾追加原始目标坐标并完成最终 yaw 对齐；仍不能用栅格导航代替托盘精确对接控制。
- 本轮尚未完成真实 SLAM 地图上的自主绕障、地图封路后恢复行驶、载货跟踪或托盘搬运。此前短距离 Gazebo 跟踪证据是旧配置、人工地图的历史结果，不代表新包络已通过行驶验证。
- 同步建图处理/求解会阻塞规划回调；独立跟踪节点会在路径过期后停车。未宣称实时性能，后续需计时并决定异步求解、局部规划或热启动。
- 本地接口组合已接通；EKF 仍不发布 odom→base TF，SLAM 使用控制器的原始里程计 TF。修改定位主链前必须统一 TF 所有权。

## 构建和启动

依赖（本机已安装）：

```bash
sudo apt install ros-jazzy-slam-toolbox ros-jazzy-robot-localization
```

本地团队分支已下载到 local_integration/team-slam。其他机器需要先只读克隆相同分支，或给构建脚本传入已有检出目录。

```bash
cd ~/桌面/MDP-KERAN
bash scripts/build_local_integration.sh
source scripts/local_env.sh
ros2 launch mdp_keran local_integration.launch.py gui:=true enabled:=false
```

此命令启动叉车、传感器、SLAM、EKF 和规划跟踪节点，但不允许自动行驶。调试终端同样先 source scripts/local_env.sh，默认 ROS_DOMAIN_ID=87。
先确认地图可通行区域、起终点和安全包络，再单独安排 enabled:=true 的行驶测试。不要同时运行人工 fixture 和真实模型，避免重复发布地图/里程计。

仅启动导航（已有仿真/定位运行时）：

```bash
ros2 launch mdp_keran navigation.launch.py use_sim_time:=true algorithm:=mdp enabled:=false
```

输入：/map（OccupancyGrid，可靠/持久），/drive_controller/odom（Odometry），/goal_pose（PoseStamped，必须有正确 frame_id）。
输出：/mdp/path（Path），/mdp/status（String），/drive_controller/cmd_vel（TwistStamped）。
地图原始数组使用 ROS row-major、y 递增；单元坐标为 (x,y)。PGM 图像顶行是高 y，审查脚本读取时翻转行。原点为地图栅格边界，航点为格中心。

## 重现测试

```bash
cd ~/桌面/MDP-KERAN
source scripts/local_env.sh
export PYTHONPATH="$PWD/src/mdp_keran:$PWD/offline:$PYTHONPATH"
python3 -B -m pytest -s -p no:cacheprovider offline src/mdp_keran/test -q
python3 scripts/audit_saved_maps.py local_integration/team-slam/maps
python3 scripts/validate_ros.py
python3 scripts/validate_safety.py
python3 scripts/validate_live_inputs.py
```

最后一项自行启动并关闭无界面的真实仿真，执行时不要有另一套同域仿真运行。人工 ROS 用例也应单独运行。

## 证据

- evidence/ros_validation.png：正常、绕障、不可达案例图（本轮重新运行）。
- evidence/ros_results.json：人工 ROS 场景记录。
- evidence/local_integration/live_inputs.json、live_inputs.log：真实静止联调。
- evidence/local_integration/saved_maps.json、*_audit.png：队友地图检查。
- evidence/local_integration/regression.log、safety.log、build.log：测试及构建。

local_integration/ 为本机下载、缓存与构建目录，已加入 .gitignore，不纳入交付压缩包。交付包不包含队友模型；需按上述方法提供团队检出。没有录制视频，本轮提供图片、JSON 和终端日志。
