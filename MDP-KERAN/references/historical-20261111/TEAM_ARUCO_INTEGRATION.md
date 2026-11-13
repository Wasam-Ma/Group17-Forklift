# ArUco 与任务管理器本地联调 — 2026-11-11

本轮对 GitHub 仅执行 GET 读取。没有修改、提交、推送或更新任何远端 PR。所有新增代码、运行记录和依赖副本均位于桌面 MDP-KERAN。

## 已确认的队友版本

- 视觉分支 feature/Imi-Detection：baf343587b1110968d78237403126b6c73fe5dea。
- 任务管理器 feature/task-manager：d4d26c81cf9d92afbd92dcfe2ae28838a105d17b。
- references/team-interfaces-20261111/ 保存队友原件与 MANIFEST.json；每个文件通过 SHA256 校验。references/COLCON_IGNORE 防止默认构建重复发现参考包。

新版视觉已经使用 camera2、标记边长 0.10 m、ID17，并输出 /aruco/visible（Bool）和 camera2_optical_frame→aruco_marker_17 TF。之前相机/尺寸配置缺口已修正。

## 本地新增功能

### 导航完成信号适配

新增 task_bridge 节点：当前任务处于 NAVIGATE，收到本轮目标及终点一致的 /mdp/path，观察到本轮 tracking/aligning_goal 后，才将 docking_ready 转为 /task/navigation_done=true。

- /mdp/task_bridge_status 输出等待目标、等待匹配路径、跟踪及完成状态。
- 完成 Bool 只在本轮 NAVIGATE 中重发；进入新状态或收到新目标会清除旧完成。
- 不把历史保留的 docking_ready、错误终点路径或视觉可见信号当成导航完成。
- 首版保守要求本轮跟踪事件；初始已在目标且没有跟踪事件的零长度路线不会直接宣告完成，需要额外状态确认。
- 任务管理器必须 mock_inputs:=false，否则默认模拟输入会自动越过导航/docking 阶段。
- 新 follower 监听 /task/state。任务进入 DOCK、CONFIRM_INSERTION、LIFT、VERIFY_PICKUP、DONE、TIMEOUT 等状态时释放导航控制；非 NAVIGATE 状态拒绝重新取得导航控制。
- 这不是通用速度仲裁器。独立 docking 控制器也需要在超时/退出时释放速度话题。

### 视觉新鲜度检查

新增 vision_guard 节点：检查 /aruco/visible 的接收时效和 marker TF 的时间、数值与坐标链。

| 输出 | 类型 | 含义 |
| --- | --- | --- |
| /mdp/aruco_valid | Bool | 可见信号及时且 marker TF 新鲜、有效 |
| /mdp/aruco_status | String | fresh_marker_transform、marker_not_visible、visibility_timeout、missing_marker_tf、stale_marker_tf 等 |
| /mdp/pallet_marker_pose | PoseStamped | 标记位姿，默认转换到 fork_carriage_link，可配置 target_frame=map |

这是标记位姿，不是托盘中心；转换托盘中心/入口还需正确的标记安装外参。可见/位姿有效也不等于插入或拾取成功。Guard 不发布速度，不实现 docking，也不自动批准 A/B 候选点。

## 已实际执行的验证

1. 全部回归测试：78 passed，包含原 68 项和新增接口、旧完成拒绝、任务状态控制权及视觉超时测试。
2. mdp_keran 和队友原版 group17_task_manager 构建通过。
3. 队友原版 ArUco 代码处理合成标记图：检测 ID17、生成 fork 坐标系位姿；空白图令标记失效；停止图像后 Guard 超时失效。只关闭 OpenCV 显示窗口，未修改检测、PnP 或 TF 代码。
4. 真实 Gazebo 静止相机：初始位置收到 10 帧实际 camera2 图像，原版检测器识别标记，Guard 得到 fork_carriage_link 下约 [0.9461,0.00275,0.00409] m 的标记位姿。未发布目标或行驶指令，未进行升降。这不是标记位姿精度验收。
5. 原版任务管理器 + 我们的生产规划/跟踪/适配节点，使用明确标注的人工地图和运动学车体：真实导航完成信号推动 NAVIGATE→DOCK；缺少 docking_done 后进入 TIMEOUT，follower 保持静默。没有模拟 docking 成功。
6. 同一原版任务管理器在导航移动中超时：NAVIGATE→TIMEOUT，follower 发送最终停止并释放控制，此后不再发布速度。

证据位于 evidence/team_interfaces/：unit_tests.log、build.log、task-build.log、terminal.log、vision.json、mission_bridge.json、navigation_timeout.json、gazebo-camera.json、actual_camera2.png、vision_watchdog.png 等。

## 必须反馈给队友的问题

1. 视觉原版首次检测到标记就发布一次 /task/pickup_ok=true，并把 pickup_verified 永久设为 true。本轮在没有升降的真实 Gazebo 测试中也观测到该事件。这不能验证托盘已举起；若在任务管理器进入 VERIFY_PICKUP 前发生，该一次性事件还会被任务管理器丢弃，后面可能超时。
2. TF 时间戳使用检测回调时刻，而不是图像采集 header.stamp，fork 相机 TF 查询也是最新时刻。移动中需要按图像时刻转换并检查检测延迟；当前 Guard 的 TF 新鲜度检查不能证明采集时间正确。
3. 原版检测器查询了 fork→camera TF，但未使用查询结果转换位姿；广播的父坐标系仍是 camera2_optical_frame。本地 Guard 通过完整 TF 链补充 fork/map 输出。
4. 未看到实际 docking 速度控制器或真实 docking_done/insertion_ok 的产生逻辑；ArUco 检测不替代这些模块。任务管理器 v1 的这几个接口仍是待真实接入。
5. 任务管理器目前不会直接消费 blocked_route 来立即结束任务，只会等待导航超时；follower 本身会因空路径停车。
6. 原版 package.xml 尚未完整声明 cv_bridge、OpenCV、SciPy、tf2_ros、std_msgs 等检测依赖；本机已具备，其他机器需补齐。

## 现在能推进什么

可以继续：真实视觉输入测试、marker→fork/map 位姿读取、导航完成到任务管理器的衔接、检测失效和任务超时测试。

仍未完成：map/world 对齐、真实起点与正式预对接目标、足够已知空闲覆盖、校准车体包络、A/B 真实路线验收、移动中 ArUco 位姿精度、视觉 docking、插入和升降后真实拾取验证。当前静止标记可见不代表 A/B 均可用。

MDP Bellman 方程无需因 ArUco 接入而改写；当前工作重点是给规划器提供正确地图/目标，并可靠完成阶段切换。

## 构建命令

```bash
cd ~/桌面/MDP-KERAN
source scripts/local_env.sh
colcon --log-base local_integration/log build --base-paths src --build-base local_integration/build --install-base local_integration/install
colcon --log-base local_integration/task-log build --base-paths references/team-interfaces-20261111/task-manager/src/group17_task_manager --build-base local_integration/task-build --install-base local_integration/task-install
source scripts/local_env.sh
```

本机可用依赖：ROS Jazzy、cv_bridge、OpenCV 4.6（含 aruco）、SciPy 1.11、NumPy。其他机器的检测测试依赖可用 apt 安装 ros-jazzy-cv-bridge、python3-opencv、python3-scipy。

## 独立测试命令

```bash
cd ~/桌面/MDP-KERAN
source scripts/local_env.sh
export PYTHONPATH="$PWD/src/mdp_keran:$PWD/offline:$PYTHONPATH"
ROS_DOMAIN_ID=94 python3 -B scripts/validate_team_interfaces.py
```

上述测试使用生产 ROS 节点 + 标注为人工的输入，不启动真实 Gazebo。会检查预期 TIMEOUT，不能把它描述为完整任务成功。

真实 Gazebo 静止相机测试会自行启动并关闭仿真：

```bash
ROS_DOMAIN_ID=95 GZ_PARTITION=keran_stationary_aruco python3 -B scripts/validate_gazebo_aruco.py
```

不要在相同 ROS 域重复启动第二套仿真或真实小车控制器。测试关闭 Gazebo 时可能有 SIGTERM 升级告警；判定依据是明确记录的运行结果。

## 接入已有仿真时的命令

各终端先 cd 到 MDP-KERAN 并 source scripts/local_env.sh，保证 ROS_DOMAIN_ID 与已有仿真一致。先运行下面的适配节点，再启动任务管理器和导航，最后发布已经确认的目标。

```bash
ros2 launch mdp_keran team_interfaces.launch.py use_sim_time:=true
```

任务管理器使用真实输入模式：

```bash
ros2 launch group17_task_manager task_manager.launch.py mock_inputs:=false use_sim_time:=true
```

导航节点另一个终端启动：

```bash
ros2 launch mdp_keran navigation.launch.py use_sim_time:=true enabled:=true
```

运行队友原版检测器时，先将未经验证的拾取输出隔离，等待视觉队员修正真正拾取验证逻辑：

```bash
python3 references/team-interfaces-20261111/vision/src/group17_forklift/tools/aruco_node.py --ros-args -p use_sim_time:=true -r /task/pickup_ok:=/vision/unverified_pickup_ok
```

这条原版命令需要桌面图形环境，因为节点调用 cv2.imshow。自动测试脚本只屏蔽显示函数。缺少 docking/真实拾取模块时，任务超时是预期结果。不要为演示成功手工发布虚假的完成事件。

如果已有 SLAM 完整 TF 链，想查看标记在 map 中的测量位姿，可将适配启动参数改为 target_frame:=map。尚未完成标记外参和 map 对齐验证前，不要把该位姿直接设为机器人停车目标。
