# 预对接候选点检查 — 2026-11-11

本次只通过 GitHub GET 接口下载数据，在桌面 MDP-KERAN 中添加检查代码。未修改、提交或推送队友仓库。

## 下载来源与本地位置

- 分支：sushma-localisation-slam
- 提交：3ba6fa298aa2ef6d7e1377940ce4ba2c6af71b25
- 本地目录：maps/sushma-2026-11-11-3ba6fa29/
- 四个地图文件原样保存；DOWNLOAD_MANIFEST.json 记录来源提交、Git blob SHA 和 SHA256。
- reference/ 原样保存队友新增的 pallet_annotations.py 与 pallet_annotations.rviz，供核对标注。它们只是标注，不是坐标标定结果。

本次下载的 improved_test_map 实际为 118×109，0.05 m/格，原点 (-2.936,-2.484)，yaw=0。它与队友先前提到的实时 119×108 地图尺寸不同；本报告只代表此次下载的保存地图。未知格 9817/12862，约 76.33%。保守降采样为 40×37、0.15 m/格。

## 检查结论

不能将 A 或 B 直接设为正式导航目标。它们的中心格均为空闲，但在未知禁行和当前安全包络下，两者都被膨胀规则阻挡；整张图目前为 0 个可通行车体中心格。

| 指标 | A：(0.55,0,0 rad) | B：(0.25,0,0 rad) |
| --- | --- | --- |
| 原始地图中心格 | 空闲 (69,49) | 空闲 (63,49) |
| 合并地图中心格 | 空闲 (23,16) | 空闲 (21,16) |
| 精确目标点至最近未知格边界 | 约 0.229 m | 约 0.050 m |
| 当前原始圆形包络半径 | 1.03 m | 1.03 m |
| 含半格对角线后的规划膨胀半径 | 约 1.136 m | 约 1.136 m |
| 膨胀后目标格 | 阻挡 | 阻挡 |
| 条件性叉尖至托盘入口间距 | -0.20 m，已越过入口平面 | +0.10 m |
| 条件性圆形包络至托盘轮廓间隙 | -0.33 m | -0.03 m |
| 正式目标选择 | 未选定 | 未选定 |

几何计算的前提：Gazebo 布局已正确对齐 map；托盘中心 (1.55,0)，长宽 0.6×0.8 m，yaw=0；入口前缘 x=1.25；机器人叉尖相对 base_footprint 向前约 0.90 m。A 的叉尖 x=1.45，会越过前缘约 0.20 m。这不等于必然撞击，因为托盘有叉孔，但不应作为未经精确对接就执行的普通导航停车点。B 物理上更靠后，但当前安全模型仍不接受。

未知格表示尚未确认的空间，不代表一定有实物障碍。地图覆盖不足与车体包络过于保守均可能导致拒绝；不能为制造一条路线随意降低半径或把未知格改成空闲。

## 视觉检查的范围

按模型低升降位置和相机几何计算：

- camera2 到标记的前向距离约 A=0.358 m、B=0.658 m，标记中心在理论视场内。
- camera1 在该模型中安装较高且水平朝前，两个候选点的标记中心均在理论垂直视场外。
- 这些只是理想几何推断，没有检查遮挡、标记完整角点、实际图像和检测结果，不能当成 ArUco 可见性验收。
- 视觉队员应使用实际运行的相机/升降配置测试，并核对标记边长（模型为 0.10 m；先前视觉代码默认 0.05 m）。

## 已补充的本地代码

- src/mdp_keran/config/predocking_candidates.json：保存 A/B、来源提交和未确认项，selected_goal=null。
- src/mdp_keran/mdp_keran/predocking.py：几何间距、未知区域距离、相机中心视场、地图膨胀与可选 MDP/A* 可达性检查。
- scripts/check_predocking.py：生成 JSON 和候选点叠加图，只读检查，不发布目标或速度。
- src/mdp_keran/test/test_predocking.py：8 项新增测试通过，包括 A/B 几何、旋转地图、车体跨未知格和禁止自动选目标。

没有提供实际机器人起始 map 位姿，所以本次没有冒用 (0,0) 作为起点，也没有声称完成真实路线测试。输入实际起点后，检查器可以用相同占用/膨胀模型运行 MDP 与 A*。

## 运行命令

```bash
cd ~/桌面/MDP-KERAN
source scripts/local_env.sh
python3 -B scripts/check_predocking.py
```

有实际起点时，将 START_X、START_Y 替换为 map 坐标中的数值：

```bash
python3 -B scripts/check_predocking.py --start START_X START_Y
```

可用 --map /绝对路径/地图.yaml 检查之后更新的地图。输出到 evidence/predocking_candidates/。此脚本不是 follower 的运行命令，不会让小车移动。

## 下一步需要与队友确认

1. 确认 Gazebo world 与 SLAM map 的位置/朝向关系；Marker 的 frame_id='map' 本身不证明对齐。
2. 补充机器人起始 map 位姿，扩大接近路线周围的已知空闲覆盖，并重新保存地图。
3. 与建模和 docking 队员校准空载包络、定位/跟踪余量和停车距离，再讨论比 B 更靠后的候选点。尚不批准任何新增坐标。
4. 在确认坐标后检查托盘是否被占用地图表达；低矮托盘可能需要额外障碍表达，不能仅依赖二维激光建图。
5. 视觉队员验证 ArUco，随后才运行正式路线、最终 yaw 对齐及 docking_ready 控制权交接测试。

可以给队友回复：

> Thanks, I downloaded the maps and checked both candidates. Their centre cells are free, but both are blocked after applying the current conservative footprint and unknown-space policy. A would also put the fork tips about 0.20 m past the pallet entry plane, assuming the Gazebo-to-map alignment is correct. B is a better starting point for discussion, but is still not acceptable under the current safety settings. Could we verify map-frame alignment and the robot's starting pose, expand the known-free approach area, and agree a farther-back stopping point with the docking teammate? We also need an actual ArUco visibility check before selecting the final goal.
