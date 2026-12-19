# ROS 2 移动机器人实验

Ubuntu 24.04 · ROS 2 Jazzy · Nav2 · SLAM Toolbox

## M0–M6 基础实验

| 阶段 | 实验内容 | 记录与结果 |
|---|---|---|
| [M0](results/M0/) | ROS 2 环境、话题、动作和坐标变换 | [版本](results/M0/versions.txt) · [TF 树](results/M0/tf_frames.pdf) · [RViz](results/M0/M0_rviz_full.png) |
| [M1](results/M1/) | 单目标导航 | [P1](results/M1/P1.log) 和 [P3](results/M1/P3.log) 到达，另有[障碍物内目标失败记录](results/M1/wall_goal.log) |
| [M2](results/M2/) | SLAM 建图和 AMCL 定位 | [五组地图](results/analysis/maps.csv) · [原始录包](datasets/rosbags/) · [同源回放](results/M2/paired_slam/) · [定位误差](results/analysis/localization.csv) |
| [M3](results/M3/) | NavFn Dijkstra 和 Theta* 各 3 次 | [原始数据](results/M3/planner_probe.csv) · [规划时间与路径长度](results/analysis/planner.csv) |
| [M4](results/M4/) | DWB 和两种前视距离的 RPP 各 3 次 | [控制器数据](results/M4/controller_probe.csv) · [对比图](results/M4/controller_comparison.png) |
| [M5](results/M5/) | 四点巡检、执行任务并返航 | [完成 4/4，导航用时 145.35 秒](results/M5/example_student_profile_20261204_112502/summary.json) |
| [M6](results/M6/) | P1 禁行，重试两次后跳过并返航 | [恢复事件](results/M6/example_student_profile_20261204_121937/recovery_events.jsonl) · [禁行区](results/M6/keepout_map.png) |

## M7 课程地图实验

[巡检排序](M7/patrol/) · [对照数据](M7/controls.md)

## 前沿仿真

[NavRL 八机动态避障](extensions/navrl/) · [交叉场景截图](extensions/navrl/results/cross-end.png) · [轨迹回放](extensions/navrl/results/NavRL.mp4) · [20 张地图对照数据](extensions/navrl/results/repeated/summary.csv) · [逐图对照](extensions/navrl/results/repeated/cross-paired.png)

这里使用论文作者提供的预训练策略和二维演示环境，通过 ROS 2 话题交换观测与速度。

## 运行与核查

[课程实验步骤](scripts/research/) · [课程截图与日志](media/)
