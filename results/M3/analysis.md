# M3 Planner 对照：navfn_dijkstra vs theta_star

## 实验条件

- 系统：Ubuntu 24.04.5 LTS
- ROS 2：Jazzy（原生 `/opt/ros/jazzy`）
- Nav2：1.3.14
- 仿真：`nav2_loopback_sim`
- 地图：`maps/course_map.pgm`（240×160，0.05 m/cell）
- 起点：HOME `(-4.70, -3.10, 0.0)`
- 终点：P3 `(4.55, 2.80, 0.0)`
- 每个 Planner 连续 3 次，`use_start=true`
- 固定 Controller：DWB

## 结果

| Planner | 平均规划时间 (s) | 路径长度 (m) | 位姿数 | 成功率 |
|---|---:|---:|---:|---:|
| navfn_dijkstra | 0.0603 | 12.7543 | 509 | 3/3 |
| theta_star | 0.0401 | 12.4755 | 226 | 3/3 |

原始数据：`results/M3/planner_probe.csv`  
历史数据（含早期 RoboStack 练习）：`results/M3/planner_probe_all.csv`

## 观察

1. **规划时间**：theta_star 平均约 40 ms，navfn_dijkstra 平均约 60 ms；本次 theta_star 快约 33%。
2. **路径长度**：theta_star 为 12.4755 m，比 navfn_dijkstra 的 12.7543 m 短约 0.28 m。
3. **路径点数**：navfn_dijkstra 输出 509 个位姿，theta_star 输出 226 个；theta_star 的路径更稀疏。
4. 两者三次运行均成功，路径长度在三组重复中完全一致，说明同一地图/起终点下规划结果可复现。

## 截图

- `results/M3/navfn_dijkstra_rviz.png`：navfn_dijkstra 的 RViz 全局路径
- `results/M3/theta_star_rviz.png`：theta_star 的 RViz 全局路径

## 结论与限制

本次仅比较一个起终点、每种 3 次，结论只适用于该场景：theta_star 在该地图上更快、路径略短，但路径点更少；navfn_dijkstra 路径更密。正式报告可补充不同终点、Keepout 场景和更长时间统计。
