# M4 Controller 对照：DWB vs RPP（含 lookahead 参数）

## 实验条件

- Ubuntu 24.04.5 + 原生 ROS 2 Jazzy，Nav2 1.3.14
- 仿真：`nav2_loopback_sim`
- 地图：`maps/course_map.pgm`（240×160，0.05 m/cell）
- 起点：HOME `(-4.70, -3.10, 0.0)`
- 终点：P3 `(4.55, 2.80, 0.0)`
- 固定 Planner：`navfn_dijkstra`
- 每种控制器连续 3 次；RViz 全程打开，截图见下

## 参数

| 组别 | 控制器 | 关键参数 |
|---|---|---|
| DWB | DWB | `config/controllers/dwb.yaml` |
| RPP 0.55 | RPP | `lookahead_dist: 0.55`（基线，`rpp_lookahead_055.yaml`） |
| RPP 0.70 | RPP | `lookahead_dist: 0.70`（改进，`rpp_lookahead_070.yaml`） |

本次 DWB 全局路径长 12.7552 m，RPP 组为 12.7543 m；差异来自起终点初始化/规划结果，量级很小。

## 结果

| 组别 | 平均导航时间 (s) | 平均实际距离 (m) | 成功率 |
|---|---:|---:|---:|
| DWB | 40.966 | 12.2044 | 3/3 |
| RPP 0.55 | 40.115 | 12.2189 | 3/3 |
| RPP 0.70 | 40.048 | 12.1361 | 3/3 |

原始数据：`results/M4/controller_probe.csv`  
对比图：`results/M4/controller_comparison.png`

## 观察

1. 三组均完成 3/3，实际行驶距离均小于全局路径长度，说明控制器会切角/平滑跟踪。
2. DWB 平均 40.97 s，RPP 0.55 为 40.12 s，RPP 0.70 为 40.05 s；RPP 略快。
3. DWB 实际距离 12.204 m，RPP 0.55 为 12.219 m，RPP 0.70 为 12.136 m；RPP 0.70 最短。
4. 相对 RPP 0.55，lookahead 0.70 将平均距离减少约 0.083 m（0.68%），时间减少约 0.067 s（0.17%）。
5. 本次只测一个起终点、每种 3 次，结论有限；正式报告可增加不同终点和更长路径。

## RViz 截图

```
results/M4/dwb_rviz.png
results/M4/rpp_rviz.png
results/M4/rpp_lookahead_070_rviz.png
```

`dwb_rviz.png` 和 `rpp_rviz.png` 已用自定义 `config/rviz_course.rviz` 重新截取：窗口最大化、地图完整居中、路径线宽加到 0.15，Nav2 面板同时可见。
