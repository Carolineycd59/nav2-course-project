# M5 多点巡检基线（given + baseline）

## 实验条件

- Ubuntu 24.04.5 + 原生 ROS 2 Jazzy，Nav2 1.3.14
- 仿真：`nav2_loopback_sim`
- Profile：`profiles/example_student_profile.yaml`（DEMO001）
- 航点：P1、P5、P6、P4 + HOME
- 路线策略：`given`（按 Profile 顺序）
- 恢复策略：`baseline`
- 未启用 Keepout（M6 才显式传 `--keepout`）

## 结果

结果目录：

```
results/M5/example_student_profile_20261204_112502/
```

`summary.json` 关键字段：

| 字段 | 值 |
|---|---|
| goal_count | 4 |
| attempt_count | 4 |
| success_count | 4 |
| success_rate | 1.0 |
| navigation_time_sec | 145.345 |
| planned_route_length_m | 39.890 |
| recoveries | 0 |
| skipped | 0 |
| returned_home | true |
| home_status | SUCCEEDED |
| mission_status | SUCCEEDED |

## 观察

1. 4 个巡检点全部成功，无重试、无跳过、无 abort。
2. 巡检结束后成功返回 HOME，`mission_status=SUCCEEDED`。
3. 本次 `recovery_events=0`，因为基线策略下没有失败；M6 才会看到 Keepout 导致的失败与有限恢复。
4. 截图 `results/M5/patrol_rviz.png` 记录了巡检过程中的 RViz：地图、机器人、代价地图、Nav2 面板和当前目标。

## 文件

```
results/M5/patrol_rviz.png
results/M5/example_student_profile_20261204_112502/goal_records.csv
results/M5/example_student_profile_20261204_112502/inspection_records.jsonl
results/M5/example_student_profile_20261204_112502/recovery_events.jsonl
results/M5/example_student_profile_20261204_112502/summary.json
```
