# M6 Keepout 阻断与恢复

## 实验条件

- Ubuntu 24.04.5 + 原生 ROS 2 Jazzy，Nav2 1.3.14
- 仿真：`nav2_loopback_sim`
- Profile：`profiles/example_student_profile.yaml`（DEMO001）
- Keepout：`maps/keepout/keepout_01.yaml`
- 被阻断航点：P1 `(-4.60, 2.80)`
- 航点顺序：P1 → P5 → P6 → P4 → HOME
- 恢复策略：`baseline`，`max_retries=2`
- 巡检超时：`50 s`

## 先修了一个 Keepout 话题 bug

原配置把 `/keepout_filter_mask` 和 `/keepout_costmap_filter_info` 写成了相对话题名，而 costmap 位于 `/local_costmap/...`、`/global_costmap/...` 命名空间，导致：

```text
KeepoutFilter: Filter mask was not received
```

遮罩实际没有进入代价地图，P1 不会被挡住。已改为绝对话题名：

```text
config/keepout_enabled.yaml
config/nav2_base.yaml
src/njnu_nav2_course_project/launch/course_keepout.launch.py
```

修复后验证：

```text
/keepout_filter_mask
Publisher count: 1
Subscription count: 2

/keepout_costmap_filter_info
Publisher count: 1
Subscription count: 2

/local_costmap/local_costmap
keepout_filter.filter_info_topic = /keepout_costmap_filter_info
```

## 结果

结果目录：

```text
results/M6/example_student_profile_20261204_121937/
```

| 航点 | 状态 | attempt | 决策 |
|---|---|---:|---|
| P1 | FAILED | 1 | retry |
| P1 | FAILED | 2 | retry |
| P1 | FAILED | 3 | skip |
| P5 | SUCCEEDED | 1 | complete |
| P6 | SUCCEEDED | 1 | complete |
| P4 | SUCCEEDED | 1 | complete |
| HOME | SUCCEEDED | 1 | complete |

`summary.json` 关键字段：

| 字段 | 值 |
|---|---|
| goal_count | 4 |
| attempt_count | 6 |
| success_count | 3 |
| success_rate | 0.75 |
| navigation_time_sec | 162.780105 |
| planned_route_length_m | 28.92578 |
| replans | 2 |
| recoveries | 2 |
| recovery_events | 3 |
| skipped | 1 |
| aborted | false |
| returned_home | true |
| home_status | SUCCEEDED |
| mission_status | COMPLETED_WITH_SKIPS |

## recovery_events

共 3 条，全部保留：

```json
{"goal":"P1","attempt":1,"requested_action":"retry","effective_action":"retry","guard_applied":false}
{"goal":"P1","attempt":2,"requested_action":"retry","effective_action":"retry","guard_applied":false}
{"goal":"P1","attempt":3,"requested_action":"skip","effective_action":"skip","guard_applied":false}
```

## 观察

1. P1 位于 Keepout 区域内，全局规划器找不到可行路径；每次约 18 s 返回失败，没有触发 50 s 超时。
2. 前两次失败按 baseline 策略重试，每次重试前执行 `clearAllCostmaps`；第三次达到 `max_retries=2` 后跳过。
3. P5、P6、P4 均一次成功；最后成功返回 HOME。
4. 终态明确：`COMPLETED_WITH_SKIPS`，不是卡死或 abort。
5. `guard_applied=false` 说明三次决策都在 `max_retries` 允许范围内，契约守卫生效但没有额外拦截。

## 可视化

- `results/M6/keepout_rviz.png`：RViz 截图，显示地图、机器人、代价地图和 Keepout 区域。
- `results/M6/keepout_map.png`：根据地图和 `keepout_01.pgm` 生成的可视化，红色区域为 Keepout，红色 X 为被阻断的 P1，蓝色虚线为巡检路线。

## 文件

```text
results/M6/example_student_profile_20261204_121937/goal_records.csv
results/M6/example_student_profile_20261204_121937/inspection_records.jsonl
results/M6/example_student_profile_20261204_121937/recovery_events.jsonl
results/M6/example_student_profile_20261204_121937/summary.json
results/M6/analysis.md
```
