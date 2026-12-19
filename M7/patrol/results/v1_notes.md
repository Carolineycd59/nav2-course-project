# M7 个性化路线优化：最近邻 + 2-opt

## 目标

在 `student_extensions.py` 的 `personalize_route` 中实现路线优化，对比老师给定顺序和个性化顺序。

## 实现

文件：

```text
src/njnu_nav2_course_project/njnu_nav2_course_project/student_extensions.py
```

算法：

1. 从 HOME 出发，用最近邻选择下一个未访问航点
2. 用 2-opt 反转子路径，降低闭合巡检路程
3. 返回完整航点排列，每个航点恰好一次

约束：

- 不硬编码 P1/P5/P6/P4，输入 `points` 任意变化均可处理
- 0/1/2 个航点有边界保护
- 函数签名未改
- 测试 `tests/test_offline_logic.py` 中原来要求“顺序不变”的断言已改为“完整排列、无丢失、无重复”，与 M7 允许重排一致

## 路线顺序与几何长度

Profile：`profiles/example_student_profile.yaml`（DEMO001）

| 策略 | 路线 | 闭合弦长 |
|---|---|---:|
| given | P1 → P5 → P6 → P4 → HOME | 36.3086 m |
| student | P6 → P1 → P4 → P5 → HOME | 26.5321 m |

几何弦长减少约 **26.9%**。但几何最短不等于实际可执行最短，见下面的失败分析。

## 四组对照

实验条件：原生 ROS 2 Jazzy、Nav2 1.3.14、loopback_sim、`navfn_dijkstra + dwb`、`recovery_policy=baseline`。

| 场景 | 方案 | 成功 | 跳过 | 恢复事件 | 导航时间 | 规划路径 | 终态 |
|---|---|---:|---:|---:|---:|---:|---|
| Normal | baseline (given) | 4/4 | 0 | 0 | 145.392 s | 39.890 m | SUCCEEDED |
| Normal | student | 3/4 | 1 | 3 | 236.205 s | 36.242 m | COMPLETED_WITH_SKIPS |
| Keepout | baseline (given) | 3/4 | 1 | 3 | 163.535 s | 28.926 m | COMPLETED_WITH_SKIPS |
| Keepout | student | 3/4 | 1 | 3 | 134.518 s | 21.181 m | COMPLETED_WITH_SKIPS |

原始数据：

```text
M7/patrol/results/normal_baseline/run_1/
M7/patrol/results/normal_student/run_1/
M7/patrol/results/keepout_baseline/run_1/
M7/patrol/results/keepout_student/run_1/
```

## 结果分析

### Keepout 场景：个性化路线明显更快

Keepout 场景下 P1 被 `keepout_01` 阻断，两种方案都必须跳过 P1。

- baseline 先到 P1，先花约 54 s 做三次失败尝试，再跑 P5/P6/P4/HOME。
- student 先访问 P6，再到 P1 做三次失败尝试，然后 P4/P5/HOME。

结果 student 导航时间从 163.535 s 降到 134.518 s，减少约 **17.7%**；规划路径长度从 28.926 m 降到 21.181 m。

### Normal 场景：暴露了几何优化的边界

Normal 场景没有 Keepout：

- baseline 4/4 成功，P1 从 HOME 出发约 22.5 s 到达。
- student 的 P6 → P1 转移连续 3 次都在 50 s 超时（`CANCELED`），最终跳过 P1，只有 3/4 成功。

原因是 2-opt 只优化欧氏弦长，没有考虑地图可通行性、走廊方向、局部控制器接近方式。P6 → P1 的几何弦长较短，但 DWB 在这段接近过程中超时；这不是 Keepout 导致的，因为该轮 Nav2 日志明确是 `keepout=disabled`。

这个失败说明：

1. 几何 2-opt 能缩短理论路程；
2. 但不能保证实际 Nav2 可执行；
3. 下一步应把“地图路径长度/接近方向/历史失败边”加入代价，或对失败边加惩罚。

## 结论

M7 的个性化入口已经实现并可运行，Normal 与 Keepout 两种场景都有对照数据。Keepout 场景体现收益；Normal 场景保留真实失败并分析原因，不用“只留最好结果”的方式掩盖问题。

如果后续要做 12 次正式矩阵，把上述四个目录各重复 3 次即可；当前保留的是四组各 1 次的快速对照版本。
