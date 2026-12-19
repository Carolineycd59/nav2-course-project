# Results
M0–M6 原始记录按阶段存放。[M7](../M7/) 按算法整理，M7 子目录保留课程入口。`prepare_project.sh` 会创建阶段目录。

巡检任务的 `success_rate` 只统计 Profile 分配的 4 个巡检点，重试不会重复计数，HOME 不进入分母；`returned_home` 单独记录。`recovery_events.jsonl` 用于还原 M6/M7 的有限恢复时序。

不要把大型 rosbag、`build/`、`install/` 或 `log/` 提交到公共仓库。
