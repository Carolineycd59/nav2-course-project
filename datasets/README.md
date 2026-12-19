# 课程仿真数据

[四份原始 ROS 2 录包](rosbags/)包含定位和导航诊断记录。M2 的同源建图与定位对照取自 trial03。

历史 A/B/C 地图由课程的 synthetic_slam_publisher 按 [三组轨迹配置](../config/slam/)在线发布数据并用 SLAM Toolbox 建图。保留了[地图结果](../results/M2/)，没有对应的原始 A/B/C 录包。教师版 slam_A、slam_B、slam_C 数据包未包含在此仓库中。
