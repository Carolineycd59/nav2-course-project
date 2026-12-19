# 运行画面

以下是本机 Ubuntu 桌面实际运行时的窗口截图。演示与统计分开记录。

| 画面 | 说明 |
|---|---|
| [四点巡检返程](../M7/patrol/media/screenshots/nav2-return.png) | [本次日志](../M7/patrol/media/logs/node.log) 中四个点均完成，已返回 HOME。 |
| [建图过程中](screenshots/slam-progress.png) | 灰色是尚未观测的区域，红色点为当前激光扫描。 |
| [接近完成的地图](screenshots/slam-map.png) | 第 88 秒时，地图大部分边界已显示，中央通道仍留有未知格。[保存的地图](logs/slam/map.yaml) |
| [南侧走廊](screenshots/amcl-south.png) 和 [东侧走廊](screenshots/amcl.png) | AMCL 估计的位置由绿色粒子表示。红点为激光回波。 |
| [前往 P6](screenshots/keepout.png) 和 [尝试前往 P1](screenshots/keepout-p6.png) | 粉色掩膜覆盖 P1。到达 P6 后，P1 共失败三次，随后返回 HOME。[逐点记录](logs/keepout/goal_records.csv) · [恢复事件](logs/keepout/recovery_events.jsonl) |

## 截图与日志

桌面截图取自本机 Ubuntu GNOME 的 RViz 窗口，保留窗口边框。使用 GNOME 窗口截图、xwd 窗口转储或 FFmpeg 的 X11 单窗口采集，均以 PNG 格式保存。截图未经拼接或加字。回放使用合成激光数据，画面中的地图和路径由 ROS 2 节点实时发布。

[截图清单](captures.csv) 记录了本地时间、截图工具、原始分辨率和 PNG 校验值。演示数据不计入 巡检统计。

- **定位**　两张 AMCL 截图来自同一趟演示。第 61 秒截图出错，演示提前结束，留下 [75 个估计值](logs/amcl/partial.csv)。另一次完整回放发出 872 帧扫描，得到 [120 个估计值](logs/amcl/replay.csv)。用于统计的六次回放另存于 [M2](../results/M2/localization/replays/)。
- **禁行区**　第一次补拍时，掩膜服务响应超时。虽然能到达 P1，这一趟不能计作禁行区实验。[异常记录](logs/mask-not-loaded/nav.log) 单独保留。重新启动后确认两张代价地图都收到掩膜，才开始截图对应的巡检。
- **运行结束**　12 月 17 日 00:11:23 机器人回到 HOME。[该次导航日志](logs/keepout/nav.log) 第 794 行记录到达。仿真服务随后继续运行，数小时后出现心跳超时，09:58:50 导航容器退出，退出码为 −11。任务记录在此之前已写完。
