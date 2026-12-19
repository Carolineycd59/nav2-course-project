# ROS 2 Jazzy 原始仿真录包

每个目录包含原始 MCAP 和 metadata.yaml，读取时保留两者。以下是实际读取到的消息数。

| 目录 | 总消息数 | 用途 |
|---|---:|---|
| [trial03](trial03/) | 4596 | M2 正式定位记录，872 帧扫描和 127 条 AMCL 位姿，供同源建图和定位对照使用 |
| [trial01](trial01/) | 4002 | 定位试跑，825 帧扫描和 87 条 AMCL 位姿 |
| [trial02](trial02/) | 1110 | 短时试跑，277 帧扫描，未记录到 AMCL 位姿 |
| [p6_p1](p6_p1/) | 26162 | P6 到 P1 导航诊断，含规划路径、局部代价地图、速度、里程计和 TF |

在仓库根目录执行。回放前确保所选 ROS 域没有导航或控制节点。原包带有历史 TF，p6_p1 还含速度指令。

```bash
source /opt/ros/jazzy/setup.bash
(cd datasets/rosbags && sha256sum -c SHA256SUMS)
ros2 bag info datasets/rosbags/trial03
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=68 ros2 bag play datasets/rosbags/trial03 --clock
```

复查 M2 输入时直接从原包提取，避免把旧定位结果重新送入算法。

```bash
out=$(mktemp -d)
python3 scripts/research/extract_localization.py datasets/rosbags/trial03 "$out"
echo "$out"
```

[输入记录](../../results/M2/localization/input.json)保存了 trial03 的来源哈希。inputs.npz 为回放输入，truth.npz 只用于误差评估。试跑数据不计入正式对照。
