# NavRL 八机避障实验

[20 张地图汇总](results/repeated/summary.csv) · [种子 0 数据](results/summary.csv) · [双场景轨迹回放](results/NavRL.mp4) · [ROS 2 通信记录](results/ros.jsonl)

## 20 张地图的配对实验

[逐次数据](results/repeated/by_seed.csv) · [配对差值](results/repeated/paired.csv) · [四组分布](results/repeated/overview.png) · [交叉组逐图对照](results/repeated/cross-paired.png) · [全部轨迹](results/repeated/trajectories.npz)

种子 0 至 19 分别生成 100 个圆形障碍物的位置和半径。每张地图运行四次，起点、策略权重和时间限制相同。邻机状态置零时保留静态激光输入。批量实验采用 CPU 直接推理和均值动作，种子 0 另有两组 ROS 2 完整输入记录。

| 目标 | 邻机状态 | 到达台次 | 八机到齐的地图数 | 最小机间中心距（m） | 静态越界地图数 |
|---|---|---:|---:|---:|---:|
| 平行 | 保留 | 160/160 | 20/20 | 2.613 ± 0.214 | 1/20 |
| 平行 | 置零 | 160/160 | 20/20 | 1.714 ± 0.848 | 0/20 |
| 交叉 | 保留 | 133/160 | 3/20 | 0.231 ± 0.115 | 12/20 |
| 交叉 | 置零 | 160/160 | 20/20 | 0.036 ± 0.048 | 0/20 |

先在每次运行中取全程最小机间距，再对 20 张地图计算均值和样本标准差。任一机器人中心至静态障碍边界的有符号余量小于零即计该图越界。平均行程包含超时机器人的已行驶距离。配对差值按同图保留组减置零组计算，到达率差值单位为百分点。

交叉组保留邻机状态后，20 张地图的最小机间距均增大，最小静态边界余量均减小。17 张地图到达数量下降，3 张持平。该结果限于当前地图生成方式和预训练策略。

## 种子 0 的运行记录

在同一张有 100 个圆形障碍物的地图上，8 台机器人从南侧出发。第一组各自向北到达对应目标，第二组把目标左右调换，迫使多条路线交叉。每组再将邻机状态输入置零一次，保留激光观测和策略权重。

| 目标排列 | 邻机状态 | 30 秒内到达 | 最小机间中心距 | 轨迹中心到静态障碍边界的最小余量 |
|---|---|---:|---:|---:|
| 平行 | 开启 | 8/8 | 2.656 m | 0.138 m |
| 平行 | 置零 | 8/8 | 2.503 m | 0.160 m |
| 交叉 | 开启 | 7/8 | 0.175 m | −0.049 m |
| 交叉 | 置零 | 8/8 | 0.048 m | 0.138 m |

交叉组开启邻机状态后，机间距增大，但第 1 台超时，第 6 台的中心轨迹进入了静态障碍物。两种情形不能仅按到达数量判断安全性。距离按相邻采样位置之间的线段计算，机间距按两条线段同步插值求最小值。演示采用质点运动学，没有刚体碰撞响应。本节对应地图种子 0。

![交叉目标运行至 17.1 秒的 RViz 窗口](results/rviz/rviz-cross-171.png)

[六张 RViz 原始截屏](results/rviz) · [最近相遇记录](results/encounters.csv) · [距离曲线](results/cross-distances.png)

交叉组的最近相遇发生在 14.04 s，2 号与 8 号相距 0.175 m。屏蔽邻机状态后，最近的一对变为 3 号与 6 号，在 11.21 s 相距 0.048 m。两次最小值来自不同的机器人对。完整输入组的静态越界发生在更早的 3.9 s，6 号中心进入第 62 个障碍物边界内约 4.9 cm。编号从 1 开始，时间由 0.1 s 步间插值得出。


## 实验范围

采用 Xu 等发表于 IEEE RA-L 2025 的 [NavRL](https://ieeexplore.ieee.org/document/10904341) 的[官方轻量示例及权重](https://github.com/Zhefan-Xu/NavRL/tree/3725bcc2e7c1be4ecf1455d922299ae85042603a/quick-demos)，遵循 [MIT 许可](LICENSE)。保留上游三个演示脚本、环境、Agent 和 PPO 网络。在 utils.py 中为两处 torch.cross 显式指定最后一维，避免恰有 3 个邻机时误用批次维度导致非有限值。

本实验在 CPU 上运行预训练策略，使用平面速度指令，未开展 Isaac Sim 训练、三维飞行动力学或完整安全过滤器复现。固定步长 0.1 s，300 步，距目标小于 0.3 m 计到达。随机目标组到达后重新采样目标。单机及屏蔽组由 Python 直接运行。八机完整输入组额外用 ROS 2 Jazzy 验证，在同一进程中用两个节点逐次交换观测和速度。保留上游按机器人编号依次更新的顺序。两组 ROS 轨迹与直接推理的对应位置一致。results 根目录的场景截屏来自 Qt 窗口，MP4 来自 ROS 轨迹回放。

## 复跑

Ubuntu 24.04，Python 3.12，ROS 2 Jazzy，Qt5。进入本目录，先准备 CPU 环境。回放编码需要 ffmpeg。

```bash
source /opt/ros/jazzy/setup.bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python3 -m pip install torch==2.6.0 --index-url https://download.pytorch.org/whl/cpu
python3 -m pip install -r requirements.txt
export CUDA_VISIBLE_DEVICES="" OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 check.py results
mkdir -p run
cd run
MPLBACKEND=Agg python3 ../bench.py
MPLBACKEND=QtAgg python3 ../ros_demo.py
MPLBACKEND=QtAgg python3 ../ros_demo.py --cross
python3 ../check.py .
python3 ../replay.py
```

每个场景的 JSON 保存到达步数、长度与间距，NPZ 保存逐步位置、目标和障碍物。带 _ros 后缀的文件另存指令序号和二维速度。视频中平行组到齐后定格，交叉组继续至 30 秒。

## RViz 实时显示

在本目录打开第一个终端，加载 ROS 2 后运行 `rviz2 -d "$PWD/NavRL.rviz"`。第二个终端沿用上面的 Python 和 ROS 环境，在 run 目录运行以下命令。两个终端应使用相同的 ROS_DOMAIN_ID 和发现范围。

```bash
MPLBACKEND=Agg python3 ../ros_demo.py --rviz
MPLBACKEND=Agg python3 ../ros_demo.py --rviz --cross
MPLBACKEND=Agg python3 ../encounters.py .
```

世界节点向 /navrl/observation 发送观测，策略节点通过 /navrl/velocity 返回速度。世界节点更新位置并发布 /navrl/markers。RViz 只负责显示。方块代表起点，圆环代表目标，带编号的球代表当前位置，图标大小不表示碰撞半径。截图文件名中的 97 和 171 对应 9.7 s 和 17.1 s，end 对应平行组 19.1 s 或交叉组 30.0 s。设置 NAVRL_CAPTURE=1 可在截图时刻暂停两秒。

距离曲线按每个时间步内的最小值绘制，圆点标出整段轨迹的最小值。第二幅曲线的零线表示静态障碍物边界。曲线使用 bench.py 的完整 30 s 数据，包括停止移动后的时间步。

## 批量复跑

在本目录使用上面的 Python 环境。绘图使用 fonts-noto-cjk 字体包。

```bash
python3 repeat.py --workers 6 --output run/repeated
python3 summarize.py run/repeated
MPLBACKEND=Agg python3 plot_repeats.py
```

省略第一步并运行 `python3 summarize.py` 可直接从已保存的 trajectories.npz 重算 CSV。position 的维度依次为地图、组别、采样时刻、机器人和二维坐标，种子及组别顺序见 seed 和 case。每条轨迹含起点和后续 300 步。obstacles 保存圆心和半径，goal 保存各组目标。单次八机示例可通过 NAVRL_MAP_SEED 设置地图种子，默认值为 0。
