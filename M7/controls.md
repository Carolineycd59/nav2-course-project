# M7 巡检对照实验

## 限制最长路段能缩短巡检时间吗？

在 P2、P4、P5、P6 四个点上对比三种排序。V2 按预计总时间选择路线。V3 要求总时间估计不超过最小值的 110%，再选最长段预计耗时最短的路线。第三组去掉预算上限，只优化最长段。三组使用相同的 50 秒单点超时与两次重试上限。

| 排序 | 巡检顺序 | 导航时间（s） | 最慢一段（s） | 行驶距离（m） |
|---|---|---:|---:|---:|
| V2 | P6 → P2 → P4 → P5 | 111.20 ± 0.35 | 34.03 ± 0.14 | 28.37 ± 0.02 |
| V3 | P4 → P5 → P2 → P6 | 125.75 ± 0.18 | 39.56 ± 0.21 | 32.84 ± 0.01 |
| 无预算限制 | P2 → P5 → P4 → P6 | 131.85 ± 0.40 | 37.32 ± 0.18 | 34.76 ± 0.03 |

![三种巡检顺序各三次实测轨迹，标题为平均导航时间](patrol/results/ablation/paths.png)

三组各运行 3 次，全部完成四点巡检和返航，均未重试。表中为均值 ± 样本标准差。图中每条线由 TF 位姿记录绘制，重复路线有重叠。

在这组点上，加上预算限制比不设限平均节省 6.10 秒，但比 V2 慢 14.55 秒。V3 预计最慢的一段是 HOME 到 P4，实测最慢的却是 P5 到 P2。后者预计 28.86 秒，实测平均 39.56 秒。按预计值降低最长段耗时，并不保证实际最长段也变短。这组点特意选来区分三种排序，不能据此判断所有点集的表现。

[逐轮记录](patrol/results/ablation/runs.csv) · [45 段耗时](patrol/results/ablation/legs.csv) · [巡检日志和 TF 轨迹](patrol/results/ablation/normal/) · [启动异常](patrol/results/ablation/startup_failure/)

## 复跑对照实验

Ubuntu 24.04，ROS 2 Jazzy，Nav2 1.3.14。离线部分使用 Python 3、NumPy、Pillow 和 PyYAML，绘图另需 Matplotlib。以下命令从仓库根目录执行。

### 复核已保存的数据

```bash
export OPENBLAS_NUM_THREADS=1
python3 M7/patrol/ablation.py
python3 scripts/research/plot_controls.py
```

`ablation.py` 校验配置、代码哈希、目标状态与恢复日志，从 TF 记录计算路程。每次导航从目标接受后计时，包含回到 HOME 的路段。每轮先取最慢一段，再对三轮求均值。表中标准差使用样本标准差。

### 运行 Nav2 巡检

```bash
bash scripts/build_ws.sh
source /opt/ros/jazzy/setup.bash
source install/setup.bash
work=$(mktemp -d)
echo "$work"
python3 M7/patrol/matrix.py --ablation --profile profiles/test_2456.yaml --base-domain 78 --jobs 3 --out "$work/nav"
python3 M7/patrol/ablation.py "$work/nav"
```

使用 Nav2 Loopback、NavFn Dijkstra、DWB，四点巡检后返回 HOME。普通地图，不开启禁行区。三种方法各跑三次。若同机资源有限可改为 `--jobs 1`。初次运行 V2 第三轮时，局部代价地图未及时收到 base_link 到 odom 的坐标变换，导航服务未就绪，尚未下发目标。保留此次启动记录，另用域 89 补跑。运行期间的失败、重试和跳点均计入统计。

公开日志中本机目录和主机名已替换。时间、目标状态、路径与模型输出保留原值。依赖和授权见 [NOTICE](../NOTICE)。
