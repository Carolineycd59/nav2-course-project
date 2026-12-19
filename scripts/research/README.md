# 复跑实验

在仓库根目录使用 Ubuntu 系统 Python。新实验放入单独的输出目录。

## 看一次 V3 巡检

```bash
bash scripts/build_ws.sh
bash M7/patrol/run_v3.sh normal
bash M7/patrol/run_v3.sh keepout
```

第一条命令只需在初次构建或修改软件包后执行。第二、三条分别运行一个场景。RViz 显示 /course/track 记录的 TF 轨迹和 /plan 规划路径。禁行区实验等局部和全局代价地图都收到掩膜后才启动任务。启动失败时检查输出目录下的 nav.log。

## 24 次巡检与换点测试

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
work=$(mktemp -d)
echo "$work"
python3 M7/patrol/matrix.py --out "$work/main" --base-domain 71 --jobs 3
python3 M7/patrol/matrix.py --out "$work/main" --base-domain 54 --bottleneck-only --jobs 2
python3 M7/patrol/matrix.py --out "$work/other" --profile profiles/test_four.yaml --base-domain 18 --only normal/v2/run_{1,2,3}
python3 M7/patrol/matrix.py --out "$work/other" --profile profiles/test_four.yaml --base-domain 39 --bottleneck-only --only normal/v3/run_{1,2,3}
```

在 Bash 中运行以上命令。每次使用不同的 ROS 域，已存在的试验目录不会覆盖。复跑可把 jobs 设为 1 减少并行负载。换点组仅在普通地图比较 V2 和 V3。每次的 run.json 保存命令、配置和源码哈希，poses.csv 为采集的位姿，子目录中包含每个目标的结果。

## 建图和定位

```bash
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
work=$(mktemp -d)
echo "$work"
ROS_DOMAIN_ID=61 python3 scripts/research/replay_slam.py "$work/d15" 0.15
ROS_DOMAIN_ID=62 python3 scripts/research/replay_slam.py "$work/d30" 0.30
bash scripts/research/amcl_pair.sh "$work/amcl"
```

输入是同一段合成的 872 帧扫描和里程计。定位对比中两组的初始位姿相同，运动模型的四个噪声参数分别设为 0.2 和 0.005，每组重新启动三次。重复播放同一段数据不能当成三条独立采样的轨迹。truth.npz 只参与误差计算。原始输入信息见 [input.json](../../results/M2/localization/input.json)。

## 结果检查

```bash
python3 scripts/research/analyze.py
python3 scripts/research/verify_media.py
python3 scripts/run_offline_tests.py
python3 tests/test_route_cost_v2.py
python3 tests/test_bottleneck.py
```


分析脚本从原始记录重建基础实验及 M7 巡检统计。
