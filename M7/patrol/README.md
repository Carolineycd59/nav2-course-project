# 巡检顺序

课程入口保留在 [student_extensions.py](../../src/njnu_nav2_course_project/njnu_nav2_course_project/student_extensions.py) 的 `personalize_route`。V1 用最近邻和 2-opt，V2 按[地图代价](../../src/njnu_nav2_course_project/njnu_nav2_course_project/route_cost.py)选总耗时最短的排列，V3 加入[最长路段约束](../../src/njnu_nav2_course_project/njnu_nav2_course_project/bottleneck.py)。[run_v3.sh](run_v3.sh) 通过 [matrix.py](matrix.py) 选择 V3，普通启动时请核对地图和策略环境变量。

[巡检截图](media/screenshots/nav2-return.png) · [方法与记录](results/analysis.md) · [普通与禁行场景](analysis/patrol.csv) · [换点](analysis/transfer_patrol.csv) · [取消预算上限](results/ablation/summary.csv) · [运行步骤](../../scripts/research/README.md)
