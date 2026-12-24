# ①②本轮验收结论与合并RViz视图

## 本次可以通过哪些步骤

`step6_truth_check_v3.json` 的状态是 `STEP6_SHADOW_PASSED`。按本轮实现约定，可以通过①真值输入与深度建图接线、②实际EGO源轨迹与静态/动态候选链路的**悬停影子功能验收**。

- 真值输入和有限静态先验均为 ready，输入位姿最大插值跨度约 0.010 s。
- 收到 47 条实际EGO样条，47 次 `SOURCE_READY`；上轮的 `map_preprocessing` 和自由子目标请求失败未再出现在这份报告中。
- 共 49 条候选报告：17 条静态/动态双通过，其中16条无需修改，1条经过动态精修。
- 所有17条通过候选均能匹配本轮的 `SOURCE_READY` 编号，并满足当前速度、加速度上限。

本次精修成功案例：

| 指标 | 数值 |
| --- | --- |
| 报告仿真时间 | 3358.577 s |
| 源轨迹编号 / 候选编号 | 3358398999999 / 16 |
| 源轨迹保守净间隙下界 | −0.03070 m |
| 候选保守净间隙下界 | +0.03897 m |
| 候选速度界 | 0.38887 m/s，限制0.5 m/s |
| 候选加速度界 | 0.47945 m/s²，限制0.8 m/s² |
| 计算时间 | 82.13 ms |
| 静态、动态检查 | 均通过 |
| 飞控执行授权 | false |

这里的间隙扣除了无人机/障碍包络与设定裕量，属于CV名义预测下的连续保守下界。负下界表示源轨迹未取得正间隙证明，不能单凭它断言已经发生实体碰撞；本次证明的是精修后获得正下界、同时满足静态与动力学约束。

## 仍然存在的限制

- 28 次固定搜索没有找到合格候选，1次超时，1次因求解期间地图变化而拒绝；另有2条等待新鲜预测的报告。没有把失败轨迹强行发布，拒绝机制符合当前设计；但候选可用率尚不足以直接假定闭环执行始终有路。
- 本次只记录回合0，不能据此确认多回合切换后的在线恢复。
- JSON没有完整样条、预测状态和障碍运动相位，不能独立重放碰撞检查，也不能确认成功时障碍正在运动。移动中的图像投影、轨迹接续、控制坐标适配和实际跟踪仍属于后续验证。
- 这是Gazebo真值位姿辅助、有限已知静态环境的影子规划，尚不是PX4已经执行候选的闭环避障成果。

上述限制不要求继续重复本轮标定和悬停验收；①②功能链路已具备，后续可以转入执行适配与运动接续。

## 合并后的显示

配置文件：`src/dynamic_obstacle_sim/config/truth_shadow.rviz`。固定坐标系继续为 `sim_world`。

| 显示名称 | 数据与用途 |
| --- | --- |
| Depth image - D435i | `/ego_truth/depth`，保留D435i原始深度像素，显示规划实际接收的深度图 |
| Depth occupancy - grey points | `/ego_shadow/occupancy`，灰色深度占据点云 |
| Inflated occupancy - transparent green | `/ego_shadow/occupancy_inflate`，半透明绿色膨胀占据点云 |
| Aircraft - truth pose | `/ego_truth/odom`，绿色箭头显示无人机位置与朝向 |
| Shadow subgoal | `/ego_shadow/planner/goal_point`，当前交给EGO的局部子目标 |
| Current CV obstacle prediction | 当前障碍预测显示 |
| Historical verified pair | 默认打开，橙色完整源轨迹、青色候选轨迹及历史时间标签 |
| Live comparison window | 默认关闭，可打开查看实时源轨迹窗口与候选 |

原视图的深度图、占据点云、膨胀点云显示都已恢复。点云改接真值规划支路的对应话题，避免把旧MAVROS `map` 下的点云直接叠到 `sim_world`；图像仍来自同一台D435i。

灰色和绿色点云来自深度建图，不是有限静态先验的完整可视化，也不表示没有点的区域就是自由空间。膨胀点云用于观察，最终静态通过条件仍由候选的机体包络与自由域检查决定。

## 立即加载，不重启仿真

将 `step6_rviz_combined_20261113.zip` 复制到 Ubuntu 的 `~/Downloads`。本包仅包含RViz配置和本文说明，不修改规划算法。

保持当前Gazebo、PX4、MAVROS和规划节点运行，在planenv终端执行：

```bash
conda activate planenv
cd ~/ego-planner
unzip -o ~/Downloads/step6_rviz_combined_20261113.zip -d ~/ego-planner
source devel/setup.bash
rviz -d "$(rospack find dynamic_obstacle_sim)/config/truth_shadow.rviz"
```

新的RViz窗口会读取实时深度图与点云，以及候选节点保留的最近一对通过轨迹。可以只关闭旧RViz窗口，保留启动仿真的终端。无需重新编译、重启仿真或再录一次检查文件。

如果深度图停靠位置不合适，拖动 `Depth image - D435i` 的标题栏到左侧；原始像素与数据话题不会因此改变。以后通过原 `step6_truth.launch` 启动，也会自动加载这份合并配置。

## 如何解读轨迹

- 橙线比青线粗，两条线重合时仍可分辨。`UNCHANGED_CANDIDATE` 表示该窗口无需修改；`DYNAMIC_CANDIDATE` 表示经过精修。
- 默认的历史显示保留最近一次通过结果，即使后续请求失败也不会消失。标签里的时间是该次结果的时间，**不能拿当前障碍位置和历史轨迹作同一时刻的碰撞判断**。
- 查看当前规划时，关闭 `Historical verified pair`，打开 `Live comparison window`，保留当前CV预测显示。当前请求被拒绝时不会绘制新的成功候选。
- RViz用于观察几何关系；是否通过检查以同一时刻、同一轨迹编号的报告为准。它不能替代执行接续、跟踪误差与后备动作验证。

本地已检查配置格式、显示开关、话题接线和 `sim_world` 一致性。本机无法运行Ubuntu的RViz，实际窗口布局尚未现场查看；本次低影响显示修改未重复运行算法测试。
