# 剩余未知体素：区分球内缺口和立方体角落

最新回传：1331 个起点检查体素中，未知 311（23.37%）、自由 1020、占据 0、未越界。检查工具正常完成，但仍拒绝起点。此前为未知 1030；两次机体中心和地图版本也不同，不能把全部差异归因于依赖修复或某一次补扫。

此增量只增加只读诊断，保留原有静态验收规则。没有改变机体尺寸、地图、飞控、TF 或源轨迹接收条件。不需要编译或重启仿真、建图节点。

把 `step6_free_space_diagnostics_20261110.zip` 放在 Ubuntu 的 `~/Downloads`，在已激活的 planenv、已加载 ROS 的终端执行：

```bash
cd ~/ego-planner
tar -czf "$HOME/free_space_tools_before_$(date +%Y%m%d_%H%M%S).tgz" \
  src/dynamic_obstacle_sim/tools/check_step6_free_space.py \
  src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/static_free_space.py
unzip -o ~/Downloads/step6_free_space_diagnostics_20261110.zip -d ~/ego-planner
python src/dynamic_obstacle_sim/tools/check_step6_free_space.py \
  --goal 2.0 0.0 1.2 --output "$HOME/step6_free_space_details.json"
```

`footprint_diagnostics` 新增：

- `sphere_intersecting_cells`：与当前 0.5 m 包围球相交的体素，考虑完整体素尺寸及接触，不是只筛体素中心。这里的包围球包含原有安全裕量。
- `cube_only_unknown`：原立方体检查中、位于该球外的未知体素。
- `sphere_unknown_body_halfspaces`：球内未知按机体前/后、左/右、上/下归类。方向来自里程计姿态，按体素中心判断；一个体素会计入三个半空间，所以六项不能直接相加当作未知总数。
- `nearest_unknown_voxel_distance_m`：当前机体中心到最近未知体素边界的距离；不是碰撞距离。

判读：

1. 球内 unknown=0、occupied=0、outside=false，而 cube_only_unknown>0：当前起点的阻塞来自更保守的立方体。下一步可改为考虑体素体积的球形配置空间，再统一验证源轨迹、走廊与连续候选；不能只跳过起点检查。
2. 球内 unknown>0：真实包围球仍缺少自由证据。应针对缺口补充观测或经核对的有限静态先验；换球形检查也不能单独解决。
3. 球内 occupied>0 或 outside=true：处理占据/地图边界，不能由未知角落统计放行。

球形结果只描述当前点，不证明整条通道自由，也不授权执行。请回传新 JSON 或完整终端输出，无需新录大 bag。
