# 一条命令启动静态避障

适用于你已经跑通的 ROS 1 Noetic、Gazebo Classic、PX4/MAVROS、D435i 和 EGO-Planner。新增统一 launch 和按钮面板，复用已有感知、规划、控制节点。

日常操作：**启动 → 面板起飞 → 输入起点、终点 X/Y → 执行起点→终点 → 降落。** RViz 用于观察地图和轨迹，坐标任务不需要点击 2D Nav Goal。

## 第一次安装更新

先让旧流程中的无人机落地、上锁，再关闭旧启动终端，包括键盘控制 `offboard.launch`。不要让两套节点同时运行。

把 `ego_coordinate_route_update.zip` 复制到 Ubuntu。下面假设放在 `~/Downloads/`，工作空间仍为 `~/ego-planner`：

```bash
cd ~/ego-planner
tar -czf "$HOME/ego_bridge_backup_$(date +%Y%m%d_%H%M%S).tar.gz" -C src ego_px4_static_bridge
unzip -o "$HOME/Downloads/ego_coordinate_route_update.zip" -d src
sudo apt install python3-tk
source /opt/ros/noetic/setup.bash
chmod +x src/ego_px4_static_bridge/scripts/mission_panel.py src/ego_px4_static_bridge/scripts/offboard_bridge.py
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

这是增量更新包，需要现有接入包。更新面板、控制桥、启动与显示配置、测试和说明；不包含 `user.yaml`、`camera_intrinsics.yaml`、`planner.yaml`、`state_camera_bridge.py`，因此保留 Ubuntu 上已验证的相机与规划参数。面板和控制桥必须一起更新：控制桥新增一个只读跟踪状态服务，供自动任务发现保护悬停并中止。使用原来能找到 `px4`、`mavlink_sitl_gazebo` 的终端环境；退出 Conda 后编译和运行。

## 每次运行

若终端尚未加载 ROS 和工作空间，先执行这两行；已经配置在 `.bashrc` 中则不用重复：

```bash
source /opt/ros/noetic/setup.bash
source ~/ego-planner/devel/setup.bash
```

之后只需要一个启动命令：

```bash
roslaunch ego_px4_static_bridge static_avoidance.launch
```

它会启动当前工程的 `px4_room_fixed.launch`、状态与相机桥接、EGO 规划器、轨迹服务器、OFFBOARD 控制桥、配置好的 RViz 和操作面板。默认使用 `11_room_only.world` 与 `iris_fusion.sdf`。不会自动解锁。

1. 等 Gazebo 加载完成，面板显示定位、深度和连接正常。
2. 点击 **起飞并保存起点**。面板检查落地状态和控制源，在未解锁时配置并回读 `COM_RCL_EXCEPT` 的 OFFBOARD 位，等待连续两秒设定值，切换 OFFBOARD、解锁，等待在 `map` 高度 **1.2 m** 稳定后保存起点。
3. 在面板输入 **起点 X、Y** 和 **终点 X、Y**。两点 Z 固定使用上一步的起飞高度，默认 `1.2 m`。可以点击输入框旁的 **当前位置填入起点**，再填写终点。坐标允许小数和负数，不能为空。
4. 点击 **执行起点→终点**。飞机先用 EGO 规划飞到输入起点，稳定后自动规划到终点，完成后悬停。需要复测时，可以再次点击该按钮，重新执行“当前位置→输入起点→输入终点”；也可分别使用“返回起点”和“重复上次终点”。
5. 结束时点击 **降落**，等面板显示 `解锁：False` 且 Gazebo 中已落地，再在启动终端按 Ctrl+C。

| 按钮 | 行为 |
|---|---|
| 起飞并保存起点 | 地面解锁、起飞；保存起飞后稳定悬停的位置 |
| 当前位置填入起点 | 把当前 map 的 X/Y 填到起点输入框，不触发飞行 |
| 执行起点→终点 | 先检查两组坐标，再依次飞到起点、终点；每段等待实际到达 |
| 保存当前位置为起点 | 在起飞高度稳定悬停时，替换本次会话的起点 |
| 返回起点 | 飞回保存的起点；坐标任务到达输入起点后，会将其保存为返回位置 |
| 重复上次终点 | 再发送保存的终点坐标；也兼容最近一次通过检查的 RViz 目标 |
| 悬停 / 中止操作 | 取消面板尚未完成的后续操作，并请求控制桥保持当前位置 |
| 降落 | 取消后续操作，停止轨迹跟踪，请求 PX4 的 AUTO.LAND |

坐标单位为米，坐标系是 **MAVROS 的本地 ENU `map`**，与面板显示的位置一致。输入起点指空中的任务起点，不是 Gazebo 模型出生位置；飞机会先飞过去，不会被瞬移。不要直接照填 Gazebo `world` 坐标，除非已确认两者原点和方向一致。

例如起点 `(0.0, 0.0)`、终点 `(2.0, 0.0)` 只演示填写格式，并不保证你当前场景中该点可达。请根据地图选择空闲、可达的点。当前地图配置下输入范围约为 X `[-11.9, 11.9]`、Y `[-9.9, 9.9]`；程序实际读取当前规划器参数检查范围和高度，并拒绝空值、非数字、NaN/Inf 和越界值。地图范围检查不能替代障碍物碰撞检查，路线仍交给 EGO 根据深度观测规划。

每段以实际位姿到目标的三维距离不超过 `0.20 m`、速度低于 `0.15 m/s`、高度距目标高度不超过 `0.15 m`，并连续稳定至少 `1 s` 为到达条件。已经在目标附近时保持悬停，跳过零距离规划。每段最长等待 `120 s` 墙钟时间；定位、深度、飞控状态异常、控制桥停止跟踪或操作超时都会中止任务，不自动发送下一段。起终点高度一致，但途中仍沿用 EGO 的三维避障规划，并非强制整条轨迹等高。

普通目标操作只在起飞高度、低速悬停时接受。飞行中要改坐标，先点击“悬停”，等稳定后修改输入并重新执行。正在执行的任务使用点击按钮时的坐标副本，修改输入框不会改变当前任务。操作检查失败且飞控仍在 OFFBOARD 时，面板会尝试请求悬停，并显示原因；它不会自动反复解锁或重试起飞。

RViz 已配置 `map`、飞机位姿、占据地图、膨胀地图、规划控制点、目标与深度图。使用标题包含 `static_avoidance.rviz` 的窗口观察。旧的 RViz 点击功能保留兼容：`/ego_panel/goal` 经面板检查后转发到 `/move_base_simple/goal`，坐标输入复用相同的目标转换链路。执行坐标任务时不要另外通过其它节点发布目标或运行键盘控制程序。

## 可选用法

### 2026-12-01：悬停后自行返航降落

本机三份 PX4 ULog 确认：`COM_RC_IN_MODE=1`、`COM_RCL_EXCEPT=0`，MAVLink 手动输入间歇丢失时触发 `No manual control stick input`，随后切到 RTL 并降落。记录中的 `offboard_control_signal_lost` 始终为 false。`loop`、`duration` 是障碍物运动参数，不控制无人机降落。

面板现在在每次起飞前执行 `COM_RCL_EXCEPT = 原值 | 4` 并回读验证，保留原有其他位；失败则停止起飞。仅在仿真时间启用、飞控连接、未解锁且确认落地时执行。这使 OFFBOARD 控制不依赖 QGC 摇杆心跳，其他模式的手动输入丢失保护仍按原配置处理。`COM_RC_IN_MODE`、控制信号丢失超时和保护动作均不改动。[PX4 官方 OFFBOARD 参数说明](https://docs.px4.io/v1.14/en/flight_modes/offboard)也定义了该位。

QGC 仍可能显示手动输入 lost/regained；该警告不再因手动输入单独丢失而触发 OFFBOARD 的返航。真实 OFFBOARD 设定值中断仍会触发对应保护。降落后停留在 `AUTO.RTL` 时，本机 PX4 的起飞模式检查会显示 `Mode not suitable for takeoff`；用面板的“起飞并保存起点”，它会先确认切入 OFFBOARD 再解锁，不要直接在 RTL 中重复解锁。

本次已经对运行中的、落地未解锁的 SITL 应用并回读 `COM_RCL_EXCEPT: 0 → 4`，没有发送解锁或起飞指令。39 项面板离线回归通过；参数快照和飞行日志证据保存在 `artifacts/offboard_rc_loss_20261201/`。尚未进行修改后的长时间悬停验证。

Python 修改不需要 catkin 重新编译。要加载面板新增的起飞前检查，在落地上锁后停止原 launch，再运行原启动命令；下次点击起飞时自动完成配置。

### 复用已有仿真

已经单独启动 Gazebo、PX4、MAVROS，想保留仿真现场：先关闭旧的感知、规划、控制和 RViz 节点，再启动：

```bash
roslaunch ego_px4_static_bridge static_avoidance.launch sim:=false
```

如果飞机已在 OFFBOARD 中、起飞目标高度稳定悬停，直接填写坐标执行即可；不用再点起飞。`sim:=false` 仅跳过仿真启动，不会跳过其它节点。

需要录包时，在启动时增加一个参数：

```bash
roslaunch ego_px4_static_bridge static_avoidance.launch record:=true
```

录包文件保存在主目录，名称以 `ego_static_avoidance_` 开头并带时间戳。包含深度、位姿、规划、控制和地图等数据，文件会随运行时间增长。

如果成功测试使用的不是默认场景，可以传入原来的文件：

```bash
roslaunch ego_px4_static_bridge static_avoidance.launch world:=/你的路径/场景.world
```

`x:=... y:=... z:=...` 控制 Gazebo 出生位置；`takeoff_z:=1.2` 是 MAVROS `map` 中的目标高度，并同步给面板、控制桥和目标转换节点。它不是 Gazebo 世界高度。更换出生位置时检查 MAVROS 原点和相机朝向。

## 重复测试的范围与验收

“返回起点”是飞回同一个位置，不会瞬移、倒放上一条轨迹或重置 PX4。起点和终点仅存在本次面板进程中，返回不会恢复起始航向，也不会清空 EGO 已建地图。D435i 是前向相机，返程要观察相机视野和规划；不能据此认为每次测试的初始感知条件完全相同。要比较独立实验，落地上锁后重启整套流程，再使用相同场景、起点和目标。

不要在飞行中执行 Gazebo Reset World / Reset Simulation。检测到仿真时间回退后，面板禁用起飞与目标操作；悬停和降落请求仍可使用，落地后重启整套流程。

首次验证新面板时，在已有场景的空旷区域依次检查：启动不自动解锁；起飞稳定；将当前位置填入起点并输入一个近处空闲终点；完成两点任务后悬停；再次执行返回起点并重复任务；降落后上锁。通过后再执行原来成功的绕障路线。面板不会重置失效的定位，也不会接管 PX4 的失联处理。

离线逻辑测试：

```bash
python3 -m unittest discover -s src/ego_px4_static_bridge/tests -v
```

测试使用替身 ROS 消息和服务验证请求顺序、拒绝条件、取消与失败处理，不启动飞行器。本次修改的环境没有 ROS/PX4/Gazebo，尚未完成 Ubuntu catkin 编译与新面板的仿真飞行验证；不能把离线测试视为飞行验收。
