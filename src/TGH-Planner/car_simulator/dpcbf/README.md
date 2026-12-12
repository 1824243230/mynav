# DPCBF 动态避障

DPCBF 位于局部控制器和底盘之间，使用里程计与带速度的圆形障碍物调整当前指令。二维 B 样条规划器可调用同一求解核心，预演避障指令对候选路径和通行时间的影响。默认关闭，原启动命令仍可使用。

## 运行多目标动态避障演示

在本工作空间中执行以下命令。首次添加包后需要编译以生成 ROS 消息。

```bash
cd /home/hyh/good_plan/mynav
./build_tgh.sh
source devel/setup.bash
roslaunch plan_manage kino_replan.launch dpcbf_demo:=true
```

等里程计和雷达就绪，在 RViz 用 **2D Nav Goal** 指向起点正前方约 19 m。默认场景起点为 `(-45, 0)`，建议目标为 `(-26, 0)`，朝向正 x。也可在另一个终端发送同一目标。

```bash
cd /home/hyh/good_plan/mynav
source devel/setup.bash
rostopic pub -1 /move_base_simple/goal geometry_msgs/PoseStamped \
  '{header: {stamp: now, frame_id: world}, pose: {position: {x: -26.0, y: 0.0}, orientation: {w: 1.0}}}'
```

`dpcbf_demo:=true` 自动开启过滤器，默认选取 B 样条和自行车仿真。加 `Diff_Model:=true` 可以验证差速控制，加 `start_rviz:=false` 可以在无 RViz 和 xterm 的情况下运行。

默认场景包含 **12 个虚拟目标**，其中 8 个在道路不同位置双向横穿或斜穿，4 个在两侧沿道路往返。半径为 0.25–0.42 m，各自峰值速度为 0.65–1.80 m/s。车辆首次起步后目标分批出发，在路段中点达到峰值速度，到端点减速、停留、折返。车辆中途停车时，目标继续运动。所有位置和速度以 30 Hz 直接发送给控制器，Gazebo 中没有对应实体，雷达点云也不包含它们。

在 RViz 展开 **DPCBF Dynamic Obstacles**。圆柱按瞬时速度着色，静止为灰色，低于 0.65 m/s 为青色，0.65 至 1.10 m/s 之间为橙色，达到 1.10 m/s 为红色。黄色箭头给出按当前速度行进一秒的方向和距离。可在 Namespaces 里关闭 `speed_labels` 隐藏速度数字。

### 调整难度与复现实验

| 启动参数 | 默认值 | 作用 |
| --- | --- | --- |
| `dpcbf_demo_count` | 0 | 0 使用全部路线，正整数 N 使用配置中的前 N 条 |
| `dpcbf_speed_scale` | 1.0 | 正数，按比例缩放整个交通场景的时间进度，1.2 表示速度提高 20%，等待时间也相应缩短 |
| `dpcbf_demo_yaw_weight` | 100.0 | 演示中对角速度修正的二次代价权重，增大后更倾向减速让行。普通过滤器默认 1.0，保护距离和障碍约束保持一致 |
| `traffic_level` | 4 | 0 仅在线过滤，1 加时空选路，2 加过滤预演，3 加联合裕度评分，4 加自适应重规划。需同时开启过滤器和 B 样条规划 |
| `watch_parked` | 同 `dpcbf_demo` | 4 档下到达后仍监视停车点。受到威胁时车辆可移到附近安全位置，停稳后继续等待下一目标 |
| `traffic_forecast` | 同 `dpcbf_demo` | 演示按 5 Hz 发布 [Forecast](msg/Forecast.msg)，提供 6.5 s 的已知仿真轨迹。4 档默认使用，设为 false 可仅用实时快照 |
| `dpcbf_scenario` | `config/demo.yaml` | 自定义演示场景 YAML 路径 |

在 [分阶段实现与实验结果](../../../../docs/dpcbf/IMPLEMENTATION.md) 中查看无界面实验、诊断数据和适用范围。规划器通过 `/planning/time_plan` 发布每次提交的时序评估，通过 `/planning/dynamic_hold` 联动 MPC 和 DPCBF 保持制动。

**停车时车辆可能主动移位。** 4 档在导航等待期间持续检查横穿风险。原位置预计不安全时，规划器尝试低速前进、倒退或转弯，只有完成局部地图、动态障碍和制动复核才会解除保持。尚未到达时，避让后继续前往最新目标。已确认到达后，如希望车辆保持原位，可设 `watch_parked:=false`，此时不会主动躲避驶向该停车点的目标。

例如，运行 6 个目标的加速场景。

```bash
roslaunch plan_manage kino_replan.launch dpcbf_demo:=true dpcbf_demo_count:=6 dpcbf_speed_scale:=1.2
```

可直接编辑 [config/demo.yaml](config/demo.yaml) 并重新启动。每条路线的 `start`、`end` 相对于车辆初始位置和朝向，x 向前，y 向左。`speed` 为峰值速度，`radius` 为半径，`delay` 为首次出发延时，`pause` 为每次折返前的停留时间。增加路线即可继续增加目标数。更改后需检查路线与静态地图、其他目标和终点的间距。重启后相同配置可重复相同的目标运动。

## 接入实际跟踪数据

```bash
roslaunch plan_manage kino_replan.launch B_Spline_LocalPlanner:=true sim_pose:=true \
  enable_dpcbf:=true dpcbf_obstacles_topic:=/dynamic/obstacles
```

`kino_replan_real.launch` 和 `kino_replan_real_reuse.launch` 也支持这两个参数。请只使用一个数据源。使用外部跟踪器时关闭演示和随机生成器。

- 输入为 [dpcbf/ObstacleArray](msg/ObstacleArray.msg)，每帧包含所有当前目标。用 ROS 时钟填写采样时间 `header.stamp`，坐标系 `header.frame_id` 为 `world`。即使没有目标，也要持续发布空数组，建议 10 Hz 或更高。
- 每个 [dpcbf/Obstacle](msg/Obstacle.msg) 使用 `x, y, radius`（m）和 `vx, vy`（m/s）。速度为世界坐标系下的绝对速度。若使用 Gazebo 真值，位置须减去启动文件中的 `offset_gazebo_world_x/y`。原始点云需要上游检测与跟踪才能生成这些字段。
- `/car_odom` 使用本项目约定，位姿和线速度均在 `world` 下。节点将速度投影到车头方向以区分前进和倒车。
- 测试随机多目标时，在启动上述仿真后另开已加载工作空间的终端，运行以下命令。项目自带的 `obj_generator` 以平面外接圆表示旋转方块，发布碰撞更新后的速度。目标在整个区域内随机生成，未必经过车辆附近。

```bash
rosrun plan_env obj_generator _obj_generator/obj_num:=8 _obj_generator/xy_size:=55.0 \
  _obj_generator/scale1:=0.35 _obj_generator/scale2:=0.5 _obj_generator/vel:=0.8
```

## 控制逻辑与调试

[local_control.xml](../../TGH_Planner/plan_manage/launch/local_control.xml) 对上游指令改名，过滤器只发布实际使用的底盘接口。可用 `rostopic echo /dpcbf/active` 观察约束修正或异常保护，用 `rostopic hz /dynamic/obstacles` 检查输入频率。

| 模式 | 上游指令 | 过滤后输出 |
| --- | --- | --- |
| B 样条、sim_pose=true、Diff_Model=false | /dpcbf/nominal_car_cmd | /car/cmd，car_msgs/CarCmd |
| 差速、Gazebo Jackal 或 CMU | /dpcbf/nominal_cmd_vel | /cmd_vel，geometry_msgs/Twist |

[filter.cpp](src/filter.cpp) 移植了工作空间 `src/safe_control/dynamic_env/kinematic_bicycle2D_dpcbf.py` 的连续时间 `agent_barrier` 与 `position_control/cbf_qp.py` 的运动障碍物约束。沿视线分解相对速度，计算 $h = v_\parallel + \lambda v_\perp^2 + \mu$。在匀速目标假设下，对每个目标施加 $\dot h + \alpha h \ge 0$。控制量采用 TGH 后轴模型的加速度和航向角速度，满足 $\omega = v \tan(\delta)/L$。二维二次规划将参考指令投影到所有约束的交集，无需 Python Gurobi 或 CasADi。

### 单步预演与诊断

规划器与控制节点共用 `dpcbf_core` 库。C++17 调用方通过 catkin 依赖 `dpcbf`，包含 [dpcbf/core.hpp](include/dpcbf/core.hpp)，调用 `dpcbf::preview`。调用前须把车辆与障碍物对齐到同一时刻。自行车模式通过上一帧实际转角和 `max_steering_rate`（默认 2.5 rad/s）得到本步可达转角区间，倒车时重新排序对应的角速度上下限。停车时可预置转角，角速度为零。换向先减速到零。只有 `feasible=true` 时才可使用返回的 `next` 状态继续滚动。调用方还需检查两帧间的扫掠净空与静态地图。

运行 `rostopic echo /dpcbf/status` 可查看 [FilterStatus](msg/FilterStatus.msg)。记第 i 个目标的约束余量为 $r_i(u)=\dot h_i+\alpha h_i$。在执行器约束内，修正代价为 $(a-a_0)^2+w(\omega-\omega_0)^2$，参考值取执行器限幅后的指令，$w$ 由 `yaw_rate_weight` 指定。

| 字段 | 含义 |
| --- | --- |
| `cost` | 满足全部障碍约束的最小修正代价 |
| `margin` | 在可达控制内最大化 $\min_i r_i(u)$ 所得的联合裕度，单位 m/s² |
| `budget_margin` | 把修正代价限制在 `correction_budget`（默认 1.0）以内时的联合裕度。预算只影响预演评分与诊断 |
| `applied_margin` | 实际投影解的 $\min_i r_i(u)$，可能低于联合裕度 |
| `min_clearance` | 当前各目标的最小中心距减去相应保护距离，单位 m |

联合裕度通过移动障碍物约束的公共阈值并二分试算得到。无目标时裕度为正无穷，未试算或无法计算时为 NaN。`reason` 区分正常通过（`nominal`）、避障修正（`corrected`）、约束无解（`infeasible`）、进入保护圆（`overlap`）、数据过期等。收到 `/planning/dynamic_hold=true` 时节点保持制动，报告 `reason=hold` 和 `feasible=false`，表示跳过投影。收到 false 后按后续名义指令恢复。差速模式保留上游显式停车与原地旋转，此时 `reason=stop`。

[参数文件](config/dpcbf.yaml) 中默认车体包络半径为 0.35 m，保护距离为 `safety_scale × (robot_radius + radius)`，默认比例 1.05。请按实际车辆外形、定位误差与控制时延校准。节点按采样时间将车辆和障碍物短时外推到当前时刻。

- 障碍数据缺失、超过 0.3 s 未刷新、坐标系错误、半径无效、进入保护距离或约束无解时，自行车模式限幅制动，差速模式发零速。差速上游显式停车或原地旋转时保留该指令。
- 里程计失效时差速模式发零速，自行车模式停止发送加速度，启用 DPCBF 的仿真器在 0.1 s 无指令后按自身速度制动。差速输入中断约 0.1 s 后过滤器发一次零速。实车需具备独立的底盘指令超时保护。
- 过滤器只处理已发布的目标。强制制动不能保证避开已过近、突然变向或主动撞向静止车辆的目标。实车使用前需在受控环境中验证感知、制动和静态障碍物净空。

## 验证

在工作空间根目录并加载 `devel/setup.bash` 后执行以下命令。测试覆盖原公式数值、多个约束、转向代价、横穿闭环、目标速度与折返、路线间距、两种 ROS 控制接口、倒车、数据异常、超时与恢复。

```bash
catkin_make run_tests_dpcbf
catkin_test_results build/test_results/dpcbf
```
