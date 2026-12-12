# Reverse-Spec 报告 · 动态避障与停车

## 识别的分系统

本次基线覆盖 mynav 当前工作树中的二维 B 样条、自行车模型和动态避障链路。工作树包含尚未提交的 DPCBF 和等待点保护功能。行为定位以代码及现有回放为准。排除 CMU、飞行器和外部算法参考仓库。

## 分系统间接口图

```mermaid
flowchart LR
  O[障碍物观测] -->|/dynamic/obstacles| P[动态交通规划]
  O -->|/dynamic/obstacles| D[DPCBF 指令过滤]
  F[可选脚本预告] -->|/dynamic/forecast| P
  P -->|/planning/bspline| M[车辆轨迹跟踪]
  P -->|/planning/dynamic_hold| M
  P -->|/planning/dynamic_hold| D
  M -->|/dpcbf/nominal_car_cmd| D
  D -->|/car/cmd| S[车辆运动仿真]
  D -->|/dpcbf/status| P
  S -->|里程计| P & M & D
```

话题以演示启动时的映射为准。轨迹、保持、里程计、控制和诊断是跨包接口，保持与轨迹异步传输。里程计与控制诊断形成反馈回路。规划器还直接链接过滤器的预演核心。车辆尺寸、执行器限值、world 坐标和 ROS 时钟是共享约定。候选评分、时间调整、等待点选择及状态机内部事件由规划包管理。

## 各分系统 spec

| 分系统 | 主要代码证据，路径相对 src/TGH-Planner | 行为边界 |
| --- | --- | --- |
| [动态交通规划](specs/traffic-planning/spec.md) | TGH_Planner/plan_manage/src/{traffic,spacetime,planner_manager,kino_replan_fsm}.cpp | 轨迹验证发布、保持、到达和驶离 |
| [车辆轨迹跟踪](specs/trajectory-tracking/spec.md) | car_simulator/car_mpc/include/command_safety.hpp 与 src/car_mpc_nodelet.cpp | 轨迹接收、保持门控、求解失败 |
| [DPCBF 指令过滤](specs/dpcbf-filtering/spec.md) | car_simulator/dpcbf/src/{dpcbf_node,filter}.cpp | 修正、制动、过期输入 |
| [车辆运动仿真](specs/vehicle-simulation/spec.md) | car_simulator/car_simulator/src/car_simulator_nodelet.cpp | 超时制动、实测反馈 |

## 已知风险 / 技术债

- 初始重定时只尝试三档。执行中触发 YIELD 后立即制动。错窗或控制余量持续偏低时可尝试一次局部时间拉伸，其适用范围有限。
- 脚本轨迹预告只适用于已知仿真。常规候选与停车检查的预测来源可能不同。短时检查通过不代表之后一直有通路。
- 保持命令、实测停稳和过滤器报告无解的口径不同。既有回放的 waiting_s 以最终目标计算，多目标切换或到达后移车可能影响解释。
- 原地保持也可能被移动物体撞到。现有驶离动作需要足够提前量和可行的空间。详见[回放记录](../docs/dpcbf/results/waiting.json)。

## 建议的下一步

优先在可安全刹停时提前选择通过时间和已有通道，独立验证停车减少、导航耗时及动态保护余量。保留控制器的失效行为。
