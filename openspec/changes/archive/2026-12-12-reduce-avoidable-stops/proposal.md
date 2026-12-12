# 减少动态避障中可避免的停车

变更名 `reduce-avoidable-stops`。沿用现有动态交通规划能力，因此省略新增能力清单。本项目按中型存量项目管理，总体设计与跨模块约束见 [design.md](design.md)。

## Why

车能提前慢行、跟随或绕开时，驾驶者仍可能感到频繁刹停再起步。现有[六目标回放](../../../../docs/dpcbf/results/waiting.json)中，有一次 80 秒未到达，16 次制动保持累计 28.275 秒，而在线过滤器报告无解仅 0.262 秒。

## What Changes

- 当前速度已经能通过就继续走。障碍物短时横穿时，提前调整到达冲突区的时刻，争取从其身后通过。同向慢车前方有空间时保持车距跟随。
- 原通道持续受阻时，提前评估已有旁路。周期性重规划没有生成更好方案时，允许对同一目标的已提交轨迹重新完整验证一次。
- 触发安全让行、数据过期或没有可验证动作时，仍立即执行原保护。保留停车点防撞和到达后监视。
- 从里程计统计途中停稳、低速爬行和到达时间，分别报告保持命令与无解时间。

## Capabilities

### Modified Capabilities

- `traffic-planning` 同步调整「轨迹提交与重试」「行驶中的让行决策」，增加「途中停稳与通行效率的独立评测」。[变更规格](specs/traffic-planning/spec.md) 与[变更前基线](baseline/traffic-planning.md)可逐条对照。

## Impact

改动限于四档动态交通规划和离线评测。跟踪、过滤、仿真沿用原接口，只做集成回归。无新增运行依赖或底盘指令来源。

## 系统工程影响评估

- **影响哪些分系统**　动态交通规划拥有时序决策与通道选择，复用现有能力，补齐横穿、跟随、绕行及失败恢复场景。车辆轨迹跟踪、DPCBF 指令过滤和车辆运动仿真接收不同轨迹产生的控制与反馈，三者的行为契约不变。
- **整体性能预期变化**　相同六目标序列各跑 5 次，途中停稳总次数比对照减少至少 20%，低速爬行总时长不增加，至少 4 次在 80 秒内到达且成功次数不低于对照，计入超时的到达时间中位数不劣于对照的 105%。所有候选版本回放全程保护余量均须非负，保护距离侵入时间为零。以上是拟议验收目标。
- **这是局部优化还是全局协调**　由规划器协调到达时间、可用通道和停车位置，使用车辆实际运动与过滤反馈判断通行收益。
- **如果是局部优化，对全局失调的风险**　单独奖励不停容易引起爬行、抢行和通道振荡。先剔除安全校验失败的动作，再按通行代价选择。原时序畅通时不触发新增选路，启用 TCBS 时复用切换滞回。不能用停车减少抵消碰撞、超时或低速拖延。
- **完整形状与裁剪记录**　覆盖正常通行、交错横穿、同向跟随、备用通道、重复失败、换目标、感知过期和停车保护。沿用已有档位与约束，无新公开开关。暂不生成任意侧向偏移路线，因现有地图与拓扑只验证已生成的候选。不改屏障参数和底盘控制，因问题证据集中在规划与保持，降低约束会削弱保护。不扩展实车部署，因现有证据来自仿真。
- **预期行为模型**　短时横穿且存在连续通过时机时，车辆减速让过并继续行驶，途中停稳 0 次。两次横穿间隙容不下完整车身通过时，不进入间隙。无安全通路或数据失效时不额外等待一个规划周期才制动。用固定时序测试和配对回放复核。
- **与既有架构/风格的遵循关系**　沿用三次 B 样条、既有通道候选与提交机制，保持规划器唯一发布轨迹、控制器跟踪、过滤器最终约束的职责。保留零至三档和已确认到达后的处理。
- **假设**　目标是减少可避免的停车。20% 改善与 5% 耗时容差用于首轮对照，尚未实测。停车采用实测车速判定。全部正常候选失败且旧轨迹也未重新通过验证时，仍然制动。

change-scope: scope-large

## caller impact 分析

按跨规划、跟踪、过滤和仿真反馈链的影响范围做完整评审。

| 变更点 | 类别及风险 | 已知调用方与处理 |
| --- | --- | --- |
| 通行时序评分与剩余轨迹选择 | 数据流及返回值语义，非高危接口 | `plan_manage/src/planner_manager.cpp:252–256,745–763`、`path_searching/src/risk_aware_path_selector.cpp:248–271` 与 `plan_manage/src/kino_replan_fsm.cpp:369–381,656–675`。保留时间代价单位、失败语义及仅一次提交，适配内部提前重规划事件。 |
| 轨迹节奏与保持频次 | 数据流，控制行为需重点回归 | `car_mpc/src/car_mpc_nodelet.cpp:62–105,128–174`、`dpcbf/src/dpcbf_node.cpp:241–279`。消息结构与保持含义兼容。 |
| 评测新增统计和固定横穿测试 | ④ 数据流，追加字段。③ 仿真测试装配点，高危 | `docs/dpcbf/ros_experiment.py:345–382`、`docs/dpcbf/run_ros.sh:8–40,58–70`。新增测试场景仅显式选择时使用。已有 suite、regression 与 replay 兼容，保留旧字段和退出码，额外比较由离线验收执行。 |
| 行驶中限时搜索 | ① 新增公共方法与③截止时间注入，高危。④超时状态 | 保留 `path_searching/include/path_searching/kinodynamic_astar_2D.h` 的原 search 签名与行为。新增 searchUntil 仅接收额外的中止判据。四档行驶更新的两个调用点 `plan_manage/src/planner_manager.cpp:396,407` 均需适配，向 `path_searching/src/kinodynamic_astar_2D.cpp:80,169–182` 传同一截止约束。超时退出不得再走第二次搜索。 |
| 离线比较工具 | ③ 新增命令入口，高危。④有版本的评测结果 | 新文件 `docs/dpcbf/compare_stops.py` 由任务 3.3 的离线命令直接调用，任务 1.2 的测试覆盖。两个输入各含五次版本 1 报告，校验场景及参数、目标序列、计时、里程计、全程扫掠覆盖、保护余量及事件记录。退出码 0 达标、1 未达标、2 输入无效。既有回放不依赖该工具。 |

前两行均为④数据流。②协议方法与导航启动装配不变。新增测试与已有场景共用同一启动参数传递路径。限时搜索仅扩展 C++ 能力，旧调用方兼容。内部事件不另发话题。路径以对应 ROS 包为起点。

## Scenario→Test 覆盖账本

🟢 表示具名测试已通过。闭环验证、局限与复评见 [任务记录](tasks.md)。

| Requirement | Scenario | 测试文件路径 | 测试名 | 实现 task | 状态 |
|---|---|---|---|---|---|
| 途中停稳与通行效率的独立评测 | 多目标途中停稳统计 | docs/dpcbf/test_ros_experiment.py | test_stops_follow_active_goal | 1.1/1.2/1.3/3.3 | 🟢 |
| 途中停稳与通行效率的独立评测 | 低速爬行与超时 | docs/dpcbf/test_ros_experiment.py | test_creep_and_timeout_cannot_win | 1.1/1.2/1.3/3.3 | 🟢 |
| 行驶中的让行决策 | 原速能够通过 | src/TGH-Planner/TGH_Planner/plan_manage/test/spacetime_test.cpp | Passage.KeepClearSchedule | 2.1/2.3/2.6 | 🟢 |
| 行驶中的让行决策 | 短时横穿后通过 | src/TGH-Planner/TGH_Planner/plan_manage/test/spacetime_test.cpp | Passage.RollBehindCrossing | 2.1/2.3/2.6/3.2 | 🟢 |
| 行驶中的让行决策 | 同向慢行 | src/TGH-Planner/TGH_Planner/plan_manage/test/spacetime_test.cpp | Passage.FollowWithoutClosing | 2.2/2.3/2.6 | 🟢 |
| 行驶中的让行决策 | 连续横穿没有足够空隙 | src/TGH-Planner/TGH_Planner/plan_manage/test/spacetime_test.cpp | Passage.MergeAndRejectShortGap | 2.1/2.3/2.6 | 🟢 |
| 行驶中的让行决策 | 当前通道受阻且存在旁路 | src/TGH-Planner/TGH_Planner/plan_manage/test/traffic_hold_test.cpp | TrafficHold.SelectVerifiedDetour | 2.4/2.5/3.2 | 🟢 |
| 行驶中的让行决策 | 一次重规划失败仍有可用轨迹 | src/TGH-Planner/TGH_Planner/plan_manage/test/traffic_hold_test.cpp | TrafficHold.RecertifyOnce | 2.5/2.7/2.8 | 🟢 |
| 行驶中的让行决策 | 更换目标或超出预算 | src/TGH-Planner/TGH_Planner/plan_manage/test/traffic_hold_test.cpp | TrafficHold.RejectObsoleteOrLatePlan | 2.5/2.7/2.8 | 🟢 |
| 行驶中的让行决策 | 失去安全停车位置 | src/TGH-Planner/TGH_Planner/plan_manage/test/traffic_hold_test.cpp | TrafficHold.YieldWithoutDelay | 2.6/2.8/3.1 | 🟢 |
| 行驶中的让行决策 | 行驶时实测输入失效 | src/TGH-Planner/TGH_Planner/plan_manage/test/traffic_hold_test.cpp | TrafficHold.StaleOverridesForecast | 2.6/2.8/3.1 | 🟢 |
| 行驶中的让行决策 | 原有等待保护与档位隔离 | src/TGH-Planner/TGH_Planner/plan_manage/test/traffic_hold_test.cpp | TrafficHold.PreserveGuardAndLowerLevels | 2.3/2.8/3.1/3.2 | 🟢 |
| 途中停稳与通行效率的独立评测 | 横穿期间缺少观测 | docs/dpcbf/test_ros_experiment.py | test_unobserved_crossing_rejects_trial | 1.1/1.2/1.3/3.2/3.3 | 🟢 |
| 轨迹提交与重试 | 四档提交新轨迹 | src/TGH-Planner/TGH_Planner/plan_manage/test/traffic_hold_test.cpp | TrafficHold.CommitOnlyValidatedPlan | 2.4/2.5/2.8 | 🟢 |
| 轨迹提交与重试 | 规划失败后重试 | src/TGH-Planner/TGH_Planner/plan_manage/test/traffic_hold_test.cpp | TrafficHold.BrakeAndWaitBeforeRetry | 2.7/2.8/3.1 | 🟢 |
| 轨迹提交与重试 | 行驶中搜索不能按时结束 | src/TGH-Planner/TGH_Planner/plan_manage/test/traffic_hold_test.cpp | TrafficHold.BrakeBeforeSearchDeadline | 2.5/2.8/3.1/3.3 | 🟢 |

## 方案评审

### Spec Compliance

- 已对照四份基线完成 `scope-large` 全量评审。提前减速、跟随、绕行及必要停车回应了原需求。变更规格 12 个场景与账本中的 12 个具名测试逐项匹配，均为待实施状态。
- 实跑 `PATH="$HOME/.local/bin:$PATH" OPENSPEC_TELEMETRY=0 openspec validate reduce-avoidable-stops --type change --json`，退出码 0，1 项通过，`issues` 为空。跨要求的重试语义仍有冲突，见问题 1。

### Security

- 保留 YIELD、输入过期制动、等待点驶离及到达后监视。脚本预告只能追加否决。未发现新增底盘控制来源、凭证或权限风险。周期更新的制动时限和离线保护覆盖仍需补强，见问题 2、3。

### Code Quality

- 已复核 `waiting.json` 的 `after[3]` 和 `logs/traffic_replay_4_44597.log`。16 次保持中，11 次 RETRY 对应 WINDOW 4 次共 7.342 秒、RESERVE 3 次共 2.625 秒、TRIG 3 次共 9.362 秒、HORIZON 1 次共 0.933 秒。优先改进候选生成有证据支持。
- 区分实测停稳、保持和过滤无解合理。五对回放、超时计入中位数及爬行约束可供验收。20% 改善是拟议目标，现有记录无法推算收益。

### Code Consistency

- 时序计算和发布权留在规划包，复用搜索评分及过滤预演，评测只读，未新增循环依赖。保留 ROS 消息和低档行为，支持独立回退。
- 已标注①②不变、③仿真装配高危及④数据流，列出了主要调用方。新增离线入口仍需补列，见问题 4。

### Issues

1. **[critical] 续行例外与基线的失败重试规则冲突。** `openspec/specs/traffic-planning/spec.md:9–19` 要求无可提交候选即保持，默认停稳并等待 0.25 秒后重试。变更 `specs/traffic-planning/spec.md:44–46` 允许无新轨迹时不发布、不保持，最迟下一周期重试。建议将「轨迹提交与重试」也纳入 MODIFIED，明确一次续行复核成功的例外，以及复核失败或第二次无解时恢复原规则，补齐对应账本断言。
2. **[critical] 周期更新缺少可执行的限时制动保障。** `design.md:72–74` 将 HORIZON 纳入共享截止时间，但只明确提前更新不得启动无法限时完成的调用，分步提交也只明确覆盖提前更新。`plan_manage/src/planner_manager.cpp:394–411` 可同步调用两次搜索，`path_searching/src/kinodynamic_astar_2D.cpp:169–182,387–390` 按搜索状态及节点上限退出。单线程中若搜索跨过最迟制动时刻，返回后拒发已来不及按时保持。建议对两类更新及续行重试统一规定调用前的剩余预算检查、无法证明有界时的保守处理和分步复核。慢搜索测试应断言保持请求的实际发出时刻。
3. **[critical] 允许缺测区段通过全程安全验收。** `design.md:82` 仅排除障碍物覆盖率不足 99% 的记录，`docs/dpcbf/ros_experiment.py:51–57,137–139` 对超出快照有效期的区间不计算保护余量。80 秒回放可漏掉 0.8 秒，仍可能满足两个余量指标，与变更 `specs/traffic-planning/spec.md:16` 的缺测拒绝要求冲突。建议保留旧报告口径，新增比较器要求整个验收区间均有有效扫掠证据，并用横穿发生在缺口内的样本验证拒绝。
4. **[warning] 新增离线比较入口未列入调用方分析。** `proposal.md:47–49` 将③限定为仿真测试入口，`tasks.md:26–32,138–141` 另新增独立命令 `compare_stops.py`。建议补列③高危新增入口、两组报告的字段及版本要求、退出码和直接调用方，注明现有回放命令不依赖该工具。

### Verdict
MUST_FIX_CRITICAL
reviewed-by: subagent
先修正重试契约、周期更新限时保障和全程安全验收，再复评。

## 初审修订记录

已同步修改「轨迹提交与重试」，明确一次续行的条件和失败后原规则。三类行驶更新统一使用限时搜索、调用前检查与分步复核，验证实际制动发布时刻。离线比较要求全程有效扫掠，追加观测缺口、发布、重试和限时四个场景。已补列限时搜索和离线比较工具的调用方及兼容要求。

## 方案复评

### Spec Compliance

- 对照四份基线复评 `scope-large` 全量清单。提前减速、跟随、已有旁路和必要制动覆盖原需求。变更规格的 16 个场景均对应唯一具名测试，任务引用逐项匹配，均待实施。
- 「轨迹提交与重试」与「行驶中的让行决策」已统一。仅首次合格更新可续行一次，复核失败或强制重试仍无解即保持，恢复默认 0.25 秒和 0.05 m/s 的重试门槛。
- 在 `mynav` 实跑 `PATH="$HOME/.local/bin:$PATH" OPENSPEC_TELEMETRY=0 openspec validate reduce-avoidable-stops --type change --json`，退出码 0，1 项通过，`issues` 为空。

### Security

- `design.md:72–79` 将提前更新、HORIZON 和续行重试纳入统一预算，要求调用前检查、无界调用拒绝、分步复核及实际保持发布时间断言。保留输入失效、YIELD、等待点和到达后保护。
- `design.md:87–90` 要求两组全程有效扫掠，按纳秒排查首尾及内部缺口，缺测即拒绝比较。原回放退出条件独立保留。未发现新增控制来源、权限或凭证风险。

### Code Quality

- 通道预选与最终样条共用时序计算，已提交状态与失败候选分离。五对回放联合考核停稳、爬行、到达、保护余量与制动时限，可据实复盘。20% 改善仍是待验证目标。
- `planner_manager.cpp:396–418` 现有分支将非 `NO_PATH` 状态视为成功。落实独立超时状态时，两处都须先退出超时分支，避免二次搜索或提取未完成轨迹。任务 2.5 已要求验证中止及旧入口兼容性。

### Code Consistency

- 规划包持有决策和发布权，搜索包只接收中止判据，评测只读。未发现新增循环依赖或隐式共享状态。保留原 `search` 签名、低档行为与 ROS 接口，可独立回退。
- `proposal.md:43–51` 已标注①③高危、②不变及④返回语义，列全两个搜索调用点、仿真装配与离线比较入口。两次搜索共用同一截止约束，比较工具明确输入版本、调用方和退出码。

### Issues

未发现未解决的 critical 或 warning。实际搜索时延、制动发布时刻和通行收益须在实施后验证。

Ruling: 推翻初审 MUST_FIX_CRITICAL。重试例外已写入两项关联规格，三类更新均有可中止计算与制动时限约束，离线验收拒绝任何观测缺口，新增入口的调用方分析已补齐。

### Verdict
APPROVED
reviewed-by: subagent
方案复评通过，可进入实施阶段。

## 实际系统工程影响 vs 预期

### 原始需求与交付范围

用户希望车辆遇到障碍物时有比反复刹停更好的处理方式。四档现在优先验证原速通行，再考虑提前错开横穿时段、跟随慢车或使用已有旁路。安全条件不成立时仍然制动。单次横穿实测从障碍物身后通过，途中未停稳。六目标回放中仍有必要的等待。

**实际影响的分系统**　改动集中在交通规划、拓扑候选评价、限时搜索和离线评测。轨迹跟踪、DPCBF 和车辆仿真继续使用原 ROS 接口与控制参数。主组 13 次仿真中，332 条规划决策与发布、MPC 接收的样条数量逐次相符。

**实际是局部优化还是全局协调**　规划器结合实测运动、障碍物预测和过滤反馈，协调速度、通道、重试时机及可安全等待的位置。规划器仍是唯一的轨迹发布方，DPCBF 仍约束最终指令。

### 实际整体性能变化

同一六目标序列和 12 个动态障碍物，变更前后各回放五次。对照构建为 `e07b2312`，验收构建为 `2e12c769`。数据见[联合判定](../../../../docs/dpcbf/results/stops_comparison.json)及[回放与专项记录](../../../../docs/dpcbf/IMPLEMENTATION.md)。

| 指标 | 验收目标 | 对照 | 验收构建 |
|---|---|---:|---:|
| 途中停稳总次数 | 减少至少 20% | 32 | 22，减少 31.25% |
| 低速爬行总时长 | 不增加 | 17.005 s | 9.131 s |
| 80 秒内到达 | 至少 4 次且不低于对照 | 2/5 | 5/5 |
| 到达时间中位数，超时按 80 秒计 | 不超过对照的 105% | 80.000 s | 64.224 s |
| 最小保护余量 | 非负 | −0.547 m | +0.211 m |
| 保护距离侵入时长 | 为零 | 18.182 s | 0 s |

**局部优化的实际全局影响与需求权衡**　五次候选回放均覆盖到达后至少 12 秒。爬行减少，按时到达率提升，安全和通行目标同时达标。途中累计停稳从 147.57 秒增至 154.75 秒，增加 7.18 秒。包含制动和到达后监视的保持命令累计时长从 186.94 秒增至 228.99 秒。减少启停次数并不保证缩短总等待，后续可把等待时长单独纳入目标。本次未放宽保护距离、超时或覆盖要求。

### 模型验证与基线契约

**预期行为模型已验证**，证据限于本机仿真及自动化测试。

- 固定横穿中，原速预计于 3.911 秒过线，落在 3.291 至 4.479 秒的占用区间。实测车辆于 5.503 秒从后方通过，5.890 秒完全驶离，此前未请求保持。过短间隙的拒绝由固定时序断言验证。
- 实测过期或安全停车位置即将丧失时仍触发原保护。主组 36 条限时决策全部按时，另有 [15 组延迟注入](../../../../docs/dpcbf/results/stops_deadlines.json)覆盖提前更新、周期更新与强制重试。主组未发生实际拓扑切换，旁路选择及唯一提交由双通道 ROS 测试验证。
- 对照[变更前基线](baseline/traffic-planning.md)，无新解时的默认保持规则增加一项明确例外。四档同目标行驶中首次提前或周期更新失败，只有原轨迹通过完整复核并具备后续制动条件时，才允许按原时钟短时续行一次。不得重发旧轨迹或解除已有保持。强制重试仍失败即保持。新轨迹提交校验、等待点驶离、目标恢复、到达后监视和低档行为均保留。

**预期之外的副作用**　[第七轮](../../../../docs/dpcbf/results/stops_iteration7.json)差速起步偏航后侵入保护距离 0.832 秒。补充航向偏差监测和原地驻留、滑行双重检查后，[八个专项场景](../../../../docs/dpcbf/results/stops_scenarios.json)及[另外两次差速复测](../../../../docs/dpcbf/results/stops_twist_rechecks.json)均到达且无侵入。主组和复测各有一条预测端点无法与未来实测配对，实际运动的扫掠覆盖完整。采集结束后仍出现既有的仿真退出异常。实车和硬实时性能未经验证。

**场景与测试覆盖账本**　3 条需求、16 个场景、16 个具名测试与 14 项任务三向闭合，55 对场景与任务关联双向一致，无孤项或 N/A。断言覆盖场景承诺，可通过改变输入或破坏约束证伪，直接核对结果数值、状态和 ROS 发布效果。例如观测出现 1 纳秒缺口即拒绝比较，重复提交旁路只允许收到一条决策。[独立收尾复评](reviews/20261212-170136-closing.md)确认初审四项问题均已修复。
