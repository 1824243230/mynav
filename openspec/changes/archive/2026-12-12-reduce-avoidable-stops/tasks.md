# 减少动态避障中可避免的停车

从 `mynav` 根目录执行，使用 [设计](design.md) 规定的时间和测量口径。每项先添加能暴露问题的测试，再改生产逻辑。逐项核对[覆盖账本](proposal.md)中的具名断言和[场景](specs/traffic-planning/spec.md)。文件列表包含输入、拟编辑文件和预期输出。

- Python 测试使用 `python3 -m unittest discover -s docs/dpcbf -p 'test_ros_experiment.py'`。
- ROS 命令前执行 `source /opt/ros/noetic/setup.bash`，构建后执行 `source devel/setup.bash`。规划包测试使用 `catkin_make run_tests_plan_manage -j3 -l5` 和 `catkin_test_results build/test_results/plan_manage`。搜索包同理替换为 `path_searching`。核对实际用例数和名称，不能只看构建退出码。
- `traffic_hold_test` 当前只编译交通、时空计算和测试文件。将待测决策抽取为规划包内部可注入时钟的函数，由真实状态机与测试共用。用 ROS 回放另验话题，避免把单元测试当作实际车辆表现。

## 实施顺序和缓冲

**关键链**　1.1 → 1.3 → 2.1 → 2.2 → 2.3 → 2.4 → 2.5 → 2.6 → 2.7 → 2.8 → 3.1 → 3.2 → 3.3。规划任务顺序共享同一工作树，仿真串行使用同一构建环境。跟踪、过滤和仿真仅做联合回归，无独立生产改造链。

按中型项目估算，关键链共 90 分钟，包含自动构建和回放等待。末尾 project buffer 为 35%，即 31.5 分钟。1.1 完成后可在采集对照期间独立进行 1.2，汇入 3.3 前的 feeding buffer 为 5 × 35% = 1.75 分钟。两处缓冲单列。

## 1. 仿真评测与对照采集

- [x] 1.1 记录发目标时刻并计算途中停稳、爬行与起步延迟，用分段里程计验证边界
  - 证据：初始 3 项红，分段计算后 Python 全套 22 项通过。包含 0.499999999 秒、双目标、过期观测与时间戳精度。
  - 文件：`docs/dpcbf/ros_experiment.py`、`docs/dpcbf/test_ros_experiment.py`、`docs/dpcbf/IMPLEMENTATION.md`
  - 风险：medium
  - 验证：运行 Python 测试。断言 0.49 秒不计、0.50 秒计一次，切换目标和重复保持不重复计数，起步前、目标内及到达后不计途中停车。校验 0.05、0.10、0.20 m/s 的等号边界和插值时长，保留旧字段。按纳秒记录有效观测区间和缺口。断言新鲜空快照有效，失效后的时间不得覆盖。
  - 覆盖 scenario：多目标途中停稳统计 / 低速爬行与超时 / 横穿期间缺少观测
  - 分系统影响：评测读取仿真里程计和目标记录
  - 依赖：无，保持现有导航版本
  - 估时：5 分钟

- [x] 1.2 实现离线双组比较并用合成回放验证达标与拒绝分支
  - 证据：4 个比较器 CLI 测试覆盖退出码与五对样本，22/22 通过。反转下降阈值、迟发和缺口校验均引发定向失败。按规格保留原版侵入证据，候选组任一次侵入均拒绝。
  - 文件：`docs/dpcbf/compare_stops.py`、`docs/dpcbf/test_ros_experiment.py`、`docs/dpcbf/IMPLEMENTATION.md`
  - 风险：medium
  - 验证：运行 Python 测试。断言 10 次降到 8 次且其余条件满足时通过，降到 9 次、增加爬行、超时两次、耗时超标、使用旧报告、样本缺失或任一次侵入均失败。覆盖零基数和计入超时后的中位数。用 80 秒中漏掉横穿的 0.1 秒和仅缺 1 纳秒的样本验证拒绝，含头尾和内部缺口。断言版本 1 的完整数据通过，达标、未达标、输入无效退出码分别为 0、1、2。
  - 覆盖 scenario：多目标途中停稳统计 / 低速爬行与超时 / 横穿期间缺少观测
  - 分系统影响：离线评测，不影响控制
  - 依赖：1.1
  - 估时：5 分钟

- [x] 1.3 构建未改规划的工作树并采集五次六目标对照，验证每次输入与报告完整
  - 证据：./build_tgh.sh 成功。原版五次独立 replay 4 均完成六次发送且全程覆盖，详见 docs/dpcbf/results/stops_before.json。按时 2/5，实测途中停稳 32 次、爬行 17.005 秒、4 次有侵入，超时和非零退出保留。
  - 文件：`docs/dpcbf/run_ros.sh`、`docs/dpcbf/rviz_goals.json`、`docs/dpcbf/results/stops_before.json`
  - 风险：high
  - 验证：运行 `./build_tgh.sh` 并加载工作空间，连续五次 `bash docs/dpcbf/run_ros.sh replay 4`。按设计第 6 节保存五份原始报告、退出码、版本及配置摘要。逐次检查六次发送和观测完整性。到时仍未到达的完整报告计为失败样本。用版本 1 采集有效区间，核对 100% 扫掠覆盖。
  - 覆盖 scenario：多目标途中停稳统计 / 低速爬行与超时 / 横穿期间缺少观测
  - 分系统影响：规划、跟踪、过滤和仿真的共同对照
  - 依赖：1.1，必须在改动规划前完成
  - 估时：12 分钟

## Code Review 1.3、2.1–2.4

### Spec Compliance
五份对照报告与原始 JSON、源码摘要一致，均发送六次目标且无覆盖缺口。合计停稳 32 次，爬行 17.005 秒。

### Security
四档最终提交存在绕过实测和通行约束的路径。

### Code Quality
已有 XML 显示时空 23 项、交通 11 项、时间排序 6 项通过。仅只读核查，未启动 ROS。

### Code Consistency
预选与重定时共用 `timings`，保留搜索包原有排序机制。

### Issues
1. **[critical]** `traffic.cpp:296,331–353` 仅保留倍率。偏航生成后和延迟提交复核均调用 `evaluate`，在 `spacetime.cpp:406` 丢失时窗、跟车及接近段停车限制。应按最新观测重建并复核这些约束，关联不确定时拒绝跟随。
2. **[critical]** `traffic.cpp:336,352–353` 仅新增倍率双检。原三档停车轨迹可能仅验脚本预告，刷新后实测预测冲突仍可放行。四档应先验实测，预告仅追加否决。
3. **[warning]** `traffic_hold_test.cpp:53–98` 旁路用例绕过 `Traffic::score`，提交用例只传布尔值，未验证几何或制动尾段失败时不换轨、不解锁。应补生产路径回归。
4. **[warning]** `spacetime.cpp:463–465` 仅末帧检查接近速度，稳定段仍可能持续缩距。应逐步核验稳定段间距并增加中途缩距、末帧等速的反例。

### Verdict
MUST_FIX_CRITICAL
reviewed-by: subagent

## Code Review：2.5–2.8 行驶更新与续行

### Spec Compliance
两次搜索共用中止判据，超时不会发起二次搜索。制动期限、续行复核和实际发布测试仍有缺口。

### Security
未新增控制来源。存在迟发保持、沿用失效通道的风险。

### Code Quality
只读核对源码与已有日志，未启动 ROS。

### Code Consistency
沿用原消息和单线程状态机，暂存候选与执行轨迹分离。

### Issues
1. **[critical]** `traffic.cpp:530–551` 空快照直接返回预算，跳过静态地图。其余情况按当前转角外推，仅验停留 0.25 秒。应沿实际轨迹连续核验至完整等待时域，首个不可证区段即截断。
2. **[critical]** `planner_manager.cpp:557–598,835–838` 三次优化只在首调用前检查，拓扑提交亦无中止判据。`kino_replan_fsm.cpp:228–234` 随后直接发布。应逐步核算耗时，超期前中止并保持，禁止迟发。
3. **[critical]** `traffic.cpp:556–563` 续行仅比对交还回调前缓存的引导路径。`kino_replan_fsm.cpp:549–553` 间隙内可重连或删除通道。应在复核时重查当前容器的有效编号与几何。
4. **[warning]** `traffic_hold_test.cpp:100–160` 手填 `issued`，未执行搜索、复核和状态转换。应注入慢调用及回调积压，记录真实发布动作。`kino_replan_fsm.cpp:503–509` 预算不足分支也须补记期限和保持时刻。

### Verdict
MUST_FIX_CRITICAL
reviewed-by: subagent

## 实施记录

基于当前工作树执行，原版快照保存在本地 logs/stops/original.tgz。预检比对了 proposal、design 和 16 个场景与 14 项任务的 55 对映射。搜索入口的两处生产调用均位于 planner_manager.cpp，回放入口位于 run_ros.sh。对照组数据不要求满足改动后性能和安全目标。未削减回放矩阵。

## Code Review：1.1 / 1.2 停稳统计与离线比较

### Spec Compliance
> - [x] 目标切分、停稳重计、爬行和旧字段符合设计，候选组侵入将阻止通过。
> - [ ] 目标发送与到达时间的交叉校验不完整。

### Security
未发现新增控制接口、凭证或权限风险。

### Code Quality
执行 `python3 -m unittest discover -s docs/dpcbf -p 'test_ros_experiment.py'`，22 项通过。额外合成样本复现下列问题。

### Code Consistency
沿用现有回放报告与独立 Python 单元测试，无新增运行依赖。

### Issues
1. **[critical]** `docs/dpcbf/compare_stops.py:43–48,67–69` 允许六个目标均于第 60 秒发送，且同秒确认到达，整组仍通过。建议限制迟发并要求末次发送后至少持续 1 秒才能确认到达。
2. **[warning]** `docs/dpcbf/compare_stops.py:53–55` 允许到达耗时 60 秒、起步延迟 71 秒、停稳 70 秒的样本通过。建议用实际行程时长约束起步延迟和停稳、爬行的时长之和。
3. **[warning]** `docs/dpcbf/ros_experiment.py:247–250,380–382` 先转换浮点秒再恢复纳秒。回放起点为 1700000000 秒时，实测 1 纳秒缺口消失。当前仿真起点约 2657 秒，未复现精度损失。建议直接保留纳秒时间戳，或拒绝精度不足的时间范围。

### Verdict
MUST_FIX_CRITICAL
reviewed-by: subagent
先修正目标发送与到达时序校验，再复评。本次只运行离线测试，未运行 ROS。

## Code Review：1.1 / 1.2 停稳统计与离线比较复评

### Spec Compliance
目标迟发、到达确认、行程时长及纳秒缺口校验已覆盖初审反例。保留对照组侵入记录，候选组任一侵入均拒绝达标。

### Security
未发现新增控制接口、凭证或权限风险。

### Code Quality
实跑 `python3 -m unittest discover -s docs/dpcbf -p 'test_ros_experiment.py'`，22 项全部通过。独立复测确认六目标同秒迟发、行程时长矛盾和末次发送后仅 0.999 秒到达均被拒绝，满 1 秒通过。仿真起点 2657 秒时准确识别 1 纳秒缺口，精度不足的时间轴不予认证。

### Code Consistency
沿用原回放字段和退出条件，新增校验仅作用于离线验收。

### Issues
未发现遗留 critical 或 warning。

Ruling: 推翻初审 MUST_FIX_CRITICAL。`compare_stops.py:43–50,65–74` 已补齐目标与行程时序校验，`ros_experiment.py:250–257` 已拒绝认证精度不足的时间轴，初审三项问题均已复验解决。

### Verdict
APPROVED
reviewed-by: subagent
任务 1.1、1.2 可继续。此次仅核验离线评测，未运行 ROS。

## 2. 动态交通规划

- [x] 2.1 实现弧长冲突区、占用合并与有限调速试算，用已知空隙验证进入和退出时刻
  - 证据：spacetime_test 的 Passage 组覆盖原速、可达空隙、相切、间隙合并和延后接近。时空测试 26 项全过。反转时窗放行条件的变异触发失败。
  - 文件：`src/TGH-Planner/TGH_Planner/plan_manage/src/passage.hpp`、`src/TGH-Planner/TGH_Planner/plan_manage/src/spacetime.cpp`、`src/TGH-Planner/TGH_Planner/plan_manage/test/spacetime_test.cpp`
  - 风险：high
  - 验证：执行规划包测试。空路保持倍率 1，三档错过的可达空隙应有新增候选。断言 1.40 至 1.80 秒的空隙容不下 0.45 秒通行，相切、步间横穿、重叠、自交和未观察到退出时刻均不能误放。
  - 覆盖 scenario：原速能够通过 / 短时横穿后通过 / 连续横穿没有足够空隙
  - 分系统影响：动态交通规划的时空预测
  - 依赖：1.3
  - 估时：5 分钟

- [x] 2.2 加入同向慢行候选，用急停与误关联样本验证车距和否决条件
  - 证据：FollowWithoutClosing 及 StableFollowingCannotCloseAndMatchSpeedOnlyAtEnd 等通过。实测关联变化、前车急停与稳定段缩距会否决原动作。
  - 文件：`src/TGH-Planner/TGH_Planner/plan_manage/src/passage.hpp`、`src/TGH-Planner/TGH_Planner/plan_manage/src/spacetime.cpp`、`src/TGH-Planner/TGH_Planner/plan_manage/test/spacetime_test.cpp`
  - 风险：high
  - 验证：执行规划包测试。测量稳定段纵向间距不减，初始减速和前车急停仍满足保护及制动约束。斜穿、对向或身份歧义不得触发同向放行。每路额外候选不超过两个。
  - 覆盖 scenario：同向慢行
  - 分系统影响：动态交通规划的速度选择
  - 依赖：2.1
  - 估时：5 分钟

- [x] 2.3 将同一计算接入通道预选和样条重定时，验证过滤后实际通行时间及制动尾段
  - 证据：RetimingPreservesEntrySpeed、RebuildBeforeCommitUsesFreshGapAndLeader 与 SafeForecastCannotOverrideLiveConflict 通过。偏航和回调之后复核使用最新关联，丢失跟车关系就拒绝。
  - 文件：`src/TGH-Planner/TGH_Planner/plan_manage/src/passage.hpp`、`src/TGH-Planner/TGH_Planner/plan_manage/src/spacetime.cpp`、`src/TGH-Planner/TGH_Planner/plan_manage/src/traffic.cpp`、`src/TGH-Planner/TGH_Planner/plan_manage/include/plan_manage/traffic.h`、`src/TGH-Planner/TGH_Planner/plan_manage/test/spacetime_test.cpp`、`src/TGH-Planner/TGH_Planner/plan_manage/test/traffic_hold_test.cpp`
  - 风险：high
  - 验证：执行规划包测试。在两处分别断言中间倍率可通过、原速可行不变、首段导数连续。注入控制过滤后错窗和末端仍有速度的样本，拒绝不安全候选。验证无脚本预告仍可工作，零至三档候选集不变。
  - 覆盖 scenario：原速能够通过 / 短时横穿后通过 / 同向慢行 / 连续横穿没有足够空隙 / 原有等待保护与档位隔离
  - 分系统影响：动态交通规划复用 DPCBF 预演
  - 依赖：2.2
  - 估时：5 分钟

- [x] 2.4 接入提前选路的时间成本，用双通道样本验证原路保留和失败换路
  - 证据：SelectVerifiedDetour 通过实际 Traffic::score 核验 1.0 m 处全拒绝、1.3 m 处只选可转入的通道。时序排名、TCBS 与提交中断均见 path_searching XML。
  - 文件：`src/TGH-Planner/TGH_Planner/plan_manage/src/traffic.cpp`、`src/TGH-Planner/TGH_Planner/plan_manage/src/planner_manager.cpp`、`src/TGH-Planner/TGH_Planner/plan_manage/test/traffic_hold_test.cpp`、`src/TGH-Planner/TGH_Planner/path_searching/test/path_reliability/PathReliabilityRankingTest.cpp`
  - 风险：high
  - 验证：执行规划包及搜索包测试。当前路受阻时选择通过验证的旁路，同路其他倍率仍可用时先尝试。分别断言默认最低成本、TCBS 切换阈值两侧及等号、失败排除、每周期默认最多三个通道和仅一次提交。验证几何或制动尾段失败时不替换轨迹、不解除保持。
  - 覆盖 scenario：当前通道受阻且存在旁路 / 四档提交新轨迹
  - 分系统影响：动态交通规划与既有拓扑评分接口
  - 依赖：2.3
  - 估时：5 分钟

- [x] 2.5 给行驶中更新增加共享截止时间及待提交结果，用可控时钟验证过期与中断
  - 证据：混合 A* 限时入口、拓扑取消、回调后提交均通过。BrakeBeforeSearchDeadline 记录 3 类更新 × 5 类延迟的实际测试话题发布时间。另有 75 ms 预算的 CallbackBacklogCannotPostponeBraking 独立线程测试。
  - 文件：`src/TGH-Planner/TGH_Planner/plan_manage/src/planning_deadline.hpp`、`src/TGH-Planner/TGH_Planner/plan_manage/include/plan_manage/planner_manager.h`、`src/TGH-Planner/TGH_Planner/plan_manage/src/planner_manager.cpp`、`src/TGH-Planner/TGH_Planner/plan_manage/src/traffic.cpp`、`src/TGH-Planner/TGH_Planner/plan_manage/include/plan_manage/traffic.h`、`src/TGH-Planner/TGH_Planner/plan_manage/include/plan_manage/kino_replan_fsm.h`、`src/TGH-Planner/TGH_Planner/plan_manage/src/kino_replan_fsm.cpp`、`src/TGH-Planner/TGH_Planner/plan_manage/test/traffic_hold_test.cpp`、`src/TGH-Planner/TGH_Planner/path_searching/include/path_searching/kinodynamic_astar_2D.h`、`src/TGH-Planner/TGH_Planner/path_searching/src/kinodynamic_astar_2D.cpp`
  - 风险：high
  - 验证：执行规划包测试。注入搜索延迟、回调积压、时间回跳、输入刷新与提交前目标变化。验证所有尝试共用同一截止时间，复核前无提交，超时不换轨迹、不解锁并触发原保护。计时日志须包含失败尝试。给首次与二次搜索接入同一限时判据。对提前更新、周期更新和续行重试分别注入不可限时调用和可中止的慢搜索，断言前者未启动、后者及时退出且不触发二次搜索。记录实际保持发布时间，要求不晚于最迟安全制动时刻。执行搜索包测试，原 search 行为不变。
  - 覆盖 scenario：当前通道受阻且存在旁路 / 一次重规划失败仍有可用轨迹 / 更换目标或超出预算 / 四档提交新轨迹 / 行驶中搜索不能按时结束
  - 分系统影响：动态交通规划的状态与发布时序以及搜索包的限时中止
  - 依赖：2.4
  - 估时：5 分钟

- [x] 2.6 接入提前调速事件并用优先级冲突样本验证安全制动在同次检查生效
  - 证据：实测检查触发 YIELD 与过期输入 STALE，不满足搜索条件。新目标、等待点驶离和低档位隔离分别由 TrafficHold 系列覆盖。
  - 文件：`src/TGH-Planner/TGH_Planner/plan_manage/src/traffic.cpp`、`src/TGH-Planner/TGH_Planner/plan_manage/include/plan_manage/traffic.h`、`src/TGH-Planner/TGH_Planner/plan_manage/include/plan_manage/kino_replan_fsm.h`、`src/TGH-Planner/TGH_Planner/plan_manage/src/kino_replan_fsm.cpp`、`src/TGH-Planner/TGH_Planner/plan_manage/test/traffic_hold_test.cpp`、`src/TGH-Planner/TGH_Planner/plan_manage/test/spacetime_test.cpp`
  - 风险：high
  - 验证：执行规划包测试。验证无风险不新增事件、预测横穿或将追上慢车时提早更新，短空隙不得闯入。叠加 YIELD、封路、输入过期及有效脚本预告时断言原保持优先，原 WINDOW、RESERVE 修复次数不增加。
  - 覆盖 scenario：原速能够通过 / 短时横穿后通过 / 同向慢行 / 连续横穿没有足够空隙 / 失去安全停车位置 / 行驶时实测输入失效
  - 分系统影响：动态交通规划的执行监视
  - 依赖：2.5
  - 估时：5 分钟

- [x] 2.7 隔离已提交通道和失败候选，验证剩余轨迹及下一次检查点的停车条件
  - 证据：RecertificationRequiresLiveMapAndIdentity 逐项核验原编号、起点时间、几何、静态墙、制动尾段、偏离与不足时域。无法复原时窗或跟车关系时不续行。几何或制动受阻的候选零提交、零解锁。
  - 文件：`src/TGH-Planner/TGH_Planner/plan_manage/include/plan_manage/planner_manager.h`、`src/TGH-Planner/TGH_Planner/plan_manage/src/planner_manager.cpp`、`src/TGH-Planner/TGH_Planner/plan_manage/include/plan_manage/traffic.h`、`src/TGH-Planner/TGH_Planner/plan_manage/src/traffic.cpp`、`src/TGH-Planner/TGH_Planner/plan_manage/test/traffic_hold_test.cpp`
  - 风险：high
  - 验证：执行规划包测试。比较目标代次、样条编号、通道和几何。对地图突变、同坐标新目标、偏离、剩余时域不足、跟踪滞后及制动尾段被阻逐一断言拒绝，验证失败不能污染已提交快照。复核失败必须保留原目标进入保持。
  - 覆盖 scenario：一次重规划失败仍有可用轨迹 / 更换目标或超出预算 / 规划失败后重试
  - 分系统影响：动态交通规划的剩余轨迹复核
  - 依赖：2.6
  - 估时：5 分钟

- [x] 2.8 限制同一轨迹只续行一次，验证重试期限和等待点保护并更新实现说明
  - 证据：RecertifyOnce、BrakeAndWaitBeforeRetry、DispatchDefersCommitForFreshInput 等通过。只允许一次续行，监视覆盖重试前间隔，重试不延长原截止。见 docs/dpcbf/IMPLEMENTATION.md 四档决策。
  - 文件：`src/TGH-Planner/TGH_Planner/plan_manage/include/plan_manage/kino_replan_fsm.h`、`src/TGH-Planner/TGH_Planner/plan_manage/src/kino_replan_fsm.cpp`、`src/TGH-Planner/TGH_Planner/plan_manage/test/traffic_hold_test.cpp`、`docs/dpcbf/IMPLEMENTATION.md`
  - 风险：high
  - 验证：执行规划包测试。测试使用生产状态转换逻辑和可观察的发布动作记录，禁止仅测试副本。首次合格续行不重发、不改时间或编号，最迟下一监测周期重试，二次失败立即保持。换目标、超期、失效和已保持禁用续行，覆盖等待驶离、反向目标及到达后监视。对续行复核失败及二次无解，断言在 0.25 秒前或速率超过 0.05 m/s 时禁止常规重试，到期且低速才允许。核对三类更新的实际制动时间和仅成功提交才能解除保持。
  - 覆盖 scenario：一次重规划失败仍有可用轨迹 / 更换目标或超出预算 / 失去安全停车位置 / 行驶时实测输入失效 / 原有等待保护与档位隔离 / 四档提交新轨迹 / 规划失败后重试 / 行驶中搜索不能按时结束
  - 分系统影响：动态交通规划与跟踪、过滤的保持接口
  - 依赖：2.7
  - 估时：5 分钟

## 3. 闭环回归和对照验收

- [x] 3.1 编译并执行五个包的回归，核对保持与输入失效保护
  - 证据：./build_tgh.sh 和五包 run_tests 成功，catkin_test_results 汇总 223 项，零失败、错误、跳过。去除嵌套汇总及启动包装后为 114 个不同用例。plan_manage 47、path_searching 38、dpcbf 17、car_mpc 7、bspline_opt 5。构建和测试日志位于本机 logs/stops/accept_build_8.log、logs/final_traffic_tests.log。15 组保持发送时刻见 [时限数据](../../../../docs/dpcbf/results/stops_deadlines.json)。
  - 文件：`src/TGH-Planner/TGH_Planner/plan_manage/CMakeLists.txt`、`src/TGH-Planner/TGH_Planner/plan_manage/test/traffic_hold.test`、`src/TGH-Planner/TGH_Planner/plan_manage/test/traffic_hold_test.cpp`
  - 风险：high
  - 验证：运行 `./build_tgh.sh`，重新加载工作空间后执行 `catkin_make run_tests_plan_manage run_tests_dpcbf run_tests_car_mpc run_tests_path_searching run_tests_bspline_opt -j3 -l5` 及 `catkin_test_results build/test_results`。核对五包 XML 实际执行，所有新增具名用例及原回归均无失败、错误或漏跑。核验三类超时用例的实际保持时刻和重试门槛。
  - 覆盖 scenario：失去安全停车位置 / 行驶时实测输入失效 / 原有等待保护与档位隔离 / 规划失败后重试 / 行驶中搜索不能按时结束
  - 分系统影响：规划、跟踪、过滤及其包间依赖
  - 依赖：2.8
  - 估时：6 分钟

- [x] 3.2 新增单次短横穿仿真并回归已有等待、旁路及到达后监视，核对全程保护余量
  - 证据：按下列八条命令独立运行。[场景报告](../../../../docs/dpcbf/results/stops_scenarios.json) 8/8 到达，无侵入或扫掠缺口，20 条受限决策均按时。单次横穿预计 3.911 秒冲突，实测 5.503 秒从后方通过，途中零停稳。双通道 SelectVerifiedDetour 重复提交实测一条 TimePlan。
  - 文件：`docs/dpcbf/run_ros.sh`、`docs/dpcbf/rolling.yaml`、`docs/dpcbf/ros_experiment.py`、`docs/dpcbf/IMPLEMENTATION.md`、`docs/dpcbf/results/stops_scenarios.json`
  - 风险：high
  - 验证：用 `bash docs/dpcbf/run_ros.sh` 分别运行 `rolling 4`、`paired 4`、`blocked 4`、`waiting 4`、`parked 4`、`waiting 4 traffic_forecast:=false`、`demo 4 enable_tcbs:=true`、`demo 4 Diff_Model:=true`。固定横穿需证明原速时段相交、实测从后方通过且途中停稳 0 次。另用双通道测试复核仅发布一次。各场景要求到达、观察完成、最小保护余量非负、侵入为零。新评测要求所有时段均有有效扫掠依据。
  - 覆盖 scenario：短时横穿后通过 / 当前通道受阻且存在旁路 / 原有等待保护与档位隔离 / 横穿期间缺少观测
  - 分系统影响：仿真、规划、跟踪、过滤的闭环行为
  - 依赖：3.1
  - 估时：15 分钟

- [x] 3.3 重复五次六目标回放并生成对照报告，按联合验收条件判定
  - 证据：[联合判定](../../../../docs/dpcbf/results/stops_comparison.json) 退出 0，7 项全绿。停稳 32→22 次，累计停稳 147.57→154.75 秒，爬行 17.01→9.13 秒，按时到达 2→5 次，中位数 80→64.224 秒。全程含到达后至少 12 秒观察，最小余量 0.21119 米，零侵入，覆盖完整。16 条受限决策均按时。
  - 文件：`docs/dpcbf/run_ros.sh`、`docs/dpcbf/compare_stops.py`、`docs/dpcbf/results/stops_before.json`、`docs/dpcbf/results/stops_after.json`、`docs/dpcbf/results/stops_comparison.json`
  - 风险：high
  - 验证：按 1.3 原配置重跑五次，执行 `python3 docs/dpcbf/compare_stops.py docs/dpcbf/results/stops_before.json docs/dpcbf/results/stops_after.json`。保存逐次明细和总表。要求用例全部有效、停稳总次数下降至少 20%（零基数单列）、爬行不增加、按时到达 ≥4 且不少于对照、中位数 ≤105%、全程含到达后 12 秒无侵入、无超期发布。任一不满足报告实际失败并返回非零。两组均须 100% 有效扫掠覆盖，核对候选组实际保持时刻不晚于制动期限。
  - 覆盖 scenario：多目标途中停稳统计 / 低速爬行与超时 / 横穿期间缺少观测 / 行驶中搜索不能按时结束
  - 分系统影响：全链路通行效率和等待安全
  - 依赖：3.2、1.2
  - 估时：12 分钟

## Code Review 1.3、2.1–2.8 复评

### Spec Compliance
五份对照与原始报告、场景和源码摘要一致，停稳 32 次，爬行 17.005 秒。新轨提交已重建时序约束，停车候选先验实测。空快照仍检查地图，续行前重查当前通道。

### Security
单线程回调积压仍可能导致制动保持迟发。

### Code Quality
只读复核代码和离线报告，未运行 ROS。

### Code Consistency
沿用搜索中止判据、规划发布权和原有消息接口。

### Issues
1. **[critical]** `planning_deadline.hpp:55–61` 只预留 42 ms 便交还队列。按 `traffic_hold_test.cpp:129–132,174–178` 的 75 ms 预算和 50 ms 积压，将搜索改为 30 ms 即允许交还，最快 80 ms 才能保持。应在无法保证按时回调时先制动。
2. **[critical]** `planner_manager.cpp:623,1346,1357` 感知和偏航优化缺逐次预算检查，`topo_prm.cpp:1998–2027` 选路循环未传中止判据。应限定各段耗时。
3. **[critical]** `planning_deadline.hpp:30–46` 续行只查授权截止，重试重置期限。`traffic.cpp:625–634` 仅验下一检查点，可能越过 80 ms 后失去停车位、200 ms 又恢复的区间。应验证连续前缀并保留原制动期限。
4. **[critical]** `traffic.cpp:615–646` 允许 APPROACH 续行，却未保存已提交时序，复核默认 `Timing{1.}`，可能漏验稳定跟车缩距或接近段越界。无法重建时应拒绝续行。
5. **[warning]** `traffic_hold_test.cpp:115–125` 仍只传布尔值，缺几何和制动尾段失败后不换轨、不解锁的生产路径断言。

### Verdict
MUST_FIX_CRITICAL
reviewed-by: subagent

## Code Review 1.3、2.1–2.8 再复评

### Spec Compliance
已按控制周期逐步检查至重试截止。感知、两次偏航优化及拓扑选路已接入中止判据。

### Security
`BrakeWatchdog` 独立按双时钟请求保持，覆盖原 75 ms 预算下搜索后回调积压的反例。续行至重试之间仍有空档。

### Code Quality
`traffic_hold_test.cpp:362–385` 已以实际地图障碍和制动尾段触发拒绝，核对零发布、零解锁。只读复核，未运行 ROS。

### Code Consistency
看门狗复用原保持话题，轨迹发布权留在状态机。

### Issues
1. **[critical]** `kino_replan_fsm.cpp:257–260,450–465,532–534` 续行前撤销看门狗，重试进入下一回调才重启。若第 190 ms 起队列积压 150 ms，最早第 340 ms 保持，已过 320 ms 截止。应连续监视至重试接管。
2. **[critical]** `spacetime.cpp:408` 复核可新增前车关联，`traffic.cpp:390–396,644–645` 仍按初选的 `following` 记录。初选未关联、提交时才确认跟车的减速样条可能在续行时漏查缩距。应按最终复核结果锁定跟车限制。

### Verdict
MUST_FIX_CRITICAL
reviewed-by: subagent

## Code Review 1.3、2.1–2.8 续行复评

### Spec Compliance
上次复评的两项 critical 均已修复。

### Security
`kino_replan_fsm.cpp:267–276,306–308,554–566` 在续行后立即启动独立看门狗，直至重试预算计算完成。若已触发保持，重试即终止。`planning_deadline.hpp:44–52,107–116` 将原反例的重试截止限制为 320 ms，双时钟任一达到提前 12 ms 的触发点即可请求保持，无需等主回调恢复。

### Code Quality
只读复核两处修改，未运行 ROS。结论限于本地仿真设计。

### Code Consistency
`traffic.cpp:390–399,649–650,611` 将复核新增的前车关联写回 `following`，提交时保存时序限制，续行时直接拒绝。`spacetime.cpp:408–409` 在后续复核丢失关联时同样拒绝。

### Issues
本次范围内无遗留 critical 或 warning。

Ruling: 推翻上次 MUST_FIX_CRITICAL。续行等待期间已有独立制动监视，提交时新增的跟车限制也已保留。

### Verdict
APPROVED
reviewed-by: subagent

## Code Review 3.1 五包回归

### Spec Compliance
构建日志与五包 XML 一致。catkin 汇总 207 项，去重并排除启动包装后 106 项，零失败、错误、跳过。具名用例均已执行。

### Security
源码在实测失效时请求保持。几何或制动尾段失败时，测试确认零提交、零解锁。

### Code Quality
三类更新共 15 组测试话题记录，保持最迟于 50 ms 发出，均在 75 ms 期限内。重试覆盖 0.25 秒与 0.05 m/s 边界。仅只读核查，未启动 ROS。

### Code Consistency
测试复用生产提交和重试判据。

### Issues
1. **[warning]** `traffic_hold_test.cpp:319–325,539–541` 前者未发送预告，后者预告与实测均过期。建议保持预告新鲜，分别使里程计和障碍物快照过期，断言保持且禁止提交，直至输入恢复。

### Verdict
APPROVED
reviewed-by: subagent

## Code Review 3.2 八场景

### Spec Compliance
八组均到达并完成配置的观察，扫掠覆盖 100%，侵入 0 秒。各组最小保护余量如下。

| 四档场景 | 到达后观察（秒） | 最小余量（米） |
|---|---:|---:|
| rolling | 12 | 0.904 |
| paired | 0 | 0.970 |
| blocked | 0 | 0.739 |
| waiting | 10 | 1.307 |
| parked | 15 | 0.370 |
| waiting 关闭预告 | 10 | 0.517 |
| demo 启用 TCBS | 0 | 0.553 |
| demo 差速 | 0 | 0.765 |

rolling 按标称 1 m/s 推算的 3.951 秒落在实测占用区间 3.331–4.519 秒内。车辆于 5.545 秒从后方通过，5.932 秒完全离开，首次保持在 7.514 秒，途中停稳零次。

### Security
18 条限时决策均未超期。未发现新增控制接口。

### Code Quality
八份报告均与同名日志及 JSON 逐字段复算一致。16 项相关离线测试通过，未启动 ROS。

### Code Consistency
源码摘要与当前工作树一致。八份日志的档位、预告、TCBS 和车辆模型均符合任务要求。

### Issues
1. **[critical]** `traffic_hold_test.cpp:60–126` 分别测选路和独立提交回调，未验证双通道选定旁路后只发布一次。八场景拓扑切换均为零，无法补足该证据。应将选中的旁路接至提交及发布，重复提交后断言只收到一条对应轨迹。
2. **[warning]** `collect_stops.py:92–93` 场景摘要未涵盖 rolling 等五份专用 YAML，建议补入 `scenarios` 组的摘要。

### Verdict
MUST_FIX_CRITICAL
reviewed-by: subagent

## Code Review 3.2 复评

### Spec Compliance
`SelectVerifiedDetour` 已将双通道选路、重定时、复核和提交串联。重复提交被拒绝，订阅端只收到一条 `/planning/time_plan`，通道和轨迹编号均匹配。

### Security
原 blocked 模型加载超时。独立复验已确认加载成功，21.690 秒到达，最小余量 0.760 米，零侵入，扫掠覆盖 100%。

### Code Quality
五包最新 XML 均无失败或错误。八份原始报告和 blocked 复验均与同名日志及 JSON 一致。

### Code Consistency
五份专用 YAML 的摘要均与工作树复算结果一致。

### Issues
初审两项已解决。双通道测试直接核验决策话题，样条发布另由闭环记录交叉核对，九次记录的样条、决策与配对数量均一致。

### Verdict
APPROVED
reviewed-by: subagent

## Code Review 3.3 六目标对照

### Spec Compliance
十份原始 JSON、场景与源码摘要均核对一致。独立复算停稳 32→18 次，减少 43.75%，爬行 17.005→8.872 秒，按时到达 2→5 次，计入超时的中位数 80→64.4 秒。累计停稳时长增加 5.69 秒。

### Security
候选组全程及到达后至少 12 秒无侵入，最小余量 0.1995 米。18 条受限动作均按时完成，3 次保持的发布与接收时间一致，分别提前 106、104、67 毫秒。

### Code Quality
只读执行比较器，退出码 0，输出与 `stops_comparison.json` 逐字节一致。注入 1 纳秒扫掠缺口、迟发 1 纳秒和两次超时均拒绝达标。

### Code Consistency
两组配置一致，十份实际日志各自独立。对照组的 3 次超时和 4 次侵入均保留。

### Issues
1. **[critical]** `compare_stops.py:58–62,79–87` 删除候选第 3 次最后一条保持期限记录或清空 `hold_events` 仍通过。应核对受限更新触发与动作记录、保持事件与次数及持续时间。
2. **[critical]** `compare_stops.py:109–110` 用候选第 3 次替换对照第 4 次，或删除日志名并复制同一次候选五份，均通过。应要求十份日志标识齐全且全局唯一。
3. **[warning]** `compare_stops.py:38–40` 将 `obstacle_coverage_s` 减少 0.5 秒，保留完整 `coverage_ns` 仍通过。应拒绝相互矛盾的覆盖记录。
4. **[warning]** `collect_stops.py:33–66` 未统一按观测区间截取日志。对照第 4 次结束于 2737.569 秒，仍计入 2738.310 秒的第 54 条轨迹及其状态转换。此次未改变 p95 和联合判定。

### Verdict
MUST_FIX_CRITICAL
reviewed-by: subagent

## Code Review 3.3 对照复评

### Spec Compliance
十份原始报告复算一致。停稳 32→18 次，爬行 17.005→8.872 秒，按时到达 2→5 次，中位数 80→64.4 秒。累计停稳增加 5.69 秒。

### Security
候选组全程及到达后至少 12 秒无侵入，最小余量 0.1995 米。18 条受限动作均按时完成，3 次保持的发布与接收时间一致，分别提前 106、104、67 毫秒。

### Code Quality
删除保持期限记录、清空保持事件、跨组复用、去除日志名后复制试次、覆盖时长矛盾和 1 纳秒缺口均返回 2。迟发 1 纳秒返回 1。原始输入返回 0，输出与保存的对照报告逐字节一致。

### Code Consistency
源码与配置摘要匹配。重新提取十份日志的诊断与报告一致。对照第 4 次已剔除结束后的轨迹和状态转换，区间内共 53 条轨迹。

### Issues
初审四项问题均已修复，复评范围内未发现遗留问题。

### Verdict
APPROVED
reviewed-by: subagent

## 初次收尾评审后的修复

[第六轮记录](../../../../docs/dpcbf/results/stops_iteration6.json)达到了数值门槛。[首次收尾评审](reviews/20261212-162641-closing.md)另外发现三项关键问题和一项时限偏差，均补回对应任务。保留该轮数据，新的完整验收单独统计。

- 1.1、1.2　无效半径、速度非有限和错误坐标系中断覆盖。坏里程计会排除其前后两段。拒绝到达后、保持中、停稳时的保护统计与全程矛盾的报告。测试日志 `logs/stops/invalid_snapshot_red.log` 先有两项失败，修复后 27 项通过。
- 2.7、2.8　`RecertificationRequiresLiveMapAndIdentity` 以有延时的目标横穿重现短段安全但目标已不可用。修复前 `traffic.recertify(plan)` 返回 true，证据见 `logs/stops/recheck_red.log`。修复后拒绝续行，原轨迹编号维持不变。四档普通失败重试从失败完成时起计，`BrakeAndWaitBeforeRetry` 覆盖含 40 ms 计算时长的样本及低档原逻辑。

## Code Review 3.3 最终数据

### Spec Compliance
停稳 32→20 次，减少 37.5%。爬行 17.005→8.861 秒，按时到达 2→5 次，中位数 80→64.055 秒。累计停稳增加 15.27 秒。

### Security
候选组全程覆盖，含到达后至少 12 秒，最小余量 0.2026 米，各分段均无侵入。11 次提交和 1 次保持均按时，保持发布与接收时间一致，提前 114 毫秒。

### Code Quality
无效障碍帧造成 0.3 秒缺口，非有限里程计使相邻两段失效，新鲜空列表仍有效。停稳、保持、到达后及覆盖时长与全程统计矛盾均返回 2。缺失保持或期限记录、复用日志及 1 纳秒缺口均返回 2，迟发 1 纳秒返回 1。

### Code Consistency
十份原始 JSON、日志诊断、配置与源码摘要均匹配，候选摘要为 `0e21963f`。比较器返回 0，输出与保存报告逐字节一致。

### Issues
本次对照复验未发现遗留问题。

### Verdict
APPROVED
reviewed-by: subagent

## 第七轮差速回归与复验

上一节评审的源码摘要为 `0e21963f`。该轮六目标对照达标，但[八场景中的差速回归](../../../../docs/dpcbf/results/stops_iteration7.json)在 60 秒内未到达，全程最小保护余量 −0.280 m，侵入 0.832 秒。总验收失败。

- 2.6　`logs/traffic_demo_4_60619.log` 放行第 4 条轨迹时修正余量为 +0.194。下一次规划时实测速度为 (0.487, 0.312) m/s，车头已偏约 0.57 rad，位置仍在 0.4 m 以内。补充 `DifferentialRestartNeedsControlReserve` 的偏离和回正断言，误差继续扩大且可安全等待时提前让行。
- 2.8　`TwistHoldProtectsImmediateAndBrakingPositions` 复现滑行后安全、原地停住受威胁的情况。四档差速用零速保持位置判断是否停入目标，并保留滑行检查。两个用例在 `logs/stops/v8_red.log` 失败，修复后均通过。
- 3.2　同配置首个差速复验 `logs/traffic_demo_4_42055.log` 在 28.055 秒到达，途中停稳 2 次，最小保护余量 +0.808 m。隔离复核确认日志中有三次让行后恢复。偏航与占位让行共用事件名，未验证有噪声条件下的启停次数。

## Code Review 3.3 第八轮

### Spec Compliance
停稳 32→22 次，减少 31.25%。爬行 17.005→9.131 秒，按时到达 2→5 次，计入超时的中位数 80→64.224 秒。累计停稳增加 7.18 秒。

### Security
十次扫掠覆盖均为 100%。候选组含到达后 12 秒全程无侵入，最小余量 0.2112 米。13 次限时提交与轨迹时间吻合，3 次限时保持的发布与接收时间一致，分别提前 109、106、110 毫秒。

### Code Quality
比较器返回 0，输出与保存报告逐字节一致。侵入或迟发返回 1，缺测、重复试次、缺失动作或分段安全统计矛盾返回 2。

### Code Consistency
十份原始 JSON、日志诊断、配置与源码摘要匹配。候选版本 `2e12c769` 共发布 184 条轨迹，41 次保持。

### Issues
本轮六目标对照未发现遗留问题。

### Verdict
APPROVED
reviewed-by: subagent

## 完成核对

> - [x] 6.1　重新核对构建、五包测试、评测脚本和 OpenSpec，命令及结果如下。
> - [x] 6.1　验证覆盖了决策逻辑、ROS 话题往返、车辆运动和原始数据一致性。没有界面改动。实车、硬实时保证、任意密度和任意速度的交通环境未验证，本次仅有本机仿真。
> - [x] 6.2　逐分系统闭环检验见下表及[实施记录](../../../../docs/dpcbf/IMPLEMENTATION.md)。
> - [x] 6.3　[隔离收尾评审](reviews/20261212-170136-closing.md)，复评 APPROVED，未遗留 critical 或 warning。
> - [x] 6.3　原文含独立 Verdict 和 `reviewed-by: subagent`，已复核。
> - [x] 6.4　tier-medium 关键链[审计报告](../../../.td-state/audits/20261212-151930-current-change.md)覆盖 1.1 至 3.3，已记录已知限制和处置。
> - [x] 三条需求、16 个场景和 14 项任务全部对应，55 对映射双向一致。16 个具名用例均从通过的 XML 和 Python 输出核实。

```bash
./build_tgh.sh
# Built target fast_planner_node
source /opt/ros/noetic/setup.bash
source devel/setup.bash
catkin_make run_tests_plan_manage run_tests_dpcbf run_tests_car_mpc run_tests_path_searching run_tests_bspline_opt -j3 -l5
catkin_test_results build/test_results
# Summary: 223 tests, 0 errors, 0 failures, 0 skipped
python3 -m unittest discover -s docs/dpcbf -p 'test_ros_experiment.py'
# Ran 27 tests ... OK
python3 docs/dpcbf/compare_stops.py docs/dpcbf/results/stops_{before,after}.json
# ok=true, 7/7 checks, exit 0
bash -n docs/dpcbf/run_ros.sh
git diff --check
openspec validate reduce-avoidable-stops --type change --strict --json
# valid=true, issues=[]
```

| 交付物与失败风险 | 验证方式和观察 | 结论 |
|---|---|---|
| 评测漏计或重复，缺失观测 | 27 项 Python 测试、两组十份日志逐条复算。篡改记录、1 纳秒缺口及超期均会拒绝通过 | 通过 |
| 规划选错时序、重复提交或超期 | Passage、TrafficHold、路径选择测试，15 组延迟注入。双通道 ROS 订阅只收到一次对应决策。专项闭环没有实际发生拓扑切换，未用它证明换路 | 通过 |
| 轨迹跟踪与时序错配 | 八场景与五次回放中，332 条已发布样条与规划决策数逐次相等，331 条可配对未来实测端点。车辆在固定横穿者身后驶过 | 通过 |
| DPCBF 过滤后偏离或侵入 | 56,493 条状态与实测运动交叉检查。两种底盘、关闭预告与 TCBS 均通过，13 次运行零侵入 | 通过 |
| 仿真、等待及到达后保护 | 16,989 帧障碍物，13 次覆盖无缺口，按各场景配置观察到期。36 条受限决策没有迟发。Gazebo 加载超时及关闭异常见实施记录 | 行驶区间通过，进程退出异常仍在 |

保留六目标对照、专项场景和等待期间的安全检查，最终构建为 `2e12c769`。途中停稳次数减少 31.25%，累计停稳增加 7.18 秒。到达后的移动避让仍会产生保持和释放。[另外两次差速复测](../../../../docs/dpcbf/results/stops_twist_rechecks.json)均到达且无侵入，单独保存。主组和补测各有一条预测末端未配对，实测扫掠均无缺口。数据仅证明本组仿真表现。
