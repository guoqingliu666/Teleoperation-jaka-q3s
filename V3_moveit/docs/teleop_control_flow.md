# 遥操作代码阅读与维护说明

本说明对应 `/home/gq/projects_lgq/V3_moveit`。它帮助接手者找到代码入口、理解控制和显示的区别。软件测试、仿真测试与实机验收各自独立；文中说明的代码行为不代表已经完成现场验收。

## 先记住四件事

1. 右手侧边 **Grip** 控制机械臂离合：松开时停止跟随，重新握住时以当前 TCP 为新起点。右手食指 **Trigger** 控制灵巧手开合，两者不是同一个按钮。
2. 手柄请求、允许执行的目标、实测 TCP 是三个不同的量。保护介入时它们可能分开，不能把黄色请求球强行写回控制器来让画面重合。
3. 桌面和 Quest 都是输入/显示入口。机械臂由 ROS 控制链生成关节动作，灵巧手由独立的抓握通道处理，显示模块没有运动权限。
4. 仿真与实机尽量共用输入策略、模型和控制算法。仿真不包含真实负载、柜端滤波、网络波动、手指接触与摩擦；通过仿真不等于通过实机。

## 从哪里启动

`START_OPERATOR.sh` 启动桌面工作台。`tools/operator_panel.py` 负责用户操作和会话入口，`tools/operator_session.py` 负责会话生命周期、启动参数、子进程与会话记录。它不直接调用厂家 SDK。

机械臂最终由 `src/v3_moveit/launch/bringup.launch.py` 组装：加载模型、选定 TCP、速度配置、控制后端、Supervisor、MoveIt 和手柄桥接器。修改模式选择或后端参数应在会话/launch 层进行，不要在显示页面暗中切换硬件。

日常仿真入口使用严格的 `GuardedGenericSystem`，在 fake 模式下检查最终写入指令。launch 仍保留普通 `GenericSystem` 供明确的诊断用途。硬件后端为 `JakaSystem`，需要显式选择 hardware 并通过项目已有准入检查。fake 的反馈滞后参数只用于仿真测试，不能带入硬件模式。

## 机械臂输入如何变成动作

```text
Quest 浏览器读取右手柄
  quest/index.html
        ↓ HTTPS / WebSocket
  quest/server.py → UDP 5006
        ↓
  quest_bridge.py + input.py
        ├─ hand_requested_target：唯一原始映射，供显示与规划前置检查
        └─ hand_target：独立限幅的执行参考
                    ↓
              planning_supervisor.py → supervisor.py
                    ↓ pose_target
              fixed_servo_node.cpp
                    ↓ 连续的关节位置/速度/加速度轨迹
              SmoothTrajectoryController
                    ↓ 最终写入检查
              GuardedGenericSystem / JakaSystem
                    ↓
              仿真反馈 / 实测反馈
```

`src/v3_moveit/v3_moveit/input.py` 只负责输入资格与相对映射：序号、发送时间、追踪有效性、跳变、松握和软件停止。这里没有逆解和 SDK。`quest_bridge.py` 负责 ROS/UDP 接线和读取新鲜 TCP，不能用过期 TCP 建立新的握持参考点。

`supervisor.py` 管理 BOOT、IDLE、FOLLOW、BRAKING 等状态及租约，`planning_supervisor.py` 在同一命令拥有者中实施规划准入、原始目标快照和失效检查。所有公开入口都经过这层检查。已经锁存的故障不会因为收到一个新的手柄目标就自动清除。

自动规划和规划请求接口默认关闭。显式启用的阶段 3 仅限基准 100 mm/s 配置的 fake 实验，先主动制动并暂停 Servo。Supervisor 只在这条正常交接路径上报告 `planning_handoff`，桥接器据此保留已有握持的目标和松手/变更监测；不能在规划中开始新握持。取消、故障、断流或缺少新鲜反馈仍会失效。旧兼容字段 `discard_input_due_to_constraint` 区分真实约束与主动停车；桥接器现在仅据此限幅执行参考，原始请求与锚点始终保留。这样避免“进入 BRAKING 就被误判为松手，自动规划永远无法执行”的回归。

恢复结束还需一次回执：Servo 报告带产生时间的 ready，桥接器收到后原样回传，Supervisor 只在确认这条消息产生于恢复服务完成之后才退出 RESUMING。不能只看恢复服务成功，也不能把排队旧消息的接收时间当成新的就绪时间。

`fixed_servo_node.cpp` 的默认 legacy 分支保留 KDL、MoveIt Servo 和原生 Ruckig。2026-11-25 新增显式 fake 的 `partitioned` / `partitioned_tr` 分支：在 `task_command()` 用有效任务雅可比产生 dq，再使用 Servo JOINT_JOG 的碰撞/关节限制；此分支不再由 KDL 重新覆盖逆解。后续 Ruckig、指令队列、场景和最终 Guard 继续共用。原始目标只读按时间戳配对，新的 task gate 检查位置/保留旋转可控性及相对原始目标的绝对姿态容差。详见 [方法、启动与回退](partitioned_singularity.md)。本轮 ROS 闭环验证尚被环境阻塞。

阅读顺序是：

```text
on_state()
  → next_interval()
      → update_following_risk()   已有指令及停车余量
      → tracking_pose_command()  TCP 误差对应的本周期请求
      → smooth_candidate()       Ruckig 平滑后的候选关节段
  → validate_interval_and_stop() 完整停车范围与场景检查
  → publish_window()             发布已检查的固定时间序列
```

这里的 `q/v/a` 分别是关节角、角速度、角加速度。`tail_` 是已经排队指令的末端，`measured_q_` 是实测位置。新动作必须从队尾连续接上，不能用实测角度覆盖队尾来“消除误差”。控制周期为 8 ms，显式队列为 32 ms；32 ms 不是机械臂实际停距保证。

`following_governor.hpp` 提前考虑实测误差、误差增长和停车余量。1.5°、4°是预测范围的调节阈值，不能显示成当前实测误差；最终 5°保护独立保留。`joint_limit_governor.hpp` 在原有关节软余量前减速，允许已经接近边界的关节向内退出。`singularity_guard.hpp` 在 legacy 中检查完整雅可比方向与停车范围；新分区模式使用 `partitioned_task.hpp` 对所保留任务及最终段/完整停车包络检查，完整条件数保留为诊断。它们都不应通过调大阈值来掩盖未定位的停机或缓慢问题。

## 黄色请求球为什么不一定与 TCP 重合

`TargetStreams` 只有一个权威 `Clutch`，负责原始相对映射。`ExecutionReference` 没有锚点，只负责执行资格与参考限幅。

| 数据 | 含义 | 写入者与用途 |
|---|---|---|
| `/v3/hand_requested_target` | 当前握持起点映射出的完整位置和朝向 | 仅原始 Clutch 写入，供显示 |
| `/v3/target_snapshot` | 原始目标、执行参考、身份、时效、稳定性和同次新鲜 TCP | 桥接器写入，供诊断和规划前置检查 |
| `/v3/hand_target` | 约束下允许跟随的执行参考 | TargetStreams 派生，经 Supervisor 进入 Servo |
| `/joint_states` 与 TF 的 `tcp` | 当前反馈计算的实际 TCP | 控制后端与 robot_state_publisher |

奇异、关节限位或跟随误差保护介入时，执行参考仍可限制在新鲜 TCP 附近的 5 mm / 1°。完整请求、原始位置和朝向锚点不被回写。限制解除后，在有效会话内继续使用最新请求；没有积存历史目标，也不绕过 Servo 的速度、加速度、jerk、停车包络和最终 Guard。

故障或反馈失鲜会撤销执行资格。已建立的原始映射仍可供显示，恢复反馈不会使其自动获得运动权限。松 Grip、输入过期、追踪丢失、软件停止或中继换代都会使旧请求失效；需要重新释放并握持。合法 Grip 起始可用新鲜 TCP 建立新锚点，执行限制不能伪装成重新对齐。

快照分别记录 `session_id`、`grip_generation`、`mapping_generation`、`input_sequence`、`target_version`、源时间、本机原始接收时间和 `base_link` 坐标系。内容版本使用固定内容锚点和 2 mm / 0.01745 rad 容差，忽略心跳、小幅抖动和四元数正负号；原始目标仍逐帧完整更新，缓慢累计变化越过容差会增加内容代次。稳定性使用原始位姿的锚点，沿用 250 ms、2 mm、0.01745 rad；缓慢累计移动超过容差会重新计时，断流不能成为稳定证据。

显示快照由 `tools/operator_audio.py` 的两份 `TargetHistory` 生成，保存在 `.cache/operator/target_state.json`。`tools/operator_target.py` 统一检查会话、时效和两个目标的时间配对。桌面原生场景使用 `tools/operator_scene/target_markers.hpp` / `target_overlay.hpp`；Quest 使用 `tools/operator_xr/state.py` 和 `workbench.js`。读数、目标球和轨迹必须遵守同样的过期规则。

## 阶段 0 的诊断和证据边界

`decision_diagnostics.hpp` 和 `fixed_servo_node.cpp` 在实际决策位置复制固定大小的数据到有界环，独立线程序列化和发布 `/v3/decision_diagnostics`。控制线程不查询服务或落盘。`decision_recorder.py` 使用独立进程和有界队列记录两个轮转 JSONL 段；丢帧、覆盖和观察间隙会报告，writer 的 `complete` 只说明该落盘队列是否完整，不证明从会话启动起捕获了每个控制周期。

跟随分数先生成小步，再由上游 Servo 处理；跟随与关节调节取较小值，Ruckig 按向量动态约束生成候选，停车/场景检查可以覆盖候选并触发制动或拒绝。诊断保存各阶段已有量和 gate 结果，不把非标量约束硬凑成一个缩放因子。系统公开 API 没有这些诊断，所以本工程隔离编译了官方 MoveIt Servo 2.12.4 的对应源码，见 `vendor/observed_servo/UPSTREAM.json`，保留许可且不覆盖系统安装。在实际使用处记录碰撞、奇异和关节速度缩放；碰撞线程记录查询距离和最近对象或代表接触对，附独立序号和时间。异步碰撞查询与控制周期不能视为原子配对，没有查询结果或未评估的因子仍为 null。状态 4 本身仍不能说明碰撞对或缩放值。

三类误差：原始请求与同次新鲜 TCP 的差为操作者目标误差；执行参考与同一 TCP 的差为执行参考误差，均在 base_link，单位 m/rad。关节跟随误差是已发送 q 与实测 q 的差，单位 rad；预测停车包络误差另列。无进展记录仅用于诊断：实际 TCP 在 1 秒内变化不足 0.5 mm / 0.5°且原始误差超过 2 mm / 1°，该实验判据不控制机器人，缺测会重置观察。

## 阶段 2 的场景与规划接口

`scene_loader.py` 通过 MoveGroup 的 `/get_planning_scene` 读回展开几何、形状位姿、world/attached 归属、touch links、固定变换、ACM、padding/scale 和 Octomap。`scene_audit.py` 比较实际读回，1e-6 m/rad 容差只用于数值往返，不能当作实物标定精度。Mesh 的 URI、缩放和资源哈希在来源记录中，实际比较顶点和三角形；消息没有保留 URI，报告不会声称从消息读到了它。

`/v3/scene_ready` 表示当前配置所要求场景的一致性，`/v3/scene_audit` 另列完整性与时效。默认 `s5_only` 只有 `cabinet_floor_proxy`；实验台和第二台臂缺可信表达，工具、手指活动包络和现场标定仍未核实，见 `config/scene_coverage.json`。`workcell` 的 429 个对象也不能单凭数量证明完整。RobotModel 的几何来源通过规划节点 URDF/SRDF 参数和资源哈希核对；GetPlanningScene 不序列化机器人连杆的展开几何，该限制单列。没有重复添加机器人或 attached object。

`physical_workcell` 是默认准入范围，完整性不足时禁止规划。用户确认的 `declared_simulation` 只用于 fake：它定义一个仅含配置 world 对象、URDF 机器人和固定工具几何的合成实验，不含未建模的台面、第二臂或活动手指。报告保留 `physical_scene_qualified=false`；hardware 拒绝该范围，阶段 3 接口也在 hardware 中强制禁用。

`planning_contract.py` 保存目标和实际反馈契约；`planning_readiness.py` 是只读观察者，`/v3/planning_preview` 返回 NOT_READY 或 PREVIEW，均不发动作。实际请求、启用与取消服务由 `planning_supervisor.py` 独占。启用接口不自动发起规划；显式 `/v3/planning_request` 或另行开启的 `auto_replan` 才能请求交接。详见 [阶段 3 使用说明](stage3_fake_planning.md)。

阶段 3 顺序为：有效、新鲜、稳定的原始目标 → 受控停车 → 实测与命令连续停稳 → 同步场景/实际起点/命令起点快照 → RRTConnect → 最终轨迹校验 → 关节 action 独占执行。实际停稳仍要求 .002 rad/s、80 ms，并拒绝假零速度下的位置漂移；命令起点保持连续，不用实测角度覆盖。

0.3 s 是搜索预算。快照到结果提交最长 3 s，包含 2 s 重定时/停止校验预算和传输余量。会话、Grip、映射、内容版本、取消代次、场景审计修订和 monitored scene 修订在结果提交前重新检查，起点变化超过 .01 rad 拒绝。执行期间继续检查身份、输入、场景和反馈，不把预期轨迹移动当作起点漂移。新目标不会排队追补；失效或显式取消调用控制器的连续停车，确认停车后再通过新鲜 ready 回执恢复 Servo。

规划使用独立进程中的 KDL/OMPL；Servo 的 KDL 5 ms 和 6 ms 总生成/校验预算保持不变。TRAC-IK 与 10 ms 仍未启用。Ruckig 对每条关节直线段计算一个进度变量，按各轴限值折算进度速度、加速度、jerk，防止多轴 Phase 退化改变几何路径。保留的拐点以零 v/a 连接。原生响应适配器检查每个指令点的停止包络和离散场景状态；Supervisor 另核对最终消息、完整 8 ms 网格、端点静止和动态界限。关节轨迹不转回末端目标求 IK。

`curve_knots.hpp` 在保持全部 8 ms 指令点的前提下调整过近的内部节点，最小间隔 20 us，并在新时刻重新计算 q/v/a。它修复 JTC 双精度系数在纳秒级区间上的消减误差；合并附近是经过回归检查的近似，不是所有时刻的解析精度证明。场景和停止检查仍是离散模型检查，不是连续碰撞检测或物理停止证明。

退出时，`move_group_lifecycle.cpp` 保持 ROS context 有效直到监控线程退出，并将插件 loader 保留到节点回调组销毁之后。控制器先结束统计发布线程，Python 输入/观察节点先结束当前回调，再销毁 context。正常运行期的碰撞保护、控制时序和统计不变。

## 灵巧手走独立通道

HTTPS 中继向 UDP 5008 发送手指输入副本。这个端口由面板的抓握模块消费，不与机械臂的 5006 争抢。右 Trigger 的输入检查在 `tools/grasp_profiles.py` 的 `TriggerInput` 中；抓握方案、开合端点和动作时间轴也从这里读取。

中继连接标识用于区分刷新网页前后的新输入源：新连接可以重新从零计数，但旧连接的滞留包不能混入新连接。首次启动、失鲜、停止或更换连接后，仍需要先松开 Trigger 再接管。只把序号直接清零、忽略重放检查会引入另一类错误。

机械臂 5006 同样接收服务端连接标识和原始接收时间。`Clutch` 只信任来自本机 loopback 的换代信息；同一连接内仍锁定 UDP 来源、递增序号和网页时钟。新连接清除旧锚点、序号和时钟基准，但不能继承松握许可。刷新后先释放 Grip，再等控制器就绪后重新握持；旧连接、重放、积压、未来时间及缺失连接信息不能恢复控制。中继在等待 WebSocket 握手前就占用唯一输入席位，结束时只释放自己的席位，避免并发网页接入互相覆盖。

`tools/operator_grasp.py` 是 UI、UDP 和抓握会话的接线层。`tools/operator_sim_hand.py` 专门计算 fake 会话的手指位置：复用当前方案的时间轴和开合速度，把六轴当量转换成显示关节。其输出 `.cache/operator/sim_hand_state.json` 明确标为 simulation，只能在同一个 fake 会话显示。

真实抓握由 `tools/operator_grasp.py` 的 `GraspConnection` 对接本工程的 DH116 原生服务；归零、使能、位置反馈、力限制和停止由该硬件路径处理。不能把仿真手指姿态当作实物位置、触觉、电流或归零反馈。手指编辑器预览与遥操作主场景是不同用途：主场景不应要求用户切到抓握编辑页才响应 Trigger。

## 模型和 TCP 的显示一致性

`v3_moveit/tool_config.py` 按选定工具配置生成控制模型，`tools/operator_model.py` 生成带活动手指的显示模型。桌面场景和 Quest 显示都应跟随当前选定 TCP。

Quest 服务长期运行，所以只刷新状态数据不够。`tools/operator_xr/server.py` 监测显示 URDF 的版本，在 `/xr/state` 带上模型摘要；`workbench.js` 发现变化后完整加载新模型再替换，并释放旧几何资源。版本不一致期间隐藏旧模型，避免出现“目标坐标正确、TCP 画在旧位置”的错觉。这里只更新显示，不能重启或改写输入控制链。

## 本轮已经查明的缓慢与分离现象

现场记录为 `artifacts/operator_sessions/20261124T074351_485930Z/`，fake 模式，设置上限 1500 mm/s。记录约 223 秒、512 条状态，没有记录到控制器故障；最大实测关节跟随误差约 0.123°。这不是逐个 8 ms 的完整轨迹，不能用它证明所有瞬时行为。

以下为阶段 0～2 修改前的历史采样。用该次启动的实际 URDF/SRDF 对有目标的 464 个采样做离线 FK/FCL 检查，证据在 `artifacts/teleop_audit_20261124/tcp/`：

- 请求目标与执行目标的距离中位数约 162 mm，最大约 265 mm。日志中的奇异/关节限制会触发控制离合舍弃行程；两种目标长期分离有明确代码原因。
- 执行目标与采样实测 TCP 的距离最小约 0.222 mm、中位数约 10.0 mm。运动过程中两个消息的采样时刻不完全相同，这些是快照比较，不是最终到点精度验收。
- 大量 Servo 状态 4 只是 Link_01 与场景地板处于约 50 mm 减速阈值边缘，浮点差异让状态进入“接近碰撞”；不能仅凭状态码次数就断言严重减速。
- 另有采样中 Link_06 距地板约 12.67 mm，确实处于明显碰撞接近减速区。原有奇异限制、预测停车余量也会降低速度。滑块设置的是上限，不承诺始终达到该速度。

此前遥操作审计针对控制文件做职责拆分和中文注释，未降低碰撞、奇异、关节限位、跟随误差和时效保护。该历史版本通过完整 ROS 仿真和严格 fake 的 50 mm 跟随/保持检查：1500 mm/s 上限、1 秒输入斜坡、保持 5 秒后残差约 0.187 mm，最终 Guard 无拒绝。结果见 `artifacts/teleop_audit_20261124/validation.json`；当时 MoveGroup 退出清理崩溃仍未解决。桌面/Quest 真实手柄体验、硬件负载与柜端延迟仍须分别验收。

## 遇到问题应改在哪里

| 问题 | 优先检查的位置 |
|---|---|
| Grip/Trigger 按键值或发送频率错误 | `quest/index.html` |
| 网页重连、UDP 分流、来源切换 | `quest/server.py`、`TriggerInput` |
| 重新握持跳变、过期输入还生效 | `input.py`、`quest_bridge.py` |
| 模式不一致、后台进程残留、错用仿真后端 | `operator_session.py`、`bringup.launch.py` |
| 关节轨迹不连续、到点慢、停车问题 | `fixed_servo_node.cpp` 及对应调节器；先读诊断记录 |
| 仿真手不动、预览页依赖、开合速度不一致 | `operator_grasp.py`、`operator_sim_hand.py`、`grasp_profiles.py` |
| TCP/球显示错位、旧模型、目标不消失 | `operator_target.py`、原生 overlay、`operator_xr`；不要先改控制目标 |
| 真机通讯、反馈、最终写入拒绝 | `JakaSystem`、Guard、厂家 SDK 适配及会话原始日志 |

修改模型、SDK、协议或控制代码后运行 `python3 -B tools/verify_offline.py`。本轮使用完整 `bash tools/verify_ros.sh`，分别验证默认纯 Servo 和显式启用的 fake 规划；`--servo-only` 仍可单独回归跟随。历史规划报告不自动继承到当前源码。控制节点改动还要重新构建安装，避免只测试新源码却运行旧二进制。正常可达目标可用 `tools/tracking_response_test.py` 做严格 fake 的 50 mm 跟随/保持/松手检查。实际结果以本轮日志为准，权限阻断、未执行和未通过必须分别记录。

显示与输入模块有单独的回归入口，修改这些模块时也应运行：

```bash
QT_QPA_PLATFORM=offscreen PYTHONPATH=tools python3 -B -m unittest operator_target_tests operator_xr_tests.DisplayState operator_xr_tests.Model operator_tests operator_quest_tests
QT_QPA_PLATFORM=offscreen PYTHONPATH=tools python3 -B -m unittest grasp_profiles_tests operator_sim_hand_tests operator_grasp_tests operator_xr_tests.Relay
python3 -B tools/operator_xr/browser_check.py --output artifacts/teleop_browser_check
```

第二、三条使用随机本机网络端口，不连接硬件；普通沙箱禁止 UDP 时，需要在允许本机网络的环境中运行。浏览器检查使用合成 WebXR，可以核对渲染、模型刷新和输入分流，不能替代实体头显操作。

日常严格仿真的审计环只保留最近 30000 次写入和首个拒绝。记录被覆盖后仍执行 Guard，但报告会标记 `audit_complete=false`；排障时可查看最近动作，验收时不能把它当成完整运行记录。
