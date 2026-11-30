# 阶段 3：停稳后规划与关节执行

本功能目前只用于明确选择的 fake 实验，基准速度配置为 100 mm/s。用户已确认先完成此范围的仿真验收；实机场景继续禁用规划。默认 `planning_interface_enabled=false`、`auto_replan=false`，日常 Servo 跟随不自动进入新模式。

2026-11-25 的 `partitioned` / `partitioned_tr` 只改变 Servo 拥有控制权时的局部候选生成；已经验证并执行的关节轨迹不被修改。局部失败通过诊断报告需要构型调整/规划，不自动调用请求服务。既有取消、停稳、重新验证和独占执行流程保持。`tools/stage3_ros_test.py --singularity-method partitioned_tr` 已预留新模式交接验证入口，但本轮 ROS 网络权限阻塞，尚未通过该组合的集成验收；旧版通过记录不能覆盖新组合。见 [最新交接](../outputs/handoffs/2026-11-25_partitioned_singularity.md)。

## 场景范围

默认 `planning_scene_scope=physical_workcell`。当前场景缺少实验台标定、第二台机械臂完整姿态与静止状态、灵巧手活动碰撞包络等证据，因此 `physical_scene_qualified=false`。

`declared_simulation` 定义的是一个合成实验：只有配置的 world 对象、URDF 机器人与固定工具几何参与检查。默认 `s5_only` 的 world 对象仅为 `cabinet_floor_proxy`，不代表现场完整环境。该范围需要配置读回、模型参数、ACM、位姿与归属检查通过，没有未知附着体、额外 world 对象或 Octomap。hardware 模式拒绝这一范围，也拒绝启用阶段 3；即使修改服务开关，也不会放行硬件规划。

场景审计保留两种版本：展开几何等内容的 `revision`，以及与 Supervisor 的 monitored PlanningScene 比较的 `environment_signature`。读回滞后、过期、同 ID 几何变更或版本不一致均不能作为规划起点。

## 控制流程

```text
原始目标有效、新鲜、稳定；场景合格且同步
  → 接受请求，Supervisor 主动制动
  → 实际反馈和已发送命令分别连续停稳
  → 固定目标身份、实际 q/v、命令起点、场景修订和取消代次
  → 暂停 Servo，取得回执后复核快照仍有效
  → 独立 MoveGroup / KDL / OMPL RRTConnect
  → 原生 Ruckig 保形重定时、离散场景与停车包络检查
  → Supervisor 检查最终关节消息和完整 8 ms 网格
  → FollowJointTrajectory 独占执行
  → 终点/取消停车确认，恢复 Servo 并等待新的 ready 回执
```

规划使用 `/v3/target_snapshot` 的完整原始目标，不使用受限的 `/v3/hand_target` 代替它。后者只供正常 Servo 跟随。心跳不使目标版本变化；超过既定 2 mm / 0.01745 rad 内容容差的累计移动会使旧请求失效。

实际停稳使用 .002 rad/s、80 ms，并检查位置漂移；已发送命令还必须以零 v/a 连续保持 80 ms。规划起始关节采用稳定命令值，实际反馈独立记录并检查偏差。不能用实测角度覆盖队尾来掩盖不连续。

搜索预算为 0.3 s，重定时和停车校验预算为 2 s；快照到结果提交最长 3 s。最终消息最多 20000 点、30 s，起终点零 v/a，每个 8 ms 指令时刻都有显式样本。执行期持续检查输入、身份与场景，预期轨迹位移不会被误判成起点变化。

目标变化、松 Grip、输入过期、显式取消和模式关闭会撤销请求。迟到的规划结果不能发动作，迟到的 action 接受回执会立即取消。控制器使用与规划检查相同的 Ruckig 停车实现；完成回执只说明终端命令已发出，恢复还要等待实际停稳及新的 Servo ready。取消后按输入状态提示释放并重新握持，不能沿用已撤销的执行资格。

## 接口

| 接口 | 类型 | 行为 |
|---|---|---|
| `/v3/planning_interface_enabled` | `std_srvs/srv/SetBool` | 启用/关闭请求入口；启用本身不发动作，关闭会撤销当前请求 |
| `/v3/planning_request` | `std_srvs/srv/Trigger` | 在准入通过时接受停车规划请求，返回 request_id；ACCEPTED 不等于轨迹完成 |
| `/v3/planning_cancel` | `std_srvs/srv/Trigger` | 增加取消代次并请求连续停车；回执区分取消请求和实际停稳 |
| `/v3/planning_preview` | `std_srvs/srv/Trigger` | 只读 NOT_READY/PREVIEW；不提交运动，success 始终 false |
| `/v3/planning_status` | JSON `std_msgs/msg/String` | 请求状态、拒绝原因、快照、取消代次及当前控制拥有者 |
| `/v3/planning_readiness` | JSON `std_msgs/msg/String` | 独立报告目标、反馈、稳定性、停稳、场景与时效条件 |

开启 `auto_replan` 后，只有真实 Servo 碰撞状态、原始目标稳定和全部准入满足，才主动请求同一停车规划流程。它不是持续局部避障，也不会在条件不满足时修改碰撞阈值。

## 验证入口

在本工程目录加载 Jazzy 和本工程 install 后运行。下列集成测试自行选择 fake、独立 ROS 域、随机 loopback UDP 端口和严格最终 Guard，不连接机器人：

```bash
cd /home/gq/projects_lgq/V3_moveit
bash artifacts/stages_0_2_20261124/clean_ros.sh python3 -B tools/stage3_ros_test.py --output artifacts/stage3_manual_review
bash artifacts/stages_0_2_20261124/clean_ros.sh bash tools/verify_ros.sh
```

第一条输出目录必须尚不存在，以保留旧证据。它检查完整到达、原始目标变更取消、显式取消、恢复、单一轨迹发布者和最终 Guard。第二条还覆盖默认 Servo、实际碰撞触发的自动规划、原生动力学、停止包络、激活连续性和 SDK 替身检查。

50 mm 跟随回归仍使用 `tools/tracking_response_test.py`。各次测试报告记录源码摘要、仿真范围、最终写入和退出清理，失败日志保留。最新汇总在 `artifacts/stages_0_3_20261124/validation.json`；旧报告不能替代修改后的验证。

## 实现和证据边界

- `planning_supervisor.py` 是规划准入层，`supervisor.py` 复用命令仲裁、暂停和动作恢复。所有公开入口都经过新准入层，Supervisor 仍是唯一 Servo 轨迹出口。
- `planning_contract.py` / `planning_validation.py` 保存快照、拒绝旧结果并校验最终消息；`scene_loader.py` / `scene_audit.py` 核对实际 MoveGroup 场景。
- `path_retime.hpp` 用一维 Ruckig 进度沿每条原关节直线段运动，各关节动态限值共同限制进度速度；保留拐点停车，避免多轴 Phase 退化改变几何路径。
- `curve_knots.hpp` 保留全部 8 ms 指令点，把过近的内部边界调整到至少 20 us，再在新时间采样。回归比较原生 JTC 的网格内插值；不声称已证明任意曲线所有时刻的解析误差上界。
- Servo 诊断来自本工程隔离编译的官方 MoveIt 2.12.4 对应源码。因子在实际决策位置采集；碰撞查询带独立时间和序号，不能与异步控制周期强行视为同一原子快照。
- 场景与停车检查是离散模型检查，最终 Guard 是实际指令检查；两者均不能替代真实负载、柜端插值、延迟、物理停距、接触和活动手指验收。

上游来源：[MoveIt Servo 2.12.4](https://github.com/moveit/moveit2/tree/2.12.4/moveit_ros/moveit_servo)、[MoveGroup 2.12.4 入口](https://github.com/moveit/moveit2/blob/2.12.4/moveit_ros/move_group/src/move_group.cpp)。原始文件哈希及许可保存在工程中；系统 ROS 安装没有被覆盖。
