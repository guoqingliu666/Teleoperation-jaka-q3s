# 分区任务奇异处理：实现、使用与证据边界

2026-11-25。范围：S5、当前工具与 TCP、fake；不连接实机。默认保留 legacy，新的 partitioned / partitioned_tr 是显式仿真实验。最新既有交接为 `outputs/handoffs/2026-11-24_stages_0_3.md`。

## 论文与适配

全文依据：Carignan & Marani (2025), [A Partitioned Operational Space Approach for Singularity Handling in Six-Axis Manipulators](https://www.mdpi.com/2218-6581/14/5/60)，DOI 10.3390/robotics14050060。已阅读正文 1–5 节及附录 A–D。

| 论文机制 | S5 适配/工程扩展 | 代码位置 | 验证方法 |
|---|---|---|---|
| 式 4、20–30：位置、两维旋转、一维旋转递归优先级 | 以实际 TCP 的 base_link 几何雅可比为输入。S5 腕部不共点；从 Jω ker(Jp) 的最小左奇异方向构造第三任务，不能复制 MH250 frame 4 | `partitioned_task.hpp` | 实际 URDF 有限差分雅可比；位置/二级任务残差与投影正交性 |
| 式 45、48，A22：前两级任务重构 | 当前模型数值中心差分；包含有效子空间随 q 的变化。S04 三滤波，零梯度不除零。k2 使用有单位的有界恢复步长 | 同上 | B/C 消融、向内/向外、零梯度、边界反向 |
| 式 51，A23：第三级平滑退出 | 根据有效第三任务裕度退出；弱轴符号对齐、保留平面平行输运；谱隙不足时拒绝选择单一轴 | 同上 | q5=0/π 两侧、符号翻转、复合退化 |
| CRL/JVNL，3.3 节 | 继续使用既有已接受队尾、Ruckig、跟随/限位调节、完整停车包络及最终 Guard | `fixed_servo_node.cpp` | 原生模型/场景/Ruckig/Guard 验证，另做 ROS 集成 |
| 论文没有给出操作者绝对姿态容差契约 | 对原始目标、执行参考、实测及候选/停车姿态直接计算 SO(3) 误差；恢复限速；无姿态积分器 | `fixed_servo_node.cpp`、`partitioned_task.hpp` | 累计误差、耗尽、目标变化、松握与失效 |
| 论文没有规划所有权机制 | 复用 Supervisor 停稳→暂停→规划→验证→独占执行→恢复；局部失败只报告需要规划，不自动请求 | 既有 Supervisor 接口 | 单一出口及取消/恢复集成 |

单位：q 为 rad，位置为 m，旋转为 rad，所有任务向量均为 base_link 表达、参考点为配置后的 tcp。完整条件数同时记录旧混合单位值和 `[Jp/0.5m; Jω]` 的尺度化值；准入使用分区奇异值，不沿用旧完整条件数门限。SO(3) 误差为 Log(R目标 R当前ᵀ)。六轴完整任务通常无连续零空间；保留五维任务后才有一维运动自由度。

模型核对：URDF 的 J2/J3/J4 轴近似平行；这不单独构成奇异。参考姿态将 q5 置 0 或 π 时，位置雅可比保持秩 3、有效旋转秩降到 2。J4/J6 平行时轴线距离约 0.11394 m，不能使用球腕共点假设。肩/肘和复合退化通过位置及保留任务谱分别报告，另加保守几何准入边界，不能从轴角单独证明可控性。

使用 URDF 六个 revolute joint 的 origin、axis、零位和当前工具固定链，没有修改模型零位。`base_link` 相对 world 不是单位变换。`partitioned_model.hpp` 显式取 base_link 下 TCP 和轴线；MoveIt group 雅可比经 FK 有限差分核对。独立 Python URDF 审计保存每组 q 的六根轴、轴上点、TCP 矩阵和雅可比误差，见 `artifacts/partitioned_20261125/model_audit.json`。当前默认 TCP 配置为 `[0,0,200,0,0,0]` mm/rad，对应保留已校准安装链的 URDF；不把 nominal 200 mm 再叠加到原有工具末端。模型/TCP 哈希见 `verified_source_binding.json`。本轮原生实验只验证这个 TCP；其他 TCP 需要重新运行模型与场景验证。

## S5 的分区推导

记实际 TCP 雅可比为 `[Jp; Jω]`，位置零空间的正交基为 Zp，Np=Zp Zpᵀ。从 `Jω Np` 的最小左奇异向量取得单位弱轴 w，E 的两列张成与 w 正交的旋转平面。它是**保持 TCP 位置后**剩余旋转能力的分区，不是完整六维雅可比弱向量的旋转截段。

依次计算：

1. `dq1 = Jp⁺ dx1`。
2. `J2 = Eᵀ Jω`，`dq2 = dq1 + (J2 Np)⁺ (Eᵀ dxω − J2 dq1)`。
3. 从 `[Jp/L; J2]` 的正交核构造 N2，`J3=wᵀ Jω`，在 `dq2` 上加入 `(J3 N2)⁺` 对应的残差修正。修正乘论文的三次平滑退出权重；近腕部奇异时降到零。

伪逆仅保留超过绝对/相对秩阈值的奇异值；Np/N2 来自 SVD 正交核，不把阻尼矩阵当作严格投影。位置缩放 L 只用于无量纲指标和组合秩判定，位置逆映射恢复物理单位。第一、二级任务在各自边界附近使用 TR；中心差分同时更新 TCP、Np 和旋转平面，因此没有套用 MH250 的封闭公式。优先级等式是局部一阶性质，离散 Ruckig 指令必须再次检查。

工程差异：TR 的恢复项分别乘 0.001 m/s、0.01 rad/s 与周期时间，零输入或零梯度时不产生自主漂移；这不是论文通用参数。TR 可改变原位置任务的局部路径，受 2 mm 路径界限约束，并不声称原位置任务永远零误差。姿态剩余误差只从当前原始目标重新计算，不累积为待执行积分量。

w 与上一周期对齐符号，E 由上一切向基投影输运。近退化时谱隙不足、弱轴突变或保留平面退化会拒绝候选。已离开奇异带但姿态尚未恢复时，如新的弱方向不唯一则暂时保持上一恢复轴；最终检查仍使用这个选定平面，不能悄悄换成更容易通过的平面。恢复完成后回到完整位姿任务。

## 比较前固定的条件

固定控制周期 8 ms；原 6 ms 生成/验证预算不变。比较使用基准速度档 100 mm/s；历史其他速度档只用于故障定位，不混作本轮对照。三组使用相同初始姿态、输入、场景、工具、动态限制和最终 Guard。计划中的 A 为当前 legacy；B 为分区与退出；C 增加 TR。由于无法运行原 ROS 栈，已完成的原生 A_policy 仅代表原方向/停车策略加微分 SVD 逆解，**不是完整 KDL/Servo/DDS 基线**。

实验容差在运行比较前固定：位置完成误差 2 mm，正常/严格姿态误差 0.002 rad；允许放宽时总误差 5°，保留旋转方向误差 0.01 rad，局部路径侧向偏差 2 mm。5°只为本组合成任务选择，绝非通用安全容差。最终关节 v/a/jerk 使用既有 Guard 及既有数值容差。姿态偏差增长限 0.08 rad/s，恢复限 0.05 rad/s。目标本身突变超界时必须报告不可行并连续停车，不能声称实际姿态瞬间满足新目标。

数值参数：特征长度 0.5 m；秩阈值相对 1e-9 / 绝对 1e-10；位置尺度化最小奇异值 0.03，保留旋转最小奇异值 0.06；第三任务 0.03–0.12 平滑退出，退出滞回 0.16、连续 10 周期；单弱轴谱隙 0.01；腕部辅助夹角上限 0.4 rad。TR 操纵度边界/过渡宽度：位置 0.02/0.02，旋转平面 0.08/0.08；梯度阈值 1e-6，方向变化滤波 1e-8，差分步长 1e-5 rad。参数用于限制逆映射增益并提供数值裕度，尚非实机标定。

实现前模型扫描补充：肘部平面三轴几何的正弦裕度 0.03、肩部 pitch 链相对 yaw 轴的径向投影距离 0.015 m 作为额外拒绝边界；多退化同时满足时报告 compound。它们是 S5 保守分类边界，最终仍检查任务谱。数值扫描与模型推导在 `model_audit.json`；不将 MH250 的球腕/肩部公式照搬。

初次原生实验暴露了测试夹具未零初始化 q/v/a 的错误，原失败保留。另有较快穿越输入因既有碰撞缩放及跟随时常数导致保留旋转误差耗尽；原 0.12 rad / 4 s 输入和容差保持不变。另加独立标记的低带宽穿越（0.03 rad / 4 s）以检验受控通过的机制，不将其结果替代原输入的失败。

## 当前验证限制

修改前源文件哈希和压缩包：`artifacts/partitioned_20261125/baseline_manifest.json`、`baseline_source.tar.gz`。原离线检查通过。当前执行环境的网络限制使 ROS DDS 初始化出现 `getifaddrs: Operation not permitted`；原始日志保留为 `baseline_ros.log`，该次被中止，不能计为通过。原生测试和 ROS 测试的证据将分开记录。

完整状态、数值对照、失败和待办见 [2026-11-25 交接](../outputs/handoffs/2026-11-25_partitioned_singularity.md)。新模式目前只允许显式 fake 实验；默认 legacy 未切换。旧日期的 ROS/硬件报告不覆盖本次改动。

## 与现有控制链的衔接

新求解器位于 `fixed_servo_node.cpp::task_command()`。只接受 Supervisor 授权的 `/v3/pose_target`；另只读订阅 `/v3/hand_requested_target`，按完全一致的消息时间戳配对。原始目标单独到达不能授权运动，配对缺失立即报告。身份和映射代次继续由原输入链及 `/v3/target_snapshot` 保留；本算法没有写回目标或锚点的接口。

`legacy` 使用原 KDL/Servo 分支；新模式由分区微分求解器产生唯一 dq，再经 Servo JOINT_JOG 的碰撞/关节限制。不会先由新求解器求解、再被 KDL 覆盖。完整雅可比条件数仍记录，但准入改为位置/保留平面的可控裕度、几何退化分类、原始目标容差和最终候选检查。没有提高旧 17/30 阈值，也没有关掉碰撞保护。

后续继续使用跟随误差调节、限位调节、原生 Ruckig、不可改写的 32 ms 指令队尾、完整停车包络和最终 Guard。从已接受 q/v/a 推进，测量反馈单独监测。对旧队列、平滑后段和停车样本检查原始目标 SO(3) 误差及保留任务裕度；对新段及停车额外检查局部路径和姿态变化率。实际姿态和桥接执行参考也直接对原始目标检查。碰撞验证仍是已有的离散模型检查，不是连续碰撞或实体停距证明。

当操作者移动目标使已排队动作或实际姿态超界时，不可能瞬间恢复契约。新跟随候选被拒绝，连续制动仍有最高执行优先级；该制动的 `final_task_gate=0` 必须保留，不能计为任务完成。姿态超界、肩/肘/复合退化或局部无解时只报告 `needs_configuration_or_planning` 及既有 `/v3/planning_request` 接口，本轮不发送自动规划请求。

Supervisor 仍是唯一命令拥有者。执行中的规划关节轨迹不经过本求解器。调整轨迹须走现有取消、停稳、暂停 Servo、重新规划/验证与独占执行流程。`auto_replan` 和规划接口默认均关闭。

## 参数、启动及回退

配置文件：`src/v3_moveit/config/partitioned_singularity.yaml`。方向规则当前只支持 `effective_rotation_weak_axis`，不接受任意世界轴替代分析结果。主要实验参数如下，其余数值见上述冻结条件。

| 参数 | fake 默认值 | 意义 |
|---|---:|---|
| `allow_relaxation` | true | 只允许分析得到的低优先级旋转放宽 |
| `max_orientation_error` | 0.08726646 rad（5°） | 相对原始目标的总姿态上限，仅合成任务容差 |
| `strict_orientation_error` | 0.002 rad | 严格模式总误差与恢复完成阈值 |
| `retained_orientation_error` | 0.01 rad | 保留平面误差上限 |
| `relaxation_rate` / `recovery_rate` | 0.08 / 0.05 rad/s | 固定当前原始目标时，候选误差增长/恢复速率 |
| `weak_drop` / `weak_full` / `weak_exit` | 0.03 / 0.12 / 0.16 | 第三级退出、完整权重和滞回退出裕度 |
| `exit_cycles` | 10 | 连续 80 ms 满足退出条件 |
| `path_tolerance` | 0.002 m | 新候选与停车相对局部位置任务线段的横向界限 |

启动示例（新的证据目录必须不存在；此命令只选择 fake，不提供输入时不会产生跟随任务）：

```bash
cd /home/gq/projects_lgq/V3_moveit
mkdir artifacts/partitioned_manual_review
bash artifacts/stages_0_2_20261124/clean_ros.sh ros2 launch --noninteractive v3_moveit bringup.launch.py \
  mode:=fake rviz:=false guarded_fake:=true guard_strict:=true fake_velocity_tracking:=true \
  follow_tcp_mm_s:=100 singularity_method:=partitioned_tr \
  guard_audit_path:=/home/gq/projects_lgq/V3_moveit/artifacts/partitioned_manual_review/guard.jsonl \
  diagnostic_output:=/home/gq/projects_lgq/V3_moveit/artifacts/partitioned_manual_review/decisions
```

`singularity_method:=partitioned` 是 B；`partitioned_tr` 是 C。加 `strict_orientation:=true` 禁止放宽；`singularity_config:=绝对路径` 选择任务自己的容差配置。hardware 在 launch 和 C++ 两层拒绝新模式。桌面日常启动器未增加新模式默认选择。

回退：先松 Grip，等待实际反馈及已发送命令停稳、队列无运动，再结束该 fake 会话，用新证据目录重新启动并设置 `singularity_method:=legacy`。策略和容差为启动参数，运行中参数修改被拒绝，不在运动中切换。回退旧算法不等于恢复整份冻结源代码。

## 可复现验证命令

所有命令在本工程根目录执行。清洁环境脚本将 ROS_HOME、TMPDIR、缓存及日志留在工程内。原生测试只使用 MoveIt 模型/FCL、Ruckig 和 Guard，不初始化 DDS 或 SDK；其 logger 的 null-context 警告是未建立 ROS 节点的结果。

```bash
bash artifacts/stages_0_2_20261124/clean_ros.sh python3 -B tools/verify_offline.py
bash artifacts/stages_0_2_20261124/clean_ros.sh colcon build --packages-select v3_moveit --cmake-args -DCMAKE_BUILD_TYPE=Release
bash artifacts/stages_0_2_20261124/clean_ros.sh cmake --build build/v3_moveit --target v3_partitioned_native_tests -j2
mkdir artifacts/partitioned_native_review
bash artifacts/stages_0_2_20261124/clean_ros.sh build/v3_moveit/v3_partitioned_native_tests \
  src/v3_moveit artifacts/partitioned_native_review
bash artifacts/stages_0_2_20261124/clean_ros.sh build/v3_moveit/v3_partitioned_native_tests \
  src/v3_moveit artifacts/partitioned_native_review artifacts/partitioned_20261125/recorded_snapshots.json
```

原生进程成功退出表示数学断言、原生约束检查及运行结束；**不能用退出码代替 `comparison.csv` 的任务完成列**。已有失败记录保留，复跑使用新目录。100 mm/s 是现有档位名称，其关节上限为 10°/s、40°/s²、160°/s³。

在能创建本机 UDP/DDS socket 的环境补跑以下命令，本轮均不能记为已通过：

```bash
bash artifacts/stages_0_2_20261124/clean_ros.sh bash tools/verify_ros.sh
bash artifacts/stages_0_2_20261124/clean_ros.sh python3 -B tools/fixed_servo_ros_test.py \
  --case pure_servo --smooth-follow --singularity-method partitioned_tr --output artifacts/partitioned_ros_review
bash artifacts/stages_0_2_20261124/clean_ros.sh python3 -B tools/stage3_ros_test.py \
  --singularity-method partitioned_tr --output artifacts/partitioned_handoff_review
```

这些入口覆盖正常 ROS 跟随/既有取消与交接流程；它们还不能替代带初始腕部姿态和相同逐帧输入的完整 A/B/C 集成实验。后者仍须建立真实 ROS 夹具并记录完整决策流，包含断流、松 Grip、反复进出阈值和恢复时间，不得用原生静态检查补写成闭环通过。

## 诊断解释

`/v3/decision_diagnostics` 在原有有界异步记录中增加任务分区、弱轴、完整/尺度化条件数、各级裕度、TR 修正、弱度趋势、求解耗时、原始/桥接/求解参考/实际/最终接受 TCP、候选 gate 和最终 task gate。现有关节候选、平滑结果、最终接受结果、碰撞/限位/跟随保护与周期耗时继续保留。身份由同时间戳的 `/v3/target_snapshot` 关联。

`/v3/follow_governor` 增加 `normal_tracking`、`orientation_limited`、`task_infeasible`、`recovering`；操作界面通过现有诊断映射显示，硬故障优先。黄色请求目标仍由原输入链绘制，青色桥接执行参考和实际 TCP 保持独立；内部求解参考记录在诊断中，没有冒充黄色目标。UI 映射测试通过，实时 ROS/Quest 显示尚未验收。
