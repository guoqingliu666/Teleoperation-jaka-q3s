# DH116 抓握接入检查点

工作目录 `/home/gq/projects_lgq/V3_moveit`。本记录是当前对话的检查点，保存后继续任务，不表示任务完成或宿主已压缩。用户时区 America/Bogota，记录日期 2026-11-14。原始入口是 `outputs/handoffs/20261115T021508620004Z-f507e38b74e2.md`，已阅读并核对当前源码、日志与 AGENTS.md。本目录无真实 Git 仓库。

## 目标、约束和授权

用户要求先加上位机左栏“灵巧手抓握”，接右 trigger 比例抓握、握力上限、三套保存方案、右侧真实触觉和手上力箭头，最后大拇指到小拇指依次握拳、五指同时展开做实机验收。旧的 15% 逐轴诊断不替代此验收。

仅在当前目录开发、构建、启动；V2_servo、QuestPoseBridge、Windows 启动器只读。默认预览，实物必须明确 hardware。当前工程复用厂家 SDK 和 SOEM，未连接或运动 JAKA 实机。位置动作仍限制速度 2000 当量/秒、电流 200‰，未提高电流或关闭安全电流。

本轮用户已回答“现场已就绪，可以观察”和“可以，接通后提示我”，授权现场配合运动和触觉检查。之后已接通停用电机的触觉采集，并提示按压、滑动五指。另一个异步问题“轻按滑动完成、手已移开”尚未收到回复。必须等这一条件确认后才开始运动，不能因等待时间已过而假定手已移开。

## 已实现但尚未全部实机验收

- `tools/operator_grasp.py`：三套方案编辑、保存、加载；独立 UDP 5008 消费 Quest 输入；预览进度、6 轴目标；Qt 抓握服务管理；显式 hardware；连接触觉、启用 Trigger、逐指握拳验收、停止按钮。三套初始闭合仍为 1500，界面明确尚未实机验证。
- `tools/operator_tactile.py`：五指法向合力、切向峰值、方向、局部手图箭头。非数值、过期、无效帧不能显示；65535 方向映射为 None，不能取模画方向。触觉新鲜门槛 80 ms。
- `tools/operator_view.py` 左栏新增抓握页，放在遥操作之后，但页面编号仍为 4；检查仍为 2，避免破坏原接入流程。
- `tools/operator_studio.py` / `operator_panel.py` 接入页面、关闭/停止处理、遥操作右侧触觉；支持 `--page grasp`。
- `quest/server.py` 同时复制原始手柄包到 5006 和 5008；原机械臂端口不变。
- `tools/dh116_native/grasp_service.cpp`：独占 hand.lock，显式 `--hardware INTERFACE monitor|control|acceptance VELOCITY CURRENT FORCE OPENx6 CLOSEDx6`。型号/右手/192 字节 PDO、已回零、六轴异常、停用/使能状态检查；单一 SDK 控制线程；触觉、关节和输入 80 ms 失鲜停止；输出非阻塞，避免 GUI 不读日志阻塞看门狗。单指法向力采用触点求和，达到配置阈值停止并去使能；这是软件停止阈值，不是已验证的物理硬上限。
- `tools/dh116_native/grasp_policy.hpp` / `grasp_policy_tests.cpp`：原生输入序列、时间、松 trigger 接管、力限和值域检查与完整验收目标。目标先全展开，再累积闭合：拇指两轴同到 10000，再食、中、无名、小指，最后全 0。任何未到位/力矩先到位/受力阈值/失鲜即退出，不继续其他手指。
- 服务不自动回零。需设备已回零；此前实机反馈为已回零，原始位置 `[0,237,-1,-20,-2,-13]`。
- `vendor/dh116/motion_example/EthercatMaster.{h,cpp}`：增加受 SOEM mutex 保护的成功 WKC 快照、序号和单调时间。只对成功过程数据刷新时间；保留断链不自动重连策略。
- `tools/operator_scene/main.cpp`：读取直接 DH116/抓握反馈，给手模型加法向/切向大小、局部示意箭头。空间轴未标定；界面标注局部示意，不宣称世界坐标受力方向正确。模型编译通过，新增箭头尚未完成真实非零力的画面验收。
- 新增 `tools/operator_grasp_tests.py`、`tools/grasp_live_check.py`。后者明确要求 `--hardware`，可用 monitor / acceptance，记录真实反馈及最终报告。

## 验证结果及边界

- DH116 原生编译通过：`artifacts/grasp_build.log`。
- 显示组件编译通过：`artifacts/grasp_display_build.log`。
- 原生策略测试通过，命令 `g++ -std=c++17 -Wall -Wextra tools/dh116_native/grasp_policy_tests.cpp -o artifacts/grasp_policy_tests && ./artifacts/grasp_policy_tests`；只证明软件策略，未调用 SDK。
- `tools/operator_grasp_tests.py` 5 项通过；`grasp_profiles_tests.py` 8 项通过；`operator_hand_tests.py` 4 项通过；原 `operator_tests.py` 41 项通过。
- `tools/verify_offline.py` 21 项通过。`tools/verify_web_relay.py` 151 包双路回读通过。前一次在沙箱中开 socket 被禁止，后已使用自动审查批准的本机网络权限复跑通过；不是算法失败。
- `env -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH -u PYTHONPATH -u LD_LIBRARY_PATH -u ROS_PACKAGE_PATH PATH=/usr/bin:/bin bash tools/verify_ros.sh` 本轮退出码 0，日志 `artifacts/grasp_ros.log`，`artifacts/ros_smoke_pass.json` 为 passed=true。已有 MoveGroup 退出崩溃仍单独记录，不可称所有进程干净退出。
- 最新几项 UI、数据校验、原生输出/退出修正发生在部分测试之后；最终交付前应重跑受影响的软件测试、构建、离线和 ROS 检查。
- 已实际查看抓握页截图 `artifacts/grasp_ui.png`、遥操作页 `artifacts/grasp_teleop_ui.png`；抓握页两列布局，按钮在首屏。传感器栏后来缩小手图和空值行高，最终布局待重拍。

## 本轮实机记录

1. `artifacts/grasp_sessions/20261114T214209/capture.jsonl` 采到真实关节与 `4006` 触觉帧。六轴 homed=true、状态 22、电流与速度 0。五指 NF/TF 全 0，方向 65535，尚未得到用户完成按压的回复。不能据此说触觉受力已通过。
2. 该长采集的外层进程退出码 143，缺少 closed 与汇总，原因未证明。随后只读 `dh116_link_probe.py` 查到 ALSTAT `0100`、错误 `0000`，三组均一致；证据 `artifacts/grasp_after_monitor_link.json`，motor_commands=0。
3. 检查发现抓握服务先前未像旧反馈服务那样降权。已改为预先打开主站和独立验证 socket，再 setgroups/setgid/setuid 到 PKEXEC_UID，使 Qt owner 可正常发送停止信号。
4. 第一次 5 秒停止检查 `artifacts/grasp_monitor_stop_check.log`：进程正常结束但 init_confirmed=false。独立验证 socket 会积留周期报文，已改为读寄存器前清空 socket 队列并有限重试等待 INIT。
5. 修复后的 `artifacts/grasp_monitor_stop_check2.log` 退出码 0，`artifacts/grasp_monitor_live.json` 中 init_confirmed=true，仍全程电机停用。未运行本轮完整握拳，也未验证真实 trigger 驱动、接触力限或失鲜实机停用。

## 待继续的工作

- 等用户确认按压完成、手已移开。按压时机可能不在实际采集窗口，不能把全零当作接触响应。
- 当前新服务沿用 sensor format 0，SDK 说明 format 0 手指压力为归一化、format 1 压力为 N；NF/TF 接口均声明 N。若按压仍全零，需核对当前传感器格式/固件及原始帧，不能杜撰受力或修改电流补偿。未进行格式 1 实测。
- 触觉实际响应尚未验证，因此握力上限不能标作验收通过。检查是否要在持续控制入口明确阻止未完成触觉验证的实物抓握。
- 取得手移开的确认后，以现有 200‰、2000 当量/秒运行 `grasp_live_check.py --hardware --mode acceptance`，读取第二轴速度、位置到位、力矩到位。失败立即止步，不自动提高电流。
- 最终软件回归、真实画面检查、写入结构化进度和用户交付；分别说明编译、软件、仿真、实机状态。
- 上位机实际进程曾核对为 PID 20884，工作目录是本工程，子进程只有显示器。它于本轮中途启动，可能尚未加载后续修正。任何后续操作先重查进程，不能盲用旧 PID。不要强制关闭有硬件会话的窗口。没有重启这个上位机。

本检查点按 Humanizer-zh 校对，保留未完成、失败和未验证的限定。保存后继续本轮，不要求用户另开对话。

## 检查点后续更新（本节覆盖上文待确认状态）

用户随后明确回答“已完成，手已移开”，运动前条件已确认。执行了两次有界验收尝试，均未通过，不再是等待用户移开手。

- `artifacts/grasp_acceptance_live.log` 第一轮在使能准备时反馈失鲜。离线 SDK 计时 `artifacts/grasp_sdk_timing.log` 证明 stop_motors() 阻塞约 100 ms。已将准备性 stop 移至电机停用阶段，重新收到两类新鲜反馈后才报告 ready；80 ms 门槛保持不变。
- 修正后 `artifacts/grasp_acceptance_retry.log` 进入先确认全展开的 step=-1，目标全 0。第二轴停在 223～224，8 秒未进入 ±200 当量到位窗；其他轴原始末值 `[28,223,-15,-22,-25,-17]`。六轴 torque_reached 都未出现 1，未见报警。没有执行拇指及后续五指全行程闭合，不得称完整握拳已做完。失败后 stop_rc=0、disable_rc=0、disabled=true、独立 INIT=true。证据 `artifacts/grasp_sessions/20261114T215125/capture.jsonl`。
- 未提高电流、速度或放宽到位容差。当前根因未定；第二轴未回到展开目标是实际验收阻塞。
- 新一轮触觉采集 `artifacts/grasp_contact_live.log` 等待系统认证，在旧的 45 秒启动超时处结束，未进入 ready，也没有新的接触数据。后续脚本已将认证等待改为 180 秒；不要称这轮采到了触觉。当前没有后台 DH116 采集继续运行。
- 新增 hardware_grasp_readiness()，持续 Trigger 的 GUI/Qt 入口要求实际 motion_passed 与 tactile_response_observed 记录；现有失败/空记录不能放行。原生控制路径代码存在，但真实 trigger 运动尚未验收。
- 触觉显示、软件力停止阈值和局部箭头已实现；真实非零力、阈值停止、方向标定仍未完成。数值 3 N 是默认软件停止阈值，不是实机已验证硬上限。
- 最终新增抓握测试为 6 项通过，原上位机 41 项通过，离线 21 项通过；ROS 最后 `artifacts/grasp_ros_final2.log` 退出码 0。真实 Qt/RViz 缩放、旋转、平移检查通过，显示约 31.4 fps，截图已查看。最新结构化状态见 `artifacts/grasp_integration_progress.json`。
- 上位机 PID 20884 已在无硬件子进程时关闭。随后发现用户已有新的本工程实例 23977；它早于最后的实机门槛修改，需要交付前核对是否已更新，不能仅按旧 PID 操作。

后续优先处理第二轴展开偏差及真实触觉响应；不要反复执行同样失败的运动，也不要把已有软件通过项当成需要重做的目标。

交付前已再次核对无硬件子进程，替换待机实例并打开最后版本抓握页（当时 PID 27520），默认预览，持续实物 Trigger 因验收未通过而不可用。当前窗口已加载最后的门槛修改。后续操作仍先核对实际进程。
