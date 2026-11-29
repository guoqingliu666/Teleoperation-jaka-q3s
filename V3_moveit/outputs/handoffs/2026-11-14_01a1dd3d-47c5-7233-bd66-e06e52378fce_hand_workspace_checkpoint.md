# 灵巧手工作区集成检查点（继续当前任务）

用户在完成拇指诊断后提出新任务：参考所附 LHandPro 1.4.5 截图，把关节监控、关节配置、日志窗口、关节控制、触觉监控集成到 V3 的“灵巧手抓握”页，换掉粗糙手图，保留苹果风格。此任务尚未交付，保存检查点后继续，不要求新对话。

唯一开发目录 `/home/gq/projects_lgq/V3_moveit`；适用 AGENTS.md 已读。不能修改 V2、旧 V3、QuestPoseBridge。禁止主动派子代理，本轮没有使用。新任务是界面集成，没有自动运行实机动作。上一轮真实结果及约束见 `2026-11-14_01a1dd3d-47c5-7233-bd66-e06e52378fce_thumb_result.md`：电流授权最高 900‰，通过姿态是 `[10000,10000,9000,5500,10000,10000]`、600‰、速度 2000；不要再强推所有轴 10000。官方上位机曾有现存窗口，不能并行抢占设备。

## 已实现但仍待最终检查

1. 从 `/opt/lhandpro/LHandPro` 的 Qt 资源中逐字节提取了 8 个原始 PNG 到 `tools/operator_assets/dh116_vendor/`，包括 `hand_116.png`、`hand_mask_116.png` 和六轴图标。`manifest.json` 记录原始二进制 SHA256、资源名和每个文件 SHA256。没有修图或生成替代手图。手图是用户截图里的同一素材，517×580。原图包含已知 ICC 配置警告，Qt 可正常显示；不要为消除警告改写源图。
2. 新建 `tools/operator_hand_workspace.py`，搭好五个模块：左侧厂商手图热力图/详细数据/显示设置；右侧单轴控制和原三套抓握方案；下方关节监控、关节配置、日志三页。日志支持级别筛选、清空显示、导出 CSV。未连接时所有监控为“—”。
3. `tools/operator_tactile.py` 的 `HandForces` 已替换为厂商图加真实数值叠层；遥操作页侧栏也复用了新图。新增 `TactileMonitor`，五指 NF、TF、方向、接近值和显示率；无新鲜样本清除受力，65535 方向/接近值不伪装成零。原始接近值没有距离单位。热力图满量程只改变显示。
4. `tools/operator_grasp.py` 接入新界面，保留旧属性以兼容已有测试和 Trigger。新增监控→手动、手动→去使能监控的顺序切换：只有独立 INIT 和需要的去使能反馈成功后才启动下一模式。停止增加 generation 使已经排队的切换失效。`Panel.stop_session` 调用 `stop_grasp`，关闭事件也取消切换。不要回退这个保护。
5. 原生新增 `manual` 模式和 `tools/dh116_native/grasp_manual.hpp`。显式使能前仍做身份、状态、回零、反馈、触觉检查；先同步当前目标，确认使能后重发参数。stdin `H seq monotonic` 心跳、`M seq monotonic axis target velocity current` 单轴命令；严格序号、80 ms 时效、轴端点、速度 ≤2000、电流 ≤900‰，父进程消失/管道关闭/队列过大/力矩或力阈值触发均停止、去使能、独立确认 INIT。只构建和离线检查，**没有新手动模式实机运动验收**。
6. `grasp_profiles.py` 增加可选六轴 `manual_velocity`、`manual_current`，不存在时读取全局值。关节配置最小/最大就是方案展开/握合边界；手动速度、电流独立于 Trigger 全局参数。保存仍走原三套方案存储，不写驱动 EEPROM。本轮没有自动改用户保存配置。
7. `grasp_service.cpp` 在原触觉样本中增加可选 SDK 接近值读取，失败返回空数组；原 NF/TF/方向的强校验保留。`operator_hand.decode_sample` 从真实原始帧增加有符号电流和速度（速度乘 10）。
8. “全部定位回零”接原有有界 open 模式；单轴归零在已使能手动模式下发 0，受配置下限约束。“强制回零”按钮明确禁用，tooltip 说明本机回零参数读回未通过，不能无依据开放校准。
9. `operator_view.py` 保存 `session_controls` 并在抓握页隐藏宽大的机械臂侧栏，其他页不变。抓握页顶部另有“全部停止”，调用原机械臂+手的停止入口；全局模式仍显示。`operator_studio.py` 增加深浅色页签、表格、参数框样式，并将主题色传给手图绘制。

## 已实际完成的验证

- `bash tools/build_dh116.sh` 通过，日志 `artifacts/hand_workspace_native_build.log`。最新样式/Qt 变更不影响原生二进制。
- 原抓握 6 项通过：`artifacts/hand_workspace_grasp_tests.log`。
- 新工作区 9 项通过：`artifacts/hand_workspace_tests.log`，包括预览不发送、六轴配置保存、原始负数、断连清空、接近哨兵、日志过滤、INIT 前不切换、停止取消排队使能、手动管道使能和积压保护。
- 原工作台 41 项通过：`artifacts/hand_workspace_operator_tests.log`。
- 原生手动命令检查通过：`tools/dh116_native/grasp_manual_tests.cpp` 编译为 `artifacts/grasp_manual_tests`，日志 `artifacts/hand_workspace_manual_tests.log`。
- 真 SDK 离线帧测试通过：`artifacts/hand_workspace_sdk_packets.log`。新增单独轴 3 命令 700、速度 1500、电流 600，确认轴 2 之前的目标 1000 未改变，其他轴目标没有跳变；900/901 边界原测试保留。
- `tools/operator_hand_workspace_visual.py` 实际 Qt 预览，零硬件连接，生成 `artifacts/hand_workspace_light.png`、`hand_workspace_dark.png`、`hand_workspace_small.png`、`hand_workspace_config.png`、`hand_workspace_logs.png`、`hand_workspace_tactile_details.png`、`hand_workspace_presets.png`。
- 视觉检查脚本已退出 0，所有布局无横向溢出。**1640×1040 仍有约 143～163 px 纵向滚动，底部监控后两行在初始视口外，需继续优化；1280×820 可合理纵向滚动。** 当前手图已改为左大图、右侧五指数值列表，画面清楚，但需再次查看深色和配置页。
- 新任务的 `tools/verify_offline.py` 和 `tools/verify_ros.sh` **尚未执行**，不能拿上一轮回归代替。

## 紧接着做

1. 优化初始视口：`QTabWidget` 默认按所有页的最大 minimumSizeHint 取高度，可能是右侧抓握方案、左侧详细表格和底部配置页让主界面过高。可做按当前页计算高度的 QTabWidget 子类，或缩减结构，保留小窗口滚动。不要只缩小字体。先量实际 widget size hints，再改。
2. 复核手动模式与 GUI 状态切换的边界，特别是停止、手柄异常包不影响独立手动输入、连接占用、没有 fresh 数据时不沿用旧状态。现有 Trigger 门槛仍未放开：它还依赖严格全 10000 的旧记录和五指触觉，真实五指触觉/Trigger 验收未完成；这轮没有假造这些通过记录。
3. 运行最终离线、相关 Qt/策略/SDK 及 ROS 回归。模型/协议/控制改动要求 ROS 回归。命令用 `bash tools/operator_ros.sh` 清理 ROS 环境；完整 ROS 回归用清理前缀环境后 `bash tools/verify_ros.sh`，保存退出码。网络测试需要 `require_escalated` 仅本机回环。
4. 必要时重拍真实 Qt 浅/深色、最小窗口、各子页，使用 `view_image` 查看。不要把离线截图或注入数据说成真实连接。
5. 核对当前工程面板进程，若无实机/会话占用，可启动更新后的工作台到抓握页方便用户验收；不要结束不明进程，也不要碰 LHandPro 的硬件连接。此步骤尚未做。
6. 保存最终进度和交接，给用户截图、模块完成情况与真实限制。当前原始 handoff 仍记录上轮结果，不能把这份检查点当交付完成。

新截图输入都在用户消息给出的 `/tmp/codex-clipboard-*.png`，无需重新索要。无需浏览器或 CUA，本轮只用代码、Qt 截图和本地素材。已按 Humanizer-zh 检查本文的实测、未完成和限制表述。
