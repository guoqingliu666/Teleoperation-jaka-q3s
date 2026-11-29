# DH116 五模块工作区集成结果

用户要求参考 LHandPro 1.4.5，把关节监控、关节配置、日志窗口、关节控制、触觉监控集成到 V3「灵巧手抓握」，使用厂商触觉手图，保留苹果风格。本轮代码和离线界面集成已完成；新增手动控制没有做实机验收。此记录替代本任务的 `hand_workspace_checkpoint.md`，不替代上轮 `thumb_result.md` 的实机证据。

## 目录、约束与原有结果

- 唯一开发目录 `/home/gq/projects_lgq/V3_moveit`，遵循当前 `AGENTS.md`。该目录不是 Git 仓库，无可报告的分支或提交。V2、旧 V3、QuestPoseBridge 未改。
- 用户授权电流最高 900‰；上一轮通过的六轴握合目标是 `[10000,10000,9000,5500,10000,10000]`，展开全 0，速度 2000，电流 600‰。中指会碰到弯曲拇指；不能把所有轴 10000 当作唯一可接受姿态。
- 原保存方案「逐指握拳（已验收）」正常加载，本轮未自动改写用户方案。本轮没有连接 EtherCAT、使能电机、运动、强制回零或改变零位标定。
- 上轮拇指 223 已通过使能确认后重发 SDK 参数解决；驱动到位窗口/物理反馈精度仍没有实读证据。不要无依据重做已通过的诊断。

## 实现

`tools/operator_hand_workspace.py` 新建五模块工作区。左侧是触觉热力图、触点详情与显示设置；右侧是六轴滑块/数值控制和原三套抓握方案；底部页签为关节监控、配置、日志。日志有四级筛选、清空显示和 CSV 导出。浅色/深色均保留卡片、圆角、蓝色强调和简洁布局。

从 `/opt/lhandpro/LHandPro` 提取了原始 `hand_116.png`、遮罩和六轴图标，共 8 个 PNG，放在 `tools/operator_assets/dh116_vendor/`。`manifest.json` 记录来源、版本、Qt 资源名和 SHA256；8 个文件均已校验，没有重绘或改写。原图包含 ICC 配置警告，Qt 正常显示。集成的是 V3 的 Qt 控件、现有 SDK 数据通路和厂商素材，没有声称把厂商二进制里的完整模块直接嵌入。

`operator_tactile.py` 用厂商手图替换了抓握页和遥操作侧栏的旧轮廓。热力图使用真实法向力，切向力箭头保留传感器局部坐标，接近值显示原始量；65535 等无效值显示「—」。反馈超过 80 ms 清空受力显示，离线不画假数据。设置中的满量程只改变显示，不改变控制阈值或标定。详情页离线初始状态显示五行占位。

`operator_hand.py` 从原始反馈补齐有符号电流和速度，保留负位置；监控显示六轴位置、速度、电流、报警、使能、到位状态。`operator_view.py` 新增按当前页计算最小高度的 `CurrentSizeTabs`。抓握页隐藏机械臂大侧栏，保留全局模式，并新增「全部停止」调用机械臂和手的停止入口。其他页恢复原侧栏。

`operator_grasp.py` 接入监控、显式手动使能、去使能、单轴定位和全部定位回零。模式切换必须等旧会话去使能并独立确认 INIT；停止会撤销排队切换。回零指普通位置目标 0，不修改标定。全部回零使用六轴配置及方案上限中的最低速度、电流，避免某个轴超过自身限制。强制回零按钮禁用：本机回零参数对象读回未通过，尚不能开放改变标定的操作。

`grasp_profiles.py` 保存可选的六轴 `manual_velocity`、`manual_current`，兼容旧方案的全局值；配置最小/最大值对应展开/握合端点，校验最小不大于最大。只保存方案，不写驱动 EEPROM。

原生 `grasp_service.cpp` 增加 `manual` 模式，新增 `grasp_manual.hpp`。身份、独占锁、初始 INIT、回零状态、新鲜反馈与触觉力限制继续保留。使能前同步当前位置，确认使能后逐轴重发速度/电流。命令 `M seq stamp axis target velocity current` 和心跳 `H seq stamp` 严格检查序号、80 ms 时效、端点和参数上限；轴参数不可超过启动配置。GUI 在收到 `armed` 后才开始发心跳，避免使能阶段积压过期包。父进程退出、输入失鲜、管道积压、力矩提前到位或触觉超限均走停止、去使能、独立 INIT 清理。新增手动模式只完成构建和离线验证。

## 验证与证据

所有路径相对当前工程。日志没有用实机结果替代软件验证。

| 检查 | 实际结果 | 日志或记录 |
| --- | --- | --- |
| `bash tools/build_dh116.sh` | 构建成功，含最新逐轴参数实现 | `artifacts/hand_workspace_native_build_final.log` |
| 新工作区 Qt 测试 | 11 项通过 | `artifacts/hand_workspace_tests_final.log`、同名 `.exit` 为 0 |
| 原工作台测试 | 41 项通过 | `artifacts/hand_workspace_operator_tests_final.log`、同名 `.exit` 为 0 |
| 抓握策略与原抓握 UI | 14 项通过 | `artifacts/hand_workspace_grasp_regression.log` |
| 原始反馈检查 | 4 项通过 | `artifacts/hand_workspace_feedback_tests.log` |
| 原生手动命令解析 | 序号、时效、端点和速度/电流边界通过 | `artifacts/hand_workspace_manual_tests.log` |
| 真实 SDK 离线发帧 | 单轴位置保持其他轴目标；六轴参数逐项编码正确；越界不发送 | `artifacts/hand_workspace_sdk_packets_final.log` |
| `python3 -B tools/verify_offline.py` | 21 项通过，FK 检查通过 | `artifacts/hand_workspace_offline_final.log`、同名 `.exit` 为 0 |
| `bash tools/verify_ros.sh`（清理旧环境后） | 功能与最终写入保护检查通过，脚本退出 0 | `artifacts/hand_workspace_ros_final.log`、同名 `.exit` 为 0 |

ROS 的结果不是完全干净退出：`pure_servo` 和 `auto_replan` 的 `fully_clean_passed=false`，保留已有 MoveGroup 在 SIGINT 退出时段错误的单独记录。没有意外进程死亡或强制清理；此问题本轮未修复。既有连续曲线离网格加速度精度限制也仍在，不能因本轮功能检查通过就删除限制。

实际 Qt 截图：`artifacts/hand_workspace_light.png`、`hand_workspace_dark.png`、`hand_workspace_small.png`、`hand_workspace_config.png`、`hand_workspace_logs.png`、`hand_workspace_tactile_details.png`、`hand_workspace_presets.png`。`tools/operator_hand_workspace_visual.py` 使用 `Panel(preview=True)`，没有硬件进程或运动命令。1640×1040 的监控页六轴同屏，仅 4 px 纵向溢出；1280×820 使用纵向滚动；均无横向溢出。配置页需向下滚动查看保存行。日志截图中的警告明确标为离线展示。

可复跑的相关命令：

```bash
bash tools/operator_ros.sh python3 -B tools/operator_hand_workspace_tests.py
bash tools/operator_ros.sh python3 -B tools/operator_tests.py
bash tools/operator_ros.sh python3 -B -m unittest discover -s tools -p '*grasp*tests.py'
bash tools/operator_ros.sh python3 -B tools/operator_hand_workspace_visual.py
python3 -B tools/verify_offline.py
env -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH -u PYTHONPATH -u LD_LIBRARY_PATH -u ROS_PACKAGE_PATH PATH=/usr/bin:/bin bash tools/verify_ros.sh
```

## 使用与未完成项

启动入口仍是原 V3 快捷方式，或在工程目录执行 `bash tools/operator_ros.sh python3 -B tools/operator_panel.py --page grasp`。打开默认预览，不驱动手指。实物监控需要明确选择 hardware 并连接；单轴控制还需点击「使能关节」并等真实使能确认。

最后只读检查时旧 V3 面板 PID 27520 仍运行，只有场景渲染子进程；没有 V3 灵巧手控制子进程。该面板使用 Wayland，未找到可正常关闭的窗口操作入口，因此没有强杀。新版尚未加载到这个旧进程，需正常关闭旧窗口后重开。厂家 LHandPro PID 46835/窗口保留，未关闭或占用其硬件连接。PID 只表示当时状态，后续操作前需重新核对。

新增手动模式的实机按钮、触觉显示率和受力响应仍需后续实机验收；本轮不把离线帧验证当成实测。原 Trigger 门槛仍要求旧严格动作证据和五指触觉响应，尚未改为与指定目标方案、电流、速度绑定。不得伪造五指触觉或 Trigger 已通过，也不要为了通过旧门槛再次强推所有轴 10000。

本文按 Humanizer-zh 核对了完成状态、实测范围和限制。后续从本结果及真实文件接续，不重复已完成部分。
