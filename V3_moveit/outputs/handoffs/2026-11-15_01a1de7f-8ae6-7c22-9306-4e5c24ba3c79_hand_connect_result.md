# V3 灵巧手连接与触觉面板交接

本轮已完成用户要求的连接流程和界面修改，并完成有限实机验证。唯一开发目录为 `/home/gq/projects_lgq/V3_moveit`。本文件是任务完成检查点，不表示发生了上下文压缩。

## 用户要求与约束

- 修复 V3 灵巧手连接；点击“连接”后自动使能，不再反复输入系统密码。
- 将灵巧手页的触觉监控移到遥操作页下方。“信号示波器”右侧增加“触觉监控”按钮，只替换下方显示区域，不跳转整个页面。
- 按当前 `AGENTS.md` 和最新用户更正工作。默认仿真；实际手部控制须明确选择 `hardware`。
- V2_servo、QuestPoseBridge、Windows 启动器只读。未修改这些来源，也未继续在历史 V3 目录开发。
- 用户本轮明确同意为两个 V3 DH116 程序安装 `CAP_NET_RAW`。凭证未写入代码、文档或日志文件。

## 故障证据与修复

旧 V3 日志多次报 `Expected one slave in INIT; refusing takeover`。检查时官方 LHandPro 仍显示连接到 EtherCAT；已通过官方界面的“断开”正常释放，随后确认官方显示“未连接”。没有删除或绕过原生程序的独占、INIT、反馈、报警及使能检查。

- `tools/operator_hand_workspace.py`：“连接”从只监控改为调用已有 `manual` 流程。该流程检查关节和触觉反馈，同步当前位置，再使能并确认六轴状态。保留“去使能”和“停止 / 断开”。
- `tools/operator_hand_access.py`：有 `CAP_NET_RAW` 时直接启动原生程序；未安装权限或重编译使权限丢失时，保留原有 `pkexec` 认证路径。总线被占用时显示中文原因。
- `tools/setup_dh116_access.sh`：一次性给 `.cache/dh116/build/v3_dh116_grasp` 和 `v3_dh116_feedback` 设置 `cap_net_raw=ep`。初次自动审批拒绝后，用户明确同意，重试安装成功，退出码 0。未设置通用 sudoers 或免密 root。
- `tools/operator_grasp.py`、`tools/operator_hand.py`：接入上述启动和错误提示逻辑。
- `tools/operator_studio.py`：遥操作下方使用同一 `QStackedWidget` 容纳示波器和触觉监控，两个按钮局部切换。
- `tools/operator_tactile.py`：触觉面板保留热力图、详细数据、设置和真实数据过期清理；紧凑视图改为手图加横向五指读数。
- `tools/operator_hand_workspace_tests.py`：增加连接到使能流程、预览禁止硬件、局部切换不影响连接、权限选择等回归。
- `tools/operator_hand_connect_check.py`：新增显式 `--hardware` 实机检查，通过真实 Panel 控件和 GraspConnection 验证连接、使能、模式切换、断开。测试夹具不启动机械臂或 3D 进程。

“设备连接”里的 DH116 入口仍明确是只读反馈；本轮“连接后使能”对应“灵巧手抓握”页的连接按钮。

## 验证结果

证据目录：`/home/gq/projects_lgq/V3_moveit/artifacts/v3_hand_connect_20261115/`。总记录为 `verification.json`，修改前备份在 `before/`。

- `bash tools/build_dh116.sh`：通过。未修改本轮原生控制器或 SDK；构建使用现有源码。
- `/usr/bin/python3 -B tools/verify_offline.py`：21 项通过。FK 65 组，最大位置误差 `1.5e-15 m`，旋转误差 `2.03e-15 rad`。`Read-only source identities checked: 0` 不代表完成只读来源身份核验。
- `/usr/bin/python3 -B -m unittest discover -s tools -p 'operator_*tests.py'`：主机运行 65 项通过，日志 `operator_tests_host.log`。首次沙箱运行的 UDP socket 被禁止，不能将该失败记为代码缺陷。
- 最终 `/usr/bin/python3 -B -m unittest discover -s tools -p 'operator_hand_workspace_tests.py'`：14 项通过，日志 `workspace_tests.log`。
- `env -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH -u PYTHONPATH -u LD_LIBRARY_PATH -u ROS_PACKAGE_PATH PATH=/usr/bin:/bin bash tools/verify_ros.sh`：主机运行通过，退出码 0，日志 `verify_ros.log`。仅 ROS 仿真，不是实机验收。
- 界面截图已检查遥操作热力图、设置、灵巧手控制页和最小窗口。小窗口沿用页面滚动；默认窗口下触觉区域内五指读数可读。

实机通过命令：

```bash
/usr/bin/python3 -B tools/operator_hand_connect_check.py --hardware --interface enp11s0 --output artifacts/v3_hand_connect_20261115/live_passwordless_verified
```

结果 `live_passwordless_verified/hardware_check.json` 中 `passed=true`：

- 免密码连接；六轴使能状态均为 `23`，反馈有效并已回零。
- 真实关节和触觉反馈到达，触觉与示波器原位切换通过。
- 去使能转监控，再次使能通过。
- 结束时 `disabled=true`、`init_confirmed=true`、`stop_rc=0`、`disable_rc=0`。
- 未发送位置目标；六轴反馈位置跨度为 `[1, 1, 2, 2, 2, 1] eq`。
- 不构成全行程、抓握力或触觉接触精度验收。未要求用户触摸传感器，因此这里只确认真实触觉数据流。

早期实机尝试的记录也保留：两次停在系统认证、原生 owner 尚未启动；首次免密码检查已通过连接、使能和断开，但测试脚本误把模式切换时的短暂无进程判断为失败。修正等待条件后完整重测通过，不要只看旧失败报告得出最终结论。

另尝试用 AT-SPI 操作独立运行的主窗口，其 Toggle 动作未触发 Qt 的 clicked 页面逻辑，隐藏列表项也未改变模式，因此没有完成这条额外自动化路径。正式实机证据来自上述真实 Panel 控件测试夹具，不能声称另一个主窗口自动化也通过。之后重新打开主窗口恢复正常初始状态。

## 结束状态与下一步

新版 `START_OPERATOR.sh` 已重新打开；最后观察到主进程 PID `103662`，默认仿真、灵巧手默认预览。PID 只代表当时状态，下次需重新核对。最后未发现 `pkexec`、`v3_dh116_grasp` 或 `v3_dh116_feedback` 遗留进程。官方程序保持未连接，V3 手部已去使能并断开。

用户操作：进入“灵巧手抓握”，选择 `hardware · DH116 实物`，点击“连接”；之后到遥操作页下方点“触觉监控”查看。只读反馈入口仍不使能。官方 LHandPro 与 V3 不可同时占用 EtherCAT。

当前没有待用户确认或未完成的本轮实现。未来如果重链接两个原生二进制，文件能力可能被清除，需重新执行 `sudo bash tools/setup_dh116_access.sh`。后续扩展动作或触觉精度验收应单独记录，不继承本轮“没有位置命令”的测试范围。

工程不是 Git 仓库，无可报告的分支或提交。本轮交接已按 Humanizer-zh 校对，保留测试范围、失败原因和实际完成状态。
