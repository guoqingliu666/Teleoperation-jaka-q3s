# V3 验收保存与日常启动修复

用户已完成当前版本仿真、真机跟随及停止检查，并勾选现场观察、保存结果，但按钮仍为“完成真机接入”。本轮查明并修复保存缺陷；当前运行窗口已显示可用的“启动真机遥操作”，没有重启窗口，没有启动机器人运动。

## 约束与接续范围

- 唯一开发目录 `/home/gq/projects_lgq/V3_moveit`。遵守当前 `AGENTS.md`；历史工程、V2、QuestPoseBridge 和 Windows 启动器只读。
- 本轮目标是恢复用户已经完成的有效验收，并避免日常启动重复整套现场检查。不能伪造观察或绕过模型、TCP、负载、状态、反馈检查。
- 前两轮灵巧手连接、CAP_NET_RAW、触觉区域切换、Quest USB 恢复、JAKA 上电／使能、负载同步均保留。本轮未改控制模型、负载、速度、碰撞保护或厂家驱动。
- 用户已明确确认的负载仍为 `2.3559050227468306 kg`，重心 `[-19.848525922050154, 0.41052589707940568, 63.240459071223178] mm`。

## 根因与已完成修改

`tools/operator_session.py` 的旧 `accept_local_observation()` 把当前通过的报告归档，但更新 `hardware_readiness.json` 时漏写 `package_sha256` 和 `workspace`。用户在 `2026-11-15T13:15:17.052942+00:00` 保存的报告属于当前版本，总记录却仍是 11 月 13 日旧版本，所以显示“保存成功”后持续遥操作门禁仍拒绝。

当前源码摘要是 `8dc5c3630007b66baafa4f7e85f3f14ed8beeb6611508d63bf19fe6f67976e06`。本轮仅改 tools，没有改变该摘要。

- `tools/operator_session.py`：保存当前版本和目录，原子写入总记录，校验成功才返回。抽出 `validated_hardware_report()` 与 `saved_acceptance()`，复核归档报告、原始采集哈希、当前版本、检查脚本、站点、两种停止及 Servo 退出。已保存验收与 `.cache/operator/runtime.yaml` 分离；实际启动仍由 `continuous_gate(runtime)` 核对运行配置。
- `tools/operator_access.py`：有效的已保存验收优先于后来独立诊断的结果；同版本、同配置不重复引导测试。已验收时保留“启动真机遥操作”按钮，实时权限和现场准备在当前页面处理。首次接入流程保留。
- `tools/operator_panel.py`：保存后终止可能返回旧结果的状态探测，立即更新已验证状态并回到遥操作页，不自动启动。
- `tools/operator_readiness.py`：已保存验收通过后，fake / hardware 的接入状态标记 `reused=true`，独立诊断结果保存在 `latest_check`。这表示复用已验证的历史验收，不是把最新失败诊断改为通过。当前运行的旧面板也能读取这一状态，现已正确显示启动按钮。
- 日常真机会话仍做有效期内的实机预检查，过期则自动采集只读状态、TCP、负载和反馈；驱动每次配置／激活的实时检查保留。有效验收下不再重复引导仿真、真机验收或独立 12 秒原位保持。显式 commission / prepare 仍走原检查链。

## 已保存记录的修复

先确认原有现场确认标志与时间、归档报告和原始采集哈希、版本、站点、停止与退出记录全部有效，再修复总记录的版本和目录。原始报告、原始采集及用户确认时间均未改。

归档报告：
`/home/gq/projects_lgq/V3_moveit/artifacts/operator_acceptance/20261115T131517_050119Z/result.json`

证据目录：
`/home/gq/projects_lgq/V3_moveit/artifacts/operator_acceptance_fix_20261115/`

其中 `before/` 是原代码和记录备份；`repair_saved_metadata.py` 是有完整前置校验的一次性修复脚本，已执行成功，不要无依据重复执行。`record_before_repair.json`、`record_after_repair.json`、`repair_result.json` 保留修复证据。总记录的其他旧统计属于历史内容，不代表本轮发生了对应硬件操作。

## 实际验证结果

- `/usr/bin/python3 -B -m unittest discover -s tools -p 'operator_*tests.py'`：86 项通过，日志 `operator_all_tests.log`。这是最后一处 readiness 复用调整之前的完整回归。
- 最后一处调整后重跑受影响套件：`/usr/bin/python3 -B -m unittest discover -s tools -p 'operator_tests.py'`，49 项通过，日志 `operator_tests_final.log`。覆盖旧版本总记录保存、归档损坏、站点改变、缓存不存在、重开面板、有效验收复用、即时按钮刷新及日常启动保留预检查。
- `/usr/bin/python3 -B tools/verify_offline.py`：21 项通过；FK 65 组，最大误差 `1.5e-15 m` / `2.03e-15 rad`。日志 `verify_offline.log`。
- 清理 ROS 环境后运行 `bash tools/verify_ros.sh`，退出码 0，日志 `verify_ros.log`。仿真测试，没有实机运动。此测试更新软件回归记录，所以独立 Quest fake 记录的 prerequisite 哈希不再一致；有效的已保存验收仍成立，无需让用户因此重做 60 秒测试。
- `daily_dispatch_check.json`：使用真实已保存验收校验，模拟实际启动分发，只生成一次 hardware bringup 参数；启动、输入等待和设备准备均已 mock，没有连接或启动真机。
- `live_ui_after_repair.json` 和 `live_ui_final.json`：主机 AT-SPI 只读核验，实际窗口的“启动真机遥操作”按钮 `showing=true`、`enabled=true`，会话仍待机。
- 总记录：`verification.json`。工程不是 Git 仓库。

## 当前现场与后续

最近核验的面板 PID 为 `166198`，实时优先级上限 `50:50`，窗口未重启。该进程仍保留旧版 UI 文字，但后台状态探测和随后启动的 session 子进程会使用磁盘上的新代码；按钮已经可用。新 UI 文字在下次正常重开后加载，当前无需为了启动而重启。

已告知用户：松开 Grip，点击“启动真机遥操作”，等就绪提示再握住 Grip。本轮没有替用户点击启动，也没有做新的物理跟随／停止试验；当前放行依据是用户刚完成且保存的真实验收。

后续如用户报告启动后的错误，应读取新的会话日志和当前状态，不能再次以旧的 fake `latest_check` 哈希变化为由要求整套重测。控制版本、站点配置或归档证据发生实际变化时仍需按对应门禁处理。进程 PID 和现场状态只代表本轮核验时刻，接续时重新读取。

此前交接：
`/home/gq/projects_lgq/V3_moveit/outputs/handoffs/2026-11-15_01a1de7f-8ae6-7c22-9306-4e5c24ba3c79_quest_arm_start_result.md`

本文已按 humanizer-zh 规则校对，保留实际结果、未完成的实机验证范围、命令、路径和参数。
