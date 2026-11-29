# V3 Quest 连接与 JAKA 上电使能交接

本轮已修复 Quest USB 转发丢失后的恢复流程，新增 V3 内的 JAKA 本体上电和机器人使能按钮，并按用户确认同步实际负载。唯一开发目录仍为 `/home/gq/projects_lgq/V3_moveit`。本文件是任务完成检查点，不表示发生过上下文压缩。

## 用户要求与更正

用户报告：启动遥操作时 Quest 浏览器的 `https://localhost:8443/` 拒绝连接，每次重新连接 VR 都容易出现；JAKA S5 必须先在官方软件里打开本体电源、使能，V3 缺少相应按钮。

排查时读到控制柜负载与 V3 配置不同。用户明确确认当前控制柜参数对应现有末端，允许同步到 V3：

- 质量 `2.3559050227468306 kg`。
- 重心 `[-19.848525922050154, 0.41052589707940568, 63.240459071223178] mm`。
- 旧值为质量 `2.344393883477562 kg`，重心 `[-13.745727540130591, 1.471682228026082, 57.40741097290345] mm`。

只同步了 V3 源码和 install 配置，没有写控制柜负载。不要用旧交接中的负载值覆盖本轮用户确认。

继续遵守当前 `AGENTS.md`：默认仿真；硬件动作显式选择 hardware 并完成模型、反馈、TCP、状态检查；V2_servo、QuestPoseBridge、Windows 启动器只读。模型、SDK、协议和控制改动运行离线与 ROS 检查。工程不是 Git 仓库，无分支或提交可报告。

## 已确认的原因

1. 主机已有 HTTPS 服务，访问返回 200，但 Quest 的 `adb reverse --list` 为空。恢复 `tcp:8443 -> tcp:8443` 后，真实头显 localhost 端能读到 V3 HTTPS 页面。
2. 旧 `operator_session.py` 直接等待手柄数据，没有自动检查 HTTPS 和 USB 转发。旧“重连 USB”与控制会话共用 job，运行会话时按钮被禁用。
3. V3 原控制器要求 JAKA 已上电、已使能，但上位机没有调用 SDK 的 `power_on` 和 `enable_robot`。
4. `site_ubuntu.yaml` 中 EDG 本机地址为旧 `.91`，实际有线路由到 `192.168.110.224` 使用 `enp11s0`、源地址 `192.168.110.32`。已改为 `.32`；没有修改网卡配置。
5. 控制柜负载发生上述变化。初次新前置检查正确拒绝“实际负载与工程不符”，用户确认并同步后检查通过。

## 实现

Quest：

- `tools/operator_quest.py` 改为可导入、无导入副作用的连接模块。验证真实 HTTPS 页面身份，检查唯一已授权 ADB 设备，读取并恢复 8443 reverse，复核转发结果。
- 增加 `--watch`，每约 3 秒检查；已健康的映射不重复绑定。父上位机退出后停止 watcher。HTTPS server 仍按原有设计独立存活，便于再次连接。
- `tools/operator_quest_link.py` 在 Qt 后台运行 watcher，提供独立手动 repair。不会占用或替换遥操作 job。
- `tools/operator_panel.py` 启动时拉起 watcher；“重连 USB”在会话运行时仍可点击。`operator_studio.py` 显示 USB / HTTPS 状态。
- `tools/operator_session.py` 在等待手柄输入前和等待期间检查连接。没有自动进入 WebXR、自动发手柄数据或自动恢复运动。
- `quest/server.py` 和 `quest/index.html` 未修改。

JAKA：

- 新增 `tools/operator_arm_power.cpp`，只使用厂家 C SDK 的查询、`power_on`、`enable_robot`；无 Servo、EDG 或运动目标接口。
- `tools/build_operator_arm.sh` 构建到 `.cache/operator/arm_build/v3_arm_power`。`START_OPERATOR.sh` 在缺少或源码更新时构建该组件。
- `tools/operator_arm.py` 负责配置参数和 Qt 异步进程，UI 增加“读取状态”“打开本体电源”“机器人使能”。实际动作须选择真机、勾选现场准备，且没有其他 V3 控制会话。读取状态不需要勾选现场准备。
- 原生组件取得 `.cache/operator/control.lock`，检查报警、急停、碰撞、限位、Servo、拖动、程序、运动队列、静止关节反馈、模型限位、TCP1、负载、碰撞保护和控制柜参考 FK；命令后读回电源/使能状态。已有目标状态时不重复下发设置。
- `--hardware check` 是只读完整前置检查，不调用电源或使能。`status` 只读当前状态。命令行接口默认不运行，必须显式 `--hardware`。
- 更新 `src/v3_moveit/config/payload.json`，保存本轮读回来源、SHA-256 和用户确认。执行 `cmake --install build/v3_moveit` 同步 install，源和安装文件逐字节一致。

## 测试与证据

总目录：`/home/gq/projects_lgq/V3_moveit/artifacts/v3_quest_arm_start_20261115/`。
总记录：`verification.json`。修改前备份在 `before/`。

- 新原生组件编译通过。
- 上位机完整回归 79 项通过，`operator_tests_host.log`。首次沙箱运行因本地 UDP socket 禁止而失败，主机重跑通过。
- Quest 专项 6 项通过，`quest_tests.log`。
- 最终 JAKA 专项 8 项通过，`arm_tests_final.log`。用独立假 SDK 编译测试电源和使能分离、幂等、未上电拒绝、报警/急停/占用/反馈/TCP/负载/型号错误拒绝、SDK 错误传播；检查真实二进制不导入运动或 Servo setter。
- 最终 `tools/verify_offline.py` 21 项通过，`verify_offline_final.log`。FK 65 组，最大误差 `1.5e-15 m`、`2.03e-15 rad`。`Read-only source identities checked: 0` 不代表核验了只读来源身份。
- 最终配置 `tools/verify_ros.sh` 通过，退出码 0，`verify_ros_synced_payload.log`；仅仿真。

ROS 命令：

```bash
env -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH -u PYTHONPATH -u LD_LIBRARY_PATH -u ROS_PACKAGE_PATH PATH=/usr/bin:/bin bash tools/verify_ros.sh
```

真实设备只读及恢复验证：

- `tools/quest_usb_probe.py` 在电脑运行 TLS 客户端，通过 `adb shell nc` 从真实 Quest 的 `localhost:8443` 端请求页面。返回 HTTP 200、V3 页面身份正确。记录 `quest_headset_https.json`。
- 无 V3 控制会话时故意删除 reverse，watcher 约 `3.026 s` 恢复；恢复后头显端 HTTPS 再次通过。记录 `quest_watch_recovery.json`。未启动 WebXR 或机器人运动。
- `arm_full_readonly.jsonl` 为既有只读探针用当前 SDK 重新编译后的实机读数；控制柜当时电源=1、使能=1、报警=0、急停=0、Servo=0、拖动=0、程序=0，TCP1=[0,0,200,0,0,0]，碰撞等级=5。
- `arm_model_tcp_check_synced.jsonl` 为同步负载后的 `operator_arm.py --hardware check`，`ok=true`、断开返回 0、运动命令和 Servo 使能调用均为 0。
- `gui_live_readonly.json` 通过真实 Panel 控件读取控制柜、显示 Quest 在线状态；现场准备未勾选，上电/使能按钮保持禁用。截图 `devices_live_status.png`。

未完成的物理验收范围：没有在实机上执行断电再上电或去使能再使能；机器人本来已上电使能，本轮只做实际查询和前置检查，setter 的状态转换用假 SDK 验证。没有实测用户佩戴头显后的 WebXR 位姿、Grip 跟随或真机遥操作。

## 当前运行状态与下一步

已正常关闭旧 V3，运行 `START_OPERATOR.sh --page devices` 打开新版，默认仿真。最后观察到上位机 PID `118931`，Quest watcher PID `118981`，HTTPS server PID `77073`；这些 PID 只代表当时状态，下次需重新核对。最后界面确认新按钮存在，显示 USB / HTTPS 已就绪；reverse 存在。没有遗留 `v3_arm_power` 进程。

用户可在设备页切换“真机 · JAKA S5”、勾选右侧现场准备，然后分别点击本体电源和机器人使能。已开启时不会重复设置。

负载和站点配置已改变，旧的完整实机验收记录不能冒充当前版本通过。当前软件回归通过；当前版本 Quest 60 秒仿真检查及完整真机接入仍由原有“检查与验收”流程执行。本轮没有改写或放宽这些放行条件。后续若继续实际遥操作，应让用户佩戴头显、进入透视模式并按现有流程完成，不得用合成输入冒充现场结果。

如 DHCP 再改变本机有线地址，需重新核对 `site_ubuntu.yaml` 的 EDG 地址；本轮没有配置静态网卡地址。

前一轮灵巧手免密码和触觉面板修改保持有效，具体见 `2026-11-15_01a1de7f-8ae6-7c22-9306-4e5c24ba3c79_hand_connect_result.md`。不得把前一轮 DH116 实机验收当成本轮 JAKA 验收。本文已按 Humanizer-zh 校对，保留失败记录、用户确认和测试边界。
