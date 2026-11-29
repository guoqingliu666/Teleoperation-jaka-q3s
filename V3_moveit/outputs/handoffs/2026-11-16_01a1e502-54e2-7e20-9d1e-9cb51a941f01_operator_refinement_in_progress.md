# V3 工作台功能精修交接（2026-11-16，01a1e502-54e2-7e20-9d1e-9cb51a941f01）

当前任务尚未完成。保存交接后继续修复，无需用户另开聊天。

## 当前用户目标与验收

1. 最大问题：当前连“启动仿真遥操作”都失败，更无法完成真机接入。必须查清并修复实际启动路径，不能只跑单元测试。
2. 设备连接页 JAKA S5 卡片采用简洁的苹果风格。增加主动连接按钮，按钮反馈连接状态；确有占用时按钮红色显示“被占用”。电源、使能状态直接放在各自按钮内，去掉上方重复小字。
3. 解决状态卡片过一会变黑显示待机、必须手动读取才恢复的问题；主动连接后应持续更新状态。
4. 遥操作页点击“读取 TCP / 负载”时，在按钮下方弹出信息框显示数据，取消常驻读数行。
5. 用户手机上的 JAKA 上位机能连接并控制“2 号 S5”；不能由此臆测 V3 连接失败必是占用，也未授权远程运动机器人。

## 项目约束

当前目录 /home/gq/projects_lgq/V3_moveit，无 .git。AGENTS.md 已重新读过。Ubuntu 24.04 / ROS2 Jazzy。V2_servo、QuestPoseBridge、历史 Windows 启动器只读。默认 fake，hardware 必须显式选择并通过模型、反馈、TCP、状态检查。SDK/控制/协议/模型改动须跑 tools/verify_offline.py，有 ROS 须 tools/verify_ros.sh。不派子代理，用户没有授权。持续中文进度更新。实机测试与仿真分开报告。

## 上一轮已完成（现有代码基础）

- tools/update_hand_mount_20261116.py 从 JAKAS5-Hand-model-SW/（11.16）手臂.SLDASM 的 CRC 校验组件 XML 导出安装变换。66 组件中末端 58 个整体旋转约 90 度；机械臂 8 个未变；更新 31 个 DH_ 显示/碰撞 origin，保留既有网格及配准，并非原生曲面重导出。
- 来源 SHA256 da5aeb91e873c3f5b8d7c45e20db93c2c11c882b2f58901640e662ad62d82635。控制 URDF SHA256 4c932ac153cd3ca6ca3a114e33a795322057ee49eb9a0422352dc534e616d0f6；默认 TCP1 显示 SHA256 61f6fac1bdbf574dbbb01e60b26fb9268b0b15051505514abdddcca1fd7e1dce。证据 reference/hand_mount_20261116/。
- src/v3_moveit/v3_moveit/tool_config.py：tool_values/pose_matrix/apply_tool；从基准 TCP [0,0,200,0,0,0] 转换 tool_mount 和 metadata tcp_home，保留关节运动学。
- tools/operator_arm_power.cpp 增加 status/check/power_on/enable/select_tool/refresh_payload，返回 status/tooling/error/result JSON；读取完整精度，select_tool 在静止和无占用时 set_tool_id，再回读；从不 set_payload、发运动/Servo。单次进程结束即断开 SDK。
- tools/operator_tooling.py：mismatch/recovery/validate_snapshot/save_readback；atomic 更新 src/v3_moveit/config/payload.json 并保存 artifacts/tooling_updates/ 前后配置和原始回读。失败不保存，保留配置变更门禁。
- tools/operator_arm.py PyQt QProcess 调上述助手；tools/operator_panel.py、operator_studio.py 增加工具条、常驻读数、提示框。今次用户要求精修这些 UI。
- JakaSystem 已从参数校验所选工具、TCP 和 payload，而非写死 TCP1。bringup.launch.py 使用 apply_tool；从 payload_config（默认 V3_PAYLOAD_CONFIG）读取运行配置，operator_ros.sh 设置为源目录的 payload.json，避免安装副本过时。
- readonly 预检 artifacts/hardware_preflight_readonly.cpp 已读取当前工具 pose；reanalyze_hardware_readonly.py 已核对动态工具并用转换后的 FK。
- site_ubuntu.yaml 的 edg_client_ip 已从 .32 修为 192.168.110.36，依据本机 ip route get 192.168.110.224 的 enp11s0 prefsrc .36；默认 runtime.yaml 仍有 .96，站点覆盖生效。机器人目标为 192.168.110.224。
- tools/operator_xr/server.py 在 /xr/model 看到 display.urdf mtime 改变时重导出；页面需刷新。START_OPERATOR.sh 每次重建 display.urdf。

上一轮验证：colcon 普通安装 build/install（不要 --symlink-install，既有目录会冲突）；21 项离线、123 项 operator 测试、31 项 native lifecycle、完整 verify_ros.sh 功能检查、Chromium 合成双眼/输入回归通过。ROS 有既有 MoveGroup SIGINT 退出 -11 告警，功能报告通过不等于全干净退出。日志 artifacts/*_20261116.log，汇总 artifacts/model_tooling_20261116/result.json。没连接机器人、没做新实机验收。

上一轮空闲工作台通过正常 X11 WM_DELETE_WINDOW 关闭后重开，空闲 VR 服务重启，HTTP 模型哈希已核对；当时新 GUI PID 42478，仅历史参考。工具 .tmp/reload_operator_20261116.py 包含安全检查和 X11 关闭逻辑，但不要不检查现状就重复执行。外部 QScreen 截图全黑，不作视觉证据；Qt preview 布局截图和真实 RViz scene_pixels.bin 解码图可用。

## 本轮最新事实与根因（新请求尚未修改代码）

- 用户已成功用新增按钮校准刷新了负载。现在 payload.json：mass 2.2524310740921463 kg，CoG [-11.531157260634972,-4.866724134676426,63.995698264012205] mm，tool_id 1，来源 artifacts/tooling_updates/20261117T020008_114237Z/capture.jsonl。这是真实用户改动，保留，不回滚到上一轮值。
- 当前 .cache/operator/panel_session.log 仅报：OP {"message":"artifacts/ros_smoke_pass.json: Simulation report does not match current source_digest","error":true}。
- 最近会话 artifacts/operator_sessions/20261117T032251_296203Z（用户时区仍 11/16）、20261117T025831_764608Z 等。
- tools/verify_offline.py source_digest() 对整个 src/v3_moveit 全字节（包含 payload.json）+ vendor/jaka + quest 做哈希。用户仅刷新校准值导致 software 报告失效；tools/operator_session.py execute() 无条件 validate_reports(ROOT,source_digest())，所以 fake 和 hardware 同时被拦住。上一轮未解决此架构问题，现在必须修复。
- tools/operator_studio.py studio_tick() 约 270–300 行：arm_control.state 仅 30 秒内视为在线，超时直接返回 idle，这正是卡片变黑。arm helper 单次读断开，没有主动连接/持续状态功能。
- tools/operator_panel.py arm_action 只允许 hardware 模式；无 site 时阻止所有非 status 操作。电源/使能按钮用固定文字，状态小字在 arm_power_status。
- 用户图片卡片看起来用深色主题，绿底表示旧 health=ok。遥操作读数两行常驻，需替换为按钮下方 popover。
- vendor/jaka/include/jkerr.h 官方码：ERR_COMMUNICATION_ERR=-3（无法连接，不足以判定占用），ERR_PROGRAM_IS_RUNNING=-10，ERR_EDG_RUNNING=-58。没有通用“另一个手机连接即占用”的错误码；应基于本机控制锁、Servo/程序/拖动/队列等确切证据标红占用，普通连接失败不得一概标为占用。SDK 类型 RobotStatus 有 is_socket_connect，但当前用 RobotStatus_simple。

## 计划与未做工作

- 先分开“软件版本/仿真证据”与“动态校准”的校验。建议 source_digest 对 payload 的 mass/cog/来源元数据不再敏感，但保留 TCP 几何变化的检查；或独立 software/config digest，确保真机最新预检仍严格绑定实际 payload/TCP。不直接伪造历史报告的新哈希，不将旧实机验收标为当前通过。需要覆盖“刷新 payload 后 fake 可启动”的回归。
- 真机报告与验收现状：operator_session.validated_hardware_report 比较 package_sha256+script SHA+site SHA+原始 capture SHA。hardware_current_preflight 的 INPUTS/evidence 已包含 payload 完整 SHA；commissioning_prerequisites 依赖 hardware_hold prerequisites。若软件哈希排除动态项，要补硬件配置身份，防止旧实机结果跨新配置错误复用。可只把质量/CoG排除软件版本，tool_id/tcp pose 继续影响几何身份；具体还需设计。
- 主动连接可以选持续 SDK 监视进程，或显式连接后定时短读；必须释放/协调 control.lock 与真机启动，避免自己占用阻止接入。持续监视应支持取消、无运动、断线清楚显示，不能只将旧值永远标在线。后台刷新不要反复弹载荷提醒，也不应导致主启动按钮周期性禁用闪烁。
- JAKA 连接、电源、使能按钮统一状态样式，电源已开/机器人已使能直接按钮显示。隐藏重复状态小字。卡片状态不再基于 30 秒单次快照变黑。
- TCP/load popover 应锚定读取按钮下方，支持等待/失败/当前与配置值、明确单位，点外关闭，适配深浅色及 1240x800；原数据不丢。
- 仿真路径实际验证，不能只 validate_reports。可 isolated domain/ports + synthetic Quest 测试操作者 session，避免生产 UDP 5006 或真机调用。旧 verify_ros 本身只证明 bringup，不覆盖此 source gate 问题。
- 适当时可只读连接用户当前机器人以诊断，但不能自动 power/enable/Servo/motion，也避免抢占用户手机；本轮尚未连接。

## 测试/环境与后续命令

/usr/bin/python3 -B tools/verify_offline.py
/usr/bin/python3 -B -m unittest discover -s tools -p 'operator_*tests.py'
bash tools/build_operator_arm.sh
bash tools/operator_ros.sh colcon --log-base log build --base-paths src --build-base build --install-base install --event-handlers console_direct+
env -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH -u PYTHONPATH -u LD_LIBRARY_PATH -u ROS_PACKAGE_PATH PATH=/usr/bin:/bin bash tools/verify_ros.sh
/usr/bin/python3 -B tools/operator_xr/browser_check.py

sandbox 不允许 socket；本机 HTTP/UDP、DDS、浏览器测试须 exec_command sandbox_permissions=require_escalated，auto-review 先前批准。无需向用户重复申请常规仿真权限。不要将 socket PermissionError 当成产品错误。Qt offscreen 可跑 UI 单元测试/截图，无 xvfb-run，xprop 可用，DISPLAY=:0。实际桌面截图黑色；可用 in-process Qt preview 和只读最新 scene_pixels.bin 做视觉检查。
