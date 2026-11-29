# 手柄目标姿态轴显示：开发检查点

用户确认 V3 已能遥操作，反馈平移、旋转方向都有问题且跟踪不及时，并要求上位机显示真实手柄目标的位置、姿态三轴和最近 5 秒变色渐隐轨迹，后续还要 VR 立体视野。用户最新更正：“先搞出手柄的目标点姿态轴，然后我看着目标点矫正旋转与平移吧”。当前按此缩小为先交付目标显示，映射校正、延迟优化和 VR 视野留待用户对照目标后继续；不能声称这些已经修好。

唯一开发目录 `/home/gq/projects_lgq/V3_moveit`，遵守当前 AGENTS.md。没有 subagent。前轮验收持久化修复交接是 `outputs/handoffs/2026-11-15_01a1de7f-8ae6-7c22-9306-4e5c24ba3c79_acceptance_persistence_result.md`。

本轮只改 tools 和启动器，未改 src、quest、厂家 SDK、坐标映射或控制限值；当前验收仍有效。真实目标直接订阅 `/v3/hand_target`，不能用机器人当前位置冒充。坐标是 `base_link`，位置显示 mm，姿态为固定轴 XYZ 欧拉角，三维箭头直接由原始四元数生成。

## 已完成

- `tools/operator_target.py`：纯显示历史模型；验证 frame、有限位置和单位四元数、来源时间、Grip 状态。保存最多 750 点，约 60 Hz 上限，只保留 5 秒。松 Grip / 停止 / 输入过期隐藏目标轴；轨迹继续渐隐。重新握持和输入空档另起一段。桥接器同一 tick 的 age_s 可能略小于零，显示订阅接受 -0.01..0.08 秒，未改控制逻辑。
- `tools/operator_audio.py`：现有只读订阅进程新增 PoseStamped `/v3/hand_target` 订阅，深度 1；以 30 Hz 写 `.cache/operator/target_state.json`。原有输入、提示、控制接口不变，没有新增控制发布器。
- `tools/operator_studio.py`：3D 场景下显示目标 XYZ / Rx Ry Rz 和颜色图例，数据过期清空。场景状态带会话起点，防止新会话显示旧目标。
- `tools/operator_scene/target_markers.hpp`：基坐标中的 12 cm 红 X / 绿 Y / 蓝 Z 三轴、中心和 TARGET 标签；20 个年龄色／透明度区间的 5 秒线段轨迹，断握不连线。
- `tools/operator_scene/target_overlay.hpp`：复用 RViz 原生 Arrow / Shape / MovableText，目标轴置顶显示，不被灵巧手遮挡；真实基坐标位置经 RViz TF 转入 world。轨迹仍由独立显示域 91 的 MarkerArray 渲染。
- `tools/operator_scene/main.cpp`、CMakeLists 和 `START_OPERATOR.sh` 已接入显示／增量构建。显示渲染器仍强制 ROS 域 91，控制域 90 不新增发布器。
- 新测试：`tools/operator_target_tests.py`（7 项）、`tools/operator_scene/target_markers_tests.cpp`、`tools/operator_target_visual_check.py`（隔离域 96 的合成目标经真实订阅器、真实 Qt/RViz 渲染）。

## 证据与验证状态

证据目录 `/home/gq/projects_lgq/V3_moveit/artifacts/operator_target_axes_20261115/`，原文件备份在 `before/`。

- 全部上位机 Python 回归 94 项通过，`operator_tests.log`。
- 离线检查 21 项通过，`verify_offline.log`；FK 65 组最大误差 1.5e-15 m / 2.03e-15 rad。
- 原生目标标记测试通过：四元数旋转、基坐标、时间颜色／透明度、到期删除与离合断线。`.cache/operator/scene_build/v3_target_markers_tests`。
- 第一次真实 Qt/RViz 合成输入验证通过，`visual_check.json` 和 target_live / target_released / target_expired.png。发现目标与手重合时部分轴被遮挡，所以增加了置顶显示。
- 置顶显示的最终构建已通过，`build_overlay.log`。中间构建错误（测试初始化括号、getTransform 字符串重载）已修复，不能将中间失败当作当前结果。
- **第二次视觉验证正在运行**：exec session ID `74276`，命令 `bash tools/operator_ros.sh /usr/bin/python3 -B tools/operator_target_visual_check.py > artifacts/operator_target_axes_20261115/visual_check.log 2>&1`。下一步等待完成，查看真实截图确认三轴完整可见；不能现在宣称这一轮视觉验证通过。

## 当前现场和待完成

上次主机检查 control.lock 空闲，未找到 operator_panel / operator_session / operator_audio / renderer 进程，用户似乎已关闭 V3。视觉脚本会临时持有 panel.lock，使用 `.tmp/target_display_*` 独立文件，域 96 合成输入；没有 SDK 或机器人命令。渲染域固定 91，所以正常面板必须关闭，脚本结束释放锁。

1. 等第二次视觉验证完成，查看 target_live.png；必要时修改可读性。target_expired.png 应无目标轴和轨迹。
2. 验证当前 readiness / source_digest 未改变，保留用户已保存验收。此次没有控制代码变化，不应要求重新做现场 60 秒验收。
3. 按实际进程状态打开新版上位机，默认仿真，不自动启动控制。确认真实窗口有目标数值区域。需要新会话的 operator_audio 进程才能产生新目标文件。
4. 记录最终证据和交接，明确本轮没有实机运动验证；映射校正、延迟优化和 VR 立体显示尚未进行。

最后向用户的进度说明：目标坐标、姿态轴和 5 秒轨迹已接通，94 项回归通过；正在修正目标与灵巧手重合时遮挡三轴的问题。

本检查点按 humanizer-zh 规则校对，保留完成／未完成范围与实际测试结果。保存后继续当前任务，不要求用户另开聊天。
