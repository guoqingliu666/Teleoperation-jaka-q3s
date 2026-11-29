# 开发者字幕与灵巧手鼠标交互交接

本轮界面开发及离线验证已完成，未连接硬件或发送实机运动命令。用户运行中的工作台未重启；重启后加载新功能。

## 最新要求与约束

用户要求借鉴影视片尾报幕及 LHandPro 右上角蓝色 i 的关于窗口，展示完整软件开发流程，各岗位统一署名「刘国庆」，体现一人承担多个岗位的趣味。用户再次强调苹果公司的优雅风格。

灵巧手页改为右键旋转，左键拖动粉色结构件，并解决拖动动作离散。按当前 AGENTS.md 在 `/home/gq/projects_lgq/V3_moveit` 开发；旧 V3、V2、QuestPoseBridge 均未改。已读上轮 `2026-11-15_01a1dd3d-47c5-7233-bd66-e06e52378fce_hand_refine_result.md` 并核对实际文件。没有 Git 仓库、分支或提交；没有使用子代理。

## 完成内容

- 新增 `tools/operator_credits.py`。右上角蓝色圆形 i 打开非模态开发者窗口，随工作台切换明暗。采用留白、细边框、蓝色点缀及分栏署名，没有电影颗粒或装饰背景。14 章、88 岗位覆盖产品、架构、评审、设计、机械模型、控制、灵巧手、XR、感知、工程、安全、验证、交付、维护，名字均为刘国庆。正文缓慢滚动，有上下边缘渐隐，支持暂停 / 继续、滚轮浏览、从头播放；关闭窗口停止动画，关闭主窗口时同步关闭。制作名单不表示对应测试已全部验收。
- `operator_studio.py` 增加入口、单实例窗口及主题联动。`operator_panel.py` 补齐主窗口关闭时的清理。窗口不阻塞主工作台的停止按钮。第三方框架和 SDK 在页脚单独注明，不把其作者替换为刘国庆。
- `operator_hand_model.py`：左键只拾取 `PUSH_PARTS` 的六个粉色结构件；空白、银色外壳和黑色指垫不再触发左键旋转或关节拖动。右键始终旋转，中键平移，滚轮缩放。失去焦点、按钮释放丢失、模式关闭、禁止操作或页面隐藏时取消拖动，滚轮缩放也结束当前拖动。
- 修正拖动灵敏度：旧代码在接近正对关节转轴的视角下，投影导数约 0.0025 px/eq，1 像素会被放大成约 400 eq；低于旧阈值又突然切换到另一灵敏度。新 `drag_tangent` 给逆投影增益设连续上限，按画布高度确定操作行程，避免该突变。
- 增加约 18 ms 的连续显示响应，8 ms 精确定时器驱动模型与位置条同步，保持单调、不越目标。`previewChanged` 只同步显示；`targetChanged` 沿用最多 30 Hz 的目标流，松开时提交最后目标。保护、速度、电流、轴限位及原生协议不变；预览不下发实机命令。达到目标后定时器停止，未到发送时刻的最后值不会丢失。
- `operator_hand_workspace.py` / `operator_grasp.py` 连接两种更新路径；说明更新到 `docs/operator_hand_visuals.md` 和 README。新增 `operator_credits_drag_tests.py` / `operator_credits_drag_visual.py`。旧 `operator_hand_refine_visual.py` 的模拟鼠标移动补上明确的左键状态。

原始厂家网格、Euler 负角约定、六轴当量换算、控制 URDF、桌面 / VR 的共享显示装配均未改。上轮压力通道图的精度限制仍成立，本轮没有新增压力标定或实机验收。

## 验证与证据

证据目录 `artifacts/operator_credits_drag_20261115/`，修改前主要代码在 `before/`，当前源码摘要在 `source_manifest.json`，汇总在 `delivery.json`。

1. `QT_QPA_PLATFORM=offscreen python3 -B -m unittest discover -s tools -p 'operator_*tests.py'`：最终 114 项通过，23.967 秒，`workbench_final.log/.exit=0`。单独新增 4 项也通过，`unit_final.log/.exit=0`。覆盖非模态、主题、滚动暂停 / 重播 / 清理、投影灵敏度、连续响应、不超调、限频、最终值及取消后不发目标。
2. `python3 -B tools/verify_offline.py`：21 项通过，`offline.log/.exit=0`。
3. `QT_QPA_PLATFORM=xcb python3 -B tools/operator_credits_drag_visual.py`：真实 OpenGL 拾取及明确按钮状态的 Qt 事件检查通过，`visual_delivery.log/.exit=0`。左键空白 / 非粉色结构件不动，右键旋转不产生目标，粉色关节拖动同步，失焦取消且无后续目标，关于窗口非模态。0.9 秒拖动取得 57 次 UI 更新、21 次目标信号；最终食指 4009 eq，输入框与位置条一致。当前默认画布约 39.80 eq/像素，拖动期间绘制帧间隔 p95 17.22 ms。没有硬件连接或实际运动命令。
4. 修改前单独模型渲染已有约 60 帧，`baseline_render.json` 的帧间隔 p95 17.87 ms、姿态更新 p95 0.69 ms。问题主要在投影灵敏度和显示 / 目标信号耦合，不能把本轮写成渲染帧率从低速提升到 60 帧。上述时序只是本机离线测量。
5. `bash tools/verify_ros.sh` 首次失败：Servo generation/scene validation exceeded 6 ms，保护锁定 FAULT。原日志、报告、抓取和最终写入审计保存在 `ros_first_failure/`，总日志 `ros.log/.exit=1`。没有降低阈值或改控制代码。界面测试结束后单独完整复核，`ros_recheck.log/.exit=0`，功能及最终写入检查通过。首次超时根因没有进一步证明，不能把后续通过改写为从未失败。
6. ROS 仍有既有 MoveGroup 退出崩溃记录，`fully_clean_passed=false`；不是全部进程干净退出。首次与 Qt 检查并行时，114 项断言完成后外层退出为 143；顺序运行最终退出 0。正式通过依据是 `workbench_final` 和 `ros_recheck`。

早期两次混合 QTest 与手构造鼠标事件的预览未取得目标，日志 `visual.log` / `visual_retry.log` 保留。改用明确按钮状态的 Qt 事件后通过，并补测失焦取消。没有据此声称曾发生实机故障。早期帧间隔统计还混入了打开字幕后的空闲间隙；最终统计只取拖动阶段。

实际查看了浅色 / 深色字幕、角色章节、片尾和手模型截图。主要文件：`credits_light.png`、`credits_roles_light.png`、`credits_dark.png`、`credits_ending.png`、`hand_drag_light.png`、`hand_drag_dark.png`。

## 保留状态与后续

控制源码摘要仍为 `8dc5c3630007b66baafa4f7e85f3f14ed8beeb6611508d63bf19fe6f67976e06`。本轮末尾 `saved_acceptance()` 只读核对成功，原 JAKA 验收仍有效。DH116 原生二进制未重建，grasp / feedback 的 `cap_net_raw=ep` 均核对保留。本轮没有安装依赖、修改系统权限或使用认证凭据。

用户重启后可点击右上角 i 查看字幕，用左键拖粉色关节、右键调整视角。新的鼠标交互尚未做实机动作验收，不应将离线检查写为实机通过。后续仅在新变更或新故障影响结果时重跑相关测试，不要重做已完成的硬件动作。

本文沿用已读 humanizer-zh 的规则核对，保留失败记录、限定和完成状态；保存后当前任务结束，无待实现的界面事项。
