# 明暗开关、推动模型与压力波形：进行中检查点

本轮用户要求：修复会话控制与明暗主题首帧不一致；把明暗条改为苹果式点击开关并保留动画；灵巧手页加入官方推动模式对应的可拖动三维模型，同步位置条；去掉遥操作右侧五指触觉；下方触觉热力图去除重复数值，手图移右放大，增加压力分区、合力箭头和高刷新波形。任务尚未交付，保存后继续。

唯一开发目录 `/home/gq/projects_lgq/V3_moveit`，已读 AGENTS.md。没有子代理。未启动硬件、没有新实机动作。新的上轮记录已核对：`2026-11-15_01a1df8d-eec6-72b3-af27-8685543ec565_quest_workbench_result.md`，以及灵巧手连接/触觉移位和已保存验收记录。不能退回 11 月 14 日布局：现在触觉已在遥操作下方，手页「连接」自动走检查后使能流程，CAP_NET_RAW 原已安装；已保存 JAKA 验收必须保留。控制版本/模型安装要求不变。

## 已改代码

- `tools/operator_theme.py`：新的 52×30 点击明暗开关，继承 QAbstractButton，键盘可用，180 ms 动画。保留 `brightness` 属性和 setValue/value 接口用于旧截图脚本，但不是滑条。
- `operator_studio.py`：替换开关，动画驱动现有全局颜色混合，brightness 存整数；显式给 session_controls 主题；`operator_panel.py` 在接入控件创建后再次应用主题。删除右侧 TactileColumn 的实例与 tick 更新；保留原下方示波器/触觉切换。
- `tools/operator_hand_model.py`：独立三维手，来自 `/opt/lhandpro/model/DH116` 的原 STL/YAML，已复制到 `tools/operator_assets/dh116_vendor/model`，manifest 逐件记录 SHA256。17 个部件，官方白银/黑垫色，推动时关节粉色、选中蓝色。采用官方 YAML 层级、驱动轴、方向/耦合和厂家 60/30/80/80/80/80 度当量换算。未修改控制 URDF 或共享桌面/VR 显示模型。
- `operator_hand_workspace.py` 左侧增加 HandModel，右侧保留控制滑块/方案。真实 GL 表面拾取，屏幕投影导数把拖动转换为有界单轴目标，最多约 30 Hz 下发，经原 `apply_manual_joint` 和原生控制器；纯预览不发送。`operator_grasp.py` 同步目标滑块及模型、读真实反馈更新模型、禁用/停止取消拖动。
- 依赖：现有 PyQtGraph 0.13.4；新 PyOpenGL 3.1.10 安装到工程 `.cache/operator/python`，未改系统 Python。`create_view` 按 Qt 平台选 GLX/EGL，避免 Wayland 桌面上的 xcb 窗口被 PyOpenGL 错选 EGL。初次实际渲染因此失败，后续 GLX 测试通过；不能再用初次空白截图。
- `operator_pressure_hand.py`：厂商手图上显示真实通道强度分区、中心和合力箭头。通道坐标来自厂家 SDK。图上手指区域是显示配准；分区不能宣称毫米级位置或精确物理接触轮廓。局部合力向量通过斜投影展示法向分量；无效切向方向不伪装成 0 度。悬浮说明每个通道数值及局部坐标。
- `operator_tactile_plot.py`：直接使用 PyQtGraph，deque 有界 12000 样本/30 秒，原样保留峰值；显示使用 peak 降采样、clipToView、最多 120 Hz 定时绘制；5/10/30 秒视窗，合力/法向/切向/通道峰值选择和暂停。重复样本不重复加入，超过 80 ms 的采样间隙插 NaN，不连成假曲线。通过 GraspConnection 新 tactile_sample 信号取得每一条真实触觉样本，和 UI 刷新分离。
- `operator_tactile.py`：热力页左波形右手图，删除重复数字，只留详细数据页；压力必须同时有合法坐标、归一化单位和新鲜帧，缺失不画。压力显示 0–100%，法向/切向力仍为 N。设置说明通道分区和局部投影边界。
- `tools/dh116_native/grasp_service.cpp`：保持 format=0、传感器顺序、控制安全逻辑不变。SDK 初始时获取一次各指通道坐标，在当前 0x40 触觉帧解码后附加 `pressure`、`pressure_xy`、`pressure_unit=normalized`。没有调用传感器复位、零位或新的运动命令。

## 已查证资料与实测（离线）

厂家 SDK 手册：`get_finger_sensor_pos` 返回归一化局部坐标；默认 format=0 手指压力为无量纲归一化值，掌心为 N。不能给手指通道强度标 N。

真实 SDK 离线探针读到各指 5/9/9/9/5 个通道；0x40 六段每段 30 字节，手指通道值等于相应原始字节 /255。结果在 `artifacts/operator_hand_refine_20261115/tactile_probe.log`。正式测试 `tools/dh116_native/tactile_channels_tests.cpp` 编译运行通过，日志 `sdk_tactile_tests.log`。无套接字或硬件连接。

已浏览主项目及官方文档：
- https://github.com/pyqtgraph/pyqtgraph
- https://pyqtgraph.readthedocs.io/en/latest/api_reference/graphicsItems/plotdataitem.html
- https://pyqtgraph.readthedocs.io/en/pyqtgraph-0.13.4/api_reference/3dgraphics/glviewwidget.html
- https://pypi.org/project/PyOpenGL/3.1.10/

## 测试状态（仍需收尾）

证据目录 `artifacts/operator_hand_refine_20261115/`，旧代码 `before/`。

- 原工作区 14 项通过，`workspace_tests.log`。
- 新 `operator_hand_refine_tests.py` 8 项第一次有一个测试数错：17 个模型部件误写成 18；断言已改为 17，需确认完整回归中的最终结果。其他 7 项通过，包括主题首帧、点击后主题、压力验证、峰值/缺口、合力、拖动预览与限制。
- 原生构建成功，`native_build.log/.exit=0`。**重链接已清除 `v3_dh116_grasp` 的 CAP_NET_RAW，尚未恢复；交付前必须恢复原来仅此二进制的能力，不能悄悄退回反复认证。原 `v3_dh116_feedback` 没重链接。** 用户先前明确允许安装此能力，恢复必要属性不扩大权限。
- 正在运行的完整 Qt 回归和 ROS/离线回归刚启动，日志 `operator_all_tests.log/.exit`、`verify_ros.log/.exit`、`verify_offline.log/.exit`。检查实际退出状态，不能预先写通过。
- 新实际 Qt/OpenGL 检查 `tools/operator_hand_refine_visual.py` 使用 Panel(preview=True)，无真实连接。第一次因 PyOpenGL 错选后端失败；指定 GLX 后成功，真实拾取轴 2（零基）并拖到 2500，滑块同步，hardware_connections=0、motor_commands=0、gl_valid=true。
- 第一次成功截图的模型过暗且取景裁切，下方图表也略出视口，不能交付该版。已换自定义照明，按画布比例调整相机距离，把下方触觉激活时的上方场景最低高度从 350 改为 270。最后又启动了不带 PYOPENGL_PLATFORM 覆盖的实际预览，日志 `visual_host_final.log`，等待核对。
- 合成波形首次测量约 3–5 ms/次，初次报告 source_hz 把截图时间算进去，已修正 elapsed 计算，需读取最终报告。合成数据明确在图上标注，不能叫实机性能。

## 继续工作

1. 检查最后预览的退出码及 `vendor_model_open.png`、`vendor_model_pose.png`、`tactile_synthetic_light.png`、dark/small 图。保证模型不裁切、颜色像厂家，压力图/波形不超卡片。真实 GL 选中和拖动保持可用。
2. 收取全部工作台、离线/ROS 回归结果，修复真正失败。ROS 已有 MoveGroup SIGINT 退出崩溃 `fully_clean_passed=false` 仍须单独如实记录。
3. 完成高刷新基准，报告来源采样率与显示刷新率的区别；检查无重复/漏掉原始样本。新模块没有实机动作/触觉接触精度验收。
4. 恢复编译后丢失的原 CAP_NET_RAW，仅 `.cache/dh116/build/v3_dh116_grasp`，读取确认。不要改 AppArmor 或 sudoers。若审批拒绝，按开发规则明确报告原话与被拒操作；不要反复无依据申请。
5. 完成正式交接/使用记录；当前正常主工作台未重启，不要结束未知硬件会话。最终给真实离线截图和测试边界；精确物理接触范围仍缺厂家标定，不能靠插值外观冒充已实现精度。

本文按 humanizer-zh 核对完成状态和证据边界。保存检查点后继续当前任务。
