# Quest 三维工作台与模型来源核对

本轮已实现并启动 Quest 三维工作台，沿用 `https://localhost:8443/`。真实 Quest 的 localhost 端已成功读取新版页面、模型、渲染脚本和健康接口。浏览器合成双眼验证通过；尚未由用户佩戴头显观察实际立体效果、头部追踪和帧率。本轮没有启动机器人、连接机器人 SDK 或发送硬件命令。

唯一开发目录仍为 `/home/gq/projects_lgq/V3_moveit`。本记录是交付检查点，不表示发生了上下文压缩，中文已按 Humanizer-zh 校对。

## 用户目标、约束和最新补充

用户要求接着完成 VR 视角，因为旧 Quest 页面只有透视背景和手柄数据。接续时已读最新交接 `outputs/handoffs/20261115T140926084866Z-30b874be0dbb.md`、当前 `AGENTS.md`、桌面目标轴及验收持久化交付记录，核对实际文件和测试记录。工程不是 Git 仓库。

本轮用户随后要求核对：VR 与上位机必须使用同一个模型，来源为 `/home/gq/projects_lgq/JAKA-S5_开发资料_2026-09-07/整合模型/（11.13）手臂.SLDASM`。这条是当前模型来源要求；不要只凭外观宣称一致，也不要无依据重新导入已经验证的安装变换。

继续遵守：V2_servo、QuestPoseBridge 和现有 Windows 启动器只读；默认仿真，硬件须显式选择并完成原有检查。本轮没有调整输入方向、控制限速、碰撞保护、TCP 或负载。当前已确认负载仍为 `2.3559050227468306 kg`，重心 `[-19.848525922050154, 0.41052589707940568, 63.240459071223178] mm`。

## 模型核对结果

VR 与桌面 RViz 均读取同一份 `.cache/operator/display.urdf`，SHA-256 均为：

`a03938346723172f80c37c4309fff8be54fafc335d44af76c64664e57593f172`。

用户指定 SLDASM 的当前文件与 `reference/hand_mount_20261113/source.SLDASM` 逐字节一致，SHA-256 为：

`a5649dd29e39537e366f18b78c47040aee90ba0237a09fab74dcb5d54b96bc22`。

已重新读取源文件的原生组件 XML，校验 CRC、66 个组件和保存快照；只读运行 `tools/update_hand_mount_20261113.py` 通过。控制模型仍为 `4fb8952562f4fd96b4508a0f77ef826a0b2645ae846a17a452499f39df3a08cc`。8 个机械臂／TCP 关节元素、29 个机械臂／安装件 visual 与显示模型一致；显示掌部安装矩阵相对既有 11.13 导入记录的最大数值差约 `2.02e-14`。

必须保留这一限定：两端的可动灵巧手沿用厂家 `DH116-R000-A1` URDF 网格，按该 SLDASM 中的 A4 手安装位置配准。已有表面配准记录的截尾平均误差约 `0.214267 mm`，不是本轮新测精度或实物标定。因此可确认“两端使用同一显示模型，11.13 安装变换一致”，不能声称“显示模型逐面复制了 SLDASM 全部原生曲面”。已向用户明确说明。

证据：`artifacts/operator_xr_20261115/model_identity.json`、`assembly_recheck.log`。

## 实现

- 新目录 `tools/operator_xr/`：`model.py` 导出既有显示 URDF 与精确网格白名单；`state.py` 只读既有关节、手和目标快照；`server.py` 组合原 Quest 输入转发器和新增显示接口；`robot.js`、`view.js`、`workbench.js` 负责模型、关节、逐眼绘制、目标轴和轨迹；`index.html`、`style.css` 提供页面。
- 本地 Three.js 固定官方 `r180`，补齐 OrbitControls、LICENSE 与 `manifest.json`，所有 6 个来源文件重新下载并校验。前轮已有 4 个文件与官方下载逐字节一致。模型共 46 个唯一网格、约 470658 个三角形，资源约 21 MiB；加载完成才进入 XR 输入。
- 左右眼使用 WebXR 每眼投影和头部位姿，场景按米制尺寸放在初始水平朝向前方约 1.35 m。场景留在地面参考空间，不跟着头部平移。显示坐标转换 `(x,y,z) → (x,z,-y)` 不参与控制映射。“工作台移到面前”只改变视图。尚未与真实机械臂做空间对齐。
- 接入机械臂关节、可动灵巧手、工作台、TCP、12 cm 红绿蓝目标轴，以及 5 秒变色淡出轨迹。数据超时显示“模型预览”；释放／过期隐藏目标轴，轨迹按年龄消失且不同握持段不连线。轨迹使用有界复用 GPU 缓冲区。
- `quest/index.html` 和 `quest/server.py` 未修改。新版服务直接提取原输入脚本，仅以逐处匹配方式接入 WebGL2、绘制和显示生命周期钩子。包生成、原坐标转换、限频、可见性、Grip／摇杆、积压退出和 UDP fanout 均复用原实现。钩子不匹配时服务拒绝启动。单元测试逆向撤销钩子后，脚本与原版逐字一致。
- 渲染异常结束输入，参考空间 reset 结束会话。新渲染仍会占用浏览器帧预算，实际 Quest 帧率尚未测量，不把原输入源码不变当作无额外耗时的证明。
- `tools/operator_quest.py` 改为启动新版服务，以 `/xr/health` 验证身份。现有 USB reverse 和 watcher 流程保留。`tools/quest_usb_probe.py` 识别新版页面，支持指定只读资源路径。
- 使用说明：`docs/quest_workbench.md`。

## 测试与证据

总目录：`/home/gq/projects_lgq/V3_moveit/artifacts/operator_xr_20261115/`。
总记录：`verification.json`；原文件在 `before/`。

- `/usr/bin/python3 -B -m unittest discover -s tools -p 'operator_*tests.py'`：102 项通过，`operator_tests.log`。
- 最终 Quest 连接专项 6 项通过，`quest_transport_final.log`；XR 模型／状态／隔离 HTTP、WebSocket、UDP 专项 8 项通过，`xr_unit_final.log`。验证单输入源、150 包双路转发、资源白名单、过期、会话边界和原输入脚本不变。
- `/usr/bin/python3 -B tools/verify_offline.py`：21 项通过，FK 65 姿态最大位置误差 `1.5e-15 m`、旋转误差 `2.03e-15 rad`。`Read-only source identities checked: 0` 不表示核验了所有旧工程来源身份。
- 完整 `tools/verify_ros.sh`：退出码 0，`verify_ros.log`。仅仿真；独立 FixedServo 的历史退出清理问题仍在，`fully_clean_passed=false`，不能描述为所有进程无错误退出。
- `/usr/bin/python3 -B tools/operator_xr/browser_check.py`：最终通过，日志 `browser_pixels.log`，结果 `browser.json`、`browser_relay.json`。使用真实 Chromium/WebGL 与明确标记的合成 XR 运行时，随机 TLS/UDP 端口，不使用生产输入端口。
- 浏览器 FK 两组姿态相对 Python 控制模型的矩阵最大差分别约 `2.78e-16`、`3.33e-16`。两眼分别有图像且像素不同；头部横移后工作台锚点、朝向不变。实际像素开关比对确认目标轴产生可见图像差。断流隐藏目标，停止按钮结束会话，WebGL error=0。
- 合成浏览器输入经真实原转发器送到隔离的机械臂／手 UDP 接收端，最终采集 32 包，两路一致；覆盖既有位置转换、Grip、摇杆停止及不可见时无效输入。未进入真实头显 XR。
- 图片：`desktop_preview.png`、`desktop_target.png`、`desktop_stale.png`、`target_canvas.png`、`stereo.png`、`stereo_head_shift.png`。全部来自桌面／合成显示，不是实机或佩戴头显截图。
- 真实 Quest 通过 `adb shell nc` 从 Android localhost 访问 `/`、`/xr/health`、`/xr/model`、`/xr/workbench.js`，均返回 HTTP 200 并匹配内容标识。服务模型哈希与共享显示 URDF 一致。见 `quest_headset_resources.json`。这只证明资源可达。

完整 ROS 命令：

```bash
env -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH -u PYTHONPATH -u LD_LIBRARY_PATH -u ROS_PACKAGE_PATH PATH=/usr/bin:/bin bash tools/verify_ros.sh
```

开发中失败记录保留：沙箱禁止本地 UDP socket；系统 Node 18 不符合当前 Playwright 要求；最初测试服务器没有 TLS，不符合原脚本的 wss；合成 XR 最初未替换物理 `makeXRCompatible`。这些测试环境问题均已纠正，最终用本机附带新版 Node、TLS、合成 XR 适配和真实 WebGL 通过。

## 验收和运行状态

控制源码摘要仍为 `8dc5c3630007b66baafa4f7e85f3f14ed8beeb6611508d63bf19fe6f67976e06`，与本轮前一致。既有保存现场验收 `accepted=true`，记录 `readiness_final.json`。只读实机前置检查已超过一小时有效期，下次硬件启动仍按原流程重新采集；不能因此要求重复全部已保存的现场验收。

更新服务前取得控制锁，确认没有控制会话。旧纯输入服务 PID `77073` 已正常退出；新版服务最后核验 PID `202227`，`input_active=false`，控制锁空闲，USB 8443 reverse 已存在。见 `service_update.json`、`live_service_final.json`。PID 仅代表本轮核验时刻，后续重新检查。

本轮没有重新打开上位机窗口或启动遥操作。下一次正常启动上位机时会使用新版服务入口。用户在 Quest 刷新 `https://localhost:8443/` 后可进入“三维工作台”。

## 未完成与下一步

1. 用户佩戴 Quest，刷新页面并进入透视三维工作台，确认实际双眼效果、转头／侧身视差、模型尺寸和性能。不要用合成双眼或 localhost 回读代替这一步。
2. 有正常控制会话时再看实时关节、目标轴和灵巧手更新。本轮没有新的物理跟随或停止试验。
3. 用户此前反馈的平移／旋转方向与跟踪延迟仍待对照目标检查；本轮只加显示，未推断根因或修改映射。
4. 若用户要求将显示几何全部改为 SLDASM 原生曲面，需要明确处理现有 A1 可动手与 A4 装配曲面的区别，不能把本轮来源核对当作已经完成该替换。
