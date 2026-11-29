# V3.2：安装一次，一键启动仿真遥操作

适用 Ubuntu 24.04 **x86_64 桌面版**、ROS 2 Jazzy、Quest 3/3S 右手柄。
从 [V3.2 Release](https://github.com/guoqingliu666/Teleoperation-jaka-q3s/releases/tag/V3.2)
下载 `V3.2-ubuntu24.04-amd64.tar.gz` 与 `SHA256SUMS`。
这是可重新构建的源码包，包含 S5/TCP/手模型、SDK、厂家接口及界面 Python wheels；
系统 ROS/Qt 依赖需要联网从 Ubuntu/ROS 软件源安装。建议至少 10 GB 可用空间。

```bash
sha256sum --ignore-missing -c SHA256SUMS
tar -xzf V3.2-ubuntu24.04-amd64.tar.gz
cd V3_moveit
bash INSTALL_UBUNTU.sh
```

配置只需上面最后一个命令：自动配置 ROS 软件源、安装缺少的依赖、构建控制/显示/手接口、
运行离线检查并创建应用菜单入口。系统包安装时输入本机 sudo 密码；构建不以 root 运行。
工程可放在任意可写目录；不要用旧机器复制来的 build/install/cache 替代构建。
命令失败时会停止并保留日志，不会把失败当作安装完成。

首次 Quest 配对需本人在设备上完成：开启开发者模式，用 USB 数据线连接电脑，在头显中
允许 USB 调试（可选择始终允许）。安装后执行：

```bash
bash START_TELEOP.sh
```

也可在 Ubuntu 应用菜单点击 **V3.2 仿真遥操作**。程序选择 fake、启动工作台及会话、
准备本地 HTTPS 网页和 ADB 端口转发。在 Quest 浏览器打开 `https://localhost:8443/`，
首次访问核对地址并接受本机自签名证书，点击进入透视模式并允许 XR。
松开右侧 Grip 和 Trigger，等头显提示就绪：握 Grip 移动机械臂模型，Trigger 控制手模型；
松 Grip 暂停，按右摇杆或工作台“停止”结束。超过就绪等待时间时，完成头显准备后点击工作台“启动仿真遥操作”重试。
USB 授权、证书确认和 XR 权限是设备端交互，软件无法替用户点击。

`bash START_OPERATOR.sh` 只打开工作台；`bash RUN_SIM.sh` 只启动 ROS fake 后端。
无 Quest 的开发测试用 `tools/ros_smoke.py` 等合成输入测试，不代表真实手柄验收。

## 真机与可选设备

一键入口始终选择仿真，即使上一次用过真机。使用 JAKA S5 真机须在工作台显式切换，
核对 `site_ubuntu.yaml` 的机器人 IP、电脑 EDG IP，以及当前工具/TCP/负载、场景、限位和反馈，
完成现场准备与既有验收。包内站点值是原实验台配置，不能当成其他实验台的有效配置。
本次发布没有进行真机测试；历史版本的实机验收不覆盖本版。

| 设备/功能 | 核心包是否必需 | 配置入口 |
|---|---|---|
| Quest USB / S5 与 DH116 模型 | 是 | 安装脚本自动准备；Quest 首次授权见上文 |
| JAKA S5 实物 | 否 | `site_ubuntu.yaml`、工作台现场准备与验收 |
| DH116 EtherCAT 实物 | 否 | `config/dh116_ethercat.yaml`，按本网卡配置；[操作说明](docs/operator_hand_visuals.md) |
| C922 USB 相机 | 否 | 工作台“设备连接”，系统 OpenCV 已安装 |
| ZED-M | 否 | 匹配的 NVIDIA/CUDA 环境，再运行 `bash tools/setup_zed_runtime.sh`；厂家 SDK 下载需联网 |
| 手机语音观察页 | 否 | 独立 Voice_control 项目；用 `V3_VOICE_ROOT` 指定其目录。未连接不影响遥操作 |

## 自检、升级与回退

```bash
python3 -B tools/check_distribution.py --built
python3 -B tools/check_distribution.py --verify-manifest  # 未修改发布源码时核验全部文件
python3 -B tools/verify_offline.py
bash tools/verify_ros.sh --servo-only
```

`INSTALL_UBUNTU.sh --no-apt --no-desktop` 用于系统依赖已经安装的隔离构建。
前次失败后可以再次运行安装脚本；apt/构建错误会原样显示。界面日志在 `.cache/operator/`，
会话诊断在 `artifacts/operator_sessions/`，ROS 日志在 `log/ros/`。

新任务分区奇异处理是 **fake 专用实验功能，默认 legacy**；参数、启用和回退方法见
[分区任务说明](docs/partitioned_singularity.md)。切换前结束会话并停稳，再用新配置启动。
保留 V3.1.0 独立解压目录即可回退旧发布；不要在运动中替换文件或控制器。
完整发布边界、证据及未完成项见 [V3.2 说明](docs/V3.2.md)。
