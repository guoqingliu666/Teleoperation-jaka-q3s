# 第三方组件与来源

本发布保留仓库既有 LICENSE；第三方代码、二进制、模型各自保留原权利与许可，
不能把顶层 MIT 说明理解为重新授予所有厂家 SDK/模型的许可。

| 内容 | 来源与说明 |
|---|---|
| `vendor/jaka`、S5 参考模型 | JAKA 厂家 SDK/模型的已有工程快照；来源及哈希见 `reference/source_manifest.json`。二进制仅适用于 Linux x86_64；使用和再分发遵守厂家条款 |
| `vendor/dh116/DH116-R000-A1` | DH116 厂家关节模型快照，和 V3.1.0 仓库中模型一致；不含真实接触/触觉仿真 |
| `vendor/dh116/hand_control_interfaces`、`hand_control_service` | 厂家 ROS 消息/驱动及工程适配；原 LICENSE 随目录保留，变更见 `reference/dh116_feedback_adapter.patch` 和来源 manifest |
| `vendor/dh116/*/lib`、`sdk_20261031` | DH116 厂家库；保留厂家约束，不宣称由本工程授权 |
| SOEM | 原 LICENSE 在 `vendor/dh116/soem/LICENSE.md` 及驱动的 `src/SOEM/LICENSE.md` |
| MoveIt Servo 摘取/观测适配 | 代码头部保留上游版权/许可；主体由 ROS Jazzy 软件源提供 |
| PyQtGraph 0.13.4 / PyOpenGL 3.1.10 | 随附官方 Python wheels，许可和元数据在 wheel 的 dist-info 中；只安装到工程缓存 |
| ROS 2 / MoveIt / ros2_control / Ruckig / Qt | 安装脚本从 Ubuntu/ROS 软件源安装；版本输出到 `artifacts/installed_versions.txt`，遵循各上游许可 |
| ros2-apt-source 1.2.0 Noble | ROS 官方 apt 源配置包，沿用 V3.1.0 已发布文件；不是完整离线 ROS 镜像 |
| ZED SDK | 可选下载脚本，遵守 Stereolabs 下载及许可条款；核心发布包不包含 GPU 驱动、整个 CUDA 环境或相机序列号校准 |

原始 CAD 装配及模型导出参考在 `reference/`。原始厂商资料缺少明示许可的部分，
本项目不额外赋予商业再分发权；需要时向对应厂家核实。
论文机制、S5 推导及工程扩展分别记录在 `docs/partitioned_singularity.md`。
