# V3.2 · Ubuntu JAKA S5 / Quest 遥操作

[下载发布包](https://github.com/guoqingliu666/Teleoperation-jaka-q3s/releases/tag/V3.2) · [一键配置与启动](V3_moveit/QUICKSTART.md) · [验证范围](V3_moveit/docs/V3.2-validation.md)

默认仿真。本次没有实机验收。Ubuntu 24.04 x86_64：`bash INSTALL_UBUNTU.sh`，之后 `bash START_TELEOP.sh`。

# JAKA S5 与 Meta Quest 遥操作

## V3.1.0 · Ubuntu 上位机

V3.1.0 使用 Ubuntu 24.04、ROS 2 Jazzy、MoveIt Servo 和 Quest 浏览器，包含 JAKA S5、DH116、ZED Mini、C922 以及工作站所用的三维模型和配置。2026 年 11 月 19 日，操作者在 2 号 JAKA S5 上完成了第一阶段真机遥操作。

下载 Release 中的 `V3.1.0-ubuntu24.04.tar.zst`，解压后进入 `V3_moveit`，运行 `bash INSTALL_UBUNTU.sh` 安装，然后运行 `bash START_OPERATOR.sh` 打开上位机。[下载 V3.1.0](https://github.com/guoqingliu666/Teleoperation-jaka-q3s/releases/tag/V3.1.0) · [首次安装、现场连接与恢复](V3_moveit/docs/V3.1.0.md)

## Windows / Unity 历史版本

这是一套 Windows/Unity/Meta Quest 3S/JAKA S5 的研究工程。`v1.5.0` 在 V1 厂商运动规划路线中加入有界意图接纳、动态轨迹采样、自适应厂商逆解检查和深度 2 圆滑队列；不使用 `servo_j/servo_p`，V2 才研究伺服滤波。2026-09-28 已完成固定中等幅真机验收：启动 TCP 周围 10cm、相对姿态 10°、30mm/s、60mm/s²、5°/s、单条≤20mm/2°；10/10 段、9 次交接、0 次迟交接、0 次断供，操作者确认连续性良好、姿态未卡住，且无报警或异响。更高速度和全范围入口仍标为待验收候选，不能继承本次结论。灵巧手实物开合仍未放开。项目曾发生J4欠压及保护停机，见[安全事件记录](docs/安全事件_20260919_真机遥操作停用与初步调查.md)。

## 下载后复现 v1.5.0

1. 下载 `v1.5.0` 标签或 Release 源码包并完整解压到 D 盘；运行 `验证V1.5文件.cmd` 检查关键源码和 Player。
2. 将 `本机配置.example.cmd` 复制为不提交的 `本机配置.cmd`，填写本机 Python、控制柜 IP、JAKA SDK 和控制器导出的 `usersettings.ini`。
3. 先运行①，确认右手 `TRACKED` 且模型来自新鲜的实测关节；再运行②，先做“中等幅同参数只读预检”。
4. 现场净空、急停可触及、机械臂静止无报警且已由操作者上电使能后，使用“V1.5已验收中等幅跟随（10cm/10°）”。不要把旁边的 150mm/s 全范围候选当作已验收入口。

完整依赖、验收边界和停止条件见 [v1.5.0 下载与复现](docs/v1.5.0_下载与复现.md)。

## 下载后复现 v1.0.0

1. 下载仓库的 `v1.0.0` 标签或 Release 源码包，完整解压到D盘目录；不要只复制两个CMD。
2. 仓库已包含现场验收所用的 `Player_通信修复` Windows构建。JAKA厂家SDK不随仓库再分发，需使用现场已有的匹配SDK。
3. 先双击`验证第一版文件.cmd`，确认关键Player与控制文件哈希一致。
4. 把`本机配置.example.cmd`复制为`本机配置.cmd`，填写Python解释器、控制柜IP、JAKA SDK目录和控制器导出的`usersettings.ini`路径。
5. 安装`Python/requirements.txt`；先双击①并确认HUD显示`TRACKED`和新鲜的实测关节反馈，再双击②。
6. 首次恢复只做“只读通信检查”；确认Tool 1、用户坐标系、负载、限位、急停与扫掠空间和验收现场一致后，才进入100mm/s正式六维模式。

这保证GitHub下载包具备与本次验收一致的自有源码和Windows Player；控制器固件、厂家SDK、Quest/OpenXR运行环境与现场配置仍属于外部依赖，版本不匹配时不能声称复现成功。详见[第一版复现说明](docs/v1.0.0_下载与复现.md)。

## 先找到需要的文件

| 想做什么 | 看哪里 |
| --- | --- |
| 了解现行两个按钮的作用、现阶段限制 | [（0）程序入口说明.md](（0）程序入口说明.md) |
| 看清数据流、每个 Python 文件与目录用途 | [docs/目录与代码索引.md](docs/目录与代码索引.md) |
| 查看当前短段验收与停止逻辑 | [docs/连续采样遥操作_使用与审查.md](docs/连续采样遥操作_使用与审查.md) |
| 区分现行、只读与历史真机源码 | [docs/源码安全分级.md](docs/源码安全分级.md) |
| 查看厂商连续段圆滑接口与下一门槛 | [docs/JAKA连续段圆滑接口核查.md](docs/JAKA连续段圆滑接口核查.md) |
| 查看 v1.2 长段、两端点与滚动队列开发进度 | [docs/v1.2开发候选_长段端点跟随.md](docs/v1.2开发候选_长段端点跟随.md) |
| 查看 V1.5 厂商队列遥操作发布门槛 | [docs/V1.5发布门槛_厂商队列遥操作.md](docs/V1.5发布门槛_厂商队列遥操作.md) |
| 下载后复现 V1.5 已验收中等幅模式 | [docs/v1.5.0_下载与复现.md](docs/v1.5.0_下载与复现.md) |
| 动态采样、自适应厂商逆解与独立执行候选（待现场验收） | [docs/V1.5动态采样_实现与验证.md](docs/V1.5动态采样_实现与验证.md) |
| 新轨迹重构历史、离线回放与只读厂商逆解 | [docs/V1.5连续轨迹重构_当前状态与验证.md](docs/V1.5连续轨迹重构_当前状态与验证.md) |
| 查测试记录、原始日志在哪里 | [Validation/README.md](Validation/README.md) |
| 找旧程序、旧文档及事故前后快照 | [Archive/README.md](Archive/README.md) |
| 准备发布到 GitHub | [docs/GitHub发布检查清单.md](docs/GitHub发布检查清单.md) |

日常只用根目录的 `①启动VR与JAKA数字孪生.cmd` 与 `②启动真机六维遥操作.cmd`。其他 `.cmd` 是只读工具、开发工具或旧模拟入口，详见索引。`.cmd` 只负责设置环境并启动 Unity/Python，不是另一套控制算法。也可在 PyCharm 用同一个解释器运行 `Python/quest_endpoint_teleop_gui.py` 打开 ② 的界面。

## 运行前必须知道

1. 复制`本机配置.example.cmd`为`本机配置.cmd`，填写 Python、JAKA SDK、控制柜 IP、限位配置和 D 盘缓存路径；真实配置默认不提交。源码仍保留当前实验机默认值以兼容现场，但**克隆仓库不会自动适配另一台机器**。先按现场核对配置并只做离线/只读检查，不要复制他人的真机参数直接运行。
2. ①运行 Windows Player，并在②未占用 SDK 时只读 JAKA 实测关节/TCP；②开始会话时①先注销，②独占连接并把实测反馈送给 Unity，结束后①恢复只读。黄色点是手柄目标，不是真机到位证明。断连时 Unity 的默认模型姿态也不能当成实机位置。
3. 软件不替操作者上电、使能、清报警或验证碰撞空间；STOP 请求也不能代替物理急停。真实动作需要现场规程和独立确认。静态测试、历史日志与画面正常均不构成真机放行依据。

## 源码结构

```text
①*.cmd / ②*.cmd       当前两个 Windows 入口
Python/                当前 GUI、运行入口、算法模块、离线测试
QuestPoseBridge/       Unity 工程源码：Quest 输入与数字孪生
Player_通信修复/        v1.0.0现场验收所用 Windows Player 构建
docs/                  当前技术路线、索引与安全审查
Validation/            测试夹具与本机验收输出
Archive/               旧构建、旧入口、旧文档和快照（默认不提交）
3D模型/                CAD 原件（默认不提交）
```

GitHub 上传前先检查[忽略规则](.gitignore)和[源码安全分级](docs/源码安全分级.md)：Unity `Library`、本机 UOS 生成密钥、录制数据、原始真机日志、CAD源文件、第三方SDK和本机配置均不提交；v1.0.0只额外提交已经现场验收的Windows Player构建。本仓库自有源码使用[MIT许可证](LICENSE)；JAKA SDK、JAKA/DH116模型和相机厂商SDK仍分别受其权利人许可约束。仓库尚未完成异机硬件验收，不要将“能下载运行文件”误解为“可跳过现场检查直接运动”。

离线回归命令和夹具说明见 [Python/tests/README.md](Python/tests/README.md)。
