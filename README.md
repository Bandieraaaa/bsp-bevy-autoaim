# bsp-bevy-autoaim（标准 XRobot 自瞄工程模板）

本仓库是一个**零私有依赖**的标准 **XRobot** Linux 工程模板，通过 `xrobot` 拉取公开模块 [`Bandieraaaa/BevyBridge`](https://github.com/Bandieraaaa/BevyBridge) 对接 `bevy_robomaster_simulator` 仿真器。

- 如果你想**不使用 LibXR**、直接用 C++ 连接仿真器共享内存，请使用极简仓库 [`BandieraRosa/autoaim-demo`](https://github.com/BandieraRosa/autoaim-demo)。
- 统一的自动评测脚本与 `S1–S6` 考题位于仿真器仓库 `bevy_robomaster_simulator/eval/` 下。

## 依赖说明

- 唯一子模块：公开仓库 [`xrobot-org/libxr`](https://github.com/xrobot-org/libxr)（固定在 `v2.0.1`，提交 `5161373d`）。
- 默认模块：公开仓库 [`Bandieraaaa/BevyBridge`](https://github.com/Bandieraaaa/BevyBridge)（通过索引 [`Bandieraaaa/xrobot-modules`](https://github.com/Bandieraaaa/xrobot-modules) 解析，锁定在 `xrobot.lock`）。
- 命令行工具：`xrobot`（`pip install xrobot==1.0.1` 或 `pipx install xrobot==1.0.1`）。
- 构建工具：`CMake`、`Ninja`、支持 C++20 的编译器。

## 目录结构

- `Modules/`：`modules.yaml`、`sources.yaml`（`Modules/CMakeLists.txt` 与检出的模块由 `xrobot setup` 生成并被 `.gitignore` 忽略）
- `User/`：`main.cpp` 与 `xrobot.yaml`（`User/xrobot_main.hpp` 由 `xrobot setup` / `xrobot gen` 生成并被 `.gitignore` 忽略）
- `libxr/`：`xrobot-org/libxr` 子模块
- `xrobot.lock`：已锁定模块提交记录

## 拉取与编译

```bash
git clone --recursive https://github.com/Bandieraaaa/bsp-bevy-autoaim.git
cd bsp-bevy-autoaim
pip install xrobot==1.0.1
xrobot setup
cmake --preset release
cmake --build --preset release
```

编译产物位于 `build/release/rm_auto_aim_bevy`。

## 添加自己的模块

1. 在你自己的 Git 仓库中用 `xrobot new-module MyAutoAim` 创建模块骨架，头文件顶部保留模块清单注释块，并在构造参数中声明需要的依赖（例如 `BevyBridge& bevy_bridge` 或 `LibXR::RamFS&`）。
2. 把你的模块索引加到 `Modules/sources.yaml`，然后执行：
   ```bash
   xrobot module add <owner>/<Repo>
   xrobot setup
   xrobot instance add <owner>/<Repo>
   xrobot gen -c User/xrobot.yaml
   cmake --build --preset release
   ```
   `User/main.cpp` 已通过 `XR_REGISTER` 注册 `ramfs`（`LibXR::RamFS`）；`User/xrobot.yaml` 中已预先配置实例 `bevy_bridge`（`BevyBridge`），排在后面的模块可以直接按名字绑定 `bevy_bridge`，或直接订阅它创建的 `bevy/*` 话题。

## `Bandieraaaa/BevyBridge` 提供的 LibXR 话题（默认位于 `bevy` 域）

| 话题                | 方向（模块视角） | 类型                                                 | 说明                                                             |
| ------------------- | ---------------- | ---------------------------------------------------- | ---------------------------------------------------------------- |
| `bevy/gimbal_quat`  | 订阅             | `LibXR::Quaternion<float>`                           | 云台姿态四元数（x 前、y 左、z 上）                               |
| `bevy/gimbal_gyro`  | 订阅             | `Eigen::Matrix<float, 3, 1>`                         | 云台机体角速度（rad/s）                                          |
| `bevy/gimbal_accl`  | 订阅             | `Eigen::Matrix<float, 3, 1>`                         | 机体坐标系重力加速度（m/s²）                                     |
| `bevy/imu`          | 订阅             | `BevyBridge::ImuData`                                | 打包的帧序号、纳秒时间戳、姿态、角速度和加速度                   |
| `bevy/camera_frame` | 订阅             | `BevyBridge::CameraFramePtr`（`const CameraFrame*`） | `1440×1080` RGB8 彩色图 + 内参 + 纳秒时间戳                      |
| `bevy/referee`      | 订阅             | `BevyBridge::RefereeState`                           | 弹速、热量、上限、冷却速率、能否开火、发弹数和默认目标信息       |
| `bevy/gimbal_cmd`   | 发布             | `BevyBridge::GimbalCommand`                          | 云台目标角、目标有效标志（`tracking`）、开火请求和可选角速度前馈 |

> 编译时会通过 `XRobotFreshness.cmake` 校验 `User/xrobot_main.hpp` 是否为最新；修改了 `User/xrobot.yaml` 或 `User/main.cpp` 里的 `XR_REGISTER` 后，请重新运行 `xrobot gen -c User/xrobot.yaml`。

## 坐标约定

共享内存数据、LibXR 话题和评测真值**全部统一为右手坐标系**：
- **原点**：当前相机位置。
- **坐标轴**：**`x` 前、`y` 左、`z` 上**。
- **云台角度**：`yaw_deg` 向左转（俯视逆时针）为正；`pitch_deg` 水平为 `0`，抬头为负、低头为正。

## 运行评测

评测脚本与 `S1–S6` 考题统一位于 `bevy_robomaster_simulator/eval/` 下：

```bash
cd ../bevy_robomaster_simulator
python3 eval/run_exam.py \
  --scenarios s1_public s2_public s3_public s4_public s5_public s6_public \
  --student-cmd ../bsp-bevy-autoaim/build/release/rm_auto_aim_bevy \
  --display :0
```

交互式启动单局演示：
```bash
cd ../bevy_robomaster_simulator
./eval/run_demo.sh ../bsp-bevy-autoaim/build/release/rm_auto_aim_bevy
```

## 本地配置检查

```bash
xrobot format --check
xrobot setup --frozen
```
