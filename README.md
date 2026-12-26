# bsp-bevy-autoaim（标准 XRobot 自瞄工程模板）

本仓库是一个**零私有依赖**的标准 **XRobot** Linux 工程模板，通过 `xrobot` 拉取公开模块 [`Bandieraaaa/BevyBridge`](https://github.com/Bandieraaaa/BevyBridge) 对接 `bevy_robomaster_simulator` 仿真器。

- 如果你想**不使用 LibXR**、直接用 C++ 连接仿真器共享内存，请参考极简仓库 [`BandieraRosa/autoaim-demo`](https://github.com/BandieraRosa/autoaim-demo)。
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
   `User/main.cpp` 已通过 `XR_REGISTER` 注册 `ramfs`（`LibXR::RamFS`）；`User/xrobot.yaml` 中已预先配置实例 `bevy_bridge`（`BevyBridge`），排在后面的模块可以直接按名字绑定 `bevy_bridge`，或直接订阅它创建的 `bevy/*` 话题（话题与参数定义见 [`Bandieraaaa/BevyBridge`](https://github.com/Bandieraaaa/BevyBridge)）。

> 编译时会通过 `XRobotFreshness.cmake` 校验 `User/xrobot_main.hpp` 是否为最新；修改了 `User/xrobot.yaml` 或 `User/main.cpp` 里的 `XR_REGISTER` 后，请重新运行 `xrobot gen -c User/xrobot.yaml`。

## 联调与评测

编译产物位于 `build/release/rm_auto_aim_bevy`。

- 考核目标、参数、坐标约定、评分规则与提交要求见 [Task.md](https://github.com/BandieraRosa/Task/blob/main/Task.md)。
- 仿真器环境准备、编译、交互式单局预览与 `S1–S6` 自动评测用法见 [bevy_robomaster_simulator/eval/README.md](https://github.com/BandieraRosa/bevy_robomaster_simulator/blob/exam/eval/README.md)。

## 本地配置检查

```bash
xrobot format --check
xrobot setup --frozen
```
