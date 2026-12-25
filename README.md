# bsp-bevy-autoaim（自瞄考核工程模板）

本仓库是一个**零私有依赖**的标准 **LibXR / XRobot 1.0.1** Linux 工程模板，用于对接 `bevy_robomaster_simulator` 仿真器与 `S1–S6` 自动评测脚本。

同时支持两种开发方式：
1. **标准 LibXR / XRobot 工程形式（推荐）**：把你的识别、追踪、弹道解算和云台规划写成 XRobot 模块，通过 `Modules/modules.yaml` 和 `User/xrobot.yaml` 管理。
2. **直接连接仿真器共享内存**：不引入 LibXR / XRobot，直接包含 [BevyBridge/TalosIpc.hpp](BevyBridge/TalosIpc.hpp) 收发图像、惯导数据、云台和开火指令。

## 依赖说明

- 唯一子模块：公开仓库 [`xrobot-org/libxr`](https://github.com/xrobot-org/libxr)（固定在 `v2.0.1`，提交 `5161373d`）。
- 命令行工具：`xrobot==1.0.1`（`pip install xrobot==1.0.1` 或 `pipx install xrobot==1.0.1`）。
- 构建工具：`CMake >= 3.19`、`Ninja`、支持 C++20 的编译器。
- **不依赖任何 `QDU-Robomaster` 私有仓库，也不强制依赖 OpenCV 或 OpenVINO。**

## 目录结构

- `BevyBridge/`：仿真器共享内存协议与 LibXR 桥接驱动（零私有依赖）
  - `TalosIpc.hpp`：底层共享内存读写接口（不依赖 LibXR）
  - `BevyTypes.hpp`：图像、惯导、云台指令和裁判状态结构体
  - `BevySimBridge.hpp`：LibXR 驱动，把仿真数据发布成话题并转发云台指令
- `Modules/`：`modules.yaml`、`sources.yaml`（`Modules/CMakeLists.txt` 与检出的模块由 `xrobot setup` 生成并被 `.gitignore` 忽略）
- `User/`：`main.cpp` 与 `xrobot.yaml`（`User/xrobot_main.hpp` 由 `xrobot setup` / `xrobot gen` 生成并被 `.gitignore` 忽略）
- `examples/student_demo.cpp`：不依赖 LibXR 的直连收发示例
- `eval/`：离线评测脚本与 `S1–S6` 测试场景
- `tests/`：共享内存协议测试（`talos_ipc_test.cpp`）与评分脚本单元测试（`bevy_exam_eval_test.py`）

---

## 方式一：按标准 LibXR / XRobot 工程形式开发（推荐）

### 1. 拉取与编译

```bash
git clone --recursive <this-repo-url>
cd bsp-bevy-autoaim
pip install xrobot==1.0.1
xrobot setup
cmake --preset release
cmake --build --preset release
```

### 2. 添加自己的模块

1. 在你自己的 Git 仓库中用 `xrobot new-module MyAutoAim` 创建模块骨架，头文件顶部保留 `MODULE MANIFEST V2` 注释块，并在构造函数的依赖参数中声明需要 `BevyBridge::BevySimBridge& bevy_sim`（可选 `LibXR::RamFS&`）。
2. 把你的模块索引（或仓库）加到 `Modules/sources.yaml`，然后添加依赖并重新生成代码：
   ```bash
   xrobot module add <owner>/<Repo>
   xrobot setup
   xrobot instance add <owner>/<Repo>
   xrobot gen -c User/xrobot.yaml
   cmake --build --preset release
   ```
   `User/main.cpp` 已通过 `XR_REGISTER` 注册了以下两个对象，可在 `User/xrobot.yaml` 里直接引用：
   - `bevy_sim`（`BevyBridge::BevySimBridge`）
   - `ramfs`（`LibXR::RamFS`）

### 3. `BevySimBridge` 提供的 LibXR 话题（位于 `bevy` 域）

| 话题 | 方向 | 类型 | 说明 |
| --- | --- | --- | --- |
| `bevy/gimbal_quat` | 订阅 | `LibXR::Quaternion<float>` | 云台姿态（x 前、y 左、z 上） |
| `bevy/gimbal_gyro` | 订阅 | `Eigen::Matrix<float, 3, 1>` | 云台机体角速度（rad/s） |
| `bevy/gimbal_accl` | 订阅 | `Eigen::Matrix<float, 3, 1>` | 重力加速度向量（m/s²） |
| `bevy/imu` | 订阅 | `BevyBridge::ImuSample` | 打包好的姿态/角速度/加速度 + 纳秒时间戳 |
| `bevy/camera_frame` | 订阅 | `BevyBridge::CameraFramePtr`（`const CameraFrame*`） | `1440×1080` RGB8 彩色图 + 内参 + 纳秒时间戳（环形缓冲保留最近 4 帧，需长期保存请在回调内拷走；保证在对应惯导之后发布） |
| `bevy/referee` | 订阅 | `BevyBridge::RefereeState` | 弹速、热量、上限、能否开火、发弹数、目标颜色/数字 |
| `bevy/gimbal_cmd` | 发布 | `BevyBridge::GimbalCommand` | 云台目标角、目标距离（`-1` 为丢目标）、开火请求、可选角速度前馈 |

> 编译时会通过 `XRobotFreshness.cmake` 校验 `User/xrobot_main.hpp` 是否为最新；修改了 `User/xrobot.yaml` 或 `User/main.cpp` 里的 `XR_REGISTER` 后，请重新运行 `xrobot gen -c User/xrobot.yaml`。

---

## 方式二：直接连接仿真器共享内存（不依赖 LibXR）

如果你打算用自己的 C++ 程序直接收发仿真器数据，只需包含 `BevyBridge/TalosIpc.hpp`，参考 [examples/student_demo.cpp](examples/student_demo.cpp)：

- `TryReadSynchronizedFrame(img, poses, rgb_ptr)`：同步读取 `1440×1080×3` RGB8 图像、对应时间戳 `img.timestamp_ns`（纳秒），以及云台/相机/枪口位姿（`poses[0..3]`）。
- `ReadChassisObservation(chassis)` / `ReadRuntimeState(rt)`：读取底盘观测、弹速、热量和能否开火状态。
- `PublishGimbalCmd(cmd)`：发送云台目标角度、距离和开火指令。

默认生成的直连示例位于 `build/release/student_demo`。

---

## 坐标约定

仿真器共享内存、LibXR 话题和评测真值**全部统一为同一个右手坐标系**：
- **原点**：当前相机位置（静止靶考题中相机高度约 `0.464 m`，`s1` 初始目标在前方 `3.0 m`、前装甲板中心比相机低约 `0.245 m`）。
- **坐标轴**：**`x` 前、`y` 左、`z` 上**。
- **云台角度**：`yaw_deg` 向左转（俯视逆时针）为正；`pitch_deg` 水平为 `0`，**抬头为负、低头为正**。

---

## 运行评测

```bash
# 运行标准 LibXR / XRobot 目标
python3 eval/run_exam.py \
  --scenarios s1_public s2_public s3_public s4_public s5_public s6_public \
  --student-cmd ./build/release/rm_auto_aim_bevy \
  --display :0

# 运行直连示例（省略 --student-cmd 时默认使用 build/release/student_demo）
python3 eval/run_exam.py \
  --scenarios s1_public \
  --display :0
```

评测不需要学生程序必须输出内部日志：只靠仿真器物理结果就能给出权威命中率、核心命中、散布半径、综合分（`命中数 × √命中率`）、防作弊与安全检查、以及仿真端测得的响应延迟。

如果你想额外查看识别率、角点误差或预测误差，可在环境变量 `XR_EVAL_LOG` 指向的文件里按行写入 JSON：
- 识别结果：`{"t":"d","sim_us":...,"armors":[{"c":"blue","n":2,"pts":[[u,v],...]}]}`（颜色兼容 `"red"/"blue"` 或 `0/1`，数字兼容整数或字符串，角点顺序 `[左上, 左下, 右下, 右上]`，原生 `1440×1080` 像素）
- 预测结果：`{"t":"k","sim_us":...,"trk":true,"pred":{"0":[x,y,z],"100":[...],"200":[...],"300":[...]}}`（默认按相机原点 + `x` 前、`y` 左、`z` 上解读，也支持单个点或多块装甲板列表）

交互式启动单局演示：
```bash
./run_bevy_autoaim.sh                                # 默认启动 build/release/student_demo
./run_bevy_autoaim.sh ./build/release/rm_auto_aim_bevy
```

---

## 本地自测

```bash
./build/release/talos_ipc_test
python3 -m unittest discover -s tests -p "*_test.py" -v
xrobot format --check
xrobot setup --frozen
```
