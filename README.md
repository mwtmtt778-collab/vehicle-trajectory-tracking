# 无人车轨迹跟踪 ROS 2 工作空间

目标环境为 Ubuntu 22.04、ROS 2 Humble、Gazebo Fortress。核心算法、时延处理和 ROS 2 节点使用 **Python**。原有 C++ 代码负责 Gazebo 物理插件、仿真服务和三维显示。

**已通过本机构建、回归测试、Gazebo 仿真和离线回放，尚未验证实车。**

仿真和 CSV 离线回放共用同一个控制节点。`real.launch.py` 只读文件，不连接 GNSS、CAN 或厂家底盘，不发布 `/ctrl_cmd`。4、5 m/s 仅供仿真研究。

[新电脑部署与更新](#deploy) · [车辆状态](src/common/tracking_interfaces/msg/VehicleState.msg) · [控制指令](src/common/tracking_interfaces/msg/ControlCommand.msg)

## 目录

```text
.
├── README.md
├── pytest.ini
└── src/
    ├── common/
    │   ├── tracking_interfaces/     ROS 2 自定义消息
    │   ├── tracking_planning/       场地几何、轨迹采样和局部匹配
    │   ├── tracking_control/        统一控制节点、键盘、PID、纯追踪和预瞄算法
    │   ├── tracking_delay/          状态、指令时延队列
    │   ├── tracking_bringup/        launch 文件和 YAML 配置
    │   └── tracking_tools/          定位采集、起点对准、轨迹编辑和论文绘图
    ├── simulation/
    │   ├── vehicle_description/     生成 FR-07 Pro 的 SDF 模型
    │   ├── vehicle_gazebo/          Fortress 服务、插件、可视化
    │   └── vehicle_sim_bridge/      仿真真值和控制指令转换
    └── real/
        ├── vehicle_real_bridge/     现阶段只支持离线回放
        └── vehicle_driver/          厂家驱动预留目录，尚无 ROS 包
```

`build/`、`install/` 和 `log/` 由 colcon 生成。新运行结果和本地依赖缓存不纳入 Git。私有资料、旧工程和历史实验数据仅保存在开发机。

## 从哪里开始读代码

1. [控制节点](src/common/tracking_control/tracking_control/control_node.py) 的 `create_controller()` 在启动时选择控制器。`receive()` 订阅回调检查 `/vehicle/state`，调用所选算法，`publish_command()` 统一限幅后发布 `/vehicle/command`。
2. [路径模块](src/common/tracking_planning/tracking_planning/path.py) 按上次匹配位置在局部找点，避免八字交叉处跳段。
3. [键盘](src/common/tracking_control/tracking_control/keyboard_controller.py)、[PID](src/common/tracking_control/tracking_control/pid_controller.py)、[纯追踪](src/common/tracking_control/tracking_control/pure_pursuit.py) 和 [预瞄控制](src/common/tracking_control/tracking_control/preview_controller.py) 共用 [Python 调用接口](src/common/tracking_control/tracking_control/controller_base.py)。控制量为目标纵向速度和等效前轮转角，单位分别为 m/s 和 rad。
4. [时延队列](src/common/tracking_delay/tracking_delay/channel.py) 以采样步号处理乱序和无新包情况。控制器与队列在同一进程运行。
5. [仿真适配器](src/simulation/vehicle_sim_bridge/vehicle_sim_bridge/sim_bridge.py) 将命令送入 Gazebo。[离线适配器](src/real/vehicle_real_bridge/vehicle_real_bridge/replay.py) 只记录算出的命令，下一帧仍取自原文件。

预瞄基线按目标速度计算增益，使用四维质心误差和含当前点的 201 个曲率样本。后轴中心误差独立统计。当前步长固定为 10 ms，仿真按步同步，不保证车载电脑能以 100 Hz 实时运行。

## 构建与启动示例

请从仓库根目录执行。下列命令使用系统 Python 包，避免用户目录中的 NumPy 与系统 SciPy 版本冲突。完整构建需要 ROS 2 Humble、colcon、NumPy、SciPy、Matplotlib、OpenCV、PyYAML、PyQt5、Fortress 开发库及 DART 插件、Qt5 Widgets 和 OpenGL/GLU 开发库。只运行离线回放时可跳过仿真包。

```bash
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
rosdep check --from-paths src --ignore-src
colcon build --symlink-install
source install/setup.bash
```

只做 CSV 回放时，直接按文末的[新电脑部署步骤](#deploy)构建，无需安装 Gazebo。

### 回归测试

```bash
colcon test --return-code-on-test-failure
colcon test-result --verbose
```

本次完整工作空间共 43 项测试。仅看到包完成构建不能说明测试已执行，应核对最终测试项数。当前测试不包含实车控制。

<a id="keyboard"></a>

### 在哪里选择控制器

启动时指定 `controller:=keyboard`、`controller:=pid`、`controller:=pure_pursuit` 或 `controller:=preview`。默认是纯追踪。切换前先退出上一组程序。

```bash
# 键盘联调，自动打开三维窗口
ros2 launch tracking_bringup simulation.launch.py controller:=keyboard

# 自动跟踪，任选一个
ros2 launch tracking_bringup simulation.launch.py controller:=pid
ros2 launch tracking_bringup simulation.launch.py controller:=pure_pursuit
ros2 launch tracking_bringup simulation.launch.py controller:=preview
```

1. [tracking.launch.py](src/common/tracking_bringup/launch/tracking.launch.py) 读取启动参数，直接传给控制节点。控制器目录的 YAML 保存 PID 增益、前视距离或预瞄权重。直接传 `--params-file` 时也要明确选择算法。
2. [control_node.py](src/common/tracking_control/tracking_control/control_node.py) 的 `create_controller()` 创建相应的算法对象。终端打印 `当前控制器 controller=...`，可以在相同 ROS 域执行 `ros2 param get /control_node controller` 核对。此参数启动后只读。
3. 四种控制器都实现 `command(state)`，返回 [ControllerResult](src/common/tracking_control/tracking_control/controller_base.py)，包含本次目标速度、前轮转角、可选轨迹误差和完成标志。控制节点只做有效性检查、实验时延、限幅和停止处理。无时延时直接发布本步结果。时延实验将同一步的速度和转角作为一对传递。

**在哪里改速度**　键盘看 [keyboard_controller.py](src/common/tracking_control/tracking_control/keyboard_controller.py) 中的 `SPEED`。自动跟踪分别看 [PIDTracker](src/common/tracking_control/tracking_control/pid_controller.py)、[PurePursuit](src/common/tracking_control/tracking_control/pure_pursuit.py) 和 [PreviewTracker](src/common/tracking_control/tracking_control/preview_controller.py) 的 `DEFAULT_SPEED`，默认均为 2 m/s。预瞄用同一速度计算增益和预瞄距离。正常运行无需传速度。复现实验仍可显式传 `speed:=4` 等作为算法输入，键盘模式不接受该参数。节点的 `velocity_limit` 是仿真限幅，默认 5 m/s，不是实车许可速度。

#### PID 轨迹跟踪

```bash
# 不使用场地文件时走内置八字
ros2 launch tracking_bringup simulation.launch.py controller:=pid live:=true

# 已在编辑器导出 maps/demo 后，跟踪该场地的圆角矩形
ros2 launch tracking_bringup simulation.launch.py controller:=pid site:=demo trajectory:=rounded_rectangle live:=true
```

[PIDTracker](src/common/tracking_control/tracking_control/pid_controller.py) 使用公共路径匹配器在上次匹配点附近寻找有序参考点。场地模式按轨迹 YAML 与点表共用的采样规则生成参考点。每次收到新状态，算法用后轴位置和航向计算误差。车辆在路径左侧时横向误差为正，车头相对切线逆时针偏转时航向误差为正。输出转角左正右负，单位 rad。

- **转向控制**将横向 PID 的输入设为横向误差的负值。将 PID 输出与航向纠偏、曲率前馈 `atan(轴距 × 曲率)` 相加。微分采用一阶滤波，转角饱和时停止同方向积分。增益位于 [pid.yaml](src/common/tracking_bringup/config/controllers/pid.yaml)。
- **速度指令**由算法直接生成。首帧为 0，按采样步号差计算时间，默认以 1 m/s² 升至 2 m/s。临近终点按剩余弧长和 1.5 m/s² 规划减速，正常跟踪时降速限制为 2 m/s²。终点或故障时控制节点直接归零。内置八字与场地轨迹都使用这套 PID 速度策略。
- **验证时**，仿真 CSV 的 `v_ref`、`v` 分别是目标和实际速度，`delta_ref`、`delta_actual` 分别是目标和实际转角，`e_y`、`e_yaw` 为真值后轴横向误差和航向误差。当前参数用于 10 ms 同步仿真和等间隔回放，尚未经过实车验证。

#### Gazebo 键盘联调

上面的键盘命令在 [Gazebo 入口](src/simulation/vehicle_sim_bridge/vehicle_sim_bridge/keyboard_sim.py) 中创建一个 `ControlNode` 和一个仿真适配器。点击三维窗口后按键。也可使用以下快捷入口，选其中一个运行。

```bash
ros2 run vehicle_sim_bridge keyboard_sim --ros-args -p live:=true

# 无桌面时，在交互终端运行
ros2 run vehicle_sim_bridge keyboard_sim
```

| 按键 | 仿真目标 |
| --- | --- |
| W / ↑、S / ↓ | 前进 +0.2 m/s、后退 −0.2 m/s |
| A / ←、D / → | 左转 +10°、右转 −10° |
| 空格 | 速度和转角归零 |
| Q | 停车回正后结束 |

三维窗口中按住 W+A 可以前进左转，松开 A 保持前进，松开 W 停车。窗口失去焦点时目标归零。纯终端只能识别按键字符，各方向在最后一次输入 0.35 秒后归零。系统首次按键重复较慢时可能短暂停顿，持续组合键请用三维窗口。

终端显示 Gazebo 后轴 XYZ、航向、目标/实际速度和目标/实际转角。位置来自仿真真值。键盘模式使用独立的本机 ROS 域 91，每次只运行一组。该模式通过 `/vehicle/state` 和 `/vehicle/command` 同步步进，跳过自动控制器和时延队列。没有连接实车。

#### 没有 Gazebo 时，用统一控制节点做键盘联调

只编译 `src/common` 和 `src/real` 也能运行。先加载工作空间，在独立的测试环境中执行以下命令。

```bash
ros2 run tracking_control control_node --ros-args -p controller:=keyboard
```

原命令 `ros2 run tracking_control keyboard_controller` 保留为同一节点的快捷入口。此入口从当前终端读键，沿用当前 ROS 域，不启动 Gazebo 或 `StepClient`。需要另一个节点持续发布 [VehicleState](src/common/tracking_interfaces/msg/VehicleState.msg)。没有状态时只等待，按 Q 可以退出。不要和自动控制节点、内置键盘的 Gazebo 入口共用同一组话题。

每收到一帧状态便返回一条 [ControlCommand](src/common/tracking_interfaces/msg/ControlCommand.msg)。定位或底盘有效标志为假时请求归零。独立模式连续 0.5 秒未收到新状态时按最后的步号补发一次零值故障指令，清除按键。这个超时仅供联调，无法保证底盘收到或执行停车。厂家接口、命令有效期、独立超时停车和接管机制仍待现场核对。当前没有在线实车适配器。

[现场只读检查清单](tools/实车状态检查.md) · [同步和异步、观察 ROS 话题](tools/同步与异步.md)

### 场地采集与轨迹设计

[图文使用说明](tools/使用说明.md) 介绍边界录制、轨迹编辑与仿真。[场地采集与轨迹设计详解](tools/场地采集与轨迹设计.md) 说明起点对准、数据格式、坐标系和检查范围。在有桌面的车载机上用 `ros2 run tracking_tools gps_recorder --gui` 打开采集窗口，或从编辑器点击“采集边界”。以下使用合成边界。在编辑器中左键拖动轨迹，右键选起点。点击“导出三条轨迹”后关闭窗口，执行下一行启动仿真。

```bash
ros2 run tracking_tools trajectory_editor --input tools/examples/demo_boundary.csv --site maps/demo
ros2 launch tracking_bringup simulation.launch.py site:=demo trajectory:=circle controller:=pure_pursuit live:=true
```

加上 `--export` 可无窗口导出。结果位于 `maps/demo/`。场地轨迹在终点前按剩余弧长减速。此处的单圈自动运行仅限仿真，`gps_recorder` 和 `align_start` 都只读定位。

### 仿真

```bash
# 默认使用 FR-07、八字、纯追踪、2 m/s、无通信时延
ros2 launch tracking_bringup simulation.launch.py

# 预瞄控制，仿真目标速度 4 m/s
ros2 launch tracking_bringup simulation.launch.py controller:=preview speed:=4 experiment:=1

# 保持控制器和速度不变，注入时延
ros2 launch tracking_bringup simulation.launch.py controller:=preview speed:=4 experiment:=2
```

有桌面环境时可追加 `live:=true` 打开三维窗口。默认输出在当前目录的 `results/simulation/`，包括 CSV 和正常结束后生成的 HTML 回放。完整 CSV 文件名包含控制器、实际发布的目标速度绝对值峰值、两段时延上限（步）与随机种子。中途退出或数据错误时保留未完成的 `.csv.partial`。CSV 的 `e_y` 为真值后轴横向误差，`delta_ref` 和 `delta_actual` 为目标和反馈转角，`v_ref` 和 `v` 为目标和实际速度。

CSV 最后一行记录零速指令，此时实际车速可能仍接近目标速度。随后仿真继续执行零速指令，单独输出停车位移和末速，制动段不进入圈内误差统计。

### 离线回放

将自己的记录放在本地，按实际位置替换下方 CSV 路径。文末另有不依赖历史数据的最小示例。

```bash
ros2 launch tracking_bringup real.launch.py speed:=2.2 csv:="$HOME/vehicle-data/lap.csv"
```

CSV 需包含 `t,x,y,yaw,v`，可附带 `z,delta_actual,yaw_rate`。时间单位为秒，采样间隔 0.01 s。输入坐标已对齐到局部后轴中心，航向角使用弧度。原始经纬度和天线位置必须先转换。回放结果保存在 `results/real/offline_*.csv`，仅能分析给定状态下的算法输出。

两个入口均限制为本机通信。自动仿真使用 ROS 域 89，回放使用域 90，键盘仿真使用域 91。同一域一次只启动一组实验。

## 参数和实验

配置位于 [tracking_bringup/config](src/common/tracking_bringup/config/)。新增车型时从 [车辆模板](src/common/tracking_bringup/config/vehicles/vehicle_template.yaml) 开始，先确认模型、定位参考点和接口兼容性。

| 启动参数 | 当前选择 | 对应内容 |
| --- | --- | --- |
| `vehicle` | `fr07` | [车体参数](src/common/tracking_bringup/config/vehicles/fr07.yaml)，质心和侧偏刚度等仍为估计值 |
| `controller` | `keyboard`（仅仿真）、`pid`、`pure_pursuit`、`preview` | [PID 增益、前视距离或预瞄权重](src/common/tracking_bringup/config/controllers/) |
| `site` | 省略或场地名 | 例如 `site:=demo` 读取 `maps/demo`，也可传绝对路径 |
| `trajectory` | `circle`、`rounded_rectangle`、`figure_eight` | 无场地时只支持[原始八字](src/common/tracking_bringup/config/trajectories/figure_eight.yaml) |
| `speed` | 可省略，或 2、2.2、4、5 | 自动跟踪的可选实验速度，单位 m/s |
| `experiment` | 1、2 | [时延上限和随机种子](src/common/tracking_bringup/config/experiments/) |

实验 1 和 2 代表通信时延设置。做论文对照时，两次均需显式选择 `controller:=preview`，并保持速度、轨迹、模型和增益一致。实验 2 的默认上限是状态 2 步、指令 3 步，属于示例参数。实验 3 只是配置占位，启动入口未开放。

预测转角序列补偿、事件触发、厂家驱动接入和实车安全联锁尚未实现。待车载机核实数据后再加入在线适配器。

[论文复现脚本](src/common/tracking_tools/tracking_tools/paper2020.py) 可在加载工作空间后用 `python3 -m tracking_tools.paper2020` 运行。

<a id="deploy"></a>

## 新电脑如何部署？

以下步骤适用于 **Ubuntu 22.04 + ROS 2 Humble** 的车载电脑。只编译 `src/common` 和 `src/real`，无需 Gazebo 或三维显示环境。图形编辑器使用 PyQt5，采集和对准仅需终端。下列命令在同一个 Bash 终端依次执行。

> **本节验证的是离线环境。** 目前可从 CSV 读取后轴位姿并计算控制指令。厂家驱动、在线 GNSS 转换和实车安全联锁尚未接入。完成部署后仍不能直接控制车辆。

### 1. 下载代码

先安装 ROS 2 Humble，并确认有 Git、colcon 和 rosdep。缺少这些工具时，可在配置好 ROS 2 软件源后执行以下命令。

```bash
sudo apt update
sudo apt install git python3-colcon-common-extensions python3-rosdep
```

这是公开仓库。车载电脑可以直接通过 HTTPS 克隆和拉取更新，无需登录 GitHub，也无需安装 GitHub CLI。推送修改仍需要有写入权限的账号。

```bash
cd "$HOME"
git clone https://github.com/mwtmtt778-collab/vehicle-trajectory-tracking.git
cd vehicle-trajectory-tracking
```

### 2. 加载 ROS 2 环境

```bash
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
```

### 3. 安装公共模块和实车模块依赖

如果新电脑从未初始化 rosdep，先运行一次 `sudo rosdep init`。已初始化的电脑跳过这一步。更新索引后，跳过只用于仿真的 `vehicle_sim_bridge`。

```bash
rosdep update
rosdep install --from-paths src/common src/real \
  --ignore-src --skip-keys vehicle_sim_bridge -y
rosdep check --from-paths src/common src/real \
  --ignore-src --skip-keys vehicle_sim_bridge
```

### 4. 只编译车载机需要的部分

```bash
colcon build --base-paths src/common src/real --symlink-install
source install/setup.bash
ros2 pkg executables tracking_control
ros2 pkg executables vehicle_real_bridge
```

当前应构建 7 个包。控制包应列出 `control_node`、`keyboard_controller`，实车包应列出 `replay`。新开终端后进入项目根目录，重新执行第 2 步和 `source install/setup.bash`。

### 5. 验证安装和离线回放

```bash
colcon test --base-paths src/common src/real --return-code-on-test-failure
colcon test-result --verbose
```

当前车载机子集有 42 项测试。下面生成三帧合成数据，检查状态输入、控制器与结果写入，无需连接任何硬件。

```bash
sample=$(mktemp --suffix=.csv)
printf 't,x,y,yaw,v\n0.00,0,0,0,0\n0.01,0.01,0,0,1\n0.02,0.02,0,0,1\n' > "$sample"
ros2 launch tracking_bringup real.launch.py csv:="$sample" speed:=2
```

输出位于 `results/real/offline_*.csv`。示例没有跑完一圈，出现“文件已回放完，控制器尚未判定一圈完成”属于预期。三帧样例只能检查数据通路。

### 6. 后续更新

开发机推送代码后，车载电脑在停止运行相关节点后执行以下命令。若依赖清单有变化，在编译前重新执行第 3 步。

```bash
cd "$HOME/vehicle-trajectory-tracking"
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
git pull --ff-only
colcon build --base-paths src/common src/real --symlink-install
source install/setup.bash
```

### 7. 接入车辆前还需要什么？

车载机应保留已有的 GNSS、组合惯导和底盘 ROS 2 驱动。先核对定位时间戳、天线到后轴的偏移、航向定义、反馈频率、速度和转角单位。随后实现在线适配器，并验证使能、超时停车、急停及遥控接管。当前 `real.launch.py` 固定为离线回放，不发送底盘指令。
