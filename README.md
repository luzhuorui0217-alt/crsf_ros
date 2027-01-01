# crsf_ros

[![ROS Noetic](https://github.com/luzhuorui0217-alt/crsf_ros/actions/workflows/test.yml/badge.svg)](https://github.com/luzhuorui0217-alt/crsf_ros/actions/workflows/test.yml)

在 Ubuntu 20.04 ARM64 工控机上，用 ROS 1 Noetic 读取航模接收机的 **D4WD SBUS** 或 **CRSF** 串口数据。节点根据摇杆位置生成底盘指令 `geometry_msgs/Twist`，实际车速需由底盘反馈。先确认接收机输出协议，同一串口只启动一个节点。

| 接收机输出 | 启动文件 | 默认串口 | 速度话题 | 底盘映射 |
| --- | --- | --- | --- | --- |
| SBUS 遥控与导航仲裁 | [control.launch](launch/control.launch) | 100000 8E2 | `/cmd_vel` | CH10 选模式，手动按住 CH6，自动接收 `/cmd_vel_nav`，输出带速度平滑 |
| SBUS 美手双摇杆 | [manual.launch](launch/manual.launch) | 100000 8E2 | `/cmd_vel_manual` | CH3 前后、CH1 转向、CH10 模式、CH9 速度档 |
| D4WD SBUS | [sbus.launch](launch/sbus.launch) | 100000 8E2 | `/cmd_vel_rc` | CH2 前后、CH1 横移、CH4 旋转、CH10 模式 |
| CRSF | [crsf.launch](launch/crsf.launch) | 420000 8N1 | `/cmd_vel` | CH2 前后、CH1 转向、CH5 使能 |

**首次调试请断开动力或架空驱动轮，使用独立测试话题。** 验证通道方向、使能和断联停车后，再接入底盘。底盘控制器需要独立的指令超时停车功能和急停措施，避免进程退出、主机断电或 ROS 网络中断时持续执行旧速度。导航和遥控并存时请用速度仲裁器。

## 编译或更新

假设已经安装 ROS Noetic 和 catkin。下面用 `~/catkin_ws` 作为工作空间。

```bash
source /opt/ros/noetic/setup.bash
sudo apt update
sudo apt install git python3-serial python3-yaml ros-noetic-geometry-msgs ros-noetic-std-msgs ros-noetic-sensor-msgs
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/luzhuorui0217-alt/crsf_ros.git
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

用 `ls -l /dev/serial/by-id/` 或 `ls -l /dev/ttyUSB* /dev/ttyACM*` 确认设备名。板载 UART 也可能是 `/dev/ttyTHS*` 或 `/dev/ttyS*`，应确保没有串口控制台或其他进程占用。若设备属于 `dialout` 且当前用户不在该组，执行 `sudo usermod -aG dialout "$USER"` 并注销重新登录。固定部署时可将 `port` 指向稳定的 `/dev/serial/by-id/...` 路径。

已有该仓库的用户可在工作空间里更新并重新编译。

```bash
source /opt/ros/noetic/setup.bash
sudo apt install ros-noetic-sensor-msgs
cd ~/catkin_ws
git -C src/crsf_ros pull --ff-only
catkin_make
source devel/setup.bash
```

## 统一速度仲裁

[control.launch](launch/control.launch) 同时启动 SBUS 驱动、手动速度转换和仲裁三个节点。请先停止之前单独启动的驱动和转换节点。首次调试把最终输出重映射到测试话题，保持底盘动力断开。

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch crsf_ros control.launch port:=/dev/ttyUSB0 output_topic:=/rc/test_cmd_vel
```

另开终端，检查速度、仲裁原因和锁止状态。

```bash
source ~/catkin_ws/devel/setup.bash
rostopic echo /rc/test_cmd_vel
rostopic echo /cmd_vel_arbiter/status
rostopic echo /cmd_vel_arbiter/stop_latched
```

验证方向、档位、按键和停车后，关闭测试节点并使用正式启动命令。

```bash
roslaunch crsf_ros control.launch port:=/dev/ttyUSB0
```

若已经单独运行**本版本**的 `manual.launch`，只需在另一个终端运行 `roslaunch crsf_ros arbiter.launch`，不要再启动 `control.launch`。旧版本缺少 CH6 按键状态，需先更新并重启手动节点。

### 速度来源与停车条件

| 当前条件 | 仲裁节点的 `/cmd_vel` 输出 |
| --- | --- |
| 急停、严重故障或停车请求已触发，或尚未复位 | 零速度，保持锁止 |
| 遥控失联、连接或模式消息过期、模式非法、停车挡 | 零速度 |
| CH10 中位手动挡，手动已使能，且持续按住 CH6 | 采用新鲜的 `/cmd_vel_manual` |
| 松开 CH6，或手动使能和按键状态缺失、过期 | 零速度 |
| CH10 高位自动挡且遥控连接有效 | 采用新鲜的 `/cmd_vel_nav`，无需按 CH6 |
| 选中来源无新指令、超时或包含 NaN、无穷值 | 零速度，不会改用另一来源 |

CH10 低位为停车挡。启动及遥控恢复时先将 CH10 拨低，CH3 和 CH1 回中。手动行驶时将 CH10 拨到中位，按住 CH6 再推摇杆。CH6 只影响手动挡，归一化读数大于 0.5 表示按下。按键通道和极性可在 [manual.yaml](config/manual.yaml) 中调整。

切换速度来源或失去使能时清空旧指令。转换期间至少输出一轮零速度，随后只接受新来源在放行后发来的指令。即使导航持续发布，手动挡松键或手动指令超时也不会让导航接管。

### 速度平滑与换向

从 0.5.0 起，`cmd_vel_arbiter` 在每次仲裁后、发布最终速度前执行[速度平滑](crsf_ros/smoothing.py)。`control.launch` 和 `arbiter.launch` 默认启用，仍由一个节点发布 `/cmd_vel`。上游 `/cmd_vel_manual` 和 `/cmd_vel_nav` 保留原始目标，方便对照调试。单独运行 `manual.launch`、`sbus.launch` 或 `crsf.launch` 不经过此处理。

四个参数均为正数，修改 [config/arbiter.yaml](config/arbiter.yaml) 后重启仲裁节点。也可复制该文件，在启动 `control.launch` 时通过 `arbiter_config:=/绝对路径/arbiter.yaml` 指定副本。

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `linear_accel` | 0.50 m/s² | 增大线速度的幅值 |
| `linear_decel` | 1.00 m/s² | 减小线速度的幅值或手动回中 |
| `angular_accel` | 1.00 rad/s² | 增大角速度的幅值 |
| `angular_decel` | 2.00 rad/s² | 减小角速度的幅值或手动回中 |

保持手动使能时，推杆、回中和切换高低速都会逐步改变输出。反向时先将对应分量减到零，至少发布一次零值，再反向加速。线速度和角速度独立计算，各自的三个分量共享变化率限额，斜向运动不会把每个轴的限额叠加。默认 50 Hz 下，从静止到 0.5 m/s 约需 1 秒，从 0.5 m/s 手动回中约需 0.5 秒。这是指令的变化时间，实际停车距离需要在本车上测量。

| 输入或事件 | 最终输出行为 |
| --- | --- |
| CH6 持续按住，手动摇杆回中 | 按减速度降至零 |
| 导航调整非零目标，包含转向和反向 | 按加减速度追踪目标 |
| 松开 CH6、切换模式、停车挡、失联、输入异常或超时、外部停车信号 | 仲裁判定后本轮直接发零，清除平滑历史 |
| 导航发送六个分量全为零的指令 | 直接发零。[move_base](https://github.com/ros-planning/navigation/blob/noetic-devel/move_base/src/move_base.cpp#L753-L756) 在代价地图过期时也会发送这种指令 |

平滑器使用单调时钟的实际间隔，单步最多按两个发布周期计算，避免调度抖动带来大幅跳变。若输出停顿达到遥控状态和当前速度源两个超时值中较短的一个，恢复时先发零，诊断显示 `output_gap`。该算法按上次发出的速度计算，不依赖里程计。加减速度限制不会替代最高速度限制或底盘制动。

首次验证可用 `output_topic:=/rc/test_cmd_vel` 启动 `control.launch`，断开动力后用下列命令对照手动目标与最终输出。持续按住 CH6，依次测试推杆、回中、反打和换档，再测试松开 CH6 是否直接归零。

```bash
rqt_plot /cmd_vel_manual/linear/x /rc/test_cmd_vel/linear/x
rqt_plot /cmd_vel_manual/angular/z /rc/test_cmd_vel/angular/z
```

### 导航与底盘接入

手动节点发布 `/cmd_vel_manual`，导航节点发布 `/cmd_vel_nav`，底盘只订阅仲裁节点发布的 `/cmd_vel`，三者均为 `geometry_msgs/Twist`。本包不启动导航、底盘驱动或 CAN 通信。请在已有的 [move_base 节点](https://github.com/ros-planning/navigation/blob/noetic-devel/move_base/src/move_base.cpp) 的 `<node>` 内加入这一行，将其默认速度话题单独重映射。

```xml
<remap from="cmd_vel" to="/cmd_vel_nav"/>
```

正式运行时用 `rostopic info /cmd_vel` 检查发布者，应该只有 `/cmd_vel_arbiter`。导航消息未额外限幅，需在规划器和底盘配置适用的速度上限。可通过 `nav_topic`、`output_topic` 修改话题名，两个速度输入和最终输出必须互不相同。

### 信号与锁止复位

| 输入话题 | 类型 | 用途 |
| --- | --- | --- |
| `/sbus/connected` | `std_msgs/Bool` | 手动与自动均要求持续连接 |
| `/rc/mode` | `std_msgs/UInt8` | 0 停车、1 手动、2 自动 |
| `/rc/manual_enabled` | `std_msgs/Bool` | 手动挡完成回中检查 |
| `/rc/deadman` | `std_msgs/Bool` | CH6 按住为 true |
| `/rc/stop_selected` | `std_msgs/Bool` | CH10 确实拨低且两个摇杆回中时为 true |
| `/emergency_stop` | `std_msgs/Bool` | 急停，启动参数 `emergency_stop_topic` |
| `/chassis_fault` | `std_msgs/Bool` | 严重故障，启动参数 `fault_topic` |
| `/stop_request` | `std_msgs/Bool` | 外部停车请求，启动参数 `stop_topic` |

最后三路为预留的事件信号，未接入时不阻止运行。任一路收到 true 都会锁止，信号停止发布不会解除锁止。排除故障后，所有已触发来源须分别发回 false，再在遥控连接正常时将 CH10 拨到停车挡并回中，确认 `/cmd_vel_arbiter/stop_latched` 为 false 后才能重新选择速度源。单纯上报模式 0 无法代替物理停车回中。

锁止状态仅在仲裁进程运行期间保留。外部信号源应持续发布当前状态或使用 ROS 锁存发布，让节点重启后能收到仍然有效的故障。软件输出零速度不能替代硬件急停、驱动器制动和底盘独立超时停车。

[arbiter.yaml](config/arbiter.yaml) 默认以 50 Hz 发布，手动速度超时 0.15 秒、导航速度超时 0.50 秒、遥控状态超时 0.20 秒。速度时效按本机单调时钟从收到消息开始计时，判定在输出周期执行。请按实际控制频率调整。诊断话题 `/cmd_vel_arbiter/status` 为 `std_msgs/String`，显示 `manual`、`nav` 或当前的停车原因。`/cmd_vel_arbiter/stop_latched` 为 `std_msgs/Bool`，仅表示外部停车锁止。

## 美手布局与手动速度转换

使用 SBUS 接收机时，先按下方的 SBUS 接线说明确认信号反相和串口参数。停止之前单独运行的驱动，再执行以下命令。

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch crsf_ros manual.launch port:=/dev/ttyUSB0
```

`manual.launch` 同时启动串口驱动 `sbus_node` 和速度转换节点 `rc_manual_node`。驱动独占串口，发布 `/sbus/joy` 和原有通道诊断信息，关闭原来的 `/cmd_vel_rc` 输出。转换节点只向 `/cmd_vel_manual` 发布速度，默认 50 Hz。联合启动时 `/sbus/enabled` 始终为假，手动使能状态请看 `/rc/manual_enabled`。

| 操作 | 默认输入 | 对应输出 |
| --- | --- | --- |
| 左摇杆上下 | CH3，向上通道值增大 | 前进 `linear.x > 0`、后退 `linear.x < 0` |
| 右摇杆左右 | CH1，向右通道值增大 | 左转 `angular.z > 0`、右转 `angular.z < 0` |
| 三段拨杆 | CH10，低 / 中 / 高 | 停车 / 手动 / 自动 |
| 两段拨杆 | CH9，低 / 高 | 低速 ±0.25 m/s、±0.5 rad/s / 高速 ±0.5 m/s、±1.0 rad/s |
| 按住使能键 | CH6，高位 | 发布 `/rc/deadman`，由仲裁节点决定是否放行手动速度 |

### 首次验证与行驶

1. 断开动力或架空驱动轮。先加上 `cmd_vel_topic:=/rc/test_velocity` 启动，检查 `rostopic echo /sbus/channels`。数组下标从 0 开始，确认 CH3 和 CH1 在回中时接近 0。若左摇杆不自动回中，需要手动放在中位，拉到底会请求倒车。
2. CH9 选低速，CH10 拨到停车挡，两个速度轴回中。保持回中，将 CH10 拨到中间手动挡，确认 `/rc/manual_enabled` 为真。启动或失联恢复后，未完成停车回中时 `/rc/mode` 保持 0。
3. 逐一推动摇杆，查看 `rostopic echo /rc/test_velocity`，确认正负号和两档上限。除 `linear.x` 与 `angular.z` 外，其余分量均为零。切换速度档立即改变限幅，建议回中后换档。
4. 拨回停车挡或切入自动挡，手动速度均归零。自动切回手动时，如果摇杆偏离中位，需先回中再推动。测试关闭遥控器、拔出串口，确认模式回到停车且恢复后不会自行运动。验证完成后去掉测试话题重映射并重启。

### 模式与接口

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/sbus/joy` | `sensor_msgs/Joy` | 转换节点输入，`axes[0..15]` 对应归一化 CH1–CH16，`buttons[0]` 为同一批数据的有效标志 |
| `/cmd_vel_manual` | `geometry_msgs/Twist` | 仅手动挡且已使能时允许非零速度 |
| `/rc/mode` | `std_msgs/UInt8` | 0 停车、1 手动、2 自动。输入无效时回到 0 |
| `/rc/high_speed` | `std_msgs/Bool` | true 表示高速，失联时为 false |
| `/rc/manual_enabled` | `std_msgs/Bool` | 手动模式且完成回中检查后为 true |

单独运行 `manual.launch` 时，自动挡只提供模式信号。为兼容原有接口，`/cmd_vel_manual` 是候选速度，松开 CH6 时它仍可能非零。使用按住使能保护时，底盘应订阅仲裁后的 `/cmd_vel`。

[config/manual.yaml](config/manual.yaml) 可调整通道、反向、两档速度上限、死区、超时和发布频率。CH10 归一化值 ≤ −0.5 为停车，绝对值 ≤ 0.25 为手动，≥ 0.5 为自动，过渡区输出停车。CH9 大于 0.5 时选择高速。速度轴在 ±0.05 死区内归零，死区外连续缩放到相应上限。CH10 和 CH9 的方向可分别用 `invert_mode` 和 `invert_speed` 调整。

转换节点检查有效标志、16 路数值和时间戳，使用单调时钟监控停发。输入无效、遇到失控帧或 0.15 秒内没有新输入，均锁回停车挡。收到停车回中操作后才可重新选择手动或自动。用于转换的通道标定和失控标志检查来自 [config/sbus.yaml](config/sbus.yaml)，原驱动的三轴速度映射不参与手动速度计算。

如需分开调试，可在两个终端分别执行以下命令。只启动一次串口驱动。

```bash
roslaunch crsf_ros sbus.launch port:=/dev/ttyUSB0 publish_cmd_vel:=false
roslaunch crsf_ros manual.launch start_driver:=false
```

## D4WD SBUS 接线与启动

接收机 SBUS 输出经合适的电平转换和反相处理后接 UART RX，共地，接收机按自身规格供电。标准 SBUS 使用反相串口，需使用支持 RX 反相的硬件、外部反相器或接收机的非反相输出。若适配器已处理反相，请勿重复反相。普通串口收到字节后再按位取反无法修复起始位和奇偶校验。参考 [SBUS 线路与帧格式](https://github.com/bolderflight/sbus#sbus)。

先将速度重映射到测试话题，确认没有底盘订阅该话题。

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch crsf_ros sbus.launch port:=/dev/ttyUSB0 cmd_vel_topic:=/sbus/test_cmd_vel
```

另开终端观察输入和输出。

```bash
source ~/catkin_ws/devel/setup.bash
rostopic echo /sbus/channels_raw
rostopic echo /sbus/channels_mapped
rostopic echo /sbus/flags
rostopic echo /sbus/enabled
rostopic echo /sbus/test_cmd_vel
```

1. 将 CH10 拨至中位或低位，CH1、CH2、CH4 回中。检查三个速度通道的映射值均为 0，`connected=true` 且 `enabled=false`。
2. 保持摇杆回中，将 CH10 拨到高位。确认 `enabled=true`，再分别测试前进、横移、旋转。任一轴偏离中位时拨高，需重新执行第 1 步。
3. 将 CH10 切回中位或低位，确认三轴速度归零。分别测试关闭发射机和拔出串口，确认停车。重连时即使 CH10 已在高位，也要回中并重新切换才能运动。
4. 关闭测试节点。正式运行用 `roslaunch crsf_ros sbus.launch port:=/dev/ttyUSB0`，默认发布到 `/cmd_vel_rc`。若底盘直接订阅 `/cmd_vel`，确认没有其他指令源后可加 `cmd_vel_topic:=/cmd_vel`。

### SBUS 话题

| 话题 | 消息类型 | 含义 |
| --- | --- | --- |
| `/cmd_vel_rc` | `geometry_msgs/Twist` | 默认 50 Hz，未使能或输入失效时持续发送零速度 |
| `/sbus/channels_raw` | `std_msgs/UInt16MultiArray` | 16 路 11 位原始值，数组下标 0 对应 CH1 |
| `/sbus/channels_mapped` | `std_msgs/Int16MultiArray` | 对照 STM32 的整型通道值，范围 ±2000，已处理死区 |
| `/sbus/channels` | `std_msgs/Float32MultiArray` | 映射值除以 2000，范围 [-1, 1] |
| `/sbus/flags` | `std_msgs/UInt8` | 最新完整帧的状态字节，失去输入时不再更新 |
| `/sbus/connected` | `std_msgs/Bool` | 最近的接收数据通过状态检查且未超时 |
| `/sbus/enabled` | `std_msgs/Bool` | 允许底盘运动 |

每轮处理全部帧，只发布最新一帧的通道与状态字节。异常状态帧也会提供诊断数据，不能直接将通道数组作为有效运动指令。

### 与 STM32 工程的核对结果

- 两份工程使用相同的串口参数与解码公式。帧长 25 字节，下标 0 为 `0x0F`，1–22 为低位优先的 16 路 11 位通道，23 为状态，24 为 `0x00`。该格式没有 CRC，驱动按固定长度与首尾字节同步，不接收 SBUS2 的其他帧尾。通道位翻转可能无法被检测。
- 按解码函数实际使用的 326–1659 限幅，先计算 `((raw - 326) * 4000) // 1333 - 2000`，再将绝对值不超过 50 的结果置零。默认原始值 976–1009 均归零。头文件注释的中位 1024 按实际公式会得到 +94，请在实机上检查中位并按需调整 [sbus.yaml](config/sbus.yaml) 的端点或遥控器微调。
- CH10 映射值为正时选择底盘，为零或负时分别对应机械臂或龙门架，节点只控制底盘。CH2、CH1、CH4 分别控制 `linear.x`、`linear.y` 和 `angular.z`，默认保留原通道正负号。ROS 速度使用独立的物理限幅，默认 0.5 m/s、0.5 m/s 和 1.0 rad/s。可分别调整 `max_linear`、`max_lateral`、`max_angular` 及各轴的 `invert_*`。不支持横移时将 `max_lateral` 设为 0。
- 原工程对任意非零状态停车，默认 `strict_flags: true` 沿用该行为。标准 SBUS 的位 0、1 表示 CH17、CH18 数字开关，位 2 表示丢帧，位 3 表示接收机进入失控保护。确认使用数字通道时，可将 `strict_flags` 设为 false，仅放行最低两位。丢帧、失控和保留位异常始终触发停车并解除使能。
- 额外增加启动与恢复回中检查、串口自动重连和单调时钟超时。默认 `rc_timeout: 0.15` 秒，从上一次有效输入开始按轮询周期检查。若接收机失联后持续输出原值且状态字节正常，软件无法可靠辨认失联。必须实测发射机关机时的接收机行为。

## CRSF 接线与启动

- 使用已对频、串口输出设置为 CRSF 的接收机。接收机 **TX → 工控机 UART RX**，**GND → GND**。只接收数据，不需要接工控机 TX。
- 接收机按自身规格供电。确认串口为非反相 3.0–3.3 V 逻辑电平，使用支持目标波特率的 USB 转 TTL 适配器或板载 UART。不要直接接 RS-232 或 RS-485 电气接口。[TBS 双线串口规范](https://github.com/tbs-fpv/tbs-crsf-spec/blob/main/crsf.md#dual-wire-full-duplex-uart)
- 串口为 8N1。默认使用 [ExpressLRS 常用的 420000 波特率](https://www.expresslrs.org/quick-start/ardupilot-setup/)，TBS 规范默认值为 416666。按接收机设置选择，节点不做自动协商。
- 若接收机支持，请把失控保护配置为 **Cut / No pulses**，实测关闭发射机时通道帧停发。若接收机在失联时继续发送最后的摇杆值，且不提供能反映失联的链路统计，单靠通道帧无法判断无线链路是否正常。[CRSF 0x16 说明](https://github.com/tbs-fpv/tbs-crsf-spec/blob/main/crsf.md#0x16-rc-channels-packed-payload)

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch crsf_ros crsf.launch port:=/dev/ttyUSB0 baudrate:=420000 cmd_vel_topic:=/crsf/test_cmd_vel
```

另开终端，加载工作空间后分别观察以下话题。每条 `rostopic echo` 可按 Ctrl+C 结束。

```bash
source ~/catkin_ws/devel/setup.bash
rostopic echo /crsf/channels_raw
rostopic echo /crsf/channels
rostopic echo /crsf/connected
rostopic echo /crsf/enabled
rostopic echo /crsf/test_cmd_vel
```

1. 将 CH5 拨低，CH1 和 CH2 回中。检查 `connected=true`、`enabled=false`，速度为零。逐一拨动摇杆，根据通道数组确认实际映射。
2. 保持两个速度轴回中，将 CH5 从低位拨到高位。看到 `enabled=true` 后再推动摇杆。若拨高时未回中，需回中后重新拨低再拨高。
3. 默认 CH2 最大值对应 `linear.x = +0.5` m/s，CH1 最小值对应 `angular.z = +1.0` rad/s。按 ROS 坐标约定，正方向为前进和左转。其余四个分量为零。
4. 分别测试拨低 CH5、关闭发射机、拔出串口。确认速度归零。失联后 `connected` 和 `enabled` 应均为假。恢复链路后，即使 CH5 仍在高位也应保持零速度，需要重新回中并拨低、拨高。
5. 停止测试节点，确认底盘指令的订阅方和其他发布者，再用以下命令发布到默认 `/cmd_vel`。

```bash
roslaunch crsf_ros crsf.launch port:=/dev/ttyUSB0 baudrate:=420000
```

未使能时本节点会持续发布零速度。如果同时运行导航或其他遥控源，请通过 `cmd_vel_topic:=/teleop/cmd_vel` 接入速度仲裁器，避免多个节点直接写同一底盘话题。

### CRSF 话题与参数

| 默认话题 | 消息类型 | 含义 |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | 线速度 x 和角速度 z，默认 50 Hz |
| `/crsf/connected` | `std_msgs/Bool` | 通道与链路监测条件是否满足，默认 50 Hz |
| `/crsf/enabled` | `std_msgs/Bool` | 当前是否允许输出运动指令，默认 50 Hz |
| `/crsf/channels_raw` | `std_msgs/UInt16MultiArray` | 16 路 11 位原始值，数组下标 0 对应 CH1 |
| `/crsf/channels` | `std_msgs/Float32MultiArray` | 16 路分段归一化值，限幅到 [-1, 1]，未施加死区 |

每轮轮询只发布最新一组新收到的有效通道数据，频率不超过 `publish_rate`。失联时仍可能有接收机发出的诊断数据。请结合 `connected` 与 `enabled` 判断能否运动。

串口路径、波特率、速度话题名和参数文件路径分别由启动参数 `port`、`baudrate`、`cmd_vel_topic`、`config` 指定。其余参数位于 [config/crsf.yaml](config/crsf.yaml)，修改后重启节点生效。

| 私有参数 | 默认值 | 说明 |
| --- | --- | --- |
| `linear_channel` / `angular_channel` | 2 / 1 | 通道编号 1–16，必须不同 |
| `invert_linear` / `invert_angular` | false / true | 按实际前推、左转方向调整 |
| `enable_channel` | 5 | 低于 -0.5 为低位，高于 +0.5 为高位。离开高位即停车。设为 0 时仅要求回中，失去物理开关保护 |
| `channel_min` / `channel_mid` / `channel_max` | 172 / 992 / 1811 | 以实际原始通道读数校准，[ExpressLRS 参考值](https://github.com/ExpressLRS/ExpressLRS/blob/master/src/include/crsf_protocol.h) |
| `deadzone` | 0.05 | 速度轴中位死区，死区外连续缩放至满量程 |
| `max_linear` / `max_angular` | 0.5 / 1.0 | 速度上限，单位分别为 m/s 和 rad/s |
| `publish_rate` | 50.0 | 发布及串口轮询频率，Hz |
| `rc_timeout` | 0.30 | 有效通道帧超时，秒 |
| `link_timeout` | 1.0 | 已启用的链路统计超时，秒 |
| `require_link_stats` | false | 设为 true 时从启动起就要求收到有效的非零上行 LQ |
| `addresses` | [0xC8, 0x00] | 可接收的 CRSF 地址或同步字节列表 |

### CRSF 校验和失联逻辑

- 解析任意分段到达的二进制流，要求帧长度字段为 2–62。对类型和完整载荷验证 CRC-8/DVB-S2，多项式 0xD5，初值 0。CRC 错误会重新搜索帧首。
- 仅 `0x16` 的有效载荷能刷新通道超时。前 22 字节按低位优先解出 16 个 11 位通道，允许附加状态字节。暂不解码 `0x17` 子集帧、SBUS 或 iBUS。
- `0x14` 的上行 LQ 为 0 时，在本轮轮询停车。默认从第一次收到有效链路统计起持续检查其新鲜度，此后即使串口重连，也要等到新的有效统计。确认接收机输出该帧后，推荐设置 `require_link_stats: true`。
- 失联超时使用单调时钟，不受仿真时钟暂停影响。统计帧、其他遥测和错误帧均不能单独保活。超时按轮询周期检查，默认 0.30 秒从最后有效通道帧算起，另有接收机自身的失控检测和系统调度延迟。
- 串口异常时清除状态并每秒重试。若进程停顿超过通道超时或一次读满 4095 字节，丢弃积压数据并解除使能。正常关闭时尝试发送一次零速度，底盘仍需独立超时保护。

## 无硬件测试

```bash
source ~/catkin_ws/devel/setup.bash
cd ~/catkin_ws/src/crsf_ros
python3 -m unittest discover -s tests -v
python3 tools/ros_smoke.py
python3 tools/arbiter_smoke.py
```

单元测试覆盖协议、通道映射、速度转换、失联、仲裁、速度平滑与串口异常。集成测试在 Linux 上创建独立的 ROS Master 和虚拟串口。`ros_smoke.py` 测试 CRSF、SBUS 和手动双节点。`arbiter_smoke.py` 启动三节点，模拟导航与外部安全信号，检查手动和导航加减速、回中减速、换向过零及保护停车时的最终速度。虚拟串口无法验证物理电平、反相、实际波特率、奇偶校验、射频失控行为或底盘制动效果。
