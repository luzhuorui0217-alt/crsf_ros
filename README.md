# crsf_ros

[![ROS Noetic](https://github.com/luzhuorui0217-alt/crsf_ros/actions/workflows/test.yml/badge.svg)](https://github.com/luzhuorui0217-alt/crsf_ros/actions/workflows/test.yml)

在 Ubuntu 20.04 ARM64 工控机上，用 ROS 1 Noetic 读取航模接收机输出的 CRSF 串口数据。节点发布 16 路原始值、归一化通道、连接状态、使能状态和底盘速度指令 `geometry_msgs/Twist`。默认按差速底盘映射，速度由摇杆位置计算，实际车速需由底盘反馈。

**首次调试请断开动力或架空驱动轮，将速度话题改到 `/crsf/test_cmd_vel`。** 在验证通道方向、使能和断联停车后，再接入底盘。底盘控制器需要独立的指令超时停车功能和急停措施，避免进程退出、主机断电或 ROS 网络中断时持续执行旧速度。

## 1. 接线与接收机

- 使用已对频、串口输出设置为 CRSF 的接收机。接收机 **TX → 工控机 UART RX**，**GND → GND**。只接收数据，不需要接工控机 TX。
- 接收机按自身规格供电。确认串口为非反相 3.0–3.3 V 逻辑电平，使用支持目标波特率的 USB 转 TTL 适配器或板载 UART。不要直接接 RS-232 或 RS-485 电气接口。[TBS 双线串口规范](https://github.com/tbs-fpv/tbs-crsf-spec/blob/main/crsf.md#dual-wire-full-duplex-uart)
- 串口为 8N1。默认使用 [ExpressLRS 常用的 420000 波特率](https://www.expresslrs.org/quick-start/ardupilot-setup/)，TBS 规范默认值为 416666。按接收机设置选择，节点不做自动协商。
- 若接收机支持，请把失控保护配置为 **Cut / No pulses**，实测关闭发射机时通道帧停发。若接收机在失联时继续发送最后的摇杆值，且不提供能反映失联的链路统计，单靠通道帧无法判断无线链路是否正常。[CRSF 0x16 说明](https://github.com/tbs-fpv/tbs-crsf-spec/blob/main/crsf.md#0x16-rc-channels-packed-payload)

## 2. 编译

假设已经安装 ROS Noetic 和 catkin。下面用 `~/catkin_ws` 作为工作空间。

```bash
source /opt/ros/noetic/setup.bash
sudo apt update
sudo apt install git python3-serial python3-yaml ros-noetic-geometry-msgs ros-noetic-std-msgs
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/luzhuorui0217-alt/crsf_ros.git
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

用 `ls -l /dev/serial/by-id/` 或 `ls -l /dev/ttyUSB* /dev/ttyACM*` 确认设备名。板载 UART 也可能是 `/dev/ttyTHS*` 或 `/dev/ttyS*`，应确保没有串口控制台或其他进程占用。若设备属于 `dialout` 且当前用户不在该组，执行 `sudo usermod -aG dialout "$USER"` 并注销重新登录。固定部署时可将 `port` 指向稳定的 `/dev/serial/by-id/...` 路径。

## 3. 先在测试话题上检查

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

## 4. 话题与参数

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

## 5. 校验和失联逻辑

- 解析任意分段到达的二进制流，要求帧长度字段为 2–62。对类型和完整载荷验证 CRC-8/DVB-S2，多项式 0xD5，初值 0。CRC 错误会重新搜索帧首。
- 仅 `0x16` 的有效载荷能刷新通道超时。前 22 字节按低位优先解出 16 个 11 位通道，允许附加状态字节。暂不解码 `0x17` 子集帧、SBUS 或 iBUS。
- `0x14` 的上行 LQ 为 0 时，在本轮轮询停车。默认从第一次收到有效链路统计起持续检查其新鲜度，此后即使串口重连，也要等到新的有效统计。确认接收机输出该帧后，推荐设置 `require_link_stats: true`。
- 失联超时使用单调时钟，不受仿真时钟暂停影响。统计帧、其他遥测和错误帧均不能单独保活。超时按轮询周期检查，默认 0.30 秒从最后有效通道帧算起，另有接收机自身的失控检测和系统调度延迟。
- 串口异常时清除状态并每秒重试。若进程停顿超过通道超时或一次读满 4095 字节，丢弃积压数据并解除使能。正常关闭时尝试发送一次零速度，底盘仍需独立超时保护。

## 6. 无硬件测试

```bash
source ~/catkin_ws/devel/setup.bash
cd ~/catkin_ws/src/crsf_ros
python3 -m unittest discover -s tests -v
python3 tools/ros_smoke.py
```

单元测试覆盖协议、通道映射、失联状态机、串口异常与 pySerial 回环。集成测试在 Linux 上创建独立的 ROS Master 和虚拟串口，通过实际 `roslaunch` 启动驱动，检查全部五个 ROS 话题。测试速度重映射到 `/crsf_test/velocity`。虚拟串口无法验证物理电平、UART 实际波特率、射频失控行为或底盘制动效果。
