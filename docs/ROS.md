# ROS 1 和 ROS 2 运行指南

[ROS 1 Noetic](../ros/ros1) 与 [ROS 2 Jazzy](../ros/ros2) 使用独立的 [RoboStack](https://robostack.github.io/GettingStarted.html) 环境，链接同一份 C++17 核心和[消息桥](../ros/common/bridge.cpp)。在 Linux x86-64 仓库根目录运行。请使用未加载其他 ROS 发行版的终端。

```sh
pixi install --locked -e core -e ros1 -e ros2
pixi run --locked -e ros1 test
pixi run --locked -e ros2 test
pixi run --locked -e ros1 install
pixi run --locked -e ros2 install
```

两套 `test` 均构建可执行文件并运行核心、同进程消息和跨进程传输测试。后者仅在本机回环运行，使用独立的 ROS master 或绑定 lo 的 Cyclone DDS，以及临时命名空间。`install` 生成 `install/ros1/lib/hsio_ros1/hsio_node` 和 `install/ros2/lib/hsio_ros2/hsio_node`。安装版也需要对应的 Pixi 环境提供 ROS 依赖。以下使用构建目录中的节点。

## 接入

Noetic 在独立终端先运行 `pixi run --locked -e ros1 master`，已有目标 master 时可省略。另开一个终端启动节点，示例将订阅重映射到传感器的 `/imu/raw`。

```sh
pixi run --locked -e ros1 node _policy:=c3 _imu_frame:=imu_link imu/data_raw:=/imu/raw
```

Jazzy 在对应 DDS 域启动。以下显式选择已测的 Cyclone DDS。

```sh
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp pixi run --locked -e ros2 node --ros-args -p policy:=c3 -p imu_frame:=imu_link -r imu/data_raw:=/imu/raw
```

启动参数为 `policy`（默认 `c3`）、`odom_frame`（`odom`）、`imu_frame`（`imu_link`）和 `queue_depth`（200，可取 1 至 65536）。ROS 1 使用私有参数。修改配置后重启。两坐标名须不同、非空且不以斜线开头。策略名与[离线回放](RUNNING.md)一致。可显式指定 `b1` 检查纯传播，指定 `v1` 复现 HL-0009。

| 相对名称 | 类型与方向 | 含义 |
| --- | --- | --- |
| `imu/data_raw` | 订阅 sensor_msgs/Imu | 使用消息时间戳、rad/s 角速度和 m/s² 比力。忽略姿态。frame_id 必须严格等于 imu_frame。 |
| `odom` | 发布 nav_msgs/Odometry | 首次就绪及每次有效更新各发一条。沿用 IMU 时间戳，不发布 TF。 |
| `diagnostics` | 发布 diagnostic_msgs/DiagnosticArray | 每条到达回调的消息一条。报告段号、预热、无效、迟到、断档、重置、速度和倾角修正等。 |
| `reset_odometry` | 服务 std_srvs/Trigger | 清空估计状态，重新预热，累计诊断计数。回放时先暂停并排空旧输入，再调用服务并等待成功，最后从新时钟起点开始。 |

诊断的 `policy` 标识实际使用的策略。`impulse_active` 表示是否采用脉冲速度，`turn_available`、`turn_carrying` 表示当前转弯观测与直行传播状态。`turn_coherence` 和 `turn_weight` 是启发式量，不能视作概率。`turn_vx_mps`、`turn_vy_mps`、`turn_vz_mps` 为权重处理后的 IMU 系速度贡献。未更新时保留最后有效状态，`turn_reason` 报 `no_update`，`impulse_event` 为空。

[ROS 1](https://github.com/ros/common_msgs/blob/noetic-devel/nav_msgs/msg/Odometry.msg) 和 [ROS 2](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg) 的位姿均表示 IMU 在局部 odom 系内的位置和姿态。线速度为核心速度旋转回 IMU 系，角速度直接取本帧陀螺读数。位置和姿态在每个新段重新初始化。不要跨段连接轨迹。两块协方差的对角线暂为 1e6，诊断标为 `covariance=unestimated`。没有校准不确定度模型，不宜直接融合此占位值。

[Imu](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/Imu.msg) 的角速度或加速度协方差首项为 −1、坐标不符、时间非法、六轴非有限或时间重复倒退均不输出位姿。超过 100 ms 的间隔开启新段。时钟回退不能自行判为新段，须使用重置服务。序列起点未知速度、未知航向和运动中对准均可能造成漂移。

ROS 1 使用 TCP no-delay，假定单个发布者。诊断中的 `sequence_gaps` 只是序号缺口估计。ROS 2 输入是 SensorDataQoS 的 best effort / keep last，两个输出为 reliable。诊断 `middleware_losses` 仅表示中间件上报的损失，不能覆盖队列丢弃等所有情况。订阅建立前的消息可能丢失。跨进程测试先检查发现与服务响应，再逐帧校验，无测量重传。受控跳帧检查时间断档，尚未验证实车或饱和负载。

## 核对 TIO 原始时间戳

用同策略的原生输出验证两套桥。以下只读训练 IMU，不读取 GT。真实数据的消息转换在进程内进行，独立于合成流跨进程验收。

```sh
export TIO_ROOT="${TIO_ROOT:-$HOME/data/TIO}"
pixi run --locked -e core test
run=$(mktemp -d)
seq=MH_01_easy
pixi run --locked -e core replay --source EuRoC --sequence "$seq" --native yes --out "$run/predict"
raw="$TIO_ROOT/train/EuRoC/imu/$seq.txt"
pred="$run/predict/EuRoC/$seq.native.tum"
pixi run --locked -e ros1 build/ros1/devel/lib/hsio_ros1/hsio_messages "$raw" "$pred"
pixi run --locked -e ros2 build/ros2/hsio_messages "$raw" "$pred"
```

需检查旧配置时，在回放命令加 `--policy v1` 并给两个 `hsio_messages` 都追加参数 `v1`。

两份 package.xml 使用 `LicenseRef-Unspecified` 和保留域名的维护者地址作为待确认的元数据。正式分发前需要仓库维护者指定真实许可证和联系人。
