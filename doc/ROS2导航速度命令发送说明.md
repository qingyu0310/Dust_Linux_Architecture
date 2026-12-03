# ROS 2 导航速度命令发送说明

日期：2026-12-03。读者：导航、规划等外部进程开发者。

外部进程向主站下发底盘线速度，主站底盘线程在**导航模式**下直接采用该速度，不再叠加遥控量。

## 1. 话题与 QoS

| 项 | 值 |
| --- | --- |
| 话题 | `/ecat/tx_pdo` |
| 类型 | `std_msgs/msg/UInt8MultiArray` |
| data 长度 | **必须 256 字节**，不足或超出整帧作废 |
| 可靠性 | `best_effort` |
| 历史 | `keep_last(1)` |
| 持久性 | `volatile` |
| 建议频率 | 50 Hz（20 ms 一帧），速度不变也要持续发 |

主站只取最新一帧；允许跳帧，不允许停发。

## 2. 256 字节布局

只有前 15 字节有效，其余 241 字节必须填 0。

| 偏移 | 类型 | 内容 |
| ---: | --- | --- |
| 0 | `uint8` | 固定帧头 `0x6B` |
| 1–4 | `float32` | `linear_x`，m/s，向前为正 |
| 5–8 | `float32` | `linear_y`，m/s，向左为正 |
| 9–12 | `float32` | `angular_z`，rad/s；**主站当前忽略**，但必须参与 CRC，填 0 |
| 13–14 | `uint16` | 字节 0–12 的 CRC16，低字节在前 |
| 15–255 | 原始字节 | 填 0 |

- 小端字节序，IEEE-754 单精度；
- 字段紧凑排列，不补齐到 4 字节边界；
- 主站**不做速度限幅**，发送端按机器人允许范围自行约束；
- 拒绝 NaN / 无穷值，主站收到也会判为无效。

## 3. CRC16

| 项 | 值 |
| --- | --- |
| 初值 | `0xFFFF` |
| 多项式 | 右移反射 `0x8408` |
| 最终异或 | 无 |
| 覆盖范围 | 字节 0–12（13 字节） |

参考实现：

```python
def crc16(data):
    crc = 0xFFFF
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc
```

示例：`linear_x = 1.0`、其余为 0 → 字节 0–12 为 `6B 00 00 80 3F 00 00 00 00 00 00 00 00`，CRC = `0xF909`，帧内字节 13–14 为 `09 F9`。

## 4. 超时与失效

- 主站以**最近一次收到完整帧的时刻**计时，**100 ms** 未更新即输出零速度；
- 超时**不会回退到遥控**，导航模式下停发就是停车；
- 错误长度会立即发布失效标记，主站随后切零速度；
- 进程退出前建议持续发送合法零速度帧至少 100 ms。

## 5. 生效条件（主站侧仲裁）

| 条件 | 行为 |
| --- | --- |
| SA 上档 | 最高权限：关闭输出，任何来源都不生效 |
| SA 下档 + SB 上档 | **导航模式**：采用本话题的速度 |
| SA 下档 + SB 中/下档 | 正常模式：由遥控接管，本话题被忽略 |

导航模式下若 100 ms 内没有有效帧，底盘输出零速度。

## 6. 运行环境（主站以 root 运行时必须配）

主站需要原始套接字，通常以 root 运行；外部进程用普通用户时，Fast DDS 默认的共享内存传输跨用户收不到数据（现象：主站日志 `matched_publishers=1 received=0`）。发布端需改为 UDP-only：

```bash
mkdir -p "$HOME/.config/dust"
cat > "$HOME/.config/dust/fastdds_udp.xml" <<'XML'
<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>udp_only</transport_id>
      <type>UDPv4</type>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="udp_only_participant" is_default_profile="true">
    <rtps>
      <userTransports>
        <transport_id>udp_only</transport_id>
      </userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
    </rtps>
  </participant>
</profiles>
XML
```

每次启动外部进程前，在同一个终端执行：

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/.config/dust/fastdds_udp.xml"
```

环境变量必须在创建 ROS Context/Node 之前设置；域号两端必须一致。

## 7. 发送示例

### 7.1 命令行验证（vx = 0.15 m/s）

```bash
ros2 topic pub -r 50 --qos-reliability best_effort /ecat/tx_pdo \
  std_msgs/msg/UInt8MultiArray \
  "{data: [107, 154, 153, 25, 62, 0, 0, 0, 0, 0, 0, 0, 0, 116, 56$(printf ', 0%.0s' {1..241})]}"
```

字节含义：`0.15f` 小端 = `9A 99 19 3E`（154,153,25,62），CRC = `0x3874`（116,56）。

### 7.2 Python 节点

```python
import math
import struct

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy,
)
from std_msgs.msg import UInt8MultiArray


def crc16(data):
    crc = 0xFFFF
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc


def make_command(vx, vy):
    if not (math.isfinite(vx) and math.isfinite(vy)):
        raise ValueError("速度必须为有限数")
    body = struct.pack("<Bfff", 0x6B, vx, vy, 0.0)
    packet = body + struct.pack("<H", crc16(body))
    message = UInt8MultiArray()
    message.data = list(packet.ljust(256, b"\x00"))
    return message


class NavCommandNode(Node):
    def __init__(self):
        super().__init__("nav_ecat_command")
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.publisher = self.create_publisher(UInt8MultiArray, "/ecat/tx_pdo", qos)
        self.linear_x = 0.0
        self.linear_y = 0.0
        self.target_updated_at = 0.0
        self.timer = self.create_timer(0.02, self.send_command)

    def set_target(self, vx, vy):
        struct.pack("<ff", vx, vy)          # 提前验证 float32 可编码性
        self.linear_x = vx
        self.linear_y = vy
        self.target_updated_at = self.get_clock().now().nanoseconds / 1e9

    def send_command(self):
        import time
        fresh = time.monotonic() - self.target_updated_at < 0.1
        vx = self.linear_x if fresh else 0.0
        vy = self.linear_y if fresh else 0.0
        self.publisher.publish(make_command(vx, vy))


def main():
    rclpy.init()
    node = NavCommandNode()
    node.set_target(0.15, 0.0)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
```

## 8. 联调检查

| 现象 | 含义 |
| --- | --- |
| `matched_publishers=0 received=0` | 未发现发布者：检查域号、RMW、UDP 配置 |
| `matched_publishers=1 received=0` | 发现成功但数据没到：跨用户共享内存问题，按第 6 节配 UDP |
| `command received ... len=256` | 主站 ROS 线程已收到帧 |
| 底盘日志 `nav=1 nav_fresh=0` | 导航模式但命令过期/校验失败 → 零速度 |
| 底盘日志 `nav=0` | SB 不在上档，遥控接管 |

底盘日志通过 shell 打开：`log on chassis`。

## 9. 上行状态

`/ecat/rx_pdo` 当前**没有数据**（主站尚未把 TxPDO 发布到 `ecat_rx` 通道），外部进程不能依赖上行反馈判断执行结果。
