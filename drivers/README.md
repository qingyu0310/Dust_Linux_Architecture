# drivers —— 底层通讯/设备驱动层

> 靠近硬件、总线与进程间通讯协议的适配层。`modules/` 和 `project/thread/` 用它，它不认识任何业务。

---

## 1. 放什么

打开设备/共享内存、收发字节/帧、维护总线或同步状态机、把底层错误翻成返回值。

判据：**这段代码如果换一块板卡或传输介质就要改，它属于 `drivers/`。**

## 2. 不放什么

| 不放 | 归哪 |
| --- | --- |
| 目标选择、状态机编排、业务策略 | `project/thread/` |
| PDO 语义、设备能力契约（IMU / 电机 / 遥控） | `modules/` |
| 纯计算（LQR、LESO、PID、滤波、姿态解算） | `algorithm/` |
| 线程间消息契约 | `topic/` |

## 3. 当前已落地驱动

| 路径 | 形态 | 能力 |
| --- | --- | --- |
| `communication/ethercat/ecat.hpp` | 周期过程数据 | 基于 SOEM 的 `Ecat<Out, In>` 模板主站（1 kHz DC SYNC0、长度校验、WKC 监控、不绑定具体 PDO 结构） |
| `communication/shm/` | 零拷贝共享内存 | `ShmMailbox` 双向 `seqlock` 邮箱（`mailbox_protocol.hpp`，协议 `0x48520003`，总长 `88 B`，用于 500 Hz 视觉通信） |

## 4. 新增通讯形态与步骤

| 形态 | 特征 | 落点 | Kconfig 前缀 |
| --- | --- | --- | --- |
| 字节流 | 无序字节，有接收事件，需要缓冲 | `communication/stream/{uart,usb,rs485}/` | `DUST_COM_UART` / `DUST_COM_USB` / `DUST_COM_RS485` |
| 报文 | 定长帧 + ID，有丢帧语义 | `communication/can/` | `DUST_COM_CAN` |
| 周期过程数据 | 固定周期整帧交换 | `communication/ethercat/` | `DUST_COM_ETHERCAT` |
| 共享内存 | 进程间零拷贝双工槽 | `communication/shm/` | 随视觉/通信装配 |

新增驱动四步：
1. `Kconfig` 加 `config DUST_COM_<名字>`（`default n`）
2. 建目录 `communication/<名字>/`，实现 `<名字>.hpp`（及可选 `.cpp`）
3. `CMakeLists.txt` 加 `if(CONFIG_DUST_COM_<名字>)` 块，源文件挂 `framework_drivers`
4. 业务层在 `project/Kconfig` 里 `select DUST_COM_<名字>`

## 5. 设计约束

- **没有第二个实现者之前，不写公共基类。**
- 日志一律使用 `DUST_LOG_*`（`shell/log/log.hpp`），不用 `printf` / `std::cout`。
