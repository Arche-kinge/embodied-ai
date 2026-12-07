---
type: knowledge
domain: 05-嵌入式开发
level: intermediate
status: active
updated: 2026-12-03
---

# TCP UDP 与 Socket 编程

> 一句话：TCP 用握手、序号、重传和拥塞控制换来“可靠字节流”，UDP 用最小头部换来“低延迟但可能丢包”；机器人遥控链路要在两者之间做取舍，并用序号、心跳和超时把不可靠变成可管理。

## 1. 为什么需要它

机器人主控与上位机、遥操作手柄、云端平台之间通常走以太网/Wi-Fi。这里的选择直接决定体验：

- 用 TCP 传 100 Hz 遥测：网络一抖，TCP 重传导致“先卡后跳”，操作员看到的位置突然跳变；
- 用 UDP 传控制指令但不加序号：丢一帧没人知道，机械臂可能执行到旧目标；
- 用 TCP 但没处理粘包：一次 `recv` 收到两帧半，解析器崩溃；
- 断网后没有重连：机器人停在原地，操作员以为还在控制。

TCP 与 UDP 的区别不是“可靠 vs 不可靠”这么简单：TCP 保证**字节流按序到达**，代价是延迟不确定；UDP 保证**报文边界**，代价是可能丢、可能乱序。机器人控制通常选 UDP + 应用层序号/时间戳，文件传输、参数下发选 TCP。

## 2. 前置知识与边界

- 前置：[[05-嵌入式开发/02-通讯基础/UART协议与驱动|UART 协议与驱动]] 中的帧、校验、拆包概念。
- 前置：[[05-嵌入式开发/03-机器人通信协议/EtherCAT与工业实时以太网|EtherCAT 与工业实时以太网]] 中的以太网帧与实时性对比。
- 前置：IP 地址、端口、子网、路由的基本概念（可参考 Linux 网络诊断相关笔记，待建设：Linux 网络与系统诊断）。
- 依赖：[[05-嵌入式开发/00-嵌入式实时系统基础|嵌入式实时系统基础]] 中延迟与抖动的定义。
- 范围：TCP/UDP 报文格式、握手挥手、Socket API、心跳重连、延迟/丢包测量、遥控链路设计。
- 不适用：QUIC、WebRTC、DDS 的可靠性 QoS 细节（另见 ROS2 相关笔记）。

## 3. 直观理解

**TCP 像挂号信**：寄出前先确认双方地址（握手），每封信编号（seq），收方回执（ack），没收到就重寄；邮局还会根据拥堵情况自动调整寄送速度（拥塞控制）。好处是不丢不重、按序；坏处是“为了不丢，宁愿等”。

**UDP 像明信片**：写好就扔进邮筒，不确认、不重寄、可能丢、可能后发先至。好处是快、开销小；坏处是可靠性要自己补。

Socket 是“邮局窗口”的编程接口：`socket()` 开窗口，`bind()` 登记地址，`sendto()/recvfrom()` 寄/收，`connect()` 建立长期关系。TCP 与 UDP 用同一套 API 风格，但语义不同。

手算：100 Hz 遥控，每包 20 字节，带宽 $20\times8\times100=16$ kbps，几乎可以忽略；真正的约束是**延迟与抖动**，不是带宽。

## 4. 原理与数学

### 4.1 TCP 报文头

| 字段 | 长度 | 作用 |
| --- | --- | --- |
| 源端口/目的端口 | 各 2 B | 标识应用进程 |
| 序号 seq | 4 B | 字节流编号，用于排序与去重 |
| 确认号 ack | 4 B | 期望收到的下一个字节 |
| 数据偏移 | 4 bit | 首部长度（含选项） |
| 标志位 | 6 bit+ | SYN/ACK/FIN/RST/PSH/URG |
| 窗口 | 2 B | 接收方还能收多少字节（流控） |
| 校验和 | 2 B | 覆盖首部与数据 |
| 紧急指针 | 2 B | 少用 |
| 选项 | 0–40 B | MSS、窗口缩放、SACK、时间戳 |

### 4.2 三次握手与四次挥手

```text
客户端                        服务端
  |  SYN  seq=x            ->  |
  |  <-  SYN+ACK seq=y,ack=x+1 |
  |  ACK  ack=y+1          ->  |
  |        连接建立             |

  |  FIN  seq=u            ->  |
  |  <-  ACK  ack=u+1          |
  |  <-  FIN  seq=v            |
  |  ACK  ack=v+1          ->  |
```

三次握手的目的是同步双方初始序号并确认双向可达；四次挥手是因为 TCP 全双工，两个方向要分别关闭。主动关闭方最后进入 `TIME_WAIT`，等待 2MSL，确保最后一个 ACK 能到达、旧报文不会混淆新连接。

### 4.3 可靠传输与拥塞控制

- **超时重传**：发送方为每个段设 RTO（基于 RTT 估计），超时未确认就重发；
- **快速重传**：收到 3 个重复 ACK，立即重发丢失段，不等超时；
- **慢启动**：拥塞窗口 cwnd 从 1 个 MSS 开始，每收到一个 ACK 翻倍，直到阈值；
- **拥塞避免**：超过阈值后每个 RTT 线性加 1；
- **快速恢复**：丢包时 cwnd 减半而非归零。

带宽时延积（BDP）决定“管道容量”：

$$BDP = BW\times RTT$$

例：100 Mbps、RTT 50 ms，则 $BDP=100\text{M}\times0.05=5\text{Mbit}=625$ KB。若窗口小于 625 KB，吞吐上不去。这也是“跨公网 TCP 慢”的原因之一。

**Nagle 算法**会把小包攒起来再发，**延迟 ACK** 会等一段时间再确认，两者叠加可能造成几十到几百毫秒的延迟。实时控制场景通常设置 `TCP_NODELAY` 关闭 Nagle。

### 4.4 UDP 报文头

| 字段 | 长度 | 作用 |
| --- | --- | --- |
| 源端口 | 2 B | 可选（0 表示无） |
| 目的端口 | 2 B | 必填 |
| 长度 | 2 B | 首部 + 数据 |
| 校验和 | 2 B | 可选（IPv4 中 0 表示不校验） |

UDP 头只有 8 字节，无连接、无重传、无流控。报文边界保留，一次 `sendto` 对应一次 `recvfrom`（或一个完整数据报）。超过 MTU（以太网通常 1500 字节）会被 IP 分片，任一分片丢失整个报文丢弃，因此应用层应控制包长在 MTU 以内（留出 IP/UDP 头，约 1472 字节）。

### 4.5 Socket API 与 I/O 模型

| 调用 | TCP | UDP |
| --- | --- | --- |
| `socket()` | `SOCK_STREAM` | `SOCK_DGRAM` |
| `bind()` | 绑定本地地址 | 同左 |
| `listen()/accept()` | 服务端 | 不需要 |
| `connect()` | 建立连接 | 可记录对端地址 |
| `send()/recv()` | 字节流 | 需 `sendto/recvfrom` |
| 关闭 | `close()` | `close()` |

阻塞 I/O 最简单但会卡住线程；非阻塞 + `select/poll/epoll` 适合单线程处理多连接；机器人上常用“一个收线程 + 一个控制线程 + 队列”的结构。

## 5. 内部实现与数据流

```mermaid
flowchart LR
    A[遥控手柄] -->|UDP 100Hz 指令| B[主控 socket]
    B --> C[序号/时间戳校验]
    C --> D[指令队列]
    D --> E[控制任务 1kHz]
    E --> F[状态回传 UDP]
    F --> A
    B --> G[心跳监测]
    G -->|3 次超时| H[急停/悬停]
```

数据流的关键是“**接收与执行解耦**”：网络线程只负责收包、校验、入队；控制线程按固定周期取最新指令。这样网络抖动不会直接变成控制周期抖动。

## 6. 工程实现

### 6.1 UDP 收发（Python）

```python
import socket, struct, time

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", 9000))
sock.settimeout(0.1)

seq = 0
while True:
    data, addr = sock.recvfrom(64)
    seq_recv, stamp_ms, cmd = struct.unpack("<IHh", data[:8])
    now_ms = int(time.time() * 1000)
    age = now_ms - stamp_ms
    if age > 100:
        continue                      # 过期指令丢弃
    # 入队，由控制线程消费
    send_back = struct.pack("<IH", seq, now_ms)
    sock.sendto(send_back, addr)
    seq += 1
```

`struct` 的格式串决定字节序与对齐：`<` 小端、`I` 无符号 32 位、`H` 无符号 16 位、`h` 有符号 16 位。跨平台协议必须固定字节序，不能依赖本机对齐。

### 6.2 TCP 服务端与拆包（Python）

```python
import socket, struct

srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(("0.0.0.0", 9100))
srv.listen(1)

conn, addr = srv.accept()
conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
buf = b""
while True:
    chunk = conn.recv(4096)
    if not chunk:
        break
    buf += chunk
    while len(buf) >= 4:
        (length,) = struct.unpack("<I", buf[:4])
        if len(buf) < 4 + length:
            break                     # 半包，等更多数据
        payload, buf = buf[4:4 + length], buf[4 + length:]
        handle(payload)
```

TCP 是字节流，`recv` 不保证一次拿到一帧；必须用“长度前缀”或分隔符自行拆包。`TCP_NODELAY` 关闭 Nagle，降低小包延迟。

### 6.3 C 语言 Socket 要点

```c
int fd = socket(AF_INET, SOCK_DGRAM, 0);

struct sockaddr_in addr = {0};
addr.sin_family = AF_INET;
addr.sin_port   = htons(9000);          /* 主机序转网络序 */
addr.sin_addr.s_addr = htonl(INADDR_ANY);

bind(fd, (struct sockaddr *)&addr, sizeof(addr));

struct timeval tv = { .tv_sec = 0, .tv_usec = 100000 };
setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
```

嵌入式 Linux 上还要注意：`SO_REUSEADDR` 避免重启时端口占用；`SO_RCVBUF` 增大接收缓冲以吸收突发；`select/poll` 做多路复用；非阻塞模式下处理 `EAGAIN`。

### 6.4 心跳、重连与失效安全

| 机制 | 做法 | 参数建议 |
| --- | --- | --- |
| 心跳 | 固定周期发心跳包，收方回 ACK | 100–500 ms |
| 超时 | 连续 N 次未收到心跳判失效 | 3 次 |
| 重连 | 指数退避（0.5/1/2/4 s） | 上限 5 s |
| 失效安全 | 超时后停机/悬停/保持最后安全位置 | 必须实现 |
| 序号 | 每包递增，丢弃旧包 | 16/32 位回绕处理 |

### 6.5 机器人中的落地

- **遥操作**：UDP + 序号 + 时间戳，接收端只执行“最新且未过期”的指令；超时即停。
- **参数/日志**：TCP，可靠传输，允许慢。
- **视频**：UDP（RTP）或专用协议，丢帧可容忍，延迟优先。
- **ROS2**：底层 DDS 默认走 UDP，可靠性由 QoS 配置，理解 UDP 有助于排查“偶发丢消息”。

## 7. 实验（无硬件可复现）

**目标**：在本机回环上测量 TCP/UDP 的延迟、抖动与丢包表现。

**环境**：Python 3.10+，仅标准库；Linux 可用 `tc netem` 注入延迟/丢包（需 root）。

**步骤**：

1. 启动 UDP 回显服务端，客户端每 10 ms 发 20 字节带时间戳的包，统计 RTT 的均值、P95、最大值。
2. 用 `tc qdisc add dev lo root netem delay 20ms loss 2%` 注入延迟与丢包，重复统计。
3. 改用 TCP 做同样测试，观察是否有“延迟尖峰”（重传导致）。
4. 计算：100 Hz、20 字节/包，带宽多少？RTT 50 ms 时，操作员看到的状态滞后多少？
5. 模拟断网 1 s，验证心跳超时与重连逻辑是否触发。

**预期输出**：UDP 延迟稳定但 2% 丢包；TCP 无丢包但 P95 延迟显著高于 UDP；状态滞后至少一个 RTT。**成功判据**：统计趋势符合预期。**停止方式**：Ctrl+C 或脚本结束；记得删除 `tc` 规则。

## 8. 测试与故障排查

### 8.1 指标

| 指标 | 定义 | 正常范围 | 异常含义 |
| --- | --- | --- | --- |
| RTT | 往返时延 | 局域网 < 5 ms | 偏大查路由、Wi-Fi、拥塞 |
| 抖动 | RTT 峰峰值/标准差 | < 10 ms | 偏大查无线链路、缓冲 |
| 丢包率 | 丢失包/发送包 | < 1%（控制） | 偏高查信号、MTU、拥塞 |
| 重传率 | 重传段/总段 | < 0.1% | 偏高查链路质量 |
| 连接恢复时间 | 断网到恢复 | < 2 s | 偏长查退避策略 |

### 8.2 抓包判读

用 Wireshark/tcpdump 抓包后：

1. **过滤**：`tcp.port == 9100` 或 `udp.port == 9000`。
2. **看握手**：是否有 SYN → SYN/ACK → ACK；只有 SYN 没有响应，说明对端未监听或被防火墙拦截。
3. **看重传**：`tcp.analysis.retransmission` 过滤，重传多说明丢包或 RTO 太小。
4. **看零窗口**：`tcp.analysis.zero_window`，接收方缓冲满，发送方被阻塞。
5. **看 RST**：连接被对端重置，常见于服务崩溃、端口错、超时。
6. **看 UDP 序号**：应用层序号是否连续，定位丢包发生在哪一跳。

### 8.3 故障树

| 现象 | 可能层次 | 证据 | 验证方法 |
| --- | --- | --- | --- |
| 连接被拒绝 | 端口/服务未启动 | RST 立即返回 | `ss -lntp` 看监听；查防火墙 |
| 连接超时 | 路由/防火墙/对端 | SYN 无响应 | `ping`、`traceroute`、查安全组 |
| 偶发卡顿后跳变 | TCP 重传 | 重传/重复 ACK | 抓包看 RTO；改 UDP 或调优 |
| 小包延迟高 | Nagle+延迟 ACK | 40–200 ms 延迟 | 设 `TCP_NODELAY` |
| 大包全丢 | MTU 黑洞 | 小包通、大包不通 | `ping -M do -s 1472` 探测 |
| 断网不恢复 | 无心跳/无重连 | 连接状态僵死 | 加心跳超时与指数退避 |

### 8.4 三个真实故障模式

1. **TCP 粘包导致解析错位**：一次 `recv` 收到 2.5 帧，代码按“每次一帧”解析，后续全部错位。证据：日志里长度字段异常；对策：长度前缀 + 缓冲区累积。
2. **Wi-Fi 抖动导致遥控“延迟跳变”**：TCP 重传把 30 ms 的抖动放大到 500 ms。证据：抓包看到重传；对策：控制走 UDP，关键指令带序号与过期丢弃。
3. **端口未设 `SO_REUSEADDR`**：程序重启时报“Address already in use”，因为旧连接处于 `TIME_WAIT`。证据：`ss` 显示端口占用；对策：设置 `SO_REUSEADDR`。

## 9. 常见误区

1. **“TCP 一定比 UDP 好”**：TCP 的可靠性以延迟为代价；实时控制更看重“最新数据”，过期数据重传反而有害。
2. **“UDP 一定不可靠”**：应用层加序号、ACK、重传、FEC 后可以做到可控可靠；实时传输常这么做。
3. **“一次 send 对应一次 recv”**：TCP 是字节流，不保留边界；UDP 才保留报文边界。
4. **“带宽够就不会卡”**：延迟、抖动、丢包、拥塞窗口都会影响体验；BDP 不足时带宽再大也跑不满。
5. **“断线后重连就行”**：重连期间机器人必须有失效安全策略，否则会保持最后指令继续运动。

## 10. 自测与面试

**Q1（概念）**：TCP 三次握手为什么不能是两次？

答：两次只能确认“客户端→服务端”可达和客户端序号；服务端无法确认客户端收到了自己的序号，也无法防止历史重复连接请求。三次才能双向确认初始序号。

**Q2（计算）**：100 Mbps 链路、RTT 40 ms，TCP 窗口至少多大才能跑满？

答：$BDP=100\text{M}\times0.04=4\text{Mbit}=500$ KB，窗口至少 500 KB；实际还要考虑协议开销与拥塞控制。

**Q3（工程）**：遥控链路为什么常用 UDP 而不是 TCP？

答：控制指令是“最新值有效”，旧指令重传没有意义；TCP 重传会造成延迟尖峰和队头阻塞。UDP + 序号 + 过期丢弃能保证低延迟，丢包由上层策略处理。

**Q4（排障）**：客户端连不上服务端，如何分层排查？

答：先 `ping` 确认网络可达；再 `telnet ip port` 或 `nc -vz` 确认端口；服务端 `ss -lntp` 看是否监听；查防火墙/安全组；最后抓包看 SYN 是否有响应、是否被 RST。

**Q5（设计）**：如何检测并处理“控制链路失效”？

答：固定周期心跳 + 连续 N 次超时判失效；失效后进入安全状态（停机/悬停/保持）；重连采用指数退避；恢复后先同步状态再接受指令，避免用旧指令突然动作。

## 11. 关联

- 前置：[[05-嵌入式开发/02-通讯基础/UART协议与驱动|UART 协议与驱动]]（帧与拆包）
- 前置：[[05-嵌入式开发/03-机器人通信协议/EtherCAT与工业实时以太网|EtherCAT 与工业实时以太网]]（以太网与实时性）
- 前置：[[05-嵌入式开发/03-机器人通信协议/CAN总线与CANopen|CAN 总线与 CANopen]]（总线对比）
- 下游：[[05-嵌入式开发/05-驱动开发/传感器驱动开发框架|传感器驱动开发框架]]（网络设备抽象）
- 跨模块：[[07-ROS与机器人仿真/00-ROS2系统教程|ROS2 系统教程]]（DDS 底层传输）
- 跨模块：[[04-硬件与传感器/00-机器人传感器与计算平台|机器人传感器与计算平台]]
- 调试：[[05-嵌入式开发/06-通信调试/总线抓包与时序调试|总线抓包与时序调试]]
- 测试：[[10-机器人测试与验证/00-机器人测试体系|机器人测试体系]]

## 12. 参考资料

- IETF, *RFC 9293: Transmission Control Protocol (TCP)*，https://www.rfc-editor.org/rfc/rfc9293 ，访问日期 2026-12-03。
- IETF, *RFC 768: User Datagram Protocol*，https://www.rfc-editor.org/rfc/rfc768 ，访问日期 2026-12-03。
- W. R. Stevens, *TCP/IP Illustrated, Volume 1*（握手、重传、拥塞控制）。
- 待核实：具体 Linux 内核版本的默认 RTO、拥塞控制算法，请以目标系统为准。
