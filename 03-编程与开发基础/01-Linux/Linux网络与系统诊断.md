---
type: knowledge
domain: 03-编程与开发基础
level: intermediate
status: active
updated: 2026-12-03
---

# Linux 网络与系统诊断（Networking & Diagnostics）

> 用一条命令判断“是网线没插、IP 不对、端口没开、防火墙拦了，还是 DDS 根本没发现对方”。

## 1. 为什么需要它

多机机器人系统的联调时间里，网络问题往往占一半：

- 上位机 `ros2 topic list` 看不到机器人的话题，两边都在跑，`ping` 也通。
- 遥操作延迟忽高忽低，录包看时间戳，消息成批到达——典型的网络抖动或缓冲区积压。
- 换了车间 WiFi，`ros2` 完全不通，因为路由器隔离了客户端，组播被丢弃。
- 同一个 IP 被两台设备占用，两台机器时通时断。
- 防火墙开了 `ufw`，本机自己通信正常，跨机就断。

这些问题用“重启试试”处理会反复发作，用分层诊断可以 5 分钟内定位。**网络排障的核心是分层**：物理 → 链路/ARP → IP/路由 → 端口/防火墙 → 应用协议（DDS/TCP），每层都有独立的验证命令，不要跳层猜。

与 Windows 对比：Windows 用 `ipconfig`/`netstat`/`Test-NetConnection`，Linux 用 `ip`/`ss`/`nc`；概念一致但命令与输出格式不同。机器人领域以 Linux 为主，且多播、UDP 打洞、时间同步这些能力在 Linux 上更容易验证。

## 2. 前置知识与边界

- 进程与端口：端口是进程的监听资源，`ss` 把端口映射回进程。见 [[03-编程与开发基础/01-Linux/Linux进程线程与调度]]。
- 文件描述符与 `/proc`：socket 也是 fd，可在 `/proc/<pid>/fd` 中看到。
- 脚本编排能力：把诊断步骤写成脚本。见 [[03-编程与开发基础/01-Linux/Shell脚本与文本处理]]。

ROS2 侧背景见 [[07-ROS与机器人仿真/00-ROS2系统教程]] 与 [[07-ROS与机器人仿真/02-ROS2进阶/ROS2通信与TF2]]。

**不覆盖**：内核 netfilter 的完整钩子链、eBPF 抓包、VPN/WireGuard 配置、交换机 VLAN 配置、无线射频层分析。诊断只到“能定位是哪一层”为止。

## 3. 直观理解

### 3.1 一次通信要过的五道门

把两台机器通信想成寄快递：

1. **网卡与链路**：有没有插线、灯亮不亮、是否同一个交换机（物理层）。
2. **ARP/邻居**：知道对方 MAC 吗？同网段直接问，跨网段交给网关（链路层）。
3. **IP 与路由**：地址在不在同一网段，路由表指向哪个出口（网络层）。
4. **端口与防火墙**：目标端口有进程监听吗，中间有没有 `ufw`/`iptables` 拦截（传输层）。
5. **应用协议**：应用层是否握手成功，比如 DDS 的发现、QoS 是否兼容。

`ping` 只验证第 1–3 层，所以“ping 通但 ROS2 不通”极其常见——问题在第 4、5 层。

### 3.2 手算带宽够不够

一路 64 线激光雷达，每帧 6 万点，每点 16 字节（x/y/z/intensity），10 Hz：

$$B = 60000 \times 16 \times 10 = 9.6\ \text{MB/s} \approx 76.8\ \text{Mbit/s}$$

加上 ROS2 序列化开销与重传，实际需要 100 Mbit/s 以上；百兆网卡直接顶满，必须千兆。再算两路相机（1280×720×3 字节×30 Hz ≈ 83 MB/s）就远超千兆，只能压缩或降帧。**先算带宽再排查“丢包”，能避免大量无效工作。**

## 4. 原理与数学

### 4.1 地址、掩码与网段

IPv4 地址 32 位，写成四段十进制。掩码 `/24` 表示前 24 位是网络号，后 8 位是主机号。判断两台机器是否同网段：把 IP 与掩码按位与，结果相同即同网段。

例：`192.168.1.10/24` 与 `192.168.1.20/24` 同网段；`192.168.1.10/24` 与 `192.168.2.20/24` 不同网段，必须经网关。**同网段通信不需要网关，跨网段必须有正确的默认路由**——这是“能 ping 通自己、ping 不通别人”的第一嫌疑。

### 4.2 TCP 与 UDP 的取舍

| 维度 | TCP | UDP |
| --- | --- | --- |
| 连接 | 三次握手，四次挥手 | 无连接 |
| 可靠性 | 重传、排序、去重 | 不保证 |
| 拥塞控制 | 有（慢启动、拥塞避免） | 无，应用自己控 |
| 延迟特征 | 队头阻塞，丢包会拖慢整体 | 丢就丢了，延迟稳定 |
| 机器人用途 | 配置、文件传输、服务调用 | 传感器流、遥控、DDS 默认 |

DDS 默认走 UDP 多播做发现、单播传数据，所以**多播被禁 = 节点互相看不见**，这是 ROS2 多机通信的头号故障。

### 4.3 多播与 ROS_DOMAIN_ID

ROS2 用域（domain）隔离通信，域号映射到一组多播端口。同一域内的节点通过多播互相发现。关键约束：

- 两台机器必须在**同一网段**（多播不跨路由，除非专门配置）；
- `ROS_DOMAIN_ID` 必须一致，不一致就完全看不到对方（端口都不同）；
- `ROS_LOCALHOST_ONLY=1` 会禁用多播，只在本机通信；
- 交换机或 WiFi AP 的“客户端隔离/AP 隔离”会丢弃多播。

## 5. 内部实现与数据流

```mermaid
flowchart TD
    A["现象: 跨机不通"] --> B["ip addr / ip route: 地址与路由"]
    B --> C{"同网段?"}
    C -->|否| D["查默认网关与网关连通性"]
    C -->|是| E["ip neigh: ARP 是否解析到 MAC"]
    E --> F["ss -lunp: 端口是否监听, 绑在哪个地址"]
    F --> G["nc/tcpdump: 包是否到达, 是否被拦"]
    G --> H["应用层: ROS_DOMAIN_ID / QoS / 多播"]
```

### 关键参数表

| 参数 | 作用 | 典型值 | 调错的表现 |
| --- | --- | --- | --- |
| `ROS_DOMAIN_ID` | DDS 域隔离 | 0–101（默认 0） | 两端不一致 → 互相看不见 |
| `ROS_LOCALHOST_ONLY` | 只在本机通信 | 0/1 | 设为 1 → 跨机全断 |
| `ROS_AUTOMATIC_DISCOVERY_RANGE` | 发现范围 | SUBNET/LOCALHOST/OFF | 设为 LOCALHOST → 只发现本机 |
| MTU | 单帧最大载荷 | 1500（以太网） | 不一致或过大 → 大包卡死、小包正常 |
| `net.core.rmem_max` | socket 接收缓冲上限 | 208 KB 起 | 太小 → 高频点云丢包 |

## 6. 工程实现

### 6.1 地址、路由、邻居

```bash
ip -br addr          # 简洁列出所有网卡与地址
ip route             # 路由表
ip neigh             # ARP/邻居表
```

`ip -br` 是 brief 模式（一行一接口）；`ip route` 中 `default via 192.168.1.1 dev eth0` 是默认路由。若 `default` 缺失，跨网段必然不通。

失败输出与含义：

```text
$ ping -c 1 192.168.1.20
PING 192.168.1.20 (192.168.1.20) 56(84) bytes of data.
From 192.168.1.10 icmp_seq=1 Destination Host Unreachable
```

`Destination Host Unreachable` 通常是 ARP 没解析到（对方没开、IP 冲突、VLAN 不对）；`Request timeout` 是包发出去了没回应（防火墙丢 ICMP 或对方不回）。两者指向不同层，不要混为一谈。

### 6.2 端口与服务

```bash
ss -lunp             # 监听中的 UDP 端口 + 进程
ss -ltnp             # 监听中的 TCP 端口 + 进程
ss -s                # 汇总统计
nc -zvu 192.168.1.20 7400    # 探测 UDP 端口(仅检查是否 ICMP 拒绝)
nc -zv  192.168.1.20 22      # 探测 TCP 端口
```

`-l` 监听、`-t` TCP、`-u` UDP、`-n` 不做名字解析、`-p` 显示进程（需 root 才能看到别人的进程名）。`nc -z` 只探测不传数据。

### 6.3 抓包

```bash
sudo tcpdump -i any -nn -c 20 udp port 7400
sudo tcpdump -i eth0 -nn -w /tmp/cap.pcap 'host 192.168.1.20 and udp'
```

`-i any` 所有接口、`-nn` 不解析主机名与端口名、`-c` 抓够 N 个包退出、`-w` 写 pcap 供 Wireshark 分析；末尾是 BPF 过滤表达式。判断依据：**抓包能看到请求但对方没回**说明问题在对端或回程路由；**抓不到任何包**说明发送端没发或本地防火墙拦了。

### 6.4 DNS、防火墙与测量

```bash
resolvectl status | head -20   # 当前 DNS 配置(systemd-resolved)
cat /etc/resolv.conf           # 传统配置
getent hosts robot.local       # 按系统顺序解析
ufw status verbose             # Ubuntu 防火墙状态
sudo iptables -L -n -v         # 传统规则(注意与 nftables 混用)
```

```bash
ping -c 100 -i 0.2 192.168.1.20 | tail -3     # 统计 RTT 抖动与丢包
iperf3 -s                                     # 服务端
iperf3 -c 192.168.1.20 -t 10 -u -b 100M       # 客户端: UDP 打 100Mbit/s 测吞吐与丢包
```

`-i` 发包间隔（普通用户最小 0.2 s）、`-u` UDP 模式、`-b` 目标带宽、`-t` 持续秒数。TCP 测吞吐看 `sender/receiver` 两行，UDP 重点看 `lost` 与 `jitter`。

### 6.5 机器人系统中的落地

多机部署固定四条：① 全部有线或同一 AP、关掉客户端隔离；② 固定 IP（或在 DHCP 里做静态绑定），避免 IP 冲突；③ 两端 `ROS_DOMAIN_ID` 一致且不使用 0（0 是本机调试默认值，易撞车）；④ 高频点云前先 `iperf3` 确认链路余量，再调大 DDS 缓冲与队列深度。

## 7. 实验（无硬件可复现）

【仿真验证】单机 + 虚拟机双网卡即可完成。

### 实验 A：双机/双网卡连通性分层验证

```bash
# 机器 A (192.168.56.10)
ip -br addr; ip route
ping -c 2 192.168.56.20
ss -lunp | head
# 机器 B
python3 -m http.server 8000 --bind 0.0.0.0
# 回到 A
nc -zv 192.168.56.20 8000
curl -sS -o /dev/null -w '%{http_code}\n' http://192.168.56.20:8000/
```

预期：`ping` 有 RTT 统计；`nc` 输出 `succeeded`；`curl` 输出 `200`。若 `ping` 通而 `nc` 失败，问题在第 4 层（防火墙或没监听）；此时 `sudo ufw status` 与 B 上的 `ss -ltnp` 各查一半。

### 实验 B：多播是否可用（ROS2 多机的关键）

```bash
# 机器 A 监听多播
python3 - <<'PY'
import socket, struct
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.bind(("", 45678))
mreq = struct.pack("4sl", socket.inet_aton("239.255.0.1"), socket.INADDR_ANY)
s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
print("listening", s.recvfrom(1024)[0].decode())
PY
# 机器 B 发送
python3 -c "import socket;s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);s.sendto(b'hello-mcast',('239.255.0.1',45678))"
```

预期：A 打印 `listening hello-mcast`。若 A 一直阻塞，说明多播被交换机/AP 隔离或走了错误网卡（多播需要指定出口接口），这就是 ROS2“ping 通但看不到节点”的直接原因。

### 实验 C：带宽与抖动测量

```bash
iperf3 -s &                      # 服务端后台
iperf3 -c 127.0.0.1 -t 5         # TCP 吞吐
iperf3 -c 127.0.0.1 -t 5 -u -b 50M   # UDP 50Mbit/s
kill %1
```

判据：TCP 吞吐应接近链路速率；UDP 模式看 `lost`（正常 0，> 0.1% 需关注）与 `jitter`（有线应 < 1 ms）。用回环地址建立基线，再换真实链路对比，差异即为网络贡献。

## 8. 测试与故障排查

### 8.1 指标

| 指标 | 命令 | 正常 | 异常 |
| --- | --- | --- | --- |
| 丢包率 | `ping -c 100` 的 loss | 0% | > 0.5% 查链路/无线 |
| RTT 抖动 | ping 的 mdev | < 5 ms（有线） | > 20 ms 影响遥操作 |
| 重传 | `ss -ti` 的 retrans | 接近 0 | 持续增长=链路差或有丢包 |
| 带宽余量 | iperf3 | > 需求 2 倍 | 不足则丢帧 |
| 监听端口 | `ss -lunp` | 与设计一致 | 缺端口=节点没起或绑错地址 |

### 8.2 故障树

```text
现象: ROS2 跨机看不到话题
├─ 物理/链路: ip -br addr 状态 DOWN; 网线/交换机
├─ 网段/路由: 掩码不同网段且无 default 路由 -> Destination Host Unreachable
├─ 多播被禁: 实验 B 收不到 -> 交换机隔离/防火墙 drop
├─ 域号不一致: env | grep ROS_DOMAIN_ID 两端不同
├─ 只本机模式: ROS_LOCALHOST_ONLY=1
└─ QoS 不兼容: 一方 BEST_EFFORT 一方 RELIABLE -> 能发现但收不到数据
```

### 8.3 三个真实故障模式

**故障 1：`ping` 通但 `ros2 topic list` 为空**。证据：两端 `ROS_DOMAIN_ID` 一个 0 一个 42；或实验 B 的多播收不到。根因通常是域号不一致或 AP 客户端隔离。修法：统一域号（避开 0），有线直连或关闭隔离；无法改网络时退回单播发现（配置 DDS 的 peers 列表）或改用 `ROS_LOCALHOST_ONLY` + 端口转发。

**故障 2：遥操作延迟周期性飙高**。证据：`ping` 的 `mdev` 大、`iperf3 -u` 报丢包；`ss -ti` 显示 `retrans` 增长。根因：WiFi 重传、链路拥塞（同时传点云）、或 MTU 不一致导致大包分片被丢。修法：拓扑上把控制与点云分网卡/分 VLAN；降低点云带宽（体素滤波、降频）；统一 MTU 1500；控制链路用 UDP 小包 + 应用层心跳。

**故障 3：`Address already in use`**。证据：`ss -ltnp | grep <port>` 显示旧进程仍监听。根因：上一个进程没退出（`SIGTERM` 未处理）或处于 `TIME_WAIT`。修法：先用 `ss` 找 PID 并 `kill -TERM`；服务端开启 `SO_REUSEADDR`；不要为了“快速重启”而无脑 `kill -9`，它会让端口与共享内存残留。

## 9. 常见误区

1. **“`ping` 通了网络就没问题”**：`ping` 只到第 3 层。端口、防火墙、多播、QoS 全在更上层，必须逐层验证。
2. **“IP 能通就说明同一网段”**：跨网段经网关也能通。判断同网段要算掩码，不看是否 ping 通。
3. **“改防火墙最省事就是 `ufw disable`”**：等于把机器暴露在网络上；机器人常在厂内网，风险更高。正确做法是只放行需要的端口/网段。
4. **“ROS2 看不到就是 DDS 坏了”**：绝大多数是网络环境（多播、域号、网段）问题。先做实验 B，再怀疑实现。
5. **“带宽够就行，延迟不重要”**：控制回路对延迟与抖动敏感，100 Mbit/s 链路但 100 ms 抖动，同样无法遥操作。丢包与抖动要分开测。

## 10. 自测与面试

**题 1（概念）** 一台机器 `192.168.1.10/24`，另一台 `192.168.2.20/24`，直连网线，为什么 ping 不通？怎么修？

答：两者不在同一网段，直连时各自认为对方“不在本地链路”，会把包发给默认网关，而直连没有网关。修法：改成同网段（如 `192.168.1.20/24`），或给两端都配对方网段的路由/别名地址。判据是 `ip route` 里是否存在可达对方网段的路由。

**题 2（原理）** 为什么 DDS 依赖多播，多播被禁后还能通信吗？

答：默认发现阶段通过多播向同网段广播“我存在、我订阅什么”，多播被禁则彼此发现不了，即使单播数据通道可用也没有对端地址。可以通信，但需要显式配置单播发现（DDS 的 peer/initial peers 列表），或用 `ROS_DOMAIN_ID` + 固定地址的发现服务器方案。

**题 3（工程）** 要给一台机器人做 5 分钟网络巡检，列出你会在脚本里放的检查项与判据。

答：① `ip -br addr` 确认关键网卡 UP 且有预期 IP；② `ip route` 有默认路由；③ `ping -c 20` 网关丢包 0%、mdev < 5 ms；④ `ping -c 20` 上位机；⑤ `ss -lunp` 关键端口在监听；⑥ 多播自检（实验 B）；⑦ `env | grep ROS_DOMAIN_ID` 与上位机一致；⑧ `iperf3 -u -b <需求带宽>` 丢包 < 0.1%。任一项失败即输出具体层与证据，退出码非 0。

**题 4（排障）** 现场反馈“导航时偶尔失控 1–2 秒后恢复”。你怎么用网络证据判断是不是通信问题？

答：① 在控制器与主控同时 `tcpdump` 抓 30 分钟，比对收包时间戳是否成批到达（成批=积压后突发，典型的缓冲区/重传）；② `ping -i 0.2` 长跑看丢包与 `mdev` 是否与失控时刻相关；③ `ss -ti` 看 `retrans`/`rtt` 尖峰；④ 查 WiFi 漫游日志（`dmesg | grep -i wlan`）是否有切换；⑤ 若是，隔离控制链路到独立网卡，控制包降频、加序列号与超时保护（超时即停车），把“网络抖动”降级为“安全停车”而不是失控。

## 11. 关联

- 前置：[[03-编程与开发基础/01-Linux/Linux进程线程与调度]]（端口属于进程、`/proc` 观测）
- 前置：[[03-编程与开发基础/01-Linux/Shell脚本与文本处理]]（把巡检做成脚本）
- 下游：[[03-编程与开发基础/04-软件开发工具/GDB调试与性能分析]]（进程内部耗时 vs 网络耗时）
- 协作：[[07-ROS与机器人仿真/02-ROS2进阶/ROS2通信与TF2]]（DDS、QoS、TF 的时间同步前提）
- 协作：[[07-ROS与机器人仿真/00-ROS2系统教程]]（多机部署与域配置）
- 测试：[[10-机器人测试与验证/03-性能测试/精度延迟与吞吐测试]]（延迟分解与分位数统计）
- 跨模块：[[04-硬件与传感器/00-机器人传感器与计算平台]]（网口、工业交换机、PoE）
- 跨模块：[[05-嵌入式开发/04-网络通信/TCP UDP与Socket编程]]（应用层协议与重连设计）

## 12. 参考资料

- `man 7 ip`、`man 8 ss`、`man 8 tcpdump`、`man 1 ping`，<https://man7.org/linux/man-pages/>，访问日期 2026-12-03。
- ROS 2 官方文档 The ROS 2 Middleware / DDS 配置与 `ROS_DOMAIN_ID`，<https://docs.ros.org/en/rolling/Concepts/Intermediate/About-Domain-ID.html>，访问日期 2026-12-03。
- iperf3 文档，<https://iperf.fr/iperf-doc.php>，访问日期 2026-12-03。
- Wireshark 显示过滤器参考，<https://www.wireshark.org/docs/dfref/>，访问日期 2026-12-03。
- 具体 DDS 实现的默认端口与多播地址以厂商文档为准（Fast DDS / Cyclone DDS 不同），待核实版本细节。
