---
type: knowledge
domain: 05-嵌入式开发
level: beginner
status: active
updated: 2026-12-03
---

# MCU 体系结构与存储器映射（Cortex-M）

> 一句话：搞清楚一颗 MCU 上电后“从哪里取指令、变量放在哪、外设怎么被访问、时钟从哪来”，才能在寄存器层面定位死机、跑飞、唤醒失败这类“查不到源码”的问题。

## 1. 为什么需要它

假设你负责一台差速底盘的主控板：STM32 上电后电机纹丝不动，调试器偶尔连得上、偶尔连不上；或者板子跑了几分钟突然复位，日志里什么都没有。此时你面对的不是“某个 API 用错了”，而是**芯片根本没有按你想象的方式启动**。不懂体系结构，只能反复烧录、换板子、猜运气。

具体后果有三类：

1. **启动失败无法定位**：程序从哪条指令开始执行、栈指针初值从哪来、`.data` 段有没有从 Flash 复制到 SRAM，这些都写在启动文件和链接脚本里。不知道这些，就无法解释“为什么全局变量初值是 0 或乱码”。
2. **外设写了没反应**：外设时钟没使能、寄存器被复用功能占用、访问走了错误的 APB 桥，表现都是“代码没错、硬件不动”。
3. **实时性无法保证**：Flash 等待周期、中断延迟、低功耗唤醒时间，决定了控制循环能不能稳定跑在 1 kHz。

它和“直接学 HAL 库”的区别：HAL 是厂商对寄存器的封装，方便但不解释因果。把存储器映射和时钟树弄明白后，HAL 函数在你眼里只是“一组带参数的寄存器写”，出问题时能顺着 HAL 源码往下查到具体位域。本笔记以 STM32（Cortex-M3/M4/M7）为主线，寄存器一律用**符号名**（如 `RCC->CFGR`），具体地址与位定义以芯片参考手册（Reference Manual）对应章节为准，不在此编造数值。

## 2. 前置知识与边界

- 前置：C 语言的指针、数组、结构体与内存布局；知道“对一个地址解引用就是读写内存”这件事。可先读 [[03-编程与开发基础/00-机器人软件工程基础|机器人软件工程基础]] 中的编译与链接部分。
- 前置：二进制/十六进制、位运算（与、或、异或、移位）。这是寄存器编程的全部数学基础。
- 依赖：[[05-嵌入式开发/00-嵌入式实时系统基础|嵌入式实时系统基础]]，其中讲了“实时”到底约束什么。
- 建议先读 [[05-嵌入式开发/01-嵌入式基础/stm32/stm32-概览|STM32 概览]] 建立芯片型号与开发环境的印象。
- 适用范围：ARMv6-M/ARMv7-M 内核的 STM32（F0/F1/F3/F4/L4/H7 等）的启动、映射、时钟、低功耗框架。
- 不适用：Cortex-A 系列的 MMU、多级 Cache、虚拟内存；也不替代具体型号参考手册中逐页的寄存器表。

## 3. 直观理解

把 MCU 想成一个工厂：

| 工厂部件 | MCU 对应 | 作用 |
| --- | --- | --- |
| 车间 | CPU 内核 | 执行指令 |
| 仓库（只读配方） | Flash | 存放程序与常量 |
| 工作台 | SRAM | 存放运行时变量、栈、堆 |
| 专用机器 | 外设（GPIO/定时器/ADC/CAN…） | 与外部世界交互 |
| 厂内道路 | 总线矩阵、AHB/APB | 搬运数据 |
| 全厂节拍 | 时钟树 | 决定一切动作的快慢 |

关键认知：**CPU 眼里没有“内存”和“外设”的区别**，它只会“往某个地址写 32 位数”。这个地址落到 Flash、SRAM 还是某个外设寄存器，由总线译码器决定。所谓“配置外设”，本质就是往特定地址的寄存器写特定比特。

一个手算小例子：某型号 SRAM 起始地址处放了全局数组 `int buf[1024]`，每个 `int` 4 字节，则数组占 4096 字节；若栈向低地址增长、栈大小设为 0x400（1024 字节），链接器必须保证 `.bss` 尾部和栈顶之间不重叠。打开 `.map` 文件就能看到这些数字，这是后面“栈溢出”排查的起点。

## 4. 原理与数学

### 4.1 内核与总线

Cortex-M 采用**改进的哈佛结构**：指令总线（ICode）与数据总线（DCode）分开，可同时取指和取数。M3/M4/M7 的总线接口大致分四类：

| 总线 | 连接对象 | 典型用途 |
| --- | --- | --- |
| ICode | Flash 指令接口 | 取指令 |
| DCode | Flash 数据接口 | 读常量、查表 |
| System | SRAM、外设 | 读写变量与外设寄存器 |
| PPB（私有外设总线） | NVIC、SysTick、SCB、MPU、DWT | 内核级控制与调试 |

外设并不直接挂在 AHB 上，而是经**总线矩阵**分到 AHB，再经**APB 桥**分到 APB1/APB2（低速外设）。这解释了两个常见现象：APB 外设的时钟频率通常低于 HCLK；同一时刻多个主机（CPU、DMA）访问同一从机时，矩阵会仲裁，产生等待周期。

### 4.2 存储器映射

ARM 架构把 4 GB 地址空间按用途分区（Code、SRAM、外设、外部 RAM、外部设备、PPB 等），**具体边界以参考手册“Memory mapping”章节为准**。工程上要记住的是每类区域的访问属性：

| 区域 | 内容 | 访问属性 | 工程含义 |
| --- | --- | --- | --- |
| Code | Flash、系统存储器（厂商 Bootloader）、OTP | 只读（经 Flash 控制器可编程） | 程序与常量；系统存储器用于串口/DFU 下载 |
| SRAM | 主 SRAM、CCM RAM（部分型号） | 可读可写 | 变量、栈、堆；CCM 通常不能被 DMA 访问 |
| 外设 | GPIO/定时器/ADC/CAN 等寄存器 | 可读可写，带副作用 | 读清零、写 1 清零等“读改写语义”不同 |
| PPB | NVIC、SysTick、SCB | 内核私有 | 中断使能、系统复位、异常配置 |

两个易错点：

- **外设寄存器不是普通内存**。有的位“写 1 清零”，有的“读后自动清零”，有的要求 32 位对齐访问。对它们做 `reg |= bit` 这种读改写，可能把“写 1 清零”的标志位误清。
- **位带（bit-band）**：M3/M4 提供位带别名区，把某一位映射成一个 32 位字，写这个字等价于原子地改写那一位。它适合做无锁标志，但 H7 等新内核已不再支持，跨型号代码不要依赖。

### 4.3 启动流程与向量表

上电或复位后，Cortex-M 硬件自动完成两步：

1. 从向量表第 0 项读出**初始主栈指针 MSP**，装入 SP；
2. 从第 1 项读出**复位异常入口地址**，装入 PC，开始执行 `Reset_Handler`。

向量表结构（偏移以“项”为单位，具体字节偏移由每项 4 字节决定）：

| 偏移（字） | 内容 | 说明 |
| --- | --- | --- |
| 0 | 初始 MSP | 通常指向 SRAM 末尾 |
| 1 | Reset_Handler | 复位入口 |
| 2 | NMI_Handler | 不可屏蔽中断 |
| 3 | HardFault_Handler | 硬件错误总入口 |
| 4–14 | MemManage/BusFault/UsageFault/SVC/DebugMon/PendSV/SysTick | 系统异常 |
| 16 起 | IRQ0…IRQn | 外设中断，顺序由芯片决定 |

`Reset_Handler` 的典型工作顺序：调用 `SystemInit()` 配置时钟 → 把 `.data` 段从 Flash 复制到 SRAM → 把 `.bss` 段清零 → 初始化堆栈（若使用）→ 调用 `__libc_init_array()` 跑 C++ 全局构造 → 进入 `main()`。

如果 `.data` 复制或 `.bss` 清零被裁剪错，现象是“全局变量初值随机”“静态对象构造没执行”。这类问题查 `.map` 与启动文件，而不是查业务代码。

### 4.4 时钟树

STM32 的时钟源通常包括 HSI（内部高速 RC）、HSE（外部晶振）、LSI（内部低速）、LSE（外部 32.768 kHz）、PLL。主路径可抽象为：

$$f_{VCO}=f_{in}\cdot\frac{N}{M},\qquad f_{SYSCLK}=\frac{f_{VCO}}{P},\qquad f_{HCLK}=\frac{f_{SYSCLK}}{AHB_{div}}$$

其中 $f_{in}$ 为 PLL 输入（HSE 或 HSI 经分频），$M$ 为输入分频，$N$ 为倍频，$P$ 为系统输出分频；$AHB_{div}$ 为 AHB 预分频。APB1/APB2 再各自分频得到 $PCLK1$、$PCLK2$。

数值例子：HSE = 8 MHz，取 $M=8$、$N=336$、$P=2$，则 $f_{VCO}=8/8\times336=336$ MHz，$f_{SYSCLK}=168$ MHz；若 AHB 不分频，$f_{HCLK}=168$ MHz；APB1 四分频得 42 MHz，APB2 二分频得 84 MHz。这三个数必须与数据手册的“最大频率”约束逐项核对，超频的典型后果是 Flash 读取错误、USB/CAN 时序异常。

**Flash 等待周期**：HCLK 越高，Flash 越跟不上，需要插入 wait state（WS）。WS 数量与电压、频率的对应关系写在数据手册的“Embedded Flash memory”表里，必须按表设置，不能拍脑袋。设错的表现是“调试器单步正常、全速跑飞”。

### 4.5 低功耗模式

| 模式 | 停掉的时钟 | 保留内容 | 典型唤醒源 | 唤醒代价 |
| --- | --- | --- | --- | --- |
| Sleep | 仅 CPU 时钟 | 全部外设与 SRAM | 任意中断 | 几个周期 |
| Stop | 1.2 V 域大部分时钟 | SRAM、寄存器 | EXTI、RTC、LPUART 等 | 数十微秒（需重配时钟） |
| Standby | 1.2 V 域断电 | 仅备份域 | WKUP 引脚、RTC、IWDG | 相当于一次复位 |

工程含义：Stop 模式醒来后，HSE/PLL 通常已关闭，必须重新走一遍时钟配置；Standby 醒来等同复位，变量不保留，只有备份寄存器（RTC/BKP）里的数据还在。很多“唤醒后串口乱码”就是忘了重配时钟。

### 4.6 独立看门狗

IWDG 由独立的 LSI 驱动，即使主时钟挂了也能计数。超时时间近似：

$$t_{IWDG}\approx\frac{4\times 2^{PR}\times(RLR+1)}{f_{LSI}}$$

其中 $PR$ 为预分频编码（对应 4/8/32/64/128/256 分频），$RLR$ 为重装载值，$f_{LSI}$ 典型约 32 kHz（**以数据手册为准**，LSI 精度差，误差可达 ±50%）。例：$PR$ 取 64 分频、$RLR=999$、$f_{LSI}=32$ kHz，则 $t\approx 4\times64\times1000/32000=8$ s。喂狗必须放在“所有关键任务都确认存活”的位置，而不是随便找个定时器中断里喂——后者会让死循环任务永远不被发现。

## 5. 内部实现与数据流

```mermaid
flowchart TD
    A[上电/复位] --> B[硬件取 MSP 与 Reset_Handler]
    B --> C[SystemInit: 时钟/Flash WS]
    C --> D[复制 .data 到 SRAM]
    D --> E[清零 .bss]
    E --> F[初始化 C 库/构造]
    F --> G[main]
    G --> H[外设初始化: 使能时钟→配引脚→配外设]
    H --> I[主循环/RTOS 启动]
    I --> J[中断/DMA 服务]
    J --> I
```

链接脚本把存储器“切块”，核心段如下：

| 段 | 内容 | 存放位置 | 初始化 |
| --- | --- | --- | --- |
| `.isr_vector` | 向量表 | Flash 起始 | 硬件读取 |
| `.text` | 代码、只读常量 | Flash | 无需 |
| `.data` | 有初值的全局/静态变量 | Flash 存初值，运行时在 SRAM | 启动时复制 |
| `.bss` | 初值为 0 的全局/静态变量 | SRAM | 启动时清零 |
| `heap` | `malloc` 动态分配 | SRAM | 运行时增长 |
| `stack` | 局部变量、调用帧 | SRAM | 运行时向低地址增长 |

数据流的关键接口是**总线**：CPU 通过 System 总线读写 SRAM 和外设；DMA 作为另一个主机，不经 CPU 直接把外设数据搬到 SRAM。两者同时访问同一块 SRAM 时由矩阵仲裁，这也是“DMA 一开，主循环变慢”的物理原因。

## 6. 工程实现

### 6.1 链接脚本片段（示意）

```ld
/* 仅示意结构，具体地址与长度必须按芯片数据手册填写 */
MEMORY
{
  FLASH (rx)  : ORIGIN = __FLASH_BASE__,  LENGTH = __FLASH_SIZE__
  RAM   (rwx) : ORIGIN = __RAM_BASE__,    LENGTH = __RAM_SIZE__
}

SECTIONS
{
  .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
  .text       : { *(.text*) *(.rodata*) } > FLASH
  .data       : { *(.data*) } > RAM AT > FLASH   /* 初值存 Flash，运行在 RAM */
  .bss        : { *(.bss*) *(COMMON) } > RAM
  _estack = ORIGIN(RAM) + LENGTH(RAM);           /* 栈顶 */
}
```

逐行要点：`AT > FLASH` 表示 `.data` 的运行地址在 RAM、加载地址在 Flash，启动代码据此复制；`KEEP` 防止向量表被链接器当垃圾回收；`_estack` 必须 8 字节对齐（AAPCS 要求）。

### 6.2 寄存器级时钟配置（以 F4 系列 PLL 为例，符号名为准）

```c
/* 使能 HSE 并等待就绪：RCC->CR 的 HSEON/HSEARDY 位 */
RCC->CR |= RCC_CR_HSEON;
while (!(RCC->CR & RCC_CR_HSERDY)) { /* 超时计数应在此加入 */ }

/* 配置 PLL：M/N/P/Q 与时钟源，位域见参考手册 RCC_PLLCFGR */
RCC->PLLCFGR = (8u  << RCC_PLLCFGR_PLLM_Pos)
             | (336u << RCC_PLLCFGR_PLLN_Pos)
             | (0u  << RCC_PLLCFGR_PLLP_Pos)   /* 00 表示 P=2 */
             | RCC_PLLCFGR_PLLSRC_HSE;

RCC->CR |= RCC_CR_PLLON;
while (!(RCC->CR & RCC_CR_PLLRDY)) { }

/* 切换系统时钟到 PLL，并设置 AHB/APB 分频 */
RCC->CFGR = RCC_CFGR_SW_PLL | RCC_CFGR_HPRE_DIV1
          | RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;
while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) { }
```

HAL 级等价写法是 `HAL_RCC_OscConfig()` + `HAL_RCC_ClockConfig()`，参数来自 CubeMX 生成的 `SystemClock_Config()`。对照着看：HAL 的 `RCC_OscInitTypeDef.PLL.PLLM` 最终就落到 `PLLCFGR` 的对应位域。**注意**：切换时钟前要先增大 Flash WS，否则高频下取指失败；这段顺序在 HAL 里已处理，自己写寄存器时容易漏。

## 7. 实验（无硬件可复现）

**目标**：在没有开发板的情况下，读懂一个 STM32 ELF 文件的存储器布局，并用计算验证时钟配置。

**环境**：Linux 或 Windows + WSL，安装 `arm-none-eabi-gcc` 工具链；准备任意一个 STM32 工程编译出的 `.elf`（可用 STM32CubeIDE 新建空工程生成）。

**步骤**：

1. 查看各段大小：`arm-none-eabi-size -A firmware.elf`。预期输出包含 `.isr_vector`、`.text`、`.data`、`.bss` 的 size 与 VMA/LMA。
2. 查看符号地址：`arm-none-eabi-nm -n firmware.elf | Select-Object -First 20`（PowerShell）或 `arm-none-eabi-nm -n firmware.elf | head -20`（Linux）。确认 `_estack` 在 RAM 末尾、`Reset_Handler` 位于 Flash 起始附近。
3. 用 Python 复算时钟：输入 HSE、M、N、P、AHB/APB 分频，输出 SYSCLK/HCLK/PCLK1/PCLK2，并与 `SystemClock_Config()` 里的注释值比对。
4. 用 `arm-none-eabi-objdump -s -j .isr_vector firmware.elf` 查看向量表前几项，确认第 0 项是 RAM 地址、第 1 项是 Flash 地址。

**成功判据**：`.data` 的 LMA 在 Flash、VMA 在 RAM；`_estack` 8 字节对齐；复算出的 SYSCLK 与工程目标一致；向量表前两项的地址区间正确。

**停止方式**：纯离线分析，无副作用；删除临时文件即可。

## 8. 测试与故障排查

### 8.1 指标

| 指标 | 定义 | 正常范围 | 异常含义 |
| --- | --- | --- | --- |
| 启动时间 | 复位到 `main()` 第一条语句 | 毫秒级（含时钟稳定等待） | 过长多为 HSE 起振失败或超时缺失 |
| RAM 占用率 | (`.data`+`.bss`+heap+stack)/RAM | < 70% | 接近 100% 时栈溢出风险高 |
| Flash 占用率 | `.text`+`.data` 初值/Flash | < 80% | 影响后续 OTA 分区 |
| 时钟误差 | 实测 PCLK 与设计值偏差 | < 1%（晶振决定） | 串口波特率、CAN 位定时全偏 |
| 看门狗余量 | 喂狗周期/超时时间 | < 50% | 余量太小会误复位 |

### 8.2 故障树

| 现象 | 可能层次 | 证据 | 验证方法 |
| --- | --- | --- | --- |
| 上电无反应，调试器连不上 | 供电/复位/启动模式 | 3.3 V 是否正常、BOOT 引脚电平 | 万用表测电源；示波器看 NRST；查 BOOT0 |
| 调试器能连但程序不跑 | 时钟/Flash WS | `SystemInit` 是否卡在 `while` | 在时钟等待循环加超时并点灯 |
| 随机 HardFault | 栈溢出/野指针/对齐 | HardFault 时压栈的 PC/LR | 在 HardFault 里读 MSP 回溯调用栈 |
| 低功耗唤醒后外设异常 | 时钟未恢复 | 唤醒后 PLL/HSE 状态位 | 唤醒后重跑时钟配置并打印 |
| 周期性复位 | 看门狗/电源跌落 | RCC 复位标志寄存器 | 读 `RCC->CSR` 的 IWDGRSTF/PORRSTF |

### 8.3 三个真实故障模式

1. **HSE 起振失败**：外部晶振负载电容不匹配或焊接不良，`HSERDY` 永远不置位，程序死在等待循环。证据：示波器看不到振荡波形；对策：加超时并回退到 HSI，同时上报错误码。
2. **栈溢出踩坏全局变量**：某个递归/大局部数组把栈写穿，覆盖了相邻 `.bss` 变量。证据：某变量“自己变了”；对策：填栈魔数（如 `0xDEADBEEF`）后扫描高水位，或启用 MPU 保护栈边界。
3. **看门狗喂在中断里**：主循环死锁但定时器中断仍在跑，看门狗被持续喂，系统“假活”。证据：输出心跳正常但业务无响应；对策：用“任务签名”机制，只有所有关键任务都置位才喂狗。

## 9. 常见误区

1. **“地址就是内存”**：外设寄存器有副作用，不能当普通变量做读改写。正确做法是查参考手册的“位操作说明”，必要时用 `BSRR`、`写 1 清零` 等专用寄存器。
2. **“主频越高越好”**：提高 HCLK 要同步增加 Flash WS、检查 APB 外设上限、重新核算功耗与散热。超频不会让程序“更快”，只会让时序余量消失。
3. **“HAL 初始化完就万事大吉”**：HAL 只保证寄存器按参数写入，不保证外部电路、时钟源、引脚复用正确。外设不工作先查时钟使能与引脚复用，再查参数。
4. **“Stop 模式醒来就能继续跑”**：Stop 会关掉大部分时钟，醒来必须恢复时钟与外设；Standby 等同复位，变量不保留。
5. **“看门狗越短越安全”**：超时太短会在正常的长耗时操作（如 Flash 擦除）中误复位。应先测最长合法阻塞时间，再留 2 倍余量。

## 10. 自测与面试

**Q1（概念）**：Cortex-M 复位后执行的第一条指令地址从哪里取？MSP 初值呢？

答：都来自向量表。硬件从向量表第 0 项取 MSP 初值装入 SP，从第 1 项取复位入口地址装入 PC。向量表默认位于 Flash 起始（可重定位到 SRAM 并通过 `VTOR` 指定），所以“改向量表”本质是改这两个字。

**Q2（原理）**：为什么提高主频后必须增加 Flash 等待周期？

答：Flash 的读取速度有物理上限，HCLK 升高后一个周期内 Flash 来不及给出数据，必须在总线层面插入等待周期（WS），否则取指得到错误数据。WS 与电压/频率的对应表在数据手册中给出，设少了会跑飞，设多了会浪费性能。

**Q3（工程）**：如何判断一个“随机复位”是看门狗还是电源跌落？

答：读复位标志寄存器（`RCC->CSR` 中的 `IWDGRSTF`、`PORRSTF`、`SFTRSTF` 等）并在启动时打印/保存。看门狗复位通常伴随固定周期，电源跌落则与负载突变（如电机启动）相关，可用示波器同时抓 3.3 V 与 NRST。

**Q4（排障）**：程序单步调试正常，全速运行必死，最可能的原因是什么？

答：时序/并发相关。优先查：Flash WS 是否按全速频率配置；中断优先级与临界区；DMA 与 CPU 竞争同一缓冲区；未加 `volatile` 的共享变量被优化。单步时外设与中断的时序被拉长，掩盖了竞争。

**Q5（设计）**：已知 LSI 约 32 kHz、预分频 64、重装载 999，看门狗超时约多少？若最长的 Flash 擦除耗时 3 s，是否安全？

答：$4\times64\times1000/32000=8$ s。若擦除 3 s，余量 5 s，看似安全；但 LSI 可能偏 ±50%，最坏情况超时约 4 s，仍大于 3 s，但建议把喂狗点放在擦除前后并留足余量，或改用窗口看门狗防止“过早喂狗”。

## 11. 关联

- 前置：[[05-嵌入式开发/00-嵌入式实时系统基础|嵌入式实时系统基础]]、[[05-嵌入式开发/01-嵌入式基础/stm32/stm32-概览|STM32 概览]]
- 前置：[[03-编程与开发基础/00-机器人软件工程基础|机器人软件工程基础]]（编译、链接、ELF 结构）
- 下游：[[05-嵌入式开发/01-嵌入式基础/GPIO与寄存器编程|GPIO 与寄存器编程]]（第一个外设）
- 下游：[[05-嵌入式开发/01-嵌入式基础/中断与DMA|中断与 DMA]]、[[05-嵌入式开发/01-嵌入式基础/RTOS任务调度与实时性|RTOS 任务调度与实时性]]
- 跨模块：[[04-硬件与传感器/00-机器人传感器与计算平台|机器人传感器与计算平台]]（MCU 在系统中的位置）
- 跨模块：[[06-机器人控制与算法/01-控制理论/PID控制器|PID 控制器]]（控制周期由时钟与中断决定）
- 测试：[[10-机器人测试与验证/00-机器人测试体系|机器人测试体系]]
- 调试：[[05-嵌入式开发/06-通信调试/总线抓包与时序调试|总线抓包与时序调试]]

## 12. 参考资料

- ARM, *ARMv7-M Architecture Reference Manual*（DDI 0403），https://developer.arm.com/documentation/ddi0403/latest/ ，访问日期 2026-12-03。
- ARM, *Cortex-M3 Technical Reference Manual*（DDI 0337），https://developer.arm.com/documentation/ddi0337/latest/ ，访问日期 2026-12-03。
- STMicroelectronics, *STM32 系列参考手册（RM）与数据手册（DS）*，https://www.st.com/en/microcontrollers-microprocessors/stm32-32-bit-arm-cortex-mcus.html ，访问日期 2026-12-03；具体寄存器地址与位域以对应型号 RM 为准。
- STMicroelectronics, *AN2606: STM32 system memory boot mode*，https://www.st.com/resource/en/application_note/an2606-stm32-microcontroller-system-memory-boot-mode-stmicroelectronics.pdf ，访问日期 2026-12-03。
- 待核实：各型号 LSI 频率容差与 Flash WS 表，请以具体型号数据手册为准。
