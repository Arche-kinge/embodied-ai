# Keil5 与 STM32CubeMX 开发环境

## 一、STM32CubeMX 配置流程
1. **新建工程**：选择对应芯片型号（如 STM32F103C8T6 / STM32F407ZGT6）。
2. **系统配置**：
   - RCC: 配置 HSE（外部高速晶振）。
   - SYS: Debug 模式选择 Serial Wire（避免芯片被锁）。
3. **时钟树配置**：输入晶振频率，配置 PLL，得到最高主频（F103为72MHz，F407为168MHz）。
4. **外设与引脚**：配置引脚功能，设置中断优先级（NVIC）。
5. **工程管理**：Toolchain 选择 MDK-ARM (Keil5)，勾选“生成外设初始化 .c/.h 文件”。
6. **代码生成**：用户代码必须写在 `/* USER CODE BEGIN */` 和 `/* USER CODE END */` 之间，避免重新生成时被覆盖。









## 二、Keil5 设置要点
- 安装对应的 Device Pack（芯片支持包）。
- 魔法棒设置：Debug 选 ST-Link Debugger，勾选 Reset and Run。
- C/C++ 选项卡：勾选 C99 Mode，建议勾选 GNU Extensions。
- 勾选 "Use MicroLIB"（如果重定向了 printf）。







## 三、机器人开发建议
- 熟练使用 `.ioc` 文件管理工程。机器人外设变动频繁（如加一个传感器），用 CubeMX 重新生成最稳妥。
- 统一编码格式：Keil5 建议设置为 UTF-8，避免中文注释乱码。