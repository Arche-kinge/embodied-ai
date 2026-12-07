---
type: knowledge
domain: 03-编程与开发基础
level: intermediate
status: active
updated: 2026-12-03
---

# Shell 脚本与文本处理（Bash Scripting & Text Processing）

> 把“每天手动敲十遍的排查命令”固化成可复用、可审查、失败即停的脚本。

## 1. 为什么需要它

机器人项目的日常一大半是文件与文本操作，且高度重复：开现场要启动一串节点、设 6 个环境变量、查 3 个设备节点，漏一个就白跑一趟；跑完 2 小时测试要统计丢帧数、`ERROR` 次数与最长停顿；交付前编译 30 个包要记录哪个失败；200 万行传感器日志 Excel 打不开，却要在 10 秒内算出每个话题的发布频率。

这些用 Python 也能做，但**任何一台 Linux 都能直接跑、不用装依赖**的只有 shell + 标准文本工具。现场没有网络、没有 pip、甚至没有 Python 的干净系统很常见，一条 `awk` 能救命。

分工原则：**shell 负责编排（调谁、什么顺序、失败怎么办），Python 负责计算（复杂结构、算法、画图）**。判断标准：超过 100 行的 shell 应改写 Python。

## 2. 前置知识与边界

- 文件与权限：脚本要有执行位，CRLF 会让 shebang 失效。见 [[03-编程与开发基础/01-Linux/Linux文件系统与权限]]。
- 进程、退出码、信号（`SIGPIPE`）。见 [[03-编程与开发基础/01-Linux/Linux进程线程与调度]]。
- 标准输入/输出/错误这三个 fd 的概念。

背景见 [[07-ROS与机器人仿真/00-ROS与仿真/Linux for ros2/linux复习]]。

**不覆盖**：zsh/fish 特有语法、bash 内建命令全表、PowerShell 完整语法（只给等价写法）、Ansible 等配置管理工具。脚本面向 **bash 4.4+**（Ubuntu 20.04 起默认满足；macOS 自带 3.2 不适用部分语法）。

## 3. 直观理解

### 3.1 管道是流水线，重定向是改接水管

- **管道 `|`** 把左边命令的标准输出接到右边命令的标准输入，两边同时运行、流式传递；`ls | grep bag` 里 `ls` 根本不知道 `grep` 存在。
- **重定向 `>`** 写文件，`>>` 追加，`2>` 接标准错误，`&>` 接两者，`2>&1` 表示“把 fd 2 指向 fd 1 此刻所指的目标”；**`<`** 从文件读入标准输入。

顺序很重要：`cmd > out.log 2>&1` 正确；`cmd 2>&1 > out.log` 错误——stderr 先指向终端，之后 stdout 才改文件，于是错误仍打在屏幕上。

### 3.2 变量展开像“贴纸条”，手算一个统计

`name="lidar"` 后 `echo "device: $name"`，双引号内把 `$name` 换成值；单引号内**不替换**。命令替换 `$(...)` 把输出当字符串，算术展开 `$((...))` 做整数运算。记法：**双引号防空格与通配符，单引号防一切**。

日志形如 `[1700000000.123] [INFO] [lidar]: scan 360 points`，算平均点数：

```bash
awk '{sum += $6; n++} END {printf "mean=%.1f n=%d\n", sum/n, n}' scan.log
```

`awk` 按空白分词，`$6` 是第 6 列（`360`）；`sum`/`n` 自动初始化为 0；`END` 在所有行处理完后执行。这是 shell 文本处理的典型形态：**用列号定位字段，用累积变量做聚合**。

## 4. 原理与数学

### 4.1 退出码与 `set -euo pipefail`

命令返回 0–255 的退出码，`$?` 取上一个；0 成功，非 0 失败（含义由程序定义）。脚本默认**不因某条命令失败而停止**，可能“前半段失败、后半段在错误状态上继续跑”。

| 写法 | 作用 | 不写的后果 |
| --- | --- | --- |
| `set -e` | 命令失败立即退出 | 失败被忽略，继续用脏数据 |
| `set -u` | 引用未定义变量即报错退出 | `rm -rf "$DIR/"` 中 `$DIR` 为空 → 删根 |
| `set -o pipefail` | 管道任一环节失败则整体失败 | 上游 `false` 被下游 `tee` 掩盖成 0 |

`set -e` 的例外：`if cmd`、`cmd || fallback`、`while cmd`、`! cmd` 中的失败**不触发退出**（你已显式处理）。复杂脚本常配 `set -E`（`errtrace`）与 `trap ERR` 打印失败行号。

推荐头部：`#!/usr/bin/env bash` + `set -euo pipefail` + `IFS=$'\n\t'`。`IFS` 改为换行与制表符，避免按空格分词把带空格的文件名拆开。

### 4.2 引号与展开规则

| 写法 | 变量替换 | 分词 | 通配符 | 用途 |
| --- | --- | --- | --- | --- |
| `"$var"` | 是 | 否 | 否 | 默认选择，安全 |
| `$var` | 是 | 是 | 是 | 仅在明确要分词时 |
| `'$var'` | 否 | 否 | 否 | 字面量、正则、JSON 片段 |
| `"${var}"` | 是 | 否 | 否 | 后面紧跟字母数字时必须用花括号 |
| `"${arr[@]}"` | 是 | 每元素独立 | 否 | 遍历数组的正确方式 |

### 4.3 条件判断

`[ ... ]` 是 `test` 命令的别名；`[[ ... ]]` 是 bash 关键字，**优先用它**：不做分词与通配符展开，支持 `=~` 正则与 `&&`/`||`、字符串 `==`。数值比较用 `(( ))`：

```bash
if [[ -f "$cfg" && "$mode" == "run" ]]; then ...
if (( count > 10 )); then ...
```

文件测试：`-f` 普通文件、`-d` 目录、`-x` 可执行、`-s` 非空、`-r/-w` 可读可写。

## 5. 内部实现与数据流

```mermaid
flowchart LR
    A["scan.log 200万行"] --> B["grep 过滤 ERROR"]
    B --> C["sed 抽取时间戳与模块"]
    C --> D["awk 聚合计数"]
    D --> E["sort -k2 -nr"]
    E --> F["head -10 得 Top10"]
    F --> G["报告片段 + 退出码"]
```

执行要点：管道各段**并行启动**，`head` 读够就退出，上游收到 `SIGPIPE` 终止；在 `pipefail` 下这可能让整条管道“失败”，需要 `|| true` 或让 `awk` 内提前 `exit`。

### 关键参数表

| 工具 | 常用参数 | 作用 | 常见误用 |
| --- | --- | --- | --- |
| `grep` | `-r -n -i -E -c -o -A/-B/-C` | 过滤 | 内容含 `.` 却忘 `-F`，被当正则 |
| `sed` | `-i` 原地改、`-E` 扩展正则、`s///g` | 行级替换 | macOS 的 `-i` 需额外参数，脚本不跨平台 |
| `awk` | `-F` 分隔符、`-v` 传变量、`NR` 行号、`NF` 列数 | 列级聚合 | 默认按空白分词，字段含空格就错位 |
| `find` | `-name -type -mtime -size -maxdepth -print0` | 找文件 | 管道接 `xargs rm` 遇空格文件名会炸 |
| `xargs` | `-0` NUL 分隔、`-n` 每次几个、`-P` 并行、`-I{}` | 批量执行 | 不加 `-r` 时无输入也会执行一次 |

## 6. 工程实现

### 6.1 完整的日志统计脚本

保存为 `log_stats.sh`，`chmod +x` 后运行。

```bash
#!/usr/bin/env bash
set -euo pipefail
IFS=$'\n\t'

LOG="${1:-}"
if [[ -z "$LOG" || ! -r "$LOG" ]]; then
  echo "usage: $0 <logfile>" >&2
  exit 2
fi

echo "== file: $LOG =="
echo "lines:    $(wc -l < "$LOG")"
echo "errors:   $(grep -c -E '\[ERROR\]' "$LOG" || true)"
echo "warnings: $(grep -c -E '\[WARN' "$LOG" || true)"

echo "== top modules by ERROR =="
grep -E '\[ERROR\]' "$LOG" \
  | sed -E 's/.*\[ERROR\] \[([a-z_0-9]+)\].*/\1/' \
  | sort | uniq -c | sort -rn | head -5

echo "== scan rate =="
awk '/scan/ {
       line = $0; sub(/^\[/, "", line); split(line, p, "]");
       s = p[1] + 0;
       if (s > 0) cnt[int(s)]++;
     }
     END {
       n = 0; total = 0;
       for (b in cnt) { n++; total += cnt[b]; }
       if (n > 0) printf "buckets=%d avg=%.1f msg/s\n", n, total / n;
       else print "no scan lines";
     }' "$LOG"
```

关键行：`LOG="${1:-}"` 取第一个参数、缺省空串（`:-` 给默认值）并兼容 `set -u`；`>&2` 把用法打到标准错误；`grep -c ... || true` 吞掉“无匹配返回 1”，否则 `set -e` 会中断；`sed -E` 启扩展正则，`(...)` 是捕获组、`\1` 是反向引用；awk 用 `sub` 去行首 `[`、`split` 按 `]` 取时间戳、`+ 0` 强制转数值。

**不要用三参数 `match($0,/re/,arr)`**——那是 gawk 扩展，Ubuntu 默认的 mawk 会直接报错，脚本换台机器就崩。

### 6.2 循环、函数与数组

```bash
declare -A seen              # 关联数组 (bash 4+)
for f in /var/log/robot/*.log; do
  [[ -e "$f" ]] || continue  # 通配符无匹配时字面量仍在, 必须判存在
  seen["$(basename "$f" .log)"]=$(wc -l < "$f")
done
for k in "${!seen[@]}"; do printf '%-20s %8s lines\n' "$k" "${seen[$k]}"; done

retry() {
  local n=$1; shift
  local i
  for ((i = 1; i <= n; i++)); do
    "$@" && return 0
    echo "retry $i/$n failed: $*" >&2
    sleep 1
  done
  return 1
}
retry 3 ping -c 1 -W 1 192.168.1.10
```

`local` 限定作用域；`shift` 把第一个参数移出以便 `"$@"` 传余下参数；`"$@"` 加引号才能保留每个参数里的空格。

### 6.3 定时任务

```bash
crontab -e
# 每 10 分钟删除 7 天前的 bag, 输出追加到日志
*/10 * * * * find /data/bags -name '*.db3' -mtime +7 -delete >> /var/log/cleanup.log 2>&1
```

字段顺序：分 时 日 月 周。cron 的环境极简（`PATH` 常只有 `/usr/bin:/bin`），脚本内要用绝对路径或在 cron 行首设 `PATH=`。需要“开机即跑、登录前”用 systemd timer 更可靠（日志进 journald、支持 `OnBootSec`、失败可重试）。

## 7. 实验（无硬件可复现）

【仿真验证】只用 bash 与 coreutils。

### 实验 A：构造日志并统计

```bash
cd /tmp && mkdir -p shell_lab && cd shell_lab
awk 'BEGIN{for(i=1;i<=1000;i++){printf "[%d.%03d] [INFO] [lidar]: scan %d points\n", 1700000000+int(i/10), i%1000, 300+i%50; if(i%137==0) printf "[%d.%03d] [ERROR] [lidar_driver]: timeout\n", 1700000000+int(i/10), i%1000}}' > scan.log
wc -l scan.log      # 1000 scan.log
```

再运行 6.1 的脚本，预期片段：

```text
== file: scan.log ==
lines:    1000
errors:   7
== top modules by ERROR ==
      7 lidar_driver
== scan rate ==
buckets=100 avg=10.0 msg/s
```

成功判据：`errors` 为 7（137×7=959≤1000）、`avg` 为 10.0（每 0.1 s 一条）。若 `errors` 为 0，检查 `grep -c` 的退出码是否提前中断了脚本；若 `avg` 不对，检查时间戳列是否错位。

### 实验 B：两个必须养成的安全习惯

```bash
bash -c 'ls /nonexist 2>&1 > out2.txt'; cat out2.txt   # 文件为空, 错误在屏幕
bash -c 'set -u; rm -rf "$DIR/"'; echo "exit=$?"        # DIR: unbound variable, exit=1
mkdir -p "a b" && touch "a b/x 1.tmp"
find "a b" -name '*.tmp' -print0 | xargs -0 -n 1 echo "would delete:"
```

判据：能画 fd 表解释第一个文件为何为空；`set -u` 那次**没有任何删除发生**（去掉 `set -u` 后空变量会执行 `rm -rf /`，**只允许在一次性容器里验证**）；去掉 `-print0`/`-0` 后带空格文件名被拆成多参数、`rm` 报 `No such file`。

## 8. 测试与故障排查

### 8.1 指标与判据

| 指标 | 命令 | 正常 | 异常 |
| --- | --- | --- | --- |
| 语法 | `bash -n script.sh` | 无输出 | 报行号 |
| 静态检查 | `shellcheck script.sh` | 无 SC 警告 | 逐条修 |
| 展开跟踪 | `bash -x script.sh` | 每行 `+ 命令` | 定位被展开空的变量 |
| 幂等性 | 连跑两次 | 结果一致 | 第二次报错或重复追加 |
| 退出码 | `./s.sh; echo $?` | 0 | 2 用法错、1 运行错 |

### 8.2 故障树

```text
现象: 脚本行为与手动执行不一致
├─ 解释器/编码层: file 显示 CRLF; bash -n 报怪符号 -> sed -i 's/\r$//'
├─ 展开层: bash -x 显示变量被拆成多参数 -> 全部加双引号
├─ 环境层: cron/systemd 下 PATH/PWD 不同 -> echo "$PATH" "$PWD"
├─ 失败传播层: set -e 被 if/|| 绕过 -> 关键步骤显式 exit 1
└─ 并发层: 固定临时文件名冲突 -> 用 mktemp
```

### 8.3 三个真实故障模式

**故障 1：本机能跑，机器人上 `command not found`**。证据：`journalctl -u robot-start -n 50` 显示 `ros2: command not found`，脚本里 `echo "$PATH"` 只有 `/usr/bin:/bin`。根因：非登录 shell 不读 `~/.bashrc`，ROS 的 `setup.bash` 没被 source。修法：脚本内显式 `source /opt/ros/humble/setup.bash` 或用绝对路径；systemd 用 `Environment=`/`EnvironmentFile=`。

**故障 2：`set -e` 没生效，错误被静默吞掉**。现象是脚本以 0 退出但产物缺失。根因：命令处在 `if`、`||`、`!` 等例外上下文，或管道未开 `pipefail`，或函数内失败未传播。修法：开 `pipefail`；关键步骤显式 `|| { echo "step X failed" >&2; exit 1; }`；用 `trap 'echo "ERR at line $LINENO"' ERR`。

**故障 3：批量操作被空格/中文文件名搞乱**。证据：文件名含空格，`xargs` 按空白分词后 `rm` 报一堆 `No such file` 甚至误删。修法：`-print0` + `xargs -0`；或 `find ... -exec rm {} +`（`+` 批量传参且不分词）；循环里用 `while IFS= read -r -d '' f`。文件名含换行时只有 NUL 分隔安全。

## 9. 常见误区

1. **“`$var` 和 `"$var"` 一样”**：不加引号会分词 + 通配符展开，带空格路径直接裂开，`*` 可能被展开成当前目录全部文件名。除非明确要分词，**永远加引号**。
2. **“`set -e` 能兜住所有错误”**：命令在 `if`/`while`/`||`/`!` 中、函数返回值被忽略、管道未开 `pipefail` 时都会漏。它只是第一道网。
3. **“`grep` 没找到就是脚本坏了”**：无匹配返回 1，在 `set -e` 下会终止脚本。统计类命令要 `|| true`，或改用 `grep -c` 并接受 0。
4. **“用 shell 写业务逻辑没关系”**：超过 100 行、需要数据结构、需要测试的脚本应迁到 Python；shell 的错误处理与测试生态太弱。

## 10. 自测与面试

**题 1（概念）** `cmd > out.log 2>&1` 与 `cmd 2>&1 > out.log` 有什么区别？画出 fd 指向。

答：前者先让 fd1 指向 `out.log`，再让 fd2 **复制 fd1 当前的目标**，两者都写文件。后者先把 fd2 指向 fd1 此刻的目标（终端），再把 fd1 改成 `out.log`，于是 stdout 进文件、stderr 仍在终端。记忆法：重定向从左到右生效，`2>&1` 复制的是“此刻”fd1 的目标而不是编号。

**题 2（原理）** 为什么 `find . -name '*.log' | xargs rm` 不安全？给出两种安全写法。

答：`xargs` 默认按空白（含空格、换行）分词，带空格的文件名会被拆成多个参数，导致删错或报错。安全写法：① `find . -name '*.log' -print0 | xargs -0 rm -f`；② `find . -name '*.log' -exec rm -f {} +`（`+` 批量传参、不经 shell 分词）。真删之前先用 `echo` 干跑一遍。

**题 3（工程）** 写脚本检查 `/dev/ttyUSB0`、`/dev/ttyUSB1` 与 `ros2` 是否就绪，缺失就报原因并非 0 退出，全就绪打印 OK；须兼容 `set -euo pipefail`。

答：

```bash
#!/usr/bin/env bash
set -euo pipefail
missing=0
for dev in /dev/ttyUSB0 /dev/ttyUSB1; do
  if [[ ! -e "$dev" ]]; then echo "MISSING device: $dev" >&2; missing=1
  elif [[ ! -r "$dev" || ! -w "$dev" ]]; then echo "NO PERMISSION: $dev (add to dialout)" >&2; missing=1
  fi
done
if ! command -v ros2 >/dev/null 2>&1; then
  echo "MISSING command: ros2 (source /opt/ros/humble/setup.bash)" >&2; missing=1
fi
(( missing == 0 )) || exit 1
echo "OK: devices and ros2 ready"
```

要点：`command -v` 比 `which` 更标准且无额外输出；`if`/`||` 上下文让 `set -e` 不会误杀；`missing` 累加而非立即退出，可一次报全所有缺失项。

**题 4（排障）** 每天凌晨 3 点的备份脚本手动执行正常，cron 里总生成 0 字节文件。排查步骤？

答：① `grep CRON /var/log/syslog` 确认真的执行；② crontab 里加 `>> /tmp/cron.log 2>&1` 拿真实报错；③ 查 `PATH`（只有 `/usr/bin:/bin`）与命令是否绝对路径；④ 查工作目录（cron 的 `$PWD` 是 `$HOME`），相对路径会指错；⑤ 查权限、umask 与文件属主；⑥ 查是否依赖 `~/.bashrc` 的环境（cron 不加载）；⑦ 用 `env -i /bin/bash -c '/path/script.sh'` 复现最小环境。

## 11. 关联

- 前置：[[03-编程与开发基础/01-Linux/Linux文件系统与权限]]（执行位、路径、`find` 的前置概念）
- 前置：[[03-编程与开发基础/01-Linux/Linux进程线程与调度]]（退出码、信号、`SIGPIPE`）
- 下游：[[03-编程与开发基础/01-Linux/Linux网络与系统诊断]]（把 `ss`/`ping` 编排成巡检脚本）
- 下游：[[03-编程与开发基础/04-软件开发工具/CMake构建系统]]（构建脚本与 `colcon` 编排）
- 协作：[[03-编程与开发基础/04-软件开发工具/Git版本控制工作流]]（提交前钩子、批量改名）
- 测试：[[03-编程与开发基础/05-计算机基础/单元测试与自动化测试]]（脚本的自动化测试与 CI）
- 测试：[[10-机器人测试与验证/07-日志与故障排查/ROS2日志与rosbag分析]]（日志统计脚本的正式版）
- 跨模块：[[07-ROS与机器人仿真/00-ROS2系统教程]]（`ros2` 命令行与环境变量）

## 12. 参考资料

- GNU Bash Reference Manual（"Shell Expansions"、"Redirections" 两章），<https://www.gnu.org/software/bash/manual/bash.html>；风格约定见 <https://google.github.io/styleguide/shellguide.html>，访问日期 2026-12-03。
- ShellCheck 规则库，<https://www.shellcheck.net/wiki/>，访问日期 2026-12-03。
- `man 7 glob`、`man 1 find`、`man 1 xargs`；gawk 手册 <https://www.gnu.org/software/gawk/manual/>，访问日期 2026-12-03。
- cron 与 systemd timer 差异以 `man 5 crontab`、`man 5 systemd.timer` 为准；awk 实现差异以 `awk --version` 为准（mawk 不支持三参数 `match`），待核实具体发行版默认实现。
