---
type: knowledge
domain: 03-编程与开发基础
level: intermediate
status: active
updated: 2026-12-03
---

# Linux 文件系统与权限（Filesystem & Permissions）

> 解释“文件明明在那里却打不开”和“磁盘没满却写不进去”这两类机器人现场最常见故障的底层原因与修法。

## 1. 为什么需要它

机器人部署现场几乎不出现“算法写错了”这种干净错误，出现的是：

- 插上雷达，`ls /dev/ttyUSB0` 能看到设备，程序却报 `Permission denied`。
- `rosbag record` 录 20 分钟突然退出，日志写 `No space left on device`，可 `df -h` 显示还有 40% 空闲。
- 从 Windows 拷进来的 `start.sh` 报 `bad interpreter: /bin/bash^M`。
- 用 `sudo` 跑过一次节点，之后普通用户再也写不了日志目录。

这些问题的共同点是：**Linux 把文件内容、文件身份、访问许可分开管理**。不懂这个分层，只能靠 `chmod 777` 碰运气；懂了，任何 `Permission denied` 都能在三分钟内定位到具体哪一层拒绝了你。

与 Windows 对比：Windows 用盘符 + ACL、权限多靠图形界面继承；Linux 用单一目录树 + 每文件一个 inode + 9 个权限位，权限是**进程身份与文件属性的一次比较**。机器人开发与部署 90% 发生在 Linux（Ubuntu + ROS2），这套模型是硬门槛。

## 2. 前置知识与边界

- 进程与凭证：权限比较的是进程的 uid/gid 及附加组，不是“你登录的账号”。见 [[03-编程与开发基础/01-Linux/Linux进程线程与调度]]。
- 文件描述符：`open` 成功后拿到整数 fd，指向内核打开文件表，与文件名解耦。
- 基本命令：`cd`、`ls`、`cp`、`mv`、`rm`。

背景可参考 [[07-ROS与机器人仿真/00-ROS与仿真/Linux for ros2/linux复习]] 与 [[03-编程与开发基础/00-机器人软件工程基础]]。

**不覆盖**：SELinux/AppArmor 的完整策略（Ubuntu 桌面默认不拦普通路径）、ext4 日志与 fsck 恢复、NFS/overlayfs 特殊语义、WSL 的 9P 性能问题。遇到时按第 8 节故障树定位即可。

## 3. 直观理解

### 3.1 目录是“名字 → 编号”的表

把文件系统想成图书馆：**inode**（index node，索引节点）是馆藏卡，记录页数（大小）、书架位置（数据块指针）、谁能借（权限）、被几个目录登记（链接计数），每张卡有唯一编号；**目录**是索引盒，装着“书名（文件名）→ 卡片号”的记录，目录自己也有卡；**文件名不是文件**，只是索引里的一行。

```bash
mkdir -p ~/lab && cd ~/lab
echo "hello robot" > a.txt
ln a.txt a_hard.txt          # 硬链接
ln -s a.txt a_soft.txt       # 符号链接（软链接）
ls -li
```

预期输出（inode 号与时间会不同）：

```text
total 8
131074 -rw-r--r-- 2 user user 12 Dec  3 10:01 a.txt
131074 -rw-r--r-- 2 user user 12 Dec  3 10:01 a_hard.txt
131075 lrwxrwxrwx 1 user user  5 Dec  3 10:01 a_soft.txt -> a.txt
```

逐列：`131074` inode 号、`-rw-r--r--` 类型+权限、`2` 硬链接计数、`user user` 属主与属组、`12` 字节数。关键观察：两个硬链接 **inode 相同、计数为 2**，是同一份数据的两个名字；软链接有**自己的 inode**，内容只是字符串 `a.txt`。

### 3.2 手算权限

`rwxr-x---` 拆三组三位：

| 组 | 字符 | 八进制 | 对文件 | 对目录 |
| --- | --- | --- | --- | --- |
| 属主 user | rwx | 7 | 读、写、执行 | 列目录、建删文件、进入 |
| 属组 group | r-x | 5 | 读、执行 | 列目录、进入 |
| 其他 other | --- | 0 | 无 | 无 |

所以 `750` = `rwxr-x---`。**目录的 `x` 位是“能否穿过这扇门”**：没有 `x` 时即便有 `r` 也只能看到文件名，不能 `stat`、不能进入。这解释了绝大多数“文件明明是 644 却读不了”的怪事——是父目录缺 `x`。

## 4. 原理与数学

### 4.1 目录树与 FHS

Linux 只有一棵树，根是 `/`。文件系统层次标准（FHS）规定各目录职责：

| 路径 | 用途 | 机器人相关注意 |
| --- | --- | --- |
| `/etc` | 系统配置 | 网络、udev 规则、`/etc/robot` |
| `/var/log` | 日志 | 长期运行会撑满，需 logrotate |
| `/home/<user>` | 用户数据 | 工作空间 `~/ros2_ws` |
| `/opt` | 第三方软件 | `/opt/ros/humble` 安装位置 |
| `/dev` | 设备文件 | `/dev/ttyUSB0`、`/dev/video0` |
| `/proc`、`/sys` | 内核虚拟文件系统 | 读温度、CPU 频率、USB 信息 |
| `/tmp` | 临时文件 | 重启清空，勿存标定结果 |

### 4.2 inode 里有什么

保存：类型与权限位、属主 uid/gid、大小、atime/mtime/ctime、链接计数、数据块指针（ext4 用 12 个直接块 + 一级/二级/三级间址）。**inode 不保存文件名**。三个推论：① 同目录内 `mv` 只改目录项，瞬间完成；② 硬链接不能跨文件系统（inode 号只在单文件系统内唯一）；③ **inode 数量在格式化时固定**，小文件过多会耗尽 inode，此时“磁盘有空间”仍写不进新文件。

### 4.3 权限判断顺序（内核视角）

打开 `/home/user/ws/config.yaml` 时，内核沿路径逐级要求 `x`，末级按打开方式要求 `r`/`w`。任一级失败返回 `EACCES`（errno 13）。比较规则：

- uid 为 0（root）跳过大部分检查（仍受只读挂载、`immutable` 属性限制）；
- 进程 uid == 文件 uid → 用属主三位；
- 否则进程 gid 或任一附加组 == 文件 gid → 用属组三位；
- 否则用 other 三位。

**只匹配一次，不取并集**。所以会出现“属主权限比组权限小”时属主反而吃亏的情况。

### 4.4 umask：新文件的默认权限

新建文件 `666 & ~umask`，新建目录 `777 & ~umask`。`umask 022` → 文件 644、目录 755；`umask 077` → 文件 600、目录 700。语义是**从默认权限里减掉哪些位**，不是“设置成什么”。

## 5. 内部实现与数据流

```mermaid
flowchart LR
    A["open(path)"] --> B["路径解析: 每级目录要求 x"]
    B --> C["取末级 inode"]
    C --> D{"uid/gid 匹配"}
    D -->|属主| E["owner 三位"]
    D -->|属组| F["group 三位"]
    D -->|其他| G["other 三位"]
    E --> H{"权限足够"}
    F --> H
    G --> H
    H -->|否| I["EACCES"]
    H -->|是| J["分配 fd"]
    J --> K["读写数据块: 受空间/inode/只读挂载限制"]
```

写文件还有第二道关：数据块是否够（`df -h`）、inode 是否够（`df -i`）、挂载是否只读（`mount` 里带 `ro`）、磁盘配额（`quota`）。四者任一失败都会报 `ENOSPC` 或 `EROFS`，但上层程序常简化成“保存失败”。

## 6. 工程实现

### 6.1 命令逐参数

```bash
id                                                   # 当前 uid/gid 与附加组
stat -c '%n inode=%i mode=%a uid=%u gid=%g links=%h' a.txt
```

`stat -c` 用格式串输出：`%i` inode、`%a` 八进制权限、`%u/%g` 数字 uid/gid、`%h` 硬链接数。

```bash
chmod 640 config.yaml       # 属主 rw, 属组 r, 其他无
chmod u+x start.sh          # 只给属主加执行位
chmod -R g+rws shared_dir   # 递归 + 组可写 + setgid(新文件继承属组)
sudo chown -R user:user ~/ros2_ws
sudo chown root:root /etc/robot/robot.yaml
```

`-R` 递归；`u/g/o/a` 指属主/属组/其他/全部；`+/-/=` 增/删/设定；`s` 为 setuid/setgid（目录上的 setgid 让新建文件继承属组，团队目录常用）。普通用户不能把文件送给他人，否则 `Operation not permitted`。

```bash
ln -s /opt/ros/humble/setup.bash ~/setup_ros.sh   # 软链接: 可跨文件系统、可指目录
ln data.bag data_link.bag                         # 硬链接: 同文件系统、不能指目录
df -h          # 分区空间
df -i          # inode 使用率
du -sh /var/log/* | sort -h | tail -5
```

```bash
ls -l /dev/ttyUSB0
# crw-rw---- 1 root dialout 188, 0 Dec  3 10:00 /dev/ttyUSB0
sudo usermod -aG dialout $USER     # 加组, 需重新登录生效
```

`c` 表示字符设备，`dialout` 组决定谁能访问串口。`-aG` 是“追加到附加组”，漏掉 `-a` 会把用户从其他组里踢出去，属危险操作。

```bash
lsblk                                # 块设备与挂载点
sudo mount /dev/sdb1 /mnt/data       # 挂载
sudo mount -o remount,rw /           # 只读根分区改回可写
```

`-o` 传挂载选项（`ro`/`rw`/`noexec`/`nosuid`）。U 盘拔前必须 `umount`，否则可能丢数据并留下需 fsck 的状态。

### 6.2 在机器人系统中的落地

**串口/相机权限**不要 `chmod 777 /dev/ttyUSB0`（重启失效、放开所有用户）。正确做法是加组或写 udev 规则固定设备名与属组：

```bash
# /etc/udev/rules.d/99-robot.rules
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", SYMLINK+="robot_lidar", GROUP="dialout", MODE="0660"
```

改完 `sudo udevadm control --reload-rules && sudo udevadm trigger`，程序统一用 `/dev/robot_lidar`，不再受插拔顺序影响。

**目录布局**：程序装 `/opt/robot/<version>`、配置放 `/etc/robot`、运行数据放 `/var/lib/robot`，既符合 FHS 也便于打包回滚。日志与 bag 单独分区或加配额；机器人连续跑 8 小时、点云 bag 每秒几十 MB，撑满磁盘是常态而非意外。

## 7. 实验（无硬件可复现）

【仿真验证】全部在虚拟机完成。

### 实验 A：软硬链接的删除行为

```bash
cd ~/lab && rm a.txt
ls -li
cat a_hard.txt     # 仍输出 hello robot
cat a_soft.txt     # No such file or directory
```

预期：硬链接内容完好（inode 还在，计数 2→1）；软链接失效，因为它保存的路径不存在了。判据：能解释 `ls -l` 中软链接为何以 `l` 开头、为何显示箭头。

### 实验 B：umask 与目录 `x` 位

```bash
umask; touch f1; mkdir d1; ls -ld f1 d1
umask 077; touch f2; mkdir d2; ls -ld f2 d2
mkdir -p secret && echo data > secret/f.txt && chmod 644 secret
cat secret/f.txt      # Permission denied
ls secret             # 能列出文件名（有 r），但访问不了内容
chmod 755 secret && cat secret/f.txt
```

预期：`f1` 为 `-rw-r--r--`、`d2` 为 `drwx------`（手算 `666 & ~077 = 600`）；`secret` 为 644 时读文件失败、改 755 后成功。这个实验是理解“目录 x 位”最快的方式。

### 实验 C：inode 耗尽（需容器或 root）

```bash
mkdir /tmp/smallfs && sudo mount -t tmpfs -o size=2M,nr_inodes=100 tmpfs /tmp/smallfs
cd /tmp/smallfs && for i in $(seq 1 200); do : > f$i; done
df -h /tmp/smallfs    # 空间几乎没用
df -i /tmp/smallfs    # Inodes 100% 用满
touch g               # No space left on device
sudo umount /tmp/smallfs
```

精确复现“磁盘没满却写不进”的现场，务必做一遍建立肌肉记忆。

## 8. 测试与故障排查

### 8.1 指标与判据

| 指标 | 命令 | 正常 | 异常阈值 |
| --- | --- | --- | --- |
| 分区使用率 | `df -h` | < 80% | > 90% 触发清理 |
| inode 使用率 | `df -i` | < 80% | > 95% 无法建新文件 |
| 路径逐级权限 | `namei -l <path>` | 每级可进入 | 任一级缺 `x` |
| 硬链接计数 | `stat -c %h` | 与预期一致 | 异常增长说明部署脚本重复链接 |

`namei -l` 打印路径每一级的权限，是排查 `EACCES` 的一把梭命令。

### 8.2 故障树

```text
现象: Permission denied (errno 13)
├─ 文件自身权限不足: ls -l 与进程身份不匹配
│   验证: sudo -u <运行用户> test -r <path>; echo $?
├─ 父目录缺 x: namei -l 中间某级为 drw-r--r--
│   验证: chmod +x 该目录后立即重试
├─ 进程身份不对: sudo 启动、systemd 的 User=
│   验证: ps -o user,pid,cmd -p <pid>; /proc/<pid>/status 的 Uid
└─ 挂载或安全模块: mount 出现 ro/noexec
    验证: 换到 /tmp 做同样操作, 成功即指向挂载层
```

### 8.3 三个真实故障模式

**故障 1：串口打开失败**。现象 `Permission denied: '/dev/ttyUSB0'`；证据 `ls -l` 显示 `root dialout` 而 `id` 里没有 `dialout`；根因进程不在该组；修法 `sudo usermod -aG dialout $USER` 后**重新登录**（组关系在登录时写入凭证），临时验证可用 `sg dialout -c "命令"`。反例：`chmod 666` 立刻生效但重启即失效且有安全风险，不能写进部署文档。

**故障 2：bag 录制中断提示空间不足，但 `df -h` 显示有空闲**。证据 `df -i` 某分区 `IUse% 100%`；根因 inode 耗尽（日志按帧切分、`.git` 小对象、conda 缓存常见）；修法 `du --inodes -s /path/* | sort -n | tail` 定位目录，长期方案是分区时调大 inode 密度或改用 xfs。注意 `rm` 后 `df` 不降说明文件被进程占用，用 `sudo lsof +L1` 找到持有者并重启该进程。

**故障 3：脚本 `bad interpreter`**。现象 `/bin/bash^M: no such file or directory`；证据 `file start.sh` 显示 `CRLF line terminators`，`head -1 start.sh | od -c` 看到 `\r\n`；根因 shebang 行末的 `\r` 被当成解释器路径的一部分；修法 `sed -i 's/\r$//' start.sh`（或 `dos2unix`）再 `chmod +x`，仓库里加 `.gitattributes` 强制 `*.sh text eol=lf`。

## 9. 常见误区

1. **“给 777 就能解决权限问题”**：777 让任何本地用户都能改你的程序与控制参数，还掩盖真实原因（组没配、目录缺 `x`、进程身份不对）。正确姿势是最小权限 + 组管理。
2. **“`chmod` 改软链接等于改目标”**：Linux 没有“改链接自身权限”的接口，`chmod` 实际作用于目标文件；想换目标只能 `ln -sfn` 重建。误以为改了链接权限，结果动了共享配置。
3. **“`df -h` 有空间就一定能写”**：还要看 inode、挂载是否 `ro`、配额、以及 `rm` 后文件是否仍被进程持有。四个方向都要查。
4. **“`sudo` 跑一次没事”**：`sudo` 创建的日志、bag、缓存属主是 root，之后普通用户无法覆盖删除，重启就报 `Permission denied`。节点统一用普通用户运行，只有装包和改系统配置才 `sudo`。
5. **“跨分区 `mv` 是瞬间的”**：跨文件系统 `mv` 变成“复制 + 删除”，大 bag 会耗时且需要双倍空间，中途失败留下半个文件。安全做法是 `rsync --progress` 后校验再删。

## 10. 自测与面试

**题 1（概念）** 同一分区两个文件名指向同一 inode，说明什么？删除其中一个会怎样？

答：说明第二个名字是硬链接（`ln`，非 `ln -s`），链接计数为 2。删除一个名字只是移除一条目录项并把计数减到 1，数据块保留，另一个名字照常读写；只有计数为 0 且无进程持有该文件时内核才释放数据块——这也是“删了文件空间没释放”的机制来源。

**题 2（原理）** 权限 `-rw-r-----`，属主 alice、属组 robot，bob 属于 robot 组。bob 能读吗？若 bob 是属主呢？

答：bob 非属主，落入 group 三位 `r--`，只能读不能写。若 bob 是属主则只用 owner 三位 `rw-`，可读可写。规则是“只取最具体的一组，不叠加”，所以属主权限小于组权限的情况也正常。

**题 3（工程）** 非 root 用户运行节点，无法写 `/var/log/robot/app.log`，该目录为 `drwxr-xr-x root root`。给两种修法并说明取舍。

答：① `sudo chown -R robot:robot /var/log/robot` 且 `chmod 750`，简单直接，但升级重装可能重置属主。② 保留 root 属主，`chgrp robot` + `chmod 2775`（setgid 让新文件继承组），并把服务用户加入 `robot` 组，符合“系统目录归 root、服务组可写”的惯例，更适合打包分发。两者都不要 777。

**题 4（排障）** `df -h` 显示 `/` 使用率 62%，但 `touch /tmp/x` 报 `No space left on device`。给出排查顺序与命令。

答：① `df -i /` 看 inode 是否 100%（最常见）；② `mount | grep ' / '` 看是否 `ro` 或配额；③ `sudo lsof +L1 | head` 看是否有已删除但被占用的文件；④ `dmesg -T | tail -30` 看文件系统是否因 I/O 错误转只读（ext4 会 remount-ro）；⑤ `findmnt /tmp` 看 `/tmp` 是否独立小分区 tmpfs 且已满。按“inode → 挂载状态 → 内核报错 → 独立分区”顺序，通常第一步命中。

**题 5（面试延伸）** 为什么容器里 `chmod` 有时无效、`chown` 报 `Operation not permitted`？

答：镜像层只读，`chmod` 会触发 copy-up 到可写层，若挂载为 `:ro` 则直接失败；`chown` 需要 `CAP_CHOWN` 能力，非特权容器默认丢弃。这解释了“本地能跑、容器里起不来”的一类部署故障。

## 11. 关联

- 前置：[[03-编程与开发基础/00-机器人软件工程基础]]（进程、fd、错误码意识）
- 前置：[[07-ROS与机器人仿真/00-ROS与仿真/Linux for ros2/linux复习]]（命令行最小集合）
- 下游：[[03-编程与开发基础/01-Linux/Shell脚本与文本处理]]（批量修权限、清理 inode）
- 下游：[[03-编程与开发基础/01-Linux/Linux进程线程与调度]]（uid/gid 如何进入进程凭证）
- 协作：[[03-编程与开发基础/04-软件开发工具/CMake构建系统]]（`install` 的权限与 `/opt` 布局）
- 测试：[[10-机器人测试与验证/00-机器人测试体系]]（长稳测试中的磁盘与日志轮转检查）
- 跨模块：[[04-硬件与传感器/00-机器人传感器与计算平台]]（设备节点、udev、串口权限）
- 模板：[[99-模板/故障排查模板]]（证据链记录格式）

## 12. 参考资料

- Filesystem Hierarchy Standard 3.0，<https://refspecs.linuxfoundation.org/FHS_3.0/fhs-3.0.html>，访问日期 2026-12-03。
- `man 7 path_resolution`（路径解析与权限检查顺序），<https://man7.org/linux/man-pages/man7/path_resolution.7.html>，访问日期 2026-12-03。
- `man 2 chmod`、`man 5 proc`、`man 7 udev`，<https://man7.org/linux/man-pages/>，访问日期 2026-12-03。
- ext4 的 inode 与 extent 结构，<https://www.kernel.org/doc/html/latest/filesystems/ext4/>，访问日期 2026-12-03。
- 各发行版 `dialout`/`video` 组默认配置以发行版文档为准（Ubuntu 22.04 与 24.04 存在差异），具体行为待核实。
