---
type: knowledge
domain: 03-编程与开发基础
level: beginner
status: active
updated: 2026-12-03
---

# Git 版本控制工作流（Version Control Workflow）

> 用一个不可变的历史图回答三个问题：谁改的、改了什么、怎么退回去——并且让两个人改同一个文件时不互相覆盖。

## 1. 为什么需要它

机器人项目天然是“多人 + 多机 + 长时间”的协作：

- 你在工控机上改了雷达驱动，同事在笔记本上改了同一文件的标定参数，用 U 盘拷贝合并，**后拷的版本覆盖了前一个**，三天的调试白做。
- 现场跑通的版本没打标签，两周后现场出问题，**没人能还原当时到底部署的是哪份代码**。
- 想试一个新规划器，直接在主目录改，改坏了想回退，发现已经找不到“改之前”的样子。
- 用 `final_v2_真正最终版.zip` 管理代码，无法回答“这行 `kp=1.2` 是谁、为什么改的”。

版本控制系统的核心价值不是“备份”，而是**可追溯、可分支、可合并、可回滚**。Git 是目前的事实标准：Linux 内核、ROS 2、Nav2、PCL 全部用它。与 SVN 的“集中式、按文件版本号”相比，Git 是**分布式、按内容寻址的快照**：每个克隆都是完整仓库，没有网络也能提交、看历史、开分支；分支只是指针，创建和切换是常数时间。

**没有 Git 的代价**可以量化：一次覆盖事故平均浪费 0.5–2 人天；一次“无法复现的线上问题”可能让整个团队停摆一天。而学会基本工作流只需几小时。

## 2. 前置知识与边界

- 命令行基本操作（`cd`、管道、重定向）：见 [[03-编程与开发基础/01-Linux/Shell脚本与文本处理]]。
- 文件权限与目录结构：见 [[03-编程与开发基础/01-Linux/Linux文件系统与权限]]。
- 构建系统与产物目录（哪些不该提交）：见 [[03-编程与开发基础/04-软件开发工具/CMake构建系统]]。

**覆盖**：对象模型、暂存区、分支/合并/rebase、冲突解决、tag、stash、reflog 恢复、`.gitignore`、代码评审、机器人项目分支策略。
**不覆盖**：Git 服务端部署（GitLab/Gitea）、submodule 细节、LFS 大文件、CI 流水线配置（见 [[03-编程与开发基础/05-计算机基础/单元测试与自动化测试]]）。以 **Git 2.40+** 为准，示例在 Windows Git 2.56 与 Ubuntu 22.04 上验证。

## 3. 直观理解

### 3.1 三个区

| 区域 | 内容 | 对应命令 | 类比 |
| --- | --- | --- | --- |
| 工作区 working tree | 你正在编辑的文件 | 编辑器保存 | 桌面上的草稿 |
| 暂存区 index/stage | 下次提交要包含的快照 | `git add` | 装进信封的纸 |
| 仓库 repository | 已提交的不可变历史 | `git commit` | 邮局存档 |

`git add` 不是“开始跟踪”，而是“把当前内容放进下一次提交的候选清单”。这也是为什么改了文件却忘记 `add`，提交里没有它。

### 3.2 提交是快照，分支是指针

每个提交（commit）指向一棵完整的目录树（tree），tree 指向文件内容（blob）。提交之间用 `parent` 指针连成有向无环图（DAG）。分支（branch）只是一个指向某个提交的**可变指针**，`HEAD` 指向当前分支。

因此“开分支”不复制文件，只写一个 41 字节的指针文件；“切换分支”是把工作区换成目标快照。这就是 Git 开分支比 SVN 快几个数量级的原因。

## 4. 原理与数学

### 4.1 内容寻址与哈希

Git 对每个对象计算 SHA-1（新仓库可用 SHA-256）：

$$\text{oid} = H(\text{type} + \text{len} + \text{content})$$

| 符号 | 含义 | 单位/取值 |
| --- | --- | --- |
| $H$ | 密码学哈希（SHA-1/SHA-256） | 160/256 bit |
| $\text{oid}$ | 对象 ID | 40 位十六进制（SHA-1） |
| $n$ | 对象数 | 个 |

三个性质决定了 Git 的行为：① **相同内容 → 相同 oid**，所以重复文件只存一份；② **内容变 → oid 变**，篡改历史必然改变后续所有提交的 oid；③ oid 前 7 位通常足以唯一定位（`git log --oneline` 显示的短哈希）。

### 4.2 合并：三方合并与快进

设分支 `feature` 与 `main` 的最近共同祖先为 $B$，两边的最新提交为 $O$（ours）与 $T$（theirs）。对每个文件做三方比较：

- 只有 $O$ 改了 → 取 $O$；只有 $T$ 改了 → 取 $T$；
- 两边改成一样 → 取该结果；
- 两边都改且不同 → **冲突**，写入冲突标记交给人工。

若 $B = O$（main 没动过），Git 直接“快进”（fast-forward），把 `main` 指针移到 $T$，不产生合并提交。用 `--no-ff` 可强制产生合并提交，保留“这里合并过一个特性分支”的信息。

### 4.3 rebase 与 merge 的本质差异

`merge` 保留两条父链，历史是“真实的并行开发”；`rebase` 把当前分支的提交**逐个重放到**目标分支上，每个提交都会生成**新的 oid**（因为 parent 变了），历史变成一条直线。

数学上：rebase 是“以新基底重写提交序列”，因此**已推送的公共提交绝不能 rebase**——别人的仓库还指向旧 oid，会造成历史分叉。经验法则：**本地分支 rebase，公共分支 merge**。

## 5. 内部实现与数据流

```mermaid
flowchart LR
    W["工作区"] -- "git add" --> I["暂存区 index"]
    I -- "git commit" --> L["本地仓库 .git"]
    L -- "git push" --> R["远程 origin"]
    R -- "git fetch/pull" --> L
    L -- "git switch -c" --> B["新分支指针"]
    B -- "git merge" --> M["合并提交(两个 parent)"]
    B -- "git rebase" --> N["重写的新提交(新 oid)"]
```

| 决策 | 选项 | 适用 | 代价 |
| --- | --- | --- | --- |
| 集成分支 | `main` 保护 + 特性分支 | 团队协作 | 需要评审与 CI |
| 合并方式 | `merge --no-ff` | 保留特性边界 | 历史有分叉 |
| 合并方式 | `rebase` + 快进 | 线性历史、易 bisect | 重写 oid，不可用于公共分支 |
| 提交粒度 | 一个逻辑改动一个提交 | 可回滚、可评审 | 需要拆分工作 |
| 发布标记 | 附注 tag `v1.2.0` | 可追溯部署 | 需维护版本号 |

## 6. 工程实现

以下命令在空目录中可直接执行（bash；PowerShell 中把 `HEAD@{1}` 加引号，避免 `@{}` 被解析为哈希表）：

```bash
mkdir gitdemo && cd gitdemo
git init -b main
git config user.name  "robot-dev"
git config user.email "dev@example.com"

printf 'kp = 1.0\n' > pid.py
git add pid.py
git commit -m "feat: PID 参数初值"
git log --oneline
```

预期输出（哈希每次不同）：

```text
a1b2c3d feat: PID 参数初值
```

创建特性分支并制造冲突：

```bash
git switch -c feature/tune
printf 'kp = 2.0\n' > pid.py
git commit -am "tune: kp 提到 2.0"

git switch main
printf 'kp = 1.5\n' > pid.py
git commit -am "tune: kp 调到 1.5"

git merge feature/tune
```

预期（冲突时的真实输出）：

```text
Auto-merging pid.py
CONFLICT (content): Merge conflict in pid.py
Automatic merge failed; fix conflicts and then commit the result.
```

`git status --short` 显示 `UU pid.py`（both modified）。文件内容变成：

```text
<<<<<<< HEAD
kp = 1.5
=======
kp = 2.0
>>>>>>> feature/tune
```

解决方式：编辑成最终值（如 `kp = 1.8`），删掉三行标记，然后 `git add pid.py && git commit`。想放弃这次合并：`git merge --abort`，回到合并前。

**关键语句解释**：

- `git init -b main`：初始化并把默认分支命名为 `main`（老版本用 `git init` 后 `git branch -M main`）。
- `git commit -am`：`-a` 自动把**已跟踪**文件的修改加入暂存区，`-m` 给消息；**新文件仍需 `git add`**。
- `git merge`：以当前分支为 ours、被合并分支为 theirs 做三方合并；冲突标记 `<<<<<<<`/`=======`/`>>>>>>>` 之间就是两份内容。
- `git merge --abort`：利用 `.git/MERGE_HEAD` 回到合并前状态，是冲突时的“安全出口”。

### 回滚、暂存与恢复

```bash
git reset --hard HEAD~1      # 丢弃最近一次提交与工作区改动(危险)
git reflog --oneline         # 找回被 reset 掉的提交
git reset --hard HEAD@{1}    # 恢复到 reset 之前
```

真实 reflog 输出（提交 C 被 reset 掉后）：

```text
cf73ebf HEAD@{0}: reset: moving to HEAD~1
4b80965 HEAD@{1}: commit: C
cf73ebf HEAD@{2}: commit: B
28bdd37 HEAD@{3}: commit (initial): A
```

`git reflog` 记录 HEAD 的每次移动，默认保留 90 天，是“误删提交/误 reset”的救命稻草。注意 `reset --hard` 会丢弃未提交改动，执行前先 `git stash`：

```bash
git stash push -m "调试中的临时改动"
git stash list      # stash@{0}: On main: 调试中的临时改动
git stash pop       # 恢复并从栈中删除
```

打标签发布：`git tag -a v1.2.0 -m "现场部署版本" && git push origin v1.2.0`。附注标签（`-a`）会存创建者、时间与说明，比轻量标签更适合发布。

### 机器人项目的分支策略

- `main` 保护：只接受通过 CI 的合并请求，禁止直接 push。
- `feature/<模块>-<简述>`：一个特性一条，生命周期以天计；合并前 rebase 到最新 `main` 保持线性。
- `release/<版本>`：现场部署冻结分支，只接受修复；修复同时回合 `main`。
- `hotfix/<问题>`：从 tag 拉出，修完同时合入 `release` 与 `main`。
- 仓库根放 `.gitignore`：`build/`、`install/`、`log/`、`*.bag`、`__pycache__/`、`.vscode/`、标定产出的 `*.yaml` 若含设备序列号也应忽略或脱敏。

## 7. 实验（无硬件可复现）

**类型**：【仿真验证】，只需本机 Git。

**实验 A：复现并解决冲突**

1. 按上节命令建库、开分支、两边改同一行、`git merge`。
2. 预期：出现 `CONFLICT (content)`，`git status --short` 显示 `UU pid.py`，文件含三行冲突标记。
3. 编辑为 `kp = 1.8`，`git add pid.py && git commit -m "merge: 统一 kp=1.8"`。
4. 成功判据：`git status` 干净；`git log --oneline --graph` 显示一个合并提交（两个父）。
5. **失败输出**：若忘记删 `=======` 标记就提交，Python 运行会报 `SyntaxError: invalid syntax`；若误执行 `git checkout -- pid.py`，冲突解决进度丢失（回到 ours），需重做合并。

**实验 B：误 reset 后恢复**

1. 连续提交 A、B、C，`git reset --hard HEAD~1` 删掉 C。
2. `git reflog --oneline` 找到 `commit: C` 的那一行。
3. `git reset --hard HEAD@{1}` 恢复。
4. 成功判据：`git log --oneline` 重新出现 C，且 `git fsck --lost-found` 无悬挂提交。
5. **失败输出**：`fatal: ambiguous argument 'HEAD@1': unknown revision` —— 漏写花括号或 shell 把 `{}` 展开；PowerShell 中必须写 `'HEAD@{1}'`。

## 8. 测试与故障排查

| 指标 | 定义 | 正常 | 异常 |
| --- | --- | --- | --- |
| 提交粒度 | 每个提交改动文件数/行数 | 1–5 文件、< 300 行 | 单提交上千行 = 无法评审/回滚 |
| 冲突率 | 冲突合并数 / 总合并数 | < 20% | 持续偏高 = 分支太久不同步 |
| 构建通过率 | `main` 每次提交 CI 通过比例 | > 95% | 红灯常驻 = 门禁失效 |
| 回滚时间 | 从发现问题到部署上一版 | < 15 min | > 1 h = 没有 tag/发布流程 |

```text
现象: 代码丢失 / 合并后编译失败 / push 被拒
├─ 未提交就被 reset/checkout: 改动不在任何对象里 → reflog 也救不了; 预防: 频繁 commit/stash
├─ 冲突标记残留: 提交了 <<<<<<< → 编译/语法错误; 证据: grep -rn '<<<<<<<'
├─ detached HEAD 提交: 提交不在任何分支 → git switch -c rescue 接住
├─ push rejected (non-fast-forward): 远程有新提交 → 先 pull --rebase 再 push
├─ 大文件进历史: 仓库膨胀、clone 慢 → git filter-repo 清理 + .gitignore
└─ 误 rebase 公共分支: 他人历史分叉 → 停止 force push, 用 reflog 复原并通知团队
```

**故障 1：`git checkout -- .` 丢失未提交改动**。现象：调试两小时的参数被清空。证据：`git status` 干净但代码回到上次提交；`git reflog` 无记录（工作区改动从未成为对象）。修法：无法用 Git 恢复，只能靠编辑器本地历史/IDE 的 Local History；预防是“改之前先 commit 或 stash”。

**故障 2：合并后代码里残留冲突标记**。现象：ROS 节点启动即 `SyntaxError`/编译报错，报错行是 `<<<<<<< HEAD`。证据：`grep -rn '^<<<<<<<\|^=======\|^>>>>>>>' --include=*.py --include=*.cpp .`。修法：删除标记并重新提交；把该 grep 加进 CI 的 lint 阶段。

**故障 3：push 被拒**。现象：`! [rejected] main -> main (non-fast-forward)`。原因：远程有你本地没有的提交。修法：`git pull --rebase origin main` 把本地提交重放到远程之上，解决冲突后再 `git push`；**不要**直接 `push --force` 到共享分支。

## 9. 常见误区

1. **“rebase 比 merge 高级，所以都用 rebase”**：rebase 会重写 oid，对已推送的公共分支使用会让所有协作者的历史分叉。正确做法是“本地整理用 rebase，集成分支用 merge”。
2. **“`git add .` 一把梭”**：会把 `build/`、日志、密钥、临时数据一起提交，仓库迅速膨胀且可能泄露凭据。应先写好 `.gitignore`，再用 `git add -p` 或指定文件。
3. **“提交信息不重要，反正自己能看懂”**：半年后排查现场问题时，`fix bug` 无法提供任何线索。约定式提交（`feat:`/`fix:`/`refactor:`）能让 `git log` 直接生成变更说明。
4. **“分支合并完就可以删，历史不重要”**：删除分支安全（提交仍在），但 `reset --hard` 后再删分支可能让提交变成不可达对象，最终被 `gc` 回收。删除前确认已合并：`git branch --merged`。
5. **“把二进制大文件（bag、模型权重）直接提交”**：Git 对二进制不做增量压缩，仓库会从几十 MB 涨到几 GB，clone 时间爆炸。应使用 Git LFS 或外部存储，并在 `.gitignore` 中排除。

## 10. 自测与面试

**题 1（概念）** `git add` 和 `git commit` 分别做了什么？为什么改了文件却没进提交？

答：`git add` 把工作区当前内容写入对象库并更新暂存区（index），形成“下次提交的快照”；`git commit` 把暂存区的树写成一个 commit 对象，更新当前分支指针。若改完文件没 `add`，暂存区仍是旧内容，提交里自然没有新改动；`git status` 会把它列为 “Changes not staged for commit”。`git commit -a` 只对已跟踪文件自动 add，新文件仍需显式 `git add`。

**题 2（原理）** merge 和 rebase 的区别？什么时候用哪个？

答：merge 生成一个有两个父提交的新提交，保留两条历史线；rebase 把当前分支的提交逐个重放到目标分支末端，生成新 oid，历史变线性。选择：本地未推送的分支在合入前 rebase，保持历史整洁、便于 `git bisect`；已推送或多人共享的分支用 merge，避免重写他人历史。两者都可能冲突，解决方式相同。

**题 3（工程）** 团队 3 人协作一个 ROS2 包，给出分支模型与发布流程。

答：`main` 受保护，只接受 PR 且要求 CI 通过、至少 1 人评审；每人从 `main` 拉 `feature/<模块>-<简述>`，小步提交（一个逻辑改动一个 commit），每天 rebase 一次 `main` 减少冲突；合并用 squash 或 `--no-ff` 保留特性边界；发布时从 `main` 拉 `release/v1.2`，打附注 tag `v1.2.0` 并推送，现场只部署 tag 对应的构建产物；紧急修复从 tag 拉 `hotfix/`，修完同时合入 `release` 与 `main`。仓库根维护 `.gitignore`（`build/ install/ log/ *.bag`）与 `README` 的构建步骤。

**题 4（排障）** 同事说“我 force push 之后大家的提交都没了”，如何处置？

答：① 立刻停止任何 push，避免覆盖可恢复对象；② 在**本地**用 `git reflog` 找到 force push 前的提交（`git reflog show origin/main` 或各自本地 reflog），确认完整哈希；③ 让持有最新完整历史的人（通常是未被 force 覆盖的克隆）执行 `git push --force-with-lease` 恢复，或由管理员在服务端 reflog/备份恢复；④ 恢复后用 `git log --graph --all` 核对所有分支；⑤ 事后把 `main` 设为保护分支、禁用 force push、要求 PR，并把“禁止对共享分支 force push”写进团队规范。

## 11. 关联

- 前置：[[03-编程与开发基础/01-Linux/Shell脚本与文本处理]]（命令行、管道与重定向）
- 前置：[[03-编程与开发基础/01-Linux/Linux文件系统与权限]]（`.git` 目录与可执行位）
- 下游：[[03-编程与开发基础/04-软件开发工具/CMake构建系统]]（构建产物与 `.gitignore`）
- 下游：[[03-编程与开发基础/05-计算机基础/单元测试与自动化测试]]（提交触发 CI、回归门禁）
- 协作：[[03-编程与开发基础/04-软件开发工具/GDB调试与性能分析]]（用 `git bisect` 定位引入 bug 的提交）
- 跨模块：[[07-ROS与机器人仿真/00-ROS2系统教程]]（工作空间与源码管理）
- 跨模块：[[12-综合项目与工程案例/02-仿真项目/00-综合项目路线]]（项目代码与版本管理）

## 12. 参考资料

- Git 官方文档："Git Basics"、"Branching"、"Distributed Git"，<https://git-scm.com/book/zh/v2>，访问日期 2026-12-03。
- `git help reflog`、`git help merge`、`git help rebase`（本地手册页，随版本更新）。
- Pro Git, 2nd ed., Chacon & Straub, Apress, 2014（中文版可在线获取，页码以所购版本为准）。
- 约定式提交规范，<https://www.conventionalcommits.org/zh-hans/>，访问日期 2026-12-03。
- 文中合并/冲突/reflog 输出来自 Git 2.56.1（Windows）实测；不同版本提示措辞可能略有差异。
