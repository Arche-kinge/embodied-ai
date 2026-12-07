---
type: test
domain: 10-机器人测试与验证
level: intermediate
status: active
updated: 2026-12-03
---

# CI 持续集成与回归

> 让"每次提交都自动构建、自动跑测试、自动判定能不能合"成为默认流程，而不是靠人记得去跑。

## 1. 为什么需要它

### 1.1 一个真实失败场景

4 人团队、12 个 ROS2 包。A 改了 `my_robot_msgs` 的字段名，B 同时改导航参数。两人本地 `colcon build` 都过，因为**各自工作空间里还是对方的旧版本**。合并后 `main` 编译失败，两周后出演示镜像时才炸。

这不是"人不细心"，而是**本地与集成环境不同构**的必然结果。CI 把"集成"从偶发的人为动作，变成每次提交自动发生的确定性动作。

### 1.2 CI 与"每天跑一次测试"的区别

| 维度 | Nightly 定时跑 | CI 持续集成 |
|---|---|---|
| 触发 | 时间 | 每次 push / MR |
| 反馈延迟 | 最长 24 h | 分钟级 |
| 定位范围 | 一天所有提交 | 单个提交 |
| 门禁能力 | 无（已合入） | 可阻断合并 |
| 修复成本 | 高（上下文丢失） | 低 |

核心价值不是"测得多"，而是**缩短从引入缺陷到发现缺陷的时间**。经验规律：发现延迟每增加一个数量级，修复成本约增加一个数量级（【工程经验】）。

### 1.3 回归到底在回归什么

**回归**=新改动破坏了原本正常的功能。它要回答两问：①哪些行为是被承诺过的（由用例与验收指标定义）；②这次改动可能影响哪些（由依赖图与变更文件推导）。所以回归门禁 = 全量用例集 + 变更影响分析 + 明确的通过阈值。

## 2. 前置知识与边界

前置（依赖）：

- pytest / ROS2 测试写法：[[10-机器人测试与验证/08-自动化测试/pytest与ROS2自动化测试]]
- colcon 构建与包依赖：[[07-ROS与机器人仿真/03-ROS2开发/colcon工作空间与包管理]]
- Git 分支与合并：[[03-编程与开发基础/04-软件开发工具/Git版本控制工作流]]
- CMake 与 ament：[[03-编程与开发基础/04-软件开发工具/CMake构建系统]]
- Shell 脚本与错误处理：[[03-编程与开发基础/01-Linux/Shell脚本与文本处理]]

边界：适用 C++/Python 混合工作空间、多发行版矩阵、需产出制品（镜像/deb）的场景；不适用实时性验证（CI 无实时内核）、需要 GPU 的感知精度（除非有 GPU runner）、长时老化（归 Nightly 专项）。

## 3. 直观理解

把 CI 想成**机场安检**：每个旅客（提交）都必须过，没有例外；先过金属门（冒烟 30 s），可疑才开箱（完整测试 20 min）——若人人都开箱，队伍会堵死；没过安检不能登机（不能合并）；常旅客有快速通道（缓存），但标准不变；安检记录留存（制品与日志），出事后能回溯"当时测了什么"。

为什么必须分层：设全量 30 min、每天 8 次提交，全跑需 240 min/天；改为"冒烟 3 min + 全量 30 min（合并前/夜间）"只需 84 min/天，等待下降 65% 而覆盖不减。**快反馈与全覆盖靠分层同时满足，不是二选一。**

## 4. 原理与数学

### 4.1 符号表

| 符号 | 含义 | 单位 |
|---|---|---|
| $p$ | 单次提交引入缺陷的概率 | — |
| $d$ | 门禁检出率 | — |
| $n$ | 每日提交数 | 次/天 |
| $c_f,c_d$ | 逃逸后/检出后的修复成本 | 人时 |
| $T_i$ | 第 $i$ 阶段耗时 | min |
| $H$ | 缓存命中率 | — |

### 4.2 门禁的期望收益

每日逃逸缺陷数 $E[\text{escape}]=n\,p\,(1-d)$；每日节省成本 $S=n\,p\,d\,(c_f-c_d)$。代入 $n=8,p=0.3,d=0.9,c_f=8,c_d=0.5$：

$$S=8\times0.3\times0.9\times7.5=16.2\ \text{人时/天}$$

量级说明：**收益由检出率 $d$ 与成本比 $c_f/c_d$ 共同决定**。若测试很弱（$d=0.2$），收益掉到 3.6 人时/天，还要付维护成本。所以"上流水线"之前先问：用例真能抓住缺陷吗？

### 4.3 流水线时长与缓存

$$T_{\text{pipe}}=\max_{i}T_i+T_{\text{serial}},\qquad H=\frac{N_{\text{hit}}}{N_{\text{total}}}$$

**瓶颈永远是最长那段**：若 L3 集成 15 min、其余 2 min，优化其余无意义。三个手段：拆分测试集并行（$T_i$ 降为 1/m，前提用例无共享状态）、缓存（热命中时构建 10 min→30 s）、增量构建（只重建变更包及其下游，需依赖图准确）。稳定依赖下 Docker 层缓存常 $H>0.8$（【工程经验】）。

### 4.4 阈值分层

不是"必须 100% 通过"，而是三级：**阻断级**（编译失败、单测失败、冒烟失败 → 拒绝合并）、**警告级**（覆盖率降 >2%、单用例耗时增 >50%）、**趋势级**（flaky 率、队列等待）。覆盖率不做阻断，因为它容易被无意义断言刷高，且新包初期天然低，强阻断会逼人造假。

## 5. 内部实现与数据流

### 5.1 阶段

```mermaid
flowchart LR
    A[push/MR] --> B[lint]
    B --> C[colcon build]
    C --> D[L1 单测]
    D --> E[L2 节点测试]
    E --> F[L3 集成]
    F --> G{通过?}
    G -->|是| H[打包镜像/deb]
    G -->|否| I[阻断 + 归因报告]
```

三原则：**便宜的在前**（lint 30 s 失败比 20 min 后编译失败体验好）；**失败即停**（前面挂了不跑后面，但测试阶段内部用 `--continue-on-error` 一次收集全部失败）；**制品可追溯**（镜像 tag 用 git sha，不用 `latest`，否则"哪个版本出问题"无法回答）。

### 5.2 参数与缓存层级

| 参数 | 作用 | 典型值 | 调整影响 |
|---|---|---|---|
| job `timeout` | 防挂死 | 30–60 min | 小：误杀慢构建；大：浪费 runner |
| `cache key` | 复用粒度 | 哈希(依赖清单) | 细：命中率低；粗：脏缓存 |
| `parallel` | 分片数 | 2–8 | 受 runner 数与用例独立性限制 |
| `retry` | 重试 | 0（测试）/2（网络） | 测试重试会掩盖 flaky |

缓存三层：**依赖层**（apt/pip/rosdep）、**构建层**（`build/`、`install/`，跨提交复用可能引入陈旧对象文件，key 必须含源码哈希，或只缓存 `ccache`）、**镜像层**（基础镜像与业务镜像分开，收益最大）。

## 6. 工程实现

### 6.1 GitHub Actions

```yaml
name: ci
on:
  push: { branches: [main] }
  pull_request: { branches: [main] }
jobs:
  lint:
    runs-on: ubuntu-22.04
    steps:
      - uses: actions/checkout@v4
      - run: pip install ruff==0.6.9          # 固定版本，避免工具升级改规则
      - run: ruff check .
  build_and_test:
    needs: lint                              # lint 失败则本 job 不启动，省分钟数
    runs-on: ubuntu-22.04
    container: ros:humble-ros-base           # 与目标机同发行版
    timeout-minutes: 45
    steps:
      - uses: actions/checkout@v4
      - uses: actions/cache@v4
        with:
          path: ~/.ccache
          key: ccache-${{ hashFiles('**/package.xml', '**/CMakeLists.txt') }}
      - name: deps
        run: |
          apt-get update && rosdep update --rosdistro humble
          rosdep install --from-paths src -y --ignore-src -r
      - name: build
        run: |
          source /opt/ros/humble/setup.bash
          colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
      - name: test
        run: |
          source /opt/ros/humble/setup.bash && source install/setup.bash
          colcon test --event-handlers console_direct+ --return-code-on-test-failure
      - name: report
        if: always()                         # 失败也要上传，否则最需要的日志丢了
        uses: actions/upload-artifact@v4
        with:
          name: test-results
          path: log/latest_test/**/*.xml
```

- `container: ros:humble-ros-base`：用 `ros:latest` 是常见错误，某天上游升级会让流水线无故变红。
- `needs: lint`：job 级依赖，前序失败后续不跑。
- `hashFiles` 作 cache key：依赖清单不变就复用 ccache，变了自动失效，不会用到脏缓存。
- `--return-code-on-test-failure`：**关键**。默认 `colcon test` 即使用例失败也可能返回 0，不加则门禁形同虚设。
- `if: always()`：测试步骤失败会中断后续，不写 `always()` 最需要的 XML 反而不会上传。

### 6.2 GitLab 等价要点

```yaml
test:
  image: ros:humble-ros-base
  timeout: 45m
  cache: { key: { files: [src/my_robot/package.xml] }, paths: [.ccache/] }
  script:
    - source /opt/ros/humble/setup.bash
    - colcon build --symlink-install && source install/setup.bash
    - colcon test --return-code-on-test-failure
    - colcon test-result --verbose
  artifacts:
    when: always
    reports: { junit: log/latest_test/*/test.xunit.xml }
```

`artifacts:reports:junit` 让 MR 页面直接显示哪条用例挂了，归因成本从"翻日志"降到"看红点"——这是提升修复意愿的关键细节。

### 6.3 回归门禁脚本

```bash
#!/usr/bin/env bash
set -euo pipefail            # 未定义变量 / 中间命令失败 / 管道前段失败都立即退出

FAIL=0
colcon test-result --all --verbose || FAIL=1
FAILED=$(python3 - <<'PY'    # 单引号防止 shell 展开 Python 里的 $
import glob, xml.etree.ElementTree as ET
n = 0
for f in glob.glob("log/latest_test/**/*.xml", recursive=True):
    try:
        root = ET.parse(f).getroot()
    except ET.ParseError:
        continue
    n += sum(1 for tc in root.iter("testcase")
             if tc.find("failure") is not None or tc.find("error") is not None)
print(n)
PY
)
echo "failed_cases=$FAILED"
[ "$FAILED" -eq 0 ] || FAIL=1
exit $FAIL
```

自己解析 XML 而不只信退出码：某些框架把"用例失败"记成 suite error 却不改退出码，双重校验更稳。`set -euo pipefail` 一次防住变量拼错、中间失败被忽略、管道前段失败三类事故。

### 6.4 落地编排（示例项目）

| 触发 | 内容 | 时长目标 |
|---|---|---|
| 每次 push | lint + L1 | <4 min |
| 每次 MR | + L2 + L3 冒烟 | <20 min |
| 每日 02:00 | + L4 bag 回放 + 2 h 长稳 | <3 h |
| 打 tag | + 打包镜像 + 部署测试机 + 冒烟 | <40 min |

L4 用 bag 回放是机器人特有手段：录真实场景 bag，回放给定位/SLAM，断言轨迹 ATE 不超阈值。数据见 [[07-ROS与机器人仿真/02-ROS2进阶/rosbag2数据记录与回放]]，指标见 [[08-感知、定位与导航/08-感知定位测试/建图与定位精度评估]]。

## 7. 实验（无硬件可复现）

**目标**：本地用 Docker + Git 最小仓库，搭出"提交→构建→测试→门禁阻断"闭环。**类型**：【仿真验证】。**环境**：Docker + `ros:humble-ros-base`。

**步骤**：①`docker pull ros:humble-ros-base`；②`docker run -it --rm -v ${PWD}:/ws -w /ws ros:humble-ros-base bash`（Linux 用 `$PWD`）；③`time colcon build` 记耗时；④设 `CCACHE_DIR=/ws/.ccache` 再构建，比较；⑤写一条故意失败用例（`assert 1==2`），跑 `colcon test --return-code-on-test-failure; echo "exit=$?"`；⑥去掉该参数再跑，记 `exit`；⑦用 §6.3 的 `gate.sh` 在有无失败时各跑一次。

**预期**：③数十秒到数分钟；④热缓存后显著下降；⑤`exit=1`；⑥可能 `exit=0`（若为 0 正好证明风险）；⑦分别 0 与 1。**判据**：能解释⑤⑥差异，并说明为何必须单独解析 test-result。**停止**：`exit` 退出容器（`--rm` 不留垃圾），必要时 `docker system prune`。

## 8. 测试与故障排查

| 指标 | 公式 | 目标 | 异常含义 |
|---|---|---|---|
| 构建成功率 | 成功/总次数 | >95% | 环境不稳或依赖未固定 |
| 平均反馈时间 | push→结果 | <15 min | 分层不合理 |
| flaky 率 | 重跑不一致/总运行 | <1% | 竞态或超时过紧 |
| 缓存命中率 | 命中/总构建 | >80% | key 设计过细 |
| 缺陷逃逸率 | 上线缺陷/总缺陷 | <10% | 门禁覆盖不足 |

**反馈时间最该盯**：超过 15 min，开发者就"提交完去干别的"，回来时上下文已丢，CI 的教育作用消失。

故障树：流水线红 → 本地能复现？（不能 → 环境差异：镜像/依赖漂移、CPU/内存不足、rosdep 拉取失败、并行 job 抢同一 `ROS_DOMAIN_ID`；能 → 代码问题：编译错、断言失败、超时）。

**故障 1：某天所有 MR 全红，没人改代码。** 证据：日志 `apt-get update` 失败或 `rosdep` 超时。根因：基础镜像用浮动 tag，上游更新引入新依赖；或 CI 外网代理失效。验证：`docker run --rm ros:humble-ros-base apt-get update` 手动复现，对比上周镜像 digest。修复：镜像用 digest 固定、依赖走内网镜像、rosdep 失败可重试但**不隐藏**。

**故障 2：测试随机挂 1–2 条，重跑就过。** 证据：每次挂的用例不同，日志多为 TimeoutError 或消息数为 0。根因：并行 job 共用默认 `ROS_DOMAIN_ID=0`，DDS 互相串消息；或 runner CPU 超卖。验证：设 `ROS_DOMAIN_ID=$CI_JOB_ID` 后观察。修复：域 ID 隔离、放宽超时、共享资源测试串行化，见 [[07-ROS与机器人仿真/01-ROS2基础/ROS2架构与DDS发现机制]]。

**故障 3：缓存让构建变快，但改了代码行为不变。** 证据：改 `.cpp` 后 `colcon build` 仅几秒且测试行为照旧。根因：缓存了 `build/`、`install/` 而 key 只含 `package.xml`，源码变更未使缓存失效，CMake 认为目标最新。验证：清缓存重跑，行为恢复。修复：只缓存 `~/.ccache`，或 key 加入源码哈希。

## 9. 常见误区

1. **"CI 只是跑测试"** —— 核心产物是**可信判定**与**可追溯制品**；不产制品，部署仍靠手打包，一致性就断了。
2. **"门禁先设警告，慢慢变严"** —— 警告没人看。第一天就阻断编译与单测；覆盖不足用"新增代码必须带测试"渐进。
3. **"失败就重试三次"** —— 重试只用于外部依赖（网络）。对测试重试等于把确定缺陷转成概率缺陷。
4. **"覆盖率越高越好"** —— 覆盖率衡量"执行过"，不衡量"断言有效"。
5. **"本地能过就行，CI 慢点无所谓"** —— CI 慢的直接后果是开发者绕开它，门禁名存实亡。
6. **"缓存越多越快"** —— 脏缓存产生"幽灵 bug"，排查成本远高于省下的几分钟。

## 10. 自测与面试

**题 1（概念）**：CI 与 CD 的边界？机器人项目为什么 CD 通常只到测试环境？
答：CI 关注"每次提交都集成并验证"，产出可信构建与结论；CD 关注"把验证过的制品自动部署到某环境"。机器人止步测试环境，因为真机部署涉及安全（急停、限速、场地）、硬件状态不可复现、现场标定数据，自动化部署风险收益比不划算。可行做法：自动化到"测试机 + 仿真"，真机走带检查单的人工发布。

**题 2（原理）**：为什么 `colcon test` 需要 `--return-code-on-test-failure`？不写会怎样？
答：`colcon test` 的默认语义是"把测试跑完"，结果写进 `log/latest_test/` 的 XML，退出码反映"测试是否被成功执行"而非"用例是否全过"。不写时用例失败而命令返回 0，CI 判绿，门禁完全失效。这是典型的"退出码与语义不一致"陷阱，稳健做法是双重校验：看退出码 + 解析 XML 统计失败数。

**题 3（工程）**：12 包仓库流水线 40 min，团队抱怨慢，优化顺序与预期收益？
答：先测量再优化。①看阶段耗时分布找瓶颈（通常是 build 或 L3）；②若 build 占大头，上 ccache + 基础镜像分层，热命中可降到数分钟，收益最大风险最低；③若 L3 占大头，按包分片并行，4 片可把 15 min 压到约 5 min，前提是用例无共享状态（注意 domain 隔离）；④L4/长稳移到夜间，快速门禁只留 lint+L1+L2，反馈进 10 min 内；⑤最后才加 runner 硬件。预期 40→10–15 min，覆盖不降。

**题 4（排障）**：MR 上红，日志只有 `ERROR: test failed`。下一步三步各排除什么？
答：①打开 artifacts 的 JUnit XML 或 `log/latest_test/*/stdout.log`，定位具体用例，排除"整体环境失败 vs 单个断言失败"；②若 XML 缺失，检查测试是否注册进 `setup.py`/`CMakeLists.txt`（`0 tests` 说明根本没跑），排除配置遗漏；③用**同一镜像**本地重跑同一条命令，排除代码问题后即为环境差异，再对比 `ROS_DOMAIN_ID`、CPU 数、`use_sim_time` 三个最常差异项。

## 11. 关联

- 前置：[[10-机器人测试与验证/08-自动化测试/pytest与ROS2自动化测试]]（用例是流水线输入）
- 前置：[[07-ROS与机器人仿真/03-ROS2开发/colcon工作空间与包管理]]（构建与测试入口）
- 前置：[[03-编程与开发基础/04-软件开发工具/Git版本控制工作流]]（分支策略决定触发方式）
- 协作：[[03-编程与开发基础/04-软件开发工具/CMake构建系统]]（缓存与增量构建前提）
- 下游：[[10-机器人测试与验证/04-稳定性与可靠性/长时间稳定性与可靠性测试]]（夜间流水线专项）
- 下游：[[10-机器人测试与验证/06-系统集成测试/系统集成与端到端测试]]（L3/L4 场景设计）
- 测试：[[10-机器人测试与验证/07-日志与故障排查/故障定位与根因分析]]（红了之后怎么查）
- 测试：[[07-ROS与机器人仿真/02-ROS2进阶/rosbag2数据记录与回放]]（回放式回归的数据基础）
- 跨模块：[[11-机器人应用与产品/01-移动机器人/AMR与AGV系统架构]]（制品最终部署形态）

## 12. 参考资料

- GitHub Actions 文档，https://docs.github.com/en/actions ，访问日期 2026-12-03
- GitLab CI/CD YAML 参考，https://docs.gitlab.com/ee/ci/yaml/ ，访问日期 2026-12-03
- colcon test 参考，https://colcon.readthedocs.io/en/released/reference/verb/test.html ，访问日期 2026-12-03
- ROS 官方 Docker 镜像，https://hub.docker.com/_/ros ，访问日期 2026-12-03
- 文中收益数字（16.2 人时/天等）为带入假设参数的算例，非实测统计（【合理推断】）；缓存命中率为经验量级。
