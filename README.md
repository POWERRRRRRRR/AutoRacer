# AutoRacer 产品定义与系统工程设计

**竞速目标**　用 Hooke 在天门山 99 弯挑战清华大学 2025 年的自主竞速纪录。优先让车安全、稳定地跑完全程，再缩短全程用时。竞速基线暂按关闭局部避障评估，定位、轨迹、控制和安全监控仍须工作。接手开发时先核对[三种验证环境与当前差距](ROADMAP.md#now)。

**仓库原则**　AutoRacer 是唯一产品源码仓库。旧工程只用于一次性迁入和历史核对。需要的自研代码在本仓维护，禁止依赖旧工作区、借用其构建结果或把服务器当成另一份源码。见 [目录边界](ARCHITECTURE.md#layers) 和 [独立性验收](ROADMAP.md#independence)。

**产品目标**　让操作者在已知封闭场地选择底盘、地图与路线、定位方式、避障策略和性能模式，复现一次经过批准的驾驶任务。换车或换算法后，工程师能指出哪些证据仍有效，研究员能用同一批数据比较不同方法。

**一项任务应能回答三个问题**　选择了什么组合？哪些输入和证据允许它在指定环境中工作？结束后如何重现结果？任何一项答不出来，都应指出缺口以及仍可进行的检查。

**目标体验**　操作者先表达任务，平台给出方案、冲突和证据，确认后由所选环境消费方案。命令行是独立工作方式。网页提供可选的查看与实验功能。已验证范围查[当前工作包](ROADMAP.md#now)，不从选项是否可见推断能力。

| 完整场景 | 用户应能观察到的结果 |
|---|---|
| 选择 RC、室内地图、NDT 手动初始化、避障启用和已有性能配置 | 在同一终端查看配置及 0.5 m/s 上限、检查方案和连接实车。选择连接前不访问设备。任务自动打开 RViz，仍须等 READY 再单独启动 |
| 选择 RC、校园、融合定位、关闭避障与当前性能配置 | 离线看到实际生效值、来源与摘要。更换地图或参数后旧计划失效。现场须独立确认并核对设备和停止反馈 |
| 保留路线，切换 Hooke2 | 超出转角时看到要求和上限，无执行动作。切回 RC 得到原计划，无需修改算法 |
| 选择天门山仿真任务，改变性能预设 | 启动前核对部署和限值，结束后凭编号复核合同、实际峰值和失败原因。报告不用于实车放行 |
| 对同一封存会话比较策略 | 相同输入下能复算有效样本与排除原因。删除研究扩展后仍能完成原回放，历史预测不能当闭环成绩 |

**首版演示**　离线切换 RC 与 Hooke2 的示例配置，解释换车后失效的条件。让纯本地地图搭配 GNSS 初始化，验证系统拒绝并说明冲突。随后审计三条真实记录，选合格片段复算速度跟踪误差并运行两个轨迹示例。移除第二个示例，第一个结果应保持一致。

| 我现在要做什么 | 从这里开始 |
|---|---|
| 查看两个仓库、分支职责和桌面路径 | [仓库结构](ARCHITECTURE.md#repositories) |
| 看本轮做什么、谁验收、做到哪一步 | [路线图与当前任务](ROADMAP.md#now) |
| 检查平台是否覆盖某项需求 | [设计评审标准与十二项能力](ROADMAP.md#coverage) |
| 判断一个新功能放在哪里、允许依赖什么 | [架构边界](ARCHITECTURE.md#layers) |
| 判断现有数据是否足以支持某项研究 | [数据与时间合同](ARCHITECTURE.md#data) |
| 让 AI 连续开发或中断后接手 | [连续开发约定](AGENTS.md#continue) |

产品负责人按版本确定目标、边界和验收口径。AI 在授权范围内负责实现、测试、修复和交接。只在 [当前任务](ROADMAP.md#now) 维护进度。

<a id="quickstart"></a>
## 快速开始

在车载机或开发机的终端打开任务中心。

```bash
cd ~/Desktop/AutoRacer
./AutoRacer
```

**检查室内避障方案**　按 `3` 选室内 `v2_1`，若现场使用 `v2` 则按 `2`。核对 RC、NDT 手动初始化、避障启用和性能配置。按 `V` 检查方案，右上角会显示「检查通过」。这一步只检查本机文件和参数，不连接实车，也不会打开定位地图。

**性能配置**　车辆页按 `5` 查看或选择已有配置。只有一套时自动选中，多套时按名称选择。当前 RC 只有 [`wangu_asphalt_20260907`](src/platform/rc/autoracer_rc_bringup/config/rc/driving_profiles.yaml)，速度上限 0.5 m/s，纵向加速度范围 −1 至 2 m/s²。车辆页只读显示这些参数。按 `D` 还可查看起步速度、横向加速度上限和路线策略。

**NDT 手动初始化**　选择连接实车后，任务会自动打开 RViz，并启动所需的传感器。你只要在地图上标出车辆当前位置和朝向。选择「RTK 初始化 + NDT」或「RTK 与 NDT 融合」时，RTK 自动确定起点。

使用方向键和回车选择，也可直接按左侧标记键，无需再按回车。`0` 或 Esc 退一级，首页 `Q` 退出。输入框中按回车提交，留空回车取消。纯文本终端每次输入标记或完整名称后按回车。

| 想做的事 | 操作 |
|---|---|
| 从底盘开始自选 | 首页 `N`。地图列表会标明避障条件和不兼容原因。新建时唯一可用的选项自动填入 |
| 只改当前任务的一项 | 车辆页 `1` 底盘、`2` 地图、`3` 定位、`4` 避障、`5` 性能配置。冲突时可返回。改动生效后按 `V` 重新检查 |
| 选择避障方式 | 「观察」会记录避障结果，车辆仍按原路线行驶。「启用」会根据障碍物调整路线。两种方式都随任务启动 ZED X 和障碍物检测 |
| 下次复用 | `W` 输入短名保存。首页 `O` 选回任务，重新校验输入。个人列表存放在 `~/.local/share/autoracer/missions/`，也可另存为仓外 JSON |
| 检查设备或采集数据 | 首页 `T` 进入独立维护区，不能从这里启动驾驶 |

熟悉任务名后可直接在命令行检查方案。两种入口共用同一套计划解析和参数校验。

```bash
./AutoRacer tasks
./AutoRacer run rc-indoor-v2-1 --dry-run
```

**RC 室内避障**　[rc-indoor-v2-1](missions/rc-indoor-v2-1.json) 选用室内 `v2_1` 路线，[rc-indoor-v2](missions/rc-indoor-v2.json) 选用 `v2`。两者均为 RC、LiDAR 与 IMU 辅助的 NDT 手动初始化、启用避障、限速 0.5 m/s。两份路线的采样不同，须按现场版本选用。平台不会将 `indoor` 自动指向某一份。

`--dry-run` 不连接设备。它根据所选配置和路线核对本次速度表、运行参数与各模块的输入，返回 `verified`、轨迹来源和计划摘要。0.5 m/s 是命令上限，不能据此推断实测速度或避障效果。室内路线策略 `indoor_ndt_only_0.5mps` 来自路线发布清单，与车辆性能配置分别核验。室内抓地能力、制动表现及避障仍待现场验证。

**怎样读避障状态**　`BYPASS` 代表规划出了绕行轨迹。车已静止、前方有障碍时，首点速度仍可能为零。实测时请分别记录轨迹、门控指令和车辆反馈。任务还在运行时，障碍清除后可能恢复行驶。`STOP` 代表规划了停车点，不能据此确认车已停稳。

**现场流程**　仅供已独立获批的操作者，本仓当前无实车放行结论。室内避障需要适配的地图、激光雷达、ZED X 深度相机及对应标定。

本机雷达网口接通后由 NetworkManager 自动加载 `autoracer-lidar`。准备时核对雷达驱动配置、有线链路和路由。若提示雷达网络未就绪，先检查供电与网线。用 `ip -4 route get 192.168.1.200` 可只读确认，本车应显示 `dev eno1 src 192.168.1.102`。同网段的 Wi-Fi 能连到 Orin 也不能证明雷达已连接。路由通过后仍需等待真实点云与定位。

1. 在车载图形桌面的终端核对车辆任务后，按一次 `F` 直接连接实车并准备，无需输入车名。也可在本机交互终端执行 `./AutoRacer run rc-indoor-v2-1` 直接连接。两个入口都不会自动发车。只检查方案请按 `V` 或加 `--dry-run`。
2. 保持手动模式和静止。定位窗口（RViz）左侧有操作提示。等灰蓝色地图和黄色完整路线出现，选上方的 `2D Pose Estimate`，在车所在的位置按住鼠标，向车头方向拖动后松开。若提示无法打开地图，先检查是否在可显示窗口的图形桌面中运行。
3. 回到原终端，显示「准备完成 (READY)」后按 `S` 才发起启动复核。按 `Q` 在启动前取消，启动后请求停车。任务结束时自动关闭定位窗口。请求应答或窗口关闭都不能证明停稳。停稳未确认时按现场应急流程处理。

**准备失败时**　用 `./AutoRacer session 记录编号` 查看本次事件和回收结果。「未请求行驶」只表示该任务没有记录启动请求，不能证明车辆静止。若提示录制未启动，请先查 `data/episodes/记录编号/manifests/session_manifest.json` 的 `recording.fault` 和 `recording.exit_code`。本次录制的辅助进程写 `session/recorder-helper.log`，rosbag 写 `session/recorder.log`。保留原记录，每次任务使用独立目录。

### 自选与复用

以下命令按 ID 选用已有性能配置，保存任务并重新检查。文件已存在时拒绝覆盖。

```bash
./AutoRacer plan rc_indoor01_run02_lio_loop_v2_1 --vehicle rc \
  --localization ndt_only --avoidance enabled --profile wangu_asphalt_20260907 \
  --save "$HOME/indoor.json"
./AutoRacer run --config "$HOME/indoor.json" --dry-run
```

命名任务、个人文件与自选参数三选一。保存时记录配置 ID 和本次速度上限，重开时重新解析。可把 `plan` 输出的 `plan_sha256` 传给 `run --expect`，输入改变时拒绝执行。旧任务中较低的限速会保留，仅可离线检查。

| 目标 | 入口与边界 |
|---|---|
| 校园 RC | `./AutoRacer run rc-campus --dry-run` 检查[校园 RTK 与 NDT 融合定位](missions/rc-campus.json)，关闭避障 |
| Hooke2 | 从首页 `N` 选车并核对转角限制。车辆端只接入需独立批准的反馈检查，整车驾驶未开放 |
| 天门山竞速开发 | `OPENBLAS_NUM_THREADS=1 ./AutoRacer sim pix reliability` 在 B1 做 CarMaker 闭环对照。本机用 `sim pix localization` 做分段试验，`sim pix sensor-replay` 回放原始录包。首页 S 可查看历史报告 |
| 回放与研究 | `./AutoRacer run replay` 读取[封存记录](missions/replay.json)比较四组规划与控制策略。首页 `L` 进入实验。故障会话仅可做传统链诊断，未封存的会话拒绝回放 |
| 安装与现场维护 | `./AutoRacer system --check` 离线核查安装、路线和仿真版本。设备检查及采集从 `./AutoRacer maintenance` 进入，须有现场授权 |
| 核对 RC 会话 | `./AutoRacer session 会话编号` 核对计划、运行事件、停稳和清理。缺证据的旧会话标为 `legacy`，未封存标为 `unsealed`。只有完整成功返回 0 |
| 复验与恢复 | `./AutoRacer verify` 复验离线基线。构建后可选 `verify rc` 或 `verify full`。使用 `verify delivery` 在交付目录下的私有临时目录恢复、复验并生成源码包。结束后自动清理临时数据。均不批准发布 |

**独立的离线评估**　调参时可用 `./AutoRacer performance --config missions/rc-indoor-v2-1.json --limits-mps 0.3 0.4` 比较参考用时。一次可比较 1 至 12 个候选，估算不含跟踪误差、障碍或等待。兼容旧实验的 `plan --speed-limit-mps` 只能在当前配置及路线允许范围内收紧上限。评估结果不会写入性能配置或加入车辆页。

### 终端实验记录

```bash
episode_id=20261015T171652+0800-e3x7uuq3
./AutoRacer jobs --local preview replay "$episode_id"
./AutoRacer jobs --local submit replay "$episode_id"
./AutoRacer jobs --local list
./AutoRacer research --adapter wm
```

本机任务前台计算，记录在 `~/.local/state/autoracer/local-jobs`。提交可附 `--expect` 和预览的 `request_sha256`，需要幂等重试时指定同一 `--ticket`。从另一终端用 `./AutoRacer jobs --local get ID` 查询，亦可用 `cancel ID`、`retry ID`、`export ID`。用 `compare ID1 ID2` 比较同版本、同一会话的 `straight` 和 `replay`。主动重跑另建关联记录，取消或失败不能排名。网页服务各自保存记录。

### 可选的实验记录与可视化

**仿真视图**　执行 `./AutoRacer studio --simulation`，打开 [仿真实验台](http://127.0.0.1:8766/)，从总览进入「天门山」。先连接 B1-4090，再点「同步状态」。操作方法见 [4090 入口](#carmaker)。没有远端连接时仍可看本地报告。

**离线模式**　运行 `python3 -B -S -m autoracer studio`，打开 [离线实验台](http://127.0.0.1:8765/)。两个入口都只监听本机，默认分别使用 `~/.local/state/autoracer/sim` 与其上级目录保存历史实验，避免同时占用同一个数据库。前台运行按 Ctrl+C 退出页面服务。关闭网页或页面服务不会停止已启动的远端仿真。

- 在车辆方案选择本机同名地图和路线。核对地图绑定、点云与路线哈希，比较本仓 RC 配置和导入的 Hooke2 模型的转角。命令行用 `python3 -B -S -m autoracer routes` 列出候选，追加地图 ID 检查。曲率取自已发布 CSV，最大需求按轴距和曲率估算，不包含车宽、动态余量和参考点转换。路线声明速度、当前性能文件和实车授权分别判断。
- 在「车辆方案」选地图、底盘、定位和避障，点「生成并复核」。命令行示例为 `python3 -B -S -m autoracer plan rc_campus_long_route_v1 --vehicle rc --localization ndt_gnss_fusion --avoidance off`。定位可选 `ndt_only`、`ndt_gnss_init`、`ndt_gnss_fusion`，避障可选 `off`、`shadow`、`enabled`。页面只给出地图支持的定位方式。两种入口都复用 RC 正式参数生成器，需要系统 Python 和 PyYAML。两张室内地图还可复核观察与启用避障，需要 NumPy 和 SciPy。程序核对发布清单中的感知合同摘要、标定、路线几何与栅格。没有匹配绑定时只提供关闭选项。临时文件随核查结束删除，返回文件摘要、当前速度包络与检查项，始终无执行权。
- RC 速度取自 [当前配置](src/platform/rc/autoracer_rc_bringup/config/rc/driving_profiles.yaml)。当前上限为 0.5 m/s。发布时的路线速度、会话速度表峰值和车辆实测速度分别显示。Hooke2 在本机只核查几何，现有 RC 路线均超出其转角上限。缺少绑定的感知资料时，观察和启用避障都会被拒绝。
- 在「合同样例」选择底盘、地图、定位、避障和性能预设。自定义 4.5 m/s 时，RC 合成声明因批准上限 4 m/s 被拒，Hooke2 合成声明通过。两者都是测试值。
- 在「离线实验」选择万谷样本，可用「规划与控制交叉对照」一次比较四种组合。要比较轨迹，先做仅直行回放，再做双策略回放。在直行记录中选择后一条进行比较。取消和中断记录不能排名。刷新按 ID 恢复，重跑生成关联的新 ID。状态在 `~/.local/state/autoracer`，可用 `--state` 指向独立目录。实验结果按任务独立生成。
- 在天门山切换本机已有的仿真会话。速度来自约 1 Hz 的 CarMaker 进度日志，峰值和判据来自原工程报告。历史极值位置仅在路线清单哈希相同时对照，前后 10 m 是诊断范围。点击重新读取只读本地快照，不连接服务器。

### v0.1 离线基线

在本项目根目录使用 Python 3.10 标准库。`-B` 禁写字节码，`-S` 不加载第三方包。以下命令不会启动 ROS 或访问设备。

```bash
python3 -B -S -m autoracer preview autoracer/preview.json
```

完整回归需要 Linux、Bubblewrap、本仓的 `courses/` 和独立提供的 `data/episodes/`、`maps/`。下列命令包含单元测试，再用三个固定样本与关联资产复验，输出 JSON。缺数据时只运行上面的示例，保留真实验收的缺项。

```bash
python3 -B -S -m tests.verify
```

分项使用时将目录指向 Episode 根目录。下例审计万谷历史记录、复算指标，再检查当前资产能否替代历史资产。

```bash
episode=data/episodes/20261015T171652+0800-e3x7uuq3
python3 -B -S -m autoracer audit "$episode"
python3 -B -S -m autoracer replay "$episode"
python3 -B -S -m autoracer assets "$episode" .
```

- `preview` 仅接受合成样例。将 `request.vehicle` 切至 `hooke-01` 查看生效来源。将 `map` 和 `course` 改为 `hall`、`hall-loop`，保留融合定位可复现拒绝，改为 `ndt_only` 可查看无 GNSS 依赖的组合。
- `audit` 区分会话、录制、驾驶结果与评价资格。分类成功不代表正常完成。仅支持本次核过的 fixed_route_episode v1 和解析配置 v2。未封存数据库不解码。
- `replay` 对合格记录运行原速、四倍速、重置后原速的虚拟时钟回放。加 `--straight-only` 可只运行直行示例。指标口径见 [A3](ARCHITECTURE.md#data)。
- `assets` 核验历史快照、当前地图分块和路线、会话派生几何及可识别的回读字段。上例当前应返回 1，并给出 `mismatches`。该拒绝是回归用例。
- 以上四个分项命令返回 0 表示所请求的检查完成，1 表示不匹配、未知或没有有效配对，2 表示输入不支持、损坏或会话不适合计分。以各字段为准，所有结果均无实车授权。

### 离线工具与历史审计

以下命令沿用上面的 `episode` 变量。换车与基线检查遇到阻塞会返回 1。算法比较只在记录时钟下对齐，不会写入命令。

```bash
product=.
python3 -B -S -m autoracer baseline "$product"
python3 -B -S -m autoracer readiness "$episode" "$product"
python3 -B -S -m autoracer matrix
python3 -B -S -m autoracer chain "$episode" --planner lookahead --controller persistence
python3 -B -S -m autoracer tune "$episode"
python3 -B -S -m autoracer research
python3 -B -S -m tests.delivery
```

- `matrix` 以同一份合成声明验证 9 种组合的来源和撤回。实际记录对照 `chain` 分别取规划目标第 1、2 个点，控制对照可选录制值或当前速度。没有从记录反演真实控制器。可在已配置 ROS 2 Humble、autoware_planning_msgs 和 autoware_control_msgs 的 Python 环境中运行 `python3 -B -m tests.verify_ros`，用官方反序列化器复核两份封存样本。该复核不创建 ROS 节点。
- `tune` 默认在一条记录内按时间切分，仅供探索。用 `./AutoRacer tune "$episode" --holdout 独立会话目录` 对恒转率预测器另做留出复核，限 5 个增益，要求记录、地图、路线和事件来源独立。车辆性能搜索 `profiles 文件.json` 按预先给定的搜索集选一个候选，在留出集核查约束、回读与收益，禁止自动应用。输入样例见 [网格测试](tests/test_platform.py)。
- `research` 运行 E2E、VLA、WM、RUA 确定性替身，测试输入可见时间、权限和输出类型。可用 `--adapter e2e`、`vla`、`wm` 或 `rua` 单独检查。没有加载真实模型。`tests.delivery` 在新临时目录复验白名单源码包，输出至 `dist/`。不含本机许可、数据、快照或运行状态，不执行发布。
- `campaign 计划.json [尝试.json]` 先锁定五类场景、种子、版本与预算，再逐次核查配对结果。输入结构与负例见 [配对测试](tests/test_platform.py)。这个检查器不签发批准，也不凭提交者给出的证据摘要判定原始文件真实。

<a id="carmaker"></a>
<a id="sim-install"></a>
### 安装独立仿真项目

实车运行和 `./AutoRacer verify` 不要求安装模拟器。仿真器按平台放在独立的 AutoRacerSim 项目。终端旧命令 `sim pix`、`sim indoor`、`sim stage` 只转发到已核对的 CarMaker 发行版，不查找相邻工作树。将尖括号变量替换为前一步输出，选择已有空间充足的本地目录和新文件名。

先按[分支职责](ARCHITECTURE.md#repositories)选择版本。日常开发用 `dev`。标准版 `standard` 提供 RC 和 Hooke 原驾驶链。当前 `main` 保留稳定基线。`dev` 包含 PIX 和原驾驶链，导出 `tm99-racing`。两版分别安装，切换后核对绑定。切分支不会改变已安装的模拟器。已核验的安装可用 `./AutoRacerSim select <安装摘要>` 重新选中，再用 `./AutoRacerSim status` 查看。产品端另按第 3 步绑定同一安装，版本不符会拒绝启动。

1. AutoRacer 导出 `./AutoRacer export-runtime <绝对路径.zip>`，记下产品类型和 SHA-256。
2. AutoRacerSim 安装 `./AutoRacerSim install <绝对路径.zip> --sha256 <产品摘要>`。用 `./AutoRacerSim platforms` 列平台，用 `./AutoRacerSim carmaker verify` 核对 Plan 5 部署包。可用 `./AutoRacerSim carla check` 离线核查 CARLA 依赖。
3. 需要使用原有终端或实验台时，回 AutoRacer 执行 `./AutoRacer sim bind <release绝对路径> --expect <安装摘要>`。绑定只保存本机版本选择。安装受控资产和构建所选环境后再运行仿真。源码变化后重新导出、安装和绑定。继续读取历史记录不需要重跑。

数据独立导入。用 `./AutoRacerSim carmaker assets route --from-dir <数据根目录>` 准备路线对比，`rc` 准备四张 RC 地图及试验输入，开发版的 `sensors` 包含路线、三维场景、定位图、传感器试验输入、评分基准和回放对照路线。后者可加 `--recordings <TM99/data 的绝对路径>` 只读挂接原始录包。省略 `--from-dir` 只检查已安装文件。只复制清单中的数据文件，不从数据根目录执行代码。RC 的 ROS 依赖和产品需在安装目录单独构建。

以下 PIX 和 RC 仿真命令中的相对数据与产物路径以所选安装目录为准。原产品 `dist/tm99` 保留历史材料。新包不自动包含这些记录、地图、原始传感器录包、授权、底盘标定、ROS 构建或 B1 已部署文件。

### 4090 上的 RC 避障诊断与三维回放

**RC 闭环范围**　隔离的 ROS 客户端接收仿真车身位姿作为理想里程计，使用模拟雷达回波检查感知、避障、规划与控制。该试验不评价定位精度。输入与结论按 [A4](ARCHITECTURE.md#sensor-evaluation) 分开记录。

此处的 `sim indoor --scene clear` 只移除人为布设的障碍物，避障节点仍然参与规划。关闭避障的竞速基线另见[验证范围](ROADMAP.md#now)。两类结果分开统计。

#### 室外实跑配置全程对照

准备已构建的 RC 环境、指定实跑会话（`AutoRacerSim/platforms/carmaker/indoor/field_course.py`）、对应地图和已获准的 B1 会话。复用下文的 CarMaker 车模、C32 回波仿真、隔离 ROS 节点与回放。入口沿用 `sim indoor`，室外全程通过 `--variant` 选取。只运行仿真，不向底盘下发指令。

```bash
./AutoRacer sim indoor --map all --scene all --variant field --seed 20261218
./AutoRacer sim indoor --map all --scene all --variant field-local --seed 20261218
./AutoRacer sim indoor --map all --scene all --variant field-preview --window 5 --seed 20261218
./AutoRacer sim indoor --map wangu --scene all --variant field-hold --window 5 --seed 20261218
```

- `field` 对照组使用 Wangu 191.93 m 和学校 Site2 996.69 m 的历史路线，从原线零里程静止起步。校验路线、地图、速度表、控制器与门控配置，运行时回读关键参数。历史限速 4.3 m/s，控制器平滑窗口 15。叠加隔离的 `restart` 避障试验，主规划前视参数 6 m，避障视距 4.5 m，障碍停车余量 0.30 m。仿真定位取自车身，未复现现场定位误差或接管位置。短路段 Wangu 的摘要限制不适用于这份独立核验的历史路线。
- `field-local` 只把起步所需视距按首个控制周期可达到的速度计算。实际行驶仍验证完整停车包络。`field-preview` 再按可见距离给出约 1.16 m/s 的局部目标，连续一车身的空间都很窄时降至约 0.43 m/s。可显式调整平滑窗口。有运动预测时，对已通过完整安全检查的候选优先比较近期可行距离，降低短暂预测变化引起的左右换侧。
- 视距调整组还会检查偏离原线的唯一通道。连续两排都必须横移超过 0.10 m、且整车可选横向范围最多 0.20 m 时，按一车身内能停车的距离提前减速，当前配置目标约 0.73 m/s。车速表中的更低限速仍有效。真实转角、转向速率、停车距离和预测占用另行检查。
- 规划器用二次规划在已观测的可行区间内平滑横移。连续单侧缺测时偏向余量较大的一侧。连续从同侧绕浅障时减少额外横移。下一段已观测为空闲时可以提前规划回线。未知格与占用格都禁止驶入。粗采样的附加误差余量导致制动圆弧检查失败时，可在剩余时间内沿同一条圆弧加密复验，仍保留整车 0.10 m 保护范围、延迟行程和停车余量。
- Wangu 与 Site2 均保留原地图和原路线边界。Wangu 每侧 0.50 m，历史 `field-width` 试验排除在本轮运行与验收之外。`field-hold` 从 `field-preview` 出发，仅在仿真车模收到延迟后的停车请求且速度绝对值不超过 0.001 m/s 时，增加纵向位置反馈。重新请求行驶即释放。不裁剪反馈读数，不改变倒车拒绝条件。执行器未经实测，不能用于实车。
- `--scene all` 依次跑原地图 `clear` 和静态加障 `random`。按随机种子分段摆位（`AutoRacerSim/platforms/carmaker/indoor/outdoor.py`），Wangu 6 处、Site2 26 处，锥桶和箱子各半。起步前完成摆放，剔除没有几何绕行空间的候选。没有横穿、突然切入或封路。保留原地图立面和全部急停保护。几何筛选不保证感知、控制或整车通过。
- 仿真中的避障节点持续接收局部占用和主路线。地图立面参与碰撞检查，新增回波按扫描时间跟踪，首次出现和短暂失观时都保留运动不确定性。斜掠箱角的单点要有连续可见的同一表面、相符的射线几何且无独立运动匹配，才能并入已有观测。关联可使用当前帧的共同点，判静止仍至少需要 0.50 s。
- 室外视距调整组用持续可见部分在射线横向的投影宽度核对斜面。早期固定单点必须与同一边角逐次对上。它移出原格时先保留独立观测。对于沿同一侧面前后跳动的单点，需要稳定表面、至少四次共同观测、深度折返并重访原格，才能重新关联。先前轨迹继续预测至原期限。多个目标争用同一次观测时，持续可见的表面不能被当作孤立点的速度更新。
- 如果相邻观测都掠过同一固定边缘，单点沿射线跳过一格对角线以上，就降低测距对速度估计的权重。判断是否掠过同一边缘时，计入该距离上相邻两束光的横向间隔。下一对观测仍需通过相同的几何检查，最多再沿用一次该测距不确定性。横向观测保留原精度，按最大方向的不确定性检查碰撞。连续两次位移符合相同速度时恢复正常权重。仅有一次深度跳变时，真实接近也可能暂时被低估。上述依赖雷达视角的处理仅在隔离的 `--preview-test` 试验中启用。
- 已稳定的目标若因视角变化只剩部分回波，会核对新旧扫描位置、共同占用和遮挡方向。试验中的表面重叠度取两帧共同占用格数的两倍除以两帧格数之和（Dice 系数）。达到 0.75 只允许继续核对视角漂移。若新增格紧邻原表面，还要比较单帧和一段时间内整体平移是否更符合观测。即使目标判为静止，当前占用仍参与避障。稀疏回波从原表面分离后，关联到另一点仍可能造成虚假高速预测。
- 室外仿真调整组的诊断记录在每帧 `timing` 中。`sent_ns` 为本次两张栅格共同的 ROS 发布戳。`steps` 记录最近四次规划的序号、跟踪器采用的栅格戳、规划位姿戳和运动预测圆数量。按序号去重后用栅格戳匹配，才能区分跳过扫描和连续规划沿用同一扫描。无记录的周期不能推断。该诊断仅覆盖仿真输入到规划端。
- 左右两条路径都受运动预测限制、都已验证能停车时，若换侧收益小于一个停车采样间隔，且原侧下一点仍能维持车速，就保持原侧。可直接通过、需立即减速或原侧已不可行时不套用这条规则。视距限速组如果在空旷弯道入口无法接续原曲线，可按转角反馈重算起始弧，仍复核整车扫掠范围、转向速率和停车距离。
- 仅评分器记录激光射线实际首先击中的障碍。用对应回波和当帧地面重新投影，要求同格至少两次有效回波，且感知在当前帧也将该格判为占用。斜面落在格子边缘时，格心可能在箱体外。评分不再用格心代替检出，也不把历史占用当作当前观测。障碍编号和真值坐标不发给规划器，碰撞和间距单独核验。
- 只认连续闭环的实测进度和终点确认。每处须在接近时至少两帧检出、整车通过、保持超过 0.10 m 的余量并在障碍后 9 m 内回到原线左右 0.10 m。中途停留超过 5 s、输入过期、故障、超速、急停或失去急停状态都不通过。终点要求路线和车身均距目标不超过 2 m，已收到 `ARRIVED` 和 `FINISHED / STOP_CONFIRMED`，车速绝对值不超过 0.01 m/s。模拟底盘按门控最终挡位指令返回逻辑挡位，须确认驻车并解除接管。车身未模拟 RC 串口故障处置，失去控制即结束评分。
- 结果位于命令输出的 `evidence` 目录。批量试验复制 `CarMaker-C32.zip` 并完整解压，打开 `index.html`。单次长回放须一起复制 `replay.html` 和同级 `replay.cloud/`。下拉菜单可跳到障碍前，点击车速曲线可定位到减速或停车帧，黄色刻度标出经过预置障碍的时刻。`obstacles.csv` 给出摆位、检出和通过记录，`gap_m` 为按车身与障碍外接矩形计算的间距下界。未到达的摆位不计成功。非零退出意味着未通过或试验中断。

#### 三图短路段

先完成[本机 RC 构建](#build)，准备所选地图与路线，并在本机用下节的 `connect` 建立获准的 `zjs` 会话。沿用 `sim indoor` 入口，不连接车辆。第一条跑三张图的全部场景，第二条只跑 Wangu 单锥桶。每次试验单独启动和回收车身与 ROS 节点。

```bash
./AutoRacer sim indoor --map all --scene all --variant restart --window 5
./AutoRacer sim indoor --map wangu --scene cone --variant restart --window 5
./AutoRacer sim indoor --variant original
./AutoRacer sim indoor --variant local --window 5
./AutoRacer sim indoor --variant restart --window 5 --scene side
./AutoRacer sim indoor --variant tracking --window 5 --scene side
```

- `--map all` 依次选择 Indoor v2_1、Wangu 和学校 Site2。单图默认 v2_1，仍可选 v2。`--scene` 默认空路 `clear`，所有名称见 `./AutoRacer sim indoor --help` 和摆位定义（`AutoRacerSim/platforms/carmaker/indoor/scenes.py`）。`all` 共 30 项，含相同左侧单箱的复测。摆位沿各地图参考线取里程与左右偏移，不假定三处的转弯位置、路宽相同。
- `--distance 5|10|20|30|35` 指目标路线里程。弯道组从约 7.5 m 开始，起步前已放置障碍，默认目标 20 m。其他组从室内约 0.8 m 或室外 0 m 开始，前进约 0.5 m 后加入障碍，默认目标 10 m。故障、停留等会提前结束。到达后结束采样，不验证终点制动或整圈。
- `--window stock|3|5|7` 调整临时 MPC 配置的两个曲率平滑参数，默认沿用 15。默认 `local` 以室内栅格半宽 6 m 设置主规划前视，避障视距仍为 4.5 m。`restart` 在此基础上，沿参考线左右各一个车宽按半格加密横向采样，试验完整通道中跟随和绕行的低速起步。若首次规划已经需要绕行，隔离的 `restart` 和 `tracking` 试验也接受通过整条轨迹与动态检查的正速绕行参考。`tracking` 再试验最短预测长度 2 m、横向偏差与终端横向偏差权重各 20。均不写回实车配置。
- B1 在独立临时目录用 CarMaker 15.1 计算平地车身运动。外部输入为本机 `data/references/carmaker-rc/{Vehicle,Tire}`，取自 B1 的 `release-b450b1ad5fd98106` 内同名 GhostRabbit 车模与轮胎，按摘要（`AutoRacerSim/platforms/carmaker/indoor/plant.py`）核验。仿真用RC 指令转换和暂定执行器模型（`AutoRacerSim/platforms/carmaker/indoor/driver.cpp`），通用动力总成空挡，纵向外力延迟 0.17 s、响应时间 0.04 s。轮胎、驱动及制动尚未标定。
- 本机每 50 ms 取仿真位姿，在雷达模型（`AutoRacerSim/platforms/carmaker/indoor/lidar.py`）里用经核验的 PCD 切片估计地面及立面，叠加场景几何，模拟 360°、1440 个方位、32 线、8 m 范围的遮挡回波。模拟采用平地、等间距仰角和瞬时扫描，未标定实物 C32 的发射时序、噪声或丢包。没有接相机和定位算法。近场仅在下射回波支持下补充通视区，假定障碍落地且至少与传感器等高，不能验证低矮物体。
- 本机隔离调用正式地面分割、雷达可见性和时序栅格算法，按地图走廊限制可行区。已登记的背景占用参与避障，动态跟踪不重复接收背景。场景坐标仅用于生成回波和独立评分。ROS 节点运行规划、跟踪、避障、MPC 与门控，最终指令回传给车身。室外临时配置只在隔离试验中生成。Wangu 路线清单的输入合同、发布清单、点云元数据三项摘要与本机不符，仅允许固定版本的仿真配对，不据此认定配准合格。
- 在 `dist/indoor/<编号>/` 查看 `report.json`、`trace.jsonl` 与 `inputs.json`。非零退出表示未通过或试验中断。实车配置的 0.5 m/s 约束下发指令。为比较试验版本，这里另按物理计算步统计模拟车速峰值与超过 0.5 m/s 的累计时间，保守地把任何超出记为本次诊断未通过。每 50 ms 独立检查整车外廓及 0.10 m 余量。侧箱须绕过并回到路线左右 0.10 m 内，中央箱及封路须在正常控制下停车至少 5 s，车头余量至少 0.30 m。故障停车、输入过期、触及余量都不能通过。这里只评估虚拟路段，完整验收见[试验组](ROADMAP.md#avoidance-simulation)。
- 有障碍场景还要求至少两帧观测占用与摆位重合，出现地面分割无效帧即失败。统计重合只用于事后核对，不能证明每个障碍都已检出。单次打开 `replay.html`。批量结果在 `dist/indoor/c32-<编号>/`，`runs.jsonl` 每次试验结束时追加一行。跨电脑只需复制 `CarMaker-C32.zip`，解压后用新版 Chrome 或 Edge 打开 `index.html`。本机可直接打开 `replays/index.html`。三维画面按帧显示 1/5 的回波，感知使用全帧。红点表示落在当前观测占用格内的回波，不区分墙、行人或箱子。黄虚线为原路线，绿线为规划，紫线为模拟车身轨迹。

### 4090 上的天门山仿真

#### PIX Hooke 车身试验

本节所有 `sim pix` 命令使用 `dev` 导出的 `tm99-racing` 包和匹配的模拟器安装。标准天门山任务仍走 `missions/tm99.json`。

`OPENBLAS_NUM_THREADS=1 ./AutoRacer sim pix prepare` 在本机检查路线、计时门和道路边界，默认按 60 km/h 准备。系统 Python 需要 NumPy、SciPy。外部输入在 `data/references/hooke/`，包括 `TM99-b450b1ad5fd98106/{course.csv,road_extents.csv,manifest.json}` 和[清华分支资料](ROADMAP.md#hooke-evidence)。60 档另需下文传感器闭环的冻结路线和 TM99-Track-v1.0 路面资产。路线模块（`AutoRacerSim/platforms/carmaker/pix_course.py`）核对摘要并按里程约束和刚体变换配准。清华文件仅提供平面轨迹和期望速度。不能用适配结果推断清华决赛轨迹和控制器表现。

**60 km/h 路线对照**　`OPENBLAS_NUM_THREADS=1 ./AutoRacer sim pix compare` 顺序执行 `sensors --case pace` 和 `sensors --case pace-thu`。均使用当前可变宽度物理路面、重载低附着、种子 452、相同定位和控制器。对照计划、结果和两趟编号在 `compare-series-*/` 下。未全部通过时，已跑完的用时仅供诊断。两趟均完赛时可打开 `TM99-60.html` 查看逐段差、仿真实际走线、速度与控制量。单趟可独立复验。

| 参考表 | 单趟 `sensors --case` | 走线 | 速度规划 |
|---|---|---|---|
| `ours.csv` | `pace` | 本仓保护路线 | 本仓 pace |
| `thu_adapted.csv` | `pace-thu` | 清华适配线 | 以清华期望速度为额外上限 |
| `thu_geometry.csv` | `pace-thu-line` | 清华适配线 | 用本仓 pace 根据新曲率、坡度重算 |
| `thu_speed.csv` | `pace-thu-speed` | 本仓保护路线 | 以清华期望速度为额外上限 |

四张表共享 60 km/h 上限、4.7 m/s² 横向预算和三维路面的加减速约束。清华期望速度在前后向速度规划之前加入，无法可靠配准处取本仓值。适配线在原赛道与 RD5 的共同范围内对横移做有界平滑，起终点 8 m 内及无效配准处固定到本仓保护路线，独立留出观测只参与复核。原始文件不变。用 `prepare --max-kmh 54` 或 `compare --max-kmh 54` 复验旧路面、旧控制器的四组诊断，勿跨版本比较用时。

**天门山参考路线 CSV**　`sim pix prepare` 在新建的 `dist/tm99/pix/prepare-series-*/` 下输出 `ours.csv` 等四条对照路线。每趟道路仿真把实际输入保存为 `reference.csv`，传感器闭环的控制器副本在 `agent/reference.csv`。用 `plan.json` 和 `inputs.json` 核对版本和文件摘要。台架试验无需路线。

- `tm99-map-csv-v1` 使用逗号和一行表头，按下山行驶顺序写 21,305 个点，数值保留七位小数。前四列为 `east_m,north_m,target_mps,grade_dz_ds`，依次为地图 ENU 东向和北向坐标（米，CarMaker Fr0）、目标速度（米/秒）、纵坡（高程变化量除以平面弧长变化量，下坡为负）。仅迭代学习路线增加第五列 `curvature_correction_per_m`（曲率修正量，1/米）。
- 新试验只接收对应列序的 CSV。外部 `course.csv` 和清华原件沿用各自的格式。冻结地图和旧试验的空格表经原摘要校验后转换，保留原件供复算。新路线文件缺失或被改动时停止，不能用同名旧表替代。

**CarMaker 车身与闭环试验**　下表使用已连接的 B1 隔离环境。`bench` 是开环台架。其余试验用理想车身反馈或合成观测进行闭环对照，可比较相同条件下的仿真用时和余量。定位试验的输入见[天门山竞速研究](#tm99-research)。

| 命令 | 试验 |
|---|---|
| `./AutoRacer sim pix bench` | 仅平地，读取轮载、扭矩、实际轮角、0–30 km/h 加速及制动停稳 |
| `OPENBLAS_NUM_THREADS=1 ./AutoRacer sim pix compare` | 60 km/h 传感器闭环对照本仓和清华适配路线，旧版四组诊断需显式选 54 档 |
| `./AutoRacer sim pix sweep` | 本仓路线和速度，逐项改变质量、重心、悬架、转向分配、轮胎、驱动和制动，并测试组合扰动 |
| `./AutoRacer sim pix guard` | 全程横向加速度预算 2.5 m/s²、规划制动 1.40 m/s²，基准和组合扰动各一趟 |
| `./AutoRacer sim pix adaptive` | 根据坡度、弯道横向需求与制动需求局部减速，两份速度表各跑基准和组合扰动 |
| `./AutoRacer sim pix preview` | 保持上一组速度曲线，只增加高速前视距离 |
| `./AutoRacer sim pix steering` | 组合扰动下取消额外局部限速，重复原前视与长前视的速度表对照。本仓速度加原前视的基线见 `sweep` |
| `./AutoRacer sim pix rebuild` | 用 TM99 上下坡原始录包重建定位 PCD、轮胎接触 RD5 和三维场景，固定预测控制与速度表，在 B1 对照两种路面各 6 趟 |
| `./AutoRacer sim pix robust` | 在两向数据上复核雷达通道、估计录制系统有效外参、逐点重投影和分块配准，在 B1 上复验定位退化及停车，保留对照失败记录 |
| `./AutoRacer sim pix boundaries` | 离线提取两侧路界，更新原生 RD5 和三维场景，在同一条可变宽度道路上对照原规划与按路界重算的赛车线和速度表 |
| `OPENBLAS_NUM_THREADS=1 ./AutoRacer sim pix performance` | 固定 TM99-Track-v1.0，辨识车身响应，重算三维路线与速度，配对检查自适应控制、观测异常和故障停车。使用下文所列的额外录包和定位中间数据 |

`boundaries` 沿用 `robust` 的建图、定位保护与隔离环境，另需约 2 GiB 非系统盘空间。查看 `edges-assets-*/verification.json` 的两向支持率和留出偏差，逐段数据在 `sections.csv`。正向横向坐标朝左，表中两侧距离均取正值。证据码 3 表示两向一致，2 表示单向，1 表示两向分歧，0 和 −1 分别为短缺口与超过 8 个断面的推算。几何路界来自高差和可见地面的变化，不能区分所有岔路、停车区和赛规禁止区域，规划仍受原赛道边界约束。

把 `edges-series-*/TM99-3D.html` 复制到其他电脑即可查看。绿色实线与粉色虚线分别为新旧规划，车身按所选试验的实际仿真轨迹移动。蓝边为双向支持，橙边为单向、分歧或推算，白色短带仅表示点云反射标线候选。用「原线近路肩」定位差别明显的弯道。单独复制 `report.html` 可看全部试验。两版都无在线车道线识别依赖。边距按两种边界中较小值计，原线要求 20 cm，新线另加 40 cm 约束。`edge-holdout.json` 另用留出扫描中偏内侧的观测复核，不参与优化和计分。

`robust` 复用下面的建图依赖，需非系统盘至少 32 GiB 空间。产物在新建的 `rebuild-assets-*/calibrated/` 和 `robust-series-*/`。仿真只接收压缩路面、控制器、参考轨迹和按里程排列的配准残差等试验输入。卫星偏差、雾中稀疏杂点、降频及延迟为模拟扰动，车辆位姿由仿真生成观测，控制器使用估计值。保护版设置弯道边距和湿滑速度表，检查观测时间及跳变，双路超时则保持制动。对照保留基本的停车超时。两版均关闭局部避障。

可单独复制 `robust-series-*/TM99-3D.html` 查看静态地图点云和各工况仿真轨迹。左侧选工况，底部按钮跳至事件前。重复趟仅在 `report.html` 和 `summary.json` 中列出。全程用时含停稳，掉线停车另计。保护版 8 趟全程、2 趟失效停车和基准复跑一致性全部通过时，`candidate_passed` 为真。成绩只用于试验筛选，缺独立测量基准和实车标定。

`rebuild` 在非系统盘的 `dist/tm99/pix/rebuild-assets-*/` 新建资产，要求至少 16 GiB 可用空间及系统 NumPy、SciPy、PyYAML、pyproj、g++。输入见 `simulation/carmaker/pix_cloud.py` 和 `pix_surface.py`，含约 168 GB 的两份只读数据库。需已获准且已连接的 B1 隔离仿真环境。定位地图取 `localization/` 整个目录，三维场景取 `scene.glb`。仅 `TM99_joint.rd5` 进入 CarMaker 原生轮胎接触计算。每组为基准、组合扰动、低附着、载重、合成定位偏差、重复基准。沿用原边界筛查，另查重建路面的车身四角余量。

将同一次 `rebuild-series-*/` 下的 `TM99-3D.html` 单独复制后用支持 WebGL 2 的浏览器打开。默认暂停在原失载路段之前，可选起点播放全程。位置和航向来自新版基准趟，旧轮载按里程对齐。静态雷达点和拟合路面上的车身外形、颜色及标线为示意。`summary.json` 的 `passed` 要求所有对照都通过，`by_road` 分别统计，`candidate_passed` 要求新版六趟全部通过且两次基准轨迹一致。这些车模试验不验证点云定位闭环。

结果位于 `dist/tm99/pix/<模式>-series-*/`。计划、输入摘要、试验编号和量化结果分别见 `plan.json`、`runs.txt` 及 `summary.json`。全程试验的 `report.html` 可单独复制到其他电脑，点选各行及路段查看速度、余量和轮载异常。每趟原始状态在同级试验目录的 `states.txt`。完整执行且筛查未通过返回 1，缺输入或运行错误返回 2。中止样本保留，缺失全程计时。禁止把门间用时作为赛方成绩。

车模（`AutoRacerSim/platforms/carmaker/pix_vehicle.py`）按手册与 PIXKIT 的轴距、轮距、轮径和外廓建立，假设前后悬相同。轮毂扭矩在车轮上施加，由 CarMaker 计算轮胎与车身运动。0–30 km/h 仅拟合 450 kg 版本的单个时间点。四轮电机参数给出上界，试验请求最高为峰值扭矩的 44.2%。重心、惯量、线性悬架、MF52 示例胎、液压制动、转向分配与时间常数均为试验假设。使用车身真值和专用试验控制器，参考点为前后轴中点。无传感器、ROS 运行链、避障或实车执行。实车及默认部署状态不变。

筛查（`AutoRacerSim/platforms/carmaker/pix_score.py`）逐帧核查 50 Hz 时钟、三维道路进度、车身边界、速度与终点停车。全程要求终点 1 m 内且最后 1 s 速度绝对值低于 0.05 m/s、最小余量 ≥0.20 m、峰速 ≤15.5 m/s、峰值航向误差 ≤8°、稳态速度误差 ≤1 m/s。每个积分步累计任一轮垂向力 ≤1 N 的时长，出现即标记待查。该规则是独立诊断，不能据此判定实车抬轮。每个工况单次取样，配置变化与历史结果分开。

<a id="tm99-research"></a>
#### 天门山竞速研究

**断星与定位对照**　以下试验分别记录结果。本机 ROS 复验使用 full 环境、bubblewrap、g++、NumPy 和 SciPy。试验数据在非系统盘 `dist/tm99/pix/`。

| 命令 | 观测来源与验证范围 |
|---|---|
| `OPENBLAS_NUM_THREADS=1 ./AutoRacer sim pix sensors` | 天门山传感器闭环。连接 B1 后一次启动 CarMaker、当前场景测量、独立 ROS 定位与控制、评分和三维回放。重载低附着，全程下坡，避障关闭。 |
| `OPENBLAS_NUM_THREADS=1 ./AutoRacer sim pix reliability` | 残差对照。读取冻结的 TM99-Track-v1.0 和重建数据，按 30 段、935 帧的配准残差构造观测，检查偏差工况，在已连接的 B1 上执行 16 趟 CarMaker 试验。查看 `summary.json`、`bias.json` 和三维回放。 |
| `OPENBLAS_NUM_THREADS=1 ./AutoRacer sim pix localization` | 本机分段对照。用带固定扰动的已配准初值，在 6 段 184 帧上对照两种点云密度，再用合成运动与观测比较滤波器。 |
| `OPENBLAS_NUM_THREADS=1 ./AutoRacer sim pix sensor-replay` | 本机原始传感器回放。用赛方上坡建图、下坡观测检查匹配与融合，无车身闭环。另需 pyproj、PyYAML、赛方只读录包及原点文件。 |
| `OPENBLAS_NUM_THREADS=1 ./AutoRacer sim pix gnss` | 本机 GNSS 接收机仿真。固定归档车身运动，复跑规则断星、两向采集、随机压力、重复性及计时对照共 15 组。 |
| `OPENBLAS_NUM_THREADS=1 ./AutoRacer sim pix gnss-loop` | B1 隔离闭环。沿用同一接收机与 C++ 滤波器，跑以上前 12 组。启动前要求已连接 B1。 |

**天门山连续场景**　已有本机资产时，打开 `dist/tm99/pix/visual-faithful-sUAh62v1/TM99-Full/index.html`。选「CarMaker 全程」，暂停后可从该帧进入三维场景。拖动转向，W/S 前后移动，A/D 横移，Q/E 升降。「故障停车」显示 34 秒双源中断试验。「同机位对比」使用另一条固定历史轨迹，按相同机位比较场景版本。迁移时复制整个 `TM99-Full` 文件夹，仅看闭环视频可单独复制 `TM99-CarMaker-full.mp4`。

**CarMaker 车头相机旁路**　已连接 B1 且具备经校验的 Mip 场景时，运行 `OPENBLAS_NUM_THREADS=1 ./AutoRacer sim pix sensors --case pace --max-kmh 60 --mip-camera refined`。要注入双源定位故障检查停车过程，改为 `--case pace-probe-dual`。省略 `--mip-camera refined` 可运行同工况无相机对照。启动时预载场景，每 5 个车身周期按本拍位姿投影一幅 960×600 前视图。相机高度 1.5 m、下俯 6° 为仿真假设。图像和生成用的车身位姿不送入驾驶算法。会话中的 `camera.mp4`、`camera.jsonl` 和 `summary.json` 分别记录画面、逐拍时钟及统计。10 Hz 指仿真时钟，另看墙钟间隔和相机处理时间。资产版本及结果见 [当前任务](ROADMAP.md#now)。

**天门山离线虚拟相机**　从冻结道路、激光点云和上下山两路实拍中取景。仅用于研究。进入仓库后执行

```bash
V=dist/tm99/pix/visual-map-mp9VOijO
./AutoRacer sim pix camera --visual-map "$V" --station-m 5550 --baseline-m 0.12
```

- 省略 `--baseline-m` 生成单目。双目时给出以米为单位的镜头间距，上例 12 cm 为试验假设。下山轴线里程以米计，可加 `--lateral-m 0.65 --yaw-deg 12` 向左横移及偏转。此命令按水平视场 90°、512 × 288、安装高度 1.5 m、相对道路俯角 6° 取景。需要系统 NumPy、SciPy、OpenCV 和 C++17 编译器，无需 B1、相机或 ROS。
- 输出目录见 `folder`。左眼 `rgb.png` 和双目模式的 `right.png` 可供算法读取。黑色缺口无观测，`mask.png` 白色表示具有几何与实拍投影支持。`source.png` 的非零值从 1 起索引 `frame.json` 中主要取色帧，右眼另有对应掩码和来源。双目的 `measured_mm.png` 为仅靠图像和相机参数估计的 16 位光轴深度，单位毫米。零为未知。`depth_m.npy` 是仿真参考深度，单位米，仅供离线评分。单目的 `preview.png` 含 48 m 假设远景，仅供展示。任务成功只代表已生成帧。
- 仿真端可复用 `pix_camera.VisualMap(root).capture` 和 `stereo`。相机中心用地图 ENU 米坐标，旋转矩阵各列为右、下、前方向，每眼独立投影。驾驶端不读取位姿、参考深度或来源记录。当前未接入 CarMaker 驾驶闭环。
- `$V/index.html` 为单文件预览。可运行资源由 `$V/assets.sha256` 列出。页面双目对照使用 ZED X 录包的半分辨率内参和 480 × 300 输出，具体参数在 `$V/stereo-masked/setup.json`，与命令行默认取景有区别。场景静态，两趟观测与几何同源，实拍图间的错位、残影和无观测区仍需保留。

**可选外观对照**　在 `camera` 命令后加 `--appearance dist/tm99/pix/visual-splat-0imseI4P`。这项研究需要 CUDA 和 nvcc，编译使用本仓的 `pix_splat.cu`、`pix_texture.cu`。原单目和双目测距输入保持不变。以左眼中心取景，`gaussian.png` 显示固定激光中心和协方差、从实拍优化颜色和透明度的高斯渲染。`reconstructed.png` 保留已有实拍投影，只用路面纹理和高斯估计补空。对应 `evidence.png` 的 0、1、2、3 分别表示未知、原始投影、路面投影和高斯估计，0.8 的累计不透明度只代表渲染支持。高斯估计不能算直接观测。仅供观看的 `scene_preview.png` 使用多视角着色、曝光均衡及近似天空，不作为传感器输入。结果目录中的 `index.html` 和 `TM99-downhill-preview.mp4` 可分别离线打开。视频沿冻结轴线取景，不能证明驾驶性能。

**ZED X 离线旁路**　`./AutoRacer sim pix zed-shadow --svo /path/to/camera.svo2` 只在本机解码双目录像，不开设备，也不需要 B1。仅此任务需要 ZED SDK、匹配的 pyzed、GPU 及 GEN_3 跟踪资源。本机验证使用 SDK 5.1.1。每次新建 `dist/tm99/pix/zed-study-*/`，查看 `summary.json`、逐帧 SDK 记录 `zed.jsonl` 和运动区间 `motion.jsonl`。

- 加 `--roles` 会启用未做时域平滑的双目深度、独立于 VIO 的双目里程计、近场平面拟合和批量 IMU 检查，需要系统 OpenCV Python 接口。读取 `roles.jsonl` 中左相机前左上坐标系下的帧间运动和路面假设，缺测为 null。批量 IMU 的采样时间保留在 `zed.jsonl`。按 960×600、15 Hz 计算，每分钟约额外保存 0.78 GB 的左灰度图和深度图。`passed` 只检查是否取得所选观测和要求的对照，不评价精度、实时性或接管能力。无随车时空标定时不自动融合。
- 仅带 `--reference dist/tm99/pix/localization-series-bctn93v_` 可核查归档 PIX 输入。该版没有同步双目，返回 `no_stereo_in_pix`。不接受把实拍视频拼接在仿真轨迹上。
- 带 `--svo` 时可以加 `--reference 车辆录包目录`，支持已封存的 RC Episode 或 ROS 2 Humble SQLite3 录包。只解码 `/vehicle/status/velocity_status` 与 `/localization/kinematic_state`。默认报告时间范围重叠和输入摘要，保留相机坐标系，不做车身比较。
- 同次采集且已确认标定时再加 `--alignment 标定文件.json`。文件字段 `svo_sha256`、`manifest_sha256`、`device_sha256` 分别对应上述摘要的录像、reference 和 camera。另需 `same_capture=true`、`approved=true`、`evidence` 标定证据、`camera_frame="zed_left_flu"`、4×4 的 `T_base_camera`（左目 FLU 到车身，平移为米）和 `camera_time_to_ros_sec`（加在图像时戳上）。摘要绑定用于检查输入一致性，不能证明人工声明。禁止借用其他车辆的标定。
- 视觉惯性跟踪有效且置信度大于零才计算相邻帧运动。超过 1.5 个帧周期不跨帧差分，三维位移折算速度超过 120 km/h 时隔离跳变并重建基准。车端仅用当时已到达且采样时差不超过 10 ms 的观测比较。以上门槛只用于诊断。SDK 离线耗时不能代表车端延迟。退出码 0 表示本次提取或指定的比较有结果，1 表示缺少有效区间或比较条件，2 表示输入或解码失败。三种结果均无执行权。

**传感器闭环**　`sensors` 需要冻结的 TM99-Track-v1.0、`localization-series-karhzrpt/` 的保护路线及基准、下述 PP7 质量和时序输入、B1 连接及 CarMaker 许可。发起端只准备资产、发起任务、回收结果和事后评分。B1 在私有目录中完成整趟闭环，无逐帧跨机通信。程序自动核验 Plan 5 的 Pandar40P 线束。首次缺少线束时从 B1 固定版本只读取得并核对摘要，内容改变或缺少依赖时退出。仿真在新目录运行，不启动实车服务。

- **运行环境**　上传白名单内的本仓模块、场景、地图、路线、车模输入和已验证的 x86_64 SciPy 1.8.0 运行包。B1 在隔离目录编译传感器和控制库，使用指定的 ROS Humble 运行库及经摘要核验的第三方 Autoware 节点库。运行期间保持启动终端和 SSH 会话连接。CarMaker 加速上限 100 倍，实际倍率取决于每步计算耗时。
- **x86 依赖**　运行包放在发起端的 `dist/tm99/pix/`，只在 B1 会话目录解压。换机时可复制 `scipy-1.8.0-cp310-cp310-manylinux_2_17_x86_64.manylinux2014_x86_64.whl` 或在仓库目录用 `python3 -m pip download --no-cache-dir --only-binary=:all: --no-deps --platform manylinux2014_x86_64 --python-version 310 --implementation cp --abi cp310 -d dist/tm99/pix scipy==1.8.0` 获取。程序按 `pix_live.WHEEL_SHA` 验证内容。无需在 Orin 安装 x86 软件。
- **工况选择**　`sensors --case race` 为默认重载低附着、种子 452、保护路线的湿路速度表（`buffer_rain.csv`）。`raw` 仅关闭轮径校正。`fog` 使用种子 1823，增加接收机故障、与距离相关的回波丢失和虚假近距回波。`nominal` 用标称车、种子 7091。`stop` 在 52 秒时同时切断点云和卫星报文，用三维轨迹检查 320 ms 内请求、40 m 内停稳及制动锁存。停车试验不计完赛。停车工况闭环结束后，自动在 B1 对照逐帧摘要重建输入，重新启动隔离的 NDT、点云配准和控制进程，以 50 Hz 的墙钟节拍回放，并单独报告截止期和制动请求。
- **车速上限**　`OPENBLAS_NUM_THREADS=1 ./AutoRacer sim pix sensors --case pace --max-kmh 60`。同一入口改为 `10` 或 `20` 进行低速复验。本仓路线可选 10 至 60 的整数，省略时为 60。54 km/h 逐点保留原速度值，其他档按原曲率、纵横坡、路面和加减速约束重新规划，保留原平面坐标和坡度。清华适配与交叉工况固定为 60 档。车端根据预先规划的坡度将限速换算到水平面，按测量速度保留 0.35 m/s 余量。独立评分使用 CarMaker 每个解算步的车身三维速度模峰值。旧版只统计水平纵向峰值。三维回放速度栏和跟踪误差沿用水平纵向速度。
- **速度对照**　`pace`、`pace-raw`、`pace-fog`、`pace-nominal` 和 `pace-stop` 按相同规则选择上述五组。采用 `buffer.csv` 的保护路线，将横向预算从 3.95 调到 4.7 m/s²。另用 `--case pace-brake` 在 12 s 切断两源，检验早段高速制动。停车工况同时记录故障时的水平纵向速度和三维停距。同表、同车、同种子、同控制版本和同限速可隔离轮速校正效应。
- **卫星质量**　RC 的 G90 仅让 GGA 质量码 4（RTK 固定解）、5（RTK 浮点解）进入后续检查。位置必须完整，航向和 GST 误差估计的最大年龄分别为 0.3 和 0.5 秒。天门山 PIX 传感器闭环使用 `pix_gnss.STATES` 自有编号，只用新鲜固定解（内部码 0，最多 160 ms），仍须通过一致性检查。收到报文、满足质量和时效条件、被驾驶滤波器采用的次数分别见 `sensors.gnss_received`、`gnss_screened` 和 `gnss_used`。单次拒绝不直接触发停车，驾驶中距最近已采纳的观测采集时刻达到 320 ms 时锁存停车。
- **全程断星对照**　沿用上述 `sensors --case … --max-kmh 60`。以下前四组在静止时接收一次固定解作为地图初值，60 ms 起切断全部卫星报文，首次激光锁定后才允许起步。各组固定轮速比例为 1，原轮径学习需要近期采纳过固定解。保留默认 `pace` 的定位与防护逻辑作对照。
  - `pace-outage` 用 NDT、点到平面平移修正、轮速、IMU 和平面 EKF。`pace-guard` 将跳变检查的基准改为上一条实际采用的配准位置，分别核对原始与修正观测，保留 17 cm 横向门槛。
  - `pace-ndt` 每次采纳匹配时直接使用 NDT 位姿，轮速和 IMU 仍用于去畸变、调平及帧间预测。`pace-lidar` 的定位去掉这些辅助，仅按最近两条有效 NDT 位姿外推。两组都保留首次静止配准的否决检查，控制和停车保护仍用轮速与陀螺仪。
  - `pace-manual` 从第零拍起无卫星报文，沿用 `pace-guard`，由冻结地图的起点附近给一次粗略位置和航向。对应手动初始化的无卫星工况，未实现无初值全局搜索。RC 的 `ndt_only` 也允许使用 IMU 等其他传感器。两条软件链须分别验证。
- **故障矩阵**　`OPENBLAS_NUM_THREADS=1 ./AutoRacer sim pix sensors --case pace-probe-clean --max-kmh 60` 运行无注入对照。将 `clean` 换成下列后缀，仍使用同一驾驶程序。起跑后第 12 秒从测量端注入，计分到第 34 秒。故障持续至仿真结束。车端只收到注入后的测量，原读数留在评分端的 `pre_fault`。不改变物理执行器。
  - `gnss`、`lidar`、`dual` 分别停止卫星、激光和两路观测。`one-wheel` 将第一路轮速置零。`wheel-zero`、`steer-zero`、`imu-zero` 分别将四轮轮速、四轮转角、六轴 IMU 置零，仍正常发送整帧。
  - `gnss-bias` 给卫星位置东向加 1 m。`gyro-bias` 给陀螺仪 z 轴加 0.05 rad/s。`wheel-bias` 将四轮轮速同时缩小 10%。`steer-bias` 给四轮转角各加 5°。
  - 已完成的片段查 `summary.json` 的 `probe`。全程验收仍返回未完赛（退出码 1）。窗口结束后仅在控制器实际请求制动时结束仿真，额外帧数记在 `tail_ticks`。禁止将窗口结束记为驾驶停车。制动锁存与停稳按实际车身速度复核，控制器估速为零不足以认定停车。仿真提前中止须保留失败记录，不补帧计算完整成绩。
  - 片段的 `TM99-3D.html` 可跳到故障发生、首次停车请求和窗口末，按实际记录显示按钮。左上角大字为事后复核的水平车速，下面另列驾驶估速、油门和制动请求。中止回放只显示车身和控制记录能配对的帧。
- **转向与故障制动**　LQT 在估计速度 6 至 8 m/s 间逐步增加横向反馈，按规划曲率、估计速度与在线转向响应增加航向提前量。故障停车时按首次请求的估计速度、40 m 距离预算、检测与建压延迟确定附加制动，再按转弯强度留出侧向余量。制动增益来自仿真试验，未在实车标定。
- **结果判读**　查看 `summary.json` 的 `max_kmh` 和 `peak_kmh`。全程的 `driving_passed` 包含限速、完赛、定位、跟踪、边界、接触与停车等全部行驶检查。`passed` 还要求通过原竞速用时检查。低速档即使正确完赛也会因用时返回未通过，保留此条失败。停车工况单独检查故障响应、锁存、制动距离和并发回放，不参与完赛比较。
- **仿真端**　B1 用 PIX 四轮转向、轮毂动力与联合重建路面算车身运动。每个 20 ms 仿真周期，根据当次运动生成带噪的六轴 IMU、轮速、转角和模拟接收机数据。下坡 PP7 提供质量与时序。首次新鲜固定解附带模拟双天线航向与高度。静止启动时保持制动，最多等 2 秒。首次匹配须通过点云结构复核。移动中及启动后按采集时刻执行 320 ms 保护。静止启动后由陀螺传播、重力和轮速运动补偿估计倾角。
- **点云**　按 Plan 5 的安装参数和 40 × 1200 条射线，每 100 ms 扫描一次 360°。首帧静止整圈，之后按方位列插值过去 100 ms 的车身位姿。用射线与 `scene.glb` 路面三角形及静态景物的首个交点生成带相对纳秒时刻的回波。车端用历史陀螺和轮速去畸变。定位图剔除渲染点的原始索引，仍与场景同源。未标定雾、反射强度、各束实际发射次序及安装误差。原 Plan 5 原生 LidarRSI 试验独立保留。
- **驾驶端**　隔离进程只挂入定位点云、路线和控制库。Autoware NDT 按估计位置请求局部地图，使用有效扫描配准。以结构点到局部平面的距离再核对平移。轮速、转角、陀螺仪、NDT 和卫星数据在平面 EKF 融合后驱动 LQT。同一拍有两个来源时逐一检查运动一致性。仅采用不超过 160 ms 的新固定解并补偿运动。超时保护按最新采纳的采集时刻计算。Plan 5 v110 协方差修正与 v19 EKF 只做旁路对照，转发回执不能证明内部更新。
- **轮速校正**　用四轮投影速度的中位数和陀螺仪积分，对照已采纳 NDT 的位移。被拒绝的匹配不能更新点云高度和校正窗口。固定解被拒或最近 600 ms 内没有采纳的固定解时冻结学习。要求连续 2 至 8 秒且轮速积分位移至少 12 m，低速下自动延长采样。车速低于 2 m/s、偏航速率绝对值超过 0.22 rad/s 或缺少预期匹配时重置窗口。剔除偏差超过 4% 的比例，收满 3 个有效窗口后取最近至多 9 个的中位数，校正幅度上限 2%，每步向目标移动剩余差值的 1%，下一周期生效。
- **证据**　终端会打印 `localization-series-*/` 和 `combined-*/`。前者的 `plan.json`、`feedback.jsonl`、`summary.json` 可核对输入、测量与判据。`execution.json` 记录 B1 实际编译摘要、帧数、耗时和仿真倍率，`transfer.json` 记录收发包摘要，`session.txt` 对应 B1 的 `/srv/zjs-dev/runtime/autoracer-live.*/`。单独复制 `TM99-3D.html` 即可离线看全程、地图和每帧抽样的 384 个回波，可跳转至 8.23 km。后者的 `plant.txt` 和 `states.txt` 留给仿真生成与事后评分。每步等待反馈，仿真时间不能用于证明实车计算和传输时延达标。查看 `sensors.cycle_ms` 与 `sensors.match_ms` 的尾延迟，`capture_deadline` 仅检查仿真时钟下的观测年龄。并发回放的 `concurrent_replay` 从第 10 拍开始计时，在下一圈开始时只采用上一圈已完成的匹配。NDT 过晚时可以使用同一圈的点到平面配准。两者使用同一份车端估计作为初值。回放使用固定输入，不改变车身轨迹，也未测实车总线和执行延迟。

`reliability`、`gnss` 和 `gnss-loop` 仍复用归档配准残差，用于受控故障对照。`sensors` 不载入这些残差。赛方录图的 GNSS 坐标不充当仿真车辆当前位置。

**天门山 GNSS 接收机试验**　输入为上下坡 PP7 原始 DB3、`robust-20261220/` 的位姿与对齐数据，以及归档 `localization-series-karhzrpt/` 的路线、路面、车模、匹配残差与重载低附着运动。核验数据库内 PP7 消息与冻结输入摘要。输出在 `dist/tm99/pix/gnss-series-*/`。可单独复制 `report.html`，按里程查看信号质量与停车请求。程序返回 1 时，查看 `summary.json`，区分 `receiver_checks_passed` 和 `candidate_passed`。

- 接收机工况（`AutoRacerSim/platforms/carmaker/pix_gnss.py`） 按同一条下坡里程轴分别投影上、下坡的 INSPVAX、BESTPOS 和 NavSatFix 质量。按时间戳去重，保留最早到达的报文。负时间差计数并截到零。按种子循环移位实测间隔与时延序列，时延向上取整到 20 ms。时间序列与空间退化分别重放，不能用一次采集预测未来卫星可用性。
- 接收机模型（`AutoRacerSim/platforms/carmaker/pix_gnss.h`） 在当前模拟车身参考点生成 XY。用一阶高斯–马尔可夫过程模拟相关误差，推算期间从上个解算位置积分运动量。固定解误差尺度 3.2 cm、其他误差尺度、相关时间 1.6 s、恢复 1 s 和随机偏移为试验假设。未标定 Hooke 实际天线、安装偏移、卫星传播和射频链路。推算报文可能仍有坐标。两组均拒绝无解、乱序和超过 160 ms 的观测，筛选组还要求采集时为稳定固定解。质量标志模拟接收机报告，未确认实车接口能直接提供相同语义。
- 本机以相同 GNSS 和匹配输入比较两种策略。按 0.32 s 原保护时限判断停车请求，仅统计至首次停车请求或末帧的误差。后续仍生成观测以复核整段时序。固定 5 Hz、只加时延、只加间隔变化三组用于归因。保留归档点云的匹配缺口。闭环另验停稳、车身余量、跟踪与用时，沿用[仿真验收](ROADMAP.md#simulation)。

**原始录包回放细节**　下列要求适用于 `sensor-replay`。缺项时停止，不回退到历史位姿。

- 建图只取 `rebuild-20261219/uphill.f32`、`uphill-scans.npy`、`uphill-poses.npz`，避开两向联合标定。下坡按录制开始后的 195、310、420、550、940、1250 秒取 6 段，每段先给 1 秒匹配，再回放 22 秒。运动中用卫星位置和地速方向初始化，陀螺仪推到首帧。后续匹配先验只用既往匹配和运动量，独立运行 1 m、3 m 体素和近距离稀疏回波。稀疏组在 3–19 秒保留 18 m 内三分之一的预处理回波，仅模拟回波退化。
- 200 ms 离线等待窗口内只接收采集时间不晚于当前时刻的样本。50 Hz 回放采用原始陀螺仪、连续点云 ICP 速度及实际到达的卫星位置与 NDT 输出。没有独立轮速、转角或已发转向命令。里程计和定位共享扫描，双失表示断开两路位置更新，保留相对里程。原 `corrected` 和 `sensor_only` 缺指令时等价。车模参数冻结于 `localization-series-485fkbwe/models.json`。故障和窗口定义见 `simulation/carmaker/pix_sensors.py`。
- 42 个 C++ 配置覆盖 6 段 × 24 工况。与正式协方差处理、EKF 节点的 12 个参数组对比时，取相同 49 个组合。正常、两档 8 秒断星、16 秒断星和附加漂移跑全部 6 段，其余 19 个压力项按顺序轮转各取一段。先等 NDT 确认两帧初值入队，再发同一时刻的点云。检查匹配诊断与输出时间戳，保留被拒绝的帧。等每个 EKF 的输入入队回执再推进模拟时钟。每个窗口按 [A4](ARCHITECTURE.md#sensor-evaluation) 判定。不得把同一事件下多组参数或故障副本当作多次独立道路测试。
- 参照 [Lee 等的 IAC 论文式 6–7](https://arxiv.org/pdf/2207.12232)，在平面 EKF 上按马氏距离选择单源、加权、拒绝或首选位置。这里用 GNSS 与 NDT 代替双 RTK，按标量距离互补加权，独立处理 NDT 航向。未复现原队车端系统和循墙策略。去掉选择规则的平面 EKF 保留同一传播模型。另测本仓上一版、横向位置偏差修正航向、静态与瞬态侧滑、关闭转向反馈和单源跳变保护。候选在断星时把上一帧可信匹配结果按里程计传播，横向突变超过 17 cm 时拒绝该帧且不刷新超时计时。该规则无法单独识别连续缓慢错配。
- 额外的 `alignment/` 对照保留上述 54 组基线。用上坡单程点云做六自由度点到平面配准，复核每帧匹配并在注入故障前补足原始匹配空档。预热期间 NDT 无初值时，在首帧接收机观测附近搜索多个初值并检查收敛一致性。启动后独立传播，禁止后续大跳变直接重置配准。连续两次错配后需要两次连续确认才恢复。核对 BESTPOS 与位置报文的采集时刻、解类型和卫星数，剔除过期及推算解。按上坡天线偏移、历史陀螺与扫描速度补偿，前 3 秒初始化参考点差，之后限幅更新。用上坡偶数分钟估计运动方向偏差，奇数分钟检查，排除跨分钟的样本对。不套用 Hooke 的瞬态侧滑参数。运动传播结束后还原航向再转换参考点。按 `alignment-index.json` 核对每项预测的索引，在 `scores.jsonl` 分开记录初始化失败、误停、超限与故障制动。此处的配准后错配不能等同于整个地图的几何偏差，回放也未使用实车独立轮速。
- 控制输出回放使用 `hybrid` 估计和本轮运动观测。仅使用 `methods-series-vuo40vel`、`compare-series-1fkwvd_0`、`preview-series-z8m8jdtt`、`guard-series-eki4iilm` 的已冻结路线、速度表和既有学习参数。学习参数曾用历史仿真训练，本轮没重训。接触模型不同的两组在离线条件下等价。这里只检查指令范围、路线丢失和停车请求对应的制动输出。
- 每次新建 `localization-series-*/`。先读 `plan.json`、`schedule.json`、`inputs.json`，再看 `isolation.json`、`repeat_matching.json`、`summary.json`、逐项 `scores.jsonl` 和 `commands/summary.json`。可单独复制 `report.html`。隔离抽检会改变工作目录以外的评分数据，复跑首段三种点云、三组 C++ 定位与控制输入和一组 ROS 输入，逐帧核对输出。这里检查离线可重复性，真实调度延迟须另测。天线偏移试验保存在 `mount/`，只按上坡固定解的偶数分钟估计偏移、奇数分钟检查残差，不改主对照。同一 PP7 的 INSPVAX 仅用于事后检查一致性。195 秒窗口末尾有 4 次 `fix` 对应零跟踪卫星下的推算位置，不能算作独立卫星观测。其位置和卫星天线可能不在同一参考点。缺少独立真值、等价底盘与车辆响应，程序不会给出上车通过标记。

**CarMaker 闭环研究**　以下试验按相同仿真条件比较，保留各自的车身反馈和观测假设。

**冻结赛道的配对试验**　`performance` 在 `dist/tm99/pix/` 下核验 `tm99-track-v1.0/SHA256SUMS`，从只读仿真记录辨识两种响应。还要读取原始下坡 DB3 和 `robust-20261220/{downhill-poses,alignment}.npz`。后两个文件分别是校正后的 INS 变换和两向对齐结果，按摘要绑定。依赖本机 g++、NumPy 和 SciPy。中间数据缺失或摘要不符时停止，不重新建图。系统盘不用于存放试验结果。

| 方向与参考 | 本仓复现与改动 | 适用范围 |
|---|---|---|
| [PIX 底盘手册](https://pixmoving-moveit.github.io/pixkit-documentation-en/pix-chassis-user-manual/specs/)与[转向系统辨识](https://arxiv.org/abs/2105.04529) | 在标称和组合车模上分别取一趟已冻结的仿真记录，用前 60% 的转弯数据拟合逆横摆响应和侧滑，后 40% 验证，切分处两侧各隔离 0.5 秒。另改弹簧、压缩与回弹阻尼和轮胎垂向刚度做灵敏度试验 | 只有车辆几何和部分执行器规格来自手册。两组轮胎与悬架参数均为假设，未获得本车扫频、轮胎力台架或悬架行程曲线 |
| [TUM 全局赛车线](https://github.com/TUMFTM/global_racetrajectory_optimization)与[三维赛道论文式 9](https://arxiv.org/pdf/2304.10954) | 在原边界与估计路界的交集内，从冻结线起最多三次重新线性化最小曲率目标，再按横坡、纵坡和垂向曲率修正纵横向联合加速度限值，前后向传递速度 | 开放下坡，首尾固定，规划上限仍为 15 m/s。合力包络指数 1.7，常规与低附着横向预算分别为 4.70 和 3.95 m/s²。未复刻原论文在线非线性求解器 |
| [经验转向前馈](https://arxiv.org/pdf/2605.21111) | 离线比较几何、线性和式 5 多项式，以四轮等效转向量作目标。闭环使用本仓逆横摆模型与 LQT，依据上一拍指令、车速和横摆反馈在线加权两组响应，记录权重 | 经验多项式只做离线比较。控制器看不到当前车模标签、仿真位置真值和故障时刻 |
| [Indy Autonomous Challenge 定位更新选择](https://arxiv.org/pdf/2207.12232) | 复现马氏距离对观测一致性的评价。另加权重上下界、慢变相对偏差估计及按采样间隔限制位置修正，保留跳变拒绝和 0.32 秒超时制动 | 仿真观测由配准残差和人为扰动生成。两组共用补充观测，原始冻结观测保留。时钟偏移由扫描周期推断，不能替代独立时间基准 |

每次在 `performance-series-*/` 下先写 `plan.json`。9 组配对覆盖常规、组合、漂移与跳变、延迟、稀疏与低附着、卫星中断、两种垂向刚度和第二组初始误差。另跑候选常规复验和两次故障停车。两版都要求 40 cm 模型边距、零失载、峰速不超过 15.5 m/s、航向误差不超过 8°、稳态速度误差不超过 1 m/s。完整行程另要求横向误差 P95 不超过 28 cm、峰值不超过 50 cm、转向与制动饱和占比各不超过 0.1%。候选每组全程至少快 1%，门间时间也要减少，横偏 P95 增量最多 4 cm，留出扫描复核余量至少 20 cm。负例单列，要求在 40 m 内停稳。阈值用于本次研发筛选，尚未完成 M5 所需的端到端时延和实车模型标定。

查看 `summary.json` 的整组判定及未完成项、`clock-audit.json` 的补充观测依据和 `edge-holdout.json` 的路肩复核。复制 `report.html` 或 `TM99-3D.html` 即可独立查看。复核时在本仓用 `simulation.carmaker.pix_performance.review` 读取可写的试验目录，重新生成输入并按原始遥测评分。评分会更新该次试验的派生指标，保留冻结目录和原始遥测。

`./AutoRacer sim pix methods` 在同一仿真车、原下坡、局部避障关闭的前提下，运行 8 个配置各 2 趟。`./AutoRacer sim pix holdout` 用 1 趟基准复现学习输入，再用冻结的 4 个配置各跑 3 种新工况。额外需要 `TM99-b450b1ad5fd98106/` 下原始下坡 rd5，摘要见 车模定义（`AutoRacerSim/platforms/carmaker/pix_vehicle.py`）。沿用本节 B1 隔离和授权范围。两组均为独立的研究试验。测试方法没有直接接入实车、ROS 或 Plan 5。

| 公开资料 | 在本仓复验的部分 | 缺失输入及差异 |
|---|---|---|
| 清华 THICV [误差限速逻辑](https://github.com/KomasaQi/HitchOpen-THICV-Stack/blob/171a94b9545fe743d543bf64f5c406eae9ec86a6/src/control/race_tracker/src/controller_manager.cpp#L268-L280)及 [PIX2 配置](https://github.com/KomasaQi/HitchOpen-THICV-Stack/blob/171a94b9545fe743d543bf64f5c406eae9ec86a6/src/control/race_tracker/launch/simple_controller_pix2.launch) | `thu` 与 `follow` 共用纯追踪和速度表。按超出 0.6 m、0.30 rad 的比例下调限速，限速下界 10 km/h，保留原路线更低的目标速度与终点停车 | 移植误差反馈规则。这里的车速上限及控制周期、车辆模型、参考线均按本仓试验。公开路线与速度交叉对照另见 `compare` |
| 湖南大学 [HIVE 复盘](https://xyh.univs.cn/a/xyh_xyh_hndxxywltxz/260129/2032438.shtml?source=xyh)、[点云疏密与配准](https://hive-lab.hnu.edu.cn/info/1110/2327.htm)、[可观测性](https://hive-lab.hnu.edu.cn/info/1110/2076.htm)，吉林大学[智翼决赛回顾](https://auto.jlu.edu.cn/info/1113/8317.htm) | 低附着与位姿偏差闭环，另用固定轨迹对照初值、等权点线 ICP、加入运动先验、再加距离与残差权重 | 未获得可验证的两队决赛车端实现。以实际轨迹模拟观测退化，未复现雨雾散射、雷达 SLAM 或 GNSS 融合 |
| A2RL [TUM 论文 §2.1.4](https://arxiv.org/html/2602.08571v1)、[全局优化工具](https://github.com/TUMFTM/global_racetrajectory_optimization)、[速度规划](https://github.com/TUMFTM/trajectory_planning_helpers/blob/master/trajectory_planning_helpers/calc_vel_profile.py) | 限制横移的最小曲率二次规划、纵横向联合约束、考虑下坡的双向速度传递。用 `no_line` 去掉横向优化作对照 | 移植开源工具的规划思路，曲率只做一次线性化。未取得实测轮胎包络、分区附着图，也没有复刻车队的非线性最短时间求解器 |
| Formula Student [AMZ](https://arxiv.org/pdf/1905.05150) 的纯追踪、[KA-RaceIng](https://arxiv.org/pdf/2210.10933) 的时变预测控制、[印第安纳大学 LPV-MPC](https://arxiv.org/html/2603.13732v1) | `follow` 作为几何对照。`predict` 用速度调度的侧滑近似、横摆一阶响应和航向误差，50 Hz 反向递推求滚动时域线性二次跟踪控制 | 使用简化模型，只有最终指令限幅。没有实现论文完整状态估计、约束 MPC 或四轮力分配 |
| F1TENTH [ForzaETH MAP](https://arxiv.org/html/2403.11784v1) | `map` 把几何引导需要的向心加速度和速度送入双线性转向查表 | 20 格转向修正表由本车仿真稳态片段拟合，无实测稳态扫角 |
| Stanford [Kapania 与 Gerdes](https://arxiv.org/pdf/1902.00611) | `learn` 在预测控制上叠加一次沿里程低通滤波的比例微分迭代学习，修正曲率不超过 0.009 /m | 仅适用于同一条参考线。没有用留出车拟合或把该方法当成跨赛道模型 |

训练只取第一趟 `nominal/predict`，允许诊断轮载异常，必须全程停稳。重算检查训练文件摘要、五列参考中前四列与对照相同、第五列可由该趟重建、转向查表值及实际编译开关。坡度和限制取自 规划模块（`AutoRacerSim/platforms/carmaker/pix_course.py`）。控制器（`AutoRacerSim/platforms/carmaker/pix_driver.cpp`）使用仿真位姿、车速、横摆角速度。留出 C 额外施加连续正弦横偏及航向偏差，评分仍读原始状态。

`interp`、`interp_learn` 分别对应 `predict`、`learn`，唯一区别是接触面。原生模式使用 CarMaker 的轮胎接触计算。连续横断面模式读取经校验的同一份 rd5，在 42,663 个原始三维顶点处按半轴距尺度估计切线，以横断面插值计算接触点高度与法向，未更改宽度、车身、摩擦系数或轮载判据。它改变了车轮下方的局部路形，只作模型敏感性试验。四轮调用次数、高差与异常瞬间记录在各趟 `errors.txt`。原生模式每毫秒接触点高度变化超过 3 mm 才记峰值，轮载仍每毫秒检查。

报告用整段仿真时间（含起步和停车等待）及共同计时门间时间分别对照 970.838 s。两者都过线且原生筛查全部通过才计入 `native_goal`。全程及门间时间不能折算为正式比赛成绩。定位对照（`AutoRacerSim/platforms/carmaker/pix_registration.py`）每秒独立抽一帧，用三维边界生成带噪观测，稀疏组取 12 m 内约 30% 的点，约 12% 叠加离群噪声。三种配准都拒绝平面距离超过 0.85 m 的对应点。报告横向、纵向和航向误差，未接入驾驶闭环。

#### Plan 5 全链

**启动前核对版本**　Plan 5 桥接使用理想车身速度、横摆角速度与转角。仅在本机打包摘要与指定部署版本一致且远端核验通过后启动。历史结果按其原版本查看。

**查看本机结果**　先用 `./AutoRacer sim report` 或选「CarMaker · 天门山 → 本机诊断报告」。无需 SSH、车辆或网页。只计当前部署已经取回的报告，逐项列出全程成绩、实测值、阈值与最小余量位置。`headroom` 为负表示未达到判据。短测和不完整任务不计算全程通过数。命令成功说明报告可读取，验收结论见 `outcome`，稳健性仍须按[配对试验](ROADMAP.md#simulation)验证。

**本机连接与操作**　在本机终端执行 `./AutoRacer connect 用户名@服务器地址 --port 50065`，将目标换为获准的 B1-4090 登录地址。由 OpenSSH 交互认证，已有连接直接复用。专用连接空闲 8 小时后退出。页面不接收登录信息、任意命令、路径或设备地址。连接过期时重新连接并同步，勿重复提交。只运行已核对的 B1-4090 Plan 5 诊断环境。

在终端「CarMaker · 天门山」选定位、性能配置和范围，核对后输入 `SIM`。可选融合或 NDT 对照、60 仿真秒短测或全程。场景固定为 TM99 下坡。`hooke2-pandar40` 标识传感器布置。已核对的 B1 全程使用前驱乘用车示例，尚未验证 PIX 底盘动力学，见[车辆模型核查](ROADMAP.md#tm99-vehicle)。场景加载实测约 3 分钟，以 CarMaker 的位置采样开始显示行驶进度。路线图根据报告里程标示进度，并非三维画面。原路线参数为 100 m/s，实际目标由路线决定。命令行的 `course`、`cap15`、`cap10` 使用 4.0 m/s² 上限，`gentle10` 和 `gentle9_4` 使用 1.5 m/s²，上限分别为 10 和 9.4 m/s。启动时同时校验这两个参数的回读。规划限速无法保证峰值不超限。低速全程可能触及原工程时长限制。

「停止本次」只请求终止对应编号的仿真进程组。远端一次只运行一个任务，35 分钟超时。断开页面后远端继续，监控重新连接时按编号核对。运行状态、短测采样、原工程全程判据和实车批准独立。替代车身网格可能改变激光遮挡。两种定位都使用原工程自动初始化，NDT 对照停用 GNSS 平面观测。

同一后端支持 `./AutoRacer sim status` 查询最近任务，`sim start fusion --profile cap10 --scope smoke` 新建短测，`sim stop 任务编号` 停止，`sim fetch 任务编号` 取回指定结果。命令 `./AutoRacer run --config missions/tm99.json --ticket 任务编号` 允许自定 32 位小写十六进制编号。同编号只复用原部署与原配置的同一次尝试。断线先按原编号取回，禁止直接换号重发。状态查询和取回会校验并导入终态报告。任务保存在服务器运行目录的 `managed/<任务编号>/`，本机脱敏快照和任务记录在 `dist/tm99/`、`dist/tm99/attempts/`。报告按任务、配置、原始摘要和会话核对，短测与不同限速的结果不配对。非托管的历史会话单独保存，不覆盖托管快照。

**构建部署内容**　在 AutoRacerSim 执行 `./AutoRacerSim carmaker verify`，在临时目录复建并比对。输出摘要应与 [适配器](autoracer/plan5.py) 中的 `BUNDLE` 一致。服务器在 `/srv/zjs-dev/runtime/autoracer-20261216/` 下按 `release-<摘要前16位>` 保存独立部署。启动前本机重建并核对版本，远端核验部署内容。源码变化后不会自动沿用旧包。本轮精简改动了 Hooke2 编译输入。旧部署的二进制复用检查会拒绝该版本。须先在目标环境重建或重新核验二进制依赖，获准后在空闲时执行 `./AutoRacer sim stage --expect 完整部署包摘要`。仅适用预先核实的 B1 环境，检查源版本、允许变化的文件、运行资产及锁，新目录校验后原子就位。保留旧版本，SDK、场景、许可不进入源码包。容器内 `/opt/ipg/.../autoracer_hooke` 是 CarMaker 约定的挂载名称，内容来自独立部署。运行身份由 `source.sha256` 确认，不在服务器维护 Git 分支。

<a id="build"></a>
### 本机构建

在干净终端进入本仓，先准备 ROS 2 Humble 和系统依赖。日常使用仍从 `./AutoRacer` 选任务。以下命令仅供安装与开发，不会启动设备。

| 环境 | 核验已有依赖 | 构建依赖和产品 | 产品安装位置 |
|---|---|---|---|
| RC | `bash scripts/import_dependencies.sh --verify-only-rc` | `bash scripts/build.sh --rc` | `.workspace/rc/product/install/` |
| 全量（含 Hooke2） | `bash scripts/import_dependencies.sh --verify-only` | `bash scripts/build.sh` | `.workspace/full/product/install/` |

[依赖清单](dependencies/vendor-common.tsv)固定两组中可以共享的 76 个包，源码和构建结果只在 `.workspace/common/` 保留一份。RC 的 16 个专用包和全量的 23 个专用包分别位于 `.workspace/rc/`、`.workspace/full/`。每层的源码、构建、安装与日志分目录存放。`.workspace/` 不进入源码交付包。

全量构建包含两种底盘的产品代码，传感器依赖按 Hooke2 配置。RC 实车和建图使用 RC 环境，所需的 C32 雷达驱动仅在这里安装。两套环境禁止互相补包。

首次导入时将 `AUTORACER_DEPENDENCY_SOURCE` 指向含 `src/` 的匹配第三方源包。对尚未导入的环境执行 `bash scripts/import_dependencies.sh --refresh-rc` 或 `bash scripts/import_dependencies.sh --refresh`。导入器先应用各自补丁，再核对共享源码和依赖关系。不要从其他产品工作树补齐路径。

开发调试需要手动载入 ROS 时，RC 在新终端执行 `source scripts/ros_env.sh`。全量在另一个新终端先执行 `export AUTORACER_PROFILE=full`，再执行同一条载入命令。脚本会拒绝缺包、错误的产品路径和跨环境混用。

本机 Ubuntu 22.04 arm64 的可选补包方式是在准备好全量第三方源码后，运行 `bash scripts/prepare_full_deps.sh <can_msgs.deb> <libpng++.deb>`。脚本按 [固定摘要](scripts/prepare_full_deps.sh) 校验 Humble 的 `ros-humble-can-msgs` 版本 `2.0.0-4jammy.20261106.134401` 和 `libpng++-dev` 版本 `0.2.10-1`，仅解包到全量目录下的 `ros-deps/`。本机已把两个安装包缓存至 `.workspace/full/packages/`，不随源码分发。脚本不覆盖已有目录，不修改系统环境。其他平台使用各自的 ROS 与系统依赖。

**隔离复验**　在有 Bubblewrap 的 Linux 上执行 `bash tests/verify_isolation.sh`。RC 构建后再加 `--rc`，全量构建后加 `--full`。脚本隔离网络与设备，屏蔽用户目录和挂载点，只读挂入 AutoRacer。后两项需要 ROS 2、pytest、地图和会话资产，检查安装前缀、消息解码、运行参数与启动图。全量另验 Hooke2 消息往返、动态库和启动描述。两套安装均在独立命名空间启动真实的定位、规划、避障、控制和门控软件节点。使用合成观测、模拟 NDT 对齐与模拟车辆反馈，不连接传感器、车辆或外部网络。

**版本追溯**　自动驾驶、建图、动力学和 GNSS–NDT 记录共用 [源码清单](autoracer/source.py)。保留本仓真实 Git 信息。没有提交时记录空 HEAD、`no_commit` 和 `manifests/product_sources.json` 的 SHA-256。审计时缺失或变化的清单会被拒绝。未提交工作树不具有发布资格。版本记录不能代替车辆、场地和采集授权。

<a id="scope"></a>
## 三类用户与交付边界

| 用户 | 希望完成的事 | 判断是否成功 |
|---|---|---|
| 现场操作者 | 选择具体车辆、场地路线和已批准的运行方案 | 开始前能看到生效条件，不兼容时知道哪项不满足，结束后能找到结果与故障原因 |
| 集成工程师 | 接入另一台同类车辆、更换传感器或升级算法 | 能指出受影响的接口、重新验证的范围和可恢复版本，已有平台仍通过相应回归 |
| 研究员 | 在统一输入、时间和评价口径下比较策略 | 能复现实验，能识别不可比数据，移除研究模块后原驾驶环境仍能工作 |

**RC 产品**　封闭场地、已知 PCD 地图和固定 CSV 路线。正式入口在本仓，受 [运行边界](ARCHITECTURE.md#runtime) 约束。定位和可选局部避障的可用性取决于具体配置、实测证据与批准范围。

**首个可用版本 v0.1**　[M1–M3](ROADMAP.md#milestones) 做离线组合校验和历史记录只读分析。合成样例验证接口，真实记录验证来源、时间回放、评价和策略替换。缺流、未完成或输入不一致时说明限制。底盘与策略的现场选择、CarMaker 闭环和实车放行留到后续阶段。

**长期目标**　底盘、地图、策略、环境和性能可独立替换。每种组合按证据开放能力，仿真通过不会自动开放实车。第一批接入目标是 RC 和 Hooke2，后续底盘走同一套接入检查。

<a id="journeys"></a>
## 从选择到复验

| 使用者与操作 | 平台应给出的结果 | 能力编号 |
|---|---|---|
| 集成工程师把同一路线从 RC 切换到 Hooke2，再换一张地图 | 列出需重验的外廓、转向、标定和路线绑定。保留原组合和历史结果 | C01、C02 |
| 操作者在室内选手动初始化，在室外选 GNSS 初始化或融合，按需更换策略和性能配置 | 预览配置 ID、约束、所需输入、启用模块、唯一有效轨迹来源和不兼容原因。缺前提时保留原选择供修订 | C03–C06 |
| 调参工程师比较两组性能预设 | 同一车辆、路面和场景下对照跟踪误差、耗时、违规与失败。候选只进入评审 | C06 |
| 验证工程师复现一次故障，再用天门山仿真验证修改 | 分开查看历史行为、闭环新结果和真实车辆证据，可追溯每次尝试 | C07、C09 |
| 研究员接入一种新模型，在界面比较两次实验 | 看到缺失输入、可比较窗口、差异来源和运行成本。模型移除后传统功能仍可运行 | C08、C10 |
| 维护者让 AI 接手一个版本，再检查是否可以发布 | 能恢复到未完成的任务，识别过期证据，独立复验和回退 | C11、C12 |

**范围外**　训练或交付 E2E、VLA、世界模型，开放道路决策、多路线调度、通用插件市场和分布式训练。模型接入以验证接口与隔离为目标。M0 只交付设计，不批准运行图变更、设备访问或实车动作。

<a id="goals"></a>
## 判断新需求的四个问题

1. 哪位用户要完成什么可演示的操作？失败时他能看到什么？
2. 新需求需要哪些真实输入和执行权限？能否先用只读记录证明价值？
3. 哪个已有合同可以复用？若必须改变公共接口，哪些旧消费者和数据会受影响？
4. 用哪一组固定输入，在什么验证层次，按什么标准接受或拒绝变更？

回答不完整的想法留在候选清单。若必须为一种研究修改所有策略、重采仍然有效的数据或让现场安装训练框架，先复查架构边界。

对竞速改动，先指出受影响的赛段或故障、预期改善的指标和能推翻判断的对照试验。例如，空路弯道中没有跟踪目标，换滤波器也没有改变规划结果，就转查入弯速度、转向时的制动能力和已观测路面范围。

<a id="baseline"></a>
## 代码与运行入口

操作统一从 [AutoRacer](AutoRacer) 进入。RC 经 [任务编排](ARCHITECTURE.md#orchestration) 进入现场适配，内部组件在 [scripts/lib/rc/](scripts/lib/rc/)。[地图目录](autoracer/routes.py)初筛路线和几何。预览与启动前复核共用[生成器](scripts/lib/rc/prepare.py)和[资产校验器](scripts/lib/rc/assets.py)。Hooke2 反馈检查由终端调用[内部适配脚本](scripts/verify_sensing_feedback.sh)。本节用于定位代码，硬件操作需另行确认。

| 内容 | 本仓位置与来源 |
|---|---|
| 核心和平台 | [导入时的 SHA-256](migration.sha256) · [车辆参数](autoracer/vehicles.py) · [历史核查](autoracer/integration.py) · `src/core/`、`src/platform/`。来自含本地修改的工作树，保留原始版本差异 |
| 车辆与算法 | [统一终端](autoracer/console.py) · [RC 适配](scripts/lib/rc/) · [Hooke2](src/platform/hooke2/) · [核心](src/core/) |
| 生产配置与资产 | `courses/`、`maps/`、`src/platform/rc/autoracer_rc_bringup/config/rc/`。地图、录制数据、凭据和构建产物独立管理，禁止跟随数据中的外部路径 |
| 仿真 | 部署打包（`AutoRacerSim/scripts/pack_plan5.py`） · 工程（`AutoRacerSim/platforms/carmaker/plan5/project/`） · 启动适配（`AutoRacerSim/platforms/carmaker/plan5/host/`）。ROS 2、CarMaker、原生许可、平台二进制和大型场景资源由目标环境提供 |
| 数据与工具 | `data/episodes/`、`data/mapping/`、`tools/dynamics/`、`tools/mapping/`。支持历史回放的数据副本不含原始控制台日志 |


## 设计依据与取舍

- 借鉴 [Autoware 的启动配置](https://github.com/autowarefoundation/autoware_launch/blob/main/autoware_launch/launch/autoware.launch.xml) 区分车型、传感器组合和单车身份，保留现有 PCD 与 CSV。
- 借鉴 [openpilot 的进程回放](https://github.com/commaai/openpilot/blob/master/openpilot/selfdrive/test/process_replay/README.md) 比较固定输入下的输出差异，另用闭环验证车辆响应。
- 借鉴 [Nav2 的可替换算法接口](https://docs.nav2.org/rolling/configuration_and_development/first_time_robot_setup_guide/navigation_plugins/setup_navigation_plugins/) 与 [NAVSIM 的研究接口](https://github.com/autonomousvision/navsim/blob/main/docs/agents.md)，先验证独立替换，再评估是否需要通用插件框架。
- 采用 [OpenAI 的短入口与按需检索实践](https://openai.com/index/harness-engineering/)。文档保存目的、边界与取舍，字段由实际合同维护，结果由实验记录证明。
