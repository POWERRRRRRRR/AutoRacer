# AutoRacer 产品定义与系统工程设计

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
| 天门山 | `./AutoRacer run tm99 --dry-run` 核对[短测](missions/tm99.json)本机部署包。首页 `S` 进入仿真管理。去掉 `--dry-run`会尝试启动远端仿真，须先核对[部署条件](#carmaker) |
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
### 4090 上的天门山仿真

**查看本机结果**　先用 `./AutoRacer sim report` 或选「CarMaker · 天门山 → 本机诊断报告」。无需 SSH、车辆或网页。只计当前部署已经取回的报告，逐项列出全程成绩、实测值、阈值与最小余量位置。`headroom` 为负表示未达到判据。短测和不完整任务不计算全程通过数。命令成功说明报告可读取，验收结论见 `outcome`，稳健性仍须按[配对试验](ROADMAP.md#simulation)验证。

**本机连接与操作**　在本机终端执行 `./AutoRacer connect 用户名@服务器地址 --port 50065`，将目标换为获准的 B1-4090 登录地址。由 OpenSSH 交互认证，已有连接直接复用。专用连接空闲 8 小时后退出。页面不接收登录信息、任意命令、路径或设备地址。连接过期时重新连接并同步，勿重复提交。只运行已核对的 B1-4090 Plan 5 诊断环境。

在终端「CarMaker · 天门山」选定位、性能配置和范围，核对后输入 `SIM`。可选融合或 NDT 对照、60 仿真秒短测或全程。车辆与地图固定为 Hooke2 Pandar40 和 TM99 下坡。场景加载实测约 3 分钟，以 CarMaker 的位置采样开始显示行驶进度。路线图根据报告里程标示进度，并非三维画面。原路线参数为 100 m/s，实际目标由路线决定。命令行的 `course`、`cap15`、`cap10` 使用 4.0 m/s² 上限，`gentle10` 和 `gentle9_4` 使用 1.5 m/s²，上限分别为 10 和 9.4 m/s。启动时同时校验这两个参数的回读。规划限速无法保证峰值不超限。低速全程可能触及原工程时长限制。

「停止本次」只请求终止对应编号的仿真进程组。远端一次只运行一个任务，35 分钟超时。断开页面后远端继续，监控重新连接时按编号核对。运行状态、短测采样、原工程全程判据和实车批准独立。替代车身网格可能改变激光遮挡。两种定位都使用原工程自动初始化，NDT 对照停用 GNSS 平面观测。

同一后端支持 `./AutoRacer sim status` 查询最近任务，`sim start fusion --profile cap10 --scope smoke` 新建短测，`sim stop 任务编号` 停止，`sim fetch 任务编号` 取回指定结果。命令 `./AutoRacer run --config missions/tm99.json --ticket 任务编号` 允许自定 32 位小写十六进制编号。同编号只复用原部署与原配置的同一次尝试。断线先按原编号取回，禁止直接换号重发。状态查询和取回会校验并导入终态报告。任务保存在服务器运行目录的 `managed/<任务编号>/`，本机脱敏快照和任务记录在 `dist/tm99/`、`dist/tm99/attempts/`。报告按任务、配置、原始摘要和会话核对，短测与不同限速的结果不配对。非托管的历史会话单独保存，不覆盖托管快照。

**构建部署内容**　在本仓执行 `python3 -B -S scripts/pack_plan5.py /tmp/autoracer-plan5-new`，目标必须不存在。输出摘要应与 [适配器](autoracer/plan5.py) 中的 `BUNDLE` 一致。服务器在 `/srv/zjs-dev/runtime/autoracer-20261216/` 下按 `release-<摘要前16位>` 保存独立部署。启动前本机重建并核对版本，远端核验部署内容。源码变化后不会自动沿用旧包。本轮精简改动了 Hooke2 编译输入。旧部署的二进制复用检查会拒绝该版本。须先在目标环境重建或重新核验二进制依赖，获准后在空闲时执行 `./AutoRacer sim stage --expect 完整部署包摘要`。仅适用预先核实的 B1 环境，检查源版本、允许变化的文件、运行资产及锁，新目录校验后原子就位。保留旧版本，SDK、场景、许可不进入源码包。容器内 `/opt/ipg/.../autoracer_hooke` 是 CarMaker 约定的挂载名称，内容来自独立部署。运行身份由 `source.sha256` 确认，不在服务器维护 Git 分支。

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

<a id="baseline"></a>
## 代码与运行入口

操作统一从 [AutoRacer](AutoRacer) 进入。RC 经 [任务编排](ARCHITECTURE.md#orchestration) 进入现场适配，内部组件在 [scripts/lib/rc/](scripts/lib/rc/)。[地图目录](autoracer/routes.py)初筛路线和几何。预览与启动前复核共用[生成器](scripts/lib/rc/prepare.py)和[资产校验器](scripts/lib/rc/assets.py)。Hooke2 反馈检查由终端调用[内部适配脚本](scripts/verify_sensing_feedback.sh)。本节用于定位代码，硬件操作需另行确认。

| 内容 | 本仓位置与来源 |
|---|---|
| 核心和平台 | [导入时的 SHA-256](migration.sha256) · [车辆参数](autoracer/vehicles.py) · [历史核查](autoracer/integration.py) · `src/core/`、`src/platform/`。来自含本地修改的工作树，保留原始版本差异 |
| 车辆与算法 | [统一终端](autoracer/console.py) · [RC 适配](scripts/lib/rc/) · [Hooke2](src/platform/hooke2/) · [核心](src/core/) |
| 生产配置与资产 | `courses/`、`maps/`、`src/platform/rc/autoracer_rc_bringup/config/rc/`。地图、录制数据、凭据和构建产物独立管理，禁止跟随数据中的外部路径 |
| 仿真 | [部署打包](scripts/pack_plan5.py) · [工程](simulation/plan5/project/) · [启动适配](simulation/plan5/host/)。ROS 2、CarMaker、原生许可、平台二进制和大型场景资源由目标环境提供 |
| 数据与工具 | `data/episodes/`、`data/mapping/`、`tools/dynamics/`、`tools/mapping/`。支持历史回放的数据副本不含原始控制台日志 |


## 设计依据与取舍

- 借鉴 [Autoware 的启动配置](https://github.com/autowarefoundation/autoware_launch/blob/main/autoware_launch/launch/autoware.launch.xml) 区分车型、传感器组合和单车身份，保留现有 PCD 与 CSV。
- 借鉴 [openpilot 的进程回放](https://github.com/commaai/openpilot/blob/master/openpilot/selfdrive/test/process_replay/README.md) 比较固定输入下的输出差异，另用闭环验证车辆响应。
- 借鉴 [Nav2 的可替换算法接口](https://docs.nav2.org/rolling/configuration_and_development/first_time_robot_setup_guide/navigation_plugins/setup_navigation_plugins/) 与 [NAVSIM 的研究接口](https://github.com/autonomousvision/navsim/blob/main/docs/agents.md)，先验证独立替换，再评估是否需要通用插件框架。
- 采用 [OpenAI 的短入口与按需检索实践](https://openai.com/index/harness-engineering/)。文档保存目的、边界与取舍，字段由实际合同维护，结果由实验记录证明。
