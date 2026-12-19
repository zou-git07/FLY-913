# NAO V6 悬空采集与离线验收

截至 2026-12-16，本地已编译机器人 Develop 版本，并通过 NaoRL 与 Default 线程图检查。早期版本只部署了真机被动记录。当前工作区另有待部署的真机单关节控制入口。其编译、部署和现场状态分别记录。整机 30 ms 延迟压力测试未通过。

## 工程检查与接入

| 检查位置 | 实际行为 |
|---|---|
| `Config/Scenarios/NaoRL/threads.cfg` | Motion 优先级 20，执行单元为 `Motion`。`MotionEngine` 提供唯一的最终 `JointRequest`。`NaoProvider` 提供 `FrameInfo`、关节、IMU、FSR 和系统反馈。 |
| `Src/Threads/Motion.cpp`、`Src/Libs/Framework/ModuleContainer.cpp` | 上一轮 `afterFrame` 等待 LoLA 数据。下一轮运行模块，`afterModules` 调用 `NaoProvider::finishFrame`，随后执行 Logger。名义周期 12 ms，真机节拍由 LoLA 收包驱动。 |
| `Src/Modules/MotionControl/MotionEngine/MotionEngine.cpp` | 正常 motion phase 负责原有步态、插值和动作。扫频在模拟器中显式开始后，stand phase 的正常关节计算让出整个请求。共用 ignore/off 处理、角度裁剪、受损关节刚度和零刚度处理。跌倒、身体断连和停机分支优先。 |
| `Src/Modules/Infrastructure/RobotProvider/NaoProvider.cpp` | 启用刚度时，LoLA Position 为最终请求加 `JointCalibration.offsets`，Stiffness 为百分比乘 0.01。关闭刚度时，Position 回填本轮编码器角度。记录实际封包值，标记整包 send 是否成功，仍由现有 socket 收发。 |
| `JointSensorData` 与 `JointAnglesProvider` | 前者保留 LoLA 原始角度，后者减去关节标定偏置。无可用的 `JointSensorData.velocity`。真实 HipYawPitch 只发送左侧槽位，右反馈是左槽位的镜像字段。 |
| `RawInertialSensorData`、`InertialSensorData`、`InertialData` | Raw 的加速度已按 B-Human 约定反号。处理后的 IMU 有样本更新标志。姿态来自估计。足底分别保存 `FsrSensorData`、`GroundContactState` 与带可信标志的 `FootSupport`。 |
| `MotionRobotHealth`、`RobotHealth` | Motion 有执行速率、掉帧计数和掉帧状态。Cognition 的综合健康保留在原始日志。 |
| `FallEngine`、`FreezeEngine`、`WalkingEngine` | 普通控制链可能进入防跌、断连处理、起身或 Energy Saving。Energy Saving 在正常步态/站立关节计算中应用。真机悬空时的保护交互和安全停止流程仍需结合夹具验证。 |

当前运行时配置为 NaoRL 专用 Logger 的异步文件写入。环境变量 `BH_NAORL_PACE_LOG=1` 让 NaoRL 的已有 Logger 在 INITIAL 期间也开始被动记录。原本的其余场景保留原启停条件。复用队列满时的 Logger 告警，转换工具通过硬件收包序号计算日志间隙。B-Human 当前未提供逐运行的精确 Logger 队列溢出计数，报告将它留空。正式开始采集前仍需核对磁盘空间、开关日志及真实周期。

## 仿真控制入口

`Src/Tools/Motion/PaceSweep.h` 定义线性 Chirp、五次平滑包络和每个关节的中心、幅值、相位、方向。相位对瞬时频率积分。两端各 1 s 同时使包络的一阶、二阶导数归零。生成器和仿真 Motion 共用这个实现。当前相位按左右同名 pitch 轴做同向候选，roll 候选符号相反。姿态对称性和反作用力抵消尚未验证。

使用以 NaoRL 场景启动的模拟 NAO。让机器人进入较稳定的 stand phase 后，在 Motion 调试控制台发送 `for Motion dr module:MotionEngine:paceStart on`。默认同时激励 11 个独立执行器，调试数据项 `module:MotionEngine:paceJoint` 为 -1 或下表从 0 开始的索引，`module:MotionEngine:paceEndHz` 默认为 2。需要停止时发送 `for Motion dr module:MotionEngine:paceAbort on`。模拟器中的操作员中止保持前一目标，安全 phase 接管时立即退出扫频。当前每次启动仅允许一组，重新加载机器人开始下一组。

状态依次为 PREPARE、4 s 平滑进入、关节与陀螺仪连续 2 s 稳定、3 s 预采集、30 s 扫频、4 s 返回、3 s 后采集。稳定检查使用模拟器候选误差阈值，等待上限 10 s。返回使用扫频启动时的关节请求。FINISHED、ABORT、ERROR 记录不同结果及原因。真实 FSR、温度、电流、躯干姿态互锁及面向夹具的停止策略是进入真机主动控制前的待验证工作。原整机扫频入口仍仅在模拟器运行。下文提供单独的真机左膝入口。

## 离线候选参数

角度和相位单位为 rad。表中的幅值为正值，方向单独给出。验证轨迹单独生成，幅值乘 0.8、相位加 0.5 rad、末频改为 1.6 Hz。两组均为 0.1 Hz 起始、30 s 扫频和 12 ms 目标间隔。冻结头臂采用模型已有姿态。候选表不作为真机幅值授权。

| 关节 | 中心 | 幅值 | 相位 | 方向 |
|---|---:|---:|---:|---:|
| LHipYawPitch | 0 | .005 | 0 | +1 |
| LHipRoll | .31 | .010 | .1 | +1 |
| LHipPitch | −.40 | .015 | .3 | +1 |
| LKneePitch | .80 | .015 | .7 | +1 |
| LAnklePitch | −.40 | .010 | 1.1 | +1 |
| LAnkleRoll | 0 | .010 | 1.4 | +1 |
| RHipRoll | −.31 | .010 | .1 | −1 |
| RHipPitch | −.40 | .015 | .3 | +1 |
| RKneePitch | .80 | .015 | .7 | +1 |
| RAnklePitch | −.40 | .010 | 1.1 | +1 |
| RAnkleRoll | 0 | .010 | 1.4 | −1 |

实测速度上限采用既有归档 `/home/zou/nao_rl/experiments/NAO_getlimits_policy24ms_pd12ms_20261116/limits.json`。模型角度限值由固定根 MJCF 读取。逐关节实测速度限值占用比例、目标角度范围、目标速度及加速度、预计限幅后力矩和模型实际速度在 `data/pace_identification/offline/plan-20261216/*.joints.csv`。加速度按 12 ms 样点计算，含包络作用。名义参数应用于模型回放，真机刚度和制动不能从这里推导。

| 模型试验 | 辨识 | 验证 |
|---|---:|---:|
| 有效扫频帧 | 2500 | 2500 |
| 含前后静态的总样点（含末端点） | 3001 | 3001 |
| 峰值目标速度占归档限值 | 2.92% | 1.87% |
| 0 ms 延迟，峰值模型接触数 | 0 | 0 |
| 30 ms 力矩延迟压力测试，峰值模型接触数 | 8 | 8 |
| 30 ms，峰值模型速度占对应限值 | 466% | 504% |

在相同 30 ms 模型中，3 s 恒定初始目标对照也出现 7 个峰值接触和 22.07 rad/s 峰值速度，失稳并不依赖扫频幅值。模型的 30 ms 力矩队列是压力试验假设。此前测得的约 30 ms 整体起步响应同时可能包含命令、控制、驱动与起动过程。模型力矩限幅、0 ms 无接触及 30 ms 振荡均为模型结果。候选中心位置、B-Human 偏置、踝关节组合限位、夹具净空、躯干姿态、原机保护及刚度需要进一步核对。

## 复现与数据接口

从本仓库根目录构建并检查配置。

```bash
cmake --build Build/Linux/CMake/Develop --target Nao CheckThreads -j 5
Build/Linux/CheckThreads/Develop/CheckThreads "$PWD/Config/Scenarios/NaoRL/threads.cfg"
Build/Linux/CheckThreads/Develop/CheckThreads "$PWD/Config/Scenarios/Default/threads.cfg"
```

在新目录内生成离线轨迹和报告。固定根模型与 PD 参数复用现有 `pace_nao`。模型运行使用 2 ms 物理步与 12 ms PD，未运行拟合或 PPO。

```bash
out=$(mktemp -d)
c++ -std=c++20 -I Src Util/Pace/trajectory.cpp -o "$out/trajectory"
"$out/trajectory" identification > "$out/identification.csv"
"$out/trajectory" validation > "$out/validation.csv"
PYTHONPATH=/home/zou/nao_rl /home/zou/nao_rl/.venv-mjwarp/bin/python \
  Util/Pace/check_plan.py "$out/identification.csv" --delay-ms 30
```

同一路径增加 `--static-prefix` 可重放恒定初始目标。检查有接触或限值越界时先保留报告，再退出并返回状态 2。

按原始日志选择整数收包序号的闭区间。使用本机的 Python 3.12 和已有 B-Human 日志读取器。元数据文件由操作人员填写机器人、IP、版本、构建来源、实验编号及 UTC 记录时间、轨迹参数、限制来源、刚度、夹具姿态、完成状态和原因。保留原始日志和对应标定。转换工具拒绝覆盖已有输出目录，并保留未解释的元数据。模拟输入已覆盖转换、10 张图、质量报告和 PACE 读入，真机日志解码待首份文件验证。

```bash
PYTHONPATH="$PWD/Build/Linux/Python/Develop" /usr/bin/python3 Util/Pace/convert_log.py \
  /path/to/original.log /path/to/new-experiment-dir \
  --metadata /path/to/operator-metadata.json --first-frame 100 --last-frame 3100
```

现场确认首帧来自静止且填写实测夹具的 `fixture_quaternion_wxyz` 后，可在命令末尾附加 `--stationary-start`，导出 `processed/replay.jsonl`。输出坐标是 LoLA 原始编码器与 Position 坐标。回放以 `q_des_sent` 和归一化刚度做因果零阶保持，反馈按独立的接收时间比较。手指开度、腰虚拟槽和右 HipYawPitch 别名不参与回放。命令时间是本机调用 send 前的单调时钟，成功只代表 socket 接收了整包。接收时间也是主机时间，同帧反馈早于该次发送。真实电机采样和生效时间尚未知。

## 现场顺序与论文设置

1. 先核对机器人身份、标定、刚性夹具、腿和支架净空、防坠和急停。确认静态检查窗口及在当前夹具上保持、减刚度或断电各自的后果。
2. 获得明确批准后安排悬空静态记录，检查 Motion 周期、按帧记录、IMU 和 FSR 基线、电流及温度、停止行为。现场阈值依据实测基线和装夹方式确定。
3. 确认主动控制所需的安全互锁与故障接管、候选参数及预计模型响应后，再单独批准低频单关节、小幅度试车。整机 0.1～2 Hz 为后续的独立批准，4 Hz 和 6 Hz 留在前序验收之后。

PACE 第 2.1 节提出固定基座、无接触、位置扫频和同步回放。第 3.1.1 节的整机控制及记录为 400 Hz，悬空 ANYmal 约束到 2 Hz，Tytan 为 8 Hz。第 3.2.2 节使用独立整机验证，部分平台还使用过不同的测试轨迹或增益。NAO 试验采用自身的 12 ms LoLA 周期约 83.33 Hz，耦合 HipYawPitch 计一次，刚度使用 LoLA 记录，2/4/6 Hz 是本项目分级计划。当前工作只生成候选和检验采集链，不涉及参数优化或强化学习。 [PACE 论文](https://arxiv.org/html/2509.06342v2) · [官方实现](https://github.com/leggedrobotics/pace-sim2real) · [官方文档](https://pace.filipbjelonic.com/tutorials/basics/)

## 已确认参数的左膝首轮试车候选

`trajectory left-knee` 生成唯一变化的 `LKneePitch` 目标，±0.5°、0.1～0.5 Hz、30 s，两端各 1 s 五次包络。CSV 的 0.8 rad 仅为离线模型中心。现场中心应来自吊挂稳定时实际测得的左膝角，使用 B-Human 校准后的坐标。静止时的最终目标、实测位置和刚度还需核对，避免切入瞬间改变目标。文件位于 `data/pace_identification/offline/left-knee-20261216/`。

已核验 2500 个扫频帧，目标峰值速度 0.02667 rad/s，目标峰值加速度 0.13333 rad/s²。固定基座模型在 0 ms 和 30 ms 位置命令延迟下均为零接触，30 ms 力矩延迟模型的峰值接触为 10，并出现越界。这些结果取决于延迟如何建模。现场起步响应约 30 ms 的记录本身无法判定两种模型哪一种适用。

轮次仍处于离线准备阶段。此前已部署的真机版本保持仅被动记录。上次服务重启后现场观察到坐下，所以后续重新部署或启用前，必须先核对当前姿态控制路径并验证吊挂停机策略。参数确认只覆盖上述左膝波形。

### 真机左膝入口

新 Develop 机器人二进制使用现有 NaoRL Motion 与 LoLA 通道。仅当该进程同时含有
`BH_NAORL_PACE_LOG` 与 `BH_NAORL_PACE_LEFT_KNEE` 且显式收到启动命令时才可能激励。
启动命令校验 stand phase，再等待足底无接触、左膝当前目标与测量接近、躯干近竖直及陀螺仪稳定连续 2 s。
程序保持其余关节原有目标及刚度，把左膝目标平滑移至测量中心，采集 3 s 基线，运行 30 s 扫频，
再采集 3 s 返回中心的数据。既有角度裁剪、受损关节刚度调整、跌倒及断连分支保持优先。

使用有明确目标机器人的 B-Human 调试连接。如经 SSH 转发，命令使用本机回环地址。以下动作
以机器人已放入稳定防坠夹具、已换为新程序并确认站立请求为前提。上线要替换机器人程序并重启，
曾见旧版本重启后坐下，因此在启动服务时需支持姿态变化，再确认站姿和悬空净空后才发送 start。

```bash
python3 Util/Pace/left_knee_control.py 127.0.0.1 status
python3 Util/Pace/left_knee_control.py 127.0.0.1 start
python3 Util/Pace/left_knee_control.py 127.0.0.1 abort
```

控制端每 120 ms 左右刷新许可，750 ms 未收到刷新即停止激励。操作员中止和试验门限触发时保持
最后目标；正常完成时保持测量中心。若正常 Motion 安全分支或行为不再允许 stand，则让原本的
Motion 流程接管。主机断连后最多继续生成 750 ms 的扫频目标，该阈值不等同于机械急停时间。
一次进程启动仅接受一轮。记录原因码 1 为运动所有权或原保护接管，2 为操作员中止，4 为起始
稳定等待超时，5 为传感或运动门限触发，6 为许可超时。躯干绝对滚转与俯仰各 7°、扫频期间相对起始值各 1°、FSR 0.15 kg、温度 60 °C、电流 1.2 A、
左膝跟踪 2° 等为初轮试车门限，尚待装夹实测。现场运行前保持旁边有人观察和可用的独立紧急停止。

## 腿部 11 执行器逐个扫频

`trajectory leg-sequence` 使用与真机 Motion 一致的关节顺序、扫频幅值和各阶段时间。关节依次为
LHipYawPitch、LHipRoll、LHipPitch、LKneePitch、LAnklePitch、LAnkleRoll、RHipRoll、RHipPitch、
RKneePitch、RAnklePitch、RAnkleRoll。左 HipYawPitch 发送唯一物理命令，右字段跟随其映射。
各槽为 1 s 进入、3 s 基线、30 s 扫频、1 s 返回、3 s 稳定，共 38 s。单次序列 418 s，
初始稳定等待另计。每个目标以该关节切入前的测量位置为中心，幅值 ±0.5°，0.1～0.5 Hz。
其他关节保持已截取的目标与刚度。序列日志的 `trial_joint_index` 对应上述零基顺序。

机器人版在进程同时含 `BH_NAORL_PACE_LEG_SEQUENCE` 和 `BH_NAORL_PACE_LOG` 时允许序列模式。
`left_knee_control.py ... start --sequence` 确认远端报告相同模式，控制端在连接有效期间刷新许可。
任一槽的跟踪、传感或姿态门限越界会中止后续槽。控制连接中断或超过 750 ms 没有许可也会中止；
Motion 在已有安全分支未接管时保持最后目标及刚度。试验前应现场有独立急停。

2026-12-16 固定基座离线为 34834 个样点，其中实际扫频样点 27500 个。30 ms 命令延迟整段回放
未检测到接触，角度和速度检查通过。30 ms 力矩延迟压力测试仅用静止前缀就出现 7 个峰值接触，
因此序列尚不满足本轮“离线无异常后部署”的条件。当前真机数据中，前一轮左膝在扫频状态记录到
710 个成功收发帧，随后由原因 6 中止。该段单关节数据保留，但不足以认定完整执行。

## 当前正式同步扫频

`./Util/Pace/fly16_sweep.sh deploy` 部署同步模式，`./Util/Pace/fly16_sweep.sh` 启动。
11 个独立执行器共用同一 30 s 扫频窗口及 0.1～4 Hz 线性频率曲线。
默认方案 B，可用 `./Util/Pace/fly16_sweep.sh deploy A` 或 `deploy B` 选定相位。
相位表以 B-Human 指令角为准，物理坐标轴和吊挂下的抵消效果需通过实测核对。
HipYawPitch、髋滚转和踝滚转使用 ±2°，其余腿部俯仰使用 ±3°。
离线使用 `trajectory formal-full A` 或 `trajectory formal-full B` 生成完整轨迹。下节保留历史试验记录。

## 历史首组同时扫频

`trajectory formal` 生成模型中心姿态下的首组轨迹。`trajectory formal-full`
包含从归档的 fly16 吊挂站姿进入中心、扫频与原路返回。正式模式由
`BH_NAORL_PACE_FORMAL` 和 `BH_NAORL_PACE_LOG` 启用。三个真机激励模式互斥。
调试启动参数为 `left_knee_control.py ... start --formal`，控制端核对远端模式。
正式模式由现场操作员判断吊挂与净空并明确启动。软件确认站立控制已就绪，以及有效的关节目标、刚度和命令限位。
准备姿态为髋外展、屈膝，8 s 平滑进入、3 s 基线、30 s 同时扫频、8 s 返回、3 s 后记录。
使用 0.1～2 Hz。HipYawPitch 1.5°、髋滚转 2.5°、髋俯仰 4°、膝 4°、踝俯仰 3°、踝滚转 2°，
左右同名关节幅值相同，滚转方向按关节轴相反。髋偏航俯仰只使用一个执行器。

中心姿态扫频在 30 ms 位置命令延迟模型中无接触。用归档 2030 帧全身姿态和刚度重放完整流程，
相同命令延迟模型出现 2 个峰值接触，力矩延迟模型出现 13 个峰值接触并越界。几何上满足
目标路径的 801 点自碰撞检查仍无法覆盖实际跟踪偏差。首版正式二进制以
`/home/nao/pace-staging/bhuman-pace-formal-07e0c7e374a6` 暂存在 fly16，
运行服务未切换。实验尚未达到启动条件。

第一轮接触定位为左右手掌与同侧大腿。修订版在移动腿之前先用 4 s 将双肩滚转平滑移到
±0.30 rad，扫频阶段保持该手臂姿态，腿返回后再用 4 s 恢复双肩。全流程 60 s。
使用实测站姿及刚度回放修订版，30 ms 命令延迟的 5001 个样点无模型接触。30 ms 力矩延迟
压力测试仍失败，0.6 s 时腿目标尚未变化即出现胫部与脚底接触，峰值接触数 10。
修订二进制已上传并校验，路径 `/home/nao/pace-staging/bhuman-pace-formal-efccd9c88066`，
运行中的真机服务未切换。

正式版改为现场操作员批准直接进入准备动作。该模式取消试验自设的姿态、陀螺仪、FSR、起始姿态差、
跟踪误差、温度数值和电流数值门限。保持 8 s 双臂外展及恢复、B-Human 原有运动安全接管、
LoLA 原有保护、机械角度边界、通信看门狗和操作员中止。单关节与逐关节试验的检查照旧。

### 正式逐关节数据

`trajectory formal-sequence` 和真机模式 `BH_NAORL_PACE_FORMAL_SEQUENCE` 运行同一套逐关节时间表。
每轮执行 30 s 的 0.1～4 Hz 线性扫频，Motion 标称周期为 12 ms，首尾各 1 s 平滑淡入淡出。
HipYawPitch、双侧髋滚转和踝滚转使用 ±2°，双侧髋俯仰、膝俯仰和踝俯仰使用 ±3°。
离线检查以参考关节限速的 50% 为目标速度上限，按相邻目标角度差分验证。
每轮前后各 3 s 固定在中心，只有选择的腿关节激励。
整个序列共 431 s，包含双臂外展、各腿关节共同进入中心以及末尾返回。正式扫频开始后其他腿
关节均保持中心。控制端必须显式指定 `left_knee_control.py ... start --formal-sequence`，
并检查远端报告 formal=1、sequence=1 后才发送启动。逐轮关节通过 `activeTrialIndex`
写入原始日志，转换出的质量报告提供每轮起止帧、有效帧数与目标及实测范围。
控制端的许可刷新与状态读取并行，避免单次状态回复延迟中断许可刷新。
此前获得的 fly16 0.1～2 Hz 数据是同时激励试验，保留为独立记录。
