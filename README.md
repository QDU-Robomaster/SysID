# SysID

## Pitch 与 Ozone 快速入口

默认保持原 Yaw 命令 1、2 和二进制格式。Pitch 使用独立配置，复用同一采集内存。将电机实例、CAN ID、反馈和指令力矩换算改为实际 Pitch 电机，在 args 的 control 参数之后加入以下示例。关闭 Pitch 时省略这段。

```yaml
  - pitch: >-
      SysId::Experiment::PitchParam{.enabled=true, .lo=-0.30f, .hi=0.06f,
        .sweep_speed=0.08f, .center=-0.12f, .sine_amp=0.06f, .sine_hz=1.5f,
        .cycles=0, .speeds={0.10f,0.20f,0.30f,0.40f}, .acceleration=6.f,
        .approach_speed=0.2f,.settle_s=0.3f,.timeout_s=10.f,.settle_error=0.03f,.settle_rate=0.07f}
```

Pitch 的位置用 Euler.Pitch() 减 pitch_zero，角速度按 Roll 投影陀螺 Y/Z 后乘 gyro_sign。确认正向电机指令能令该角度增大，再核对实测力矩和速度方向。lo、hi 是目标范围，min_position、max_position 是电机坐标限位。kp、kd、torque_limit 沿用当前实例参数，须能稳定跟踪并克服重力。若长时间停在 stage=0，检查起点跟踪误差和速度。timeout_s 只管到达起点及稳定等待。

Ozone 只需添加 **g_sysid.command_**（可写）和 **g_sysid.watch_**（展开只读快照）。watch_ 汇总就绪、运行状态、阶段、计数、时间、实测角度和角速度、目标、命令与实测力矩、导出地址及字节数。电机值表示最近一次由辨识线程读取的反馈。

| command_ | Pitch 实验 | 建议文件名 |
| --- | --- | --- |
| 3 | 慢速双向三角扫，估计重力 | slow.bin |
| 4 | 正弦运动，换几个 sine_hz 分次采集惯量数据 | sine_1.bin、sine_2.bin |
| 5 | 四档梯形速度往复，分离 B 和 Fc | speeds.bin |
| 0 | 手动停止 | |

cycles 为 0 时，正弦默认 8 周期，其余每档往返 1 次。每次等待 done 且 status=2 后暂停 CPU，Save Memory Data 填 watch_.data_addr 的**值**和 watch_.data_size 的字节数，注意十进制与十六进制。下一次启动会覆盖缓冲区。Pitch 约每 8 ms 采样一次，最多 3071 条，超出时分次采集。完成后运行 `python pitch_fit.py slow.bin sine_1.bin sine_2.bin speeds.bin`，详见[拟合说明](docs/pitch_fit.md)。

同一工程可并列放置 Gimbal 和 SysID 模块。推荐分别使用控制 YAML 和辨识 YAML，同一电机只由一个实例操作。若同时启用两个线程，必须由应用层提供下述 control 回调并等待控制线程释放电机。仅将云台设为 RELAX 仍可能反复发送 Relax。

以下原有实验说明适用于 Yaw。

面向 RoboMaster 电机与云台的闭环系统辨识模块，用实测数据估计实装机构的等效转动惯量 **J**、粘性阻尼 **b** 和库仑摩擦项 **fc**，为 LQR 建模、力矩前馈和运动仿真提供参数依据。支持 XRobot/YAML 实例化，在 Ozone 中修改命令即可启动实验。

## 为什么需要系统辨识

同一款电机装上不同云台后，实际运动取决于整个机构的惯量、传动、线束、摩擦和负载。电机型号本身不能给出装配后机构的全部动力学参数；机械计算惯量也不能直接给出粘性阻尼和摩擦。

如果只凭经验填写 J、b，控制器或仿真模型可能与真实机构不一致。系统辨识通过“施加已知输入—记录运动响应—拟合并复测”的流程，为这些参数提供实验依据：

- **转动惯量 J**：描述力矩改变角速度的难易程度，用于加速度前馈和动力学建模。
- **粘性阻尼 b**：描述与角速度相关的阻力项，用于速度动态和 LQR 模型。
- **库仑摩擦 fc**：描述运动中随方向改变符号的阻力项，可作为摩擦补偿的候选参数；它不同于起动静摩擦阈值。

本模块使用局部单轴模型：

`τ = J·dω/dt + b·ω + fc·sign(ω) + k·q + offset`

其中 k 和 offset 用于容纳局部位置相关负载和偏置。辨识结果属于对应负载、安装姿态和机械固定条件，需要在另一组激励数据上检查重复性。

## 历史实测成果：Double Yaw 小 yaw（2026-11-17）

验证对象为 GM6020 驱动的小 yaw，固定底座、大 yaw 和 pitch，以电机编码器提供位置、IMU 的有符号 yaw 分量提供角速度。实验采用三阶段 PRBS＋弱 PD 回中，持续约 15 秒。以下引用的是原 Double Yaw 实测报告，采用当时的积分最小二乘流程；不混用当前 v3 的新采样结果或模拟数据。

### 惯量对照中最接近机械参考的一次候选

| 项目 | 数值 |
| --- | ---: |
| 机械提供的惯量参考值 | 0.005460 kg·m² |
| 辨识惯量 J | 0.005506 kg·m² |
| 相对参考值差异 | 约 0.84% |
| 输入与积分窗口 | 命令力矩，80 ms |
| 有效拟合窗口数 | 50 |

来源：[原始拟合报告](examples/results/2026-11-17/yaw_actual_run1.fit.json)、[实验配置与完成状态](examples/results/2026-11-17/yaw_actual_run1.metadata.json)。这次拟合没有固定 J 为机械参考值。

### 为什么辨识值可能略大于机械参考值

这次候选比机械参考值高约 **0.0000458 kg·m²（0.84%）**。一个可能原因是两者覆盖的物理对象不同：机械参考若主要计算刚性结构，未完整计入随云台运动的线束、接插件等，而实机辨识得到的是当前装配条件下的**等效动力学参数**，随动线束的质量可能贡献额外惯量。

线束还可能产生扭转弹性、摩擦和阻尼，这些作用不应全部解释为惯量；在局部近似模型中，它们可能进入 k、b、fc，也可能通过参数耦合影响 J 的估计。测量时差、力矩换算误差和有限数据同样可能造成这一级别的差异。因此，“计入了线束影响”是合理的待验证解释，**不能把这 0.0000458 kg·m² 直接认定为线束惯量**。验证时应核对机械参考包含的随动部件，并记录安装与走线条件进行对照。

**这是单次、单输入、单窗口下的惯量对照结果，不是模块的普遍精度指标。**同一候选中的 b 落在零下边界，因此不能据此宣称 J、b、fc 已同时得到高精度辨识，也不能用“0.84%”代表所有记录的误差。

### 另一组未触参数边界的联合候选

| 参数 | 估计值 |
| --- | ---: |
| 转动惯量 J | 0.005136 kg·m² |
| 粘性阻尼 b | 0.06796 N·m·s/rad |
| 库仑摩擦项 fc | 0.03154 N·m |

这组结果来自第三次记录的反馈力矩输入、80 ms 积分窗口，含 105 个有效窗口，拟合参数未触边界。来源：[拟合报告](examples/results/2026-11-17/yaw_actual_run3.fit.json)、[实验配置](examples/results/2026-11-17/yaw_actual_run3.metadata.json)。b 与 fc 没有独立真值对照，保留为待复测的候选值。

历史结果与计算口径汇总在 [summary.json](examples/results/2026-11-17/summary.json)。本次文档附上拟合与配置报告，不包含原始采样文件，不能仅凭报告独立重算全部过程。

## 模块如何工作

三阶段二电平 PRBS 提供力矩激励，弱 PD 将机构保持在启动位置附近；记录实际 CAN 打包命令及入队结果，通过 IMU 与编码器采样拟合参数。当前 v3 采用同区间 IMU 积分平均采样，减少降采样前丢弃样本带来的误差。

依赖 QDU-Robomaster 的 Motor/RMMotor/DMMotor，以及 xrobot-org 的 BMI088、MadgwickAHRS 和 LibXR。通用模块不预设机械惯量、机器零点或专用限位；具体硬件、方向和实验参数通过 YAML 配置。

## 按 XRobot 1.0.1 接入

1. 在 Modules/sources.yaml 的 sources 列表增加：

```yaml
- url: https://raw.githubusercontent.com/QDU-Robomaster/SysID/main/index.yaml
  priority: 0
```

2. 在 Modules/modules.yaml 的 modules 列表增加 QDU-Robomaster/SysID@main。
   SysID.hpp 的 depends 自动拉取 Motor、RMMotor、DMMotor、BMI088、MadgwickAHRS。
3. 参考 [examples/small_yaw.yaml](examples/small_yaw.yaml)，依次实例化 IMU、AHRS、电机、SysID。
4. **电机的 can_bus 使用 SysID::Observe(can1)，SysID 的 can_bus 使用实际 can1。**
   记录层透明转发收发数据，并记录原驱动打包结果及 AddMessage 入队结果，不修改 QDU 驱动。
5. 执行 xrobot setup、xrobot format、xrobot gen -c User/xrobot.yaml，然后正常构建。
   无需写 app_main 调用、额外启动头文件或 Poll 线程。

SysID 运行辨识时对被测电机独占 Update/Control/Relax。一个物理 CAN 总线一次绑定一个辨识目标，
被测电机的控制组也须独占；同一时刻不能由 Gimbal 或其他控制器写入。
本模块记录成功入队的实际字节，不把入队成功等同于电机已执行。

### 与 Gimbal 同时实例化

支持提供 `GetYawIdentificationControl()` 的 Gimbal 与 SysID 共存。先在 YAML
实例化 Gimbal，再实例化 SysID，在 SysID 的 `args` 中增加：

```yaml
- control: gimbal.GetYawIdentificationControl()
```

等待辨识命令时，SysID 只更新自己的 IMU 订阅；启动 `command_=1/2`
时回调等待 Gimbal 当前控制轮结束，并暂停它对 yaw 电机的读写。正常结束、手动停止或
异常退出时，SysID 先 Relax，再通过回调交回电机。Gimbal 的姿态订阅和 pitch 控制继续运行，
yaw 目标与 PID 在交回时按当前姿态重置。无需手动暂停线程，也不需要多一个 enable。
独立配置在 YAML 填 `control: '{}'` 时保留原有行为，C++ 调用可省略这个可选参数。
SysID 仅依赖 LibXR 回调，不包含 Gimbal 头文件。

## 恢复的实验流程

| 阶段 | 时间 | 激励 |
| --- | --- | --- |
| 稳定 | 0～2 s | 只有回中 PD |
| 快档 | 2～6 s | 二电平 ±A，保持 0.04 s |
| 中档 | 6～10 s | 二电平 ±0.65A，保持 0.10 s |
| 慢档 | 10～14 s | 二电平 ±A，保持 0.25 s |
| 收尾 | 14～15 s | 只有回中 PD |

默认 A=0.07 N·m、kp=2、kd=0.12、总力矩上限 0.20 N·m、max_travel=0（关闭相对行程限制）、seed=0xACE1。
这些值在 Ozone 启动时锁存。开始前可编辑 amplitude_、kp_、kd_、torque_limit_、max_travel_、
min_position_、max_position_、seed_。默认绝对边界为 ±1000000，实际机构应在 YAML 指定。

`torque_limit_` 没有统一的 0.5 N·m 最大值，按用户设置的正有限值对实验输出限幅。
下游电机驱动仍按自身型号量程处理命令；这不改变驱动或电调的实际输出能力。

`max_travel_` 不设固定最大值；非正值关闭相对启动位置的行程检查，正值按用户填写的
单侧行程执行。绝对位置边界独立生效。保留日志头中的同名字段和原导出大小。

Experiment.hpp 保留原 Double Yaw 方案的 LFSR、阶段切换和先积分上一控制区间再记录的顺序。
核心的参考模式与原核心逐样本一致；实际适配器现在启用 v3 区间测量，以免在 100 Hz 下直接抽取高带宽 IMU 的端点值。
IMU 使用带硬件时间戳的 32 条队列，消费每次发布；PD 使用当前控制区间的陀螺仪平均值，日志使用整段记录区间的原始陀螺仪积分均值。
与原专用 GM6020 代码的区别是接入可配置、参数/故障码与文件版本标准化。
这项软件对照不保证物理实验每次得到同一个 J、b，仍需相同负载、安装和固定条件验证。

## 多速度 b/fc 辨识：command_=2

为了分离 b 与 fc，在相同位置范围以不同速度正反运动，拟合近匀速段的
`τ = b·ω + fc·sign(ω) + k·q + offset`。此模式不固定、也不重新估计 J。
库仑项与速度相关的粘性项具有不同形式，参考 [MathWorks 旋转摩擦模型](https://www.mathworks.com/help/simscape/ref/rotationalfriction.html)。

**烧录支持本模式的固件后，只需在运行中的 Ozone 把 g_sysid.command_ 改成 2。**
默认先稳定 2 秒，再移到启动位置负方向 0.12 rad，按 0.10、0.20、0.30、0.40 rad/s
四档分别做三次往返，最后回到启动位置并退出。90 秒后仍未完成则报超时（19）。
总命令按 torque_limit_ 限幅（默认 ±0.20 N·m）；相对行程由用户选择是否启用，默认关闭。
多速度模式的往返目标行程仍由 stroke 配置，绝对位置边界和在线检查继续生效。
需要启动位置两侧各有 stroke+0.02 rad 的绝对边界余量；小 yaw 示例可从约 −1.68 rad 开始。
运行时不要手扶、拖动或暂停 CPU。

启动前可在 g_sysid.sweep_param_ 内修改参数，启动时锁存；amplitude_ 和 seed_ 仅作用于 PRBS：

| 参数 | 默认 | 意义 |
| --- | ---: | --- |
| stroke | 0.12 rad | 相对启动位置的单侧目标行程 |
| speed1 / speed2 / speed3 / speed4 | 0.10 / 0.20 / 0.30 / 0.40 rad/s | 严格递增的四档速度 |
| acceleration | 12 rad/s² | 速度参考斜率上限 |
| speed_kp / speed_ki | 0.25 / 6 | 速度 PI；不依赖已知 J、b、fc |
| repeats | 3 | 每档完整往返次数，允许 2～5 |
| dwell_s | 0.15 s | 每次到端点后的停留 |
| timeout_s | 90 s | 包括稳定和回程的总超时；可自行设置任意有限正数，没有固定时长上限 |
| speed_filter_hz | 20 Hz | 速度 PI 反馈的一阶低通截止频率，允许大于 0 且不超过 50 Hz |

观测 omega_ref_（速度参考）、omega_control_（速度 PI 使用的滤波速度）、omega_imu_（原控制区间 IMU 均值）、sweep_leg_、tau_cmd_。
stage_ 为 0 稳定、5 移到起点、6 端点停留、7 回中、10～13 四档速度。
速度由 IMU 反馈，位置由编码器提供；没有改用电机反馈速度。
速度 PI 使用独立一阶低通，端点静止判断另用 100 ms 平滑速度并要求位置稳定；
接近端点时速度参考按剩余位置误差收小。日志继续记录原全速 IMU 积分均值，不把控制低通写进辨识速度。

导出与原来相同：&g_sysid.capture_，十六进制 Size **12080**。
分析命令仍为 `python identify.py capture.bin --fit`，自动按头部模式选择分析方法。
记录间隔随 timeout_s 增大，最短 20 ms。默认 90 秒超时对应约 59 ms 的记录间隔，控制周期为 2 ms。导出大小为 73856 字节（0x12080）。
头部 reserved_flags 的 bit0 标识本模式，bits8～15 保存往返次数，bits16～31 保存控制低通频率×1000（旧版本为 0）；原 amplitude/hold 三项
在本模式保存四档速度，reserved[0..3] 保存 stroke、acceleration、speed_kp、speed_ki。
样本 excitation_mean/pd_mean 在本模式分别保存速度参考/速度 PI 力矩区间均值。
CSV 和 metadata 会使用对应单位与名称，避免把速度参考误作力矩。

分析会排除加减速、换向、力矩饱和、过期 IMU 区间，并要求每档双向都有多次有效运动。实际速度可偏离参考，但四档实测速度须递增、首末相差至少 0.15 rad/s 且比值至少为 2。
位置筛选使用启动中心的 ±0.45×stroke，随行程扩展，不再固定为 ±0.018 rad；实测加速度阈值仍为 0.4 rad/s²，参考加速度阈值仍为 0.15 rad/s²，不把加减速混进匀速拟合。
使用速度/方向平衡的稳健最小二乘，同时估计局部位置负载 k 与偏置；另做同位置双向力矩
半差检查、整次往返留出验证和按往返重采样的区间估计。数据不足就不输出 b/fc。
这些区间反映单次记录的重复变化，不能代表系统性误差或真实精度；仍需第二次实机记录验证。
结果另提供允许 B 为负的诊断拟合及整次往返重采样区间；它仅用于检查斜率能否分辨，不作为物理阻尼。
`b_positive_supported=false` 表示当前数据未支持明确的正斜率，不能把约束拟合得到的 B≈0 当成真实零阻尼。
若高速度没有匀速段、限幅过多或速度跟不上，应先检查质量报告，再调整激励/行程/PI。

## 单位、方向与硬件条件

位置由电机编码器提供，用于回中/限位；角速度由 IMU 提供，用于 PD 和拟合。
角度/角速度/力矩必须对应同一个机械自由度，单位 rad、rad/s、N·m。
固定底座、大 yaw 和 pitch，使 pitch 接近机械零位、安装轴对齐且 roll 固定。
直接使用 gyro 分量没有任意姿态下的 yaw 投影补偿。pitch 检查恢复为相对启动姿态变化不超过 0.05 rad。

YAML 中的 gyro_axis 是 IMU rotation 之后的分量（0/1/2 对应 x/y/z），gyro_sign 统一到 position 正方向。
pitch_zero 只补偿已确认的坐标零偏，不能用它把实际抬头伪装成水平。
BMI088 话题类型 Eigen::Matrix<float,3,1>，Euler 为 LibXR::EulerAngle<float>。
gyro 20 ms、Euler 50 ms、电机反馈 50 ms 未更新会退出，不回退到其他速度源。

公开版反向 RM 的反馈力矩保持原始符号，所以示例 reverse=true 时 feedback_torque_sign=-1。
DM 已翻转反馈力矩，通常为 +1。实际 CAN 命令映射使用参数：

- tx_id：控制帧 ID；tx_byte_offset：两个力矩字节起始位置。
- tx_encoding：SIGNED16（RM 电流编码）或 UNSIGNED12（DM MIT 末 12 位）。
- tx_torque_scale / tx_torque_bias：位置正方向力矩 = 原始编码 × scale + bias。
- torque_constant：记录用电机力矩常数，不能填机械惯量。

GM6020 示例使用 0x1FE、字节 0、scale=(-0.741f*3.0f/16384.0f)、bias=0、torque_constant=0.741。
这是示例机器和驱动的编码配置，不写死在算法中。DM MIT 可设置字节 6，scale=方向×2Tmax/4095、
bias=方向×(-Tmax)，并核实电机内部量程与驱动一致。

## Ozone 启动与观测

实例名建议 g_sysid。上电 ready_=true 后线程运行但实验空闲，command_=0。
确认反馈、位置及安装条件后将 command_=1；默认运行 15 s 后 command_ 自动清零。
command_=0 可中止。command_=2 启动下面的多速度 b/fc 辨识模式。
试验时不要暂停 CPU；完成后再暂停并导出。重新启动会覆盖上一条记录。

done_ 只表示结束，status_=2 才是正常完成。状态码：0 等待、1 运行、2 完成、3 输入/参数非法、
4 电机失联、5 旧版超速状态、6 绝对位置边界、7 缓冲区满、10 相对行程、11 过温、12 命令非法、
13 IMU 失联、14 pitch 变化、15 CAN 入队失败、16 手动停止、17 周期非法、18 未观察到命令帧、19 多速度测试超时、20 电机故障。
18 通常需检查电机是否使用 SysID::Observe(can1)、目标控制帧映射和控制组独占条件。

Watch 可看 last_rx_us_、motor_yaw.no_response_count_、motor_yaw.feedback_.position/omega/torque/temp、
omega_imu_、omega_motor_、pitch_imu_、time_s_、count_、stage_、prbs_、pd_、tau_cmd_。
短名称无法解析时在生成的 XRobotMain 中展开静态实例。

## 导出：新版恢复格式

**起点改为 &g_sysid.capture_，Size 十六进制 12080，即 73856 字节。不要再使用 buf_ / C008。**
先确认 done_=true 并暂停 CPU，再 Save Memory Data。收起 Watch 大数组，不展开整个 capture_。
格式为 128 字节头＋1536×48 字节样本。头中记录配置、有效数量和终止状态；样本记录时间、
绝对位置端点、IMU 角速度区间均值、电机速度端点、总命令/反馈/激励/PD 区间均值、pitch、位置区间均值、阶段、标志。
新版本号为 3；第十个 float 由旧 gyro_y 改为位置区间均值，大小不变。终止码采用本模块定义。

```powershell
python -m pip install -r requirements.txt
python identify.py capture.bin --fit
```

输出 CSV、metadata.json、fit.json。解码器也能读取之前 C008 的四电平格式用于历史比较。
v1/v2 数据保留旧积分最小二乘；v3 将区间均值放到共同时间中心，使用相同线性滤波处理等式各项，并以 PRBS 构造工具变量做两阶段积分拟合，减少速度测量误差和闭环相关性带来的偏差。
分别比较命令/反馈力矩和 40/80/160 ms 窗口，同时输出 ±20 ms 输入对齐候选，按末段留出残差筛选，绝不按已知 J 选择时延。时延结果不是独立传感器标定，仍需不同种子的记录验证。
模型 tau=J*domega/dt+b*omega+fc*sign(omega)+k*q+offset；总输入已含 PD，不再从 b 中减 kd。
--fixed-j 只用于用户提供独立可信 J 后的条件拟合，默认不固定 J。

## 测试

安装 numpy/scipy 和 g++ 后运行 python tests/run_tests.py。
包括多速度运动/回中仿真、含噪 b/fc 恢复与数据不足拒绝、原核心逐样本对照、实际 CAN 编码和入队错误、CAN 中断时序、YAML 参数及线程初始化、
旧/新解码、全速降采样前抗混叠测试与含噪闭环模拟参数恢复。tests/reference 保存原核心作为对照，不参与固件。

模拟验证使用独立参数 J=0.006/0.012/0.024、b=0.04/0.09/0.15 及 0.08 rad/s 的源端速度噪声；它不能替代真实机构的精度验证。

## 多速度模式实机修正（2026-11-18）

首版 Kp=0.8、Ki=30 的 BUFF12 实机记录在移到起点阶段超时：仅约 0.0123 rad 位置变化，
7954 个控制周期碰到力矩限幅，无有效往返，因此没有 b/fc 结果。
现默认改为 Kp=0.25、Ki=6、控制反馈 20 Hz 低通，最高参考速度降至 0.40 rad/s。
增加端点接近减速和独立平滑的到位判断。测试补充 6 ms 执行延迟、6 ms 执行环节及
0.8 rad/s、140 Hz 的模拟传感器扰动；模拟通过不能替代本次修正的实机验证。
