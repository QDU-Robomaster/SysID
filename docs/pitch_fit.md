# 华师 Pitch 离线辨识

在仓库根目录安装 requirements.txt 中的 NumPy、SciPy 后运行

```powershell
python pitch_fit.py slow.bin sine_1Hz.bin sine_3Hz.bin speeds.bin
python pitch_fit.py slow.bin speeds.bin --fric-eps 0.15 --cutoff-hz 30
python -B tests/pitch_fit_test.py
```

脚本向标准输出写 JSON。文件顺序任意，同类可传多份，按样本等权合并。只处理 Pitch，不会写回控制器配置。

## 采集约定

每个文件从 data_addr_ 起导出 data_size_ 字节，只包含一条连续有效轨迹。头部是 4 个小端 uint32，依次为 magic = 0x31544950（PIT1）、command、count、record_size = 24。随后恰有 count 条记录，每条依次为 6 个小端 float32。

| 字段 | 含义 |
|---|---|
| time_s | 文件内严格递增的秒数，各文件可独立计时 |
| pitch_rad | 实测俯仰角 |
| omega_rad_s | 实测俯仰角速度 |
| torque_Nm | 已与角度正向统一的实测力矩，无需再次翻转 |
| target_rad | 目标角度 |
| target_rate_rad_s | 目标角速度 |

目标值仅随记录读取。回归使用实测量。每份文件独立按时间对角速度差分，再对力矩与所有回归列做相同的三阶双向 Butterworth 低通，避免跨文件微分。采样应近似均匀，截止频率默认 30 Hz，按中位采样间隔限制到奈奎斯特频率的 0.45 倍。用 --cutoff-hz 0 可关闭滤波。

## 参数与诊断

令 q 为 pitch，w 为角速度，a 为角加速度。采用华师模型，--fric-eps 默认 0.15 rad/s，应与控制器一致。

```text
G = gravity_sin * sin(q) + gravity_cos * cos(q)
  = -pit_lc * sin(q + pit_theta)
pit_lc = hypot(gravity_sin, gravity_cos)
pit_theta = atan2(-gravity_cos, -gravity_sin)
torque = G + J * a + B * w + Fc * tanh(w / fric_eps)
```

- command 3 的双向慢扫用于 gravity。忽略惯性，联合估计重力和摩擦，减少方向迟滞的影响。pit_lc 单位 N·m，pit_theta 单位 rad。慢扫中的 B、Fc 是辅助项。
- command 4 的各频率正弦扣除重力后用于 sine。J、B、Fc 分别对应 j_pit（kg·m²）、pit_b（N·m·s/rad）、pit_tc（N·m）。
- command 5 的双向多速轨迹用于 friction。扣除重力和可用的正弦惯性力矩后重估 B、Fc。缺少 5 时用慢扫检查摩擦。缺少 J 时忽略惯性，换向或加速占比大时需谨慎解释。
- 缺少 3 时，用现有文件联合估计重力和摩擦，有正弦时同时估计惯量。单频小角度正弦的惯量和重力可能高度相关，建议补采慢扫和不同频率。重力无法分离时停止后续扣除。

各阶段的 r2 为 1 − 残差平方和 / 该阶段因变量离均差平方和，因变量恒定时为 null。残差为处理后的实测力矩减预测力矩，报告均值、均方根和最大绝对值（N·m）。检查顶层及各阶段 warnings、矩阵秩 rank、列数 columns 和按列归一化后的条件数 condition。条件数超过 1000 仅提示，不剔除数据。秩不足时无法唯一确定的系数为 null。单一绝对速度下 B 和 Fc 无法分开，实测速度的小幅波动也可能造成表面满秩，应结合多速数据核验。负值保留并提示检查。高 R² 本身不能证明参数可靠。
