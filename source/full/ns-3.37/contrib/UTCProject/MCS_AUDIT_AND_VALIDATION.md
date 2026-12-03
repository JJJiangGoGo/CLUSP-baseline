# UTCProject MCS 源码审计、设计与验证

日期：2026-09-09  
范围：仅 MCS 选择、MCS 约束、相对速率与直接依赖 MCS 的解码可行性检查。
本次没有修改 FlowKey、安全队列、控制游标、频段选择、覆盖距离、信道选择、
动态功率或任务调度架构。

> **2026-09-14 当前有效实现说明**
>
> 本文后续主体记录 2026-09-09 的参数化 MCS 实验版本，不再代表当前执行
> 路径。当前代码已按后续单变量要求回退到 v21.8 的 `10/18/25 dB` 门限和
> `[0.65,1.0,1.5,2.0]` 相对倍率，只保留“消除 MCS 输入中波束增益重复计入”
> 的修复。正式 MCS 输入为 `hasMeasuredSnr=true` 的 measured RAW SNR；
> effective SNR 仅用于 MIMO/post-processing 诊断。startup fallback 单独计数，
> 不混入 RAW 或 MCS INPUT 统计。当前 `TaskQosRequirement::minMcs` 仍在 Center
> 初选和 UAV 命令执行端生效，这是 v21.8 回退语义；下文关于取消 `minMcs`
> 下界、启用 optimistic/baseline/conservative profile 和新频谱效率倍率的描述
> 仅是历史设计记录。

## 0. 2026-09-14 当前路径复核与实测

当前真实路径为：

`UavPositionModel::GetDistanceKm()`
→ `LinkBudgetModel::EstimateSnrDb(distance, band, power)`
→ UAV `SendDataReport()` 上报
→ Center `HandleDataReport()` 设置 `hasMeasuredSnr`
→ `GenerateBeacon()/buildCandidate()` 读取 `g_linkQualities[nodeId].snr`
→ v21.8 `10/18/25 dB` 判决
→ 干扰、预测和 DQN 保护处理
→ 控制帧 `params[3]`
→ UAV 执行并应用任务 `minMcs` 下界
→ 系统级速率、MIMO/NOMA 与 Spectrum 数据面。

2026-09-14 MinGW64 全量构建成功。240 UAV、10 s、seed 12345、
`clustered_area(sigma=0.55 km)` 实测中：RAW SNR 与 MCS INPUT 均为
mean `29.195 dB`、min `19.460 dB`、P50 `30.530 dB`、max `57.320 dB`；
effective SNR mean 为 `44.516 dB`，没有进入 MCS 选择。最终
MCS0/MCS1/MCS2/MCS3 为 `19/12/51940/128029`，证明不再因约 15.3 dB
波束增益而接近全量 MCS3。该场景 240/240 接入、有效吞吐 119.12 Mbps、
生成到最终送达未完成率 1.98%、最大端到端时延 94.354 ms、超过 100 ms
包数为 0。完整证据见工作区 `post_flowkey_clustered_240_console.log`。

## 1. 审计结论

### 1.1 真实主调用链

`scratch/utc-sim.cc::main()`
→ `UavNode` 产生链路采样并在业务上报的导航字段中携带系统级 SNR/FER
→ `CenterNode::HandleDataReport()` 更新 `g_linkQualities`
→ `CenterNode::GenerateBeacon()` 执行链路监控、干扰检测、预测自愈和波束增益处理
→ `buildCandidate()` 用当前 link-quality 选择 `linkSupportedMcs`
→ 干扰保护和预测自愈只施加 MCS 上限
→ `DqnScheduler` 只能建议/执行 `LOWER_MCS`，不能提高 MCS
→ 最终物理能力上限闸门
→ `UnifiedFrame.control.commands[].params[3]` 序列化
→ `UavNode::HandleBcnNav()` 执行 Center 命令
→ `GetDataRateMbps()` 用最终 MCS 相对频谱效率计算系统级请求速率
→ legacy 信道用该速率计算串行化时延；Spectrum 后端再按距离、带宽、功率和
  Shannon 容量安全系数限制实际速率
→ Massive-MIMO/NOMA 分别用逐流/后 SIC SINR 检查当前 MCS 是否可解码
→ 现有无线错误注入、Spectrum IdealPhy、CRC 与重复码决定最终接收结果。

### 1.2 文件、类、函数和连接状态

| 文件 | 位置/符号 | 存在 | 主路径连接 | 默认启用 | 影响最终 MCS | 影响速率/成功 |
|---|---|---:|---:|---:|---:|---:|
| `model/utc-thresholds.h` | `McsSystemModel` | 是 | 是 | baseline | 是 | 是 |
| `model/center-controller.h` | `GenerateBeacon()` / `buildCandidate()` | 是 | 是 | 是 | 是 | 是 |
| `model/uav-node.h` | `HandleBcnNav()` 资源命令执行 | 是 | 是 | 是 | 是 | 是 |
| `scratch/utc-sim.cc` | `GetDataRateMbps()` | 是 | 是 | 是 | 否 | 是 |
| `model/ai-interference-detector.cpp` | 干扰检测 | 是 | 是 | 是 | 通过上限下压 | 间接 |
| `model/link-prediction.cpp` | `PredictiveLinkHealing` | 是 | 是 | 是 | 通过上限下压 | 间接 |
| `model/dqn-scheduler.cpp` | `SelectExpertAction/Decide/IsSafe` | 是 | 是 | 是 | 只能降一档 | 间接 |
| `model/massive-mimo.h` | `RequiredSinrDb()` | 是 | 是 | 是 | 否 | 是，决定双流可行性 |
| `model/noma.h` | `RequiredSinrDb()` | 是 | 是 | 否 | 否 | 启用时决定 SIC 可行性 |
| `model/uav-common.h` | `TaskQosRequirement::minMcs` | 是 | QoS 结构保留 | 是 | 不再影响 | 否 |

`dqn-scheduler-test.cc` 测试 DQN 决策器，但不是 MCS 物理选择主路径。
`latency-guard.h` 和 `preloaded-profile.h` 包含资源/能力字段，但当前不直接生成
最终 MCS。

### 1.3 修改前发现的问题

1. Center 的初始 MCS 从 `qos.minMcs` 开始，再根据 `10/18/25 dB` 向上抬升。
   侦察任务的 `minMcs=2` 会在低 SNR 下强制 MCS2。
2. UAV 收到命令后再次执行 `max(commandedMcs, qos.minMcs)`，会撤销 Center 的
   干扰保护、预测自愈或 DQN 降档。
3. MCS 门限为经验常数，只有三个阈值，不能清楚表达 MCS0 的低可靠区域。
4. 速率倍率为 `[0.65,1.0,1.5,2.0]`，接近但不等于声明的参考频谱效率比例。
5. NOMA/Massive-MIMO 的 MCS 可解码门限仍使用另一组 `[-2,0,2,4] dB`，与
   Center 选择逻辑不一致。
6. 没有区分链路初选 MCS 和保护后最终 MCS 的统计。

### 1.4 SNR/SINR 的实际含义

Center selector 当前使用项目维护的系统级 `LinkQuality.snr`，不是逐包干扰后
SINR。此前 UAV 上报值来自 15-24 dB 随机采样，而 Spectrum 后端另行按照距离、
频率、带宽、功率和噪声估算链路能力，二者不一致。

现在二者统一调用 `LinkBudgetModel`：使用 UAV 的同一位置距离、当前 band、当前
功率档、对应中心频率/带宽/最大发射功率/组合链路增益/功率回退、自由空间损耗、
kTB 和噪声系数计算 SNR。Spectrum 可靠速率再由该 SNR 的 Shannon 容量乘现有
安全因子并受原频段速率上限约束。压力场景、高频段退化、链路自愈和波束增益
仍按原路径对系统级观测施加影响；AI 干扰结果仍作为独立保护上限。MIMO 与 NOMA
数据面仍分别计算逐流或后 SIC SINR。因此日志必须称为 SNR，不能宣称统一 SINR
或真实 BLER link-level 标定。

## 2. 修改方案及原因

1. 在 `utc-thresholds.h` 增加统一 `McsSystemModel`，避免门限和倍率散落。
2. 支持 optimistic、baseline、conservative 三个 profile，默认 baseline；
   非法参数明确退出，启动时只打印一次实际配置。
3. 先产生 `linkSupportedMcs`，再允许干扰、自愈与 DQN 向下保护，最后再次
   `min(final, linkSupported)`，保证任何模块不能越过物理能力。
4. 保留 `minMcs` 字段与任务结构兼容，但取消它对 PHY MCS 的强制下界作用。
5. UAV 直接执行 Center 的 0..3 合法命令，避免二次覆盖。
6. 速率倍率使用以 MCS1 为 1 的参考频谱效率比例；相对旧值变化约为
   `+1.6%、0%、-3.9%、-3.4%`，不涉及基础速率、频段倍率或资源规模调参。
7. MIMO/NOMA 可解码性使用同一活动 profile，使选择门限和数据面检查一致。
8. 新增公共 `LinkBudgetModel`，UAV MCS 上报与 Spectrum 可靠速率使用同一物理
   链路预算，删除正式路径中的随机 15-24 dB SNR。

## 3. 修改文件清单

- `model/utc-thresholds.h`：三组 profile、四档选择、低可靠区域、参考倍率。
- `model/center-controller.h`：新决策顺序、安全上限、MCS 分布统计。
- `model/uav-node.h`：移除终端 `minMcs` 二次抬升。
- `model/uav-common.h`：澄清兼容字段语义。
- `model/massive-mimo.h`：统一逐流 SINR 所需门限。
- `model/noma.h`：统一后 SIC SINR 所需门限。
- `model/link-budget-model.h`：统一自由空间 SNR 与可靠速率链路预算。
- `model/utc-spectrum-radio.h`：改为委托公共链路预算。
- `model/uav-node.h`：由真实位置、band、power 计算上报 SNR。
- `scratch/utc-sim.cc`：命令行参数、启动日志和相对速率。
- `test/utc-sim.cc`：与 scratch 主入口保持字节级一致。
- `CHANGELOG.md`：记录本轮变更与验证。

## 4. 关键原代码与新代码

### 4.1 Center 初始选择

修改前：

```cpp
uint8_t mcs = qos.minMcs;
if (m_mcsAdaptationEnabled) {
    if (snr >= UtcThresholds::MCS_LEVEL3_THRESHOLD_DB && mcs < 3) {
        mcs = 3;
    } else if (snr >= UtcThresholds::MCS_LEVEL2_THRESHOLD_DB && mcs < 2) {
        mcs = 2;
    } else if (snr >= UtcThresholds::MCS_LEVEL1_THRESHOLD_DB && mcs < 1) {
        mcs = 1;
    }
}
```

修改后：

```cpp
const uint8_t linkSupportedMcs =
    McsSystemModel::SelectLinkSupportedMcs(snr);
uint8_t mcs = m_mcsAdaptationEnabled
    ? linkSupportedMcs
    : std::min<uint8_t>(UtcThresholds::MCS_FIXED_REFERENCE_LEVEL,
                        linkSupportedMcs);
// interference / predictive healing / DQN may only lower mcs
mcs = std::min<uint8_t>(mcs, linkSupportedMcs);
```

### 4.2 UAV 命令执行

修改前：

```cpp
uav.currentMcs = std::max(cmd.params[3], qos.minMcs);
```

修改后：

```cpp
uav.currentMcs = std::min<uint8_t>(cmd.params[3], 3);
```

### 4.3 相对速率

修改前：

```cpp
const double mcsFactor[4] = {0.65, 1.0, 1.5, 2.0};
return baseRate * mcsFactor[mcs] * bandFactor[band];
```

修改后：

```cpp
return baseRate * McsSystemModel::RelativeRateFactor(mcs) *
       bandFactor[band];
```

统一倍率为 `[0.6603,1.0000,1.4412,1.9324]`，对应参考频谱效率
`[0.8770,1.3281,1.9141,2.5664] bit/s/Hz` 相对 MCS1 的归一化值。

### 4.4 参数化门限

```text
optimistic   [2,5,8,10] dB
baseline     [4,7,10,12] dB
conservative [6,9,12,14] dB
```

`linkQuality < gamma0` 仍选择 MCS0，并单独计入 `below-gamma0`；它只表示
最稳健档仍处于低可靠区域，不直接判定通信失败。`gamma1/gamma2/gamma3`
分别是进入 MCS1/MCS2/MCS3 的门限。

## 5. 编译结果

Windows 原生 MSYS2 MINGW64 全量增量构建成功，生成：

- `build/lib/libns3.37-UTCProject-default.dll`
- `build/scratch/ns3.37-utc-sim-default.exe`

仅出现 ns-3.37 自身 `Singleton<T>` 在 C++20 下的旧式构造/析构语法警告，
没有 UTCProject 或 MCS 编译错误。

## 6. 测试结果

- baseline normal legacy：12/12 接入，完整 4 s，无崩溃，MCS 范围 0..3，
  业务链路送达率 98.229%，最终时延最大 10.104 ms。
- baseline Spectrum/MIMO/NOMA：8/8 接入，完整 3 s，实际后端为 Spectrum，
  无崩溃，最终时延最大 33.433 ms。
- 非法 `--mcsThresholdProfile invalid`：明确报参数错误并返回 1。
- 日志扫描没有 `mcs>3`；侦察/监视任务实际出现 MCS0，证明旧 task minMcs
  强制下界已取消。
- `scratch/utc-sim.cc` 与 `test/utc-sim.cc` SHA-256 一致。
- 240-UAV 同参对照中，legacy/uniform/clustered 的 MCS3 链路初选均为 100%；
  这是当前功率、组合链路增益和覆盖选择下的公共链路预算结果，不再是随机 SNR
  造成。保护路径仍实际产生 MCS0/1/2 最终选择，没有发生 MCS 越界。

## 7. MCS sensitivity comparison

固定条件：24 UAV、6 s、seed=12345、legacy、errorRate=1%、DQN/AI 干扰检测/
预测自愈关闭；为让短测试覆盖四档，固定使用 mmWave/THz 退化 25/35 dB。
三组唯一变化是 MCS profile，没有调整业务负载、频段、信道、功率或验收阈值。

| 指标 | optimistic | baseline | conservative |
|---|---:|---:|---:|
| 吞吐量 Mbps | 12.64 | 12.63 | 12.45 |
| 总体完成率 % | 98.277 | 98.337 | 98.394 |
| 已发送送达率 % | 98.313 | 98.372 | 98.423 |
| 丢包率 % | 1.69 | 1.63 | 1.58 |
| 平均时延 ms | 0.859 | 0.855 | 0.883 |
| P95/P99 ms | 2.149/10.049 | 2.148/10.050 | 2.150/10.050 |
| 最大时延 ms | 20.046 | 20.049 | 20.080 |
| >100 ms | 0 | 0 | 0 |
| 结束待发 | 10 | 9 | 9 |
| 资源不足超帧 | 0 | 0 | 0 |

链路初选 MCS0/1/2/3：

- optimistic：59 / 45 / 38 / 13442
- baseline：99 / 50 / 24 / 13411
- conservative：130 / 59 / 40 / 13355

保护后最终 MCS0/1/2/3：

- optimistic：139 / 199 / 274 / 12972
- baseline：173 / 207 / 259 / 12945
- conservative：200 / 220 / 292 / 12872

结果显示门限越保守，低档选择总体增加、MCS3 减少，行为方向符合设计。
短场景吞吐目标 100 Mbps 不适用于 24 UAV 冒烟测试，因此日志中的吞吐验收
FAIL 不是 MCS 功能失败。修改后的正式 200/300/400 容量结论必须重新实测，
不能继续引用旧 MCS 版本数值。

## 8. 实现边界与风险

- 本实现是 NR-inspired system-level MCS abstraction，不是真实 5G NR PHY。
- 门限依据 Shannon lower bound 加统一 implementation margin，并通过三 profile
  做 sensitivity analysis；尚未用真实链路级 BLER 曲线标定。
- Center selector 使用公共自由空间链路预算产生的系统级 SNR，不是逐包 SINR。
- Spectrum、MIMO、NOMA 各自具有更接近数据面的容量/SINR 检查，但没有把它们
  反向合并为单一全局 SINR；本次为避免扩大范围没有重写 PHY。
- 当前 240-UAV 三个位置模型在基准门限下均以 MCS3 为主，说明现有链路增益和
  发射功率配置留有较高 SNR 裕量。此结果应如实报告；本轮没有为了制造 MCS
  多样性而修改覆盖、功率、带宽或门限。
- 旧任务 `minMcs` 常量和结构字段为兼容保留，但主 MCS 路径不再读取它们。
- 旧 200/300/400 容量数据属于此前 MCS 版本，新距离模型完成后还需重新测量。

## 9. 技术报告正式表述

本系统采用四档 NR 启发式系统级 MCS 抽象，根据中心维护的链路质量选择当前
可支持的最高档位，并由干扰检测、预测式链路保护及安全过滤后的智能调度施加
保护上限。门限以 Shannon 理论下界和统一实现裕量为依据，设置乐观、基准与
保守三组敏感性配置；任务 QoS 通过带宽、时延、优先级、功率和时隙资源表达，
不再强制物理层采用链路不支持的高阶 MCS。该模型用于系统级容量与调度评估，
不等同于完整 5G NR 波形或链路级 BLER 实现。
