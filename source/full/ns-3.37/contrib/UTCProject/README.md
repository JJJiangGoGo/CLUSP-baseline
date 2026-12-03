# CLUSP

集中式轻量化无人机集群通信协议

本工程为基于 ns-3 的集中式大规模异构无人机集群通信原型仿真系统。

## 1. 系统架构

系统采用严格集中式星型结构。

- 1 个中心控制节点
- N 个 UAV 节点
- UAV 不直接进行分布式路由和资源选择
- UAV→UAV 业务通过中心透明转发
- 中心负责集中式资源调度、链路管理和业务转发

工程内部 ns-3 模块目录仍保留名称：

contrib/UTCProject

该名称仅作为内部工程标识，对外系统名称统一为 CLUSP。

## 2. 主要机制

当前系统包括：

- 10 ms 超帧
- 50 us 时隙
- 200 时隙/超帧
- 3 个数据频段
- 每频段 8 个数据资源
- 独立控制信道
- 自适应重复码
- 级联编码
- DSSS
- 动态功率控制
- MCS 自适应
- 功率域 NOMA
- Massive-MIMO 空间复用
- EDF 下行调度
- 剩余时延预算保护
- 关键任务资源预留
- 预测式链路自愈
- 轻量 DQN 中心调度
- AI 干扰检测
- 双中心热备与故障切换
- Challenge-Response 安全接入
- HKDF-SHA256 会话密钥派生
- ChaCha20 + HMAC-SHA256 Encrypt-then-MAC
- 导航修正

## 3. 安全协议域标识

当前安全协议使用：

- CLUSP-SESSION
- CLUSP-CLIENT-AUTH
- CLUSP-SERVER-AUTH
- CLUSP-TRAFFIC-ETM

旧版本化密码学域标识不再使用。

## 4. 编译

在 ns-3 根目录执行：

./ns3 build

## 5. 主程序

主运行入口：

scratch/utc-sim.cc

工程镜像：

contrib/UTCProject/test/utc-sim.cc

最终发布状态要求二者完全一致。

## 6. GUI

启动：

./contrib/UTCProject/gui/launch_utc_gui.sh

GUI 对外显示名称统一为 CLUSP。

## 7. 容量验证

最终 200 / 300 / 400 架固定随机种子容量验证结果：

### 200 UAV

- 接入：200/200
- 部署时间：4.081 s
- 吞吐量：109.25 Mbps
- 丢包率：1.74 %
- 平均时延：3.679 ms
- P99：11.129 ms
- 最大时延：51.717 ms
- >100 ms：0
- 最大资源重分配时间：12.587 ms
- 稳定业务判定：PASS

### 300 UAV

- 接入：300/300
- 吞吐量：141.11 Mbps
- 最大时延：110.305 ms
- >100 ms：1337
- 最大资源重分配时间：640.464 ms
- 稳定业务判定：FAIL

### 400 UAV

- 接入：400/400
- 吞吐量：149.86 Mbps
- 最大时延：316.279 ms
- >100 ms：144508
- 最大资源重分配时间：1441.412 ms
- 稳定业务判定：FAIL

因此：

200 架满足本次固定种子容量基线下的稳定业务承载要求。

300 和 400 架能够完成全部集中接入和业务传输，但端到端时延和资源重分配时间超过稳定业务指标。

200～300 架之间存在容量边界。

此前多随机种子扫描用于进一步判断 240～245 架附近的稳健容量过渡区。

## 8. DQN 容量基线说明

200 / 300 / 400 最终容量基线中：

DQN = disabled

容量实验采用规则调度作为基线。

运行日志中仍会输出：

[DQN_ACCEPTANCE] mode=rule pass=true

该标记表示 DQN 子系统的验收状态检查通过，并不表示该容量实验实际执行了神经网络调度。

当日志显示：

network=0
exploration=0
training=0

即表示本次容量基线没有执行 DQN 网络推理、探索或训练。

## 9. “200-UAV=PASS”说明

部分精简验收摘要中包含：

200-UAV=PASS

这是六项固定验收指标之一，表示“系统满足不少于 200 架无人机的规模接入要求”。

在 300 / 400 架实验中出现该字段，不代表当前场景被当作 200 架运行。

实际场景规模应以：

接入部署 300/300

或：

接入部署 400/400

为准。

## 10. 容量实验安全结果

最终容量实验中：

200 UAV：
- 认证失败：0
- Tag 失败：2
- Tag 失败率：0.000439 %
- 重放拒绝：0
- 解密后明文验证失败：0

300 UAV：
- 认证失败：0
- Tag 失败：1
- Tag 失败率：0.000170 %
- 重放拒绝：0
- 解密后明文验证失败：0

400 UAV：
- 认证失败：0
- Tag 失败：1
- Tag 失败率：0.000160 %
- 重放拒绝：0
- 解密后明文验证失败：0

容量实验采用 errorRate=0.01。

认证标签失败统计应按实际日志如实报告，不表述为“全部 Tag 100% 通过”。

## 11. 最终容量证据

目录：

results/final/final_capacity_evidence/

主要文件：

- capacity400_n200_regression.log
- capacity_n300_full_smoke.log
- capacity_n400_full_smoke.log
- capacity_n200_console.log
- capacity_n300_console.log
- capacity_n400_console.log
- capacity_200_300_400_comparison.csv
- capacity_200_300_400_conclusion.txt
- capacity_extension_manifest.txt

## 12. 完整性文件

源码 SHA256：

validation/source_sha256_manifest.txt

最终包文件清单：

validation/package_file_inventory.txt

容量证据 SHA256：

results/final/final_capacity_evidence/capacity_extension_manifest.txt
