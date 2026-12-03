#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""CLUSP integrated simulation / acceptance GUI.

The GUI is intentionally presentation-layer only: it does not change ns-3 core
logic. It can launch existing scenarios, parse current logs, search/filter logs,
inspect node/event state, compare 200/240/300/400 results, and present final
acceptance metrics.
"""

from __future__ import annotations

import csv
import json
import math
import os
import queue
import random
import re
import signal
import subprocess
import sys
import threading
import time
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

GUI_FILE = Path(__file__).resolve()
# Portable root resolution: environment variable wins; otherwise infer the
# ns-3 root from contrib/UTCProject/gui/utc_acceptance_gui.py.
INFERRED_NS3_ROOT = GUI_FILE.parents[3] if len(GUI_FILE.parents) > 3 else GUI_FILE.parent
DEFAULT_NS3_ROOT = INFERRED_NS3_ROOT
NS3_ROOT = Path(os.environ.get('CLUSP_NS3_ROOT', str(DEFAULT_NS3_ROOT))).expanduser().resolve()
PROJECT = NS3_ROOT / 'contrib' / 'UTCProject'
IS_WINDOWS = os.name == 'nt'
NS3_SCRIPT = NS3_ROOT / 'ns3'
RESULT_ROOT = PROJECT / 'results' / 'gui_acceptance'
CAPACITY_ROOT = PROJECT / 'results' / 'final' / 'final_capacity_evidence'
CAPACITY_CSV = CAPACITY_ROOT / 'capacity_200_300_400_comparison.csv'
ARCH_IMG = PROJECT / 'gui' / 'assets' / 'system_architecture_gui.gif'
CONFIG_DIR = PROJECT / 'gui' / 'configs'

def _portable_arg_path(path: Path) -> str:
    """Return a path form safe inside the ns3 run-spec string.

    Forward slashes avoid backslash interpretation by shlex while remaining
    valid for native Windows APIs and MinGW-built binaries.
    """
    value = str(Path(path).resolve()).replace('\\', '/')
    if ' ' in value or '\t' in value:
        return '"' + value.replace('"', '\\"') + '"'
    return value


def _ns3_run_command(run_spec: str) -> list[str]:
    if IS_WINDOWS:
        # Start the native simulator directly. Hiding only the Python ns3
        # wrapper is insufficient because its console-subsystem grandchild can
        # still make Windows Terminal appear.
        executable = NS3_ROOT / 'build' / 'scratch' / 'ns3.37-utc-sim-default.exe'
        if not executable.is_file():
            raise FileNotFoundError(
                '找不到已编译的 Windows 仿真程序，请先运行 windows\\03_BUILD.cmd：\n'
                + str(executable))
        import shlex
        tokens = shlex.split(run_spec, posix=True)
        if not tokens or tokens[0] not in {'scratch/utc-sim', 'utc-sim'}:
            raise ValueError(f'不支持的仿真入口：{run_spec}')
        return [str(executable), *tokens[1:]]
    # Invoke the Python ns3 wrapper explicitly.  This works on Linux and on
    # other supported platforms.
    return [sys.executable, str(NS3_SCRIPT), 'run', run_spec]


def _open_with_system(path: Path) -> None:
    target = str(Path(path).resolve())
    if IS_WINDOWS:
        os.startfile(target)  # type: ignore[attr-defined]
    elif sys.platform == 'darwin':
        subprocess.Popen(['open', target])
    else:
        subprocess.Popen(['xdg-open', target])


# Neutral engineering palette.
BG = '#eef1f4'
PANEL = '#ffffff'
HEADER = '#263746'
TEXT = '#1f2933'
MUTED = '#66737f'
ACCENT = '#355f7c'
BORDER = '#c7d0d8'
PASS_BG, PASS_FG = '#e5f2e8', '#1f6b35'
FAIL_BG, FAIL_FG = '#f7e5e4', '#9b2c2c'
WAIT_BG, WAIT_FG = '#edf0f2', '#59636d'
RUN_BG, RUN_FG = '#f7f0d9', '#7a5a00'
WARN_BG, WARN_FG = '#f7eddb', '#8a5b12'

BAND_STYLE = {
    # Stronger, presentation-friendly link colours.  Colour and line type both
    # carry the band meaning so screenshots remain readable on projectors.
    'Sub-6GHz': {'fill': '#1565c0', 'dash': None},
    'Sub-6': {'fill': '#1565c0', 'dash': None},
    '毫米波': {'fill': '#ef6c00', 'dash': (7, 3)},
    'mmWave': {'fill': '#ef6c00', 'dash': (7, 3)},
    '太赫兹': {'fill': '#2e7d32', 'dash': (2, 3)},
    'THz': {'fill': '#2e7d32', 'dash': (2, 3)},
    '未知': {'fill': '#607d8b', 'dash': None},
}

# Unknown / not-yet-parsed band uses a neutral gray link.
UNKNOWN_LINK_COLOR = '#9aa5ad'

# Stable pseudo-random topology placement.  Node locations are deliberately
# irregular for readability; this is a GUI layout only and never changes ns-3
# MobilityModel coordinates or radio calculations.
TOPOLOGY_LAYOUT_SALT = 0x434C555350  # ASCII-ish "CLUSP" salt

METRIC_METHODS = {
    'access': {
        'title': '接入 / 部署测试方法',
        'summary': '统计当前已完成接入的UAV数与目标节点总数。',
        'method': '从仿真启动开始计时，逐节点执行接入流程；当目标UAV全部完成接入时记录部署完成时间。运行中按进度日志实时更新“已接入/总节点”。',
        'formula': '接入完成率 = 已接入UAV数 / 配置UAV总数 × 100%。',
        'threshold': '规模接入验收：≥200架完成接入；部署时间验收：≤30 min。',
        'source': '运行进度日志 + 最终接入/部署统计。',
    },
    'throughput': {
        'title': '通信吞吐量测试方法',
        'summary': '最终值使用仿真统计的总吞吐量；运行中显示区间实时估算。',
        'method': '最终验收值读取仿真结束时的总吞吐量统计。运行期间进度日志提供累计接收包数，GUI按“累计最终接收字节/当前仿真时间”实时估算当前平均吞吐；趋势图则按相邻采样增量观察阶段变化。实时值用于运行监控，最终判定仍以仿真结束统计为准。',
        'formula': '实时卡片 ≈ 累计接收包数 × 平均包长 × 8 / 当前仿真时间；趋势图 ≈ Δ接收包数 × 平均包长 × 8 / Δt。未解析平均包长时使用300 B显示估算值。',
        'threshold': '通信容量验收：总吞吐量 ≥100 Mbps。',
        'source': '最终详细LOG的吞吐量统计；实时值来自[CLUSP]进度采样。',
    },
    'p99': {
        'title': 'P99.99时延测试方法',
        'summary': '观察尾部时延，不作为当前六项指标中的独立判据。',
        'method': '对已最终送达业务包的端到端时延样本进行排序，读取99.99百分位值，用于观察极少量高时延业务是否形成长尾。运行中采用0.01 ms分辨率的累计直方图实时更新，结束后使用完整样本精确计算。',
        'formula': 'P99.99 = 99.99%已送达业务包的端到端时延不超过的统计分位点。',
        'threshold': '辅助观察值；主验收仍采用最大端到端时延≤100 ms且>100 ms包数=0。',
        'source': '运行中的[LIVE_LATENCY]遥测与最终详细LOG的端到端时延统计。',
    },
    'latency': {
        'title': '端到端时延测试方法',
        'summary': '统计业务从源端生成到最终目的端送达的完整端到端时延。',
        'method': '直达中心业务统计源UAV生成至Center最终接收；UAV间业务统计源UAV生成，经Center透明转发，至目标UAV最终接收。保留原始业务生成时间，不在转发处重新计时。',
        'formula': 'E2E = 最终接收时间 − 原始业务生成时间；同时统计Avg/P95/P99.99/Max和>100 ms包数。',
        'threshold': '最大端到端时延 ≤100 ms，且>100 ms业务包数=0。',
        'source': '最终详细LOG“端到端时延指标”。',
    },
    'loss': {
        'title': '未最终送达与明确丢弃统计方法',
        'summary': '分别展示仿真结束时尚未最终送达的业务比例和代码明确执行的丢弃事件。',
        'method': '最终未送达值按“生成到仿真结束”统计，可能包含源端待发、中心待转发、在途和明确丢弃，不能解释为物理丢包率。明确丢弃率只统计队列满、任务切换清理和中心下行队列满等代码事件。运行中仅依据累计发送/接收差异显示近似传输状态。',
        'formula': '未最终送达率 = (生成 − 最终送达) / 生成；明确丢弃率 = 明确丢弃事件数 / 生成。',
        'threshold': '辅助状态指标；系统六项最终验收不以该项作为独立判据。',
        'source': '运行进度日志 + 最终业务生命周期统计。',
    },
    'reallocation': {
        'title': '资源重分配时间测试方法',
        'summary': '测量任务变化/负荷变化触发后，中心完成资源重新配置所需时间。',
        'method': '在预设任务变化和负荷突变事件中记录触发时刻，并记录中心完成对应资源重分配/保障动作的时刻；统计各次响应并取最大值作为验收值。',
        'formula': '重分配响应时间 = 资源调整完成时刻 − 变化触发时刻；验收取Max。',
        'threshold': '最大资源重分配时间 ≤200 ms。',
        'source': '最终详细LOG中的任务变化、负荷变化与资源重分配统计。',
    },
    'ber': {
        'title': '0 dB系统误码率测试方法',
        'summary': '独立0 dB J/S干扰专项，不等同于基础errorRate。',
        'method': '启用独立0 dB干扰BER专项，在指定频段/信道注入J/S=0 dB干扰；验收读取DSSS解扩后、纠错前的实测BER，同时展示后续重复码、CRC与残余BER。',
        'formula': '实测BER = DSSS解扩后、纠错前错误比特数 / 同阶段总判决比特数。',
        'threshold': '0 dB专项DSSS解扩后实测BER ≤1×10⁻³。',
        'source': '详细LOG“0 dB干扰与BER统计”。',
    },
    'scale': {
        'title': '无人机规模接入测试方法',
        'summary': '验证集中式系统能够完成不少于200架UAV的接入管理。',
        'method': '设置目标节点规模，运行完整接入过程，比较最终成功接入节点数与配置节点数；200/300/400容量实验还用于观察规模增加后的业务稳定性边界。',
        'formula': '规模接入完成率 = 最终接入节点数 / 配置节点数 ×100%。',
        'threshold': '至少200架UAV完成接入。',
        'source': '最终接入统计。',
    },
}


@dataclass
class MainMetrics:
    sim_time_s: float | None = None
    actual_end_time_s: float | None = None
    drain_time_ms: float | None = None
    drain_state: str | None = None
    wall_clock_s: float | None = None
    deployment_ms: float | None = None
    throughput_mbps: float | None = None
    final_workload_throughput_mbps: float | None = None
    actual_run_throughput_mbps: float | None = None
    effective_throughput_mbps: float | None = None
    latency_avg_ms: float | None = None
    latency_p95_ms: float | None = None
    latency_p99_ms: float | None = None
    latency_p9999_ms: float | None = None
    latency_max_ms: float | None = None
    latency_over_100: int | None = None
    n_uavs: int | None = None
    joined_uavs: int | None = None
    reallocation_max_ms: float | None = None
    task_reallocation_pass: bool | None = None
    load_reallocation_pass: bool | None = None
    completion_pct: float | None = None
    delivery_pct: float | None = None
    loss_pct: float | None = None
    explicit_drop_pct: float | None = None
    generated_packets: int | None = None
    scheduled_packets: int | None = None
    delivered_packets: int | None = None
    source_pending_packets: int | None = None
    center_pending_packets: int | None = None
    explicit_drop_packets: int | None = None
    resource_shortage: int | None = None
    center_strict_pct: float | None = None
    terminal_strict_pct: float | None = None
    decrypt_failures: int | None = None
    dqn_acceptance: bool | None = None
    dqn_mode: str | None = None
    dqn_enabled: bool | None = None
    mimo_pairs: int | None = None
    noma_pairs: int | None = None
    healing_success: int | None = None
    healing_trigger: int | None = None
    auth_success: int | None = None
    auth_fail: int | None = None
    tag_success: int | None = None
    tag_fail: int | None = None
    replay_reject: int | None = None
    plaintext_fail: int | None = None
    active_center: str | None = None
    center_epoch: int | None = None
    failover_ms: float | None = None
    failover_requests: int | None = None
    failover_successes: int | None = None
    failover_failures: int | None = None
    failover_from: str | None = None
    failover_to: str | None = None
    epoch_before: int | None = None
    epoch_after: int | None = None
    split_brain_conflicts: int | None = None
    uav_switch_acks: int | None = None
    uavs_before_switch: int | None = None
    uavs_after_switch: int | None = None
    ai_model_loaded: bool | None = None
    config_consistent: bool | None = None
    config_errors: list[str] | None = None
    sub6_pct: float | None = None
    mmwave_pct: float | None = None
    thz_pct: float | None = None
    avg_packet_bytes: float | None = None
    log_file: str | None = None


@dataclass
class BerMetrics:
    js_db: float | None = None
    raw_ber: float | None = None
    theoretical_ber: float | None = None
    measured_ber: float | None = None
    measured_bits: int | None = None
    measured_errors: int | None = None
    post_repetition_ber: float | None = None
    post_repetition_bits: int | None = None
    post_repetition_errors: int | None = None
    crc_passed_frames: int | None = None
    crc_rejected_frames: int | None = None
    auth_rejected_frames: int | None = None
    residual_ber: float | None = None
    residual_bits: int | None = None
    residual_errors: int | None = None
    affected_frames: int | None = None
    affected_uplink_frames: int | None = None
    affected_downlink_frames: int | None = None
    delivery_pct: float | None = None
    overall_pass: bool | None = None
    dsss_factor: int | None = None
    processing_gain_db: float | None = None
    log_file: str | None = None


@dataclass
class NodeState:
    node_id: int
    snr_db: float | None = None
    risk_level: str = '未记录'
    interference: str = '未记录'
    band: str = '未知'
    channel: str = '未在日志逐节点输出'
    mcs: str = '未在日志逐节点输出'
    power: str = '未在日志逐节点输出'
    task: str = '未在日志逐节点输出'
    slots: str = '未在日志逐节点输出'
    resource_class: str = '未在日志逐节点输出'
    healing: str = '未触发'
    low_snr: bool = False
    last_event: str = '—'
    line_no: int | None = None
    state_changed: bool = False
    change_count: int = 0
    last_change_time: float | None = None
    truth_x_m: float | None = None
    truth_y_m: float | None = None
    truth_z_m: float | None = None
    truth_distance_m: float | None = None
    speed_mps: float | None = None


@dataclass
class TimelineEvent:
    sim_time: float | None
    category: str
    node: str
    text: str
    line_no: int


@dataclass
class ProgressSample:
    sim_time: float
    joined: int
    total: int
    sent: int | None = None
    recv: int | None = None


@dataclass(frozen=True)
class ParameterSpec:
    name: str
    label: str
    default: str
    group: str
    choices: tuple[str, ...] = ()


BOOL_CHOICES = ('0', '1')
PARAMETER_SPECS = (
    # 基础 / 无线（19）
    ParameterSpec('nUavs', 'UAV数量', '200', '基础/无线'),
    ParameterSpec('simTime', '业务生成时长(s)', '10', '基础/无线'),
    ParameterSpec('maxDrainTime', '最大排空时长(s,0=不限)', '0', '基础/无线'),
    ParameterSpec('errorRate', '基础错误率', '0.01', '基础/无线'),
    ParameterSpec('centerTrafficRatio', '中心流量比例', '0.30', '基础/无线'),
    ParameterSpec('uplinkRateMbps', '上行速率(Mbps)', '240', '基础/无线'),
    ParameterSpec('downlinkRateMbps', '下行速率(Mbps)', '320', '基础/无线'),
    ParameterSpec('controlRateMbps', '控制速率(Mbps)', '5000', '基础/无线'),
    ParameterSpec('centerProcessingUs', '中心处理时延(us)', '20', '基础/无线'),
    ParameterSpec('uavProcessingUs', 'UAV处理时延(us)', '10', '基础/无线'),
    ParameterSpec('loadSurgeMultiplier', '负荷突变倍率', '3', '基础/无线'),
    ParameterSpec('seed', '随机种子', '12345', '基础/无线'),
    ParameterSpec('positionSeed', '位置种子(auto=跟随Seed)', 'auto', '基础/无线'),
    ParameterSpec('distanceModel', '距离模型', 'clustered_area', '基础/无线',
                  ('clustered_area', 'uniform_area', 'legacy_buckets',
                   'multiband_validation')),
    ParameterSpec('scenarioRadiusKm', '场景半径(km)', '3.5', '基础/无线'),
    ParameterSpec('minRadiusKm', '最小半径(km)', '0.05', '基础/无线'),
    ParameterSpec('clusterSigmaKm', '集群标准差(km)', '0.55', '基础/无线'),
    ParameterSpec('mobilityMode', '移动模式', 'linear', '基础/无线', ('static', 'linear')),
    ParameterSpec('positionUpdateMs', '位置更新间隔(ms)', '100', '基础/无线'),
    ParameterSpec('minSpeedMps', '最小速度(m/s)', '8', '基础/无线'),
    ParameterSpec('maxSpeedMps', '最大速度(m/s)', '15', '基础/无线'),
    ParameterSpec('mobilitySeed', '移动种子(auto=跟随位置种子)', 'auto', '基础/无线'),
    ParameterSpec('scenarioName', '场景标识', 'normal', '基础/无线'),
    ParameterSpec('radioMode', '无线后端', 'spectrum', '基础/无线', ('spectrum', 'legacy')),
    ParameterSpec('spectrumPropagationMode', 'Spectrum传播抽象', 'targeted', '基础/无线', ('targeted', 'full')),
    # DQN（9）
    ParameterSpec('enableDqn', '启用DQN', '1', 'DQN', BOOL_CHOICES),
    ParameterSpec('dqnMode', 'DQN模式', 'train', 'DQN', ('train', 'inference', 'rule')),
    ParameterSpec('dqnEpsilon', '探索率 epsilon', '0.08', 'DQN'),
    ParameterSpec('dqnReplayCapacity', '回放容量', '4096', 'DQN'),
    ParameterSpec('dqnBatchSize', '批量大小', '8', 'DQN'),
    ParameterSpec('dqnSeed', 'DQN种子', '12345', 'DQN'),
    ParameterSpec('dqnLoadModel', '加载模型', '0', 'DQN', BOOL_CHOICES),
    ParameterSpec('dqnSaveModel', '保存模型', '1', 'DQN', BOOL_CHOICES),
    ParameterSpec('dqnModelPath', 'DQN模型绝对路径', str((PROJECT / 'models' / 'dqn_normal_seed12345.model').resolve()), 'DQN'),
    # AI（4）
    ParameterSpec('enableAiInterference', '启用AI干扰检测', '1', 'AI', BOOL_CHOICES),
    ParameterSpec('aiInterferenceRuleFallback', '规则兜底', '1', 'AI', BOOL_CHOICES),
    ParameterSpec('aiInterferenceConfidence', '置信度门限', '0.65', 'AI'),
    ParameterSpec('aiInterferenceModelPath', 'AI模型绝对路径', str((PROJECT / 'models' / 'ai_interference_mlp.model').resolve()), 'AI'),
    # DSSS / BER（11）
    ParameterSpec('enableDsss', '启用DSSS', '0', 'DSSS/BER', BOOL_CHOICES),
    ParameterSpec('dsssSpreadingFactor', 'DSSS扩频因子', '8', 'DSSS/BER', ('1', '2', '4', '8', '16')),
    ParameterSpec('enableInterferenceBer', '启用0 dB BER专项', '0', 'DSSS/BER', BOOL_CHOICES),
    ParameterSpec('interferenceStart', '干扰开始(s)', '6.0', 'DSSS/BER'),
    ParameterSpec('interferenceDuration', '干扰持续(s)', '0.1', 'DSSS/BER'),
    ParameterSpec('interferenceJsrDb', 'J/S(dB)', '0', 'DSSS/BER'),
    ParameterSpec('interferenceBaselineSnrDb', '基线SNR(dB)', '30', 'DSSS/BER'),
    ParameterSpec('interferenceBand', '干扰频段', '0', 'DSSS/BER', ('0', '1', '2')),
    ParameterSpec('interferenceChannel', '干扰信道', '0', 'DSSS/BER', ('0', '1', '2', '3')),
    ParameterSpec('interferenceTargetNode', '目标节点(0=全部)', '0', 'DSSS/BER'),
    ParameterSpec('interferenceSeed', '干扰随机种子', '12345', 'DSSS/BER'),
    # MIMO / NOMA（12）
    ParameterSpec('enableNoma', '启用NOMA', '0', 'MIMO/NOMA', BOOL_CHOICES),
    ParameterSpec('nomaPairWindowUs', 'NOMA配对窗口(us)', '50', 'MIMO/NOMA'),
    ParameterSpec('nomaMinPowerGapDb', 'NOMA最小功率差(dB)', '5', 'MIMO/NOMA'),
    ParameterSpec('nomaResidualSic', 'NOMA残余SIC', '0.05', 'MIMO/NOMA'),
    ParameterSpec('enableMimo', '启用MIMO', '0', 'MIMO/NOMA', BOOL_CHOICES),
    ParameterSpec('mimoPairWindowUs', 'MIMO配对窗口(us)', '50', 'MIMO/NOMA'),
    ParameterSpec('mimoMinIsolationDb', 'MIMO最小隔离(dB)', '6', 'MIMO/NOMA'),
    ParameterSpec('mimoResidualInterStream', 'MIMO残余流间干扰', '0.10', 'MIMO/NOMA'),
    ParameterSpec('mimoChannelEstimationError', 'MIMO信道估计误差', '0.03', 'MIMO/NOMA'),
    ParameterSpec('mimoCorrelationStress', 'MIMO相关压力', '0', 'MIMO/NOMA', BOOL_CHOICES),
    ParameterSpec('mmWaveDegradationDb', '毫米波退化(dB)', '0', 'MIMO/NOMA'),
    ParameterSpec('terahertzDegradationDb', '太赫兹退化(dB)', '0', 'MIMO/NOMA'),
    # 预测 / 时延（7）
    ParameterSpec('enablePredictiveHealing', '预测式自愈', '1', '预测/时延', BOOL_CHOICES),
    ParameterSpec('predictionLookAheadMs', '预测提前量(ms)', '200', '预测/时延'),
    ParameterSpec('predictionHistoryWindow', '预测历史窗口', '12', '预测/时延'),
    ParameterSpec('predictiveStress', '预测压力场景', '0', '预测/时延', BOOL_CHOICES),
    ParameterSpec('enableLatencyGuard', '剩余时延保护', '1', '预测/时延', BOOL_CHOICES),
    ParameterSpec('enableEdf', 'EDF下行调度', '1', '预测/时延', BOOL_CHOICES),
    ParameterSpec('enableCriticalReservation', '关键任务预留', '1', '预测/时延', BOOL_CHOICES),
    # 编码 / 功率（7）
    ParameterSpec('enableCoding', '启用重复编码', '1', '编码/功率', BOOL_CHOICES),
    ParameterSpec('redundancy', '冗余策略', 'adaptive', '编码/功率', ('adaptive', 'low', 'medium', 'high')),
    ParameterSpec('tLowMs', '功率低门限(ms)', '200', '编码/功率'),
    ParameterSpec('tHighMs', '功率高门限(ms)', '500', '编码/功率'),
    ParameterSpec('enableCascadedCoding', '级联CRC+重复码', '1', '编码/功率', BOOL_CHOICES),
    ParameterSpec('enableDynamicPower', '动态功率', '1', '编码/功率', BOOL_CHOICES),
    ParameterSpec('enableMcsAdaptive', 'MCS自适应', '1', '编码/功率', BOOL_CHOICES),
    # 双中心（7）
    ParameterSpec('enableDualSupercomputing', '双超算中心', '1', '双中心', BOOL_CHOICES),
    ParameterSpec('enableCenterFailover', '中心故障切换', '1', '双中心', BOOL_CHOICES),
    ParameterSpec('enableCenterInterferenceTest', '中心干扰专项', '0', '双中心', BOOL_CHOICES),
    ParameterSpec('centerInterferenceStart', '中心干扰开始(s)', '6.0', '双中心'),
    ParameterSpec('centerInterferenceDuration', '中心干扰持续(s)', '0.2', '双中心'),
    ParameterSpec('centerFailoverConfirmations', '连续确认次数', '3', '双中心'),
    ParameterSpec('centerFailoverDelayMs', '接管准备(ms)', '20', '双中心'),
)

PARAMETER_DEFAULTS = {spec.name: spec.default for spec in PARAMETER_SPECS}
PARAMETER_PATHS = {'dqnModelPath', 'aiInterferenceModelPath'}
PARAMETER_GROUP_ORDER = ('基础/无线', 'DQN', 'AI', 'DSSS/BER', 'MIMO/NOMA', '预测/时延', '编码/功率', '双中心')


def _preset_parameters(**overrides: object) -> dict[str, str]:
    result = dict(PARAMETER_DEFAULTS)
    result.update({key: str(value) for key, value in overrides.items()})
    return result


FORMAL_240_PARAMETERS = _preset_parameters(
    nUavs=240, simTime=10, errorRate=0.01, centerTrafficRatio=0.30,
    seed=12345, scenarioName='clusp_240_full_acceptance',
    distanceModel='clustered_area', positionSeed=12345,
    scenarioRadiusKm=3.5, minRadiusKm=0.05, clusterSigmaKm=0.55,
    mobilityMode='linear', positionUpdateMs=100,
    minSpeedMps=8, maxSpeedMps=15, mobilitySeed=12345,
    radioMode='spectrum', spectrumPropagationMode='targeted',
    loadSurgeMultiplier=3, enableDqn=1, dqnMode='inference',
    dqnEpsilon=0, dqnSeed=12345, dqnLoadModel=1, dqnSaveModel=0,
    enableAiInterference=1, aiInterferenceRuleFallback=1,
    aiInterferenceConfidence=0.65, enableDsss=1, dsssSpreadingFactor=8,
    enableInterferenceBer=0, enableMimo=1, enableNoma=1,
    enablePredictiveHealing=1, predictiveStress=0, enableLatencyGuard=1,
    enableEdf=1, enableCriticalReservation=1, enableDynamicPower=1,
    enableMcsAdaptive=1, enableCoding=1, redundancy='adaptive',
    enableCascadedCoding=1, enableDualSupercomputing=1,
    enableCenterFailover=1, enableCenterInterferenceTest=1,
    centerInterferenceStart=7.0, centerInterferenceDuration=0.2,
    centerFailoverConfirmations=3, centerFailoverDelayMs=20,
    interferenceSeed=12345,
)

DYNAMIC_240_PARAMETERS = dict(FORMAL_240_PARAMETERS)
DYNAMIC_240_PARAMETERS.update(
    scenarioName='clusp_240_dynamic_validation', mobilityMode='linear',
    positionUpdateMs='100', minSpeedMps='8', maxSpeedMps='15',
    mobilitySeed='12345')

BER_0DB_PARAMETERS = dict(FORMAL_240_PARAMETERS)
BER_0DB_PARAMETERS.update(_preset_parameters(
    nUavs=240, simTime=10, errorRate=0, centerTrafficRatio=0.30,
    seed=12345, scenarioName='clusp_240_ber_0db_acceptance',
    enableDqn=0, dqnMode='rule', dqnEpsilon=0, dqnLoadModel=0,
    dqnSaveModel=0, enableAiInterference=0,
    enableDualSupercomputing=0, enableCenterFailover=0,
    enableCenterInterferenceTest=0, enableDsss=1, dsssSpreadingFactor=8,
    enableInterferenceBer=1, interferenceStart=6.0,
    interferenceDuration=0.1, interferenceJsrDb=0,
    interferenceBaselineSnrDb=30, interferenceBand=0,
    interferenceChannel=0, interferenceTargetNode=0,
    interferenceSeed=12345,
))


def _capacity_parameters(n_uavs: int) -> dict[str, str]:
    return _preset_parameters(
        nUavs=n_uavs, simTime=10, errorRate=0.01,
        centerTrafficRatio=0.30, seed=12345,
        scenarioName=f'capacity_{n_uavs}_rule', loadSurgeMultiplier=3,
        enableDqn=0, dqnMode='rule', dqnLoadModel=0, dqnSaveModel=0,
        enableAiInterference=0, enableDsss=0, enableInterferenceBer=0,
        enableMimo=1, enableNoma=1, predictiveStress=0,
        enableDualSupercomputing=0, enableCenterFailover=0,
        enableCenterInterferenceTest=0,
    )


SCENE_PRESETS = {
    '240架全功能最终验收': {
        'kind': 'full', 'scheduler': 'DQN冻结推理',
        'params': dict(FORMAL_240_PARAMETERS),
        'description': '正式主场景：三簇动态位置、DQN冻结推理、AI自适应抗干扰、DSSS、MIMO/NOMA、双中心切换；BER专项关闭。',
    },
    '240架动态位置验证': {
        'kind': 'normal', 'scheduler': 'DQN冻结推理',
        'params': dict(DYNAMIC_240_PARAMETERS),
        'description': '动态位置复现专项：与其他场景相同采用三簇匀速移动和100 ms位置同步。',
    },
    '200架容量基线': {
        'kind': 'capacity', 'scheduler': 'Rule规则基线',
        'params': _capacity_parameters(200),
        'description': '容量基线：三簇动态位置；Rule规则调度，DQN/DSSS/AI/双中心关闭，NOMA/MIMO开启。',
    },
    '300架容量测试': {
        'kind': 'capacity', 'scheduler': 'Rule规则基线',
        'params': _capacity_parameters(300),
        'description': '容量边界测试：与200架容量基线保持同一参数口径。',
    },
    '400架容量测试': {
        'kind': 'capacity', 'scheduler': 'Rule规则基线',
        'params': _capacity_parameters(400),
        'description': '过载测试：与200/300架容量实验保持同一参数口径。',
    },
    '0 dB BER专项': {
        'kind': 'ber', 'scheduler': 'Rule规则基线',
        'params': dict(BER_0DB_PARAMETERS),
        'description': '独立固定0 dB专项：DSSS SF=8，基础errorRate=0，实测BER为正式判据。',
    },
    'DQN冻结推理专项': {
        'kind': 'normal', 'scheduler': 'DQN冻结推理',
        'params': _preset_parameters(
            nUavs=200, scenarioName='dqn_frozen_inference', enableDqn=1,
            dqnMode='inference', dqnEpsilon=0, dqnLoadModel=1,
            dqnSaveModel=0, enableInterferenceBer=0),
        'description': '冻结DQN模型专项：不训练、不探索，严格验证模型加载。',
    },
    '双中心故障切换专项': {
        'kind': 'failover', 'scheduler': 'Rule规则基线',
        'params': _preset_parameters(
            nUavs=240, scenarioName='dual_center_failover', enableDqn=0,
            dqnMode='rule', dqnLoadModel=0, dqnSaveModel=0,
            enableAiInterference=0, enableDsss=0,
            enableInterferenceBer=0, enableDualSupercomputing=1,
            enableCenterFailover=1, enableCenterInterferenceTest=1,
            centerInterferenceStart=7.0, centerInterferenceDuration=0.2,
            centerFailoverConfirmations=3, centerFailoverDelayMs=20),
        'description': 'Center-A主用、Center-B热备，7.0~7.2 s注入中心干扰并验证接管。',
    },
}

OLD_PRESET_ALIASES = {
    'DQN冻结推理': 'DQN冻结推理专项',
    '双中心故障切换': '双中心故障切换专项',
}

MODULE_FILTERS = ['全部', 'CLUSP摘要', '接入', '时延', 'MIMO', 'NOMA', 'DQN', 'BER', '安全', '预测自愈', '双中心', '导航修正', 'CRC/错误', '警告/失败']


def search_float(text: str, pattern: str) -> float | None:
    m = re.search(pattern, text, re.MULTILINE | re.DOTALL)
    return float(m.group(1)) if m else None


def search_int(text: str, pattern: str) -> int | None:
    m = re.search(pattern, text, re.MULTILINE | re.DOTALL)
    return int(m.group(1)) if m else None


def extract_section(text: str, title: str, next_title: str | None = None) -> str:
    if next_title:
        p = rf'=+\s*{re.escape(title)}\s*=+(.*?)=+\s*{re.escape(next_title)}\s*=+'
    else:
        p = rf'=+\s*{re.escape(title)}\s*=+(.*?)(?=\n=+|\Z)'
    m = re.search(p, text, re.DOTALL)
    return m.group(1) if m else ''


def parse_main_log(path: Path) -> MainMetrics:
    text = Path(path).read_text(encoding='utf-8', errors='replace')
    x = MainMetrics(log_file=str(path))

    x.sim_time_s = search_float(text, r'业务窗口截止:\s*([\d.]+)\s*s')
    if x.sim_time_s is None:
        x.sim_time_s = search_float(text, r'仿真时间:\s*([\d.]+)\s*s')
    x.actual_end_time_s = search_float(text, r'实际仿真结束:\s*([\d.]+)\s*s')
    x.drain_time_ms = search_float(text, r'排空耗时:\s*([\d.]+)\s*ms')
    drain_match = re.search(r'排空状态:\s*(COMPLETE|TIMEOUT|INCOMPLETE)', text)
    x.drain_state = drain_match.group(1) if drain_match else None
    x.wall_clock_s = search_float(text, r'墙钟运行时间:\s*([\d.]+)\s*s')

    m = re.search(r'UAVs:(\d+)\s+接入:(\d+)\(', text)
    if m:
        x.n_uavs, x.joined_uavs = int(m.group(1)), int(m.group(2))
    else:
        m = re.search(r'完成接入节点:\s*(\d+)/(\d+)', text)
        if m:
            x.joined_uavs, x.n_uavs = int(m.group(1)), int(m.group(2))
        else:
            m = re.search(r'节点:\s*(\d+)\s+UAV', text)
            if m:
                x.n_uavs = int(m.group(1))

    x.deployment_ms = search_float(text, r'从仿真开始到全部接入:\s*([\d.]+)\s*ms')
    if x.deployment_ms is None:
        sec = search_float(text, r'接入部署\s+\d+/\d+\s*\|\s*([\d.]+)s')
        if sec is not None:
            x.deployment_ms = sec * 1000.0

    # Formal capacity acceptance uses bytes delivered by the traffic-window
    # cutoff.  The other two denominators remain visible as diagnostics.
    x.throughput_mbps = search_float(text, r'业务窗口吞吐量:\s*([\d.]+)\s*Mbps')
    x.final_workload_throughput_mbps = search_float(
        text, r'最终工作量吞吐量:\s*([\d.]+)\s*Mbps')
    x.actual_run_throughput_mbps = search_float(
        text, r'实际运行吞吐量:\s*([\d.]+)\s*Mbps')
    if x.throughput_mbps is None:
        x.throughput_mbps = search_float(text, r'总吞吐量:\s*([\d.]+)\s*Mbps')
    if x.throughput_mbps is None:
        x.throughput_mbps = search_float(text, r'吞吐量:([\d.]+)Mbps')
    m = re.search(r'系统提供/有效吞吐量:\s*([\d.]+)/([\d.]+)\s*Mbps', text)
    if m:
        x.effective_throughput_mbps = float(m.group(2))
        if x.throughput_mbps is None:
            x.throughput_mbps = float(m.group(2))

    m = re.search(r'系统总体完成率/已发送链路送达率:\s*([\d.]+)%/([\d.]+)%', text)
    if m:
        x.completion_pct, x.delivery_pct = float(m.group(1)), float(m.group(2))

    x.loss_pct = search_float(text, r'未最终送达率（旧口径）:\s*([\d.]+)\s*%')
    if x.loss_pct is None:
        # Backward-compatible import of historical logs only.
        x.loss_pct = search_float(text, r'丢包率:\s*([\d.]+)\s*%')
    x.explicit_drop_pct = search_float(text, r'明确丢弃率:\s*([\d.]+)\s*%')
    m = re.search(
        r'业务生命周期:\s*生成/已调度/最终送达/源端待发/中心待转发/明确丢弃='
        r'(\d+)/(\d+)/(\d+)/(\d+)/(\d+)/(\d+)', text)
    if m:
        (x.generated_packets, x.scheduled_packets, x.delivered_packets,
         x.source_pending_packets, x.center_pending_packets,
         x.explicit_drop_packets) = (int(v) for v in m.groups())

    latency_section = extract_section(text, '端到端时延指标', '业务调度等待时间')
    m = re.search(
        r'全部业务\s+包数=\d+\s+平均=([\d.]+)ms\s+P95=([\d.]+)ms\s+'
        r'P99\.99=([\d.]+)ms\s+最大=([\d.]+)ms\s+超过100ms=(\d+)',
        latency_section,
    )
    if m:
        x.latency_avg_ms = float(m.group(1))
        x.latency_p95_ms = float(m.group(2))
        x.latency_p9999_ms = float(m.group(3))
        x.latency_max_ms = float(m.group(4))
        x.latency_over_100 = int(m.group(5))

    # Historical reports printed P99; do not silently relabel it as P99.99.
    old = re.search(
        r'全部业务\s+包数=\d+\s+平均=([\d.]+)ms\s+P95=([\d.]+)ms\s+'
        r'P99=([\d.]+)ms\s+最大=([\d.]+)ms\s+超过100ms=(\d+)', latency_section)
    if old:
        x.latency_avg_ms, x.latency_p95_ms, x.latency_p99_ms, x.latency_max_ms = (
            float(old.group(i)) for i in range(1, 5))
        x.latency_over_100 = int(old.group(5))
    exact = re.search(r'\[E2E_PERCENTILES\] samples=\d+ P99=([\d.]+)ms P99\.99=([\d.]+)ms', text)
    if exact:
        x.latency_p99_ms, x.latency_p9999_ms = float(exact.group(1)), float(exact.group(2))

    task_section = extract_section(text, '任务变化调度响应', '负荷突变调度响应')
    load_section = extract_section(text, '负荷突变调度响应')
    maxima: list[float] = []
    for section in (task_section, load_section):
        maxima.extend(float(v) for v in re.findall(r'最大=([\d.]+)ms', section))
    if maxima:
        x.reallocation_max_ms = max(maxima)

    m = re.search(r'任务变化调度响应指标:\s*(通过|未通过)', task_section)
    if m:
        x.task_reallocation_pass = m.group(1) == '通过'
    m = re.search(r'负荷变化调度响应指标:\s*(通过|未通过)', load_section)
    if m:
        x.load_reallocation_pass = m.group(1) == '通过'

    x.resource_shortage = search_int(text, r'资源不足超帧次数:\s*(\d+)')
    m = re.search(r'中心严格时隙验证:\s*\d+/\d+\s*\(([\d.]+)%\)', text)
    if m:
        x.center_strict_pct = float(m.group(1))
    m = re.search(r'严格时隙发送成功:\s*\d+/\d+\s*\(([\d.]+)%\)', text)
    if m:
        x.terminal_strict_pct = float(m.group(1))

    m = re.search(r'解密后明文验证成功/失败:\s*(\d+)/(\d+)', text)
    if m:
        x.decrypt_failures = int(m.group(2))
        x.plaintext_fail = int(m.group(2))

    m = re.search(r'轻量DQN中心调度:\s*(启用|禁用)\s*\|\s*模式=([a-zA-Z_]+)', text)
    if m:
        x.dqn_enabled = m.group(1) == '启用'
        x.dqn_mode = m.group(2)
    m = re.search(r'\[DQN_ACCEPTANCE\]\s+mode=([a-zA-Z_]+)\s+pass=(true|false)', text)
    if m:
        x.dqn_mode = m.group(1)
        x.dqn_acceptance = m.group(2) == 'true'

    x.mimo_pairs = search_int(text, r'实际MIMO并发对/空间流用户帧:\s*(\d+)/')
    x.noma_pairs = search_int(text, r'实际NOMA并发对/用户帧:\s*(\d+)/')
    m = re.search(r'自愈触发:(\d+)\s+成功:(\d+)', text)
    if m:
        x.healing_trigger, x.healing_success = int(m.group(1)), int(m.group(2))

    m = re.search(r'认证挑战/成功/失败:\s*(\d+)/(\d+)/(\d+)', text)
    if m:
        x.auth_success, x.auth_fail = int(m.group(2)), int(m.group(3))
    m = re.search(r'业务认证标签成功/失败:\s*(\d+)/(\d+)', text)
    if m:
        x.tag_success, x.tag_fail = int(m.group(1)), int(m.group(2))
    x.replay_reject = search_int(text, r'重放拒绝:\s*(\d+)')

    m = re.search(r'当前活动超算中心:\s*(Center-[AB])\s*\|\s*centerEpoch=(\d+)', text)
    if m:
        x.active_center, x.center_epoch = m.group(1), int(m.group(2))
    else:
        m = re.search(r'Center-A=ACTIVE,\s*Center-B=STANDBY,\s*epoch=(\d+)', text)
        if m:
            x.active_center, x.center_epoch = 'Center-A', int(m.group(1))
    x.failover_ms = search_float(text, r'中心切换时延:\s*([\d.]+)\s*ms')
    m = re.search(
        r'中心严重干扰样本/切换请求/成功/失败:\s*\d+/(\d+)/(\d+)/(\d+)',
        text,
    )
    if m:
        x.failover_requests, x.failover_successes, x.failover_failures = map(
            int, m.groups())
    x.split_brain_conflicts = search_int(text, r'双Active冲突次数:\s*(\d+)')
    m = re.search(
        r'切换前/切换后已接入UAV:\s*(\d+)/(\d+)\s*\|\s*UAV切换执行确认:\s*(\d+)',
        text,
    )
    if m:
        x.uavs_before_switch, x.uavs_after_switch, x.uav_switch_acks = map(
            int, m.groups())
    trigger = re.search(
        r'Center-A[^\n]*触发主备切换；epoch=(\d+)', text)
    takeover = re.search(
        r'Center-B\s+接管完成：ACTIVE=Center-B，epoch=(\d+)', text)
    if trigger or takeover:
        x.failover_from, x.failover_to = 'Center-A', 'Center-B'
        x.epoch_before = int(trigger.group(1)) if trigger else 1
        x.epoch_after = int(takeover.group(1)) if takeover else x.center_epoch

    m = re.search(r'AI状态:\s*(启用|禁用)\s*\|\s*模型:\s*(已加载|未加载)', text)
    if m:
        x.ai_model_loaded = m.group(1) == '启用' and m.group(2) == '已加载'

    x.sub6_pct = search_float(text, r'Sub-6GHz:.*?占比=([\d.]+)%')
    x.mmwave_pct = search_float(text, r'毫米波:.*?占比=([\d.]+)%')
    x.thz_pct = search_float(text, r'太赫兹:.*?占比=([\d.]+)%')
    x.avg_packet_bytes = search_float(text, r'平均包:([\d.]+)B')
    return x


def parse_ber_log(path: Path) -> BerMetrics:
    text = Path(path).read_text(encoding='utf-8', errors='replace')
    x = BerMetrics(log_file=str(path))
    section = extract_section(text, '0 dB干扰与BER统计') or text

    x.js_db = search_float(section, r'干扰比J/S=([+-]?[\d.]+)\s*dB')
    x.raw_ber = search_float(section, r'信道原始BER=([0-9.eE+-]+)')
    x.theoretical_ber = search_float(section, r'解扩后理论BER=([0-9.eE+-]+)')
    x.measured_ber = search_float(section, r'实测BER=([0-9.eE+-]+)')
    m = re.search(r'解扩后、纠错前比特/错误:\s*(\d+)/(\d+)，实测BER=', section)
    if m:
        x.measured_bits, x.measured_errors = int(m.group(1)), int(m.group(2))
    m = re.search(r'重复码判决后比特/错误:\s*(\d+)/(\d+)，BER=([0-9.eE+-]+)', section)
    if m:
        x.post_repetition_bits = int(m.group(1))
        x.post_repetition_errors = int(m.group(2))
        x.post_repetition_ber = float(m.group(3))
    m = re.search(r'负载CRC通过/拒绝:\s*(\d+)/(\d+)，通过率=([\d.]+)%', section)
    if m:
        x.crc_passed_frames = int(m.group(1))
        x.crc_rejected_frames = int(m.group(2))
        x.delivery_pct = float(m.group(3))
    x.auth_rejected_frames = search_int(section, r'认证加密标签拒绝帧:\s*(\d+)')
    x.residual_ber = search_float(section, r'残余BER=([0-9.eE+-]+)')
    m = re.search(r'最终可交付明文比特/残余错误:\s*(\d+)/(\d+)，残余BER=', section)
    if m:
        x.residual_bits, x.residual_errors = int(m.group(1)), int(m.group(2))
    m = re.search(r'受影响帧:\s*(\d+)（上行=(\d+)\s+下行=(\d+)）', section)
    if m:
        x.affected_frames, x.affected_uplink_frames, x.affected_downlink_frames = map(
            int, m.groups())
    else:
        x.affected_frames = search_int(section, r'受影响帧:\s*(\d+)')

    m = re.search(r'通过率=([\d.]+)%', section)
    if m:
        x.delivery_pct = float(m.group(1))
    # GUI acceptance is intentionally based on the measured post-despread,
    # pre-error-correction BER.  Residual BER and delivery remain evidence,
    # but cannot make the formal BER criterion pass on their own.
    if x.measured_ber is not None:
        x.overall_pass = x.measured_ber <= 1e-3
    m = re.search(r'DSSS扩频因子=(\d+)，处理增益=([\d.]+)\s*dB', section)
    if m:
        x.dsss_factor, x.processing_gain_db = int(m.group(1)), float(m.group(2))
    else:
        ds = extract_section(text, 'DSSS扩频统计')
        m = re.search(r'扩频因子=(\d+)，处理增益=([\d.]+)\s*dB', ds)
        if m:
            x.dsss_factor, x.processing_gain_db = int(m.group(1)), float(m.group(2))
    return x


def validate_formal_main_log(path: Path) -> list[str]:
    """Compare the formal command contract with the detailed runtime log."""
    text = Path(path).read_text(encoding='utf-8', errors='replace')
    checks = (
        (r'节点:\s*240\s+UAV', 'UAV数量不是240'),
        (r'无线后端请求/实际:\s*spectrum/ns-3 Spectrum/NetDevice', '未使用ns-3 Spectrum后端'),
        (r'Spectrum传播模式:\s*targeted', 'Spectrum传播模式不是targeted'),
        (r'业务路径比例:\s*UAV→中心\s*30\.0%\s*\|\s*UAV→中心→UAV\s*70\.0%', '业务比例不是30/70'),
        (r'轻量DQN中心调度:\s*启用\s*\|\s*模式=inference\b.*epsilon=0\.0000', 'DQN不是冻结推理/epsilon=0'),
        (r'DQN模型:\s*加载=是\s+保存=否\s+路径=', 'DQN模型加载/保存开关不一致'),
        (r'\[DQN_ACCEPTANCE\]\s+mode=inference\s+pass=true\b.*load=1/1', 'DQN模型未严格加载通过'),
        (r'AI干扰检测:\s*启用\b.*规则兜底=启用', 'AI干扰检测或规则兜底未启用'),
        (r'AI状态:\s*启用\s*\|\s*模型:\s*已加载', 'AI模型未加载'),
        (r'DSSS扩频:\s*启用\s*\|\s*扩频因子=8\b.*模式=AI检测自适应', 'DSSS未按AI检测自适应模式启用'),
        (r'抗干扰资源联动:\s*启用', '抗干扰资源联动未启用'),
        (r'双超算中心热备:\s*启用\b.*failover=启用', '双中心/故障切换未启用'),
        (r'中心干扰切换专项:\s*启用\s*\|\s*窗口=7\.000~7\.200s\s*\|\s*连续确认=3\s*\|\s*接管准备=20\.0ms', '中心干扰切换配置不一致'),
        (r'0 dB干扰BER专项:\s*禁用', '正式主场景不应启用BER专项'),
        (r'功率域NOMA:\s*启用', 'NOMA未启用'),
        (r'Massive-MIMO空间复用:\s*启用', 'MIMO未启用'),
        (r'预测式链路自愈:\s*启用\b.*压力场景=禁用', '预测自愈/压力场景配置不一致'),
        (r'剩余时延预算保护:\s*启用', '时延保护未启用'),
        (r'中心下行调度:\s*EDF', 'EDF未启用'),
        (r'重复码编码:\s*启用\s*\|\s*冗余策略:\s*adaptive', '自适应重复编码未启用'),
        (r'级联编码\(CRC\+比特级重复码\):\s*启用', '级联编码未启用'),
        (r'评估开关:\s*关键任务预留=启用\s+MCS自适应=启用\s+动态功率=启用', '关键预留/MCS/动态功率配置不一致'),
    )
    errors = [message for pattern, message in checks
              if re.search(pattern, text, re.MULTILINE) is None]
    dqn_path = str((PROJECT / 'models' / 'dqn_normal_seed12345.model').resolve())
    ai_path = str((PROJECT / 'models' / 'ai_interference_mlp.model').resolve())
    normalized = text.replace('\\', '/')
    for label, expected in (('DQN', dqn_path), ('AI', ai_path)):
        if str(Path(expected)).replace('\\', '/') not in normalized:
            errors.append(f'{label}模型日志路径不是预期绝对路径')
    return errors


def validate_runtime_parameter_log(path: Path, expected: dict[str, str]) -> list[str]:
    """Verify that a GUI parameter snapshot reached the simulator.

    The formal validator above checks the fixed acceptance profile.  This
    validator is deliberately separate: a user may edit the visible fields
    (or any advanced field) and run a two-stage test, in which case silently
    replacing the snapshot with the fixed 10-second profile would be wrong.
    """
    text = Path(path).read_text(encoding='utf-8', errors='replace')
    errors: list[str] = []

    def check_text(pattern: str, wanted: str, label: str) -> None:
        match = re.search(pattern, text, re.MULTILINE)
        if match is None:
            errors.append(f'{label}未写入运行LOG')
        elif match.group(1) != wanted:
            errors.append(f'{label}期望{wanted}，实际{match.group(1)}')

    def check_float(pattern: str, key: str, label: str, tolerance: float = 1e-9) -> None:
        match = re.search(pattern, text, re.MULTILINE)
        if match is None:
            errors.append(f'{label}未写入运行LOG')
            return
        actual = float(match.group(1))
        wanted = float(expected[key])
        if abs(actual - wanted) > tolerance * max(1.0, abs(wanted)):
            errors.append(f'{label}期望{wanted:g}，实际{actual:g}')

    check_text(r'实验场景:\s*([^|\r\n]+?)\s*\|', expected['scenarioName'], '场景名称')
    check_text(r'节点:\s*(\d+)\s+UAV', str(int(expected['nUavs'])), 'UAV数量')
    check_float(r'仿真时间:\s*([\d.]+)\s*s', 'simTime', '仿真时长')
    check_float(r'maxDrainTime:\s*([\d.]+)\s*s', 'maxDrainTime', '最大排空时长')
    check_text(r'随机种子:\s*(\d+)', str(int(expected['seed'])), '随机种子')
    check_float(r'\[DEBUG\]\s+g_errorRate=([\d.eE+-]+)', 'errorRate', '基础误码率', 1e-7)

    ratio = re.search(r'业务路径比例:\s*UAV→中心\s*([\d.]+)%', text)
    if ratio is None:
        errors.append('中心业务比例未写入运行LOG')
    else:
        actual_ratio = float(ratio.group(1)) / 100.0
        wanted_ratio = float(expected['centerTrafficRatio'])
        if abs(actual_ratio - wanted_ratio) > 5e-4:
            errors.append(f'中心业务比例期望{wanted_ratio:g}，实际{actual_ratio:g}')

    requested_radio = re.search(r'无线后端请求/实际:\s*([^/\s]+)', text)
    if requested_radio is None:
        errors.append('无线后端请求未写入运行LOG')
    elif requested_radio.group(1) != expected['radioMode']:
        errors.append(
            f'无线后端期望{expected["radioMode"]}，实际{requested_radio.group(1)}')

    switch_checks = (
        ('enableDqn', r'轻量DQN中心调度:\s*(启用|禁用)', 'DQN开关'),
        ('enableAiInterference', r'AI干扰检测:\s*(启用|禁用)', 'AI干扰检测开关'),
        ('enableDsss', r'DSSS扩频:\s*(启用|禁用)', 'DSSS开关'),
        ('enableInterferenceBer', r'0 dB干扰BER专项:\s*(启用|禁用)', 'BER专项开关'),
        ('enableMimo', r'Massive-MIMO空间复用:\s*(启用|禁用)', 'MIMO开关'),
        ('enableNoma', r'功率域NOMA:\s*(启用|禁用)', 'NOMA开关'),
        ('enableDualSupercomputing', r'双超算中心热备:\s*(启用|禁用)', '双中心开关'),
    )
    for key, pattern, label in switch_checks:
        wanted = '启用' if expected[key] == '1' else '禁用'
        check_text(pattern, wanted, label)

    if expected['enableDqn'] == '1':
        check_text(
            r'轻量DQN中心调度:\s*(?:启用|禁用)\s*\|\s*模式=([a-zA-Z_]+)',
            expected['dqnMode'], 'DQN模式')

    normalized = text.replace('\\', '/')
    for enabled_key, path_key, label in (
            ('enableDqn', 'dqnModelPath', 'DQN模型'),
            ('enableAiInterference', 'aiInterferenceModelPath', 'AI模型')):
        if expected[enabled_key] == '1':
            wanted_path = str(Path(expected[path_key]).resolve()).replace('\\', '/')
            if wanted_path not in normalized:
                errors.append(f'{label}运行路径不是界面指定的绝对路径')
    return errors


def parse_progress_samples(text: str) -> list[ProgressSample]:
    samples: list[ProgressSample] = []
    for line in text.splitlines():
        m = re.search(
            r'\[([\d.]+)s\]\s+已接入:(\d+)/(\d+)\s+DATA发送:(\d+)\s+DATA接收:(\d+)',
            line,
        )
        if m:
            samples.append(ProgressSample(float(m.group(1)), int(m.group(2)), int(m.group(3)), int(m.group(4)), int(m.group(5))))
            continue
        m = re.search(
            r'进度\s+([\d.]+)s/[\d.]+s\s*\|\s*接入\s*(\d+)/(\d+)\s*\|\s*发送/接收\s*(\d+)/(\d+)',
            line,
        )
        if m:
            samples.append(ProgressSample(float(m.group(1)), int(m.group(2)), int(m.group(3)), int(m.group(4)), int(m.group(5))))
    return samples


TASK_NAME = {0: '侦察', 1: '监视', 2: '指控', 3: '普通'}
BAND_NAME = {0: 'Sub-6GHz', 1: 'mmWave', 2: 'THz'}
POWER_NAME = {0: 'Low', 1: 'Med', 2: 'High', 3: 'Max'}
RESOURCE_CLASS_NAME = {0: '普通', 1: '侦察', 2: '监视', 3: '指控'}


def parse_node_state_marker(line: str):
    """Parse lightweight simulator-to-GUI per-node resource snapshots.

    Expected line:
    [NODE_STATE] t=4.000000s Node 17 band=0 channel=3 mcs=5 power=2 task=1 slots=4 class=2 changed=1
    """
    m = re.search(
        r'\[NODE_STATE\]\s+t=([\d.]+)s\s+Node\s+(\d+)\s+'
        r'band=(\d+)\s+channel=(\d+)\s+mcs=(\d+)\s+'
        r'power=(\d+)\s+task=(\d+)\s+slots=(\d+)'
        r'(?:\s+class=(\d+))?'
        r'(?:\s+changed=(\d+))?'
        r'(?:\s+x=([-+\d.eE]+)\s+y=([-+\d.eE]+)\s+z=([-+\d.eE]+)'
        r'\s+distance=([-+\d.eE]+)\s+speed=([-+\d.eE]+))?',
        line,
    )
    if not m:
        return None
    band_i, power_i, task_i = int(m.group(3)), int(m.group(6)), int(m.group(7))
    cls_i = int(m.group(9)) if m.group(9) is not None else None
    result = {
        'time': float(m.group(1)),
        'node_id': int(m.group(2)),
        'band': BAND_NAME.get(band_i, f'Band-{band_i}'),
        'channel': f'ch{int(m.group(4))}',
        'mcs': str(int(m.group(5))),
        'power': POWER_NAME.get(power_i, str(power_i)),
        'task': TASK_NAME.get(task_i, str(task_i)),
        'slots': str(int(m.group(8))),
        'resource_class': RESOURCE_CLASS_NAME.get(cls_i, str(cls_i)) if cls_i is not None else '—',
        'changed': (bool(int(m.group(10))) if m.group(10) is not None else None),
    }
    if m.group(11) is not None:
        result.update(
            x_m=float(m.group(11)), y_m=float(m.group(12)),
            z_m=float(m.group(13)), distance_m=float(m.group(14)),
            speed_mps=float(m.group(15)))
    return result


def parse_mobility_node_marker(line: str):
    """Parse sampled ground-truth positions emitted by the simulator."""
    m = re.search(
        r'\[MOBILITY NODE\]\s+t=([\d.]+)s\s+Node\s+(\d+)\s+'
        r'x/y/z=([-+\d.eE]+)/([-+\d.eE]+)/([-+\d.eE]+)\s+m\s+'
        r'distance=([-+\d.eE]+)\s+m\s+speed=([-+\d.eE]+)\s+m/s',
        line,
    )
    if not m:
        return None
    return {
        'time': float(m.group(1)), 'node_id': int(m.group(2)),
        'x_m': float(m.group(3)), 'y_m': float(m.group(4)),
        'z_m': float(m.group(5)), 'distance_m': float(m.group(6)),
        'speed_mps': float(m.group(7)),
    }


def parse_nodes_and_events(text: str) -> tuple[dict[int, NodeState], list[TimelineEvent]]:
    nodes: dict[int, NodeState] = {}
    events: list[TimelineEvent] = []
    current_time: float | None = None

    def node_state(n: int) -> NodeState:
        if n not in nodes:
            nodes[n] = NodeState(n)
        return nodes[n]

    for idx, line in enumerate(text.splitlines(), start=1):
        tm = re.search(r'^\[([\d.]+)s\]', line)
        if tm:
            current_time = float(tm.group(1))
        tm = re.search(r'进度\s+([\d.]+)s/', line)
        if tm:
            current_time = float(tm.group(1))

        marker = parse_node_state_marker(line)
        if marker is not None:
            st = node_state(marker['node_id'])
            old_sig = (st.band, st.channel, st.mcs, st.power, st.task, st.slots, st.resource_class)
            had_state = st.band != '未知' or str(st.channel).startswith('ch')
            new_sig = (marker['band'], marker['channel'], marker['mcs'], marker['power'], marker['task'], marker['slots'], marker['resource_class'])
            source_changed = marker.get('changed')
            changed_now = bool(source_changed) if source_changed is not None else (had_state and new_sig != old_sig)
            if changed_now:
                st.state_changed = True
                st.change_count += 1
                st.last_change_time = marker['time']
            st.band = marker['band']
            st.channel = marker['channel']
            st.mcs = marker['mcs']
            st.power = marker['power']
            st.task = marker['task']
            st.slots = marker['slots']
            st.resource_class = marker['resource_class']
            st.last_event = line.strip()
            st.line_no = idx

        node_match = re.search(r'Node\s+(\d+)', line)
        n = int(node_match.group(1)) if node_match else None
        st = node_state(n) if n is not None else None

        m = re.search(r'Node\s+(\d+).*?(?:低SNR状态|持续低SNR|SNR恢复):\s*([\d.]+)dB', line)
        if m:
            st = node_state(int(m.group(1)))
            st.snr_db = float(m.group(2)); st.line_no = idx; st.last_event = line.strip()
            st.low_snr = '恢复' not in line

        m = re.search(r'自愈触发\]\s*Node\s+(\d+)\s+干扰类型:([^\s]+)\s+等级:([^\s]+)', line)
        if m:
            st = node_state(int(m.group(1)))
            st.interference = m.group(2); st.risk_level = m.group(3); st.healing = '已触发'; st.last_event = line.strip(); st.line_no = idx
            events.append(TimelineEvent(current_time, '预测自愈', f'Node {st.node_id}', line.strip(), idx))
            continue

        m = re.search(r'自愈执行\]\s*Node\s+(\d+)\s+频段切换为([^\s]+)', line)
        if m:
            st = node_state(int(m.group(1)))
            st.band = m.group(2); st.healing = '执行中'; st.last_event = line.strip(); st.line_no = idx
            events.append(TimelineEvent(current_time, '频段切换', f'Node {st.node_id}', line.strip(), idx))
            continue

        m = re.search(r'自愈成功\]\s*Node\s+(\d+)', line)
        if m:
            st = node_state(int(m.group(1)))
            st.healing = '成功'; st.last_event = line.strip(); st.line_no = idx; st.low_snr = False
            events.append(TimelineEvent(current_time, '自愈成功', f'Node {st.node_id}', line.strip(), idx))
            continue

        if '[负荷突变测试]' in line:
            events.append(TimelineEvent(current_time, '负荷突变', '系统', line.strip(), idx))
        elif '[测试]' in line and '任务切换' in line:
            events.append(TimelineEvent(current_time, '任务切换', '系统', line.strip(), idx))
        elif '[双超算中心]' in line and ('切换' in line or '接管' in line):
            events.append(TimelineEvent(current_time, '双中心', 'Center', line.strip(), idx))
        elif '0 dB干扰BER专项' in line and '启用' in line:
            events.append(TimelineEvent(None, 'BER配置', '系统', line.strip(), idx))
        elif '[CLUSP]' in line and ('FAIL' in line or '失败' in line):
            events.append(TimelineEvent(current_time, '验收异常', '系统', line.strip(), idx))
    return nodes, events


def classify_log_line(line: str) -> str:
    s = line.lower()
    if '[clusp]' in s:
        return 'CLUSP摘要'
    if 'mimo' in s:
        return 'MIMO'
    if 'noma' in s:
        return 'NOMA'
    if 'dqn' in s:
        return 'DQN'
    if 'ber' in s or 'dsss' in s:
        return 'BER'
    if '认证' in line or '密钥' in line or '重放' in line or 'hmac' in s or 'chacha' in s or '解密' in line:
        return '安全'
    if '自愈' in line or '预测' in line or '低snr' in s:
        return '预测自愈'
    if '双超算' in line or 'center-a' in s or 'center-b' in s or 'failover' in s:
        return '双中心'
    if '导航' in line:
        return '导航修正'
    if '时延' in line or '延时' in line or '>100' in line:
        return '时延'
    if '接入' in line or 'access' in s:
        return '接入'
    if 'crc' in s or 'error' in s or '失败' in line or 'fail' in s:
        return 'CRC/错误'
    return '其他'


class HoverTip:
    """Small delayed hover hint for Tk/ttk widgets."""
    def __init__(self, widget: tk.Widget, text: str, delay_ms: int = 450):
        self.widget = widget
        self.text = text
        self.delay_ms = delay_ms
        self._after_id: str | None = None
        self._tip: tk.Toplevel | None = None
        widget.bind('<Enter>', self._schedule, add='+')
        widget.bind('<Leave>', self._hide, add='+')
        widget.bind('<ButtonPress>', self._hide, add='+')

    def _schedule(self, _event=None) -> None:
        self._cancel()
        self._after_id = self.widget.after(self.delay_ms, self._show)

    def _cancel(self) -> None:
        if self._after_id is not None:
            try:
                self.widget.after_cancel(self._after_id)
            except tk.TclError:
                pass
            self._after_id = None

    def _show(self) -> None:
        self._after_id = None
        if self._tip is not None or not self.text:
            return
        tip = tk.Toplevel(self.widget)
        tip.wm_overrideredirect(True)
        tip.attributes('-topmost', True)
        x = self.widget.winfo_pointerx() + 14
        y = self.widget.winfo_pointery() + 16
        tip.wm_geometry(f'+{x}+{y}')
        label = tk.Label(
            tip, text=self.text, justify='left', anchor='w', wraplength=520,
            bg='#fffbea', fg=TEXT, relief='solid', bd=1,
            font=('Sans', 9), padx=9, pady=7,
        )
        label.pack()
        self._tip = tip

    def _hide(self, _event=None) -> None:
        self._cancel()
        if self._tip is not None:
            try:
                self._tip.destroy()
            except tk.TclError:
                pass
            self._tip = None


class MetricCard:
    def __init__(self, parent: tk.Widget, title: str, target: str, row: int, col: int,
                 method_key: str | None = None):
        self.frame = tk.Frame(parent, bd=1, relief='solid', bg=WAIT_BG, highlightbackground=BORDER, cursor='hand2' if method_key else '')
        self.frame.grid(row=row, column=col, padx=5, pady=5, sticky='nsew')
        title_text = f'{title}  ⓘ' if method_key else title
        self.title = tk.Label(self.frame, text=title_text, font=('Sans', 10, 'bold'), bg=WAIT_BG, fg=WAIT_FG)
        self.title.pack(anchor='w', padx=10, pady=(8, 1))
        self.value = tk.Label(self.frame, text='未测试', font=('Sans', 15, 'bold'), bg=WAIT_BG, fg=WAIT_FG)
        self.value.pack(anchor='w', padx=10, pady=1)
        self.target = tk.Label(self.frame, text=target, font=('Sans', 9), bg=WAIT_BG, fg=MUTED)
        self.target.pack(anchor='w', padx=10, pady=(1, 8))
        self.method_key = method_key
        if method_key and method_key in METRIC_METHODS:
            info = METRIC_METHODS[method_key]
            hover = f"{info['summary']}\n\n测试：{info['method']}\n门限：{info['threshold']}\n\n点击查看完整测试方法。"
            self._tips = [HoverTip(w, hover) for w in (self.frame, self.title, self.value, self.target)]
            for w in (self.frame, self.title, self.value, self.target):
                w.configure(cursor='hand2')
                w.bind('<Button-1>', self._show_method, add='+')
        else:
            self._tips = []

    def _show_method(self, _event=None) -> None:
        if not self.method_key or self.method_key not in METRIC_METHODS:
            return
        info = METRIC_METHODS[self.method_key]
        text = (
            f"{info['summary']}\n\n"
            f"测试方法：\n{info['method']}\n\n"
            f"计算/统计口径：\n{info['formula']}\n\n"
            f"验收/观察门限：\n{info['threshold']}\n\n"
            f"数据来源：\n{info['source']}"
        )
        messagebox.showinfo(info['title'], text, parent=self.frame.winfo_toplevel())

    def set(self, value: str, state: str = 'wait') -> None:
        bg, fg = {
            'pass': (PASS_BG, PASS_FG), 'fail': (FAIL_BG, FAIL_FG),
            'run': (RUN_BG, RUN_FG), 'warn': (WARN_BG, WARN_FG),
            'wait': (WAIT_BG, WAIT_FG),
        }[state]
        for w in (self.frame, self.title, self.value, self.target):
            w.configure(bg=bg)
        self.title.configure(fg=fg)
        self.value.configure(fg=fg, text=value)
        self.target.configure(fg=MUTED)


class UTCGui(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title('CLUSP 集中式无人机集群通信仿真与验收平台')
        self.geometry('1740x960')
        self.minsize(1360, 780)
        self.configure(bg=BG)

        RESULT_ROOT.mkdir(parents=True, exist_ok=True)
        CONFIG_DIR.mkdir(parents=True, exist_ok=True)

        self.events = queue.Queue()
        self.current_proc: subprocess.Popen | None = None
        self.running = False
        self.run_started_wall: float | None = None
        self.current_detail_log: Path | None = None
        self.current_console_log: Path | None = None
        self.current_log_source: Path | None = None

        self.main_metrics = MainMetrics()
        self.ber_metrics = BerMetrics()
        self.node_states: dict[int, NodeState] = {}
        self.timeline_events: list[TimelineEvent] = []
        self.progress_samples: list[ProgressSample] = []
        self.log_records: list[str] = []
        self.search_hits: list[str] = []
        self.search_hit_index = -1
        self.selected_node: int | None = None
        self.capacity_rows: list[dict[str, str]] = []
        self.last_progress = {'time': 0.0, 'joined': 0, 'total': 0, 'sent': 0, 'recv': 0}
        self.live_throughput_mbps: float | None = None
        self.live_loss_pct: float | None = None
        self.parameter_vars: dict[str, tk.StringVar] = {}
        self._parameter_baseline: dict[str, str] = {}
        self._applying_preset = False
        # Node IDs whose ORIGINAL UAV glyph is temporarily flashing yellow.
        # Wall-clock time is used deliberately: this is a presentation effect,
        # not simulator state and it never feeds back into ns-3.
        self.node_blink_until: dict[int, float] = {}
        # Live NODE_STATE can arrive much faster than Tk can repaint a dense
        # 400-UAV canvas.  Keep simulator ingestion independent from rendering:
        # events update in-memory state immediately, while expensive canvas/tree
        # refreshes are coalesced and rate-limited on the Tk thread.
        self._topology_dirty = False
        self._selected_detail_dirty = False
        self._last_topology_draw_wall = 0.0
        self._last_node_detail_draw_wall = 0.0

        self._setup_style()
        self._build_ui()
        self._apply_preset('240架全功能最终验收', announce=False)
        self._load_capacity_comparison()
        self._try_load_reference_240()
        self._refresh_all()
        self.after(100, self._poll_events)
        self.after(500, self._tick_wall_clock)

    # ------------------------------------------------------------------
    # UI construction
    # ------------------------------------------------------------------
    def _setup_style(self) -> None:
        style = ttk.Style(self)
        try:
            style.theme_use('clam')
        except tk.TclError:
            pass
        style.configure('TFrame', background=BG)
        style.configure('Panel.TFrame', background=PANEL)
        style.configure('TLabelframe', background=BG)
        style.configure('TLabelframe.Label', background=BG, foreground=TEXT, font=('Sans', 10, 'bold'))
        style.configure('TLabel', background=BG, foreground=TEXT)
        style.configure('Header.TLabel', background=HEADER, foreground='white', font=('Sans', 16, 'bold'))
        style.configure('SubHeader.TLabel', background=HEADER, foreground='#dce4ea', font=('Sans', 9))
        style.configure('Treeview', rowheight=25, font=('Sans', 9))
        style.configure('Treeview.Heading', font=('Sans', 9, 'bold'))
        style.configure('TNotebook.Tab', padding=(12, 6))

    def _build_ui(self) -> None:
        header = tk.Frame(self, bg=HEADER, height=58)
        header.pack(fill='x')
        tk.Label(header, text='CLUSP  集中式大规模异构无人机集群通信原型仿真系统', bg=HEADER, fg='white', font=('Sans', 16, 'bold')).pack(side='left', padx=16, pady=11)
        self.overall_label = tk.Label(header, text='最终验收：待测试', bg=HEADER, fg='#f5f5f5', font=('Sans', 12, 'bold'))
        self.overall_label.pack(side='right', padx=18)

        self._build_config_bar()

        self.notebook = ttk.Notebook(self)
        self.notebook.pack(fill='both', expand=True, padx=10, pady=(3, 5))

        self.monitor_tab = ttk.Frame(self.notebook)
        self.details_tab = ttk.Frame(self.notebook)
        self.log_tab = ttk.Frame(self.notebook)
        self.trend_tab = ttk.Frame(self.notebook)
        self.timeline_tab = ttk.Frame(self.notebook)
        self.compare_tab = ttk.Frame(self.notebook)
        self.acceptance_tab = ttk.Frame(self.notebook)

        self.notebook.add(self.monitor_tab, text='运行监控')
        self.notebook.add(self.details_tab, text='详细指标')
        self.notebook.add(self.log_tab, text='日志检索')
        self.notebook.add(self.trend_tab, text='趋势分析')
        self.notebook.add(self.timeline_tab, text='事件时间轴')
        self.notebook.add(self.compare_tab, text='容量对比')
        self.notebook.add(self.acceptance_tab, text='最终验收')

        self._build_monitor_tab()
        self._build_details_tab()
        self._build_log_tab()
        self._build_trend_tab()
        self._build_timeline_tab()
        self._build_compare_tab()
        self._build_acceptance_tab()
        self._build_status_bar()

    def _build_config_bar(self) -> None:
        box = ttk.LabelFrame(self, text='运行配置 / 场景预设')
        box.pack(fill='x', padx=10, pady=(8, 4))
        for c in range(19):
            box.columnconfigure(c, weight=0)
        box.columnconfigure(18, weight=1)

        self.parameter_vars = {
            spec.name: tk.StringVar(value=spec.default)
            for spec in PARAMETER_SPECS
        }

        ttk.Label(box, text='场景').grid(row=0, column=0, padx=(8, 3), pady=5)
        self.preset_var = tk.StringVar(value='240架全功能最终验收')
        preset = ttk.Combobox(box, textvariable=self.preset_var, values=list(SCENE_PRESETS), state='readonly', width=20)
        preset.grid(row=0, column=1, padx=3, pady=5)
        preset.bind('<<ComboboxSelected>>', lambda _e: self._apply_preset(self.preset_var.get()))

        ttk.Label(box, text='UAV').grid(row=0, column=2, padx=(9, 3))
        self.n_var = self.parameter_vars['nUavs']
        ttk.Spinbox(box, from_=1, to=1000, increment=10, textvariable=self.n_var, width=7).grid(row=0, column=3, padx=3)

        ttk.Label(box, text='业务时长(s)').grid(row=0, column=4, padx=(9, 3))
        self.sim_var = self.parameter_vars['simTime']
        ttk.Spinbox(box, from_=1, to=3600, textvariable=self.sim_var, width=7).grid(row=0, column=5, padx=3)

        ttk.Label(box, text='Seed').grid(row=0, column=6, padx=(9, 3))
        self.seed_var = self.parameter_vars['seed']
        ttk.Entry(box, textvariable=self.seed_var, width=9).grid(row=0, column=7, padx=3)

        ttk.Label(box, text='errorRate').grid(row=0, column=8, padx=(9, 3))
        self.error_rate_var = self.parameter_vars['errorRate']
        ttk.Spinbox(box, from_=0.0, to=1.0, increment=0.001, textvariable=self.error_rate_var, width=8).grid(row=0, column=9, padx=3)

        ttk.Label(box, text='中心比例').grid(row=0, column=10, padx=(9, 3))
        self.center_ratio_var = self.parameter_vars['centerTrafficRatio']
        ttk.Spinbox(box, from_=0.0, to=1.0, increment=0.05, textvariable=self.center_ratio_var, width=7).grid(row=0, column=11, padx=3)

        ttk.Label(box, text='调度').grid(row=0, column=12, padx=(9, 3))
        self.scheduler_var = tk.StringVar(value='DQN冻结推理')
        scheduler = ttk.Combobox(
            box, textvariable=self.scheduler_var,
            values=['DQN训练', 'DQN冻结推理', 'Rule规则基线'],
            state='readonly', width=13)
        scheduler.grid(row=0, column=13, padx=3)
        scheduler.bind('<<ComboboxSelected>>', self._on_scheduler_selected)

        self.run_scene_btn = ttk.Button(box, text='运行当前场景', command=self.run_scene)
        self.run_scene_btn.grid(row=0, column=14, padx=(10, 3))
        self.run_all_btn = ttk.Button(box, text='两阶段最终验收', command=self.run_all)
        self.run_all_btn.grid(row=0, column=15, padx=3)
        HoverTip(
            self.run_all_btn,
            '两个阶段均使用当前UAV、仿真时长、Seed、中心比例和无线模式；主阶段还使用当前全部参数。',
        )
        self.run_ber_btn = ttk.Button(box, text='0 dB专项验收', command=self.run_ber)
        self.run_ber_btn.grid(row=0, column=16, padx=3)
        HoverTip(
            self.run_ber_btn,
            '单独运行0 dB干扰BER专项；使用当前UAV、仿真时长、Seed、中心比例和无线模式。',
        )
        self.stop_btn = ttk.Button(box, text='停止', command=self.stop_run, state='disabled')
        self.stop_btn.grid(row=0, column=17, padx=3)

        self.preset_desc = ttk.Label(box, text='', foreground=MUTED)
        self.preset_desc.grid(row=1, column=0, columnspan=12, padx=8, pady=(0, 6), sticky='w')
        self.modified_label = ttk.Label(box, text='参数：预设原值', foreground=PASS_FG)
        self.modified_label.grid(row=1, column=12, padx=5, sticky='w')

        actions = ttk.Frame(box)
        actions.grid(row=1, column=13, columnspan=6, padx=4, pady=(0, 5), sticky='e')
        ttk.Button(
            actions,
            text=f'高级参数({len(PARAMETER_SPECS)})',
            command=self.open_advanced_parameters,
        ).pack(side='left', padx=2)
        ttk.Button(actions, text='命令预览', command=self.show_command_preview).pack(side='left', padx=2)
        ttk.Button(actions, text='恢复预设', command=self.restore_current_preset).pack(side='left', padx=2)
        ttk.Button(actions, text='保存配置', command=self.save_config).pack(side='left', padx=2)
        ttk.Button(actions, text='加载配置', command=self.load_config).pack(side='left', padx=2)
        ttk.Button(actions, text='导入LOG', command=self.load_any_log).pack(side='left', padx=2)
        ttk.Button(actions, text='结果目录', command=self.open_results).pack(side='left', padx=2)

        for var in self.parameter_vars.values():
            var.trace_add('write', self._on_parameter_change)

    def _build_monitor_tab(self) -> None:
        pw = ttk.Panedwindow(self.monitor_tab, orient='horizontal')
        pw.pack(fill='both', expand=True, padx=6, pady=6)

        left = ttk.Frame(pw, style='Panel.TFrame')
        right = ttk.Frame(pw, style='Panel.TFrame')
        pw.add(left, weight=3)
        pw.add(right, weight=2)

        topbar = ttk.Frame(left)
        topbar.pack(fill='x', padx=5, pady=5)
        ttk.Label(topbar, text='拓扑显示').pack(side='left')
        self.topology_filter_var = tk.StringVar(value='全部')
        topology_combo = ttk.Combobox(topbar, textvariable=self.topology_filter_var, values=['全部', '异常节点', '自愈节点', '低SNR节点', '仅选中节点'], state='readonly', width=13)
        topology_combo.pack(side='left', padx=5)
        topology_combo.bind('<<ComboboxSelected>>', lambda _e: self._draw_topology())
        ttk.Label(topbar, text='最多显示（≤400）').pack(side='left', padx=(8, 2))
        self.topology_limit_var = tk.IntVar(value=400)
        ttk.Spinbox(topbar, from_=20, to=400, increment=20, textvariable=self.topology_limit_var, width=6, command=self._draw_topology).pack(side='left')
        ttk.Button(topbar, text='刷新拓扑', command=self._draw_topology).pack(side='right')
        ttk.Label(topbar, text='静态展示布局：不使用ns-3真实坐标，不随仿真位置变化', foreground=MUTED).pack(side='right', padx=10)

        self.topology_canvas = tk.Canvas(left, bg='#fbfcfd', highlightthickness=1, highlightbackground=BORDER)
        self.topology_canvas.pack(fill='both', expand=True, padx=5, pady=(0, 5))
        self.topology_canvas.bind('<Configure>', lambda _e: self._draw_topology())

        cards_frame = ttk.LabelFrame(right, text='关键状态（悬停或点击 ⓘ 查看测试方法）')
        cards_frame.pack(fill='x', padx=5, pady=5)
        for c in range(2):
            cards_frame.columnconfigure(c, weight=1)
        self.live_cards = {
            'access': MetricCard(cards_frame, '接入', '当前接入 / 总节点', 0, 0, 'access'),
            'throughput': MetricCard(cards_frame, '吞吐量', '运行中=实时估算；最终≥100 Mbps', 0, 1, 'throughput'),
            'p99': MetricCard(cards_frame, 'P99.99时延', '运行中实时累计统计', 1, 0, 'p99'),
            'latency': MetricCard(cards_frame, '最大时延', '验收门限 ≤100 ms', 1, 1, 'latency'),
            'loss': MetricCard(cards_frame, '未最终送达率', '运行中为估算；最终按生成口径', 2, 0, 'loss'),
            'reallocation': MetricCard(cards_frame, '资源重分配', '验收门限 ≤200 ms', 2, 1, 'reallocation'),
        }

        runtime_box = ttk.LabelFrame(right, text='运行计时')
        runtime_box.pack(fill='x', padx=5, pady=5)
        runtime_inner = ttk.Frame(runtime_box)
        runtime_inner.pack(fill='x', padx=9, pady=7)
        runtime_inner.columnconfigure(0, weight=1)
        runtime_inner.columnconfigure(1, weight=1)
        self.monitor_sim_time = ttk.Label(runtime_inner, text='业务时间：0.0 s', font=('Sans', 11, 'bold'))
        self.monitor_sim_time.grid(row=0, column=0, sticky='w')
        self.monitor_wall_time = ttk.Label(runtime_inner, text='墙钟时间：0.0 s', font=('Sans', 11, 'bold'))
        self.monitor_wall_time.grid(row=0, column=1, sticky='w', padx=(18, 0))
        HoverTip(self.monitor_sim_time, '业务时间只表示业务生成窗口；窗口结束后协议继续排空，完成时同时显示实际仿真结束时间。')
        HoverTip(self.monitor_wall_time, '墙钟时间：程序在真实计算机上实际运行所消耗的时间。运行中实时计时；导入详细LOG时读取“墙钟运行时间”。')

        center_box = ttk.LabelFrame(right, text='中心状态')
        center_box.pack(fill='x', padx=5, pady=5)
        self.center_status_label = ttk.Label(center_box, text='Center-A / Center-B：待解析', font=('Sans', 10, 'bold'))
        self.center_status_label.pack(anchor='w', padx=9, pady=5)
        self.mechanism_status_label = ttk.Label(center_box, text='DQN：待解析 | BER：待解析 | MIMO/NOMA：待解析', foreground=MUTED)
        self.mechanism_status_label.pack(anchor='w', padx=9, pady=(0, 7))

        node_box = ttk.LabelFrame(right, text='UAV节点详情（点击拓扑节点）')
        node_box.pack(fill='both', expand=True, padx=5, pady=5)
        node_head = ttk.Frame(node_box)
        node_head.pack(fill='x', padx=7, pady=5)
        ttk.Label(node_head, text='Node ID').pack(side='left')
        self.node_id_var = tk.StringVar(value='')
        node_entry = ttk.Entry(node_head, textvariable=self.node_id_var, width=8)
        node_entry.pack(side='left', padx=5)
        node_entry.bind('<Return>', lambda _e: self._select_node_from_entry())
        ttk.Button(node_head, text='定位', command=self._select_node_from_entry).pack(side='left')

        self.node_tree = ttk.Treeview(node_box, columns=('field', 'value'), show='headings', height=11)
        self.node_tree.heading('field', text='字段')
        self.node_tree.heading('value', text='当前值 / 日志状态')
        self.node_tree.column('field', width=120, anchor='w')
        self.node_tree.column('value', width=300, anchor='w')
        self.node_tree.pack(fill='both', expand=True, padx=7, pady=(0, 7))

    def _build_details_tab(self) -> None:
        toolbar = ttk.Frame(self.details_tab)
        toolbar.pack(fill='x', padx=7, pady=6)
        ttk.Button(toolbar, text='导入主场景LOG', command=self.load_main_log).pack(side='left', padx=3)
        ttk.Button(toolbar, text='导入0 dB BER LOG', command=self.load_ber_log).pack(side='left', padx=3)
        ttk.Button(toolbar, text='导出验收汇总', command=self.export_summary).pack(side='left', padx=3)
        self.phase_label = ttk.Label(toolbar, text='状态：待运行')
        self.phase_label.pack(side='right', padx=8)

        self.progress = ttk.Progressbar(self.details_tab, maximum=100, mode='determinate')
        self.progress.pack(fill='x', padx=8, pady=(0, 6))

        cols = ('item', 'value', 'target', 'status')
        self.tree = ttk.Treeview(self.details_tab, columns=cols, show='headings')
        for key, title in [('item', '指标'), ('value', '当前值'), ('target', '说明 / 目标'), ('status', '状态')]:
            self.tree.heading(key, text=title)
        self.tree.column('item', width=255, anchor='w')
        self.tree.column('value', width=260, anchor='w')
        self.tree.column('target', width=560, anchor='w')
        self.tree.column('status', width=100, anchor='center')
        self.tree.pack(fill='both', expand=True, padx=8, pady=5)
        self.tree.tag_configure('PASS', background=PASS_BG, foreground=PASS_FG)
        self.tree.tag_configure('FAIL', background=FAIL_BG, foreground=FAIL_FG)
        self.tree.bind('<Double-1>', self._show_detail_method)
        HoverTip(self.tree, '双击最终验收相关指标行，可查看该指标的完整测试方法、统计口径与门限。')

    def _build_log_tab(self) -> None:
        toolbar = ttk.Frame(self.log_tab)
        toolbar.pack(fill='x', padx=6, pady=6)

        ttk.Label(toolbar, text='搜索').pack(side='left')
        self.search_var = tk.StringVar()
        search_entry = ttk.Entry(toolbar, textvariable=self.search_var, width=30)
        search_entry.pack(side='left', padx=4)
        search_entry.bind('<Return>', lambda _e: self.search_next())
        search_entry.bind('<KeyRelease>', lambda _e: self._highlight_search())
        ttk.Button(toolbar, text='上一个', command=self.search_prev).pack(side='left', padx=2)
        ttk.Button(toolbar, text='下一个', command=self.search_next).pack(side='left', padx=2)
        self.search_count_label = ttk.Label(toolbar, text='0 / 0')
        self.search_count_label.pack(side='left', padx=(4, 10))

        ttk.Label(toolbar, text='模块').pack(side='left')
        self.log_module_var = tk.StringVar(value='全部')
        module_combo = ttk.Combobox(toolbar, textvariable=self.log_module_var, values=MODULE_FILTERS, state='readonly', width=12)
        module_combo.pack(side='left', padx=4)
        module_combo.bind('<<ComboboxSelected>>', lambda _e: self._render_log_view())

        self.only_abnormal_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(toolbar, text='仅异常', variable=self.only_abnormal_var, command=self._render_log_view).pack(side='left', padx=5)
        self.regex_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(toolbar, text='正则', variable=self.regex_var, command=self._highlight_search).pack(side='left', padx=5)
        ttk.Button(toolbar, text='清除筛选', command=self._clear_log_filters).pack(side='left', padx=3)
        ttk.Button(toolbar, text='导出当前日志', command=self.export_log_view).pack(side='right', padx=3)
        ttk.Button(toolbar, text='打开详细LOG', command=self.open_current_log).pack(side='right', padx=3)

        text_frame = ttk.Frame(self.log_tab)
        text_frame.pack(fill='both', expand=True, padx=6, pady=(0, 6))
        self.log_text = tk.Text(text_frame, wrap='none', font=('Monospace', 9), undo=False, bg='#fcfcfd', fg=TEXT)
        ys = ttk.Scrollbar(text_frame, orient='vertical', command=self.log_text.yview)
        xs = ttk.Scrollbar(text_frame, orient='horizontal', command=self.log_text.xview)
        self.log_text.configure(yscrollcommand=ys.set, xscrollcommand=xs.set)
        self.log_text.grid(row=0, column=0, sticky='nsew')
        ys.grid(row=0, column=1, sticky='ns')
        xs.grid(row=1, column=0, sticky='ew')
        text_frame.rowconfigure(0, weight=1)
        text_frame.columnconfigure(0, weight=1)
        self.log_text.tag_configure('search_hit', background='#f4e5a7', foreground='#222222')
        self.log_text.tag_configure('search_current', background='#d6c06f', foreground='#111111')
        self.log_text.tag_configure('error_line', foreground='#9b2c2c')
        self.log_text.tag_configure('warn_line', foreground='#8a5b12')
        self.log_text.tag_configure('clusp_line', foreground='#234f6b')

    def _build_trend_tab(self) -> None:
        header = ttk.Frame(self.trend_tab)
        header.pack(fill='x', padx=7, pady=6)
        ttk.Label(header, text='运行趋势来自LOG进度采样；吞吐趋势在解析到平均包长时按接收包增量估算。', foreground=MUTED).pack(side='left')
        ttk.Button(header, text='刷新图表', command=self._refresh_trends).pack(side='right')

        grid = ttk.Frame(self.trend_tab)
        grid.pack(fill='both', expand=True, padx=6, pady=4)
        for r in range(2):
            grid.rowconfigure(r, weight=1)
        for c in range(2):
            grid.columnconfigure(c, weight=1)

        self.trend_canvases: dict[str, tk.Canvas] = {}
        specs = [
            ('traffic', '吞吐 / 接收速率趋势', 0, 0),
            ('loss', '区间送达损失趋势', 0, 1),
            ('access', '接入完成度趋势', 1, 0),
            ('summary', '时延 / 三频段资源分布', 1, 1),
        ]
        for key, title, r, c in specs:
            box = ttk.LabelFrame(grid, text=title)
            box.grid(row=r, column=c, sticky='nsew', padx=5, pady=5)
            canvas = tk.Canvas(box, bg='white', highlightthickness=0)
            canvas.pack(fill='both', expand=True, padx=4, pady=4)
            canvas.bind('<Configure>', lambda _e, k=key: self._draw_trend_canvas(k))
            self.trend_canvases[key] = canvas

    def _build_timeline_tab(self) -> None:
        toolbar = ttk.Frame(self.timeline_tab)
        toolbar.pack(fill='x', padx=7, pady=6)
        ttk.Label(toolbar, text='双击事件可跳到日志对应行。无显式时间戳的事件使用最近一次仿真进度时间。', foreground=MUTED).pack(side='left')
        ttk.Button(toolbar, text='刷新事件', command=self._refresh_timeline).pack(side='right')

        cols = ('time', 'category', 'node', 'event', 'line')
        self.timeline_tree = ttk.Treeview(self.timeline_tab, columns=cols, show='headings')
        for k, t in [('time', '仿真时间'), ('category', '类别'), ('node', '对象'), ('event', '事件'), ('line', 'LOG行')]:
            self.timeline_tree.heading(k, text=t)
        self.timeline_tree.column('time', width=90, anchor='center')
        self.timeline_tree.column('category', width=120, anchor='center')
        self.timeline_tree.column('node', width=100, anchor='center')
        self.timeline_tree.column('event', width=920, anchor='w')
        self.timeline_tree.column('line', width=80, anchor='center')
        self.timeline_tree.pack(fill='both', expand=True, padx=8, pady=(0, 8))
        self.timeline_tree.bind('<Double-1>', self._timeline_jump)

    def _build_compare_tab(self) -> None:
        top = ttk.Frame(self.compare_tab)
        top.pack(fill='x', padx=7, pady=6)
        ttk.Label(top, text='200/300/400为统一容量基线；240为全功能验收场景，配置不同，仅作横向观察，不直接用于容量曲线拟合。', foreground=MUTED).pack(side='left')
        ttk.Button(top, text='重新加载结果', command=self._load_capacity_comparison).pack(side='right')

        pw = ttk.Panedwindow(self.compare_tab, orient='vertical')
        pw.pack(fill='both', expand=True, padx=7, pady=(0, 7))
        table_frame = ttk.Frame(pw)
        chart_frame = ttk.Frame(pw)
        pw.add(table_frame, weight=2)
        pw.add(chart_frame, weight=3)

        cols = ('n', 'type', 'throughput', 'loss', 'p99', 'maxlat', 'over100', 'realloc', 'stable')
        self.compare_tree = ttk.Treeview(table_frame, columns=cols, show='headings', height=6)
        labels = [('n', 'UAV'), ('type', '场景'), ('throughput', '吞吐 Mbps'), ('loss', '未最终送达 %'), ('p99', 'P99.99 ms'), ('maxlat', '最大时延 ms'), ('over100', '>100ms'), ('realloc', '重分配 ms'), ('stable', '稳定判定')]
        for k, t in labels:
            self.compare_tree.heading(k, text=t)
        widths = {'n': 70, 'type': 160, 'throughput': 100, 'loss': 90, 'p99': 90, 'maxlat': 110, 'over100': 90, 'realloc': 110, 'stable': 90}
        for k in cols:
            self.compare_tree.column(k, width=widths[k], anchor='center')
        self.compare_tree.pack(fill='both', expand=True)
        self.compare_tree.tag_configure('PASS', background=PASS_BG)
        self.compare_tree.tag_configure('FAIL', background=FAIL_BG)
        self.compare_tree.tag_configure('REF', background='#edf2f6')

        chart_frame.columnconfigure(0, weight=1)
        chart_frame.columnconfigure(1, weight=1)
        chart_frame.rowconfigure(0, weight=1)
        self.compare_throughput_canvas = tk.Canvas(chart_frame, bg='white', highlightthickness=1, highlightbackground=BORDER)
        self.compare_latency_canvas = tk.Canvas(chart_frame, bg='white', highlightthickness=1, highlightbackground=BORDER)
        self.compare_throughput_canvas.grid(row=0, column=0, sticky='nsew', padx=(0, 4))
        self.compare_latency_canvas.grid(row=0, column=1, sticky='nsew', padx=(4, 0))
        self.compare_throughput_canvas.bind('<Configure>', lambda _e: self._draw_compare_charts())
        self.compare_latency_canvas.bind('<Configure>', lambda _e: self._draw_compare_charts())

    def _build_acceptance_tab(self) -> None:
        top = ttk.Frame(self.acceptance_tab)
        top.pack(fill='x', padx=7, pady=6)
        ttk.Label(top, text='系统六项验收指标：显示实测值、门限和判定。双击指标行查看测试方法。', foreground=MUTED).pack(side='left')
        ttk.Button(top, text='全部测试方法', command=self._show_all_metric_methods).pack(side='right', padx=(4, 0))
        ttk.Button(top, text='导出验收汇总', command=self.export_summary).pack(side='right')

        cols = ('criterion', 'measured', 'threshold', 'status')
        self.acceptance_tree = ttk.Treeview(self.acceptance_tab, columns=cols, show='headings', height=8)
        for k, t in [('criterion', '验收指标'), ('measured', '实测值'), ('threshold', '验收要求'), ('status', '判定')]:
            self.acceptance_tree.heading(k, text=t)
        self.acceptance_tree.column('criterion', width=300, anchor='w')
        self.acceptance_tree.column('measured', width=420, anchor='w')
        self.acceptance_tree.column('threshold', width=360, anchor='w')
        self.acceptance_tree.column('status', width=120, anchor='center')
        self.acceptance_tree.pack(fill='x', padx=8, pady=5)
        self.acceptance_tree.tag_configure('PASS', background=PASS_BG, foreground=PASS_FG)
        self.acceptance_tree.tag_configure('FAIL', background=FAIL_BG, foreground=FAIL_FG)
        self.acceptance_tree.bind('<Double-1>', self._show_acceptance_method)
        HoverTip(self.acceptance_tree, '双击任一验收指标行查看测试方法。')

        extra = ttk.LabelFrame(self.acceptance_tab, text='技术机制与安全补充')
        extra.pack(fill='both', expand=True, padx=8, pady=7)
        self.acceptance_extra = tk.Text(extra, height=12, wrap='word', font=('Monospace', 9), bg='white', fg=TEXT)
        self.acceptance_extra.pack(fill='both', expand=True, padx=7, pady=7)
        self.acceptance_extra.configure(state='disabled')

    def _build_status_bar(self) -> None:
        bar = tk.Frame(self, bg='#dde3e8', bd=1, relief='sunken')
        bar.pack(fill='x', side='bottom')
        self.status_sim = tk.Label(bar, text='业务时间 0.0 s', bg='#dde3e8', fg=TEXT, font=('Sans', 9))
        self.status_sim.pack(side='left', padx=9, pady=3)
        self.status_wall = tk.Label(bar, text='墙钟 0.0 s', bg='#dde3e8', fg=TEXT, font=('Sans', 9))
        self.status_wall.pack(side='left', padx=9)
        self.status_access = tk.Label(bar, text='接入 0/0', bg='#dde3e8', fg=TEXT, font=('Sans', 9))
        self.status_access.pack(side='left', padx=9)
        self.status_packets = tk.Label(bar, text='发送/接收 0/0', bg='#dde3e8', fg=TEXT, font=('Sans', 9))
        self.status_packets.pack(side='left', padx=9)
        self.status_throughput = tk.Label(bar, text='实时吞吐 —', bg='#dde3e8', fg=TEXT, font=('Sans', 9, 'bold'))
        self.status_throughput.pack(side='left', padx=9)
        HoverTip(self.status_throughput, '运行期间依据相邻进度采样的接收包增量估算瞬时吞吐；最终验收值仍以仿真结束后的总吞吐统计为准。')
        self.status_scene = tk.Label(bar, text='场景：—', bg='#dde3e8', fg=MUTED, font=('Sans', 9))
        self.status_scene.pack(side='right', padx=9)

    # ------------------------------------------------------------------
    # Presets / config
    # ------------------------------------------------------------------
    def _snapshot_parameters(self) -> dict[str, str]:
        return {name: var.get().strip() for name, var in self.parameter_vars.items()}

    def _on_parameter_change(self, *_args) -> None:
        if self._applying_preset or not hasattr(self, 'modified_label'):
            return
        changed = [name for name, value in self._snapshot_parameters().items()
                   if self._parameter_baseline.get(name) != value]
        if changed:
            self.modified_label.configure(
                text=f'参数：已修改 {len(changed)} 项', foreground=WARN_FG)
        else:
            self.modified_label.configure(text='参数：预设原值', foreground=PASS_FG)

    def _on_scheduler_selected(self, _event=None) -> None:
        seed = self.parameter_vars['seed'].get().strip() or '12345'
        model = str((PROJECT / 'models' / f'dqn_normal_seed{seed}.model').resolve())
        scheduler = self.scheduler_var.get()
        values: dict[str, str]
        if scheduler == 'DQN训练':
            values = {
                'enableDqn': '1', 'dqnMode': 'train', 'dqnEpsilon': '0.08',
                'dqnSeed': seed, 'dqnLoadModel': '0', 'dqnSaveModel': '1',
                'dqnModelPath': model,
            }
        elif scheduler == 'DQN冻结推理':
            values = {
                'enableDqn': '1', 'dqnMode': 'inference', 'dqnEpsilon': '0',
                'dqnSeed': seed, 'dqnLoadModel': '1', 'dqnSaveModel': '0',
                'dqnModelPath': model,
            }
        else:
            values = {
                'enableDqn': '0', 'dqnMode': 'rule', 'dqnEpsilon': '0',
                'dqnSeed': seed, 'dqnLoadModel': '0', 'dqnSaveModel': '0',
            }
        for name, value in values.items():
            self.parameter_vars[name].set(value)

    def restore_current_preset(self) -> None:
        self._apply_preset(self.preset_var.get())

    def open_advanced_parameters(self) -> None:
        win = tk.Toplevel(self)
        win.title(f'CLUSP 高级参数（{len(PARAMETER_SPECS)}项）')
        win.geometry('1000x700')
        win.minsize(820, 560)
        win.transient(self)

        top = ttk.Frame(win)
        top.pack(fill='x', padx=10, pady=(10, 4))
        ttk.Label(
            top,
            text='所有可编辑仿真参数均来自同一参数表；consoleMode/detailLogPath由GUI内部管理。',
            foreground=MUTED,
        ).pack(side='left')
        ttk.Button(top, text='恢复当前预设', command=self.restore_current_preset).pack(side='right', padx=3)
        ttk.Button(top, text='完整命令预览', command=self.show_command_preview).pack(side='right', padx=3)

        tabs = ttk.Notebook(win)
        tabs.pack(fill='both', expand=True, padx=10, pady=6)
        for group in PARAMETER_GROUP_ORDER:
            page = ttk.Frame(tabs)
            tabs.add(page, text=group)
            specs = [spec for spec in PARAMETER_SPECS if spec.group == group]
            for row, spec in enumerate(specs):
                ttk.Label(page, text=spec.label).grid(
                    row=row, column=0, sticky='e', padx=(14, 7), pady=6)
                var = self.parameter_vars[spec.name]
                if spec.choices:
                    editor = ttk.Combobox(
                        page, textvariable=var, values=spec.choices,
                        state='readonly', width=28)
                else:
                    editor = ttk.Entry(page, textvariable=var, width=66)
                editor.grid(row=row, column=1, sticky='ew', padx=(0, 8), pady=6)
                ttk.Label(page, text=f'--{spec.name}', foreground=MUTED).grid(
                    row=row, column=2, sticky='w', padx=(5, 12), pady=6)
            page.columnconfigure(1, weight=1)

        bottom = ttk.Frame(win)
        bottom.pack(fill='x', padx=10, pady=(0, 10))
        ttk.Label(bottom, textvariable=self.preset_var, foreground=MUTED).pack(side='left')
        ttk.Button(bottom, text='完成', command=win.destroy).pack(side='right')

    def show_command_preview(self) -> None:
        try:
            cmd, _kind = self._scene_command()
            run_spec = cmd[-1].replace(' --', '\n--')
        except Exception as exc:
            messagebox.showerror('配置错误', str(exc)); return
        win = tk.Toplevel(self)
        win.title('CLUSP 完整命令预览')
        win.geometry('1050x720')
        win.transient(self)
        box = tk.Text(win, wrap='none', font=('Consolas', 10), bg='white', fg=TEXT)
        ybar = ttk.Scrollbar(win, orient='vertical', command=box.yview)
        xbar = ttk.Scrollbar(win, orient='horizontal', command=box.xview)
        box.configure(yscrollcommand=ybar.set, xscrollcommand=xbar.set)
        box.grid(row=0, column=0, sticky='nsew')
        ybar.grid(row=0, column=1, sticky='ns')
        xbar.grid(row=1, column=0, sticky='ew')
        win.rowconfigure(0, weight=1); win.columnconfigure(0, weight=1)
        box.insert('1.0', f'{cmd[0]} {cmd[1]} run\n\n{run_spec}\n')
        box.configure(state='disabled')

    def _apply_preset(self, name: str, announce: bool = True) -> None:
        name = OLD_PRESET_ALIASES.get(name, name)
        p = SCENE_PRESETS.get(name)
        if not p:
            return
        self._applying_preset = True
        try:
            self.preset_var.set(name)
            for param_name, value in p['params'].items():
                self.parameter_vars[param_name].set(str(value))
            self.scheduler_var.set(p['scheduler'])
        finally:
            self._applying_preset = False
        self._parameter_baseline = self._snapshot_parameters()
        self._on_parameter_change()
        self.preset_desc.configure(text=p['description'])
        self.status_scene.configure(text=f'场景：{name}')
        if announce:
            self.phase_label.configure(text=f'状态：已应用预设「{name}」')

    def save_config(self) -> None:
        payload = {
            'schema': 'CLUSP-GUI-Config-v2',
            'preset': self.preset_var.get(),
            'scheduler': self.scheduler_var.get(),
            'parameters': self._snapshot_parameters(),
        }
        default = CONFIG_DIR / f'clusp_config_{datetime.now():%Y%m%d_%H%M%S}.json'
        path = filedialog.asksaveasfilename(title='保存CLUSP配置', initialdir=str(CONFIG_DIR), initialfile=default.name, defaultextension='.json', filetypes=[('JSON', '*.json')])
        if not path:
            return
        Path(path).write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding='utf-8')
        messagebox.showinfo('保存完成', path)

    def load_config(self) -> None:
        path = filedialog.askopenfilename(title='加载CLUSP配置', initialdir=str(CONFIG_DIR), filetypes=[('JSON', '*.json'), ('All', '*.*')])
        if not path:
            return
        try:
            d = json.loads(Path(path).read_text(encoding='utf-8'))
            preset_name = OLD_PRESET_ALIASES.get(
                d.get('preset', self.preset_var.get()),
                d.get('preset', self.preset_var.get()))
            if preset_name in SCENE_PRESETS:
                self._apply_preset(preset_name, announce=False)
            self._applying_preset = True
            try:
                params = d.get('parameters')
                if isinstance(params, dict):
                    for name, value in params.items():
                        if name in self.parameter_vars:
                            self.parameter_vars[name].set(str(value))
                else:
                    # Backward compatibility with the original six-field
                    # configuration format.
                    legacy = {
                        'nUavs': d.get('n_uavs'),
                        'simTime': d.get('sim_time'),
                        'seed': d.get('seed'),
                        'errorRate': d.get('error_rate'),
                    }
                    for name, value in legacy.items():
                        if value is not None:
                            self.parameter_vars[name].set(str(value))
                scheduler = d.get('scheduler', self.scheduler_var.get())
                if scheduler == '按预设':
                    scheduler = SCENE_PRESETS.get(preset_name, {}).get(
                        'scheduler', 'Rule规则基线')
                self.scheduler_var.set(scheduler)
            finally:
                self._applying_preset = False
            self._parameter_baseline = self._snapshot_parameters()
            self._on_parameter_change()
            preset = SCENE_PRESETS.get(preset_name)
            self.preset_desc.configure(text=preset['description'] if preset else '自定义配置')
            self.status_scene.configure(text=f'场景：{preset_name}')
            self.phase_label.configure(text=f'状态：已加载配置 {Path(path).name}')
        except Exception as exc:
            messagebox.showerror('加载失败', str(exc))

    def _validated_error_rate(self) -> float:
        try:
            value = float(self.error_rate_var.get().strip())
        except (TypeError, ValueError):
            raise ValueError('errorRate 必须是 0~1 之间的数字，例如 0.01 表示 1%。')
        if not 0.0 <= value <= 1.0:
            raise ValueError('errorRate 必须位于 0~1 之间。')
        return value

    @staticmethod
    def _quote_parameter_value(value: str) -> str:
        return '"' + value.replace('"', '\\"') + '"' if re.search(r'\s', value) else value

    def _validate_parameters(self, params: dict[str, str], *, formal: bool = False) -> None:
        try:
            if int(params['nUavs']) <= 0:
                raise ValueError
        except ValueError:
            raise ValueError('nUavs 必须是正整数。')
        try:
            if float(params['simTime']) <= 0:
                raise ValueError
        except ValueError:
            raise ValueError('业务生成时长 simTime 必须是正数。')
        try:
            if float(params['maxDrainTime']) < 0:
                raise ValueError
        except ValueError:
            raise ValueError('maxDrainTime 必须是不小于0的数字；0表示不限时排空。')
        for name, label in (('errorRate', 'errorRate'),
                            ('centerTrafficRatio', 'centerTrafficRatio')):
            try:
                value = float(params[name])
            except ValueError:
                raise ValueError(f'{label} 必须是0~1之间的数字。')
            if not 0.0 <= value <= 1.0:
                raise ValueError(f'{label} 必须位于0~1之间。')

        if params['distanceModel'] not in {
                'clustered_area', 'uniform_area', 'legacy_buckets',
                'multiband_validation'}:
            raise ValueError('distanceModel 必须是 clustered_area、uniform_area、legacy_buckets 或 multiband_validation。')
        try:
            radius = float(params['scenarioRadiusKm'])
            minimum = float(params['minRadiusKm'])
            sigma = float(params['clusterSigmaKm'])
        except ValueError:
            raise ValueError('场景半径、最小半径和集群标准差必须是数字。')
        if minimum < 0.0 or radius <= minimum:
            raise ValueError('scenarioRadiusKm 必须大于 minRadiusKm，且 minRadiusKm 不能为负数。')
        if sigma <= 0.0:
            raise ValueError('clusterSigmaKm 必须大于 0。')
        if params['distanceModel'] == 'multiband_validation' and radius < 0.80:
            raise ValueError('multiband_validation 要求 scenarioRadiusKm 不小于 0.80 km。')
        if params['positionSeed'].lower() != 'auto':
            try:
                seed = int(params['positionSeed'])
            except ValueError:
                raise ValueError('positionSeed 必须是 auto 或 0~4294967295 的整数。')
            if not 0 <= seed <= 0xffffffff:
                raise ValueError('positionSeed 必须是 auto 或 0~4294967295 的整数。')
        if params['mobilityMode'] not in {'static', 'linear'}:
            raise ValueError('mobilityMode 必须是 static 或 linear。')
        try:
            update_ms = float(params['positionUpdateMs'])
            min_speed = float(params['minSpeedMps'])
            max_speed = float(params['maxSpeedMps'])
        except ValueError:
            raise ValueError('位置更新间隔和速度必须是数字。')
        if update_ms <= 0.0:
            raise ValueError('positionUpdateMs 必须大于 0。')
        if min_speed < 0.0 or max_speed < min_speed:
            raise ValueError('速度必须满足 0 <= minSpeedMps <= maxSpeedMps。')
        if params['mobilitySeed'].lower() != 'auto':
            try:
                mobility_seed = int(params['mobilitySeed'])
            except ValueError:
                raise ValueError('mobilitySeed 必须是 auto 或 0~4294967295 的整数。')
            if not 0 <= mobility_seed <= 0xffffffff:
                raise ValueError('mobilitySeed 必须是 auto 或 0~4294967295 的整数。')
        if params['enableDqn'] == '1' and params['dqnMode'] == 'inference':
            model = Path(params['dqnModelPath']).expanduser()
            if params['dqnLoadModel'] != '1' or not model.is_absolute() or not model.is_file():
                raise FileNotFoundError(f'冻结DQN模型未按绝对路径加载：\n{model}')
        if params['enableAiInterference'] == '1':
            model = Path(params['aiInterferenceModelPath']).expanduser()
            if not model.is_absolute() or not model.is_file():
                raise FileNotFoundError(f'AI干扰检测模型不存在或不是绝对路径：\n{model}')
        if formal and params != FORMAL_240_PARAMETERS:
            raise ValueError('正式主场景参数快照被修改，已阻止非一致配置进入正式验收。')

    def _command_for_parameters(self, params: dict[str, str], *, formal: bool = False) -> list[str]:
        self._validate_parameters(params, formal=formal)
        resolved = dict(params)
        if resolved['positionSeed'].lower() == 'auto':
            resolved['positionSeed'] = resolved['seed']
        if resolved['mobilitySeed'].lower() == 'auto':
            # Mobility follows the effective position seed, exactly as the GUI
            # label promises.  The C++ boundary remains strict and receives an
            # explicit uint32 value rather than a UI-only sentinel.
            resolved['mobilitySeed'] = resolved['positionSeed']
        args: list[str] = []
        for spec in PARAMETER_SPECS:
            value = resolved[spec.name]
            encoded = (_portable_arg_path(Path(value))
                       if spec.name in PARAMETER_PATHS
                       else self._quote_parameter_value(value))
            args.append(f'--{spec.name} {encoded}')
        return _ns3_run_command('scratch/utc-sim ' + ' '.join(args))

    def _scene_command(self) -> tuple[list[str], str]:
        name = self.preset_var.get()
        preset = SCENE_PRESETS.get(name, SCENE_PRESETS['240架全功能最终验收'])
        return self._command_for_parameters(self._snapshot_parameters()), preset['kind']

    def _main_command(self, params: dict[str, str] | None = None) -> list[str]:
        selected = dict(params) if params is not None else self._snapshot_parameters()
        return self._command_for_parameters(
            selected, formal=(selected == FORMAL_240_PARAMETERS))

    def _ber_parameters(self, current: dict[str, str] | None = None) -> dict[str, str]:
        selected = dict(current) if current is not None else self._snapshot_parameters()
        params = dict(BER_0DB_PARAMETERS)
        for name in ('nUavs', 'simTime', 'seed', 'positionSeed',
                      'centerTrafficRatio', 'distanceModel',
                      'scenarioRadiusKm', 'minRadiusKm', 'clusterSigmaKm',
                      'mobilityMode', 'positionUpdateMs',
                      'minSpeedMps', 'maxSpeedMps', 'mobilitySeed',
                      'radioMode',
                     'spectrumPropagationMode'):
            params[name] = selected[name]
        params['interferenceSeed'] = selected['seed']
        if selected == FORMAL_240_PARAMETERS:
            params['scenarioName'] = BER_0DB_PARAMETERS['scenarioName']
        else:
            params['scenarioName'] = selected['scenarioName'] + '_ber_0db'

        # Preserve the formal 6.0~6.1 s window whenever the selected duration
        # permits it.  For shorter exploratory runs, move the same 0 dB event
        # inside the selected duration instead of silently extending simTime.
        sim_time = float(params['simTime'])
        if sim_time <= 0.05:
            raise ValueError('0 dB专项要求 simTime 大于 0.05 秒。')
        if sim_time <= 6.1:
            duration = min(0.1, max(0.01, sim_time * 0.05))
            start = min(sim_time * 0.60, sim_time - duration - 0.01)
            params['interferenceStart'] = f'{max(0.01, start):.6g}'
            params['interferenceDuration'] = f'{duration:.6g}'
        return params

    def _ber_command(self, params: dict[str, str] | None = None) -> list[str]:
        selected = dict(params) if params is not None else self._ber_parameters()
        return self._command_for_parameters(selected)

    # ------------------------------------------------------------------
    # Running / workers
    # ------------------------------------------------------------------
    def run_scene(self) -> None:
        if self.running:
            return
        try:
            cmd, kind = self._scene_command()
        except Exception as exc:
            messagebox.showerror('配置错误', str(exc)); return
        run_dir = RESULT_ROOT / datetime.now().strftime('%Y%m%d_%H%M%S')
        run_dir.mkdir(parents=True, exist_ok=True)
        self._reset_results()
        self._set_running(True)
        self.phase_label.configure(text=f'状态：运行「{self.preset_var.get()}」')
        log_path = run_dir / 'scenario_detail.log'
        threading.Thread(target=self._single_worker, args=(kind, cmd, log_path), daemon=True).start()

    def run_all(self) -> None:
        if self.running:
            return
        try:
            main_params = self._snapshot_parameters()
            ber_params = self._ber_parameters(main_params)
            main_cmd = self._main_command(main_params)
            ber_cmd = self._ber_command(ber_params)
        except Exception as exc:
            messagebox.showerror('配置错误', str(exc)); return
        formal_main = main_params == FORMAL_240_PARAMETERS
        run_dir = RESULT_ROOT / datetime.now().strftime('%Y%m%d_%H%M%S')
        run_dir.mkdir(parents=True, exist_ok=True)
        self._reset_results(); self._set_running(True)
        phase_name = '正式主场景' if formal_main else '当前参数主场景'
        self.phase_label.configure(text=f'状态：两阶段验收 - {phase_name}')
        threading.Thread(
            target=self._run_all_worker,
            args=(main_cmd, ber_cmd, run_dir, main_params, ber_params, formal_main),
            daemon=True,
        ).start()

    def run_ber(self) -> None:
        if self.running:
            return
        try:
            ber_params = self._ber_parameters()
            ber_cmd = self._ber_command(ber_params)
        except Exception as exc:
            messagebox.showerror('配置错误', str(exc)); return
        run_dir = RESULT_ROOT / datetime.now().strftime('%Y%m%d_%H%M%S')
        run_dir.mkdir(parents=True, exist_ok=True)
        self._reset_results(); self._set_running(True)
        self.phase_label.configure(text='状态：0 dB专项验收')
        log_path = run_dir / 'ber_0db_dsss.log'
        threading.Thread(
            target=self._ber_worker,
            args=(ber_cmd, log_path, ber_params),
            daemon=True,
        ).start()

    def _run_all_worker(
            self, main_cmd: list[str], ber_cmd: list[str], run_dir: Path,
            main_params: dict[str, str], ber_params: dict[str, str],
            formal_main: bool) -> None:
        main_log = run_dir / 'main_acceptance.log'
        rc1 = self._execute('main', main_cmd, main_log, main_params)
        if rc1 != 0:
            self.events.put(('done_all', False, f'主场景退出代码 {rc1}', run_dir)); return
        config_errors = validate_runtime_parameter_log(main_log, main_params)
        if formal_main:
            config_errors.extend(validate_formal_main_log(main_log))
        config_errors = list(dict.fromkeys(config_errors))
        if config_errors:
            scope = '正式主场景' if formal_main else '当前参数主场景'
            reason = scope + '配置一致性失败：' + '；'.join(config_errors)
            self.events.put(('log', f'\n[GUI验收失败] {reason}\n'))
            self.events.put(('done_all', False, reason, run_dir)); return
        self.events.put(('phase', '两阶段验收 - 当前时长0 dB BER专项'))
        ber_log = run_dir / 'ber_0db_dsss.log'
        rc2 = self._execute('ber', ber_cmd, ber_log)
        rc2 = self._normalize_ber_result(rc2, ber_log, ber_params)
        self.events.put(('done_all', rc2 == 0, '' if rc2 == 0 else f'BER专项退出代码 {rc2}', run_dir))

    def _ber_worker(
            self, cmd: list[str], log_path: Path,
        expected_params: dict[str, str]) -> None:
        rc = self._execute('ber', cmd, log_path)
        rc = self._normalize_ber_result(rc, log_path, expected_params)
        self.events.put(('done_single', 'ber', rc, log_path))

    def _normalize_ber_result(
            self, rc: int, log_path: Path,
            expected_params: dict[str, str]) -> int:
        """Evaluate the BER stage by its own contract without hiding failures.

        The simulator's generic exit code 5 means that any formal metric failed.
        A BER-only run may therefore return 5 because its auxiliary traffic
        latency exceeded 100 ms even though the 0 dB BER experiment completed
        correctly.  The combined GUI uses latency from the main stage and BER
        from this stage, so only this well-formed, drain-complete BER result is
        normalized.  Crashes, missing logs, drain timeout and BER failure remain
        failures.
        """
        if not log_path.exists():
            return rc if rc != 0 else 998
        errors = validate_runtime_parameter_log(log_path, expected_params)
        if errors:
            self.events.put(('log', '\n[GUI验收失败] 0 dB专项配置一致性失败：' +
                             '；'.join(errors) + '\n'))
            return 997
        ber = parse_ber_log(log_path)
        run = parse_main_log(log_path)
        if rc in (0, 5) and ber.overall_pass is True and run.drain_state == 'COMPLETE':
            if rc == 5:
                self.events.put(('log',
                    '\n[GUI] BER专项本身通过；退出码5来自该专项的非BER辅助指标，'
                    '最终六项中的时延仍以主场景结果判定。\n'))
            return 0
        return rc

    def _single_worker(self, kind: str, cmd: list[str], log_path: Path) -> None:
        self.events.put(('done_single', kind, self._execute(kind, cmd, log_path), log_path))

    def _execute(
            self, kind: str, cmd: list[str], log_path: Path,
            expected_main_params: dict[str, str] | None = None) -> int:
        detail_path = Path(log_path)
        console_path = detail_path.with_name(detail_path.stem + '_console.log')
        detail_path.parent.mkdir(parents=True, exist_ok=True)
        effective_cmd = list(cmd)
        if IS_WINDOWS and effective_cmd and Path(effective_cmd[0]).suffix.lower() == '.exe':
            effective_cmd.extend([
                '--consoleMode', 'concise',
                '--detailLogPath', str(detail_path.resolve()),
            ])
        else:
            effective_cmd[-1] += f' --consoleMode concise --detailLogPath {_portable_arg_path(detail_path)}'
        self.current_detail_log = detail_path
        self.current_console_log = console_path
        self.events.put(('log', '\n$ ' + ' '.join(effective_cmd) + '\n'))
        self.events.put(('log', f'[GUI] 详细LOG: {detail_path}\n[GUI] 精简控制台LOG: {console_path}\n\n'))
        try:
            popen_kwargs = dict(
                cwd=NS3_ROOT,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                encoding='utf-8',
                errors='replace',
                bufsize=1,
                universal_newlines=True,
            )
            if IS_WINDOWS:
                child_env = os.environ.copy()
                runtime_dirs = [
                    str(Path(sys.executable).resolve().parent),
                    str((NS3_ROOT / 'build' / 'lib').resolve()),
                ]
                child_env['PATH'] = os.pathsep.join(
                    runtime_dirs + [child_env.get('PATH', '')])
                popen_kwargs['env'] = child_env
                popen_kwargs['creationflags'] = (
                    subprocess.CREATE_NEW_PROCESS_GROUP |
                    subprocess.CREATE_NO_WINDOW
                )
            else:
                popen_kwargs['start_new_session'] = True
            p = subprocess.Popen(effective_cmd, **popen_kwargs)
            self.current_proc = p
            with console_path.open('w', encoding='utf-8') as f:
                assert p.stdout is not None
                for line in p.stdout:
                    f.write(line); f.flush()
                    # NODE_STATE telemetry can be high-rate.  It is preserved
                    # losslessly in *_console.log, but feeding every telemetry
                    # line into the Tk Text widget duplicates work and can freeze
                    # the UI.  The structured node_state event below is enough
                    # for real-time visualization.
                    if ('[NODE_STATE]' not in line and
                            '[MOBILITY NODE]' not in line):
                        self.events.put(('log', line))
                    self._emit_progress(line, kind)
            rc = p.wait(); self.current_proc = None
            if detail_path.exists():
                main = parse_main_log(detail_path)
                if kind == 'ber':
                    ber = parse_ber_log(detail_path)
                    self.events.put(('ber_metrics', ber))
                else:
                    if kind == 'main':
                        expected = expected_main_params or FORMAL_240_PARAMETERS
                        main.config_errors = validate_runtime_parameter_log(detail_path, expected)
                        if expected == FORMAL_240_PARAMETERS:
                            main.config_errors.extend(validate_formal_main_log(detail_path))
                        main.config_errors = list(dict.fromkeys(main.config_errors))
                        main.config_consistent = not main.config_errors
                    self.events.put(('main_metrics', main))
                self.events.put(('load_detail', detail_path))
            elif rc == 0:
                self.events.put(('log', f'\n[GUI] 运行结束但未找到详细LOG: {detail_path}\n'))
                return 998
            return rc
        except Exception as exc:
            self.events.put(('log', f'\n[运行异常] {exc}\n')); self.current_proc = None
            return 999

    def _emit_progress(self, line: str, kind: str) -> None:
        marker = parse_node_state_marker(line)
        if marker is not None:
            marker['raw'] = line.strip()
            self.events.put(('node_state', marker))

        mobility = parse_mobility_node_marker(line)
        if mobility is not None:
            self.events.put(('mobility_node', mobility))

        # Follow dual-center telemetry while the simulation is running.  The
        # final summary parser also records this state, but waiting for process
        # exit leaves the topology showing Center-A throughout the live run.
        center_state = re.search(
            r'Center-A=ACTIVE,\s*Center-B=STANDBY,\s*epoch=(\d+)', line)
        if center_state:
            self.events.put(('center_state', 'Center-A', int(center_state.group(1))))
        center_state = re.search(
            r'Center-B\s+接管完成：ACTIVE=Center-B，epoch=(\d+)', line)
        if center_state:
            self.events.put(('center_state', 'Center-B', int(center_state.group(1))))

        live_latency = re.search(
            r'\[LIVE_LATENCY\]\s+t=([\d.]+)s\s+p9999=([\d.]+)ms\s+'
            r'max=([\d.]+)ms\s+samples=(\d+)\s+realloc=([\d.]+)ms\s+'
            r'reallocSamples=(\d+)',
            line,
        )
        if live_latency:
            self.events.put((
                'live_latency',
                float(live_latency.group(1)),
                float(live_latency.group(2)),
                float(live_latency.group(3)),
                int(live_latency.group(4)),
                float(live_latency.group(5)),
                int(live_latency.group(6)),
            ))

        m = re.search(r'\[CLUSP\]\s+业务生成结束，正在排空\s+(\d+)\s+个', line)
        if m:
            self.events.put(('progress', 100.0,
                             f'业务窗口结束，正在排空（待处理 {m.group(1)}）',
                             float(self.sim_var.get()), None, None, None, None))
            return
        m = re.search(r'\[CLUSP\]\s+排空\s+([\d.]+)s\s*\|\s*待处理\s+(\d+)', line)
        if m:
            self.events.put(('progress', 100.0,
                             f'排空 {float(m.group(1)):.3f}s，待处理 {m.group(2)}',
                             float(self.sim_var.get()), None, None, None, None))
            return
        m = re.search(r'\[CLUSP\]\s+排空完成\s*\|\s*额外\s+([\d.]+)\s*ms', line)
        if m:
            self.events.put(('progress', 100.0,
                             f'排空完成，额外 {m.group(1)} ms',
                             float(self.sim_var.get()), None, None, None, None))
            return

        m = re.search(r'进度\s+([\d.]+)s/([\d.]+)s\s*\|\s*接入\s*(\d+)/(\d+)\s*\|\s*发送/接收\s*(\d+)/(\d+)', line)
        if m:
            t, total_t = float(m.group(1)), float(m.group(2))
            joined, total, sent, recv = map(int, m.group(3, 4, 5, 6))
            pct = min(100.0, t / max(total_t, 1.0) * 100.0)
            self.events.put(('progress', pct, f'{t:.1f}s，接入 {joined}/{total}', t, joined, total, sent, recv))
            return
        m = re.search(r'\[([\d.]+)s\]\s+已接入:(\d+)/(\d+)\s+DATA发送:(\d+)\s+DATA接收:(\d+)', line)
        if m:
            t = float(m.group(1)); joined, total, sent, recv = map(int, m.group(2, 3, 4, 5))
            sim = max(float(self.sim_var.get()), 1.0)
            pct = min(100.0, t / sim * 100.0)
            self.events.put(('progress', pct, f'{t:.1f}s，接入 {joined}/{total}', t, joined, total, sent, recv))

    def stop_run(self) -> None:
        if self.current_proc:
            try:
                if IS_WINDOWS:
                    try:
                        self.current_proc.send_signal(signal.CTRL_BREAK_EVENT)
                    except (AttributeError, OSError, ValueError):
                        self.current_proc.terminate()
                else:
                    os.killpg(os.getpgid(self.current_proc.pid), signal.SIGTERM)
                self._append_log('\n[GUI] 已请求停止当前仿真。\n')
            except Exception as exc:
                messagebox.showerror('停止失败', str(exc))

    def _set_running(self, running: bool) -> None:
        self.running = running
        state = 'disabled' if running else 'normal'
        for b in (self.run_scene_btn, self.run_all_btn, self.run_ber_btn):
            b.configure(state=state)
        self.stop_btn.configure(state='normal' if running else 'disabled')
        self.run_started_wall = time.monotonic() if running else None
        if running:
            self.overall_label.configure(
                text='● 仿真正在运行，请勿重复启动',
                fg='white', bg='#c56a00')
            self.configure(cursor='watch')
        else:
            self.overall_label.configure(bg=HEADER)
            self.configure(cursor='')

    # ------------------------------------------------------------------
    # Event loop / state refresh
    # ------------------------------------------------------------------
    def _poll_events(self) -> None:
        """Drain a bounded event batch and coalesce expensive live redraws.

        The simulator thread must never be able to monopolize Tk's main loop.
        A dense 240/400-UAV run may produce hundreds of NODE_STATE records per
        second, so this method updates model state in batches and repaints the
        topology at most ~8 Hz instead of once per record.
        """
        max_events_per_tick = 500
        processed = 0
        try:
            while processed < max_events_per_tick:
                ev = self.events.get_nowait()
                processed += 1
                kind = ev[0]
                if kind == 'log':
                    self._append_log(ev[1])
                elif kind == 'progress':
                    _, pct, txt, t, joined, total, sent, recv = ev
                    if self.running and self.run_started_wall is None:
                        self.run_started_wall = time.monotonic()
                    self.progress['value'] = pct
                    self.phase_label.configure(text='状态：' + txt)
                    joined = self.last_progress.get('joined', 0) if joined is None else joined
                    total = self.last_progress.get('total', 0) if total is None else total
                    sent = self.last_progress.get('sent', 0) if sent is None else sent
                    recv = self.last_progress.get('recv', 0) if recv is None else recv
                    self._update_live_rate(t, sent, recv)
                    old_total = self.last_progress.get('total', 0)
                    old_joined = self.last_progress.get('joined', 0)
                    self.last_progress.update(time=t, joined=joined, total=total, sent=sent, recv=recv)
                    self.status_sim.configure(text=f'业务时间 {t:.1f} s')
                    if hasattr(self, 'monitor_sim_time'):
                        self.monitor_sim_time.configure(text=f'业务时间：{t:.1f} s')
                    self.status_access.configure(text=f'接入 {joined}/{total}')
                    self.status_packets.configure(text=f'发送/接收 {sent}/{recv}')
                    self.status_throughput.configure(text='实时吞吐 —' if self.live_throughput_mbps is None else f'实时吞吐 ≈{self.live_throughput_mbps:.2f} Mbps')
                    self.progress_samples.append(ProgressSample(t, joined, total, sent, recv))
                    self._refresh_live_cards()
                    self._draw_trend_canvas('traffic')
                    if old_total != total or old_joined != joined:
                        self._topology_dirty = True
                elif kind == 'node_state':
                    _, marker = ev
                    node = int(marker['node_id'])
                    st = self.node_states.get(node, NodeState(node))
                    old_sig = (st.band, st.channel, st.mcs, st.power, st.task, st.slots, st.resource_class)
                    had_state = st.band != '未知' or str(st.channel).startswith('ch')
                    new_sig = (marker['band'], marker['channel'], marker['mcs'], marker['power'], marker['task'], marker['slots'], marker['resource_class'])
                    source_changed = marker.get('changed')
                    changed_now = bool(source_changed) if source_changed is not None else (had_state and new_sig != old_sig)
                    if changed_now:
                        st.state_changed = True
                        st.change_count += 1
                        st.last_change_time = marker.get('time')
                        self.node_blink_until[node] = time.monotonic() + 1.20
                    st.band = marker['band']; st.channel = marker['channel']
                    st.mcs = marker['mcs']; st.power = marker['power']
                    st.task = marker['task']; st.slots = marker['slots']
                    st.resource_class = marker['resource_class']
                    if 'x_m' in marker:
                        st.truth_x_m = marker['x_m']; st.truth_y_m = marker['y_m']
                        st.truth_z_m = marker['z_m']
                        st.truth_distance_m = marker['distance_m']
                        st.speed_mps = marker['speed_mps']
                    st.last_event = marker.get('raw', st.last_event)
                    self.node_states[node] = st
                    self._topology_dirty = True
                    if self.selected_node == node:
                        self._selected_detail_dirty = True
                elif kind == 'mobility_node':
                    _, marker = ev
                    node = int(marker['node_id'])
                    st = self.node_states.get(node, NodeState(node))
                    st.truth_x_m = marker['x_m']; st.truth_y_m = marker['y_m']
                    st.truth_z_m = marker['z_m']
                    st.truth_distance_m = marker['distance_m']
                    st.speed_mps = marker['speed_mps']
                    self.node_states[node] = st
                    self._topology_dirty = True
                    if self.selected_node == node:
                        self._selected_detail_dirty = True
                elif kind == 'center_state':
                    _, active_center, center_epoch = ev
                    self.main_metrics.active_center = active_center
                    self.main_metrics.center_epoch = center_epoch
                    self._topology_dirty = True
                    self._refresh_center_status()
                elif kind == 'live_latency':
                    (_, _sample_time, p9999_ms, maximum_ms, sample_count,
                     reallocation_ms, reallocation_samples) = ev
                    self.main_metrics.latency_p9999_ms = (
                        p9999_ms if sample_count > 0 else None)
                    self.main_metrics.latency_max_ms = (
                        maximum_ms if sample_count > 0 else None)
                    self.main_metrics.reallocation_max_ms = (
                        reallocation_ms if reallocation_samples > 0 else None)
                    self._refresh_live_cards()
                elif kind == 'phase':
                    self.phase_label.configure(text='状态：' + ev[1]); self.progress['value'] = 0
                elif kind == 'main_metrics':
                    self.main_metrics = ev[1]; self._refresh_all()
                elif kind == 'ber_metrics':
                    self.ber_metrics = ev[1]; self._refresh_all()
                elif kind == 'load_detail':
                    self._load_detail_state(Path(ev[1]))
                elif kind == 'done_single':
                    _, run_kind, rc, log_path = ev
                    self._set_running(False); self.progress['value'] = 100 if rc == 0 else 0
                    self.phase_label.configure(text='状态：完成' if rc == 0 else f'状态：失败 rc={rc}')
                    self._refresh_all()
                    if rc == 0:
                        messagebox.showinfo('CLUSP', f'运行完成。\n\n详细LOG：\n{log_path}')
                    else:
                        messagebox.showerror('CLUSP', f'运行失败，退出代码：{rc}\n\nLOG：\n{log_path}')
                elif kind == 'done_all':
                    _, ok, reason, run_dir = ev
                    self._set_running(False); self.progress['value'] = 100 if ok else 0
                    self._refresh_all(); summary = self._write_summary(run_dir)
                    self.phase_label.configure(text='状态：最终验收完成' if ok else '状态：最终验收运行异常')
                    if ok:
                        passed, total = self._acceptance_count()
                        messagebox.showinfo('CLUSP 最终验收', f'仿真执行完成。\n验收指标：{passed}/{total} 通过\n\n汇总：\n{summary}')
                    else:
                        messagebox.showerror('CLUSP 最终验收', f'运行未完整完成：{reason}\n\n结果目录：\n{run_dir}')
        except queue.Empty:
            pass

        now = time.monotonic()
        expired = [n for n, until in self.node_blink_until.items() if until <= now]
        for n in expired:
            self.node_blink_until.pop(n, None)
        if self.node_blink_until or expired:
            self._topology_dirty = True

        # Selected-node tree refresh is cheap, but still cap it at 10 Hz.
        if (self._selected_detail_dirty and
                now - self._last_node_detail_draw_wall >= 0.10):
            self._refresh_node_detail()
            self._selected_detail_dirty = False
            self._last_node_detail_draw_wall = now

        # A 400-UAV topology contains hundreds of lines and glyphs.  Repaint
        # at most 8 Hz; state ingestion above remains immediate and lossless.
        if (self._topology_dirty and
                now - self._last_topology_draw_wall >= 0.125):
            self._draw_topology()
            self._topology_dirty = False
            self._last_topology_draw_wall = now

        # If the producer is ahead, continue draining quickly but always yield
        # back to Tk.  Otherwise use a relaxed cadence.
        self.after(10 if not self.events.empty() else 50, self._poll_events)

    def _tick_wall_clock(self) -> None:
        if self.running and self.run_started_wall is not None:
            elapsed = time.monotonic() - self.run_started_wall
            self.status_wall.configure(text=f'墙钟 {elapsed:.1f} s')
            if hasattr(self, 'monitor_wall_time'):
                self.monitor_wall_time.configure(text=f'墙钟时间：{elapsed:.1f} s')
        elif not self.running:
            wall = self.main_metrics.wall_clock_s
            self.status_wall.configure(text='墙钟 —' if wall is None else f'墙钟 {wall:.3f} s')
            if hasattr(self, 'monitor_wall_time'):
                self.monitor_wall_time.configure(text='墙钟时间：—' if wall is None else f'墙钟时间：{wall:.3f} s')
        self.after(500, self._tick_wall_clock)

    def _reset_results(self) -> None:
        self.main_metrics = MainMetrics(); self.ber_metrics = BerMetrics()
        self.node_states = {}; self.timeline_events = []; self.progress_samples = []
        self.node_blink_until = {}
        self._topology_dirty = False
        self._selected_detail_dirty = False
        self._last_topology_draw_wall = 0.0
        self._last_node_detail_draw_wall = 0.0
        self.log_records = []; self.current_log_source = None
        try:
            configured_total = int(self.n_var.get())
        except ValueError:
            configured_total = 0
        self.last_progress = {'time': 0.0, 'joined': 0, 'total': configured_total, 'sent': 0, 'recv': 0}
        self.live_throughput_mbps = None
        self.live_loss_pct = None
        self.progress['value'] = 0
        self._render_log_view(); self._refresh_all()

    def _refresh_all(self) -> None:
        self._refresh_live_cards(); self._refresh_details(); self._refresh_acceptance()
        self._refresh_center_status(); self._refresh_node_detail(); self._draw_topology()
        self._refresh_timeline(); self._refresh_trends()
        if not self.running:
            sim_t = self.main_metrics.sim_time_s
            if sim_t is None and self.progress_samples:
                sim_t = max(p.sim_time for p in self.progress_samples)
            if hasattr(self, 'monitor_sim_time'):
                actual_t = self.main_metrics.actual_end_time_s
                if sim_t is None:
                    timing_text = '业务窗口：—'
                elif actual_t is None:
                    timing_text = f'业务窗口：{sim_t:.1f} s'
                else:
                    timing_text = f'业务窗口：{sim_t:.1f} s｜实际结束：{actual_t:.4f} s'
                self.monitor_sim_time.configure(text=timing_text)
                self.status_sim.configure(text=timing_text.replace('：', ' ', 1))
            if hasattr(self, 'monitor_wall_time'):
                wall = self.main_metrics.wall_clock_s
                self.monitor_wall_time.configure(text='墙钟时间：—' if wall is None else f'墙钟时间：{wall:.3f} s')

    # ------------------------------------------------------------------
    # Metrics / acceptance display
    # ------------------------------------------------------------------
    def _acceptance_states(self) -> dict[str, bool | None]:
        m, b = self.main_metrics, self.ber_metrics
        deploy = None if m.deployment_ms is None else m.deployment_ms <= 1800000
        throughput = None if m.throughput_mbps is None else m.throughput_mbps >= 100
        latency = None if m.latency_max_ms is None else m.latency_max_ms <= 100 and (m.latency_over_100 or 0) == 0
        ber = None if b.measured_ber is None else b.measured_ber <= 1e-3
        realloc = None if m.reallocation_max_ms is None else m.reallocation_max_ms <= 200
        uavs = None if m.n_uavs is None or m.joined_uavs is None else m.n_uavs >= 200 and m.joined_uavs >= 200
        return {'deployment': deploy, 'throughput': throughput, 'latency': latency, 'ber': ber, 'reallocation': realloc, 'uavs': uavs}

    def _acceptance_count(self) -> tuple[int, int]:
        s = self._acceptance_states(); return sum(v is True for v in s.values()), len(s)

    @staticmethod
    def _state_name(v: bool | None) -> str:
        return 'pass' if v is True else 'fail' if v is False else 'wait'

    @staticmethod
    def _fmt(v: float | None, suffix: str = '', digits: int = 3) -> str:
        return '—' if v is None else f'{v:.{digits}f}{suffix}'

    @staticmethod
    def _fmt_sci(v: float | None) -> str:
        return '—' if v is None else f'{v:.6e}'

    @staticmethod
    def _bool_result(v: bool | None) -> str:
        return '—' if v is None else ('PASS' if v else 'FAIL')

    def _fmt_uavs(self, m: MainMetrics) -> str:
        return '—' if m.n_uavs is None else f'{m.joined_uavs}/{m.n_uavs}'

    def _dqn_text(self, m: MainMetrics) -> str:
        if m.dqn_enabled is False:
            return '未启用（Rule规则基线）'
        if m.dqn_acceptance is None:
            return '待解析'
        return f'{m.dqn_mode}: {"PASS" if m.dqn_acceptance else "FAIL"}'

    def _live_packet_bytes(self) -> float:
        # Progress lines expose packet counts but not byte counts.  Use the
        # parsed run average when known; before final parsing, use the current
        # data-frame payload scale (300 B) and label the value as an estimate.
        return float(self.main_metrics.avg_packet_bytes or 300.0)

    def _update_live_rate(self, t: float, sent: int, recv: int) -> None:
        if t <= 0.0 or sent < 0 or recv < 0:
            return
        # The concise progress line exposes cumulative final-receive packet
        # count.  Using cumulative bytes/current simulation time gives a stable
        # running average that converges to the final throughput statistic.
        self.live_throughput_mbps = recv * self._live_packet_bytes() * 8.0 / t / 1e6
        self.live_loss_pct = max(0.0, (sent - recv) / sent * 100.0) if sent > 0 else 0.0

    def _metric_method_text(self, key: str) -> str:
        info = METRIC_METHODS[key]
        return (
            f"{info['summary']}\n\n测试方法：\n{info['method']}\n\n"
            f"计算/统计口径：\n{info['formula']}\n\n"
            f"验收/观察门限：\n{info['threshold']}\n\n数据来源：\n{info['source']}"
        )

    def _show_metric_method(self, key: str) -> None:
        if key not in METRIC_METHODS:
            return
        messagebox.showinfo(METRIC_METHODS[key]['title'], self._metric_method_text(key), parent=self)

    def _show_all_metric_methods(self) -> None:
        order = ('access', 'throughput', 'latency', 'ber', 'reallocation', 'scale')
        text = '\n\n' + ('\n' + '─' * 38 + '\n').join(
            f"{METRIC_METHODS[k]['title']}\n{METRIC_METHODS[k]['method']}\n"
            f"口径：{METRIC_METHODS[k]['formula']}\n门限：{METRIC_METHODS[k]['threshold']}"
            for k in order
        )
        win = tk.Toplevel(self)
        win.title('CLUSP 六项验收指标测试方法')
        win.geometry('820x650')
        win.transient(self)
        box = tk.Text(win, wrap='word', font=('Sans', 10), bg='white', fg=TEXT, padx=14, pady=12)
        sb = ttk.Scrollbar(win, orient='vertical', command=box.yview)
        box.configure(yscrollcommand=sb.set)
        box.pack(side='left', fill='both', expand=True)
        sb.pack(side='right', fill='y')
        box.insert('1.0', text.strip())
        box.configure(state='disabled')

    def _show_detail_method(self, event=None) -> None:
        item = self.tree.identify_row(event.y) if event is not None else self.tree.focus()
        if not item:
            return
        label = str(self.tree.item(item, 'values')[0])
        key = None
        if '部署时间' in label or '规模接入' in label:
            key = 'access' if '部署' in label else 'scale'
        elif '通信容量' in label or '吞吐' in label:
            key = 'throughput'
        elif 'P99' in label:
            key = 'p99'
        elif '链路时延' in label or '>100ms' in label or '平均 / P95 / P99.99' in label:
            key = 'latency'
        elif '未最终送达' in label or '明确丢弃' in label or '丢包率' in label:
            key = 'loss'
        elif '资源重分配' in label:
            key = 'reallocation'
        elif '误码率' in label or 'BER' in label:
            key = 'ber'
        if key:
            self._show_metric_method(key)

    def _show_acceptance_method(self, event=None) -> None:
        item = self.acceptance_tree.identify_row(event.y) if event is not None else self.acceptance_tree.focus()
        if not item:
            return
        label = str(self.acceptance_tree.item(item, 'values')[0])
        mapping = {
            '1.': 'access', '2.': 'throughput', '3.': 'latency',
            '4.': 'ber', '5.': 'reallocation', '6.': 'scale',
        }
        for prefix, key in mapping.items():
            if label.startswith(prefix):
                self._show_metric_method(key)
                break

    def _refresh_live_cards(self) -> None:
        m = self.main_metrics; s = self._acceptance_states()
        joined = m.joined_uavs if m.joined_uavs is not None else self.last_progress['joined']
        total = m.n_uavs if m.n_uavs is not None else self.last_progress['total']
        self.live_cards['access'].set(f'{joined}/{total}' if total else '未测试', 'pass' if total and joined == total and total >= 200 else 'run' if self.running else 'wait')
        if self.running and m.throughput_mbps is None:
            live_tp = self.live_throughput_mbps
            tp_text = '采样中…' if live_tp is None else f'≈ {live_tp:.2f} Mbps'
            # During execution, reaching the configured throughput threshold is
            # immediately shown green.  Below threshold remains yellow because
            # the run is not finished yet, so it is not a final FAIL.
            tp_state = 'pass' if live_tp is not None and live_tp >= 100.0 else 'run'
        else:
            tp_text = self._fmt(m.throughput_mbps, ' Mbps', 2)
            tp_state = self._state_name(s['throughput'])
        self.live_cards['throughput'].set(tp_text, tp_state)
        self.live_cards['p99'].set(self._fmt(m.latency_p9999_ms, ' ms'), 'wait' if m.latency_p9999_ms is None else 'pass' if m.latency_p9999_ms <= 100 else 'warn')
        self.live_cards['latency'].set(self._fmt(m.latency_max_ms, ' ms'), self._state_name(s['latency']))
        loss_value = self.live_loss_pct if self.running and m.loss_pct is None else m.loss_pct
        loss_text = ('≈ ' if self.running and m.loss_pct is None and loss_value is not None else '') + self._fmt(loss_value, ' %', 2)
        self.live_cards['loss'].set(loss_text, 'wait' if loss_value is None else 'pass' if loss_value < 5 else 'warn')
        self.live_cards['reallocation'].set(self._fmt(m.reallocation_max_ms, ' ms'), self._state_name(s['reallocation']))

        passed, total_count = self._acceptance_count(); vals = list(s.values())
        if self.running:
            self.overall_label.configure(
                text='● 仿真正在运行，请勿重复启动',
                fg='white', bg='#c56a00')
        elif all(v is True for v in vals):
            self.overall_label.configure(bg=HEADER)
            self.overall_label.configure(text=f'最终验收：{passed}/{total_count} 全部通过', fg='#8fe0a1')
        elif any(v is False for v in vals):
            self.overall_label.configure(bg=HEADER)
            self.overall_label.configure(text=f'最终验收：{passed}/{total_count} 通过，{sum(v is False for v in vals)}项未通过', fg='#ffabab')
        else:
            self.overall_label.configure(bg=HEADER)
            self.overall_label.configure(text=f'最终验收：已测试 {sum(v is not None for v in vals)}/{total_count}', fg='#f5f5f5')

    def _refresh_details(self) -> None:
        for i in self.tree.get_children():
            self.tree.delete(i)
        m, b = self.main_metrics, self.ber_metrics; s = self._acceptance_states()
        st = lambda v: 'PASS' if v is True else 'FAIL' if v is False else '—'
        tag_rate = None
        if m.tag_success is not None and m.tag_fail is not None and m.tag_success + m.tag_fail > 0:
            tag_rate = m.tag_fail / (m.tag_success + m.tag_fail) * 100
        rows = [
            ('【最终】部署时间', '—' if m.deployment_ms is None else f'{m.deployment_ms/1000:.3f} s', '≤30 min；仿真开始→全部接入', st(s['deployment'])),
            ('【最终】通信容量', self._fmt(m.throughput_mbps, ' Mbps', 2), '≥100 Mbps；采用最终总吞吐量', st(s['throughput'])),
            ('有效吞吐量', self._fmt(m.effective_throughput_mbps, ' Mbps', 2), '补充；存在时显示系统有效吞吐', ''),
            ('【最终】链路时延', self._fmt(m.latency_max_ms, ' ms'), '≤100 ms；全部业务最大端到端时延且>100ms包数=0', st(s['latency'])),
            ('【最终】系统误码率', self._fmt_sci(b.measured_ber), '0 dB专项DSSS解扩后、纠错前实测BER≤1e-3', st(s['ber'])),
            ('【最终】资源重分配', self._fmt(m.reallocation_max_ms, ' ms'), '≤200 ms', st(s['reallocation'])),
            ('【最终】规模接入', self._fmt_uavs(m), '≥200架完成接入', st(s['uavs'])),
            ('任务变化内部响应', self._bool_result(m.task_reallocation_pass), '补充显示', self._bool_result(m.task_reallocation_pass)),
            ('负荷变化内部响应', self._bool_result(m.load_reallocation_pass), '补充显示', self._bool_result(m.load_reallocation_pass)),
            ('业务总体完成率', self._fmt(m.completion_pct, '%'), '生成→最终送达', ''),
            ('已发送链路送达率', self._fmt(m.delivery_pct, '%'), '已发送→最终送达', ''),
            ('未最终送达率（旧口径）', self._fmt(m.loss_pct, '%'), '补充；包含待发/待转发/在途，不等同物理丢包率', ''),
            ('明确丢弃率', self._fmt(m.explicit_drop_pct, '%'), '补充；仅代码明确丢弃事件', ''),
            ('业务生命周期', '—' if m.generated_packets is None else f'{m.generated_packets}/{m.scheduled_packets}/{m.delivered_packets}/{m.source_pending_packets}/{m.center_pending_packets}/{m.explicit_drop_packets}', '生成/已调度/最终送达/源端待发/中心待转发/明确丢弃', ''),
            ('平均 / P95 / P99 / P99.99时延', f'{self._fmt(m.latency_avg_ms," ms")} / {self._fmt(m.latency_p95_ms," ms")} / {self._fmt(m.latency_p99_ms," ms")} / {self._fmt(m.latency_p9999_ms," ms")}', '补充', ''),
            ('>100ms包数', '—' if m.latency_over_100 is None else str(m.latency_over_100), '稳定场景应为0', ''),
            ('DQN状态', self._dqn_text(m), '容量基线关闭；冻结推理/训练场景按实际模式显示', ''),
            ('MIMO实际并发对', '—' if m.mimo_pairs is None else str(m.mimo_pairs), '证明Massive-MIMO实际参与', ''),
            ('NOMA实际并发对', '—' if m.noma_pairs is None else str(m.noma_pairs), '证明NOMA实际参与', ''),
            ('预测自愈', '—' if m.healing_trigger is None else f'{m.healing_trigger}/{m.healing_success}', '触发/成功', ''),
            ('活动中心', m.active_center or '—', '双中心场景显示ACTIVE中心', ''),
            ('中心切换时延', self._fmt(m.failover_ms, ' ms'), '双中心专项补充', ''),
            ('中心切换请求/成功/失败', '—' if m.failover_requests is None else f'{m.failover_requests}/{m.failover_successes}/{m.failover_failures}', 'Center-A → Center-B', ''),
            ('中心角色/epoch切换', '—' if m.failover_from is None else f'{m.failover_from}→{m.failover_to}；epoch {m.epoch_before}→{m.epoch_after}', '单活主备切换', ''),
            ('双Active冲突', '—' if m.split_brain_conflicts is None else str(m.split_brain_conflicts), '应为0', ''),
            ('UAV切换执行确认', '—' if m.uav_switch_acks is None else f'{m.uav_switch_acks}（切换前/后 {m.uavs_before_switch}/{m.uavs_after_switch}）', '双中心专项', ''),
            ('正式配置一致性', self._bool_result(m.config_consistent), 'GUI参数=命令=运行LOG', self._bool_result(m.config_consistent)),
            ('AI模型加载', self._bool_result(m.ai_model_loaded), '正式240场景必须已加载', self._bool_result(m.ai_model_loaded)),
            ('认证成功/失败', '—' if m.auth_success is None else f'{m.auth_success}/{m.auth_fail}', '安全接入', ''),
            ('Tag成功/失败', '—' if m.tag_success is None else f'{m.tag_success}/{m.tag_fail}', '业务认证标签', ''),
            ('Tag失败率', '—' if tag_rate is None else f'{tag_rate:.6f} %', '按实际非理想信道如实记录', ''),
            ('重放拒绝', '—' if m.replay_reject is None else str(m.replay_reject), '正常容量/验收场景应无异常重放', ''),
            ('解密后明文失败', '—' if m.plaintext_fail is None else str(m.plaintext_fail), '应为0', ''),
            ('0 dB J/S', self._fmt(b.js_db, ' dB'), '专项条件', ''),
            ('0 dB信道原始BER', self._fmt_sci(b.raw_ber), '干扰前端原始误码', ''),
            ('DSSS解扩后理论BER', self._fmt_sci(b.theoretical_ber), '理论参考值', ''),
            ('DSSS解扩后实测BER', self._fmt_sci(b.measured_ber), f'纠错前 {b.measured_errors}/{b.measured_bits} bit', st(s['ber'])),
            ('重复码判决后BER', self._fmt_sci(b.post_repetition_ber), f'{b.post_repetition_errors}/{b.post_repetition_bits} bit', ''),
            ('负载CRC通过/拒绝', '—' if b.crc_passed_frames is None else f'{b.crc_passed_frames}/{b.crc_rejected_frames}', '拒绝帧计入业务丢失', ''),
            ('受影响帧/上行/下行', '—' if b.affected_frames is None else f'{b.affected_frames}/{b.affected_uplink_frames}/{b.affected_downlink_frames}', '0 dB专项覆盖', ''),
            ('受扰帧有效送达率', self._fmt(b.delivery_pct, '%', 2), '补充证据', ''),
            ('最终残余BER', self._fmt_sci(b.residual_ber), f'{b.residual_errors}/{b.residual_bits} bit；补充证据', ''),
        ]
        for row in rows:
            tag = row[3] if row[3] in ('PASS', 'FAIL') else ''
            self.tree.insert('', 'end', values=row, tags=(tag,) if tag else ())

    def _refresh_acceptance(self) -> None:
        for item in self.acceptance_tree.get_children():
            self.acceptance_tree.delete(item)
        m, b = self.main_metrics, self.ber_metrics; s = self._acceptance_states()
        rows = [
            ('1. 部署时间', '—' if m.deployment_ms is None else f'{m.deployment_ms/1000:.3f} s', '≤ 30 min', s['deployment']),
            ('2. 通信容量', self._fmt(m.throughput_mbps, ' Mbps', 2), '≥ 100 Mbps', s['throughput']),
            ('3. 链路时延', '—' if m.latency_max_ms is None else f'max={m.latency_max_ms:.3f} ms；>100ms={m.latency_over_100}', 'max≤100 ms 且 >100ms=0', s['latency']),
            ('4. 0 dB系统误码率', self._fmt_sci(b.measured_ber), 'DSSS解扩后、纠错前实测BER ≤ 1×10⁻³', s['ber']),
            ('5. 资源重分配时间', self._fmt(m.reallocation_max_ms, ' ms'), '≤ 200 ms', s['reallocation']),
            ('6. 规模接入', self._fmt_uavs(m), '≥ 200 UAV完成接入', s['uavs']),
        ]
        for criterion, measured, threshold, state in rows:
            status = 'PASS' if state is True else 'FAIL' if state is False else '未测试'
            tag = status if status in ('PASS', 'FAIL') else ''
            self.acceptance_tree.insert('', 'end', values=(criterion, measured, threshold, status), tags=(tag,) if tag else ())

        lines = [
            f'DQN：{self._dqn_text(m)}',
            f'Massive-MIMO实际并发对：{m.mimo_pairs if m.mimo_pairs is not None else "—"}',
            f'NOMA实际并发对：{m.noma_pairs if m.noma_pairs is not None else "—"}',
            f'预测自愈触发/成功：{"—" if m.healing_trigger is None else f"{m.healing_trigger}/{m.healing_success}"}',
            f'活动中心：{m.active_center or "—"}；中心切换时延：{self._fmt(m.failover_ms, " ms")}',
            f'中心切换请求/成功/失败：{"—" if m.failover_requests is None else f"{m.failover_requests}/{m.failover_successes}/{m.failover_failures}"}',
            f'角色与epoch：{"—" if m.failover_from is None else f"{m.failover_from}→{m.failover_to}；{m.epoch_before}→{m.epoch_after}"}；双Active冲突：{m.split_brain_conflicts if m.split_brain_conflicts is not None else "—"}；UAV确认：{m.uav_switch_acks if m.uav_switch_acks is not None else "—"}',
            f'正式配置一致性：{self._bool_result(m.config_consistent)}；AI模型加载：{self._bool_result(m.ai_model_loaded)}',
            f'认证成功/失败：{"—" if m.auth_success is None else f"{m.auth_success}/{m.auth_fail}"}',
            f'业务Tag成功/失败：{"—" if m.tag_success is None else f"{m.tag_success}/{m.tag_fail}"}',
            f'重放拒绝：{m.replay_reject if m.replay_reject is not None else "—"}',
            f'解密后明文验证失败：{m.plaintext_fail if m.plaintext_fail is not None else "—"}',
            '',
            '说明：容量基线关闭DQN时，[DQN_ACCEPTANCE] mode=rule 仅表示子系统验收检查通过，不能解释为神经网络在该轮执行。',
            '说明：240架全功能验收与200/300/400容量基线配置不同；240行用于功能综合展示，不直接用于容量边界曲线。',
        ]
        self.acceptance_extra.configure(state='normal'); self.acceptance_extra.delete('1.0', 'end'); self.acceptance_extra.insert('1.0', '\n'.join(lines)); self.acceptance_extra.configure(state='disabled')

    # ------------------------------------------------------------------
    # Log loading / searching
    # ------------------------------------------------------------------
    def _load_detail_state(self, path: Path) -> None:
        try:
            text = Path(path).read_text(encoding='utf-8', errors='replace')
            self.current_log_source = Path(path)
            self.log_records = [line + '\n' for line in text.splitlines()]
            self.node_states, self.timeline_events = parse_nodes_and_events(text)
            self.progress_samples = parse_progress_samples(text)
            self._render_log_view(); self._refresh_all()
        except Exception as exc:
            self._append_log(f'\n[GUI] 详细LOG解析失败: {exc}\n')

    def _append_log(self, text: str) -> None:
        pieces = text.splitlines(True)
        if not pieces:
            pieces = [text]
        self.log_records.extend(pieces)
        if self.log_module_var.get() == '全部' and not self.only_abnormal_var.get():
            self.log_text.insert('end', text)
            self._tag_recent_log(text)
            self.log_text.see('end')
            self._highlight_search()
        else:
            self._render_log_view()

    def _tag_recent_log(self, text: str) -> None:
        # Tagging is reapplied by _render_log_view; live-path remains lightweight.
        pass

    def _line_visible(self, line: str) -> bool:
        module = self.log_module_var.get()
        category = classify_log_line(line)
        if module != '全部':
            if module == '警告/失败':
                if not re.search(r'WARN|FAIL|失败|错误|异常|未通过', line, re.I):
                    return False
            elif category != module:
                return False
        if self.only_abnormal_var.get() and not re.search(r'WARN|FAIL|失败|错误|异常|未通过|CRC', line, re.I):
            return False
        return True

    def _render_log_view(self) -> None:
        self.log_text.delete('1.0', 'end')
        for line in self.log_records:
            if not self._line_visible(line):
                continue
            start = self.log_text.index('end-1c')
            self.log_text.insert('end', line)
            end = self.log_text.index('end-1c')
            if re.search(r'FAIL|失败|错误|异常|未通过', line, re.I):
                self.log_text.tag_add('error_line', start, end)
            elif re.search(r'WARN|警告|CRC', line, re.I):
                self.log_text.tag_add('warn_line', start, end)
            elif '[CLUSP]' in line:
                self.log_text.tag_add('clusp_line', start, end)
        self._highlight_search()
        self.log_text.see('end')

    def _clear_log_filters(self) -> None:
        self.search_var.set(''); self.log_module_var.set('全部'); self.only_abnormal_var.set(False); self.regex_var.set(False)
        self._render_log_view()

    def _highlight_search(self) -> None:
        self.log_text.tag_remove('search_hit', '1.0', 'end')
        self.log_text.tag_remove('search_current', '1.0', 'end')
        self.search_hits = []; self.search_hit_index = -1
        q = self.search_var.get()
        if not q:
            self.search_count_label.configure(text='0 / 0'); return

        if self.regex_var.get():
            try:
                pattern = re.compile(q, re.I)
            except re.error:
                self.search_count_label.configure(text='正则错误'); return
            content = self.log_text.get('1.0', 'end-1c')
            for m in pattern.finditer(content):
                start = f'1.0+{m.start()}c'; end = f'1.0+{m.end()}c'
                self.log_text.tag_add('search_hit', start, end); self.search_hits.append(start)
        else:
            start = '1.0'
            while True:
                pos = self.log_text.search(q, start, stopindex='end', nocase=True)
                if not pos:
                    break
                end = f'{pos}+{len(q)}c'
                self.log_text.tag_add('search_hit', pos, end); self.search_hits.append(pos); start = end
        self.search_count_label.configure(text=f'0 / {len(self.search_hits)}')

    def _goto_search_hit(self, delta: int) -> None:
        if not self.search_hits:
            self._highlight_search()
        if not self.search_hits:
            return
        self.search_hit_index = (self.search_hit_index + delta) % len(self.search_hits)
        pos = self.search_hits[self.search_hit_index]
        q = self.search_var.get()
        self.log_text.tag_remove('search_current', '1.0', 'end')
        if self.regex_var.get():
            line = self.log_text.get(pos, f'{pos} lineend')
            m = re.search(q, line, re.I)
            length = len(m.group(0)) if m else 1
        else:
            length = len(q)
        self.log_text.tag_add('search_current', pos, f'{pos}+{max(length,1)}c')
        self.log_text.see(pos); self.log_text.mark_set('insert', pos)
        self.search_count_label.configure(text=f'{self.search_hit_index + 1} / {len(self.search_hits)}')

    def search_next(self) -> None:
        self._goto_search_hit(1)

    def search_prev(self) -> None:
        self._goto_search_hit(-1)

    def export_log_view(self) -> None:
        path = filedialog.asksaveasfilename(title='导出当前日志视图', initialdir=str(RESULT_ROOT), defaultextension='.log', filetypes=[('Log', '*.log'), ('Text', '*.txt')])
        if path:
            Path(path).write_text(self.log_text.get('1.0', 'end-1c'), encoding='utf-8')

    def open_current_log(self) -> None:
        p = self.current_log_source or self.current_detail_log
        if not p or not Path(p).exists():
            messagebox.showinfo('CLUSP', '当前没有可打开的详细LOG。'); return
        try:
            _open_with_system(Path(p))
        except Exception as exc:
            messagebox.showerror('打开失败', str(exc))

    def load_any_log(self) -> None:
        p = filedialog.askopenfilename(title='导入CLUSP LOG', initialdir=str(NS3_ROOT / 'logs'), filetypes=[('Log', '*.log'), ('Text', '*.txt'), ('All', '*.*')])
        if not p:
            return
        self._load_log(Path(p), parse_ber=True)

    def load_main_log(self) -> None:
        p = filedialog.askopenfilename(title='选择CLUSP主场景LOG', initialdir=str(NS3_ROOT / 'logs'), filetypes=[('Log', '*.log'), ('Text', '*.txt'), ('All', '*.*')])
        if p:
            self._load_log(Path(p), parse_ber=False)

    def load_ber_log(self) -> None:
        p = filedialog.askopenfilename(title='选择0 dB BER专项LOG', initialdir=str(NS3_ROOT / 'logs'), filetypes=[('Log', '*.log'), ('Text', '*.txt'), ('All', '*.*')])
        if p:
            try:
                self.ber_metrics = parse_ber_log(Path(p)); self._load_detail_state(Path(p)); self._refresh_all()
                self.phase_label.configure(text=f'状态：已导入 {Path(p).name}')
            except Exception as exc:
                messagebox.showerror('解析失败', str(exc))

    def _load_log(self, path: Path, parse_ber: bool) -> None:
        try:
            self.main_metrics = parse_main_log(path)
            if parse_ber:
                self.ber_metrics = parse_ber_log(path)
            self._load_detail_state(path); self._refresh_all(); self.phase_label.configure(text=f'状态：已导入 {path.name}')
            self.notebook.select(self.monitor_tab)
        except Exception as exc:
            messagebox.showerror('解析失败', str(exc))

    # ------------------------------------------------------------------
    # Node / topology
    # ------------------------------------------------------------------
    def _refresh_center_status(self) -> None:
        m = self.main_metrics
        active = m.active_center or '待解析'
        if active == 'Center-A':
            text = f'Center-A = ACTIVE | Center-B = STANDBY | epoch={m.center_epoch or 1}'
        elif active == 'Center-B':
            text = f'Center-A = STANDBY | Center-B = ACTIVE | epoch={m.center_epoch or "—"}'
        else:
            text = 'Center-A / Center-B：待解析（单中心/容量基线可为未启用）'
        if m.failover_ms is not None:
            text += f' | 切换 {m.failover_ms:.3f} ms'
        self.center_status_label.configure(text=text)

        dqn = self._dqn_text(m)
        ber = 'PASS' if self.ber_metrics.overall_pass else '已解析' if self.ber_metrics.measured_ber is not None else '未运行'
        mm = f'MIMO={m.mimo_pairs if m.mimo_pairs is not None else "—"} / NOMA={m.noma_pairs if m.noma_pairs is not None else "—"}'
        self.mechanism_status_label.configure(text=f'DQN：{dqn} | BER：{ber} | {mm}')

    def _topology_nodes(self) -> list[int]:
        try:
            configured_total = int(self.n_var.get())
        except ValueError:
            configured_total = 0
        total = self.main_metrics.n_uavs or self.last_progress['total'] or configured_total
        all_nodes = list(range(1, max(total, 0) + 1))
        mode = self.topology_filter_var.get()
        if mode == '异常节点':
            ids = [n for n, s in self.node_states.items() if s.low_snr or s.risk_level in ('高', '严重') or s.healing == '执行中']
        elif mode == '自愈节点':
            ids = [n for n, s in self.node_states.items() if s.healing != '未触发']
        elif mode == '低SNR节点':
            ids = [n for n, s in self.node_states.items() if s.low_snr]
        elif mode == '仅选中节点':
            ids = [self.selected_node] if self.selected_node else []
        else:
            try:
                limit = int(self.topology_limit_var.get())
            except Exception:
                limit = 400
            limit = min(400, max(1, limit))
            if self.topology_limit_var.get() != limit:
                self.topology_limit_var.set(limit)
            if len(all_nodes) <= limit:
                ids = all_nodes
            else:
                # Deterministic even sampling, capped strictly at the requested
                # display limit.  The GUI supports showing up to 400 UAVs.
                step = len(all_nodes) / limit
                ids = [all_nodes[min(int(i * step), len(all_nodes) - 1)] for i in range(limit)]
                ids = list(dict.fromkeys(ids))
                if self.selected_node and self.selected_node not in ids:
                    if len(ids) >= limit:
                        ids[-1] = self.selected_node
                    else:
                        ids.append(self.selected_node)
        return sorted(n for n in ids if n)[:400]

    def _draw_topology(self) -> None:
        c = self.topology_canvas
        if not c.winfo_exists():
            return
        c.delete('all')
        w, h = max(c.winfo_width(), 500), max(c.winfo_height(), 400)
        cx, cy = w * 0.50, h * 0.50
        nodes = self._topology_nodes()
        active = self.main_metrics.active_center or 'Center-A'

        ax, ay = cx - 58, cy
        bx, by = cx + 58, cy
        # UAV traffic is represented as entering the redundant center system,
        # so every link terminates at the shared core area's geometric center.
        # A/B colour still follows the live ACTIVE/STANDBY role independently.
        center_link_xy = (cx, cy)

        if not nodes:
            self._draw_center_group(c, cx, cy)
            self._draw_center(c, ax, ay, 'Center-A', active == 'Center-A')
            self._draw_center(c, bx, by, 'Center-B', active == 'Center-B')
            c.create_text(cx, cy + 70, text='当前筛选没有可显示的UAV节点', fill=MUTED, font=('Sans', 10))
            return

        # Irregular deterministic scatter around the center.  This is a pure
        # presentation layout; it does not overwrite ns-3 mobility positions.
        positions: dict[int, tuple[float, float]] = {}
        try:
            layout_seed = int(self.seed_var.get())
        except Exception:
            layout_seed = 12345
        # Use one pixels-per-metre scale on both axes.  Separate horizontal
        # and vertical radii stretch a circular scenario into a wide ellipse
        # on the dashboard's landscape canvas, making otherwise balanced UAV
        # positions look like two horizontal lobes.
        plot_radius = max(min(w * 0.44, h * 0.42), 80.0)
        rx = ry = plot_radius
        # The topology is intentionally a stable presentation map.  Simulator
        # ground-truth coordinates remain available to propagation and radio
        # algorithms, but never move the GUI glyphs.
        for n in nodes:
            rng = random.Random(TOPOLOGY_LAYOUT_SALT ^ (layout_seed * 1000003) ^ (n * 2654435761))
            angle = rng.uniform(0.0, 2.0 * math.pi)
            # Random annulus: leave the Center-A/B area clear while avoiding
            # artificial concentric rings.
            radius = 0.30 + 0.70 * math.sqrt(rng.random())
            x = cx + rx * radius * math.cos(angle) + rng.uniform(-7.0, 7.0)
            y = cy + ry * radius * math.sin(angle) + rng.uniform(-7.0, 7.0)
            x = min(max(x, 18.0), w - 18.0)
            y = min(max(y, 28.0), h - 34.0)
            positions[n] = (x, y)

        for n, (x, y) in positions.items():
            st = self.node_states.get(n, NodeState(n))
            band_style = BAND_STYLE.get(st.band)
            if band_style is None or st.band == '未知':
                # Unknown/unparsed band is deliberately neutral gray.
                line_fill = UNKNOWN_LINK_COLOR
                line_dash = None
            else:
                line_fill = band_style['fill']
                line_dash = band_style['dash']
            dense_width = 1 if len(nodes) > 250 else (2 if len(nodes) > 120 else 2)
            c.create_line(
                center_link_xy[0], center_link_xy[1], x, y,
                fill=line_fill, dash=line_dash,
                width=3 if n == self.selected_node else dense_width,
            )

        for n, (x, y) in positions.items():
            st = self.node_states.get(n, NodeState(n))
            selected = n == self.selected_node
            abnormal = st.low_snr or st.risk_level in ('高', '严重') or st.healing == '执行中'
            fill = '#dce8ef' if not abnormal else '#f4dfd7'
            outline = '#203f52' if selected else '#6d7b86'
            if selected:
                r = 8
            elif len(nodes) > 250:
                r = 4
            elif len(nodes) > 120:
                r = 5
            else:
                r = 6
            # Preserve the original compact UAV glyph: horizontal/vertical
            # arms plus center body.  A resource-state change only flashes its
            # colour; it never changes the icon shape or leaves it yellow.
            tags = (f'node_{n}', 'uav')
            blink_until = self.node_blink_until.get(n, 0.0)
            blinking = time.monotonic() < blink_until
            # About five flashes per second during the short 1.2-s window.
            flash_on = blinking and (int(time.monotonic() * 10.0) % 2 == 0)
            draw_outline = '#d9a400' if flash_on else outline
            draw_fill = '#ffe58a' if flash_on else fill
            c.create_line(x - r, y, x + r, y, fill=draw_outline, width=2 if selected else 1, tags=tags)
            c.create_line(x, y - r, x, y + r, fill=draw_outline, width=2 if selected else 1, tags=tags)
            c.create_oval(x - 3, y - 3, x + 3, y + 3, fill=draw_fill, outline=draw_outline, tags=tags)
            if selected or len(nodes) <= 50 or abnormal or blinking:
                c.create_text(x + 10, y - 7, text=str(n), fill=TEXT, font=('Sans', 8), anchor='w', tags=tags)
            c.tag_bind(f'node_{n}', '<Button-1>', lambda _e, node=n: self._select_node(node))

        # Keep the redundant center pair visually grouped and draw it last so
        # dense UAV markers cannot cover either center.  Active status already
        # follows the simulator's failover telemetry, therefore the green block
        # automatically moves from A to B when Center-B becomes active.
        self._draw_center_group(c, cx, cy)
        self._draw_center(c, ax, ay, 'Center-A', active == 'Center-A')
        self._draw_center(c, bx, by, 'Center-B', active == 'Center-B')

        legend_y = h - 18
        c.create_text(10, legend_y, text='链路：Sub-6 蓝色实线 | mmWave 橙色虚线 | THz 绿色点线 | 未解析频段 灰色实线 | 状态变化时 UAV 原图标短暂黄闪', anchor='w', fill=MUTED, font=('Sans', 8))

    @staticmethod
    def _draw_center_group(c: tk.Canvas, x: float, y: float) -> None:
        radius = 112
        c.create_oval(
            x - radius, y - radius, x + radius, y + radius,
            fill='', outline='#274b60', width=4,
        )
        c.create_text(
            x, y - radius + 14, text='双中心核心区',
            fill='#274b60', font=('Sans', 9, 'bold'),
        )

    @staticmethod
    def _draw_center(c: tk.Canvas, x: float, y: float, name: str, active: bool) -> None:
        # Centers use solid colour blocks so they remain visually dominant even
        # when hundreds of UAV links are displayed.
        # Fully opaque/solid center blocks.  Active and standby use strong
        # fills rather than white/hollow symbols so they remain obvious in a
        # 400-UAV topology.
        fill = '#1f6b35' if active else '#59636d'
        outline = '#154a25' if active else '#3f474e'
        text_fill = '#ffffff'
        c.create_rectangle(x - 42, y - 24, x + 42, y + 24, fill=fill, outline=outline, width=3)
        c.create_text(x, y - 5, text=name, fill=text_fill, font=('Sans', 9, 'bold'))
        c.create_text(x, y + 11, text='ACTIVE' if active else 'STANDBY', fill=text_fill, font=('Sans', 8, 'bold'))

    def _select_node(self, node: int) -> None:
        self.selected_node = node; self.node_id_var.set(str(node)); self._refresh_node_detail(); self._draw_topology()

    def _select_node_from_entry(self) -> None:
        try:
            node = int(self.node_id_var.get())
        except ValueError:
            return
        if node <= 0:
            return
        self._select_node(node)

    def _refresh_node_detail(self) -> None:
        for item in self.node_tree.get_children():
            self.node_tree.delete(item)
        if not self.selected_node:
            self.node_tree.insert('', 'end', values=('提示', '点击拓扑中的UAV，或输入Node ID后定位'))
            return
        st = self.node_states.get(self.selected_node, NodeState(self.selected_node))
        fields = [
            ('Node ID', st.node_id), ('当前SNR', '—' if st.snr_db is None else f'{st.snr_db:.2f} dB'),
            ('风险等级', st.risk_level), ('干扰类型', st.interference), ('当前频段', st.band),
            ('仿真真实位置（不用于拓扑）', '未收到动态位置采样' if st.truth_x_m is None else
             f'({st.truth_x_m:.1f}, {st.truth_y_m:.1f}, {st.truth_z_m:.1f}) m'),
            ('中心距离', '—' if st.truth_distance_m is None else f'{st.truth_distance_m:.1f} m'),
            ('真实速度', '—' if st.speed_mps is None else f'{st.speed_mps:.2f} m/s'),
            ('信道', st.channel), ('MCS', st.mcs), ('功率等级', st.power), ('任务类型', st.task),
            ('授权时隙数', st.slots), ('资源类别', st.resource_class),
            ('资源状态变化', '是' if st.state_changed else '否'),
            ('状态变化次数', st.change_count),
            ('最近变化时刻', '—' if st.last_change_time is None else f'{st.last_change_time:.3f} s'),
            ('预测自愈', st.healing), ('低SNR状态', '是' if st.low_snr else '否'), ('最后事件', st.last_event),
        ]
        for key, value in fields:
            self.node_tree.insert('', 'end', values=(key, value))

    # ------------------------------------------------------------------
    # Timeline
    # ------------------------------------------------------------------
    def _refresh_timeline(self) -> None:
        for item in self.timeline_tree.get_children():
            self.timeline_tree.delete(item)
        for ev in self.timeline_events:
            t = '—' if ev.sim_time is None else f'{ev.sim_time:.3f}s'
            self.timeline_tree.insert('', 'end', values=(t, ev.category, ev.node, ev.text, ev.line_no))

    def _timeline_jump(self, _event=None) -> None:
        sel = self.timeline_tree.selection()
        if not sel:
            return
        vals = self.timeline_tree.item(sel[0], 'values')
        try:
            line_no = int(vals[4])
        except (ValueError, IndexError):
            return
        self.log_module_var.set('全部'); self.only_abnormal_var.set(False); self._render_log_view()
        self.notebook.select(self.log_tab)
        pos = f'{line_no}.0'
        self.log_text.mark_set('insert', pos); self.log_text.see(pos)
        self.log_text.tag_remove('search_current', '1.0', 'end'); self.log_text.tag_add('search_current', pos, f'{line_no}.end')

    # ------------------------------------------------------------------
    # Charts
    # ------------------------------------------------------------------
    @staticmethod
    def _canvas_axes(canvas: tk.Canvas, title: str, y_label: str = '') -> tuple[int, int, int, int]:
        canvas.delete('all')
        w, h = max(canvas.winfo_width(), 300), max(canvas.winfo_height(), 220)
        left, right, top, bottom = 58, w - 20, 32, h - 38
        canvas.create_text(10, 10, text=title, anchor='nw', fill=TEXT, font=('Sans', 10, 'bold'))
        canvas.create_line(left, bottom, right, bottom, fill='#7c8790')
        canvas.create_line(left, top, left, bottom, fill='#7c8790')
        if y_label:
            canvas.create_text(10, (top + bottom) / 2, text=y_label, anchor='w', fill=MUTED, font=('Sans', 8))
        return left, right, top, bottom

    @staticmethod
    def _plot_line(canvas: tk.Canvas, xs: list[float], ys: list[float], title: str, y_label: str, threshold: float | None = None) -> None:
        left, right, top, bottom = UTCGui._canvas_axes(canvas, title, y_label)
        if len(xs) < 2 or not ys:
            canvas.create_text((left + right) / 2, (top + bottom) / 2, text='暂无足够运行采样', fill=MUTED, font=('Sans', 10)); return
        xmin, xmax = min(xs), max(xs); ymin, ymax = min(ys), max(ys)
        if threshold is not None:
            ymin = min(ymin, threshold); ymax = max(ymax, threshold)
        if math.isclose(ymin, ymax):
            ymin -= 1; ymax += 1
        def xy(x, y):
            px = left + (x - xmin) / max(xmax - xmin, 1e-9) * (right - left)
            py = bottom - (y - ymin) / max(ymax - ymin, 1e-9) * (bottom - top)
            return px, py
        pts: list[float] = []
        for x, y in zip(xs, ys):
            pts.extend(xy(x, y))
        canvas.create_line(*pts, fill=ACCENT, width=2)
        for x, y in zip(xs, ys):
            px, py = xy(x, y); canvas.create_oval(px - 2, py - 2, px + 2, py + 2, fill=ACCENT, outline='')
        if threshold is not None:
            p1 = xy(xmin, threshold); p2 = xy(xmax, threshold)
            canvas.create_line(p1[0], p1[1], p2[0], p2[1], fill='#9a6b2b', dash=(5, 3))
        canvas.create_text(left, bottom + 14, text=f'{xmin:.1f}s', anchor='w', fill=MUTED, font=('Sans', 8))
        canvas.create_text(right, bottom + 14, text=f'{xmax:.1f}s', anchor='e', fill=MUTED, font=('Sans', 8))
        canvas.create_text(left - 6, top, text=f'{ymax:.2f}', anchor='e', fill=MUTED, font=('Sans', 8))
        canvas.create_text(left - 6, bottom, text=f'{ymin:.2f}', anchor='e', fill=MUTED, font=('Sans', 8))

    def _refresh_trends(self) -> None:
        for key in self.trend_canvases:
            self._draw_trend_canvas(key)

    def _draw_trend_canvas(self, key: str) -> None:
        canvas = self.trend_canvases.get(key)
        if not canvas:
            return
        samples = sorted(self.progress_samples, key=lambda s: s.sim_time)
        if key == 'traffic':
            xs: list[float] = []; ys: list[float] = []
            packet_bytes = self._live_packet_bytes()
            for a, b in zip(samples, samples[1:]):
                if a.recv is None or b.recv is None or b.sim_time <= a.sim_time:
                    continue
                dt = b.sim_time - a.sim_time; rate_pps = (b.recv - a.recv) / dt
                xs.append(b.sim_time)
                ys.append(rate_pps * packet_bytes * 8 / 1e6)
            self._plot_line(canvas, xs, ys, '实时估算吞吐量趋势', 'Mbps')
        elif key == 'loss':
            xs = []; ys = []
            for a, b in zip(samples, samples[1:]):
                if None in (a.sent, a.recv, b.sent, b.recv) or b.sim_time <= a.sim_time:
                    continue
                ds, dr = b.sent - a.sent, b.recv - a.recv
                if ds <= 0:
                    continue
                xs.append(b.sim_time); ys.append(max(0.0, (ds - dr) / ds * 100.0))
            self._plot_line(canvas, xs, ys, '区间发送/接收差异', '%')
        elif key == 'access':
            xs = [s.sim_time for s in samples if s.total]
            ys = [s.joined / s.total * 100 for s in samples if s.total]
            self._plot_line(canvas, xs, ys, '接入完成度', '%', threshold=100.0)
        elif key == 'summary':
            self._draw_summary_chart(canvas)

    def _draw_summary_chart(self, canvas: tk.Canvas) -> None:
        canvas.delete('all')
        w, h = max(canvas.winfo_width(), 300), max(canvas.winfo_height(), 220)
        canvas.create_text(12, 10, text='时延分布 / 三频段资源', anchor='nw', fill=TEXT, font=('Sans', 10, 'bold'))
        m = self.main_metrics
        latency = [('Avg', m.latency_avg_ms), ('P95', m.latency_p95_ms), ('P99.99', m.latency_p9999_ms), ('Max', m.latency_max_ms)]
        valid = [(k, v) for k, v in latency if v is not None]
        left, top, width, height = 22, 42, w * 0.45, h - 64
        if valid:
            ymax = max(max(v for _, v in valid), 100.0)
            bw = width / max(len(valid), 1)
            for i, (label, val) in enumerate(valid):
                x0 = left + i * bw + 8; x1 = left + (i + 1) * bw - 8
                y1 = top + height; y0 = y1 - val / ymax * height
                canvas.create_rectangle(x0, y0, x1, y1, fill='#879bab', outline='')
                canvas.create_text((x0 + x1) / 2, y0 - 7, text=f'{val:.1f}', fill=TEXT, font=('Sans', 8))
                canvas.create_text((x0 + x1) / 2, y1 + 10, text=label, fill=MUTED, font=('Sans', 8))
            y100 = top + height - 100 / ymax * height
            canvas.create_line(left, y100, left + width, y100, fill='#9a6b2b', dash=(4, 3))
        else:
            canvas.create_text(left + width / 2, top + height / 2, text='暂无时延数据', fill=MUTED)

        bands = [('Sub-6', m.sub6_pct, '#1565c0'), ('mmWave', m.mmwave_pct, '#ef6c00'), ('THz', m.thz_pct, '#2e7d32')]
        xbase = w * 0.56; barw = w * 0.37
        for i, (name, value, band_color) in enumerate(bands):
            y = 62 + i * 44
            canvas.create_text(xbase, y, text=name, anchor='w', fill=TEXT, font=('Sans', 8))
            canvas.create_rectangle(xbase + 65, y - 8, xbase + 65 + barw, y + 8, fill='#edf0f2', outline='')
            if value is not None:
                canvas.create_rectangle(xbase + 65, y - 8, xbase + 65 + barw * min(value, 100) / 100, y + 8, fill=band_color, outline='')
                canvas.create_text(xbase + 70 + barw, y, text=f'{value:.2f}%', anchor='e', fill=TEXT, font=('Sans', 8))
            else:
                canvas.create_text(xbase + 65 + barw / 2, y, text='—', fill=MUTED, font=('Sans', 8))

    # ------------------------------------------------------------------
    # Capacity comparison
    # ------------------------------------------------------------------
    def _load_capacity_comparison(self) -> None:
        self.capacity_rows = []
        if CAPACITY_CSV.exists():
            try:
                with CAPACITY_CSV.open(encoding='utf-8') as f:
                    for row in csv.DictReader(f):
                        row = dict(row); row['_type'] = '容量基线'; self.capacity_rows.append(row)
            except Exception as exc:
                self._append_log(f'[GUI] 容量CSV读取失败: {exc}\n')
        self._try_load_reference_240(add_only=True)
        self._refresh_compare_table(); self._draw_compare_charts()

    def _find_reference_240(self) -> Path | None:
        candidates = sorted((NS3_ROOT / 'logs').glob('utc_clusp_final_regression*.log'), key=lambda p: p.stat().st_mtime, reverse=True) if (NS3_ROOT / 'logs').exists() else []
        return candidates[0] if candidates else None

    def _try_load_reference_240(self, add_only: bool = False) -> None:
        p = self._find_reference_240()
        if not p:
            return
        try:
            m = parse_main_log(p)
            if not add_only and self.main_metrics.n_uavs is None:
                # Do not silently replace current metrics; only keep as comparison reference.
                pass
            self.capacity_rows = [r for r in self.capacity_rows if str(r.get('n_uavs')) != '240' or r.get('_type') != '全功能验收']
            self.capacity_rows.append({
                'n_uavs': '240', 'throughput_mbps': '' if m.throughput_mbps is None else f'{m.throughput_mbps:.2f}',
                'loss_pct': '' if m.loss_pct is None else f'{m.loss_pct:.2f}', 'latency_p9999_ms': '' if m.latency_p9999_ms is None else f'{m.latency_p9999_ms:.3f}',
                'latency_max_ms': '' if m.latency_max_ms is None else f'{m.latency_max_ms:.3f}', 'latency_over_100': '' if m.latency_over_100 is None else str(m.latency_over_100),
                'reallocation_max_ms': '' if m.reallocation_max_ms is None else f'{m.reallocation_max_ms:.3f}', 'stable_business': '全功能PASS' if (m.latency_max_ms or 999) <= 100 else '参考', '_type': '全功能验收',
            })
        except Exception:
            pass

    def _refresh_compare_table(self) -> None:
        for i in self.compare_tree.get_children():
            self.compare_tree.delete(i)
        def nkey(r):
            try: return int(r.get('n_uavs', 0))
            except ValueError: return 0
        for r in sorted(self.capacity_rows, key=nkey):
            stable = r.get('stable_business', '')
            tag = 'REF' if r.get('_type') == '全功能验收' else ('PASS' if stable == 'PASS' else 'FAIL' if stable == 'FAIL' else 'REF')
            self.compare_tree.insert('', 'end', values=(r.get('n_uavs',''), r.get('_type',''), r.get('throughput_mbps',''), r.get('loss_pct',''), r.get('latency_p9999_ms',''), r.get('latency_max_ms',''), r.get('latency_over_100',''), r.get('reallocation_max_ms',''), stable), tags=(tag,))

    def _draw_compare_charts(self) -> None:
        if not hasattr(self, 'compare_throughput_canvas'):
            return
        capacity = [r for r in self.capacity_rows if r.get('_type') == '容量基线']
        def vals(key):
            xs, ys = [], []
            for r in capacity:
                try:
                    xs.append(float(r['n_uavs'])); ys.append(float(r[key]))
                except (KeyError, ValueError, TypeError):
                    pass
            return xs, ys
        x, y = vals('throughput_mbps')
        self._plot_line(self.compare_throughput_canvas, x, y, '容量基线吞吐量', 'Mbps', threshold=100.0)
        x, y = vals('latency_max_ms')
        self._plot_line(self.compare_latency_canvas, x, y, '容量基线最大端到端时延', 'ms', threshold=100.0)

    # ------------------------------------------------------------------
    # File / export helpers
    # ------------------------------------------------------------------
    def open_results(self) -> None:
        try:
            _open_with_system(RESULT_ROOT)
        except Exception as exc:
            messagebox.showerror('无法打开目录', str(exc))

    def export_summary(self) -> None:
        out = RESULT_ROOT / f'acceptance_summary_{datetime.now():%Y%m%d_%H%M%S}.txt'
        self._write_summary(RESULT_ROOT, explicit_path=out)
        messagebox.showinfo('导出完成', str(out))

    def _write_summary(self, run_dir: Path, explicit_path: Path | None = None) -> Path:
        out = explicit_path or (Path(run_dir) / 'acceptance_summary.txt')
        s = self._acceptance_states(); passed = sum(v is True for v in s.values())
        m, b = self.main_metrics, self.ber_metrics
        sv = lambda v: '通过' if v is True else '未通过' if v is False else '未测试'
        tag_rate = None
        if m.tag_success is not None and m.tag_fail is not None and m.tag_success + m.tag_fail:
            tag_rate = m.tag_fail / (m.tag_success + m.tag_fail) * 100
        lines = [
            'CLUSP 最终验收汇总', '=' * 72, f'生成时间：{datetime.now():%Y-%m-%d %H:%M:%S}', f'最终验收：{passed}/6', '',
            f'1. 部署时间≤30分钟：{sv(s["deployment"])}  实测：{"—" if m.deployment_ms is None else f"{m.deployment_ms/1000:.3f} s"}',
            f'2. 通信容量≥100 Mbps：{sv(s["throughput"])}  实测：{self._fmt(m.throughput_mbps," Mbps",2)}',
            f'   最终工作量吞吐量：{self._fmt(m.final_workload_throughput_mbps," Mbps",2)}；实际运行吞吐量：{self._fmt(m.actual_run_throughput_mbps," Mbps",2)}',
            f'3. 链路时延≤100 ms：{sv(s["latency"])}  最大：{self._fmt(m.latency_max_ms," ms")}；>100ms={m.latency_over_100}',
            f'4. 系统误码率≤1e-3（0 dB）：{sv(s["ber"])}  DSSS解扩后纠错前实测BER={self._fmt_sci(b.measured_ber)}；重复码后BER={self._fmt_sci(b.post_repetition_ber)}；残余BER={self._fmt_sci(b.residual_ber)}',
            f'5. 重分配时间≤200 ms：{sv(s["reallocation"])}  最坏：{self._fmt(m.reallocation_max_ms," ms")}',
            f'6. 规模接入≥200：{sv(s["uavs"])}  接入：{self._fmt_uavs(m)}', '',
            f'未最终送达率（旧口径）：{self._fmt(m.loss_pct,"%")}',
            f'明确丢弃率：{self._fmt(m.explicit_drop_pct,"%")}',
            f'业务生命周期（生成/已调度/最终送达/源端待发/中心待转发/明确丢弃）：{m.generated_packets}/{m.scheduled_packets}/{m.delivered_packets}/{m.source_pending_packets}/{m.center_pending_packets}/{m.explicit_drop_packets}',
            f'业务窗口/实际结束/排空：{self._fmt(m.sim_time_s," s",6)}/{self._fmt(m.actual_end_time_s," s",6)}/{self._fmt(m.drain_time_ms," ms",3)}；状态={m.drain_state or "—"}',
            f'P99.99：{self._fmt(m.latency_p9999_ms," ms")}',
            f'DQN：{self._dqn_text(m)}', f'MIMO并发对：{m.mimo_pairs}', f'NOMA并发对：{m.noma_pairs}',
            f'认证成功/失败：{m.auth_success}/{m.auth_fail}', f'Tag成功/失败：{m.tag_success}/{m.tag_fail}',
            f'Tag失败率：{"—" if tag_rate is None else f"{tag_rate:.6f}%"}', f'重放拒绝：{m.replay_reject}', f'明文验证失败：{m.plaintext_fail}',
            f'中心切换请求/成功/失败：{m.failover_requests}/{m.failover_successes}/{m.failover_failures}',
            f'中心切换：{m.failover_from}→{m.failover_to}；epoch {m.epoch_before}→{m.epoch_after}；时延={self._fmt(m.failover_ms," ms")}；双Active冲突={m.split_brain_conflicts}；UAV确认={m.uav_switch_acks}',
            f'正式配置一致性：{sv(m.config_consistent)}；AI模型加载：{sv(m.ai_model_loaded)}',
            f'BER受影响帧：{b.affected_frames}（上行={b.affected_uplink_frames} 下行={b.affected_downlink_frames}）；CRC通过/拒绝={b.crc_passed_frames}/{b.crc_rejected_frames}；送达率={self._fmt(b.delivery_pct,"%",2)}',
            '', 'GUI运行配置：', f'- 场景预设：{self.preset_var.get()}', f'- UAV：{self.n_var.get()}', f'- 业务生成时长：{self.sim_var.get()} s', f'- 最大排空时长：{self.parameter_vars["maxDrainTime"].get()} s（0=不限）', f'- seed：{self.seed_var.get()}', f'- errorRate：{self.error_rate_var.get()}', f'- centerTrafficRatio：{self.center_ratio_var.get()}', f'- 调度：{self.scheduler_var.get()}',
            '', '证据LOG：', f'- 主/当前场景：{m.log_file}', f'- BER：{b.log_file}',
        ]
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text('\n'.join(lines) + '\n', encoding='utf-8')
        out.with_suffix('.json').write_text(json.dumps({'acceptance': s, 'main_metrics': asdict(m), 'ber_metrics': asdict(b)}, ensure_ascii=False, indent=2), encoding='utf-8')
        return out


if __name__ == '__main__':
    startup_errors = []
    if not NS3_ROOT.exists():
        startup_errors.append(f'找不到ns-3目录：{NS3_ROOT}')
    if not NS3_SCRIPT.exists():
        startup_errors.append(f'找不到ns3启动脚本：{NS3_SCRIPT}')
    if not (NS3_ROOT / 'scratch' / 'utc-sim.cc').exists():
        startup_errors.append(f"找不到CLUSP入口：{NS3_ROOT / 'scratch' / 'utc-sim.cc'}")
    if startup_errors:
        root = tk.Tk(); root.withdraw()
        messagebox.showerror(
            'CLUSP',
            '\n'.join(startup_errors) +
            '\n\n可设置环境变量 CLUSP_NS3_ROOT 指定ns-3根目录。'
        )
        sys.exit(2)
    UTCGui().mainloop()
