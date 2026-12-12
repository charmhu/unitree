# -*- coding: utf-8 -*-
"""
实验数据处理工具（论文实验 4.1~4.4）
====================================
负责：
  * 实验数据目录管理（科研/实验数据/<实验名>_<日期时间>/）
  * CSV 原始数据 / 事件 / 指标汇总写出
  * 阶跃响应、线性拟合等指标计算
  * matplotlib 中文论文风格出图（300 dpi PNG）
数据约定（来自 ServoWorker 录制）：
  rows: (t, mode, pos_rel_deg, speed_dps, torque_nm)
  events: (t, name)
"""

import csv
import math
import os
import time

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

# 中文字体（Windows 自带微软雅黑/黑体）
plt.rcParams['font.sans-serif'] = ['Microsoft YaHei', 'SimHei', 'Arial Unicode MS']
plt.rcParams['axes.unicode_minus'] = False
plt.rcParams['figure.dpi'] = 100

G = 9.80665  # 重力加速度 m/s²

BASE_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        '科研', '实验数据')


# ----------------------------------------------------------------------------
# 目录与 CSV
# ----------------------------------------------------------------------------
def new_run_dir(exp_name: str) -> str:
    folder = os.path.join(BASE_DIR, '%s_%s' % (
        exp_name, time.strftime('%m%d_%H%M%S')))
    os.makedirs(folder, exist_ok=True)
    return folder


def write_csv(path: str, header, rows):
    with open(path, 'w', newline='', encoding='utf-8-sig') as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def save_raw(folder: str, rows, events):
    write_csv(os.path.join(folder, '原始数据_100Hz.csv'),
              ['时间戳s', '模式', '相对角度_deg', '转速_deg_s', '力矩_Nm'],
              rows)
    write_csv(os.path.join(folder, '事件打点.csv'),
              ['时间戳s', '事件'], events)


def save_summary_txt(folder: str, title: str, lines):
    with open(os.path.join(folder, '指标汇总.txt'), 'w',
              encoding='utf-8') as f:
        f.write(title + '\n' + '=' * 60 + '\n')
        f.write('\n'.join(lines))


# ----------------------------------------------------------------------------
# 基础数学
# ----------------------------------------------------------------------------
def linfit(x, y):
    """y = k*x + b，返回 k, b, R²。"""
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    if len(x) < 2:
        return 0.0, 0.0, 0.0
    k, b = np.polyfit(x, y, 1)
    yp = k * x + b
    ss_res = float(np.sum((y - yp) ** 2))
    ss_tot = float(np.sum((y - np.mean(y)) ** 2))
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 1e-15 else 1.0
    return float(k), float(b), float(r2)


def rows_in(rows, t0, t1):
    return [r for r in rows if t0 <= r[0] < t1]


# ----------------------------------------------------------------------------
# 实验1：力矩标定
# ----------------------------------------------------------------------------
def finish_calibration(folder: str, points):
    """
    points: [(标准力矩_Nm, 反馈力矩_Nm, 质量kg, 力臂m, 方向), ...]
    线性拟合 反馈 = k*标准 + b，出图，返回 (k, b, r2, 最大相对误差%)。
    """
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    k, b, r2 = linfit(xs, ys)
    # 最大引用误差（按满量程 1.5 N·m 计）
    errs = [abs(y - (k * x + b)) for x, y in zip(xs, ys)]
    fs_err = max(errs) / 1.5 * 100.0
    max_pt = max(errs) / max(abs(v) for v in ys) * 100.0 if ys else 0.0

    write_csv(os.path.join(folder, '标定数据.csv'),
              ['标准力矩_Nm', '反馈力矩_Nm', '砝码质量_kg', '力臂_m', '方向'],
              points)
    write_csv(os.path.join(folder, '拟合结果.csv'),
              ['项目', '数值'],
              [['增益k', k], ['零点偏置b_Nm', b], ['决定系数R2', r2],
               ['满量程引用误差_pct', fs_err],
               ['最大单点相对误差_pct', max_pt]])

    fig, ax = plt.subplots(figsize=(6, 4.5))
    ax.scatter(xs, ys, s=45, color='#2563eb', zorder=3, label='实测点')
    xx = np.linspace(min(xs + [0]) * 1.1 - 0.02, max(xs + [0]) * 1.1 + 0.02, 50)
    ax.plot(xx, k * xx + b, 'r-', lw=1.6,
            label='拟合 y=%.3fx%+.3f\n$R^2$=%.4f' % (k, b, r2))
    ax.plot(xx, xx, '--', color='#9aa7bd', lw=1, label='理想 y=x')
    ax.axhline(0, color='#cccccc', lw=0.8)
    ax.axvline(0, color='#cccccc', lw=0.8)
    ax.set_xlabel('标准力矩 (N·m)')
    ax.set_ylabel('电机反馈力矩 (N·m)')
    ax.set_title('力矩反馈静态标定（力臂+砝码）')
    ax.legend(loc='upper left', fontsize=9)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(folder, '图_力矩标定.png'), dpi=300)
    plt.close(fig)

    save_summary_txt(folder, '实验1 力矩标定结果', [
        '拟合：反馈力矩 = %.4f × 标准力矩 %+.4f N·m' % (k, b),
        '决定系数 R² = %.4f' % r2,
        '满量程(1.5 N·m)引用误差 = %.2f %%' % fs_err,
        '最大单点相对误差 = %.2f %%' % max_pt,
    ])
    return k, b, r2, fs_err


# ----------------------------------------------------------------------------
# 实验2：舵角阶跃响应
# ----------------------------------------------------------------------------
def analyze_step(folder: str, rows, events, dwell_s: float):
    """
    事件 'step:<rep>:<target>' 为各次阶跃起点。
    返回指标行列表，并绘制首循环各幅值响应曲线。
    """
    marks = [(t, n) for t, n in events if n.startswith('step:')]
    results = []
    rep0_curves = {}

    for t0, name in marks:
        rep, tgt = name.split(':')[1:]
        rep, tgt = int(rep), float(tgt)
        seg = rows_in(rows, t0 - 0.3, t0 + dwell_s)
        post = [r for r in seg if r[0] >= t0]
        pre = [r for r in seg if r[0] < t0]
        if len(post) < 20:
            continue
        t = np.array([r[0] - t0 for r in post])
        ang = np.array([r[2] for r in post])
        base = float(np.mean([r[2] for r in pre])) if pre else ang[0]
        y = ang - base

        steady = float(np.mean(y[t >= dwell_s - 0.5]))
        sse = steady - tgt
        band = max(0.5, 0.02 * abs(tgt))
        # 调节时间：此后所有点都在带内
        inside = np.abs(y - tgt) <= band
        ts_settle = np.nan
        for i in range(len(inside)):
            if inside[i:].all():
                ts_settle = float(t[i])
                break
        # 超调
        if tgt > 0:
            os_pk = float(max(0.0, np.max(y) - tgt))
        else:
            os_pk = float(max(0.0, tgt - np.min(y)))
        os_pct = os_pk / abs(tgt) * 100.0 if tgt != 0 else 0.0
        # 峰值时间
        ipk = int(np.argmax(np.abs(y)))
        tp = float(t[ipk])
        results.append({
            'rep': rep, 'target': tgt, 'steady': steady + base,
            'sse_deg': sse, 'overshoot_pct': os_pct,
            'ts_s': ts_settle, 'tp_s': tp,
        })
        if rep == 1:
            rep0_curves[tgt] = (t, ang - base)

    # 汇总（按目标角分组）
    summary_rows = []
    targets = sorted({r['target'] for r in results})
    for tgt in targets:
        rs = [r for r in results if r['target'] == tgt]
        summary_rows.append([
            tgt, len(rs),
            np.mean([r['sse_deg'] for r in rs]),
            np.std([r['sse_deg'] for r in rs]),
            np.mean([r['overshoot_pct'] for r in rs]),
            np.nanmean([r['ts_s'] for r in rs]),
            np.nanstd([r['ts_s'] for r in rs]),
        ])

    write_csv(os.path.join(folder, '阶跃指标_逐次.csv'),
              ['重复', '目标角_deg', '稳态角_deg', '稳态误差_deg',
               '超调量_pct', '调节时间_s', '峰值时间_s'],
              [[r['rep'], r['target'], r['steady'], r['sse_deg'],
                r['overshoot_pct'], r['ts_s'], r['tp_s']] for r in results])
    write_csv(os.path.join(folder, '阶跃指标_汇总.csv'),
              ['目标角_deg', '次数', '稳态误差均值_deg', '稳态误差标准差',
               '超调均值_pct', '调节时间均值_s', '调节时间标准差_s'],
              summary_rows)

    # 图：首循环各幅值
    if rep0_curves:
        fig, ax = plt.subplots(figsize=(6.5, 4.5))
        colors = plt.cm.viridis(np.linspace(0, 0.9, len(rep0_curves)))
        for (tgt, (t, y)), c in zip(sorted(rep0_curves.items()), colors):
            ax.plot(t, y, color=c, lw=1.4, label='%+.0f°' % tgt)
            ax.axhline(tgt, color=c, ls=':', lw=0.8, alpha=0.6)
        ax.axhline(0, color='#999999', lw=0.8)
        ax.set_xlabel('时间 (s)')
        ax.set_ylabel('舵角变化 (°)')
        ax.set_title('舵角阶跃响应（首次循环各幅值）')
        ax.legend(ncol=2, fontsize=8, title='目标角')
        ax.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(folder, '图_阶跃响应.png'), dpi=300)
        plt.close(fig)

    lines = ['目标角(°)  次数  稳态误差(°)  超调(%)  调节时间(s)']
    for row in summary_rows:
        lines.append('%+8.1f  %3d  %+.3f±%.3f  %5.2f  %.3f±%.3f'
                     % (row[0], row[1], row[2], row[3], row[4], row[5], row[6]))
    save_summary_txt(folder, '实验2 舵角阶跃响应结果', lines)
    return summary_rows


# ----------------------------------------------------------------------------
# 实验3：阻尼特性
# ----------------------------------------------------------------------------
def analyze_damping(folder: str, rows, events, dur_s: float):
    """
    事件 'kd:<设定值>' 为每段开始。对 |ω|>5°/s 的数据做 τ = a·ω + b 拟合。
    """
    marks = [(t, n) for t, n in events if n.startswith('kd:')]
    seg_results = []
    plot_data = []
    for t0, name in marks:
        kd_set = float(name.split(':')[1])
        seg = rows_in(rows, t0, t0 + dur_s)
        w = np.array([math.radians(r[3]) for r in seg])
        tau = np.array([r[4] for r in seg])
        m = np.abs(w) > math.radians(5.0)   # 只取转动速度>5°/s
        if m.sum() < 20:
            seg_results.append([kd_set, 0, np.nan, np.nan, np.nan])
            continue
        a, b, r2 = linfit(w[m], tau[m])
        seg_results.append([kd_set, int(m.sum()), a, b, r2])
        plot_data.append((kd_set, w[m], tau[m], a, b))

    write_csv(os.path.join(folder, '阻尼拟合.csv'),
              ['设定Kd_Nm_per_rads', '有效样本数', '拟合斜率',
               '拟合截距_Nm', 'R2'], seg_results)

    if plot_data:
        fig, ax = plt.subplots(figsize=(6.5, 4.5))
        colors = plt.cm.plasma(np.linspace(0, 0.85, len(plot_data)))
        for (kd, w, tau, a, b), c in zip(plot_data, colors):
            ax.scatter(np.degrees(w[::3]), tau[::3], s=8, color=c, alpha=0.45)
            xx = np.linspace(w.min(), w.max(), 20)
            ax.plot(np.degrees(xx), a * xx + b, color=c, lw=1.8,
                    label='Kd=%.2f (拟合%.3f)' % (kd, a))
        ax.axhline(0, color='#999999', lw=0.8)
        ax.axvline(0, color='#999999', lw=0.8)
        ax.set_xlabel('转动速度 (°/s)')
        ax.set_ylabel('输出力矩 (N·m)')
        ax.set_title('不同阻尼系数下的手动操舵力矩-速度关系')
        ax.legend(fontsize=8)
        ax.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(folder, '图_阻尼特性.png'), dpi=300)
        plt.close(fig)

    lines = ['设定Kd   样本数  拟合斜率   R²']
    for r in seg_results:
        lines.append('%5.2f  %6d  %+.4f  %.4f' % (r[0], r[1], r[2], r[4]))
    save_summary_txt(folder, '实验3 手动阻尼特性结果', lines)
    return seg_results


# ----------------------------------------------------------------------------
# 实验4：碰撞检测
# ----------------------------------------------------------------------------
def analyze_collision(folder: str, events):
    """
    事件：'trial:<阈值>:<序号>' 为每次试验开始；
          'col_cross' 首次超阈值；'col_release' 释放完成。
    """
    trials = [(t, n) for t, n in events if n.startswith('trial:')]
    detail = []
    for j, (t0, name) in enumerate(trials):
        thr_s, idx = name.split(':')[1:]
        thr, idx = float(thr_s), int(idx)
        # 只在本次 trial 标记与下一次 trial 标记之间配对，避免跨试验误配
        t_end = trials[j + 1][0] if j + 1 < len(trials) else float('inf')
        cross = rel = None
        for t, n in events:
            if t < t0 or t >= t_end:
                continue
            if n == 'col_cross' and cross is None:
                cross = t
            elif n == 'col_release' and cross is not None:
                rel = t
                break
        ok = rel is not None
        dt_ms = (rel - cross) * 1000.0 if ok else None
        detail.append([thr, idx, 1 if ok else 0, dt_ms])

    write_csv(os.path.join(folder, '碰撞检测_逐次.csv'),
              ['阈值_Nm', '序号', '是否成功释放', '响应时间_ms'], detail)

    summary = []
    for thr in sorted({d[0] for d in detail}):
        rs = [d for d in detail if d[0] == thr]
        oks = [d[3] for d in rs if d[2]]
        rate = len(oks) / len(rs) * 100.0
        summary.append([thr, len(rs), len(oks), rate,
                        float(np.mean(oks)) if oks else np.nan,
                        float(np.min(oks)) if oks else np.nan,
                        float(np.max(oks)) if oks else np.nan,
                        float(np.std(oks)) if oks else np.nan])
    write_csv(os.path.join(folder, '碰撞检测_汇总.csv'),
              ['阈值_Nm', '试验次数', '成功次数', '成功率_pct',
               '响应均值_ms', '最小_ms', '最大_ms', '标准差_ms'], summary)

    if summary:
        fig, ax1 = plt.subplots(figsize=(6.5, 4.5))
        thrs = [r[0] for r in summary]
        means = [r[4] for r in summary]
        stds = [r[7] for r in summary]
        ax1.bar([str(t) for t in thrs], means, yerr=stds,
                color='#2563eb', alpha=0.8, capsize=5, width=0.55,
                label='响应时间')
        ax1.set_xlabel('力矩阈值 (N·m)')
        ax1.set_ylabel('释放响应时间 (ms)', color='#2563eb')
        ax1.tick_params(axis='y', labelcolor='#2563eb')
        ax1.set_title('碰撞检测释放响应时间与成功率')
        for i, r in enumerate(summary):
            ax1.text(i, means[i] + stds[i] + 1.5,
                     '%.0f ms\n成功率%.0f%%' % (means[i], r[3]),
                     ha='center', fontsize=9)
        ax1.grid(axis='y', alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(folder, '图_碰撞检测.png'), dpi=300)
        plt.close(fig)

    lines = ['阈值(Nm) 次数 成功 成功率 均值ms 最小 最大 标准差']
    for r in summary:
        lines.append('%6.2f  %3d  %3d  %5.1f%%  %5.1f  %5.1f  %5.1f  %5.2f'
                     % tuple(r))
    save_summary_txt(folder, '实验4 碰撞检测结果', lines)
    return summary
