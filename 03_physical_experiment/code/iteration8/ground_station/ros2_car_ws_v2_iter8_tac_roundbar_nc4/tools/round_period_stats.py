#!/usr/bin/env python3
"""round_period_stats.py — 统计「大迭代周期」的分布(逐车 + 六车合计)。

数据来源: 实验数据记录/<批次>/car1.txt ~ car6.txt
  car_agent 每次迭代写一行; 每轮最后一步(k_self = Maxiter-1)行尾多一列 dt(秒) = 该轮大迭代周期。

  列布局: k u_aim0 u_aim1 px py u0 u1 λ1..λN dt [|G_i|²] [τ_self] [τ_link_to_car1..carN]
    原版 ros2_car_ws_v2        : 非轮末行 13 列, 轮末行 14 列
    步长改造版(只有 |G_i|²)   : 非轮末行 13 列, 轮末行 15 列   (2026-09-14 12:49 及之前的二进制)
    步长改造版(+ 步长取值)     : 非轮末行 13 列, 轮末行 16+N 列 (2026-09-14 15:5x 起的二进制,
                                  见 tools/step_size_report.py)
  ⇒ dt 恒为第 14 列, 只认 len(parts) >= 14 的行, 三种格式都能读。
    |G_i|² 在第 15 列(没有则为 nan; 它是 W⁻¹ 步长的分母)。
    (基数列数 = 7 + N_车: N=6 → 13; N=8 时是 15/16, 但本演示固定 6 车)

⚠ 车上的 carN.txt 是「agent 本次启动以来」的全部日志, 会横跨多次实验:
  未使能/停车期间不进行轮次, 那段空档在日志里表现为一个很大的 dt(秒级~分钟级)。
  所以要先切出「本次实验」这一段。

用法:
  # 1) 全部轮次(含历史, 均值会被空闲空档拉高, 只看 P50/P95)
  python3 tools/round_period_stats.py ~/桌面/实验数据记录/0914_0045

  # 2) 只统计「最后一个空闲空档之后」的轮次 = 最后一次实验
  python3 tools/round_period_stats.py --since-gap ~/桌面/实验数据记录/0914_0045

  # 3) 第二批里「超出第一批」的部分: 先跳过与 0914_0045 相同的历史前缀, 再切最后一段
  python3 tools/round_period_stats.py --since-gap --trim-like ~/桌面/实验数据记录/0914_0045 \
      ~/桌面/实验数据记录/0914_0047

  --since-gap [秒]  空闲空档阈值, 默认 1.0; 也接受 --since-gap=2
  --trim-like DIR   对每台车, 跳过与 DIR/carN.txt 行数相同的前缀(两批若共享历史则前缀逐字节相同)
  --drop-first N    每段丢掉开头 N 轮(段首轮含"从停车/空闲恢复"的延迟, 不是稳态周期)
"""
import sys
import os

CARS = range(1, 7)


def pct(sorted_v, p):
    """线性插值分位数(与 numpy.percentile 默认一致)。"""
    if not sorted_v:
        return float('nan')
    k = (len(sorted_v) - 1) * p
    f = int(k)
    c = min(f + 1, len(sorted_v) - 1)
    return sorted_v[f] + (sorted_v[c] - sorted_v[f]) * (k - f)


def read_rounds(path, since_gap=None, skip_rows=0, drop_first=0):
    """返回 (每轮大迭代周期列表[秒], 每轮 |G_i|² 列表[旧格式为 nan])。"""
    if not os.path.isfile(path):
        return [], []
    with open(path, errors='ignore') as fh:
        rows = fh.readlines()
    rows = rows[skip_rows:]
    vals, g2s = [], []
    for line in rows:
        parts = line.split()
        if len(parts) < 14:                # 只有轮末行才有 dt(dt 恒为第 14 列)
            continue
        try:
            dt = float(parts[13])
        except ValueError:
            continue
        g2 = float(parts[14]) if len(parts) >= 15 else float('nan')
        if since_gap is not None and dt > since_gap:
            vals, g2s = [], []             # 空闲空档 ⇒ 前面那些轮不属于本次实验
            continue
        vals.append(dt)
        g2s.append(g2)
    if drop_first:
        vals, g2s = vals[drop_first:], g2s[drop_first:]
    return vals, g2s


def n_rows(path):
    if not os.path.isfile(path):
        return 0
    with open(path, errors='ignore') as fh:
        return sum(1 for _ in fh)


def stats(vals):
    v = sorted(vals)
    n = len(v)
    if not n:
        return dict(n=0)
    return {
        'n': n,
        'mean': sum(v) / n,
        'min': v[0],
        'p50': pct(v, 0.50),
        'p90': pct(v, 0.90),
        'p95': pct(v, 0.95),
        'p99': pct(v, 0.99),
        'max': v[-1],
    }


def fmt_row(label, s):
    if s['n'] == 0:
        return f"  {label:<10} 无数据"
    return (f"  {label:<10} {s['n']:>6}  "
            f"{s['mean']*1000:>7.1f} {s['p50']*1000:>7.1f} {s['p90']*1000:>7.1f} "
            f"{s['p95']*1000:>7.1f} {s['p99']*1000:>7.1f} {s['max']*1000:>8.1f} "
            f"{s['min']*1000:>7.1f}")


def main():
    args = sys.argv[1:]
    since_gap = None
    trim_like = None
    drop_first = 0
    while args:
        a = args[0]
        if a == '--since-gap':
            args.pop(0)
            since_gap = 1.0
            if args:
                try:
                    since_gap = float(args[0])
                    args.pop(0)
                except ValueError:
                    pass
        elif a.startswith('--since-gap='):
            since_gap = float(a.split('=', 1)[1]); args.pop(0)
        elif a == '--trim-like':
            args.pop(0); trim_like = args.pop(0).rstrip('/')
        elif a.startswith('--trim-like='):
            trim_like = a.split('=', 1)[1].rstrip('/'); args.pop(0)
        elif a == '--drop-first':
            args.pop(0); drop_first = int(args.pop(0))
        else:
            break
    dirs = [d.rstrip('/') for d in args if os.path.isdir(d)]
    if not dirs:
        print(__doc__)
        return 1

    for d in dirs:
        name = os.path.basename(d)
        print("═" * 78)
        print(f"■ {name}"
              + (f"   (只取最后一个 >{since_gap:g}s 空档之后的轮次)" if since_gap is not None else "")
              + (f"   (已跳过与 {os.path.basename(trim_like)} 相同的前缀)" if trim_like else ""))
        print("═" * 78)
        print(f"  {'':<10} {'轮数':>6}  {'均值':>7} {'P50':>7} {'P90':>7} {'P95':>7} {'P99':>7} {'最大':>8} {'最小':>7}   (ms)")
        allv, allg2 = [], []
        for n in CARS:
            skip = n_rows(os.path.join(trim_like, f'car{n}.txt')) if trim_like else 0
            vals, g2s = read_rounds(os.path.join(d, f'car{n}.txt'), since_gap, skip, drop_first)
            allv += vals
            allg2 += [g for g in g2s if g == g]      # 滤掉 nan(旧格式没有这一列)
            print(fmt_row(f'car{n}', stats(vals)))
        print("  " + "-" * 76)
        s = stats(allv)
        print(fmt_row('六车合计', s))
        if s['n']:
            span = s['n'] / len(list(CARS)) * s['p50']   # 每车平均轮数 × P50
            print(f"  本次实验活动时长 ≈ {span:.0f} s(每车平均 {s['n']/6:.0f} 轮 × P50);最慢 5 轮(ms): "
                  + ", ".join(f"{x*1000:.1f}" for x in sorted(allv, reverse=True)[:5]))
        if allg2:
            g = sorted(allg2)
            print(f"  |G_i|²(论文步长分母, 每轮一个值, n={len(g)}): 最小 {g[0]:.2f}  "
                  f"P50 {pct(g,0.5):.2f}  P90 {pct(g,0.9):.2f}  最大 {g[-1]:.2f}")
            print(f"  ⇒ 实际用到的链路步长 2/(|G_i|²+|G_j|²) ∈ [{1.0/g[-1]:.3f}, {1.0/g[0]:.3f}];"
                  f" 局部步长 2/|G_i|² ∈ [{2.0/g[-1]:.3f}, {2.0/g[0]:.3f}]")
        print()
    return 0


if __name__ == '__main__':
    sys.exit(main())
