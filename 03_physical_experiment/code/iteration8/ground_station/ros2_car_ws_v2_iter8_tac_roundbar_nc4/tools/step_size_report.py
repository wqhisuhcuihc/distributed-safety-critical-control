#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""step_size_report.py — 看「论文 W⁻¹ 步长」的实际取值(逐车统计 + 最紧时刻 + 逐轮表)

背景(详见 src/car_agent/src/car_agent.cpp 文件头):
  原版程序用常数步长 τ_λ = 0.4;论文版用逐约束、逐轮次的对角步长 W⁻¹(t_k),其分量是
    · 链路 (i,j): τ_link = 2 / (|G_i|² + |G_j|²)
    · 速度盒     : τ_self = 2 / |G_i|²        (|G_i|² = 2 + λ_max(Σ_邻居方向外积) ∈ [3, 2+l_i])
  邻居越多越挤 ⇒ |G_i|² 越大 ⇒ 步长越小。本脚本把 carN.txt 里记录的这些步长读出来。

数据来源: 实验数据记录/<批次>/car1.txt ~ car6.txt(直接给若干 carN.txt 也行)。
  轮末行(k_self = Maxiter-1)列布局(与 tools/collect_data.sh 生成的 README.txt 一致):
     1 k_self | 2,3 u_aim | 4,5 pose | 6,7 u | 8..(7+N) λ | 14 dt | 15 |G_i|²
     16 τ_self | 17..(16+N) 到 car1..carN 的 τ_link(本车列与不活跃链路为 0)
  ⚠ 2026-09-14 12:49 之前的车端二进制只有到 |G_i|²(15 列),没有 τ 列 —— 那时本脚本会
    用 τ_self = 2/|G_i|² 反算(与车端 selfStep() 同一个式子)并标注「反算」,
    链路步长则需要邻居的 |G_j|²,那时没有记录 ⇒ 无法给出(脚本会明说)。

用法:
  python3 tools/step_size_report.py ~/桌面/实验数据记录/0914_1532_新版步长
  python3 tools/step_size_report.py --car 3 ~/桌面/实验数据记录/<批次>      # 只看 car3
  python3 tools/step_size_report.py --since-gap 2 <批次>                  # 只统计最后一次实验
  python3 tools/step_size_report.py --table 60 --tightest 15 <批次>        # 逐轮表 + 最紧的 15 轮
  python3 tools/step_size_report.py --csv /tmp/steps.csv <批次>            # 导出逐轮明细

  # 多批次横向对比(每批只打"六车合计"一块, 便于放进表格):
  python3 tools/step_size_report.py --brief ~/桌面/实验数据记录/0914_16*

选项:
  --car N          只报告 carN
  --since-gap S    只统计「最后一个 >S 秒的空闲空档」之后的轮次(默认 1.0; 传 0 = 全部)
  --tightest N     列出步长最小的 N 轮(默认 10; 0 = 不列)
  --table [N]      打印逐轮表(默认 40 行, 按时间顺序; N=0 = 全打; 不传 --table 就不打表)
  --brief          只打每批次的「六车合计」汇总(多批次对比用)
  --csv FILE       逐轮明细写 CSV(列: car,seq,t_round,g2,tau_self,tau_link_to_<车号>...)
  --tau-const X    常数步长对照值, 默认 0.4(goal_host 的 tau_lambda 默认值)
"""
import os
import sys

TAU_CONST_DEFAULT = 0.4


def pct(sorted_vals, q):
    """已排序列表的分位数(q ∈ [0,1]), 线性插值。"""
    if not sorted_vals:
        return float('nan')
    if len(sorted_vals) == 1:
        return sorted_vals[0]
    pos = q * (len(sorted_vals) - 1)
    lo = int(pos)
    hi = min(lo + 1, len(sorted_vals) - 1)
    frac = pos - lo
    return sorted_vals[lo] * (1 - frac) + sorted_vals[hi] * frac


def fmt(v, nd=3, dash='   —  '):
    return dash if v is None else ('%.*f' % (nd, v))


def read_rounds(path, since_gap):
    """读一台车的 carN.txt, 返回轮末行明细列表(只保留最后一个空闲空档之后的段)。

    每项: dict(seq=段内第几轮, t=段内累计秒(Σdt), dt, g2, tau_self, tau_link={目标车号: 步长})
    """
    if not os.path.isfile(path):
        return []
    seg = []
    t = 0.0
    seq = 0
    with open(path, errors='ignore') as fh:
        for line in fh:
            parts = line.split()
            if len(parts) < 14:            # 只有轮末行才有 dt(恒为第 14 列)
                continue
            try:
                dt = float(parts[13])
            except ValueError:
                continue
            if since_gap is not None and dt > since_gap:
                seg, t, seq = [], 0.0, 0        # 空闲空档 ⇒ 前面的轮次不属于本次实验
                continue
            t += dt
            seq += 1
            g2 = float(parts[14]) if len(parts) >= 15 else None
            # 步长列: 第 16 列 τ_self, 第 17.. 列 到各车(按车号顺序、跳过本车)的 τ_link
            tau_self = tau_links = None
            links = {}
            if len(parts) >= 16:
                tau_self = float(parts[15])
                car_id = None
                for cand in range(1, 9):   # 从文件名 carN.txt 推不出时, 用"列数=16+N-1"反推
                    if len(parts) == 16 + cand - 1:
                        car_id = cand
                        break
                for k, val in enumerate(parts[16:]):
                    j = k + 1 if (car_id is None or k + 1 < car_id) else k + 2
                    v = float(val)
                    if v > 0:
                        links[j] = v
            elif g2:                        # 老格式(只有 |G_i|²): 反算 τ_self
                tau_self = 2.0 / g2 if g2 > 0 else None
            seg.append(dict(seq=seq, t=t, dt=dt, g2=g2, tau_self=tau_self,
                            tau_links=links, nb_link=len(parts) - 16))
    return seg


def car_of_path(path):
    """从 carN.txt 文件名取车号; 取不到返回 None。"""
    base = os.path.basename(path)
    if base.startswith('car') and base.endswith('.txt'):
        try:
            return int(base[3:-4])
        except ValueError:
            pass
    return None


def collect(targets, only_car, since_gap):
    """返回 [(车号 or 文件名, 轮次列表)]。"""
    out = []
    for t in targets:
        if os.path.isdir(t):
            for n in range(1, 9):
                if only_car and n != only_car:
                    continue
                p = os.path.join(t, 'car%d.txt' % n)
                if os.path.isfile(p):
                    out.append((n, read_rounds(p, since_gap)))
        else:
            n = car_of_path(t)
            if only_car and n != only_car:
                continue
            out.append((n, read_rounds(t, since_gap)))
    return out


def main(argv):
    targets, only_car, since_gap, tightest, table_n, csv_out = [], None, 1.0, 10, None, None
    tau_const = TAU_CONST_DEFAULT
    brief = False
    i = 0
    while i < len(argv):
        a = argv[i]
        if a == '--brief':
            brief = True
        elif a == '--car':
            i += 1; only_car = int(argv[i])
        elif a == '--since-gap':
            if '=' in a:
                since_gap = float(a.split('=', 1)[1])
            else:
                i += 1; since_gap = float(argv[i])
        elif a.startswith('--since-gap='):
            since_gap = float(a.split('=', 1)[1])
        elif a == '--tightest':
            i += 1; tightest = int(argv[i])
        elif a == '--table':
            table_n = 40
            if i + 1 < len(argv) and argv[i + 1].isdigit():
                i += 1; table_n = int(argv[i])
        elif a == '--csv':
            i += 1; csv_out = argv[i]
        elif a == '--tau-const':
            i += 1; tau_const = float(argv[i])
        elif a in ('-h', '--help'):
            print(__doc__); return 0
        else:
            targets.append(a)
        i += 1

    if not targets:
        print(__doc__); return 1
    gap = None if since_gap <= 0 else since_gap

    data = collect(targets, only_car, gap)
    data = [(n, r) for n, r in data if r]
    if not data:
        print('没读到轮末行。检查: 路径对不对? 车端 agent 跑过吗(carN.txt 是否为空)?')
        return 1

    have_link = any(any(r['nb_link'] for r in rows) for _, rows in data)
    print('════════ 论文 W⁻¹ 步长实际取值 ════════')
    if gap:
        print('统计范围: 每台车「最后一个 >%g s 的空闲空档」之后的轮次(= 最后一次实验)' % gap)
    else:
        print('统计范围: 文件里全部轮次(含空闲前的历史, 看 min/P50 即可)')
    print('对照: 常数步长 τ_λ = %g(原版程序; 链路与速度盒都用它)' % tau_const)
    if not have_link:
        print('⚠ 本批次的 carN.txt 没有记录链路步长(车端二进制早于 2026-09-14 15:5x) ——')
        print('  下面 τ_self 是用 2/|G_i|² 反算的; τ_link 需要邻居的 |G_j|², 那时没记录, 无法给出。')
    print()

    all_self, all_link = [], []
    detail_rows = []
    for car, rows in data:
        name = ('car%d' % car) if car else '?'
        selves = [r['tau_self'] for r in rows if r['tau_self'] is not None]
        links = [(r['t'], r['seq'], j, v) for r in rows for j, v in r['tau_links'].items()]
        all_self += selves
        all_link += [v for *_, v in links]
        dur = rows[-1]['t']
        if brief:
            for r in rows:
                detail_rows.append((car, r))
            continue
        print('── %s ── %d 轮 / %.1f s' % (name, len(rows), dur))
        if selves:
            s = sorted(selves)
            g2s = sorted(r['g2'] for r in rows if r['g2'])
            print('   |G_i|² : %s   (理论 3 ~ 2+邻居数)' % '  '.join(
                ['min %.3f' % g2s[0], 'P50 %.3f' % pct(g2s, .5), 'max %.3f' % g2s[-1]] if g2s else ['—']))
            below = sum(1 for v in selves if v < tau_const)
            print('   τ_self : min %.3f  P10 %.3f  P50 %.3f  P90 %.3f  max %.3f   (2/|G_i|²)' % (
                s[0], pct(s, .1), pct(s, .5), pct(s, .9), s[-1]))
            print('            比常数 %g 小的轮次: %d/%d (%.0f%%)' % (
                tau_const, below, len(selves), 100.0 * below / len(selves)))
        if links:
            s = sorted(v for *_, v in links)
            below = sum(1 for v in s if v < tau_const)
            print('   τ_link : min %.3f  P10 %.3f  P50 %.3f  P90 %.3f  max %.3f   (2/(|G_i|²+|G_j|²))' % (
                s[0], pct(s, .1), pct(s, .5), pct(s, .9), s[-1]))
            print('            活跃链路 %d 条次; 比常数 %g 小的: %.0f%%' % (
                len(s), tau_const, 100.0 * below / len(s)))
        if tightest:
            cand = []
            for r in rows:
                if r['tau_links']:
                    j, v = min(r['tau_links'].items(), key=lambda kv: kv[1])
                    cand.append((v, r, j))
            cand.sort(key=lambda x: x[0])
            if not cand:
                print('   (本批次没有链路步长记录, 略过"最紧几轮"——见上面 ⚠)')
                print()
                for r in rows:
                    detail_rows.append((car, r))
                continue
            print('   最紧的 %d 轮(链路步长最小):' % min(tightest, len(cand)))
            print('      轮次    t(s)   |G_i|²  τ_self   最小 τ_link   对哪台车')
            for v, r, j in cand[:tightest]:
                print('      %5d  %6.1f   %6.3f  %6.3f   %9.3f   car%d' % (
                    r['seq'], r['t'], r['g2'] if r['g2'] else float('nan'), r['tau_self'] or float('nan'), v, j))
        for r in rows:
            detail_rows.append((car, r))
        print()

    if len(data) > 1 or brief:
        s = sorted(all_self)
        if brief:      # 多批次对比: 把批次名/规模也打出来, 一眼能对上
            print('── 六车合计 [%s] ── %d 台车, %d 轮' % (
                os.path.basename(targets[0].rstrip('/')), len(data), len(all_self)))
        else:
            print('── 六车合计 ──')
        if s:
            print('   τ_self : min %.3f  P50 %.3f  max %.3f' % (s[0], pct(s, .5), s[-1]))
        if all_link:
            s2 = sorted(all_link)
            print('   τ_link : min %.3f  P10 %.3f  P50 %.3f  max %.3f   共 %d 条次' % (
                s2[0], pct(s2, .1), pct(s2, .5), s2[-1], len(s2)))
            below = sum(1 for v in s2 if v < tau_const)
            print('            比常数 %g 小的: %.0f%%' % (tau_const, 100.0 * below / len(s2)))
        print()

    if table_n is not None:
        print('── 逐轮表(按时间顺序; 不活跃链路打 —)──')
        for car, rows in data:
            if len(data) > 1:
                print('  ═ car%d ═' % car)
            head = '      轮次    t(s)   |G_i|²  τ_self  ' + ' '.join('→car%d ' % j for j in range(1, 7))
            print(head)
            show = rows if table_n == 0 else rows[:table_n]
            for r in show:
                cells = []
                for j in range(1, 7):
                    if car is not None and j == car:
                        cells.append('  self')
                    else:
                        cells.append('%6s' % fmt(r['tau_links'].get(j), 3))
                print('      %5d  %6.1f   %6.3f  %6.3f  %s' % (
                    r['seq'], r['t'], r['g2'] if r['g2'] else float('nan'),
                    r['tau_self'] or float('nan'), ' '.join(cells)))
            if table_n and len(rows) > table_n:
                print('      …(共 %d 轮, 只打前 %d 轮; --table 0 打全部, --table N 打前 N)' % (len(rows), table_n))
        print()

    if csv_out:
        with open(csv_out, 'w') as fh:
            fh.write('car,seq,t_s,g2,tau_self' + ''.join(',tau_link_to_car%d' % j for j in range(1, 7)) + '\n')
            for car, r in sorted(detail_rows, key=lambda x: (x[0] or 0, x[1]['seq'])):
                fh.write('%s,%d,%.2f,%s,%s' % (car, r['seq'], r['t'],
                                               r['g2'] if r['g2'] else '', r['tau_self'] or ''))
                for j in range(1, 7):
                    fh.write(',%s' % (r['tau_links'].get(j, '') if j != car else ''))
                fh.write('\n')
        print('已写 CSV: %s (%d 行)' % (csv_out, len(detail_rows)))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
