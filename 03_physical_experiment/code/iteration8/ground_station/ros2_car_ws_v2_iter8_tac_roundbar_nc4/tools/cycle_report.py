#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
cycle_report.py — 汇总 carN_cycle.txt: **Δt 到底够不够跑完 M 层**(固定周期节拍版专用)

为什么需要它
--------------------------------------------------------------------------
节拍版工作区(ros2_car_ws_v2_iter4_tac_fixed / iter15_tac_fixed 等变体)把采样/下发的时间结构改成了「地面站每 Δt 发一次
/Sync_tick, 车端收到一次节拍算一个周期, 下发推迟一拍」。这套结构里唯一的新风险是:
**Δt 太短 ⇒ 一台车在一个周期内跑不完 M 层迭代**(邻居的 uk 还没交换完就被下一个节拍打断),
于是每拍下发的都是"半成品 μ"。Δ 太长又会被底盘桥的 0.4 s 看门狗管住(节拍就是喂狗信号)。

车端为这件事专门写了一份文件: 每台车每次实验一份 ~/logfile/carN_cycle.txt,
一行 = 一个采样周期, 列的定义见 car_agent.cpp 的 openCycleLog():

    cycle  t_start  t_end  dur_ms  levels  active  u0  u1

其中 **levels = 本周期实际跑完的对偶迭代层数**, 就是"Δt 够不够"的直接答案:
    levels = M   ⇒ 这个周期内迭代满了(理想)
    levels < M   ⇒ 被下一个节拍打断了(偶尔发生 = 丢了一条邻居 uk, 正常; 长期 = Δt 太小)

判据(先看这个, 再决定要不要加长 Δt)
    · 满层率(levels = M 的周期占比) 应该很高(> 90%); 中位数周期 dur_ms ≈ Δt。
    · **cycle 号跳号 = 那台车漏收了节拍**(「收到一次算一个周期」⇒ 它那一拍变成 2Δt)。
      跳号多说明节拍那条链路(地面站→车)在丢包, 与本脚本无关但要看一眼。
    · **同一 cycle 号、六台车的 levels 不一致** = 邻居之间 uk 丢包(本架构下下一拍自动重来,
      不会像旧架构那样全队永久卡死 —— 那正是这一版改造的目的)。

用法
    python3 tools/cycle_report.py <数据目录>            # 目录里含 carN_cycle.txt
    python3 tools/cycle_report.py ~/logfile             # 也可以直接指车上的原始目录
    python3 tools/cycle_report.py <目录> --m 5          # 明确指定 M(默认自动取观测到的最大层数)
    python3 tools/cycle_report.py <目录> --quiet        # 只打结论, 不打逐车明细
退出码: 0 = 数据可用(满层率高) / 3 = 满层率低(Δt 可能不够, 建议加长) / 2 = 没有数据
"""
import argparse
import os
import re
import statistics
import sys


def parse_cycle_file(path):
    """-> (rows, bad) ; rows = [(cycle, t_start, t_end, dur_ms, levels, active, u0, u1)]"""
    rows, bad = [], 0
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            p = line.split()
            if len(p) < 8:
                bad += 1
                continue
            try:
                rows.append((int(float(p[0])), float(p[1]), float(p[2]), float(p[3]),
                             int(float(p[4])), int(float(p[5])), float(p[6]), float(p[7])))
            except ValueError:
                bad += 1
    return rows, bad


_CYCLE_NAME = re.compile(r"^(?:.*)?car(\d+)_cycle\.txt$")
#   ^ 兼容两种命名: 真机/收数据后是 carN_cycle.txt, 离线仿真是 sim_carN_cycle.txt
#     (rehearsal.launch.py 特意加 sim_ 前缀, 免得覆盖真机演示的 carN_cycle.txt)。


def find_files(target):
    """-> {car_id: path}; target 可以是目录, 也可以是单个 carN_cycle.txt"""
    out = {}
    if os.path.isfile(target):
        m = _CYCLE_NAME.match(os.path.basename(target))
        if m:
            out[int(m.group(1))] = target
        return out
    if not os.path.isdir(target):
        return out
    for name in sorted(os.listdir(target)):
        m = _CYCLE_NAME.match(name)
        if m:
            out[int(m.group(1))] = os.path.join(target, name)
    return out


def hist_str(levels, m):
    """levels 计数 -> '5 层 198 个(92.5%) | 4 层 9 | ...'"""
    n = len(levels)
    cnt = {}
    for v in levels:
        cnt[v] = cnt.get(v, 0) + 1
    parts = []
    for v in sorted(cnt, reverse=True):
        tag = "★满" if v >= m else ("空转" if v == 0 else "")
        parts.append("%d 层 %d 个(%.1f%%)%s" % (v, cnt[v], 100.0 * cnt[v] / n, tag))
    return " | ".join(parts)


def quant(vals, q):
    if not vals:
        return float("nan")
    vs = sorted(vals)
    i = min(len(vs) - 1, max(0, int(round(q * (len(vs) - 1)))))
    return vs[i]


M_DEFAULT = 5      # ★ 本工作区的 M(= 迭代次数 + 1)。每个变体副本各自不同, 别抄错:
                   #   iter4_tac_fixed → 5 / iter15_tac_fixed → 16。
                   #   为什么不用"自动取观测到的最大 levels": 真机上 levels 可能只到 3~4,
                   #   自动取最大 ⇒ 判成 "M=4 满层率 100%" 一片绿灯, 而实际上 16 层里丢了 12 层。
                   #   拿不准就 --m N 显式给。


def main():
    ap = argparse.ArgumentParser(description="汇总 carN_cycle.txt: Δt 够不够跑完 M 层")
    ap.add_argument("target", help="数据目录(含 carN_cycle.txt)或单个文件")
    ap.add_argument("--m", type=int, default=0,
                    help="对偶迭代层数 M(默认 0 = 本工作区默认 M=%d; 显式给就覆盖它)" % M_DEFAULT)
    ap.add_argument("--quiet", action="store_true", help="只打结论与跨车对照, 不打逐车明细")
    args = ap.parse_args()

    files = find_files(args.target)
    if not files:
        print("✗ %s 里没有 carN_cycle.txt —— 本次跑的不是节拍版(其它程序本来就不写这份文件),"
              % args.target)
        print("  或者还没从车上收回来(collect_data.sh 会一并收)。")
        return 2

    print("════════════════════════════════════════════════════════════")
    print(" carN_cycle.txt 汇总 —— 固定采样周期 Δt 是否够跑完 M 层")
    print(" 数据: %s  (%d 台车)" % (args.target, len(files)))
    print("════════════════════════════════════════════════════════════")
    print("判据: levels = 本周期**实际跑完**的层数, 应 = M;长期 < M ⇒ Δt 太小(加长 tick_period);")
    print("      偶尔 < M = 丢了一条邻居 uk(本架构下下一拍自动重来, 正常)。")
    print()

    data = {}
    all_levels = []
    for cid in sorted(files):
        rows, bad = parse_cycle_file(files[cid])
        if not rows:
            print("car%d  %s  ✗ 没有数据行(%d 行不完整)" % (cid, files[cid], bad))
            continue
        data[cid] = rows
        all_levels += [r[4] for r in rows]
    if not data:
        print("✗ 所有文件都没有可解析的数据行。")
        return 2
    m = args.m if args.m > 0 else M_DEFAULT
    m_src = "(命令行 --m)" if args.m > 0 else "(本工作区默认; 用 --m 覆盖)"
    if max(all_levels) > m:
        print("⚠ 观测到 levels=%d > M=%d —— 这份数据可能来自别的 M 的副本, 或 --m 给错了。"
              % (max(all_levels), m))
    # 节拍实测 Δt = **同一台车相邻周期 t_start 之差**的中位。
    #   ⚠ 别拿 dur 当 Δt: dur 只是"从收到节拍算到最后一层用了多久"。满层的周期算完就停着
    #     等下一拍 ⇒ dur < Δt(2026-09-16 实测: Δt=0.08 时满层 dur 中位 60 ms, 而节拍真是
    #     80 ms);只有 levels 跑不满时 dur 才 ≈ Δt(被下一拍打断)。老版本拿 dur 中位当 Δt,
    #     满层率一高就把 Δt 报小(打 8 折), 还连带把"每层耗时"报小 —— 已改。
    #   ⚠ 六台车各自计时, 跨车混在一起求差没有意义 ⇒ 先逐车求相邻差, 再把六车的差合起来取中位。
    durs_all = [r[3] for cid in sorted(data) for r in data[cid]]
    gaps = []
    for cid in sorted(data):
        ss = sorted(r[1] for r in data[cid])
        gaps += [(ss[i + 1] - ss[i]) * 1000.0 for i in range(len(ss) - 1)]
    gaps = [g for g in gaps if 0 < g < 5000.0]     # 去掉 2Δt(漏收节拍)/乱序/跨段的大跳
    dt_med = statistics.median(gaps) if gaps else statistics.median(durs_all)
    print("M = %d %s;节拍实测 Δt ≈ %.1f ms(同一台车相邻周期起点之差的中位)"
          % (m, m_src, dt_med))
    print()

    full_cnt_all = 0
    cyc_cnt_all = 0
    per_car = {}
    for cid in sorted(data):
        rows = data[cid]
        levels = [r[4] for r in rows]
        durs = [r[3] for r in rows]
        cycles = [r[0] for r in rows]
        gaps = [(cycles[i], cycles[i + 1]) for i in range(len(cycles) - 1)
                if cycles[i + 1] - cycles[i] > 1]
        miss = sum(b - a - 1 for a, b in gaps)
        full = sum(1 for v in levels if v >= m)
        zeros = sum(1 for v in levels if v == 0)
        actives = [r[5] for r in rows]
        per_car[cid] = dict(rows=rows, levels=levels, durs=durs, cycles=cycles,
                            gaps=gaps, miss=miss, full=full, zeros=zeros)
        full_cnt_all += full
        cyc_cnt_all += len(rows)
        if args.quiet:
            continue
        print("car%d  %s" % (cid, files[cid]))
        print("      周期 %d 个(cycle %d..%d), t=%.1f..%.1f s, 活跃链路 %d~%d"
              % (len(rows), cycles[0], cycles[-1], rows[0][1], rows[-1][2],
                 min(actives), max(actives)))
        print("      levels 分布: %s" % hist_str(levels, m))
        fd = [r[3] for r in rows if r[4] >= m]
        print("      dur_ms: 中位 %.1f  最小 %.1f  最大 %.1f   (满层周期 dur 中位 %s)"
              % (statistics.median(durs), min(durs), max(durs),
                 "%.1f ms —— 短于 Δt 属正常: 算完在等下一拍" % statistics.median(fd) if fd
                 else "无(一个周期都没跑满 %d 层)" % m))
        if gaps:
            shown = ", ".join("%d→%d" % g for g in gaps[:6])
            print("      ⚠ 节拍跳号 %d 处(共漏 %d 拍): %s%s ⇒ 那几拍变成 2Δt(漏收了 /Sync_tick)"
                  % (len(gaps), miss, shown, " …" if len(gaps) > 6 else ""))
        else:
            print("      ✓ 没有跳号(节拍一条没漏)")
        if zeros:
            print("      ⚠ %d 个周期 levels=0(一层都没算出来)—— 连续太多会触发盲发守卫(发零停车)。"
                  % zeros)
        print()

    # ---- 跨车对照(按 cycle 号对齐; 节拍号六车同值, 所以能这样对齐) ----
    print("── 跨车对照(同一 cycle 号) ──")
    by_cycle = {}
    for cid, d in per_car.items():
        for r in d["rows"]:
            by_cycle.setdefault(r[0], {})[cid] = r[4]
    common = [c for c, v in by_cycle.items() if len(v) == len(data)]
    allfull = sum(1 for c in common if all(v >= m for v in by_cycle[c].values()))
    mixed = sum(1 for c in common if len(set(by_cycle[c].values())) > 1)
    print("  六车都有记录的周期: %d 个(共 %d 个 cycle 号)" % (len(common), len(by_cycle)))
    if common:
        print("  其中**全场都满层**(每台车都跑完 %d 层)的: %d 个(%.1f%%)"
              % (m, allfull, 100.0 * allfull / len(common)))
        print("  同一 cycle 号里各车 levels 不一致的: %d 个(%.1f%%) —— 邻居 uk 丢包所致,"
              % (mixed, 100.0 * mixed / len(common)))
        print("    本架构下这只是「这一拍少发几层」, 下一个节拍自动重来(旧架构会永久卡死)。")
    for cid in sorted(per_car):
        got = set(per_car[cid]["cycles"])
        missing = sorted(set(by_cycle.keys()) - got)
        if missing:
            print("  ⚠ car%d 少了 %d 个 cycle 号(例: %s) ⇒ 它漏收了这些节拍"
                  % (cid, len(missing), ", ".join(str(x) for x in missing[:5])))

    # ---- 结论 ----
    rate = 100.0 * full_cnt_all / cyc_cnt_all if cyc_cnt_all else 0.0
    lv_med = statistics.median(all_levels)
    per_layer = (dt_med / lv_med) if lv_med else float("nan")   # 每层耗时(ms)
    dt_need = min(250.0, per_layer * m)                        # 跑满 M 层需要的 Δt(硬顶 0.25 s)
    print()
    print("════════════════════════════════════════════════════════════")
    print("  结论: 满层率 = %d/%d = %.1f%%(levels = %d 的周期占比);节拍 Δt ≈ %.0f ms"
          % (full_cnt_all, cyc_cnt_all, rate, m, dt_med))
    print("        每层 ≤ %.1f ms(Δt ÷ levels 中位 %.1f; levels 跑满时算完就停着等下一拍"
          % (per_layer, lv_med))
    print("                  ⇒ 这是**上界**, 真实计算耗时更短)")
    print("        ⇒ 一个周期内跑满 %d 层需要 Δt ≈ %.0f ms(本次实测 Δt = %.0f ms ⇒ %s)"
          % (m, per_layer * m, dt_med,
             "够" if dt_med >= per_layer * m else "不够, 得加大 tick_period"))
    if rate >= 90.0:
        print("  ✓ Δt 够用: 绝大多数周期内都迭代满了 M 层。")
        print("    (少数不满层的周期看上面跨车对照 —— 只要不是同一台车连续不满, 就是正常丢包)")
    elif rate >= 60.0:
        print("  ⚠ Δt 偏紧: 不少周期没跑完。若这些周期集中在同一台车/同一段时间, 先查网络;")
        print("    否则把 tick_period 调大到 %.2f s 再来一次(改它不用重编译)。" % (dt_need / 1000.0))
    else:
        print("  ✗ Δt 明显不够: 大半周期都没迭代完就下发半成品 μ(有效迭代次数 = levels, 不是 M)。")
        print("    ⇒ 想跑满 %d 层: tick_period 调到 %.2f s 再来一次。" % (m, dt_need / 1000.0))
        if per_layer * m > 250.0:
            print("      ⚠ 但那已经超过 0.25 s 硬顶(底盘桥 0.4 s 看门狗靠每个节拍下发的 vsafe 喂)")
            print("        ⇒ 真机**单拍跑不满 %d 层**; 要么接受 levels < %d, 要么把 M 降下来。" % (m, m))
    print("    ⚠ 换 Δt 后 agent 不用重启(节拍是地面站发的), 但要让新 Δt 生效必须重跑 exp.sh 准备")
    print("      并把 start_demo.sh 重起 —— 车端只是「收到一次算一个周期」。")
    print("════════════════════════════════════════════════════════════")
    return 0 if rate >= 90.0 else 3


if __name__ == "__main__":
    sys.exit(main())
