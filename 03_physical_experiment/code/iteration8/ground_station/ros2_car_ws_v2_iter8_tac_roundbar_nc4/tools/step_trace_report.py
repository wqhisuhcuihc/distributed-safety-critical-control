#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""step_trace_report.py — 把六台车的 carN_step.txt 汇总成一份可读文档

    python3 tools/step_trace_report.py                      # 看 ~/logfile(离线仿真/本机)
    python3 tools/step_trace_report.py ~/桌面/实验数据记录/0915_1630_下组
    python3 tools/step_trace_report.py <目录> --out /tmp/x.txt

输入: 目录里的 car1_step.txt .. car6_step.txt(每台车 agent 自己写的动态步长轨迹,
      一行 = 该车对偶迭代的一个时刻)。离线仿真的 sim_carN_step.txt 也认。
输出: <目录>/动态步长与连接关系.txt —— 一节概览 + 一节逐时刻明细(merge 六台车)。

记录的是**每台车每个时刻按论文 W⁻¹(t_k) 算出的动态步长**:
    链路 (i,j) 步长 = 2/(|G_i|²+|G_j|²)   (论文 controller2)
    速度盒步长      = 2/|G_i|²             (论文 controller3)
原始数据不删不改; 本脚本只读 + 汇总。
"""
import argparse
import os
import statistics
import sys
import time

DS_DEF, COMM_DEF, TAU_CONST = 0.8, 0.05, 0.4   # 第四批: Ds=0.8(论文 D), comm=0.05 => R=0.85


def find_trace_files(d):
    """返回 {车号: 路径}; 认 carN_step.txt 与 sim_carN_step.txt 两种命名。"""
    out = {}
    for pat in ("car{0}_step.txt", "sim_car{0}_step.txt"):
        for n in range(1, 7):
            if n in out:
                continue
            p = os.path.join(d, pat.format(n))
            if os.path.isfile(p):
                out[n] = p
    return out


def load(path):
    """读一份轨迹文件 -> [(round, k, t, g2, tself, {车号: tau_link})](0 的列不入字典)"""
    rows = []
    with open(path, "r", errors="replace") as f:
        for ln in f:
            if ln.lstrip().startswith("#"):
                continue
            c = ln.split()
            if len(c) < 5:
                continue
            try:
                links = {}
                for i, tok in enumerate(c[5:], start=1):   # 第 6 列起 = car1, car2, ...
                    v = float(tok)
                    if v > 0.0:
                        links[i] = v
                rows.append((int(c[0]), int(c[1]), float(c[2]), float(c[3]),
                             float(c[4]), links))
            except ValueError:
                continue   # 半行(热收集时末行可能不全)
    return rows


def fnum(x, nd=4):
    return ("%." + str(nd) + "f") % x


def main():
    ap = argparse.ArgumentParser(description="汇总六台车的动态步长轨迹")
    ap.add_argument("dir", nargs="?", default=os.path.expanduser("~/logfile"),
                    help="数据目录(默认 ~/logfile)")
    ap.add_argument("--out", default="", help="输出文件(默认 <目录>/动态步长与连接关系.txt)")
    ap.add_argument("--no-detail", action="store_true", help="只出概览, 不出逐时刻明细")
    a = ap.parse_args()

    d = os.path.expanduser(a.dir)
    files = find_trace_files(d)
    if not files:
        print("✗ %s 里没有 carN_step.txt / sim_carN_step.txt ——" % d)
        print("  这份数据可能是 const 步长跑出来的(那种情况本来就不写动态步长轨迹),")
        print("  或者车端还是老二进制。先确认本目录里有什么: ls %s" % d)
        return 1

    data = {n: load(p) for n, p in sorted(files.items())}
    ncols = max((max(r[5].keys(), default=0) for rows in data.values() for r in rows),
                default=0)
    out = a.out or os.path.join(d, "动态步长与连接关系.txt")
    L = []
    w = L.append

    w("每个时刻的动态步长(论文 W⁻¹(t_k))")
    w("生成时间: %s   由 tools/step_trace_report.py 生成(只读汇总, 不改任何原始数据)"
      % time.strftime("%Y-%m-%d %H:%M:%S"))
    w("数据来源: %s" % ", ".join(os.path.basename(p) for p in files.values()))
    w("=" * 78)
    w("")
    w("论文里有两处步长, 都是每台车**自己**在每个时刻用局部信息算出来的:")
    w("  · 链路 (i,j) 的步长 = 2/(|G_i|²+|G_j|²)    (controller2, 乘在 λ_ij 的更新上)")
    w("  · 速度盒约束的步长  = 2/|G_i|²              (controller3, 乘在 λ_i0 的更新上)")
    w("其中 |G_i(t_k)|² = λ_max(G_i G_iᵀ) = 2 + λ_max(Σ_{j∈N_i} a_ij a_ijᵀ),")
    w("  a_ij 是本车指向邻居 j 的单位向量 ⇒ 邻居越多越挤, |G_i|² 越大, 步长越小。")
    w("  0 表示'本车自己那一列'或'该链路这一刻不活跃'(距离 − Ds > comm, 步长没被用到);")
    w("  步长恒 > 0, 所以 0 不会与真值混淆。")
    w("")
    w("⚠ τ_link 恰好 = 0.4000 时有两种可能, 别一律当成动态值:")
    w("   (a) 动态值本来就是 0.4 —— |G_i|²+|G_j|² = 5.0(例如 3.0+2.0);")
    w("   (b) 那一刻**邻居广播的 |G_j|² 还没到**, 算法按既有回退退回原常数 τ_λ=0.4")
    w("       (car_agent.cpp 的 linkStep(); 多见于刚使能的头几轮、或轮次没对齐时)。")
    w("   区分办法: 看同一时刻邻居那台车自己那行的 |Gi|² —— 用 2/(两者之和) 一比就知道;")
    w("   本工具【二】节的表里, 同一拍六台车都列出来了, 直接比即可。")
    w("")

    # ---------- 概览 ----------
    w("【一】概览")
    w("-" * 78)
    all_tau, all_self = [], []
    w("  每台车:            时刻数    轮数   非零链路步长的时刻数   链路步长(非零) 范围")
    for n in sorted(data):
        rows = data[n]
        rounds = len(set(r[0] for r in rows))
        tau_n = [v for r in rows for v in r[5].values()]
        self_n = [r[4] for r in rows]
        all_tau += tau_n
        all_self += self_n
        rng = ("%.4f ~ %.4f" % (min(tau_n), max(tau_n))) if tau_n else "无(全程没有活跃链路)"
        w("    car%d            %7d  %6d   %10d            %s"
          % (n, len(rows), rounds, sum(1 for r in rows if r[5]), rng))
    w("")
    w("  合计 %d 个时刻(每时刻一行 = 每轮 max_iter 行); 共 %d 条链路步长记录。"
      % (sum(len(r) for r in data.values()), len(all_tau)))
    w("  当前实验参数 Ds=%.2f m, comm=%.2f m ⇒ 互动半径 = Ds+comm = %.2f m"
      % (DS_DEF, COMM_DEF, DS_DEF + COMM_DEF))
    w("  (这两条只用于说明'0 是怎么来的', 真值由各车 agent 自己按上面的判据算并写在文件里)")
    w("")
    if all_tau:
        w("  链路步长 τ_link(i,j) = 2/(|Gi|²+|Gj|²)(本次直接用在 λ 更新里的值):")
        w("    n=%d  min=%.4f  中位=%.4f  max=%.4f  (对照: 常数步长 τ_λ = %.2f)"
          % (len(all_tau), min(all_tau), statistics.median(all_tau), max(all_tau), TAU_CONST))
    else:
        w("  链路步长: 本次没有出现活跃链路(全程没有任何一对车进入互动半径)。")
    if all_self:
        w("  速度盒步长 τ_self = 2/|Gi|²(本次直接用在 λ_i0 更新里的值):")
        w("    n=%d  min=%.4f  中位=%.4f  max=%.4f  (对照: const 模式下它的隐含值是 1)"
          % (len(all_self), min(all_self), statistics.median(all_self), max(all_self)))
    w("")

    # ---------- 明细 ----------
    if not a.no_detail:
        w("【二】逐时刻明细(六台车 merge, 按 轮次→迭代步→车号 排序)")
        w("-" * 78)
        hdr = "  round k 时刻 t(s)    车   |Gi|²    τ_self   " + \
              "  ".join("τ_link(car%d)" % j for j in range(1, ncols + 1))
        w(hdr)
        merged = []
        for n in sorted(data):
            for r in data[n]:
                merged.append((r[0], r[1], n, r))
        merged.sort(key=lambda x: (x[0], x[1], x[2]))
        for (rd, k, n, (_, _, t, g2, tself, links)) in merged:
            cells = "  ".join(("%9s" % fnum(links.get(j, 0.0))
                               if j in links else "%9s" % "0") for j in range(1, ncols + 1))
            w("  %5d %d %14.3f %3d  %7s  %7s   %s"
              % (rd, k, t, n, fnum(g2), fnum(tself), cells))
        w("")
        w("  |Gi|² = 本车 |G_i(t_k)|²(步长的分母, 见文档开头); τ_self = 2/|Gi|²;")
        w("  τ_link(carJ) = 到 carJ 的链路步长 2/(|Gi|²+|Gj|²);  0 = 本车列或不活跃链路。")
        w("  ⚠ 同一轮(round)内这些值恒定 —— 它们由该轮采样时刻的位形一次算出")
        w("    (见 car_agent.cpp 文件头「动态步长轨迹文件」)。")

    txt = "\n".join(L) + "\n"
    with open(out, "w") as f:
        f.write(txt)
    print("已生成: %s  (%d 行, %.1f KB, 来自 %d 台车)"
          % (out, len(L), len(txt.encode()) / 1024.0, len(files)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
