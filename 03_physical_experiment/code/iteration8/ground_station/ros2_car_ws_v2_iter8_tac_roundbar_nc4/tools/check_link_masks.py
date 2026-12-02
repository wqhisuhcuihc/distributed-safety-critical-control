#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
check_link_masks.py — 核对「六台车对谁和谁相连的判断是否完全一致」(统一位置快照版专用)

为什么需要它
--------------------------------------------------------------------------
这一版(car_agent.cpp 文件头「统一位置快照」)存在的**唯一理由**就是让六台车对"哪两台车
相连"给出**逐位相同**的判断 —— 对偶迭代要求 |G_i|²、约束行 A_ij、active 集合全网一致,
只要两台车对同一条链路给出不同判断, 迭代出来的就不是同一个问题的解。

判据怎么落地到数据上: 车端每写一行周期统计(carN_cycle.txt), 就把**本车这一刻的连接关系**
编码成整数 mask 一起写下来:

    列: cycle t_start t_end dur_ms levels active u0 u1 mask
    mask: bit(j-1) = 1 表示 car j 在本车的约束集里(相连); bit(car_id-1) 恒为 1(自身);
          -1 = 本周期没建 QP(levels=0), 连接关系根本没算出来

于是"判断一致"这件事变成两条可以**机械核对**的性质:

  性质 A(对称性 —— **这才是"判断一致"的判据**): carA 的 mask 说它连着 carB
                   ⇔  carB 的 mask 说它连着 carA。
                   为什么不是"六车 mask 相同": mask 是**本车那一行**邻接关系, 每一位的含义
                   随车号而变(car1 的 bit0 是它自己, car2 的 bit0 是"连着 car1")⇒ 六车的
                   mask 本来就应该不同。算法真正需要的一致性只有一条: **同一条链路的两端
                   必须给出相同判断**(A_ij 由两端各自用同一份快照算, 判据 dist-Ds > comm
                   必须同真同假)。所以核对对称性就是核对全部。
  性质 B(自反): 每台车的 mask 里 bit(car_id-1) 必须为 1(自身恒相连)。
  性质 C(与 active 列自洽): popcount(mask) - 1 == active 列 ⇒ mask 与 QP 用的是同一份判断。

⚠ 一致性只在**同一 cycle 号**下要求。不同 cycle 之间六车各自推进, 本来就允许不同
  (漏收节拍的那台车整拍落后, 它的连接关系也整拍落后 —— 那不是判断分歧, 是"没收到这一拍")。

用法
    python3 tools/check_link_masks.py <数据目录>      # 目录里含 car1_cycle.txt ... car6_cycle.txt
    #                                                  (仿真里是 sim_carN_cycle.txt, 同样认)
    python3 tools/check_link_masks.py ~/logfile
    python3 tools/check_link_masks.py <目录> --quiet  # 只打结论
    python3 tools/check_link_masks.py <目录> --max-show 5

退出码: 0 = 全部一致且对称 / 3 = 发现不一致或不对称 / 2 = 没有数据(或没有 mask 列)
"""
import argparse
import os
import re
import sys

# 仿真里文件叫 sim_carN_cycle.txt(避免覆盖真机数据), 两套名字都收。
FNAME_RE = re.compile(r'^(?:sim_)?car(\d+)_cycle\.txt$')


def load(path):
    """读一份 carN_cycle.txt -> (car_id, {cycle: (mask, active)}); 顺带返回 (有 mask 的周期数, 总行数)。"""
    car = None
    out, with_mask, total = {}, 0, 0
    with open(path, encoding='utf-8', errors='replace') as f:
        for line in f:
            if not line or line[0] == '#':
                continue
            p = line.split()
            if len(p) < 9:
                continue
            try:
                cyc, mask, act = int(float(p[0])), int(float(p[8])), int(float(p[5]))
            except ValueError:
                continue
            total += 1
            if mask < 0:            # 本周期没建 QP: 连接关系未知, 不参与核对
                continue
            with_mask += 1
            out[cyc] = (mask, act)  # 同一 cycle 号重复出现(重开)= 取最后一条
    return out, with_mask, total


def popcount(x):
    return bin(x).count('1')


def main():
    ap = argparse.ArgumentParser(add_help=True)
    ap.add_argument('datadir', help='含 carN_cycle.txt 的目录(仿真里是 ~/logfile)')
    ap.add_argument('--n', type=int, default=None, help='车数(默认按文件名里最大的车号)')
    ap.add_argument('--quiet', action='store_true', help='只打结论')
    ap.add_argument('--max-show', type=int, default=5, help='最多列几条不一致(默认 5)')
    args = ap.parse_args()

    d = args.datadir
    if not os.path.isdir(d):
        print(f'✗ 不是目录: {d}')
        return 2
    files = []
    for name in sorted(os.listdir(d)):
        m = FNAME_RE.match(name)
        if m:
            files.append((int(m.group(1)), os.path.join(d, name)))
    if not files:
        print(f'✗ {d} 里没有 carN_cycle.txt(文件名形如 car1_cycle.txt)')
        return 2
    n = args.n or max(c for c, _ in files)

    data, stats = {}, {}
    for car, path in files:
        data[car], with_mask, total = load(path)
        stats[car] = (len(data[car]), with_mask, total)

    print(f'数据目录: {d}')
    print(f'车数: {len(data)}(文件名里 1..{n}; 期望 {n})')
    for car in sorted(data):
        got, wm, total = stats[car]
        print(f'  car{car}: {got} 个周期可核对(mask≥0), 共 {total} 行 '
              f'(mask=-1 的 {total - wm} 行 = 那些周期没建 QP)')
    if not any(stats[c][0] for c in stats):
        print('✗ 没有任何带 mask 的有效周期 —— 要么跑的是**旧版**车端(没有 mask 列), '
              '要么全程 levels=0(一层都没算出来)。')
        return 2

    common = None
    for car in data:
        s_ = set(data[car])
        common = s_ if common is None else (common & s_)
    common = sorted(common or [])
    if common:
        print(f'\n六车都有数据的 cycle 号: {len(common)} 个({common[0]}..{common[-1]})')
    else:
        print('\n六车没有共同的 cycle 号')
    cars = sorted(data)

    # ---- 性质 A: 对称性(唯一真正的一致性判据) ----
    bad_sym, sym_shown = 0, 0
    linked_pairs, linked_cycles = set(), 0
    for cyc in common:
        any_link = False
        for ai, a in enumerate(cars):
            for b in cars[ai + 1:]:
                ab = bool(data[a][cyc][0] & (1 << (b - 1)))
                ba = bool(data[b][cyc][0] & (1 << (a - 1)))
                if ab != ba:
                    bad_sym += 1
                    if not args.quiet and sym_shown < args.max_show:
                        sym_shown += 1
                        print(f'  ✗ cycle {cyc}: car{a} 认为连着 car{b} = {ab}, '
                              f'但 car{b} 认为连着 car{a} = {ba}')
                if ab:
                    linked_pairs.add((a, b))
                    any_link = True
        if any_link:
            linked_cycles += 1

    # ---- 性质 B: 自反(自身位恒为 1) ----
    bad_refl, refl_shown = 0, 0
    for car in cars:
        for cyc, (mask, _) in data[car].items():
            if not (mask & (1 << (car - 1))):
                bad_refl += 1
                if not args.quiet and refl_shown < args.max_show:
                    refl_shown += 1
                    print(f'  ✗ cycle {cyc}: car{car} 的 mask=0b{mask:0{n}b} 里自身位没置 1')

    # ---- 性质 C: mask 与 active 列自洽 ----
    bad_act, act_shown = 0, 0
    for car in cars:
        for cyc, (mask, act) in data[car].items():
            if popcount(mask) - 1 != act:
                bad_act += 1
                if not args.quiet and act_shown < args.max_show:
                    act_shown += 1
                    print(f'  ✗ cycle {cyc}: car{car} mask=0b{mask:0{n}b} '
                          f'(popcount-1={popcount(mask) - 1}) 与 active 列 {act} 不符')

    print('\n链路统计:')
    print(f'  曾经相连过的车对: {sorted(linked_pairs) if linked_pairs else "无(全程没有任何一对进过互动半径)"}')
    print(f'  至少有一对相连的周期: {linked_cycles} / {len(common)}')

    print('\n' + '=' * 72)
    if common and bad_sym == 0 and bad_refl == 0 and bad_act == 0:
        print(f'✓ 连接关系判断完全一致: {len(common)} 个共同周期 — '
              f'零处不对称、零处自身位缺失、零处与 active 列矛盾。')
        print('  ⇒ 同一条链路的两端总是给出相同判断(本副本的设计目标达成)。')
        return 0
    if not common:
        print('✗ 六车没有共同周期 —— 无法核对一致性(它们连周期号都没对齐)。')
        return 3
    print(f'✗ 发现分歧: 不对称 {bad_sym} 处, 自身位缺失 {bad_refl} 处, '
          f'与 active 矛盾 {bad_act} 处。')
    print('  排查顺序: (1) 六台车是不是同一份快照版二进制(混版会让快照流程不同);')
    print('            (2) tick_host 的 n_cars / pose_topics 是不是与参与车一致;')
    print('            (3) 有没有车在整拍漏收节拍(那台会整拍落后, 不是判断分歧)。')
    return 3


if __name__ == '__main__':
    sys.exit(main())
