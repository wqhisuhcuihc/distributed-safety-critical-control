#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""strafe_report.py — 长距离直行/横移"漂移体检": 把垂直方向漂移拆成**平滑漂移**和**突跳**

用法:
  python3 tools/strafe_report.py <位姿日志> [参考轴时长 s, 默认 1.0]

输入: pose_rec.py / pulse.py / calib.py 产出的 `t P x y z qx qy qz qw` 日志
      (有 `S ... BEGIN` / `... end` 分段就逐段分析, 没有就把整个文件当一段)。
      世界坐标 x_w = natnet x(东), y_w = −natnet z(北); 角度逆时针为正。

原理: 取每段**开头 1 s 的实际运动方向**作为参考轴(= 期望的运动方向, 即"东西")。
      沿轴分量 = 正常的运动; 垂直分量 = 串扰/漂移(即"南北")。
      突跳判据: 40 ms 内垂直位移 ≥ 0.8 cm(≈20 cm/s, 远高于 Motive 噪声 ~3 cm/s)。
      同时给出车头 yaw 随时间的变化 —— 横向运动时 if 车头在慢慢转, 漂移就是必然的。
"""
import math
import sys

REF_S = 1.0          # 参考轴拟合时长
JUMP_CM = 0.8        # 突跳判据: 垂直方向位移
JUMP_WIN = 0.05      # 突跳判据: 时间窗(s)
YAW_STEP = 0.5       # yaw 突变判据(度)


def norm180(a):
    return (a + 180.0) % 360.0 - 180.0


def circ_mean(degs):
    s = sum(math.sin(math.radians(d)) for d in degs) / len(degs)
    c = sum(math.cos(math.radians(d)) for d in degs) / len(degs)
    return math.degrees(math.atan2(s, c))


def parse(path):
    samples, segs, cur = [], [], None
    for line in open(path):
        parts = line.split()
        if len(parts) < 3:
            continue
        t = float(parts[0])
        if parts[1] == "P":
            x, y, z = float(parts[2]), float(parts[3]), float(parts[4])
            qx, qy, qz, qw = (float(parts[5]), float(parts[6]),
                              float(parts[7]), float(parts[8]))
            yaw = math.degrees(math.atan2(2 * (qw * qy + qz * qx),
                                          1 - 2 * (qx * qx + qy * qy)))
            samples.append((t, x, -z, yaw))
        elif parts[1] == "S":
            tag = parts[2]
            args = {p.split("=")[0]: float(p.split("=")[1])
                    for p in parts[3:] if "=" in p}
            if "BEGIN" in parts:
                cur = {"tag": tag, "t0": t, "cmd": args, "i0": len(samples)}
            elif parts[-1] == "end" and cur and cur["tag"] == tag:
                cur["t1"] = t
                cur["i1"] = len(samples)
                segs.append(cur)
                cur = None
    return samples, segs


def fit_axis(pts):
    """PCA 拟合方向, 返回 (ux, uy, 走向长度m)"""
    n = len(pts)
    mx = sum(p[1] for p in pts) / n
    my = sum(p[2] for p in pts) / n
    sxx = sum((p[1] - mx) ** 2 for p in pts) / n
    syy = sum((p[2] - my) ** 2 for p in pts) / n
    sxy = sum((p[1] - mx) * (p[2] - my) for p in pts) / n
    th = 0.5 * math.atan2(2 * sxy, sxx - syy)
    ux, uy = math.cos(th), math.sin(th)
    along = [((p[1] - mx) * ux + (p[2] - my) * uy) for p in pts]
    if along[-1] < along[0]:
        ux, uy = -ux, -uy
    return ux, uy, mx, my, max(along) - min(along)


def report_seg(samples, seg, ref_s, notes):
    w = samples[seg["i0"]:seg["i1"]]
    tag = seg["tag"]
    cmd = seg.get("cmd") or {}
    t0, t1 = seg.get("t0", w[0][0]), seg.get("t1", w[-1][0])
    print("── 段 %-16s 时长 %5.2f s, 样本 %d, 指令 %s"
          % (tag, t1 - t0, len(w),
             " ".join("%s=%.1f" % (k, v) for k, v in sorted(cmd.items())) or "(无)"))
    if len(w) < 20:
        print("   ⚠ 样本太少, 跳过")
        return
    ref = [p for p in w if p[0] <= t0 + ref_s]
    if len(ref) < 10:
        ref = w[:max(10, len(w) // 5)]
    ux, uy, ox, oy, reflen = fit_axis(ref)
    nx, ny = -uy, ux                     # 垂直方向(参考轴左方为正)
    phi = math.degrees(math.atan2(uy, ux))
    if reflen < 0.03:
        print("   ⚠ 起始 1 s 几乎没动(%.1f cm), 无法定参考轴" % (reflen * 100))
        return
    print("   参考轴(段首 %.1f s 实际走向) φ=%.2f°, 该段起始位移 %.1f cm"
          % (ref_s, phi, reflen * 100))

    def proj(p):
        return ((p[1] - ox) * ux + (p[2] - oy) * uy,
                (p[1] - ox) * nx + (p[2] - oy) * ny)

    # ---- 突跳检测: 40 ms 内垂直位移 ≥ JUMP_CM ----
    jumps = []
    i, n = 0, len(w)
    while i < n - 1:
        a_along, a_perp = proj(w[i])
        j = i + 1
        while j < n and w[j][0] - w[i][0] <= JUMP_WIN:
            j += 1
        j -= 1
        if j <= i:            # 下一帧已在判据窗口之外(缺帧/采样率低) ⇒ 不判, 免得把缺帧当跳变
            i += 1
            continue
        if j >= n:
            break
        b_along, b_perp = proj(w[j])
        if abs(b_perp - a_perp) * 100 >= JUMP_CM:
            jumps.append({"t": w[i][0] - t0, "d_perp": (b_perp - a_perp) * 100,
                          "d_along": (b_along - a_along) * 100,
                          "dt": w[j][0] - w[i][0],
                          "yaw0": w[i][3], "yaw1": w[j][3]})
            i = j + 1
        else:
            i += 1
    jump_perp = sum(j["d_perp"] for j in jumps)


    # ---- yaw 阶跃 ----
    ysteps = []
    i = 0
    while i < n - 1:
        j = i + 1
        while j < n and w[j][0] - w[i][0] <= JUMP_WIN:
            j += 1
        j -= 1
        if j <= i:
            i += 1
            continue
        if j >= n:
            break
        dy = norm180(w[j][3] - w[i][3])
        if abs(dy) >= YAW_STEP:
            ysteps.append((w[i][0] - t0, dy))
            i = j + 1
        else:
            i += 1

    # ---- 时间表(每 0.5 s 打一行) ----
    print("     t(s)   沿轴cm  垂直cm  垂直速度cm/s   速度cm/s   yaw°    Δyaw°")
    step = 0.5
    tt = t0
    while tt <= w[-1][0] + 1e-9:
        k = min(range(n), key=lambda q: abs(w[q][0] - tt))
        along, perp = proj(w[k])
        k2 = min(range(n), key=lambda q: abs(w[q][0] - (tt - step)))
        if k2 == k:
            vperp = vspeed = float("nan")
        else:
            a2, p2 = proj(w[k2])
            dt = w[k][0] - w[k2][0]
            vperp = (perp - p2) / dt * 100
            vspeed = math.hypot(along - a2, perp - p2) / dt * 100
        print("   %6.1f %8.1f %7.1f %10.1f %11.1f %8.2f %8.2f"
              % (tt - t0, along * 100, perp * 100, vperp, vspeed,
                 w[k][3], norm180(w[k][3] - w[0][3])))
        tt += step

    # ---- 结论 ----
    end_along, end_perp = proj(w[-1])
    lx, ly = cmd.get("vx", 0.0), cmd.get("vy", 0.0)
    kind = "横向" if abs(ly) > abs(lx) else "前后"
    print("   >>> %s运动 %.1f s: 沿轴 %.1f cm, 垂直(南北)漂移 %+.1f cm"
          % (kind, w[-1][0] - w[0][0], end_along * 100, end_perp * 100))
    if abs(end_along) > 0.1:
        print("       垂直漂移率 = %.1f cm/m(每走 1 m 斜这么多)"
              % (end_perp / abs(end_along) * 100))
    print("       其中突跳 %d 次, 合计 %+.1f cm(占垂直漂移 %.0f%%); 其余 %.1f cm 是平滑漂移"
          % (len(jumps), jump_perp,
             100 * abs(jump_perp) / abs(end_perp * 100) if abs(end_perp) > 1e-9 else 0,
             end_perp * 100 - jump_perp))
    for j in jumps[:20]:
        print("       突跳 t=%5.2f s: 垂直 %+5.1f cm / 沿轴 %+5.1f cm (%.0f ms), yaw %+.2f°→%+.2f°"
              % (j["t"], j["d_perp"], j["d_along"], j["dt"] * 1000,
                 j["yaw0"], j["yaw1"]))
    if len(jumps) > 20:
        print("       (共 %d 次, 只列前 20)" % len(jumps))
    yaw_drift = norm180(w[-1][3] - w[0][3])
    dur = w[-1][0] - w[0][0]
    print("       车头 yaw: 起始 %.2f° → 结束 %.2f°, 共漂 %+.2f°(%.2f°/s), 突变 %d 次"
          % (w[0][3], w[-1][3], yaw_drift, yaw_drift / dur if dur > 0 else 0,
             len(ysteps)))
    for t, dy in ysteps[:10]:
        print("       yaw 突变 t=%5.2f s: %+.2f°" % (t, dy))
    if abs(yaw_drift) > 2.0:
        notes.append("%s: 横向运动时车头漂了 %+.1f°(%.2f°/s) —— 底盘四个轮子出力不对称"
                     % (tag, yaw_drift, yaw_drift / dur))
    if len(jumps) > 0:
        notes.append("%s: 出现 %d 次垂直突跳(合计 %+.1f cm)—— 车轮/辊子打滑或卡滞"
                     % (tag, len(jumps), jump_perp))
    print()


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    path = sys.argv[1]
    ref_s = float(sys.argv[2]) if len(sys.argv) > 2 else REF_S
    samples, segs = parse(path)
    print("=" * 78)
    print("日志: %s (%d 位姿样本, %d 段)" % (path, len(samples), len(segs)))
    if not samples:
        print("⚠ 没有位姿样本 —— 记录时 Motive 在推流吗?")
        return 1
    dur = samples[-1][0] - samples[0][0]
    print("位姿率 %.1f Hz, 共 %.2f s" % (len(samples) / dur if dur > 0 else 0, dur))
    if not segs:
        segs = [{"tag": "整段", "cmd": {}, "i0": 0, "i1": len(samples),
                 "t0": samples[0][0], "t1": samples[-1][0]}]
    notes = []
    for s in segs:
        report_seg(samples, s, ref_s, notes)
    if notes:
        print("=" * 78)
        print("⚠ 可疑点:")
        for x in notes:
            print("  - " + x)
    return 0


if __name__ == "__main__":
    sys.exit(main())
