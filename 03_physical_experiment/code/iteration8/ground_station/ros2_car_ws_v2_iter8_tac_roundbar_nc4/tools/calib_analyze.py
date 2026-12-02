#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""calib_analyze.py — 解析 calib.py / pulse.py 日志,算出运动学结论与建议参数

用法: python3 tools/calib_analyze.py <日志文件> [...]

每段给出: 时长 / 走向长度 / **运动方向 φ** / 平均板 yaw / 段内 yaw 变化 / 直线度 / 速度比。
方向用主成分(总体最小二乘)拟合"稳定段"轨迹(去掉起步瞬态),横向残差量化直线度。

对一辆车汇总:
  α = +vx 的运动方位(= 车头方位);板 yaw 取 vx 段均值的圆平均。
  * 正常车(+vy 在 α+90°,即向左): correctpi3=1  yaw_sign=1   heading_offset = α − 板yaw
  * 镜像车(+vy 在 α−90°,即向右): correctpi3=−1 yaw_sign=−1  heading_offset = −G − 180
    (G = α − 板yaw;镜像车必须同时用两个 −1,只改 correctpi3 的"合成 offset"是仅在
    当时朝向下成立的应急解 —— 所需 offset 随朝向以 −2× 漂移;原理见指南 §3.7)

另外检查两轴夹角 |β−α| 是否等于 90°: 不足 90° 说明横向通道斜着走(按 ←/→ 会串进
前后分量), 输出建议的 `skew_deg` 供 keyboard_drive 补偿(见 tools/keyboard_test/)。


世界坐标: x_w = natnet x(东), y_w = −natnet z(北); 角度逆时针为正,单位度。
"""
import sys, math

STEADY_SKIP = 0.40      # 段首瞬态(起步)丢弃秒数
TAIL_SKIP = 0.08        # 段尾丢弃秒数


def circ_mean(degs):
    s = sum(math.sin(math.radians(d)) for d in degs) / len(degs)
    c = sum(math.cos(math.radians(d)) for d in degs) / len(degs)
    return math.degrees(math.atan2(s, c))


def norm180(a):
    return (a + 180.0) % 360.0 - 180.0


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
            samples.append((t, x, -z, yaw))          # 世界系 (x_w, y_w)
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


def fit_dir(pts):
    """主成分拟合: 返回 (方向角°, 走向长度m, 横向残差cm)。pts=[(t,xw,yw),...]"""
    n = len(pts)
    mx = sum(p[1] for p in pts) / n
    my = sum(p[2] for p in pts) / n
    sxx = sum((p[1] - mx) ** 2 for p in pts) / n
    syy = sum((p[2] - my) ** 2 for p in pts) / n
    sxy = sum((p[1] - mx) * (p[2] - my) for p in pts) / n
    theta = 0.5 * math.atan2(2 * sxy, sxx - syy)
    ux, uy = math.cos(theta), math.sin(theta)
    along = [((p[1] - mx) * ux + (p[2] - my) * uy) for p in pts]
    perp = [(-(p[1] - mx) * uy + (p[2] - my) * ux) for p in pts]
    length = max(along) - min(along)
    rms_perp = math.sqrt(sum(v * v for v in perp) / n) * 100.0
    if along[-1] < along[0]:
        theta += math.pi
    return math.degrees(theta), length, rms_perp


def analyze(path):
    samples, segs = parse(path)
    print("=" * 84)
    print("日志: %s   (%d 位姿样本, %d 段)" % (path, len(samples), len(segs)))
    if not samples or not segs:
        print("  ⚠ 样本或分段不足")
        return
    print("%-20s %5s %7s %9s %8s %8s %8s"
          % ("段", "时长", "走向cm", "方向φ°", "板yaw°", "Δyaw°", "直线度cm"))
    meas = []                                  # 每段测量结果
    for s in segs:
        dur = s["t1"] - s["t0"]
        win = [q for q in samples[s["i0"]:s["i1"]]
               if s["t0"] + STEADY_SKIP <= q[0] <= s["t1"] - TAIL_SKIP]
        if len(win) < 6:
            win = [q for q in samples[s["i0"]:s["i1"]] if s["t0"] <= q[0] <= s["t1"]]
        if len(win) < 4:
            print("%-20s  ⚠ 段内样本不足(%d) —— 该段作废" % (s["tag"], len(win)))
            continue
        phi, length, rms = fit_dir(win)
        m = max(3, len(win) // 6)
        dyaw = norm180(circ_mean([q[3] for q in win[-m:]]) -
                       circ_mean([q[3] for q in win[:m]]))
        yawm = circ_mean([q[3] for q in win])
        cmd = s["cmd"]
        vcmd = math.hypot(cmd.get("vx", 0.0), cmd.get("vy", 0.0))
        ratio = (length / dur * 100) / vcmd if vcmd > 0 else float("nan")
        print("%-20s %5.2f %7.1f %9.2f %8.2f %8.2f %8.2f"
              % (s["tag"], dur, length * 100, phi, yawm, dyaw, rms))
        if vcmd > 0 and length < 0.02:          # 发了指令却几乎没位移 ⇒ 车根本没动
            print("   ❌ 该段车没动(位移 %.1f cm),作废 —— 检查电机电源/电池、"
                  "车端桥是否在跑、/dev/ttyUSB0、桥是否被 BACKSPACE 禁用" % (length * 100))
            continue
        meas.append({"tag": s["tag"], "cmd": cmd, "phi": phi, "yaw": yawm,
                     "len": length, "dur": dur, "rms": rms, "ratio": ratio,
                     "dyaw": dyaw})

    # ---- 汇总 ----
    fwd = [m for m in meas if m["cmd"].get("vx", 0) != 0]
    lat = [m for m in meas if m["cmd"].get("vy", 0) != 0]
    yaws = [m for m in meas if abs(m["cmd"].get("w", 0)) > 0]
    if not fwd:
        print("  (无 vx 段,不能推定车头方位)\n")
        return
    alphas = [m["phi"] if m["cmd"]["vx"] > 0 else m["phi"] - 180.0 for m in fwd]
    alpha = circ_mean(alphas)
    yaw_ref = circ_mean([m["yaw"] for m in fwd])
    print("  α(+vx 车头方位) = %.2f°   板yaw(运动时) = %.2f°" % (alpha, yaw_ref))
    if len(fwd) > 1:
        dev = norm180(fwd[-1]["phi"] - fwd[0]["phi"] + 180.0)
        print("  正反向偏离 180° 的量 = %.2f° (越小越对称; >3° 说明底盘有跑偏)" % dev)
    mirror = None
    if lat:
        # 与 vx 段同样先按指令正负把 φ 归一到 "+vy 方向" 再圆平均。
        # 否则 B(+vy) 与 B-(−vy) 两段 φ 相差 180°,圆平均两个反平行向量 = 纯噪声,
        # 会算出任意的 β(曾把正交的正常车误判成"镜像车、skew=89°")。
        betas = [m["phi"] if m["cmd"]["vy"] > 0 else m["phi"] - 180.0 for m in lat]
        beta = circ_mean(betas)
        rel = norm180(beta - alpha)
        mirror = rel < 0
        print("  β(+vy 方位) = %.2f° , 相对 α 偏 %+.2f° ⇒ %s"
              % (beta, rel, "+vy 向右 → **镜像车**" if mirror else "+vy 向左 → 正常车"))
        # 两轴不正交(偏斜)检查: 正常车夹角应为 +90°、镜像车 −90°。差 ε 意味着
        # 走横向时必然串进 sin(ε) 的前后分量 —— 现象就是"按 ←/→ 车走斜线",
        # 而走前后完全正常(该通道只差 1/cos(ε) 的速度尺度)。ε 与朝向无关,
        # 是底盘(或轮组)几何属性, 与刚体板安装角度无关。
        skew = (90.0 if not mirror else -90.0) - rel
        if abs(skew) > 1.5:
            t = math.tan(math.radians(abs(skew)))
            print("  ⚠ 底盘两轴不正交: 夹角 %.2f°(应为 %.0f°), 偏差 ε=%+.2f°"
                  % (abs(rel), 90.0 if not mirror else -90.0, skew))
            print("     ⇒ 发横向指令时会混进 %.1f%% 的前后分量(横向走 1 m 斜 %.0f cm);"
                  " 走前后不受影响" % (t * 100, t * 100))
            print("     ⇒ keyboard_drive 补偿参数: skew_deg=%.1f" % skew)
        else:
            print("  两轴正交(偏差 ε=%+.2f°, ≤1.5° 视为合格)" % skew)
    if mirror is False:
        print("  ★ 建议: correctpi3=1  heading_offset_deg=%.1f" % norm180(alpha - yaw_ref))
    elif mirror is True:
        # 新方案(yaw_sign=-1): offset = −G − 180, G = α − 板yaw。
        # 注意不是老的"−α − 板yaw − 180"(那是 correctpi3=−1 单独用时的应急值,
        # 只在当前朝向下成立,且两者相差 2·板yaw)。
        G = norm180(alpha - yaw_ref)
        print("  ★ 建议(镜像车新方案): correctpi3=-1  yaw_sign=-1  heading_offset_deg=%.1f"
              % norm180(-G - 180.0))
        print("      (G = α − 板yaw = %.2f°,同一车换朝向不变;"
              "应急旧解 offset=%.1f 只在当前朝向成立,勿用)"
              % (G, norm180(-alpha - yaw_ref - 180.0)))
    else:
        print("  ⚠ 缺 +vy 段,无法判定镜像 ⇒ 只给正常车候选: "
              "correctpi3=1  heading_offset_deg=%.1f" % norm180(alpha - yaw_ref))
    for m in yaws:
        kind = "有反应(vw 可用!)" if abs(m["dyaw"]) > 3.0 else "无反应(正常)"
        print("  w 通道: 位移 %.2f cm, 段内 yaw 变化 %+.2f° ⇒ %s"
              % (m["len"] * 100, m["dyaw"], kind))
    print()


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    for p in sys.argv[1:]:
        analyze(p)
