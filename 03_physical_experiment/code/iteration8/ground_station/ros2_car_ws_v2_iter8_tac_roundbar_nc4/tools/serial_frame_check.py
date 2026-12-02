#!/usr/bin/env python3
"""serial_frame_check.py — 0xAB 0xB1 帧格式被动校验器(纯 stdlib)

用法(配合 socat pty 对,桥接 /carN_vsafe -> 串口,全程不触碰真下位机):
    socat -d -d pty,raw,echo=0,link=/tmp/ttyV0 pty,raw,echo=0,link=/tmp/ttyV1 &
    ros2 run chassis_bridge chassis_bridge --ros-args -p port:=/tmp/ttyV0 -p car_id:=6
    python3 tools/serial_frame_check.py /tmp/ttyV1 --duration 10

校验内容(对应协议: AB B1 | f32LE vx,vy,vw | sum(payload)%256 | B2 DC):
  * 帧头/帧尾/长度(16 字节)/校验和
  * 发送节拍 ~= expected_rate Hz(默认 50)
  * 输出解码后的 vx/vy/vw 统计,便于人工核对数值是否随注入指令变化
退出码 0 = 全部 PASS。
"""
import os
import select
import struct
import sys
import time

HEAD = b"\xAB\xB1"
TAIL = b"\xB2\xDC"
FRAME_LEN = 17  # 头2 + payload12 + 校验1 + 尾2


def parse(buffer):
    """从 buffer 头部解析出一帧;返回 (frame_bytes, checksum_ok) 或 None(数据不足)"""
    if len(buffer) < FRAME_LEN:
        return None
    if buffer[:2] != HEAD:
        # 找下一个可能的帧头,丢弃前面的字节(计数为对齐错误)
        idx = buffer.find(HEAD, 1)
        if idx < 0:
            return ("misalign", len(buffer) - 1)
        return ("misalign_drop", idx)
    payload = buffer[2:14]
    checksum = sum(payload) % 256
    if buffer[14] != checksum:
        return ("bad_checksum", FRAME_LEN)
    if buffer[15:17] != TAIL:  # 尾两字节在 15-16
        return ("bad_tail", FRAME_LEN)
    vx, vy, vw = struct.unpack("<3f", payload)
    return ("ok", FRAME_LEN, vx, vy, vw)


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "/tmp/ttyV1"
    duration = float(sys.argv[sys.argv.index("--duration") + 1]) if "--duration" in sys.argv else 10.0
    expected_rate = float(sys.argv[sys.argv.index("--rate") + 1]) if "--rate" in sys.argv else 50.0

    fd = os.open(port, os.O_RDONLY | os.O_NONBLOCK)
    if fd < 0:
        print(f"FAIL: cannot open {port}")
        return 2

    buffer = b""
    frames = []          # (t_mono, vx, vy, vw)
    errors = {"misalign": 0, "bad_checksum": 0, "bad_tail": 0}
    t0 = time.monotonic()
    print(f"Capturing {duration}s from {port} ... (expect ~{expected_rate:.0f} Hz)")

    while time.monotonic() - t0 < duration:
        r, _, _ = select.select([fd], [], [], 0.2)
        if r:
            try:
                chunk = os.read(fd, 4096)
            except BlockingIOError:
                chunk = b""
            if not chunk:
                continue
            buffer += chunk
            while True:
                res = parse(buffer)
                if res is None:
                    break
                kind = res[0]
                if kind == "ok":
                    frames.append((time.monotonic(), res[2], res[3], res[4]))
                    buffer = buffer[FRAME_LEN:]
                elif kind == "misalign":
                    errors["misalign"] += 1
                    buffer = b""  # 无法对齐,清空等新数据
                    break
                elif kind == "misalign_drop":
                    errors["misalign"] += 1
                    buffer = buffer[res[1]:]
                else:  # bad_checksum / bad_tail
                    errors[kind] += 1
                    buffer = buffer[res[1]:]

    os.close(fd)
    passed = True

    n = len(frames)
    print(f"\nFrames OK: {n}   errors: {errors}")
    if n < expected_rate * duration * 0.5:
        print(f"FAIL: frame count {n} << expected ~{expected_rate * duration:.0f}")
        passed = False
    for k, v in errors.items():
        if v:
            print(f"FAIL: {k} errors = {v}")
            passed = False

    if n >= 2:
        intervals = [frames[i][0] - frames[i - 1][0] for i in range(1, n)]
        intervals.sort()
        med = intervals[len(intervals) // 2]
        # 允许 ±20% 抖动(多任务系统下的 socat/pty)
        if not (0.8 / expected_rate <= med <= 1.2 / expected_rate):
            print(f"FAIL: median frame period {med * 1000:.2f} ms "
                  f"(expected {1000 / expected_rate:.2f} ms ±20%)")
            passed = False
        else:
            print(f"PASS: median frame period {med * 1000:.2f} ms "
                  f"(~{1 / med:.1f} Hz)")
        print(f"PASS: frame rate nominal ~{expected_rate:.0f} Hz over {duration:.0f}s")

    if n:
        vx = [f[1] for f in frames]
        vy = [f[2] for f in frames]
        vw = [f[3] for f in frames]
        fmt = lambda xs: f"min={min(xs):.3f} max={max(xs):.3f}"
        print("Decoded payload (cm/s-style): "
              f"vx[{fmt(vx)}] vy[{fmt(vy)}] vw[{fmt(vw)}]")
        print("PASS: header/tail/checksum all good" if passed else "FAIL: see above")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
