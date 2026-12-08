#!/usr/bin/env python3
"""FireWarm 串口自测上位机。

固件端（Core/Src/uart_test.c）会持续输出心跳，并响应命令。
本脚本自动找出 CH340 串口，跑一轮收发自检，给出 PASS/FAIL 和退出码。

用法：
    python tools/uart_test.py                # 自动找 CH340
    python tools/uart_test.py -p COM7        # 指定端口
    python tools/uart_test.py -p COM7 --bt   # 顺便测蓝牙口（USART2, 9600）
"""

from __future__ import annotations

import argparse
import re
import sys
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover
    sys.exit("缺少 pyserial：pip install -r tools/requirements.txt")

BAUD_CONSOLE = 115200   # USART1 → CH340
BAUD_BT = 9600          # USART2 → 蓝牙模块

# CH340 常见 VID:PID；部分国产兼容片显示 1a86:7523 / 1a86:5523
CH340_IDS = {
    (0x1A86, 0x7523),
    (0x1A86, 0x5523),
    (0x1A86, 0x7522),
}


def find_ch340() -> str | None:
    for p in list_ports.comports():
        if (p.vid, p.pid) in CH340_IDS:
            return p.device
        desc = (p.description or "").lower()
        if "ch340" in desc or "usb-serial" in desc:
            return p.device
    return None


class Link:
    def __init__(self, port: str, baud: int) -> None:
        self.port = port
        self.ser = serial.Serial(port, baud, timeout=0.2)
        self.buf = ""

    def close(self) -> None:
        self.ser.close()

    def drain(self, seconds: float) -> None:
        end = time.time() + seconds
        while time.time() < end:
            self.buf += self.ser.read(self.ser.in_waiting or 1).decode("utf-8", "replace")

    def read_until(self, pattern: str, timeout: float = 3.0) -> re.Match[str] | None:
        rx = re.compile(pattern, re.MULTILINE)
        end = time.time() + timeout
        while time.time() < end:
            m = rx.search(self.buf)
            if m:
                return m
            self.buf += self.ser.read(self.ser.in_waiting or 1).decode("utf-8", "replace")
        return None

    def send(self, line: str) -> None:
        self.ser.write(line.encode() + b"\r\n")
        self.ser.flush()


def check(ok: bool, title: str, detail: str = "") -> bool:
    mark = "PASS" if ok else "FAIL"
    print(f"[{mark}] {title}" + (f"  —  {detail}" if detail else ""))
    return ok


def run_console_test(port: str) -> bool:
    print(f"== 控制口 {port} @ {BAUD_CONSOLE} ==")
    link = Link(port, BAUD_CONSOLE)
    results: list[bool] = []
    try:
        link.drain(0.3)
        link.ser.reset_input_buffer()
        link.buf = ""

        m = link.read_until(r"FireWarm uart self-test", timeout=3.0)
        results.append(check(m is not None, "上电横幅",
                              "复位后 3 s 内应打印 banner；若刚烧录过可直接看心跳"))

        hb = link.read_until(r"\[hb (\d+)\] up=(\d+)s tick=(\d+) rx=(\d+)/(\d+)", timeout=3.0)
        results.append(check(hb is not None, "心跳输出",
                              f"hb={hb.group(1)} tick={hb.group(3)}" if hb else "1 s 内没有 [hb n] 行"))

        link.send("ping")
        m = link.read_until(r"pong \(", timeout=2.0)
        results.append(check(m is not None, "ping → pong", "TX/RX 双向都通" if m else "没收到 pong"))

        link.send("info")
        m = link.read_until(r"USART1\s*:\s*PA9/PA10 CH340, (\d+) baud", timeout=2.0)
        if m:
            baud_ok = int(m.group(1)) == BAUD_CONSOLE
            results.append(check(baud_ok, "info 波特率", f"固件报告 {m.group(1)}"))
        else:
            results.append(check(False, "info 波特率", "没收到 info 回包"))

        link.send("info")
        m = link.read_until(r"sysclk\s*:\s*(\d+) Hz", timeout=2.0)
        if m:
            hz = int(m.group(1))
            results.append(check(hz > 0, "系统时钟", f"{hz/1e6:.0f} MHz"))
        else:
            results.append(check(False, "系统时钟", "没读到 sysclk"))

        # 命令回显 + 倒序，用来确认没有字节错位
        link.send("abcdef")
        fwd = link.read_until(r"\[reply\] abcdef", timeout=2.0)
        rev = link.read_until(r"\[reverse\] fedcba", timeout=2.0)
        results.append(check(fwd is not None and rev is not None, "命令回声与倒序",
                              "内容一致" if fwd and rev else "回显内容不符"))

        link.send("stats")
        m = link.read_until(r"USART1 rx=(\d+) tx=(\d+) err=(\d+) drop=(\d+)", timeout=2.0)
        if m:
            errs = int(m.group(3))
            drops = int(m.group(4))
            results.append(check(errs == 0 and drops == 0, "接收错误与丢包",
                                 f"err={errs} drop={drops}"))
        else:
            results.append(check(False, "接收错误与丢包", "没收到 stats 回包"))

        # 连续两行背靠背发送：旧实现会把它们粘成一行，这条专门防回归
        link.buf = ""
        link.ser.write(b"ping\r\ninfo\r\n")
        link.ser.flush()
        pong = link.read_until(r"pong \(", timeout=2.0)
        clk = link.read_until(r"sysclk\s*:", timeout=2.0)
        results.append(check(pong is not None and clk is not None, "连发两行不粘连",
                              "两条命令各自收到回包" if pong and clk else "第二行被吞或两行粘成一行"))

        # 心跳连续性：跨过 1 s 边界必须继续输出
        link.buf = ""
        hb2 = link.read_until(r"\[hb (\d+)\]", timeout=3.0)
        results.append(check(hb2 is not None, "心跳持续",
                              "主循环没被阻塞" if hb2 else "心跳停了，主循环可能卡死"))
    finally:
        link.close()

    return all(results)


def run_bt_test(port: str) -> bool:
    print(f"== 蓝牙口 {port} @ {BAUD_BT} ==")
    link = Link(port, BAUD_BT)
    try:
        link.drain(0.5)
        link.ser.reset_input_buffer()
        link.buf = ""
        link.send("ping")
        ok = link.read_until(r"pong", timeout=2.0) is not None
        return check(ok, "蓝牙 ping → pong", "USART2 收发正常" if ok else "无回包：检查模块波特率/接线")
    finally:
        link.close()


def main() -> int:
    ap = argparse.ArgumentParser(description="FireWarm UART self-test")
    ap.add_argument("-p", "--port", help="CH340 端口，例如 COM7；缺省自动识别")
    ap.add_argument("--bt", metavar="PORT", help="额外测试蓝牙口（USART2, 9600）")
    ap.add_argument("--list", action="store_true", help="只列出串口后退出")
    args = ap.parse_args()

    if args.list:
        for p in list_ports.comports():
            vid = f"{p.vid:04x}:{p.pid:04x}" if p.vid is not None else "-"
            print(f"{p.device:8} {vid}  {p.description}")
        return 0

    port = args.port or find_ch340()
    if not port:
        print("没找到 CH340 串口。插上 USB 后重试，或用 -p COMx 指定。")
        print("现有串口：")
        for p in list_ports.comports():
            print(f"  {p.device}  {p.description}")
        return 2

    ok = run_console_test(port)
    if args.bt:
        ok = run_bt_test(args.bt) and ok

    print("\n结果：", "全部通过" if ok else "存在失败项")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())