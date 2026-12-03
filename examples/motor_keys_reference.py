#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""按 2026-11-26 的终端日志整理的键盘控制参考实现。

默认只打印操作说明；只有在台架、物理断电和 CAN 反馈确认后，显式
传入 --real 才会访问 can0。该脚本不能充当急停/看门狗，不证明原脚本
逐字如此，也不用于与 rm_hw 同时控制电调。
"""
import argparse
import select
import socket
import struct
import sys
import termios
import time
import tty

MOTOR_ID = 0x204
COMMAND_ID = 0x200
CURRENT_RAW = 800  # 原始电流指令值，不是 rpm
PULSE_SECONDS = 0.5
FEEDBACK_TIMEOUT_SECONDS = 0.2


def send_current(can_socket, value):
    # ID 4 占 0x200 帧最后两字节；其他三组设为零。
    data = b"\x00" * 6 + struct.pack(">h", value)
    frame = struct.pack("=IB3x8s", COMMAND_ID, 8, data)
    can_socket.send(frame)


def get_feedback(can_socket):
    deadline = time.monotonic() + FEEDBACK_TIMEOUT_SECONDS
    while time.monotonic() < deadline:
        remaining = max(0.0, deadline - time.monotonic())
        if not select.select([can_socket], [], [], remaining)[0]:
            break
        can_id, length, data = struct.unpack("=IB3x8s", can_socket.recv(16))
        if can_id & 0x7FF == MOTOR_ID and length == 8:
            return struct.unpack(">h", data[2:4])[0]  # 转子 rpm
    raise RuntimeError("未收到 0x204 反馈；必须立即停止并检查实物")


def stop(can_socket):
    for _ in range(5):
        send_current(can_socket, 0)
        time.sleep(0.02)


def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--real", action="store_true", help="显式启用实物 CAN 发送")
    args = parser.parse_args()
    if not args.real:
        print("参考脚本默认不发送 CAN 帧。请先读 notes/can_motor_keyboard.md。")
        return
    if not sys.stdin.isatty():
        raise RuntimeError("需要在可直接按键的主机交互终端执行")

    can_socket = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    try:
        can_socket.bind(("can0",))
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setcbreak(fd)
            print("W 正转、S 反转，单次 0.5 秒；Q 退出")
            get_feedback(can_socket)
            stop(can_socket)
            while True:
                key = sys.stdin.read(1).lower()
                if key == "q":
                    break
                if key not in ("w", "s"):
                    continue
                rpm = get_feedback(can_socket)
                value = CURRENT_RAW if key == "w" else -CURRENT_RAW
                print(f"\n开始{'正转' if value > 0 else '反转'}；初始反馈 {rpm} rpm")
                end = time.monotonic() + PULSE_SECONDS
                try:
                    while time.monotonic() < end:
                        rpm = get_feedback(can_socket)
                        send_current(can_socket, value)
                        time.sleep(0.02)
                finally:
                    stop(can_socket)
                print(f"已发送零指令；最后反馈 {rpm} rpm；须确认实物已停")
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    finally:
        try:
            stop(can_socket)
        except OSError:
            print("零帧发送失败：立即使用现场断电开关停机", file=sys.stderr)
        can_socket.close()


if __name__ == "__main__":
    try:
        run()
    except (OSError, RuntimeError, KeyboardInterrupt) as error:
        print(f"通信/运行异常：{error}；检查实物是否停机，必要时断电", file=sys.stderr)
        raise SystemExit(1)
