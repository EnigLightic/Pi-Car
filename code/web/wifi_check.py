#!/usr/bin/env python3
"""Send short test commands to wifi.c on the Pi and check its console output."""

import argparse
import socket
import time


TAP_SECONDS = 0.25
WAIT_SECONDS = 0.5


def run_checks(host, port, wheels_up):
    cases = (
        ("显式停车", b"ONA", b"ONE", WAIT_SECONDS, "forward → stop (command)"),
        ("TCP 断连停车", b"ONA", None, 0, "forward → stop (disconnect)"),
        ("静默超时停车", b"ONA", None, WAIT_SECONDS, "forward → stop (timeout)"),
        ("后退", b"ONB", b"ONE", WAIT_SECONDS, "back → stop (command)"),
        ("左转", b"ONC", b"ONE", WAIT_SECONDS, "left → stop (command)"),
        ("右转", b"OND", b"ONE", WAIT_SECONDS, "right → stop (command)"),
        ("旧客户端停车键", b"ONA", b"ONF", WAIT_SECONDS, "forward → stop (command)"),
    )

    for label, motion, stop, keep_open, expected in cases:
        print(f"\n{label}。树莓派上应出现 {expected}。", flush=True)
        if wheels_up and input("按回车开始，输入 q 结束。 ").strip():
            return
        with socket.create_connection((host, port), timeout=3) as client:
            client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            client.sendall(motion)
            time.sleep(TAP_SECONDS)
            if stop is not None:
                client.sendall(stop)
            # Let the Pi observe an explicit stop or timeout before closing TCP.
            time.sleep(keep_open)
        time.sleep(0.15)
        if wheels_up and input("日志和轮子表现符合预期时按回车，否则输入 q。 ").strip():
            return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("host", help="树莓派的 IPv4 地址")
    parser.add_argument("--port", type=int, default=2001)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--dry-run", action="store_true", help="树莓派已启动 ./wifi --dry-run")
    mode.add_argument("--wheels-up", action="store_true", help="四轮已架空，分步验证电机")
    args = parser.parse_args()

    if args.wheels_up and input("确认四轮架空且线缆远离车轮后，输入 YES。 ").strip() != "YES":
        return
    try:
        run_checks(args.host, args.port, args.wheels_up)
    except OSError as error:
        parser.exit(1, f"TCP 测试失败 {error}\n")
    except (KeyboardInterrupt, EOFError):
        parser.exit(130, "\n测试结束。\n")


if __name__ == "__main__":
    main()

