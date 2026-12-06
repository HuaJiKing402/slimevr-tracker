#!/usr/bin/env python3
"""slimevr-tracker 串口配网 / 监视工具。

以 DTR/RTS 空闲状态打开串口：不会复位板子，同时占住端口，
阻止 SlimeVR Server 的串口自动连接抢口（Server 抢口会把板子按住复位）。
正常 VR 使用时板子走电池、不插 USB，无需本工具。

用法:
    python tools/provision.py                 # 交互式配网（提示输入 WiFi）
    python tools/provision.py --monitor       # 只看日志（同时占口保护）
    python tools/provision.py --cmd "status"  # 发一条命令，看 3 秒回显
"""
import argparse
import getpass
import sys
import threading
import time

import serial


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM9")
    ap.add_argument("--monitor", action="store_true", help="只打印日志")
    ap.add_argument("--cmd", help="发送单条命令后退出")
    args = ap.parse_args()

    s = serial.Serial()
    s.port = args.port
    s.baudrate = 115200
    s.dtr = False
    s.rts = False
    s.timeout = 0.2
    s.open()
    print(f"[open] {args.port}（DTR/RTS 空闲，不复位板子）")

    stop = False

    def reader():
        while not stop:
            line = s.readline()
            if line:
                sys.stdout.write(line.decode("utf-8", "replace"))
                sys.stdout.flush()

    t = threading.Thread(target=reader, daemon=True)
    t.start()

    try:
        if args.cmd:
            s.write((args.cmd + "\n").encode())
            time.sleep(3)
        elif args.monitor:
            print("[monitor] Ctrl+C 退出")
            while True:
                time.sleep(1)
        else:
            time.sleep(0.5)
            ssid = input("WiFi SSID: ").strip()
            pw = getpass.getpass("WiFi 密码: ")
            s.write(f"wifi {ssid} {pw}\n".encode())
            print("[sent] 等待板子保存并连接 WiFi ...")
            time.sleep(10)
            srv = input("Server IP（直接回车 = 自动广播发现）: ").strip()
            if srv:
                s.write(f"server {srv}\n".encode())
                time.sleep(3)
            print("[done] 配网完成。板子会自动寻找 SlimeVR Server。")
            print("       记得把启动日志里的 WiFi MAC 加进 Server 的 knownDevices。")
            time.sleep(2)
    except KeyboardInterrupt:
        pass
    finally:
        stop = True
        time.sleep(0.3)
        s.close()


if __name__ == "__main__":
    main()