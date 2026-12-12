#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""transport.py -- 虚拟串口桥：TCP server（Pi 侧 socat pty → 本端口）

Pi 侧用法（在 Pi 上执行，把 pty 转发到运行仿真器的 PC）：
    socat PTY,link=/dev/ttyV407,raw TCP:192.168.x.x:9000
然后 serial_node_v2 打开 /dev/ttyV407 即可 —— 对它来说这就是 407。
"""
import socket
import threading


class TcpServer:
    """单连接 TCP server：recv → on_rx 回调；send() 广播回发帧。"""

    def __init__(self, port, on_rx, on_connect=None):
        self.port = port
        self.on_rx = on_rx
        self.on_connect = on_connect
        self.sock = None
        self.conn = None
        self._stop = threading.Event()

    def start(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", self.port))
        self.sock.listen(1)
        threading.Thread(target=self._serve, daemon=True).start()

    def _serve(self):
        self.sock.settimeout(0.5)
        while not self._stop.is_set():
            try:
                conn, addr = self.sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            self.conn = conn
            if self.on_connect:
                self.on_connect(addr)
            conn.settimeout(0.1)
            while not self._stop.is_set():
                try:
                    data = conn.recv(4096)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not data:
                    break
                self.on_rx(data)
            try:
                conn.close()
            except OSError:
                pass
            self.conn = None

    def send(self, data):
        if self.conn is not None:
            try:
                self.conn.sendall(data)
                return len(data)
            except OSError:
                self.conn = None
        return 0

    def stop(self):
        self._stop.set()
        if self.sock:
            self.sock.close()
