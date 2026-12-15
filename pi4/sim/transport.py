"""仿真链路的单线程、非阻塞传输。慢读端可丢遥测，不能拖住模拟时钟。"""
import os
import socket


class PtyLink:
    """Linux PTY。外部进程可经软链接接入，内置闭环直接继承 master fd。"""

    def __init__(self, name=None):
        import pty
        import tty
        self.master, self.slave = pty.openpty()
        self.name = None
        self.pending = b""
        try:
            tty.setraw(self.slave)  # 禁用回显，避免把自身遥测当命令
            os.set_blocking(self.master, False)
            self.path = os.ttyname(self.slave)
            if name:
                os.symlink(self.path, name)  # 已存在的路径（包括断链）一律保留
                self.name = name
        except BaseException:
            self.close()
            raise

    def recv(self):
        try:
            return os.read(self.master, 4096)
        except BlockingIOError:
            return b""

    def send(self, data):
        if not self.pending:
            self.pending = data
        if self.pending:
            try:
                n = os.write(self.master, self.pending)
                sent, self.pending = self.pending[:n], self.pending[n:]
                return sent
            except BlockingIOError:
                pass
        return b""

    def close(self):
        os.close(self.master)
        os.close(self.slave)
        if self.name and os.path.islink(self.name) and os.readlink(self.name) == self.path:
            os.unlink(self.name)


class TcpServer:
    """单连接 TCP。与 PTY 共用同一个调度循环，避免并发修改模拟器状态。"""

    def __init__(self, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", port))
        self.sock.listen(1)
        self.sock.setblocking(False)
        self.port = self.sock.getsockname()[1]
        self.conn = None
        self.pending = b""

    def _disconnect(self):
        self.conn.close()
        self.conn = None
        self.pending = b""

    def recv(self):
        if self.conn is None:
            try:
                self.conn, addr = self.sock.accept()
            except BlockingIOError:
                return b""
            self.conn.setblocking(False)
            self.conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            print("[sim] Pi 已连接", addr, flush=True)
        try:
            data = self.conn.recv(4096)
            if data:
                return data
        except BlockingIOError:
            return b""
        except OSError:
            pass
        self._disconnect()
        return b""

    def send(self, data):
        if self.conn is None:
            return
        if not self.pending:
            self.pending = data
        if self.pending:
            try:
                n = self.conn.send(self.pending)
                self.pending = self.pending[n:]
            except BlockingIOError:
                pass
            except OSError:
                self._disconnect()

    def close(self):
        if self.conn is not None:
            self._disconnect()
        self.sock.close()
