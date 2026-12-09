// obs_node.cpp -- 视觉观测 TCP 监听实现（Linux/POSIX；Pi 与 WSL 同一套）
#include <motion/obs_node.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>

namespace motion {

ObsNode::ObsNode(Mailbox<GraspObs>& out, uint16_t port)
    : out_(out), port_(port) {}

ObsNode::~ObsNode() {
    stop();          // 先停线程，再关 fd；否则线程可能还在 select/recv
    closeClient();
    if (srv_ >= 0) {
        ::close(srv_);
        srv_ = -1;
    }
}

bool ObsNode::ensureListen() {
    if (srv_ >= 0) return true;

    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        if (!listen_warned_) {
            std::fprintf(stderr, "obs: socket() 失败: %s\n", std::strerror(errno));
            listen_warned_ = true;
        }
        return false;
    }

    int one = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);   // 只给本机 Python，不暴露到网络
    addr.sin_port = htons(port_);
    if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        if (!listen_warned_) {
            std::fprintf(stderr, "obs: bind 127.0.0.1:%u 失败: %s（端口被占？）\n",
                         unsigned(port_), std::strerror(errno));
            listen_warned_ = true;
        }
        ::close(fd);
        return false;
    }
    if (::listen(fd, 1) < 0) {
        if (!listen_warned_) {
            std::fprintf(stderr, "obs: listen(%u) 失败: %s\n",
                         unsigned(port_), std::strerror(errno));
            listen_warned_ = true;
        }
        ::close(fd);
        return false;
    }

    srv_ = fd;
    listening_.store(true);
    std::printf("obs: TCP %u 监听中（grasp 行；只记录，不执行）\n", unsigned(port_));
    return true;
}

void ObsNode::closeClient() {
    if (cli_ >= 0) {
        ::close(cli_);
        cli_ = -1;
    }
    buf_.clear();
}

void ObsNode::handleLine(const std::string& line) {
    std::string s = line;
    if (!s.empty() && s.back() == '\r') s.pop_back();
    if (s.empty() || s[0] == '#') return;

    // 同一端口上还有 disk/block/ring/...；本节点只消费 grasp，其它行忽略而不是算坏行。
    const size_t sp = s.find_first_of(" \t");
    const std::string kind = (sp == std::string::npos) ? s : s.substr(0, sp);
    if (kind != "grasp") {
        ++ignored_;
        return;
    }

    GraspObs obs;
    std::string err;
    if (parseGraspLine(s, obs, &err)) {
        out_.publish(obs);
        ++good_;
        return;
    }
    ++bad_;
    if (bad_.load() <= 5) {
        std::fprintf(stderr, "obs: 丢弃坏行 %s（%s）\n", s.c_str(), err.c_str());
    }
}

void ObsNode::step() {
    if (!ensureListen()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        return;
    }

    fd_set rfds;
    FD_ZERO(&rfds);
    FD_SET(srv_, &rfds);
    int maxfd = srv_;
    if (cli_ >= 0) {
        FD_SET(cli_, &rfds);
        if (cli_ > maxfd) maxfd = cli_;
    }

    timeval tv{};
    tv.tv_sec = 0;
    tv.tv_usec = 100000;   // 100ms：保证 stop() 能及时 join
    const int n = ::select(maxfd + 1, &rfds, nullptr, nullptr, &tv);
    if (n <= 0) return;

    if (FD_ISSET(srv_, &rfds)) {
        const int c = ::accept(srv_, nullptr, nullptr);
        if (c >= 0) {
            if (cli_ >= 0) {
                std::printf("obs: 新客户端接入，关闭旧连接\n");
                closeClient();
            }
            cli_ = c;
            buf_.clear();
            std::printf("obs: 客户端已连接\n");
        }
    }

    if (cli_ >= 0 && FD_ISSET(cli_, &rfds)) {
        char tmp[1024];
        const ssize_t r = ::recv(cli_, tmp, sizeof(tmp), 0);
        if (r == 0) {
            std::printf("obs: 客户端断开\n");
            closeClient();
        } else if (r < 0) {
            if (errno != EINTR && errno != EAGAIN) {
                std::printf("obs: recv 失败: %s\n", std::strerror(errno));
                closeClient();
            }
        } else {
            buf_.append(tmp, size_t(r));
            if (buf_.size() > 8192) {
                ++bad_;
                std::fprintf(stderr, "obs: 单行超过 8192B，清空缓冲\n");
                buf_.clear();
                return;
            }
            size_t pos;
            while ((pos = buf_.find('\n')) != std::string::npos) {
                const std::string line = buf_.substr(0, pos);
                buf_.erase(0, pos + 1);
                handleLine(line);
            }
        }
    }
}

} // namespace motion
