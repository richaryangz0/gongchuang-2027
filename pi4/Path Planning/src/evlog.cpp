#include <vision/evlog.h>

#include <charconv>
#include <chrono>
#include <cstdarg>
#include <cstring>

namespace vision {

namespace {

bool parseU64(const std::string& s, uint64_t& v) {
    if (s.empty()) return false;
    uint64_t out = 0;
    const auto r = std::from_chars(s.data(), s.data() + s.size(), out);
    if (r.ec != std::errc() || r.ptr != s.data() + s.size()) return false;
    v = out;
    return true;
}

bool parseU32(const std::string& s, uint32_t& v) {
    uint64_t tmp = 0;
    if (!parseU64(s, tmp) || tmp > 0xFFFFFFFFull) return false;
    v = static_cast<uint32_t>(tmp);
    return true;
}

// 依次取出前 n 个逗号字段（原地推进 s）
bool takeField(std::string& s, std::string& out) {
    const size_t p = s.find(',');
    if (p == std::string::npos) {
        out = std::move(s);
        s.clear();
        return !out.empty();
    }
    out = s.substr(0, p);
    s.erase(0, p + 1);
    return true;
}

} // namespace

uint64_t evlogNowUs() {
    using namespace std::chrono;
    return static_cast<uint64_t>(
        duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count());
}

bool evlogParseLine(const std::string& line, EvRecord& out) {
    if (line.empty() || line[0] == '#') return false;
    std::string s = line;
    if (!s.empty() && s.back() == '\r') s.pop_back();
    std::string kind, ts, src, seq, rest;
    if (!takeField(s, kind) || kind.size() != 1) return false;
    const char k = kind[0];
    if (!std::strchr("EPCFTWRO", k)) return false;
    if (!takeField(s, ts) || !takeField(s, src) || !takeField(s, seq)) return false;

    uint64_t t_us = 0;
    uint32_t seq_v = 0;
    if (!parseU64(ts, t_us)) return false;
    if (!parseU32(seq, seq_v)) return false;

    out.kind = k;
    out.t_us = t_us;
    out.src = std::move(src);
    out.seq = seq_v;
    out.rest = std::move(s);
    return true;
}

bool evlogLoad(const std::string& path, std::vector<EvRecord>& out,
               size_t* bad_lines, std::string* err) {
    out.clear();
    if (bad_lines) *bad_lines = 0;
    std::FILE* f = std::fopen(path.c_str(), "r");
    if (!f) {
        if (err) *err = "打不开日志文件: " + path;
        return false;
    }
    char buf[512];
    while (std::fgets(buf, sizeof buf, f)) {
        std::string line(buf);
        if (!line.empty() && line.back() == '\n') line.pop_back();
        if (line.empty() || line[0] == '#') continue;
        EvRecord r;
        if (evlogParseLine(line, r)) out.push_back(std::move(r));
        else if (bad_lines) ++*bad_lines;
    }
    std::fclose(f);
    return true;
}

void evlogParseParams(const std::string& s,
                      std::vector<std::pair<std::string, std::string>>& kv) {
    kv.clear();
    size_t pos = 0;
    while (pos <= s.size()) {
        const size_t semi = s.find(';', pos);
        const std::string item = s.substr(pos, semi == std::string::npos ? std::string::npos : semi - pos);
        if (!item.empty()) {
            const size_t eq = item.find('=');
            if (eq != std::string::npos && eq > 0)
                kv.emplace_back(item.substr(0, eq), item.substr(eq + 1));
        }
        if (semi == std::string::npos) break;
        pos = semi + 1;
    }
}

std::string evlogParam(const std::string& params, const char* key) {
    std::vector<std::pair<std::string, std::string>> kv;
    evlogParseParams(params, kv);
    for (const auto& p : kv)
        if (p.first == key) return p.second;
    return {};
}

bool EventLog::open(const std::string& path, const std::string& run_id) {
    close();
    std::lock_guard<std::mutex> lk(mu_);
    f_ = std::fopen(path.c_str(), "w");
    if (!f_) return false;
    std::fprintf(f_, "# EVLOG v1 src=pi run=%s mono=us\n", run_id.c_str());
    std::fflush(f_);
    lines_ = 0;
    last_pose_ = last_cmd_ = last_fb_ = last_truth_ = last_obs_ = 0;
    return true;
}

void EventLog::close() {
    std::lock_guard<std::mutex> lk(mu_);
    if (f_) {
        std::fflush(f_);
        std::fclose(f_);
        f_ = nullptr;
    }
}

void EventLog::flush() {
    std::lock_guard<std::mutex> lk(mu_);
    if (f_) std::fflush(f_);
}

void EventLog::setMinIntervalUs(uint64_t pose, uint64_t cmd, uint64_t fb,
                                uint64_t truth, uint64_t obs) {
    std::lock_guard<std::mutex> lk(mu_);
    min_pose_ = pose; min_cmd_ = cmd; min_fb_ = fb;
    min_truth_ = truth; min_obs_ = obs;
}

bool EventLog::writeLocked(const char* buf, size_t len) {
    if (!f_) return false;
    if (std::fwrite(buf, 1, len, f_) != len) return false;
    // 20 行或 200ms 内必然有一次 flush：崩溃最多丢最后 20 行
    if ((++lines_ % 20) == 0) std::fflush(f_);
    return true;
}

bool EventLog::rateOk(uint64_t& last, uint64_t t_us, uint64_t min_us) {
    if (min_us == 0) { last = t_us; return true; }
    if (last != 0 && t_us >= last && t_us - last < min_us) return false;
    last = t_us;
    return true;
}

void EventLog::event(uint64_t t_us, const char* src, const char* code,
                     const std::string& params) {
    std::lock_guard<std::mutex> lk(mu_);
    char buf[512];
    const int n = std::snprintf(buf, sizeof buf, "E,%llu,%s,0,%s,%s\n",
                                static_cast<unsigned long long>(t_us), src, code,
                                params.c_str());
    if (n <= 0) return;
    writeLocked(buf, static_cast<size_t>(n) < sizeof buf ? static_cast<size_t>(n) : sizeof buf - 1);
}

bool EventLog::pose(uint64_t t_us, const char* src, uint32_t seq,
                    float x, float y, float th, float vx, float vy, float w) {
    std::lock_guard<std::mutex> lk(mu_);
    if (!rateOk(last_pose_, t_us, min_pose_)) return false;
    char buf[256];
    const int n = std::snprintf(buf, sizeof buf,
        "P,%llu,%s,%u,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",
        static_cast<unsigned long long>(t_us), src, seq, x, y, th, vx, vy, w);
    return n > 0 && writeLocked(buf, static_cast<size_t>(n));
}

bool EventLog::cmd(uint64_t t_us, const char* src, uint32_t seq,
                   uint8_t mode, const int16_t wheel[4]) {
    std::lock_guard<std::mutex> lk(mu_);
    if (!rateOk(last_cmd_, t_us, min_cmd_)) return false;
    char buf[192];
    const int n = std::snprintf(buf, sizeof buf, "C,%llu,%s,%u,%u,%d,%d,%d,%d\n",
        static_cast<unsigned long long>(t_us), src, seq, unsigned(mode),
        wheel[0], wheel[1], wheel[2], wheel[3]);
    return n > 0 && writeLocked(buf, static_cast<size_t>(n));
}

bool EventLog::feedback(uint64_t t_us, const char* src, uint32_t seq,
                        uint8_t state, uint16_t faults, uint32_t age_ms,
                        const int16_t wheel[4]) {
    std::lock_guard<std::mutex> lk(mu_);
    if (!rateOk(last_fb_, t_us, min_fb_)) return false;
    char buf[224];
    const int n = std::snprintf(buf, sizeof buf,
        "F,%llu,%s,%u,%u,%u,%u,%d,%d,%d,%d\n",
        static_cast<unsigned long long>(t_us), src, seq, unsigned(state),
        unsigned(faults), age_ms, wheel[0], wheel[1], wheel[2], wheel[3]);
    return n > 0 && writeLocked(buf, static_cast<size_t>(n));
}

bool EventLog::truth(uint64_t t_us, const char* src, uint32_t seq,
                     float x, float y, float th) {
    std::lock_guard<std::mutex> lk(mu_);
    if (!rateOk(last_truth_, t_us, min_truth_)) return false;
    char buf[192];
    const int n = std::snprintf(buf, sizeof buf, "T,%llu,%s,%u,%.4f,%.4f,%.4f\n",
        static_cast<unsigned long long>(t_us), src, seq, x, y, th);
    return n > 0 && writeLocked(buf, static_cast<size_t>(n));
}

bool EventLog::waypoint(uint64_t t_us, const char* src, uint32_t seq,
                        float x, float y, float th, int motion,
                        bool reverse, bool rect_exempt) {
    std::lock_guard<std::mutex> lk(mu_);
    char buf[224];
    const int n = std::snprintf(buf, sizeof buf,
        "W,%llu,%s,%u,%.4f,%.4f,%.4f,%d,%d,%d\n",
        static_cast<unsigned long long>(t_us), src, seq, x, y, th, motion,
        reverse ? 1 : 0, rect_exempt ? 1 : 0);
    return n > 0 && writeLocked(buf, static_cast<size_t>(n));
}

bool EventLog::rect(uint64_t t_us, const char* src, uint32_t seq,
                    float x0, float y0, float x1, float y1, float margin, bool core) {
    std::lock_guard<std::mutex> lk(mu_);
    char buf[256];
    const int n = std::snprintf(buf, sizeof buf,
        "R,%llu,%s,%u,%.4f,%.4f,%.4f,%.4f,%.4f,%d\n",
        static_cast<unsigned long long>(t_us), src, seq, x0, y0, x1, y1, margin,
        core ? 1 : 0);
    return n > 0 && writeLocked(buf, static_cast<size_t>(n));
}

bool EventLog::obs(uint64_t t_us, const char* src, uint32_t seq,
                   bool found, float dx_mm, float dy_mm, float dist_mm) {
    std::lock_guard<std::mutex> lk(mu_);
    if (!rateOk(last_obs_, t_us, min_obs_)) return false;
    char buf[192];
    const int n = std::snprintf(buf, sizeof buf, "O,%llu,%s,%u,%d,%.2f,%.2f,%.2f\n",
        static_cast<unsigned long long>(t_us), src, seq, found ? 1 : 0,
        dx_mm, dy_mm, dist_mm);
    return n > 0 && writeLocked(buf, static_cast<size_t>(n));
}

} // namespace vision
