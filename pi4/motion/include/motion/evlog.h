#pragma once
// evlog.h —— 关键事件日志 v1（Pi/407 共用的纯文本证据链）
// 权威格式定义：docs/关键事件日志格式.md
//
// 一行一条，逗号分隔，字段内无空格/逗号，可直接 grep 与 read_csv：
//   E,t_us,src,seq,code,k=v;k=v
//   P,t_us,src,seq,x,y,th,vx,vy,w
//   C,t_us,src,seq,mode,w0,w1,w2,w3
//   F,t_us,src,seq,state,faults,age_ms,w0,w1,w2,w3
//   T,t_us,src,seq,x,y,th
//   W,t_us,src,seq,x,y,th,motion,reverse,rect_exempt
//   R,t_us,src,seq,x0,y0,x1,y1,margin,core
//   O,t_us,src,seq,found,dx_mm,dy_mm,dist_mm
//
// 写入端默认限频（P/C/O 10Hz、F 5Hz、T 2Hz），快写会被丢弃，不会刷屏。
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace motion {

struct EvRecord {
    char        kind = 0;   // E/P/C/F/T/W/R/O
    uint64_t    t_us = 0;
    std::string src;        // pi:planner / pi:fusion / pi:link / f407:safety / sim:truth
    uint32_t    seq = 0;
    std::string rest;       // 第 4 个逗号之后的原始内容
};

uint64_t evlogNowUs();      // 本进程单调时钟（us）

bool evlogParseLine(const std::string& line, EvRecord& out);
bool evlogLoad(const std::string& path, std::vector<EvRecord>& out,
               size_t* bad_lines = nullptr, std::string* err = nullptr);

// E 行参数 "k=v;k=v"；值保持字符串，数值由调用方转换
void evlogParseParams(const std::string& s,
                      std::vector<std::pair<std::string, std::string>>& kv);
std::string evlogParam(const std::string& params, const char* key);   // 缺失返回 ""

class EventLog {
public:
    EventLog() = default;
    ~EventLog() { close(); }
    EventLog(const EventLog&) = delete;
    EventLog& operator=(const EventLog&) = delete;

    bool open(const std::string& path, const std::string& run_id = "");
    void close();
    bool enabled() const { return f_ != nullptr; }
    void flush();
    uint32_t lines() const { return lines_; }

    // 0 = 不限频；默认 P/C/O=100ms、F=200ms、T=500ms
    void setMinIntervalUs(uint64_t pose, uint64_t cmd, uint64_t fb,
                          uint64_t truth, uint64_t obs);

    void event(uint64_t t_us, const char* src, const char* code,
               const std::string& params = "");

    bool pose(uint64_t t_us, const char* src, uint32_t seq,
              float x, float y, float th, float vx, float vy, float w);
    bool cmd(uint64_t t_us, const char* src, uint32_t seq,
             uint8_t mode, const int16_t wheel[4]);
    bool feedback(uint64_t t_us, const char* src, uint32_t seq,
                  uint8_t state, uint16_t faults, uint32_t age_ms,
                  const int16_t wheel[4]);
    bool truth(uint64_t t_us, const char* src, uint32_t seq,
               float x, float y, float th);
    bool waypoint(uint64_t t_us, const char* src, uint32_t seq,
                  float x, float y, float th, int motion,
                  bool reverse, bool rect_exempt);
    bool rect(uint64_t t_us, const char* src, uint32_t seq,
              float x0, float y0, float x1, float y1, float margin, bool core);
    bool obs(uint64_t t_us, const char* src, uint32_t seq,
             bool found, float dx_mm, float dy_mm, float dist_mm);

private:
    bool writeLocked(const char* buf, size_t len);   // 已持 mu_
    bool rateOk(uint64_t& last, uint64_t t_us, uint64_t min_us);

    std::FILE* f_ = nullptr;
    std::mutex mu_;
    uint32_t   lines_ = 0;
    uint64_t   last_pose_ = 0, last_cmd_ = 0, last_fb_ = 0;
    uint64_t   last_truth_ = 0, last_obs_ = 0;
    uint64_t   min_pose_ = 100000, min_cmd_ = 100000, min_fb_ = 200000;
    uint64_t   min_truth_ = 500000, min_obs_ = 100000;
};

} // namespace motion
