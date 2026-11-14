// test_evlog.cpp —— 关键事件日志格式/写入/读取（docs/关键事件日志格式.md）
#include <vision/evlog.h>

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace vision;

static int g_fail = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); ++g_fail; } } while (0)

static void test_parse_line() {
    EvRecord r;
    CHECK(evlogParseLine("E,12345,pi:link,0,SESSION_READY,token=42", r));
    CHECK(r.kind == 'E' && r.t_us == 12345 && r.src == "pi:link" && r.seq == 0);
    CHECK(r.rest == "SESSION_READY,token=42");

    CHECK(evlogParseLine("P,2500000,pi:fusion,120,1.2340,2.3450,1.5708,0.1,0.0,0.0", r));
    CHECK(r.kind == 'P' && r.t_us == 2500000 && r.seq == 120);
    CHECK(r.rest == "1.2340,2.3450,1.5708,0.1,0.0,0.0");

    CHECK(!evlogParseLine("# EVLOG v1 src=pi", r));       // 注释
    CHECK(!evlogParseLine("", r));
    CHECK(!evlogParseLine("X,1,a,0,b", r));               // 未知 kind
    CHECK(!evlogParseLine("P,abc,a,0,1,2,3", r));         // 时间戳不是数字
}

static void test_params() {
    std::vector<std::pair<std::string, std::string>> kv;
    evlogParseParams("wp=3;err_m=0.0041;token=42", kv);
    CHECK(kv.size() == 3);
    CHECK(evlogParam("wp=3;err_m=0.0041", "err_m") == "0.0041");
    CHECK(evlogParam("wp=3", "missing").empty());
    CHECK(evlogParam("", "x").empty());
}

static void test_write_read() {
    const char* path = "/tmp/evlog_test.evlog";
    {
        EventLog log;
        CHECK(log.open(path, "test"));
        CHECK(log.enabled());
        log.event(1000, "pi:main", "SYS_BOOT", "ver=1");
        CHECK(log.pose(2000, "pi:fusion", 1, 1.25f, 2.5f, 1.5708f, 0.1f, 0.0f, 0.0f));
        int16_t wheel[4] = {-120, 120, -120, 120};
        CHECK(log.cmd(3000, "pi:planner", 2, 1, wheel));
        CHECK(log.truth(4000, "sim:truth", 3, 1.0f, 2.0f, 0.5f));
        CHECK(log.waypoint(5000, "pi:main", 4, 1.2f, 2.2f, 1.5708f, 2, false, true));
        CHECK(log.rect(6000, "pi:main", 5, 0.9f, 2.27f, 1.5f, 2.4f, 0.0f, false));
        CHECK(log.obs(7000, "pi:vision", 6, true, 1.5f, -2.0f, 300.0f));
        log.flush();
    }

    std::vector<EvRecord> recs;
    size_t bad = 0;
    std::string err;
    CHECK(evlogLoad(path, recs, &bad, &err));
    CHECK(bad == 0);
    CHECK(recs.size() == 7);   // 头注释不计
    CHECK(recs[0].kind == 'E' && recs[0].rest == "SYS_BOOT,ver=1");
    CHECK(recs[1].kind == 'P' && recs[1].t_us == 2000);
    CHECK(recs[2].kind == 'C' && recs[2].rest == "1,-120,120,-120,120");
    CHECK(recs[3].kind == 'T');
    CHECK(recs[4].kind == 'W' && recs[4].rest == "1.2000,2.2000,1.5708,2,0,1");
    CHECK(recs[5].kind == 'R');
    CHECK(recs[6].kind == 'O' && recs[6].rest == "1,1.50,-2.00,300.00");
    std::remove(path);
}

static void test_rate_limit() {
    const char* path = "/tmp/evlog_rate.evlog";
    {
        EventLog log;
        CHECK(log.open(path, "rate"));
        log.setMinIntervalUs(100000, 100000, 200000, 500000, 100000);
        CHECK(log.pose(1000000, "pi:fusion", 1, 0, 0, 0, 0, 0, 0));   // 首条
        CHECK(!log.pose(1050000, "pi:fusion", 2, 0, 0, 0, 0, 0, 0));  // 50ms：丢弃
        CHECK(log.pose(1100000, "pi:fusion", 3, 0, 0, 0, 0, 0, 0));   // 100ms：收
        int16_t wheel[4] = {0, 0, 0, 0};
        CHECK(log.cmd(1000000, "pi:planner", 4, 0, wheel));
        CHECK(!log.cmd(1000500, "pi:planner", 5, 0, wheel));
        log.flush();
    }
    std::vector<EvRecord> recs;
    CHECK(evlogLoad(path, recs));
    int poses = 0, cmds = 0;
    for (const auto& r : recs) {
        if (r.kind == 'P') ++poses;
        if (r.kind == 'C') ++cmds;
    }
    CHECK(poses == 2);
    CHECK(cmds == 1);
    std::remove(path);
}

int main() {
    test_parse_line();
    test_params();
    test_write_read();
    test_rate_limit();
    if (g_fail == 0) std::printf("evlog tests: ALL PASS\n");
    else std::printf("evlog tests: %d FAILED\n", g_fail);
    return g_fail ? 1 : 0;
}
