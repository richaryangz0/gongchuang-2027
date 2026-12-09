// Audit regressions: stream bounds, typed frame length, retained pose and empty mission.
#include <motion/protocol.h>
#include <motion/messages.h>
#include <motion/serial_node.h>
#include <motion/planner_node.h>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <pty.h>
#include <unistd.h>
#include <vector>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); ++fails; } } while (0)

static void streamBounds() {
    motion::FrameParser parser;
    uint8_t frame[motion::FRAME_MAX];
    uint8_t payload[motion::CMD_PAYLOAD_LEN] = {};
    const auto n = motion::buildFrame(motion::TYPE_CMD, 123, payload, sizeof(payload), frame);
    std::vector<uint8_t> input(2048, 0x31);
    input.insert(input.end(), frame, frame + n);
    CHECK(parser.feed(input.data(), input.size()) == 1);
    CHECK(parser.lastSeq == 123);
    CHECK(parser.lastLen == sizeof(payload));
}

static void typedLength() {
    int master = -1, slave = -1;
    char name[128] = {};
    CHECK(::openpty(&master, &slave, name, nullptr, nullptr) == 0);
    if (master < 0) return;
    struct Serial : motion::SerialNode {
        using SerialNode::SerialNode;
        void once() { step(); }
    };
    motion::Mailbox<motion::CmdMsg> cmd;
    motion::Mailbox<motion::SensorMsg> sensor;
    Serial serial(cmd, sensor, name);
    serial.once();
    uint8_t frame[motion::FRAME_MAX];
    const uint8_t short_payload[] = {1, 2};
    auto n = motion::buildFrame(motion::TYPE_SENSOR, 1, short_payload, sizeof(short_payload), frame);
    CHECK(::write(master, frame, n) == static_cast<ssize_t>(n));
    serial.once();
    uint32_t seq = 0;
    motion::SensorMsg out{};
    CHECK(!sensor.consume(out, seq, std::chrono::milliseconds(0)));
    motion::SensorMsg valid{};
    valid.ts_us = 5000;
    valid.wheel[0] = 321;
    uint8_t payload[motion::SENSOR_PAYLOAD_LEN];
    motion::packSensor(valid, payload);
    n = motion::buildFrame(motion::TYPE_SENSOR, 2, payload, sizeof(payload), frame);
    CHECK(::write(master, frame, n) == static_cast<ssize_t>(n));
    serial.once();
    CHECK(sensor.consume(out, seq, std::chrono::milliseconds(0)));
    CHECK(out.ts_us == 5000 && out.wheel[0] == 321);
    ::close(slave);
    ::close(master);
}

static void poseRetention() {
    struct Planner : motion::PlannerNode {
        using PlannerNode::PlannerNode;
        void once() { step(); }
    };
    motion::Mailbox<motion::PoseMsg> pose;
    motion::Mailbox<motion::CmdMsg> cmd;
    motion::MapData map;
    motion::Waypoint wp{};
    wp.x = 1.2f; wp.y = 1.0f; wp.theta = 0;
    wp.motion = motion::Motion::TRANSLATE;
    map.waypoints.push_back(wp);
    Planner planner(pose, cmd, map, motion::PlannerLimits{});
    motion::PoseMsg p{};
    p.x = p.y = 1.0f;
    p.t = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    pose.publish(p);
    planner.once();  // Transition to TRANSLATE.
    planner.once();  // No newer sample, but previous pose remains fresh.
    motion::CmdMsg out{};
    uint32_t seq = 0;
    CHECK(cmd.consume(out, seq, std::chrono::milliseconds(0)));
    CHECK(out.mode == 1);
    CHECK(out.wheel[0] > 0);
    CHECK(out.wheel[0] == out.wheel[1] && out.wheel[1] == out.wheel[2] && out.wheel[2] == out.wheel[3]);
    Planner empty(pose, cmd, motion::MapData{}, motion::PlannerLimits{});
    CHECK(empty.done());
}

int main(int argc, char** argv) {
    if (argc == 1 || std::strcmp(argv[1], "stream") == 0) streamBounds();
    if (argc == 1 || std::strcmp(argv[1], "serial") == 0) typedLength();
    if (argc == 1 || std::strcmp(argv[1], "planner") == 0) poseRetention();
    std::printf("audit regressions: %d failure(s)\n", fails);
    return fails ? 1 : 0;
}
