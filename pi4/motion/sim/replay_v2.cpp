// 只从 stdin 取录制的 407 上行字节。无指令发送、设备名或 PTY。
#include "odom_options.h"
#include <motion/protocol.h>
#include <motion/chassis_samples.h>
#include <algorithm>
#include <cstdio>
#include <cstdlib>

int main(int argc, char** argv) {
    motion::odom_v2::Odom odom;
    sim_v2::FieldCalibration field;
    motion::ZeroTarget targets;
    bool zero_target = false;
    if (!field.read(argc, argv, odom)) return 2;
    if (!sim_v2::readPodArms(argc, argv, odom)) return 2;
    const bool linear_only = argc > 5 && std::strcmp(argv[argc-1], "--linear-only") == 0;
    if (linear_only) --argc;
    const bool trace = argc == 6 && std::strcmp(argv[5], "--trajectory") == 0;
    if (!trace && argc != 5) return 2;
    odom.x = std::atof(argv[1]);
    odom.y = std::atof(argv[2]);
    odom.theta = std::atof(argv[3]);
    char* end = nullptr;
    const auto tolerance = std::strtoul(argv[4], &end, 10);
    if (end == argv[4] || *end || tolerance >= 2500) return 2;
    odom.tolerance_us = uint32_t(tolerance);

    motion::FrameParser parser;
    motion::EncoderMsg enc{};
    motion::ImuMsg imu{};
    bool have_enc = false, have_imu = false;
    unsigned encoders = 0, imus = 0, bad = 0;
    unsigned axes_frames = 0, axes_groups = 0, axes_reached = 0, axes_faults = 0;
    uint32_t token = 0, group = 0;
    bool settled = false;
    std::printf(trace ? "{\"trajectory\":[" : "{");
    for (int ch; (ch = std::getchar()) != EOF;) {
        const uint8_t b = uint8_t(ch);
        if (!parser.feed(&b, 1)) continue;
        if (parser.lastType == motion::TYPE_STATUS && field.refine) {
            if (parser.lastLen != motion::STATUS_PAYLOAD_LEN) { ++bad; continue; }
            motion::StatusMsg s{};
            motion::unpackStatus(parser.lastPayload, s);
            targets.status(s);
            continue;
        } else if (parser.lastType == motion::TYPE_ENCODER) {
            have_enc = motion::unpackEncoder(parser.lastPayload, parser.lastLen, enc);
            if (!have_enc) { ++bad; continue; }
            ++encoders;
            zero_target = targets.encoder(enc.ts_us);
        } else if (parser.lastType == motion::TYPE_IMU) {
            if (parser.lastLen != motion::IMU_PAYLOAD_LEN) { ++bad; continue; }
            motion::unpackImu(parser.lastPayload, imu);
            have_imu = true;
            ++imus;
        } else if (parser.lastType == motion::TYPE_AXES_STATE) {
            motion::AxesState a{};
            if (!motion::unpackAxesState(parser.lastPayload, parser.lastLen, a)) {
                ++bad;
                continue;
            }
            ++axes_frames;
            if (token != a.token || group != a.id) {
                ++axes_groups;
                token = a.token;
                group = a.id;
                settled = false;
            }
            if (!a.healthy(linear_only)) ++axes_faults;
            else if (a.reached == a.valid && !settled) {
                ++axes_reached;
                settled = true;
            }
            continue;
        } else continue;
        if (!have_enc || !have_imu) continue;
        // 离线可设置小于半个 200 Hz 周期的容差。按采样时间配对，单帧最多用一次。
        const uint32_t diff = enc.ts_us-imu.ts_us;
        const uint32_t skew = motion::odom_v2::skewUs(enc.ts_us, imu.ts_us);
        if (skew > tolerance) {
            if (diff <= 0x7fffffff) have_imu = false;
            else have_enc = false;
            continue;
        }
        if (!field.sample(odom, enc, imu, zero_target)) {
            ++bad;
        } else if (trace && field.ready) {
            std::printf("%s[%u,%.9f,%.9f,%.9f]", odom.pairs == 1 ? "" : ",",
                        enc.ts_us, odom.x, odom.y, odom.theta);
        }
        have_enc = have_imu = false;
    }
    if (trace) std::printf("],");
    if (field.refine) std::printf("\"still_samples\":%u,\"bias_dps\":%.8f,",
                                  field.bias.accepted, odom.gyro_bias_dps);
    if (axes_frames)
        std::printf("\"axes\":{\"frames\":%u,\"groups\":%u,\"reached\":%u,\"faults\":%u},",
                    axes_frames, axes_groups, axes_reached, axes_faults);
    std::printf("\"encoder\":%u,\"imu\":%u,\"pairs\":%u,\"max_skew_us\":%u,"
                "\"bad\":%u,\"crc_errors\":%u,\"center\":[%.9f,%.9f,%.9f]}\n",
                encoders, imus, odom.pairs, odom.max_skew_us, bad, parser.crcErrors(),
                odom.x, odom.y, odom.theta);
    return std::ferror(stdin) ? 1 : 0;
}
