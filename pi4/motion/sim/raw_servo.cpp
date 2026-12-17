// 离线双向桥。只处理内存中的 v2 报文，没有串口、网络或真实执行器入口。
#include <motion/drive_v2.h>
#include <motion/odom_v2.h>
#include <motion/protocol.h>
#include <motion/servo_drive.h>
#include <new>

using motion::odom_v2::Odom;

extern "C" Odom* gc_servo_create(double forward_arm_mm, double right_arm_mm) {
    auto* o = new (std::nothrow) Odom;
    if (o) {
        o->forward_arm_m = forward_arm_mm / 1000.;
        o->right_arm_m = right_arm_mm / 1000.;
    }
    return o;
}

extern "C" void gc_servo_free(Odom* o) { delete o; }

// 同一仿真时钟的两帧。输出以启动时车中心为原点，右、前、逆时针 mm/mm/rad。
extern "C" bool gc_servo_pair(Odom* o, const uint8_t* enc, const uint8_t* imu, double* pose) {
    motion::FrameParser parser;
    motion::EncoderMsg e{};
    motion::ImuMsg m{};
    if (parser.feed(enc, motion::ENCODER_PAYLOAD_LEN + 8) != 1 ||
        parser.lastType != motion::TYPE_ENCODER ||
        !motion::unpackEncoder(parser.lastPayload, parser.lastLen, e) ||
        parser.feed(imu, motion::IMU_PAYLOAD_LEN + 8) != 1 ||
        parser.lastType != motion::TYPE_IMU || parser.lastLen != motion::IMU_PAYLOAD_LEN)
        return false;
    motion::unpackImu(parser.lastPayload, m);
    if (!o->update(e, m)) return false;
    pose[0] = (1.2 - o->x) * 1000.;
    pose[1] = (o->y - 1.2) * 1000.;
    pose[2] = 1.5707963267948966 - o->theta;
    return true;
}

extern "C" bool gc_servo_wheels(const char* line, double mm_per_px, int16_t* out) {
    motion::GraspObs err{};
    if (!motion::parseGraspLine(line, err) || !std::isfinite(mm_per_px) || mm_per_px <= 0.)
        return false;
    // 仅适用固定近点俯视。du,dv 是目标减实测，图像右/下，
    // servoDrive 输入转换到前/左，wheelCmd 接收前/右。
    std::swap(err.du_px, err.dv_px);
    motion::ServoDriveConfig cfg;
    cfg.mm_per_px = mm_per_px;
    auto drive = motion::servoDrive(err, cfg);
    const float norm = std::hypot(drive.vx, drive.vy);
    const float scale = cfg.v_max_mps / std::max(norm, cfg.v_max_mps);
    auto cmd = motion::wheelCmd({drive.vx * scale, -drive.vy * scale, 0.f});
    std::copy_n(cmd.wheel, 4, out);
    return drive.active;
}
