/* WSL 主机适配。直接链接 407/Core 的可移植 C 源文件。
 * 输入为虚拟时钟、字节流、计数器和寄存器，不打开串口或调试器。 */
#include "wire.h"
#include "axes.h"
#include "drive.h"
#include "wheel_bus.h"
#include "encoder.h"
#include "imu660ra.h"
#include <string.h>

typedef struct {
    Safety safety;
    WheelBus wheels;
    AxesTarget axes;
    WireParser parser;
    Encoder enc[2];
    Imu660Ra imu;
    uint8_t reg[128];
    uint32_t last_rx, sample_clock;
} Host;

static int reg_read(void *ctx, uint8_t address, uint8_t reg, uint8_t *dst, uint8_t n) {
    Host *h = ctx;
    if (address != 0x68 || reg+n > sizeof(h->reg)) return 0;
    memcpy(dst, h->reg+reg, n);
    return 1;
}

static int reg_write(void *ctx, uint8_t address, uint8_t reg, uint8_t val) {
    Host *h = ctx;
    if (address != 0x68 || reg >= sizeof(h->reg)) return 0;
    h->reg[reg] = val;
    return 1;
}

size_t gc_host_size(void) { return sizeof(Host); }

void gc_host_enable_bus(Host *h, uint8_t chassis_only, uint8_t drop_speed_ack,
                        uint8_t drop_disable_ack, uint8_t moving_at_verify) {
    h->wheels.active = 1;
    h->wheels.chassis_only = chassis_only;
    h->wheels.drop_speed_ack = drop_speed_ack;
    h->wheels.drop_disable_ack = drop_disable_ack;
    h->wheels.moving_at_verify = moving_at_verify;
}

uint32_t gc_host_wheels(Host *h, int16_t *out) {
    memcpy(out, h->wheels.applied, sizeof h->wheels.applied);
    return h->wheels.speed_writes;
}

/* 虚拟总线专用 1..4 轮、5 升降、6 伸缩。地址和正反向未作实车分配。
 * Python 驱动器从真实请求字节独立解码。没有访问 Board，也不等于 CAN 时序测试。 */
size_t gc_host_drive(uint8_t addr, int32_t value, uint16_t rpm, uint8_t out[18]) {
    PD42Request r;
    if (!addr || addr > 6u)
        return 0;
    int ok = addr <= 4u ? drive_wheel(&r, addr, value, 100)
                        : drive_linear(&r, addr, addr - 5u, value, 0, rpm, 100);
    if (!ok)
        return 0;
    memcpy(out, r.bytes, r.len);
    return r.len;
}

int gc_host_init(Host *h, uint32_t boot) {
    memset(h, 0, sizeof(*h));
    safety_init(&h->safety, boot);
    encoder_init(&h->enc[0], 0, 0xffffu);
    encoder_init(&h->enc[1], 0, 0xffffffffu);
    h->reg[0x75] = 0x70; /* MPU6500 on the assembled chassis */
    h->reg[0x3a] = 1;
    Imu660RaBus bus = {h, reg_read, reg_write};
    imu660ra_init(&h->imu, bus, 0);
    /* 驱动会探测多个地址。推进到首个有效样本，不依赖初始化步数。 */
    for (unsigned i=0; i<20 && !h->imu.valid; ++i)
        imu660ra_tick(&h->imu, h->imu.deadline_us);
    h->sample_clock = h->imu.deadline_us;
    return h->imu.valid && h->imu.whoami == 0x70 && h->imu.errors == 0;
}

static void status(Host *h, WireFrame *out, uint32_t now) {
    uint8_t caps = CAP_BENCH | CAP_IMU;
    if (!h->wheels.chassis_only)
        caps |= CAP_AXES;
    if (h->wheels.active && wheel_group_ready(&h->wheels.group, &h->safety))
        caps |= CAP_MOTION;
    safety_status(&h->safety, out, now, caps, h->parser.errors);
}

/* 0..39 STATUS，40..59 可选 DISPLAY，60..83 当前五轴命令号与目标。 */
int gc_host_poll(Host *h, uint32_t now, const uint8_t *data, size_t n, uint8_t out[84]) {
    WireFrame frame;
    int length = 40;
    wheel_bus_advance(&h->wheels, &h->safety, now);
    safety_tick(&h->safety, now);
    axes_sync(&h->axes, &h->safety);
    if (h->parser.used && now-h->last_rx >= 5000u) {
        h->parser.used = 0;
        ++h->parser.errors;
    }
    for (size_t i=0; i<n; ++i) {
        h->last_rx = now;
        if (!wire_feed(&h->parser, data[i], &frame)) continue;
        if (frame.type == MSG_DISPLAY && frame.len == 20u) {
            memcpy(out+40, frame.data, 20);
            length = 60;
        } else if (frame.type == MSG_AXES_TARGET && !h->wheels.chassis_only) {
            if (!axes_receive(&h->axes, &h->safety, &frame)) ++h->safety.rejected;
        } else {
            safety_receive(&h->safety, &frame, now, h->wheels.group.latched ? FAULT_CAN : 0);
            if (h->wheels.chassis_only)
                chassis_check(&h->safety, 1, 1);
            axes_sync(&h->axes, &h->safety);
        }
    }
    status(h, &frame, now);
    memcpy(out, frame.data, 40);
    wire_put32(out+60, h->axes.id);
    for (unsigned i=0; i<5; ++i)
        wire_put32(out+64+4*i, (uint32_t)h->axes.goal[i]);
    return length;
}

size_t gc_host_wheel_fault(Host *h, uint16_t seq, uint8_t *out) {
    WireFrame f;
    if (!wheel_fault_frame(&h->wheels.group, &f, h->safety.boot_id, 0))
        return 0;
    f.seq = seq;
    return wire_encode(out, &f);
}

size_t gc_host_status(Host *h, uint32_t now, uint16_t seq, uint8_t *out) {
    WireFrame f;
    status(h, &f, now);
    f.seq = seq;
    return wire_encode(out, &f);
}

static void reg_word(Host *h, unsigned addr, int16_t value) {
    h->reg[addr] = (uint8_t)((uint16_t)value >> 8);
    h->reg[addr+1] = (uint8_t)value;
}

/* 时间差仅注入采样标签。定时器/传感器寄存器由场地模型给出。 */
size_t gc_host_fast(Host *h, uint32_t now, uint16_t seq, uint16_t sample,
                    uint32_t a, uint32_t b, int16_t gyro_z, int32_t imu_offset, uint8_t *out) {
    WireFrame e = {MSG_ENC, 24, seq, {0}};
    wire_put32(e.data, now);
    encoder_update(&h->enc[0], a);
    encoder_update(&h->enc[1], b);
    for (unsigned i=0; i<2; ++i)
        wire_put32(e.data+4+4*i, (uint32_t)h->enc[i].total);
    wire_put16(e.data+20, sample);
    size_t n = wire_encode(out, &e);

    reg_word(h, 0x3f, 8192);
    reg_word(h, 0x41, -3920);
    reg_word(h, 0x47, gyro_z);
    if (!imu660ra_tick(&h->imu, h->sample_clock)) return 0;
    h->sample_clock += 5000u;
    WireFrame m = {MSG_IMU, 20, (uint16_t)(seq+1), {0}};
    wire_put32(m.data, now + (uint32_t)imu_offset);
    for (unsigned i=0; i<3; ++i) {
        wire_put16(m.data+4+2*i, (uint16_t)h->imu.accel[i]);
        wire_put16(m.data+10+2*i, (uint16_t)h->imu.gyro[i]);
    }
    wire_put16(m.data+16, (uint16_t)h->imu.temperature);
    wire_put16(m.data+18, sample);
    return n + wire_encode(out+n, &m);
}

size_t gc_host_axes(Host *h, uint32_t now, uint16_t seq, const uint8_t *sample, uint8_t *out) {
    WireFrame f = {0, 0, seq, {0}};
    AxesSample a = {{0}, sample[20], sample[21], sample[22], sample[23], sample[24], sample[25]};
    for (unsigned i=0; i<5; ++i) a.position[i] = (int32_t)wire_u32(sample+4*i);
    if (!axes_state(&f, &h->axes, &h->safety, now, &a)) return 0;
    return wire_encode(out, &f);
}
