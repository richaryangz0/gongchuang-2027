#include <motion/protocol.h>
#include <motion/messages.h>
#include <cstring>

namespace motion {

uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;                       // CRC-16/CCITT-FALSE
    for (size_t i = 0; i < len; ++i) {
        crc ^= uint16_t(data[i]) << 8;
        for (int b = 0; b < 8; ++b)
            crc = (crc & 0x8000) ? uint16_t((crc << 1) ^ 0x1021) : uint16_t(crc << 1);
    }
    return crc;
}

size_t buildFrame(uint8_t type, uint16_t seq,
                  const uint8_t* payload, size_t payload_len,
                  uint8_t* out) {
    if (payload_len > PAYLOAD_MAX) return 0;
    out[0] = FRAME_HEAD0;
    out[1] = FRAME_HEAD1;
    out[2] = type;
    out[3] = uint8_t(payload_len);
    putU16(&out[4], seq);
    if (payload_len) std::memcpy(&out[6], payload, payload_len);
    const uint16_t crc = crc16_ccitt(&out[2], 4 + payload_len);   // TYPE..PAYLOAD
    putU16(&out[6 + payload_len], crc);
    return 6 + payload_len + 2;
}

void FrameParser::consume(size_t k) {
    if (k == 0) return;
    if (k >= n_) { n_ = 0; return; }
    std::memmove(buf_, buf_ + k, n_ - k);
    n_ -= k;
}

int FrameParser::feed(const uint8_t* data, size_t len) {
    // Bounded chunks: a single caller buffer may be larger than our storage.
    // Extract each chunk before appending more, retaining split-frame prefixes.
    int frames = 0;
    while (len > 0) {
        if (n_ == sizeof(buf_)) consume(1);
        const size_t available = sizeof(buf_) - n_;
        const size_t count = len < available ? len : available;
        std::memcpy(buf_ + n_, data, count);
        n_ += count;
        data += count;
        len -= count;
        frames += extract();
    }
    return frames;
}

int FrameParser::extract() {
    int frames = 0;
    size_t pos = 0;
    while (true) {
        // 找帧头：最多扫到倒数第二字节（保留末尾单个 0xAA 候选，不丢）
        while (pos + 1 < n_ && !(buf_[pos] == FRAME_HEAD0 && buf_[pos + 1] == FRAME_HEAD1)) ++pos;
        if (pos > 0) { consume(pos); pos = 0; }   // 丢弃帧头前的垃圾
        if (n_ < 6) return frames;                // 固定头不完整，等更多

        const uint8_t plen = buf_[3];
        if (plen > PAYLOAD_MAX) {                 // 假帧头，丢一个字节重同步
            consume(1);
            continue;
        }
        const size_t total = 6 + size_t(plen) + 2;
        if (n_ < total) return frames;            // 帧不完整，等更多

        const uint16_t crc_calc   = crc16_ccitt(&buf_[2], 4 + plen);
        const uint16_t crc_stored = getU16(&buf_[6 + plen]);
        if (crc_calc != crc_stored) {             // 坏帧：丢一个字节重同步
            ++crc_errors_;
            consume(1);
            continue;
        }
        lastType = buf_[2];
        lastSeq  = getU16(&buf_[4]);
        std::memcpy(lastPayload, &buf_[6], plen);
        lastLen  = plen;
        consume(total);
        ++frames;
    }
}

// ---- CMD 载荷 ----
size_t packCmd(const CmdMsg& m, uint8_t out[CMD_PAYLOAD_LEN]) {
    out[0] = m.mode;
    out[1] = m.flags;
    for (int i = 0; i < 4; ++i) putI16(&out[2 + 2 * i], m.wheel[i]);
    for (int i = 0; i < 3; ++i) putU16(&out[10 + 2 * i], m.servo[i]);
    return CMD_PAYLOAD_LEN;
}

void unpackCmd(const uint8_t* p, CmdMsg& m) {
    m.mode  = p[0];
    m.flags = p[1];
    for (int i = 0; i < 4; ++i) m.wheel[i] = getI16(&p[2 + 2 * i]);
    for (int i = 0; i < 3; ++i) m.servo[i] = getU16(&p[10 + 2 * i]);
}

// ---- SENSOR 载荷 ----
size_t packSensor(const SensorMsg& s, uint8_t out[SENSOR_PAYLOAD_LEN]) {
    putU32(&out[0], s.ts_us);
    for (int i = 0; i < 3; ++i) putI16(&out[4  + 2 * i], s.gyro[i]);
    for (int i = 0; i < 3; ++i) putI16(&out[10 + 2 * i], s.accel[i]);
    for (int i = 0; i < 3; ++i) putI16(&out[16 + 2 * i], s.mag[i]);
    for (int i = 0; i < 4; ++i) putI16(&out[22 + 2 * i], s.wheel[i]);
    putI16(&out[30], s.temp);
    return SENSOR_PAYLOAD_LEN;
}

void unpackSensor(const uint8_t* p, SensorMsg& s) {
    s.ts_us = getU32(&p[0]);
    for (int i = 0; i < 3; ++i) s.gyro[i]  = getI16(&p[4  + 2 * i]);
    for (int i = 0; i < 3; ++i) s.accel[i] = getI16(&p[10 + 2 * i]);
    for (int i = 0; i < 3; ++i) s.mag[i]   = getI16(&p[16 + 2 * i]);
    for (int i = 0; i < 4; ++i) s.wheel[i] = getI16(&p[22 + 2 * i]);
    s.temp = getI16(&p[30]);
}

// ---- v2 CONTROL (0x10) ----
size_t packControl(const ControlMsg& c, uint8_t out[CONTROL_PAYLOAD_LEN]) {
    out[0] = c.op;
    out[1] = c.version;
    putU16(&out[2], c.reserved);
    putU32(&out[4], c.token);
    return CONTROL_PAYLOAD_LEN;
}

void unpackControl(const uint8_t* p, ControlMsg& c) {
    c.op       = p[0];
    c.version  = p[1];
    c.reserved = getU16(&p[2]);
    c.token    = getU32(&p[4]);
}

// ---- v2 SESSION_CMD (0x12)：token + CMD16 ----
size_t packSessionCmd(const SessionCmd& c, uint8_t out[SESSION_CMD_PAYLOAD_LEN]) {
    putU32(&out[0], c.token);
    out[4] = c.mode;
    out[5] = c.flags;
    for (int i = 0; i < 4; ++i) putI16(&out[6 + 2 * i], c.wheel[i]);
    for (int i = 0; i < 3; ++i) putU16(&out[14 + 2 * i], c.servo[i]);
    return SESSION_CMD_PAYLOAD_LEN;
}

void unpackSessionCmd(const uint8_t* p, SessionCmd& c) {
    c.token = getU32(&p[0]);
    c.mode  = p[4];
    c.flags = p[5];
    for (int i = 0; i < 4; ++i) c.wheel[i] = getI16(&p[6 + 2 * i]);
    for (int i = 0; i < 3; ++i) c.servo[i] = getU16(&p[14 + 2 * i]);
}

// ---- v2 STATUS (0x11) ----
size_t packStatus(const StatusMsg& s, uint8_t out[STATUS_PAYLOAD_LEN]) {
    out[0] = s.version;
    out[1] = s.state;
    putU16(&out[2], s.faults);
    putU32(&out[4], s.token);
    putU32(&out[8], s.boot_id);
    putU32(&out[12], s.age_us);
    putU16(&out[16], s.last_seq);
    out[18] = s.capabilities;
    out[19] = s.reserved;
    putU32(&out[20], s.rejected);
    putU32(&out[24], s.rx_errors);
    putU32(&out[28], s.stop_epoch);
    for (int i = 0; i < 4; ++i) putI16(&out[32 + 2 * i], s.wheel[i]);
    return STATUS_PAYLOAD_LEN;
}

void unpackStatus(const uint8_t* p, StatusMsg& s) {
    s.version      = p[0];
    s.state        = p[1];
    s.faults       = getU16(&p[2]);
    s.token        = getU32(&p[4]);
    s.boot_id      = getU32(&p[8]);
    s.age_us       = getU32(&p[12]);
    s.last_seq     = getU16(&p[16]);
    s.capabilities = p[18];
    s.reserved     = p[19];
    s.rejected     = getU32(&p[20]);
    s.rx_errors    = getU32(&p[24]);
    s.stop_epoch   = getU32(&p[28]);
    for (int i = 0; i < 4; ++i) s.wheel[i] = getI16(&p[32 + 2 * i]);
}

// ---- v2 IMU (0x13)：accel 在 gyro 之前 ----
size_t packImu(const ImuMsg& m, uint8_t out[IMU_PAYLOAD_LEN]) {
    putU32(&out[0], m.ts_us);
    for (int i = 0; i < 3; ++i) putI16(&out[4 + 2 * i], m.accel[i]);
    for (int i = 0; i < 3; ++i) putI16(&out[10 + 2 * i], m.gyro[i]);
    putI16(&out[16], m.temp);
    putU16(&out[18], m.sample_seq);
    return IMU_PAYLOAD_LEN;
}

void unpackImu(const uint8_t* p, ImuMsg& m) {
    m.ts_us = getU32(&p[0]);
    for (int i = 0; i < 3; ++i) m.accel[i] = getI16(&p[4 + 2 * i]);
    for (int i = 0; i < 3; ++i) m.gyro[i]  = getI16(&p[10 + 2 * i]);
    m.temp       = getI16(&p[16]);
    m.sample_seq = getU16(&p[18]);
}

bool unpackEncoder(const uint8_t* p, size_t len, EncoderMsg& m) {
    if (len != ENCODER_PAYLOAD_LEN || getU16(p + 22) != 0) return false;
    m.ts_us = getU32(p);
    for (int i = 0; i < 2; ++i) {
        const uint32_t raw = getU32(p + 4 + 4 * i);
        m.tot[i] = raw <= INT32_MAX ? int32_t(raw) : -1 - int32_t(~raw);
        m.z[i] = getU32(p + 12 + 4 * i);
    }
    m.enc_seq = getU16(p + 20);
    return true;
}

size_t packDisplay(const DisplayMsg& d, uint8_t out[DISPLAY_PAYLOAD_LEN]) {
    for (int i = 0; i < 16; ++i) out[i] = uint8_t(d.task_code[i]);
    putU16(&out[16], d.picked);
    putU16(&out[18], d.placed);
    return DISPLAY_PAYLOAD_LEN;
}

void unpackDisplay(const uint8_t* p, DisplayMsg& d) {
    for (int i = 0; i < 16; ++i) d.task_code[i] = char(p[i]);
    d.picked = getU16(&p[16]);
    d.placed = getU16(&p[18]);
}

void packAxesTarget(const AxesTarget& t, uint8_t out[AXES_TARGET_LEN]) {
    putU32(out, t.token);
    putU32(out+4, t.id);
    for (int i=0; i<5; ++i) putU32(out+8+4*i, uint32_t(t.goal[i]));
}

bool unpackAxesState(const uint8_t* p, size_t len, AxesState& state) {
    if (len != AXES_STATE_LEN) return false;
    for (int i=32; i<38; ++i) if (p[i] & 0xe0) return false;
    state.token = getU32(p);
    state.id = getU32(p+4);
    state.ts_us = getU32(p+8);
    for (int i=0; i<5; ++i) state.position[i] = int32_t(getU32(p+12+4*i));
    state.valid = p[32];
    state.homed = p[33];
    state.reached = p[34];
    state.lower = p[35];
    state.upper = p[36];
    state.fault = p[37];
    return state.token && state.id && !(state.lower & state.upper);
}

} // namespace motion
