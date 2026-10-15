#include <vision/protocol.h>
#include <vision/messages.h>
#include <cstring>

namespace vision {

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

} // namespace vision
