/* 独立 CAN6、CAN6Speed 和 BenchAll 共用的只读 CAN 事务。 */
#include "board.h"
#if BOARD_USB_TEST == 6 || BOARD_USB_TEST == 8 || BOARD_USB_TEST == 9
#include "can_probe.h"
#include "diag_text.h"
#include <string.h>
extern void vcp_tx_str(const char *s);

static void probe_line(const char *line) {
    vcp_tx_str(line);
#if BOARD_UART_LOG
    board_log_write(line);
#endif
}

static void can_error_snapshot(void) {
    const uint32_t esr = board_can_esr();
    const uint32_t tsr = board_can_tsr();
    char line[32], *p = append(line, "CAN6 ERR ");
    p = hex_write(p, esr, 8);
    *p++ = ' ';
    p = hex_write(p, tsr, 8);
    p = append(p, "\r\n");
    *p = 0;
    probe_line(line);
}

static void can_report(CanProbe *probe, uint32_t now, const char *status, uint32_t id,
                       int extended, int32_t value, const uint8_t *data) {
    char line[48 + 2 * PDXX_DRIVE_REPLY], *p = append(line, "CAN6 ");
    unsigned k;
    probe->active = 0;
    probe->last_finished = now;
    probe->status = status;
    probe->value = value;
    if (probe->quiet)
        return;
    *p++ = probe->format;
    *p++ = ' ';
    p = hex_write(p, probe->address, 2);
    *p++ = ' ';
    p = append(p, status);
    if (data) {
        *p++ = ' ';
        *p++ = extended ? 'E' : 'S';
        *p++ = ' ';
        p = hex_write(p, id, 8);
        *p++ = ' ';
        p = put_i32(p, value);
        *p++ = ' ';
        for (k = 0; k < probe->reply_length; ++k)
            p = hex_write(p, data[k], 2);
    }
    p = append(p, "\r\n");
    *p = 0;
    probe_line(line);
}

/* 32h 手册示例比字段表短。保留现场未知长度，绝不把截断数据解作工作模式。 */
static void mode_fragment(const CanProbe *probe) {
    if (probe->strict && !probe->quiet && probe->request.bytes[2] == 0x32u && probe->reply_length) {
        char line[32 + 2 * PDXX_DRIVE_REPLY], *p = append(line, "CAN6 PARTIAL ");
        unsigned i;
        for (i = 0; i < probe->reply_length; ++i)
            p = hex_write(p, probe->reply[i], 2);
        *append(p, "\r\n") = 0;
        probe_line(line);
    }
}

static int can_reply(CanProbe *probe, uint32_t id, int extended, const uint8_t *data, uint8_t len,
                     int32_t *value) {
    /* 独立 CAN6 用于发现回包 ID。装车联测只接受实测的 ID 1 和对应帧型。 */
    if (probe->strict && (id != 1u || extended != (probe->format == 'E') ||
                          (probe->request.bytes[2] == 0x29u && len != 8u)))
        return 0;
    if (!len || len > 8u)
        return 0;
    if (!probe->reply_length && len >= 3u && data[0] == 0xc5 && data[1] == probe->address &&
        data[2] == probe->request.bytes[2]) {
        probe->reply_length = 0;
        probe->reply_id = id;
        probe->reply_extended = extended;
    } else if (!probe->reply_length || id != probe->reply_id || extended != probe->reply_extended) {
        return 0;
    }
    if (probe->reply_length + len > probe->request.reply_len) {
        mode_fragment(probe);
        probe->reply_length = 0;
        return 0;
    }
    memcpy(probe->reply + probe->reply_length, data, len);
    probe->reply_length = (uint8_t)(probe->reply_length + len);
    /* 两种 32h 回复的末片分别为 5 B / 2 B，禁止在长包中途截取。 */
    if (probe->reply_length != probe->request.reply_len &&
        !(probe->request.bytes[2] == 0x32u && probe->reply_length == 37u && len == 5u))
        return 0;
    {
        int rc = pdxx_read_match_reply(&probe->request, probe->reply, probe->reply_length, value);
        if (!rc) {
            mode_fragment(probe);
            probe->reply_length = 0;
        }
        return rc;
    }
}

void can_poll_probe(CanProbe *probe, PD42Bus *bus, uint32_t now) {
    unsigned i;
    int tx = 0;
    if (probe->active) {
        /* 联测按 30 ms 整笔截止，超时后即使 FIFO 内有数据也不能计入成功。 */
        if (probe->strict && now - probe->started >= 30000u) {
            int waiting = probe->mailbox >= 0;
            const char *reason = (board_can_esr() & 4u) ? "BUS_OFF" :
                                 (waiting ? "TX_ERROR" : "NO_REPLY");
            mode_fragment(probe);
            can_error_snapshot();
            if (waiting)
                bus->abort(bus->ctx, probe->mailbox);
            can_report(probe, now, reason, 0, 0, 0, 0);
            return;
        }
        tx = probe->mailbox < 0 ? 1 : bus->poll(bus->ctx, probe->mailbox);
        if (tx == 0 && now - probe->started < 30000u)
            return; /* TX 确认前先保留 FIFO 内可能已到的驱动器响应。 */
        if (tx > 0)
            probe->mailbox = -1;
    }
    /* 空闲也清接收 FIFO，避免把积压帧用于下一笔测试。 */
    for (i = 0; i < 8u; ++i) {
        uint32_t id;
        uint8_t data[8], length;
        int extended, remote, reply;
        int32_t value = 0;
        int received = board_can_read(&id, &extended, &remote, data, &length);
        if (received <= 0) {
            if (received < 0 && probe->active) {
                can_error_snapshot();
                if (probe->mailbox >= 0)
                    bus->abort(bus->ctx, probe->mailbox);
                can_report(probe, now, "BUS_OFF", 0, 0, 0, 0);
            }
            break;
        }
        if (probe->active && tx > 0 && !remote) {
            reply = can_reply(probe, id, extended, data, length, &value);
            if (reply)
                can_report(probe, now, reply > 0 ? "OK" : "REJECT", id, extended, value, probe->reply);
        }
    }
    if (probe->active && (tx < 0 || now - probe->started >= 30000u)) {
        can_error_snapshot();
        if (probe->mailbox >= 0)
            bus->abort(bus->ctx, probe->mailbox);
        can_report(probe, now, tx > 0 ? "NO_REPLY" : "TX_ERROR", 0, 0, 0, 0);
    }
}

void can_start_probe(CanProbe *probe, char format, uint8_t address, uint8_t function,
                     int can_ready, uint32_t now) {
    if (!pdxx_read_match(&probe->request, address, function))
        return;
    probe->format = format;
    probe->address = address;
    probe->reply_length = 0;
    probe->started = now;
    if (!can_ready) {
        can_report(probe, now, "INIT_ERROR", 0, 0, 0, 0);
        return;
    }
    if (board_can_esr() & 4u) {
        can_error_snapshot();
        can_report(probe, now, "BUS_OFF", 0, 0, 0, 0);
        return;
    }
    probe->mailbox = board_can_probe_start(address, format == 'E', function);
    if (probe->mailbox < 0) {
        can_error_snapshot();
        can_report(probe, now, "TX_ERROR", 0, 0, 0, 0);
        return;
    }
    probe->active = 1;
}
#endif
