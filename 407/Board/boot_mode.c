#include "board.h"
#if BOARD_DUAL_MODE
#include <stdio.h>
#include <string.h>

extern void vcp_tx_str(const char *s);
static BootRole role; /* zero-initialized once, never reset by USB */
static struct {
    char line[40];
    unsigned size, discard, offered;
    uint32_t offered_at, last;
    BootRole pending;
} sel;

BootRole boot_mode_role(void) { return role; }

int boot_mode_allow_tx(uint32_t id, unsigned armed_address) {
    if (role == BOOT_CHASSIS)
        return id >= 0x1001u && id <= 0x1004u;
    return role == BOOT_BENCH && (id == 5u || id == 6u) && id == armed_address;
}

static void command(uint32_t now) {
    char expected[40];
    unsigned long boot = (unsigned long)board_boot_id();
    if (!boot)
        return;
    sel.line[sel.size] = 0;
    if (!strcmp(sel.line, "@GC407?")) {
        snprintf(expected, sizeof(expected), "@GC407 WAIT 1 %08lX\r\n", boot);
        vcp_tx_str(expected);
        sel.offered = 1;
        sel.offered_at = now;
        return;
    }
    if (!sel.offered)
        return;
    sel.offered = 0; /* any complete attempt consumes the offer */
    snprintf(expected, sizeof(expected), "@GC407 CHASSIS 1 %08lX", boot);
    if (!strcmp(sel.line, expected))
        sel.pending = BOOT_CHASSIS;
    snprintf(expected, sizeof(expected), "@GC407 BENCH 1 %08lX", boot);
    if (!strcmp(sel.line, expected))
        sel.pending = BOOT_BENCH;
}

BootRole boot_mode_poll(void) {
    uint32_t now;
    unsigned budget = 32;
    uint8_t c;
    if (role != BOOT_WAIT)
        return role;
    if (!board_usb_configured() || board_take_rx_fault()) {
        memset(&sel, 0, sizeof(sel));
        return BOOT_WAIT;
    }
    now = board_micros();
    if ((sel.size && now - sel.last >= 250000u) ||
        (sel.offered && now - sel.offered_at >= 2000000u))
        memset(&sel, 0, sizeof(sel));
    while (budget-- && board_rx_byte(&c)) {
        sel.last = now;
        /* Never forward a pasted suffix to the selected parser. Any bytes in
         * the quiet interval cancel selection, including a second newline. */
        if (sel.pending) {
            sel.pending = BOOT_WAIT;
            sel.discard = 1;
        }
        if (c == '\n') {
            if (!sel.discard)
                command(now);
            sel.size = sel.discard = 0;
        } else if (!sel.discard) {
            if (c < 32u || c > 126u || sel.size >= sizeof(sel.line) - 1u) {
                sel.discard = 1;
                sel.offered = 0;
            } else {
                sel.line[sel.size++] = (char)c;
            }
        }
    }
    if (sel.pending && now - sel.last >= 100000u) {
        if (board_usb_configured() && !board_take_rx_fault())
            role = sel.pending;
        memset(&sel, 0, sizeof(sel));
    }
    return role;
}
#endif
