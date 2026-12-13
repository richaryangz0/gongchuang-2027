#include "lcd_display.h"

void lcd_display_submit(LcdDisplay *lcd, const uint8_t *frame) {
    memcpy(lcd->pending, frame, LCD_DISPLAY_LEN);
    lcd->pending_valid = 1u;
}

void lcd_display_tick(LcdDisplay *lcd, uint32_t now,
                      int (*try_write)(uint8_t), int (*tx_idle)(void)) {
    uint8_t data;

    if (lcd->phase == LCD_IDLE) {
        if (!lcd->pending_valid)
            return;
        (void)lcd_build_display(lcd->pending, lcd->cmds);
        lcd->pending_valid = 0u;
        lcd->index = 0u;
        lcd->phase = LCD_SEND;
    }
    if (lcd->phase == LCD_DRAIN_PAGE) {
        if (tx_idle()) {
            lcd->page_sent_us = now;
            lcd->phase = LCD_WAIT_PAGE;
        }
        return;
    }
    if (lcd->phase == LCD_WAIT_PAGE) {
        if ((uint32_t)(now - lcd->page_sent_us) < LCD_PAGE_DELAY_US)
            return;
        lcd->phase = LCD_SEND;
    }

    /* 命令字符串结束后发三个 FF，不把内存里的 NUL 发到串口。 */
    data = (uint8_t)lcd->cmds[lcd->index][lcd->offset];
    if (!try_write(data ? data : 0xffu))
        return;
    if (data) {
        ++lcd->offset;
    } else if (++lcd->suffix == 3u) {
        lcd->offset = lcd->suffix = 0u;
        ++lcd->index;
        if (lcd->index == 1u)
            lcd->phase = LCD_DRAIN_PAGE;
        else if (lcd->index == LCD_CMD_N)
            lcd->phase = LCD_IDLE;
    }
}
