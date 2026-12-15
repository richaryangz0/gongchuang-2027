#ifndef GC_LCD_DISPLAY_H
#define GC_LCD_DISPLAY_H

#include "lcd_map.h"

#define LCD_PAGE_DELAY_US 250000u  /* 从 UART 发完切页指令到允许当前页赋值，单位 µs */

typedef enum {
    LCD_IDLE = 0,
    LCD_SEND,
    LCD_DRAIN_PAGE,
    LCD_WAIT_PAGE
} LcdPhase;

/* 由主循环独占。实例以全零初始化，保存当前命令和最新一帧待发数据。 */
typedef struct {
    LcdPhase phase;
    char cmds[LCD_CMD_N][LCD_CMD_MAX];
    uint8_t pending[LCD_DISPLAY_LEN];
    uint8_t pending_valid;
    uint8_t index;
    uint8_t offset;
    uint8_t suffix;
    uint32_t page_sent_us;
} LcdDisplay;

/* 提交 DISPLAY 的 20 B payload。待发只保留最新，当前序列完整发送。 */
void lcd_display_submit(LcdDisplay *lcd, const uint8_t *frame);

/* 推进发送。try_write 在 UART 可写时发送一个字节，tx_idle 查询线路发送完成。 */
void lcd_display_tick(LcdDisplay *lcd, uint32_t now,
                      int (*try_write)(uint8_t), int (*tx_idle)(void));

#endif
