#include "lcd_display.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x)                                                                                   \
    do {                                                                                           \
        if (!(x)) {                                                                                \
            fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x);                                \
            exit(1);                                                                               \
        }                                                                                          \
    } while (0)
static unsigned checks;
/* DISPLAY 15h → 淘晶驰指令拼装（双页面布局，页名/控件名与屏端工程对齐）。
 * 覆盖：开始时机（0/0 → page start + t4/t5 任务码两行）、结束时机
 * （→ page page0 + t3=抓取 t1=放置）、任务码下标 8 拆分、null 截断、
 * 小端计数解包、空任务码、缓冲上界。 */
static void test_lcd_map(void) {
    uint8_t frame[LCD_DISPLAY_LEN];
    char cmds[LCD_CMD_N][LCD_CMD_MAX];
    int n, i;
    /* 开始时机：计数 0/0 → 先切 start 页 → 当前页填 t4/t5 */
    memset(frame, 0, sizeof(frame));
    memcpy(frame, "452+321+254+312", 15u);
    n = lcd_build_display(frame, cmds);
    CHECK(n == 3);
    CHECK(strcmp(cmds[0], "page start") == 0);
    CHECK(strcmp(cmds[1], "t4.txt=\"452+321+\"") == 0);
    CHECK(strcmp(cmds[2], "t5.txt=\"254+312\"") == 0);
    /* 结束时机：picked=3 placed=2 → 先切 page0 页 → t3=抓取 t1=放置 */
    memset(frame, 0, sizeof(frame));
    memcpy(frame, "452+321+254+312", 15u);
    frame[16] = 3;
    frame[18] = 2;
    n = lcd_build_display(frame, cmds);
    CHECK(n == 3);
    CHECK(strcmp(cmds[0], "page page0") == 0);
    CHECK(strcmp(cmds[1], "t3.txt=\"3\"") == 0);
    CHECK(strcmp(cmds[2], "t1.txt=\"2\"") == 0);
    /* 满 16 字符任务码 + 计数上限（小端解包） */
    memset(frame, 0, sizeof(frame));
    memcpy(frame, "0123456789abcdef", 16u);
    frame[16] = 0xFF;
    frame[17] = 0xFF; /* picked = 65535 */
    frame[18] = 0x10;
    frame[19] = 0x27; /* placed = 10000 */
    n = lcd_build_display(frame, cmds);
    CHECK(n == 3);
    CHECK(strcmp(cmds[0], "page page0") == 0);
    CHECK(strcmp(cmds[1], "t3.txt=\"65535\"") == 0);
    CHECK(strcmp(cmds[2], "t1.txt=\"10000\"") == 0);
    /* 空任务码 + 计数 0：开始时机 */
    memset(frame, 0, sizeof(frame));
    n = lcd_build_display(frame, cmds);
    CHECK(n == 3);
    CHECK(strcmp(cmds[0], "page start") == 0);
    CHECK(strcmp(cmds[1], "t4.txt=\"\"") == 0);
    CHECK(strcmp(cmds[2], "t5.txt=\"\"") == 0);
    /* 每条指令都不超缓冲（含 null），遍历防越界写 */
    memset(frame, 0, sizeof(frame));
    memcpy(frame, "999+999+999+999", 15u);
    frame[16] = 0x0B;
    n = lcd_build_display(frame, cmds);
    for (i = 0; i < n; i++)
        CHECK(strlen(cmds[i]) + 1u <= LCD_CMD_MAX);
    CHECK(strcmp(cmds[1], "t3.txt=\"11\"") == 0);
    ++checks;
}
static uint8_t lcd_test_output[128];
static unsigned lcd_test_n;
static int lcd_test_txe, lcd_test_tc;

static int lcd_test_write(uint8_t data) {
    if (!lcd_test_txe || lcd_test_n >= sizeof(lcd_test_output))
        return 0;
    lcd_test_output[lcd_test_n++] = data;
    return 1;
}

static int lcd_test_idle(void) {
    return lcd_test_tc;
}

static void test_lcd_async(void) {
    static const char start[] = "page start\xff\xff\xff";
    static const char start_values[] = "t4.txt=\"156+123+\"\xff\xff\xff"
                                       "t5.txt=\"516+231\"\xff\xff\xff";
    static const char count[] = "page page0\xff\xff\xff";
    static const char count_values[] = "t3.txt=\"7\"\xff\xff\xff"
                                       "t1.txt=\"4\"\xff\xff\xff";
    uint8_t frame[LCD_DISPLAY_LEN] = {0};
    LcdDisplay lcd = {0};
    uint32_t now = UINT32_MAX - 15000u;
    unsigned i, pos;

    lcd_test_n = 0;
    lcd_test_tc = lcd_test_txe = 0;
    memcpy(frame, "156+123+516+231", 15u);
    lcd_display_submit(&lcd, frame);
    lcd_display_tick(&lcd, now, lcd_test_write, lcd_test_idle);
    CHECK(lcd_test_n == 0u);
    lcd_test_txe = 1;
    for (i = 0; i < sizeof(start)-1u; ++i)
        lcd_display_tick(&lcd, now++, lcd_test_write, lcd_test_idle);
    CHECK(lcd_test_n == sizeof(start)-1u);
    CHECK(memcmp(lcd_test_output, start, lcd_test_n) == 0);
    now += 1000u;
    lcd_display_tick(&lcd, now, lcd_test_write, lcd_test_idle);
    CHECK(lcd.phase == LCD_DRAIN_PAGE && lcd_test_n == sizeof(start)-1u);
    lcd_test_tc = 1;
    lcd_display_tick(&lcd, now, lcd_test_write, lcd_test_idle);
    lcd_display_tick(&lcd, now + LCD_PAGE_DELAY_US - 1u, lcd_test_write, lcd_test_idle);
    CHECK(lcd.phase == LCD_WAIT_PAGE && lcd_test_n == sizeof(start)-1u);

    /* 页面等待期间能接收更新。后一帧覆盖待发，当前两条赋值保持原值。 */
    frame[16] = 2u;
    lcd_display_submit(&lcd, frame);
    frame[16] = 7u;
    frame[18] = 4u;
    lcd_display_submit(&lcd, frame);
    now += LCD_PAGE_DELAY_US;
    pos = lcd_test_n;
    for (i = 0; i < sizeof(start_values)-1u; ++i)
        lcd_display_tick(&lcd, now++, lcd_test_write, lcd_test_idle);
    CHECK(lcd_test_n == pos + sizeof(start_values)-1u);
    CHECK(memcmp(lcd_test_output+pos, start_values, sizeof(start_values)-1u) == 0);
    pos = lcd_test_n;
    for (i = 0; i < sizeof(count)-1u; ++i)
        lcd_display_tick(&lcd, now++, lcd_test_write, lcd_test_idle);
    CHECK(lcd_test_n == pos + sizeof(count)-1u);
    CHECK(memcmp(lcd_test_output+pos, count, sizeof(count)-1u) == 0);
    lcd_display_tick(&lcd, now, lcd_test_write, lcd_test_idle);
    now += LCD_PAGE_DELAY_US;
    pos = lcd_test_n;
    for (i = 0; i < sizeof(count_values)-1u; ++i)
        lcd_display_tick(&lcd, now++, lcd_test_write, lcd_test_idle);
    CHECK(lcd_test_n == pos + sizeof(count_values)-1u);
    CHECK(memcmp(lcd_test_output+pos, count_values, sizeof(count_values)-1u) == 0);
    CHECK(lcd.phase == LCD_IDLE && !lcd.pending_valid);
    ++checks;
}
int main(void) {
    test_lcd_map();
    test_lcd_async();
    printf("PASS: %u LCD groups (display mapping and UART scheduling)\n", checks);
    return 0;
}
