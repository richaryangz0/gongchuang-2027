#ifndef LCD_MAP_H
#define LCD_MAP_H
/* DISPLAY 15h → 淘晶驰指令拼装（纯逻辑，无硬件依赖，可被 lcd_tests 覆盖）。
 *
 * 屏端为双页面布局（页名/控件名与 USART HMI 上位机工程 gongchuang3.zi 对齐，
 * 屏端改动时只改本文件这些宏）：
 *   start 页 = 任务码页：t4 = 任务码前 8 字符（上行）、t5 = 余下 7 字符（下行）
 *   page0 页 = 计数页：t3 = 正确抓取数、t1 = 正确放置数（t0/t2 为屏端静态控件）
 * 时机判据：picked=0 且 placed=0 视为开始 → 切 start 页显任务码；
 * 否则视为结束 → 切 page0 页显计数（契约 docs/接口契约.md DISPLAY 15h）。
 *
 * 先发 page，再在当前页赋值。lcd_display_tick 在切页帧发完后留出加载时间。
 * 任务码拆两行的原因：≥12mm 字高（96px）下 15 字符单行放不下。
 * 中文标签由屏侧工程写死，F407 只发 ASCII（避免 GB2312 编码耦合）。
 */
#include <stdint.h>
#include <string.h>

#define LCD_CMD_MAX 24u
#define LCD_CMD_N 3u
#define LCD_DISPLAY_LEN 20u
#define LCD_PAGE_START "start"     /* 任务码页（屏端页名） */
#define LCD_PAGE_COUNT "page0"     /* 计数页（屏端页名） */
#define LCD_START_LINE1 "t4"          /* start 页：任务码行 1（上） */
#define LCD_START_LINE2 "t5"          /* start 页：任务码行 2（下） */
#define LCD_COUNT_GRAB "t3"        /* page0 页：正确抓取数 */
#define LCD_COUNT_PLACE "t1"       /* page0 页：正确放置数 */
#define LCD_TASK_SPLIT 8u          /* 任务码两行拆分下标 */

/* u16 → 十进制字符串（写回 p，返回写后指针）。picked/placed 最大 65535（5 位）。 */
static inline char *lcd_put_u16(char *p, uint16_t v) {
    char t[5];
    int n = 0;
    do {
        t[n++] = (char)('0' + v % 10u);
        v /= 10u;
    } while (v);
    while (n)
        *p++ = t[--n];
    return p;
}

/* 拼 "<控件>.txt=\"<值>\""（值取 buf 前 vlen 字节），返回写入总长（含 null）。 */
static inline int lcd_put_assign(char *cmd, const char *ctl, const char *val,
                                 int vlen) {
    int i = 0;
    const char *s;
    for (s = ctl; *s; s++)
        cmd[i++] = *s;
    memcpy(cmd + i, ".txt=\"", 6u);
    i += 6;
    memcpy(cmd + i, val, (unsigned)vlen);
    i += vlen;
    cmd[i++] = '"';
    cmd[i] = 0;
    return i + 1;
}

/* frame = DISPLAY 帧数据 20B：task_code[16]（ASCII，null 终止，未用填 0）
 *   + picked u16（小端，偏移 16）+ placed u16（偏移 18）。
 * 按时机生成指令序列写入 cmds（每条 null 终止），返回指令条数：
 *   开始时机（picked=0 且 placed=0）→ 3 条：page start / t4.txt / t5.txt
 *   其余（结束）→ 3 条：page page0 / t3.txt=<picked> / t1.txt=<placed>
 * 每条命令的三个 FF 结束字节由 lcd_display_tick 发送。 */
static inline int lcd_build_display(const uint8_t *frame,
                                    char cmds[LCD_CMD_N][LCD_CMD_MAX]) {
    uint16_t picked = (uint16_t)(frame[16] | (frame[17] << 8));
    uint16_t placed = (uint16_t)(frame[18] | (frame[19] << 8));
    char tmp[8];
    char *p;
    int n = 0, vlen;
    unsigned i;
    if (picked == 0u && placed == 0u) {
        /* 开始：切任务码页 → 填两行（当前页控件） */
        memcpy(cmds[n], "page " LCD_PAGE_START,
               sizeof("page " LCD_PAGE_START));
        n++;
        vlen = 0;
        for (i = 0; i < LCD_TASK_SPLIT && frame[i]; i++)
            tmp[vlen++] = (char)frame[i];
        (void)lcd_put_assign(cmds[n], LCD_START_LINE1, tmp, vlen);
        n++;
        vlen = 0;
        for (i = LCD_TASK_SPLIT; i < 16u && frame[i]; i++)
            tmp[vlen++] = (char)frame[i];
        (void)lcd_put_assign(cmds[n], LCD_START_LINE2, tmp, vlen);
        n++;
        return n;
    }
    /* 结束：切计数页 → t3 = 抓取数、t1 = 放置数（当前页控件） */
    memcpy(cmds[n], "page " LCD_PAGE_COUNT,
           sizeof("page " LCD_PAGE_COUNT));
    n++;
    p = lcd_put_u16(tmp, picked);
    (void)lcd_put_assign(cmds[n], LCD_COUNT_GRAB, tmp, (int)(p - tmp));
    n++;
    p = lcd_put_u16(tmp, placed);
    (void)lcd_put_assign(cmds[n], LCD_COUNT_PLACE, tmp, (int)(p - tmp));
    n++;
    return n;
}

#endif /* LCD_MAP_H */
