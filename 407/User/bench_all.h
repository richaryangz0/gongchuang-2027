#ifndef GC_BENCH_ALL_H
#define GC_BENCH_ALL_H

/* 由诊断入口独占。每次 tick 只处理有限的 CAN、USB 和 UART 数据。 */
void bench_all_init(void);
void bench_all_tick(void);
#endif
