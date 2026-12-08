#ifndef GC_PD42_SCHED_H
#define GC_PD42_SCHED_H
#include "pd42.h"
#include <stdint.h>
/* 四轮/多节点共享一条 CAN 总线的只读轮询调度。
 *
 * 厂家协议边界：一条总线只允许一个 PD42Transaction 在途，且 ACK 后至少 2ms 才能开下一笔。
 * 所以不能用四个事务实例并发，必须由一个调度器串行轮转。本模块只做调度与结果汇总，
 * 不解析寄存器、不生成速度指令；失败按节点锁存，不自动重试同一笔请求。
 *
 * 时间单位 µs，由调用方注入；同一 now 多次调用是允许的（幂等推进）。 */
#define PD42_SCHED_MAX_NODES 6u
#define PD42_SCHED_NONE 0xFFu

enum { PD42_JOB_NONE = 0, PD42_JOB_RPM = 1 };
#define PD42_NODE_FAULT 1u     /* 该节点最近一笔事务失败/超时，跳过直到显式清除 */
#define PD42_NODE_RPM_VALID 2u /* rpm 字段是有效回读，不是初值 */

typedef struct {
    uint32_t rx_id; /* 驱动器上行 ID，逐台配置，不能默认等于下行 ID */
    int16_t rpm;    /* 最近一次成功回读的电机轴 RPM */
    uint8_t addr;   /* 单播地址 1..255 */
    uint8_t job;    /* PD42_JOB_* */
    uint8_t flags;  /* PD42_NODE_* */
} PD42Node;

typedef struct {
    PD42Bus bus;
    PD42Transaction tx;
    PD42Node node[PD42_SCHED_MAX_NODES];
    uint8_t count;
    uint8_t next;      /* 下一轮从哪个节点开始找 */
    uint8_t in_flight; /* PD42_SCHED_NONE 或节点索引 */
    uint32_t ok, faults;
} PD42Sched;

void pd42_sched_init(PD42Sched *s, PD42Bus bus, uint32_t now);   /* 初始化调度器（重置所有节点） */
int pd42_sched_add(PD42Sched *s, uint8_t addr, uint32_t rx_id);  /* 加一个节点，返回索引，满/非法返回 -1 */
void pd42_sched_set_job(PD42Sched *s, unsigned index, uint8_t job); /* 设某节点任务（PD42_JOB_RPM 等） */
void pd42_sched_clear_fault(PD42Sched *s, unsigned index);       /* 清某节点故障锁存 */
int pd42_sched_receive(PD42Sched *s, uint32_t id, int extended, int remote, const uint8_t *p,
                       uint8_t n, uint32_t now);                 /* 喂回帧，返回当前事务是否 OK */
void pd42_sched_tick(PD42Sched *s, uint32_t now);                /* 推进：查在途事务、轮转启动下一笔 */
#endif
