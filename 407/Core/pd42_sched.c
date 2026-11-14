#include "pd42_sched.h"

void pd42_sched_init(PD42Sched *s, PD42Bus bus, uint32_t now) {
    unsigned i;
    for (i = 0; i < PD42_SCHED_MAX_NODES; i++) {
        s->node[i].rx_id = 0;
        s->node[i].rpm = 0;
        s->node[i].addr = 0;
        s->node[i].job = PD42_JOB_NONE;
        s->node[i].flags = 0;
    }
    s->bus = bus;
    s->count = 0;
    s->next = 0;
    s->in_flight = PD42_SCHED_NONE;
    s->ok = 0;
    s->faults = 0;
    pd42_transaction_init(&s->tx, bus, now);
}

int pd42_sched_add(PD42Sched *s, uint8_t addr, uint32_t rx_id) {
    unsigned i = s->count;
    if (i >= PD42_SCHED_MAX_NODES || !addr || rx_id > 0x1fffffffu)
        return -1;
    s->node[i].addr = addr;
    s->node[i].rx_id = rx_id;
    s->node[i].rpm = 0;
    s->node[i].job = PD42_JOB_NONE;
    s->node[i].flags = 0;
    s->count = (uint8_t)(i + 1u);
    return (int)i;
}

void pd42_sched_set_job(PD42Sched *s, unsigned index, uint8_t job) {
    if (index < s->count)
        s->node[index].job = job;
}

void pd42_sched_clear_fault(PD42Sched *s, unsigned index) {
    if (index < s->count)
        s->node[index].flags = 0;
}

int pd42_sched_receive(PD42Sched *s, uint32_t id, int extended, int remote, const uint8_t *p,
                       uint8_t n, uint32_t now) {
    pd42_receive(&s->tx, id, extended, remote, p, n, now);
    return s->tx.state == PD42_OK;
}

/* 取下一笔：跳过已锁存故障和没有任务的节点，找不到就保持空闲。 */
static void start_next(PD42Sched *s, uint32_t now) {
    unsigned i;
    for (i = 0; i < s->count; i++) {
        unsigned k = (unsigned)(s->next + i) % s->count;
        PD42Node *n = &s->node[k];
        PD42Request req;
        if (n->flags & PD42_NODE_FAULT)
            continue;
        if (n->job != PD42_JOB_RPM || !pd42_read_rpm(&req, n->addr))
            continue;
        /* 失败只可能是不满 2ms 事务间隔，交给调用方下一拍再试，不排队自旋。 */
        if (!pd42_begin(&s->tx, 0x1000u | n->addr, n->rx_id, &req, now))
            return;
        s->in_flight = (uint8_t)k;
        return;
    }
}

void pd42_sched_tick(PD42Sched *s, uint32_t now) {
    if (!s->count)
        return;
    pd42_tick(&s->tx, now);
    if (s->tx.state == PD42_ERROR) {
        if (s->in_flight != PD42_SCHED_NONE) {
            s->node[s->in_flight].flags |= PD42_NODE_FAULT;
            s->node[s->in_flight].flags &= (uint8_t)~PD42_NODE_RPM_VALID;
        }
        ++s->faults;
        s->in_flight = PD42_SCHED_NONE;
        /* pd42 的错误是锁存的，换节点前必须重建事务；重建会把 2ms 间隔判据清零，
         * 这里补回 completed_us，保证失败后也不会立刻抢占总线。 */
        pd42_transaction_init(&s->tx, s->bus, now);
        s->tx.completed_us = now;
        return;
    }
    if (s->tx.state == PD42_OK && s->in_flight != PD42_SCHED_NONE) {
        PD42Node *n = &s->node[s->in_flight];
        if (n->job == PD42_JOB_RPM) {
            n->rpm = pd42_reply_rpm(s->tx.reply);
            n->flags |= PD42_NODE_RPM_VALID;
        }
        ++s->ok;
        s->next = (uint8_t)((s->in_flight + 1u) % s->count);
        s->in_flight = PD42_SCHED_NONE;
    }
    if (s->in_flight == PD42_SCHED_NONE)
        start_next(s, now);
}
