#include "axes.h"
#include <string.h>

void axes_sync(AxesTarget *a, const Safety *s) {
    if (s->state != SAFE_ARMED || s->faults || a->token != s->token)
        memset(a, 0, sizeof(*a));
}

int axes_receive(AxesTarget *a, const Safety *s, const WireFrame *f) {
    static const int32_t low[5] = {-135000, 0, 0, 0, -135000};
    static const int32_t high[5] = {135000, 145000, 190000, 25000, 135000};
    AxesTarget next;
    if (s->state != SAFE_ARMED || s->faults || !s->token ||
        f->type != MSG_AXES_TARGET || f->len != 28u) return 0;
    next.token = wire_u32(f->data);
    next.id = wire_u32(f->data+4);
    if (next.token != s->token || !next.id || next.id != a->id+1u) return 0;
    for (unsigned i=0; i<5; ++i) {
        next.goal[i] = (int32_t)wire_u32(f->data+8+4*i);
        if (next.goal[i] < low[i] || next.goal[i] > high[i]) return 0;
    }
    *a = next;  /* 整组通过才生效，不刷新底盘看门狗。 */
    return 1;
}

int axes_state(WireFrame *out, const AxesTarget *a, const Safety *s,
               uint32_t now_us, const AxesSample *sample) {
    if (!a->id || !a->token || a->token != s->token ||
        s->state != SAFE_ARMED || s->faults) return 0;
    out->type = MSG_AXES_STATE;
    out->len = 38;
    wire_put32(out->data, a->token);
    wire_put32(out->data+4, a->id);
    wire_put32(out->data+8, now_us);
    for (unsigned i=0; i<5; ++i)
        wire_put32(out->data+12+4*i, (uint32_t)sample->position[i]);
    out->data[32] = sample->valid;
    out->data[33] = sample->homed;
    out->data[34] = sample->reached;
    out->data[35] = sample->lower;
    out->data[36] = sample->upper;
    out->data[37] = sample->fault;
    return 1;
}
