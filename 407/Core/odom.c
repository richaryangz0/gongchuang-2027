#include "odom.h"
#include <math.h>

/* NaN 自比较为假；上下限挡住 ±Inf，避免脏数据把位移算成 NaN 后继续传播。 */
static int finite_f(float v) { return v == v && v <= 3.0e38f && v >= -3.0e38f; }

int odom_solver_init(OdomSolver *s, const OdomWheel *w, unsigned n) {
    unsigned i;
    if (!s || !w || n < 2u || n > ODOM_MAX_WHEELS)
        return 0;
    s->count = 0;
    s->sxx = s->sxy = s->syy = 0.0f;
    s->det = 0.0f;
    for (i = 0; i < n; i++) {
        float tx = w[i].tx, ty = w[i].ty;
        float norm = tx * tx + ty * ty;
        if (!finite_f(tx) || !finite_f(ty) || !finite_f(w[i].x) || !finite_f(w[i].y))
            return 0;
        /* 方向必须是单位向量。不自动归一化：标定写错或接线搞错时应报错，
         * 而不是把量纲错误悄悄抹平成一米对应一米。 */
        if (!(norm > 0.999f && norm < 1.001f))
            return 0;
        s->wheel[i] = w[i];
        s->c[i] = -tx * w[i].y + ty * w[i].x;
        s->sxx += tx * tx;
        s->sxy += tx * ty;
        s->syy += ty * ty;
    }
    s->det = s->sxx * s->syy - s->sxy * s->sxy;
    if (!(s->det >= ODOM_MIN_DET))
        return 0;
    s->count = (uint8_t)n;
    return 1;
}

int odom_solve(const OdomSolver *s, const float *ds_m, float dtheta_rad, OdomDelta *out) {
    float bx = 0.0f, by = 0.0f, rss = 0.0f;
    unsigned i;
    if (!s || !ds_m || !out || !s->count || !finite_f(dtheta_rad))
        return 0;
    /* 先把 IMU 的转角项从各轮读数里扣掉，剩下的才是平移分量。 */
    for (i = 0; i < s->count; i++) {
        float w = ds_m[i] - s->c[i] * dtheta_rad;
        if (!finite_f(w))
            return 0;
        bx += s->wheel[i].tx * w;
        by += s->wheel[i].ty * w;
    }
    out->dx = (bx * s->syy - by * s->sxy) / s->det;
    out->dy = (by * s->sxx - bx * s->sxy) / s->det;
    if (!finite_f(out->dx) || !finite_f(out->dy))
        return 0;
    for (i = 0; i < s->count; i++) {
        float r = s->wheel[i].tx * out->dx + s->wheel[i].ty * out->dy + s->c[i] * dtheta_rad -
                  ds_m[i];
        rss += r * r;
    }
    out->residual_rms = sqrtf(rss / (float)s->count);
    return 1;
}
