#ifndef GC_ODOM_H
#define GC_ODOM_H
#include <stdint.h>
/* 独立里程计解算：从各被动轮的三角里程 + IMU 转角，求车体平面位移。
 *
 * 对第 i 个被动轮，安装位置 rᵢ=(xᵢ,yᵢ)、滚动测量单位方向 tᵢ=(tₓ,tᵧ)，
 * 微小刚体运动满足
 *     Δsᵢ = tᵢₓ·Δx + tᵢᵧ·Δy + cᵢ·Δθ,   cᵢ = −tᵢₓ·yᵢ + tᵢᵧ·xᵢ
 * Δθ 由 IMU 给出（两轮只有两条方程，不足以同时求三个未知量），本模块不估计 Δθ。
 *
 * 求解用正规方程的最小二乘，两轮和三轮走同一条代码路径：
 * 两轮正交时是精确解，三轮过定时残差给出打滑指示。
 *
 * 输入 Δs 单位 m（由调用方用 encoder_counts_to_um()/1e6 换算），位置单位 m，角度 rad。
 * 本模块是纯算术：不读寄存器、不做零偏估计、不判断轮子是否离地。 */
#define ODOM_MAX_WHEELS 3u
/* 正规矩阵行列式下限。两轮正交 = 1；夹角 φ 的两轮 = sin²φ。
 * 低于阈值说明方向近共线，横向分量会被噪声放大，直接拒绝而不是给出一个看着像的答案。 */
#define ODOM_MIN_DET 5.0e-2f

typedef struct {
    float x, y;   /* 轮子在车中心系的安装位置，m */
    float tx, ty; /* 滚动测量的单位方向，车体系 */
} OdomWheel;

typedef struct {
    float dx, dy;        /* 车中心位移，m */
    float residual_rms;  /* 各轮方程残差的均方根，m；用作打滑/尺寸错误的粗指示 */
} OdomDelta;

typedef struct {
    OdomWheel wheel[ODOM_MAX_WHEELS];
    float c[ODOM_MAX_WHEELS]; /* cᵢ = −tᵢₓ·yᵢ + tᵢᵧ·xᵢ */
    float sxx, sxy, syy;      /* Σtₓ², Σtₓtᵧ, Σtᵧ² */
    float det;
    uint8_t count;
} OdomSolver;

/* 成功返回 1。轮数不足 2、方向不是单位向量、几何近共线时返回 0。 */
int odom_solver_init(OdomSolver *s, const OdomWheel *w, unsigned n);
/* ds_m[i] 为第 i 个轮子本周期三角里程。几何退化、输入非有限值时返回 0。 */
int odom_solve(const OdomSolver *s, const float *ds_m, float dtheta_rad, OdomDelta *out);
#endif
