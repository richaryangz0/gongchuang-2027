#pragma once
// sim_model.h —— sim_f407 与测试共享的仿真纯函数（docs/sim-f407-plan.md §3.2 / §8）
#include <cmath>

namespace vision {

// 一阶惯性环节离散化：τ·dy/dt = u − y 的精确离散解
//   y(k+1) = y + (u − y)·(1 − e^(−dt/τ))
// 与欧拉近似 y += (u−y)·dt/τ 的区别：dt 接近或超过 τ 时欧拉会发散，精确解恒稳定
inline double firstOrderStep(double target, double current, double tau_s, double dt_s) {
    if (tau_s <= 0.0) return target;            // τ=0 退化为纯比例跟随
    return current + (target - current) * (1.0 - std::exp(-dt_s / tau_s));
}

} // namespace vision
