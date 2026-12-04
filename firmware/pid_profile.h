#pragma once

#define BENCH_PID_ROLL  {.kp=.022f,.ki=.009f,.kd=.004f}
#define BENCH_PID_PITCH {.kp=.022f,.ki=.009f,.kd=.004f}
#define BENCH_PID_YAW   {.kp=.013f,.ki=.002f,.kd=.002f}
#define BENCH_PID_POLICY { .derivative_tau=.035f,.unwind_tau=.18f,.integral_floor=.15f,.integral_band=5.f }
