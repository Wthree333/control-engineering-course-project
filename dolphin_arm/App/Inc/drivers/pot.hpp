#pragma once

#include <stdint.h>

/*
 * 舵机电位器读取：ADC 采样 -> 电压 -> 角度
 *
 * 实测（这只 MG996R，KC9102 + TC118S 方案）：
 *   电位器接内部 3.3V（SC662K 降压），滑臂输出 0~3.3V 直流，随转角平滑变化。
 *
 * 接线（零焊接，插杜邦线即可）：
 *
 *   电位器滑臂 ──┬── PA2（PWM 排针第 3 列的 S 针）
 *    （拆壳，中间那只脚） │
 *                       │
 *                     [10nF]   ← 可选，滤电机噪声
 *                       │
 *                      GND
 *
 * PA2 位置：从 PC15（5V 使能，旁边有指示灯）那头数，四列依次是
 *           PE13(B) / PE9(A) / PA2(G) / PA0(C)，接第 3 列的 S 针。
 *
 * 代价：PA2 原本是 TIM2_CH3 = G 轴（夹爪）PWM，改成 ADC 后夹爪那路没了。
 *       现在只有一只舵机接在 A 轴，G 轴本来就空着，可以接受。
 *       等四只舵机到齐要接夹爪时，在 CubeMX 里把 PA2 改回 TIM2_CH3 即可恢复。
 *
 * 滑臂电压 0~3.3V，正好在 ADC 量程内，直连不用分压。
 * 若读数顶端饱和（恒 4095），再改成 100k/100k 分压，并把 POT_DIVIDER_RATIO 改 2.0。
 *
 * CubeMX 配置：
 *   - ADC1，通道 IN14，引脚 PA2
 *   - 12 位，采样时间 810.5 Cycles
 *   - 生成后把下面的 POT_ENABLE 改成 1
 */

/*
 * 1 = 启用（需先在 CubeMX 里配好 ADC1 + PA2，否则编译会报 ADC 函数未定义）
 *
 * 注意：启用后 PA2 变成模拟输入，G 轴（夹爪）的 PWM 输出会被关掉。
 *       设置装配原点（SERVO_MODE 4）时需要四轴都能动，这时要设 0。
 */
#define POT_ENABLE 0

/* ADC 满量程与参考电压 */
constexpr auto POT_ADC_MAX = 4095.0f;
constexpr auto POT_VREF_MV = 3300.0f;

/* 分压比：直连时 1.0；若加了 100k/100k 分压则改 2.0 */
constexpr auto POT_DIVIDER_RATIO = 1.0f;

/*
 * 两点标定：把 ADC 原始值映射到角度。
 *
 * 实测（2026-11-25，这只 MG996R）：
 *   机械限位一端  raw = 0     (0 mV)
 *   机械限位另一端 raw = 4035  (3252 mV)
 *   两端夹角实测约 260°
 *
 * 所以 4035 码对应 260°，即 0.0644°/码。
 * 注意两端都不是满量程（0 / 4095），说明电位器行程略小于 ADC 量程，
 * 且舵机内部 3.3V 比板子的 VDDA 略低——这也解释了为什么直连不用分压。
 *
 * 换舵机或重装电位器后必须重测这两端。
 */
constexpr auto POT_ADC_AT_MIN = 0.0f;    /* 一端机械限位 */
constexpr auto POT_ADC_AT_MAX = 4035.0f; /* 另一端机械限位 */
constexpr auto POT_TRAVEL_DEG = 260.0f;  /* 两端之间的机械夹角 */

/* 初始化（内部调用 HAL_ADC_Start，需 CubeMX 已生成 MX_ADC1_Init） */
void pot_init(void);

/*
 * 调试器可直接 Watch 这三个全局量（每 50ms 更新）：
 *   g_pot_raw  ADC 原始值 0~4095
 *   g_pot_mv   滑臂电压 mV
 *   g_pot_deg  角度 ×100（13000 = 130.00°）
 */
extern volatile int32_t g_pot_raw;
extern volatile int32_t g_pot_mv;
extern volatile int32_t g_pot_deg;

/* 读一次原始值（0~4095），失败返回 -1 */
int32_t pot_read_raw(void);

/* 原始值 -> 滑臂电压（mV） */
float pot_raw_to_mv(int32_t raw);

/* 原始值 -> 角度（度），用上面的两点标定 */
float pot_raw_to_deg(int32_t raw);

/* 周期任务：采样 + 串口打印，建议 50~100ms 调一次 */
void pot_task(void);
