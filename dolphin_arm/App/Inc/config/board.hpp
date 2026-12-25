#pragma once
#include "main.h"
extern "C" {
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern UART_HandleTypeDef huart10;
}
/* 关节 -> 定时器通道映射。改接线只改这里。 */
inline constexpr auto &JOINT_A_TIM = htim1;
constexpr auto JOINT_A_CHANNEL = TIM_CHANNEL_1;
inline constexpr auto &JOINT_B_TIM = htim1;
constexpr auto JOINT_B_CHANNEL = TIM_CHANNEL_3;
inline constexpr auto &JOINT_C_TIM = htim2;
constexpr auto JOINT_C_CHANNEL = TIM_CHANNEL_1;
/*
 * JOINT_G 用 PA2（TIM2_CH3）。
 *
 * PA2 之前被挪去做电位器 ADC（ADC1_INP14），引脚是模拟输入，G 轴没有
 * 任何输出。现在四只舵机都到齐，PA2 已经改回 TIM2_CH3（CubeMX 里
 * PA2 的 Signal 从 ADCx_INP14 改成 S_TIM2_CH3），位置反馈功能往后放。
 */
inline constexpr auto &JOINT_G_TIM = htim2;
constexpr auto JOINT_G_CHANNEL = TIM_CHANNEL_3;
