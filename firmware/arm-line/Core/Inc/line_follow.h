#ifndef LINE_FOLLOW_H
#define LINE_FOLLOW_H

#include <stdint.h>

/* 重置循迹状态。启动时先直行越过起跑横线，再捕获中间纵线。 */
void Line_Reset(void);

/* 每 10 ms 调用一次，输出 vx、vy、turn，单位均为 mm/s。
 * vy 正值向左，turn 正值按 07 O 型工程约定向右转。
 * 返回 0 时调用方应锁存停车，直到用户重新启动循迹。
 */
uint8_t Line_Update(float *forward, float *left, float *turn);

extern volatile uint8_t C1_LineFrontMask;
extern volatile uint8_t C1_LineRearMask;

extern volatile float C1_LineForwardMmS;
extern volatile float C1_LineTurnMmS;
extern volatile float C1_LineLateralGain;
extern volatile float C1_LineYawGain;

#endif
