#ifndef LOGIC_SERVO_SLEW_H
#define LOGIC_SERVO_SLEW_H

#include <stdint.h>

/*
 * One 100 ms step of a servo moving towards its target.
 *
 * Mirrors the step blocks in TIM7_IRQHandler: while rising the value stops at
 * the target, while falling it subtracts a full step whenever the current
 * value is larger than the step, so a target closer than one step is overshot
 * once before settling. Range clamping stays with the caller, exactly as in
 * the original code.
 */
uint16_t servo_slew(uint16_t current, uint16_t target, uint16_t step);

#endif /* LOGIC_SERVO_SLEW_H */
