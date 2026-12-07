#ifndef CONFIG_ROBOT_SPECS_1_H
#define CONFIG_ROBOT_SPECS_1_H

#include <stdint.h>

#define WHEEL_R        0.0425
#define WHEEL_L        0.198 // 0.2

#define W_LR_MAX       (250.0 * DEG_TO_RAD) // max wheel speed
#define V_C_MAX        0.185 // @ 250 deg / sec wheel speed
#define W_C_MAX        1.850 // @ 250 deg / sec wheel speed
#define V_BAT_MAX      12.0
#define SAFETY_FACTOR  0.99

#define ENC_PPR        3
#define MOT_GEAR_RATIO 141.0
#define MOT_SHAFT_CPR  static_cast<uint64_t>(4.0 * static_cast<float>(ENC_PPR) * static_cast<float>(MOT_GEAR_RATIO)) // (PPR*2)*2*N // 1692
#define PWM_MAX        255.0

#endif // CONFIG_ROBOT_SPECS_1_H