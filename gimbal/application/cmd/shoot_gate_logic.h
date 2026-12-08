#ifndef SHOOT_GATE_LOGIC_H
#define SHOOT_GATE_LOGIC_H

#include <math.h>
#include <stdint.h>
#include "shoot_gate_config.h"

static inline uint8_t ShootGateArmed(uint8_t left_switch, uint8_t right_switch)
{
    return left_switch == SHOOT_GATE_ARMED_LEFT_SWITCH &&
           right_switch == SHOOT_GATE_ARMED_RIGHT_SWITCH;
}

static inline float ShootGateAlignmentError(float yaw_error_rad,
                                             float pitch_error_rad)
{
    return hypotf(remainderf(yaw_error_rad, 6.28318530718f), pitch_error_rad);
}

static inline uint8_t ShootGateAligned(float yaw_error_rad,
                                       float pitch_error_rad)
{
    const float error = ShootGateAlignmentError(yaw_error_rad, pitch_error_rad);
    return isfinite(error) && error < SHOOT_GATE_ALIGNMENT_THRESHOLD_RAD;
}

static inline uint8_t ShootGateMayFeed(uint8_t armed,
                                       uint8_t upper_fire_requested,
                                       uint8_t alignment_gate_enabled,
                                       uint8_t generation_matches,
                                       float yaw_error_rad,
                                       float pitch_error_rad)
{
    if(!armed || !upper_fire_requested)return 0;
    if(!alignment_gate_enabled)return 1;
    return generation_matches && ShootGateAligned(yaw_error_rad,pitch_error_rad);
}

#endif
