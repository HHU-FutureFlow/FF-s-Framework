#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "../gimbal/application/cmd/shoot_gate_logic.h"

int main(void)
{
    assert(ShootGateArmed(3U,2U));
    assert(!ShootGateArmed(3U,3U));
    assert(!ShootGateArmed(2U,2U));

    const float degree = 0.0174532925199f;
    assert(ShootGateAligned(0.60f*degree,0.79f*degree));
    assert(!ShootGateAligned(0.60f*degree,0.81f*degree));
    assert(ShootGateAligned(6.28318530718f-0.50f*degree,0.0f));
    assert(!ShootGateAligned(1.0f*degree,0.0f));
    assert(!ShootGateAligned(NAN,0.0f));
    assert(ShootGateMayFeed(1U,1U,1U,1U,0.01f,0.01f));
    assert(!ShootGateMayFeed(1U,0U,1U,1U,0.01f,0.01f));
    assert(!ShootGateMayFeed(1U,1U,1U,0U,0.01f,0.01f));
    assert(!ShootGateMayFeed(0U,1U,1U,1U,0.01f,0.01f));
    assert(ShootGateMayFeed(1U,1U,0U,0U,NAN,NAN));

    puts("shoot_gate_test: PASS");
    return 0;
}
