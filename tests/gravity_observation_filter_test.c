#include <math.h>
#include <stdio.h>
#include "../gimbal/modules/algorithm/gravity_observation_filter.h"

static float angle_error_deg(const float v[3], float theta)
{
    const float expected_x = -sinf(theta);
    const float expected_z = cosf(theta);
    const float cross = v[0] * expected_z - v[2] * expected_x;
    const float dot = v[0] * expected_x + v[2] * expected_z;
    return fabsf(atan2f(cross, dot)) * 57.295779513f;
}

int main(void)
{
    const float dt = .001f, tau = .08f, rate = .5f, g = 9.81f;
    const float gyro[3] = {0.0f, rate, 0.0f};
    float corrected[3] = {0.0f, 0.0f, g};
    float old_lpf[3] = {0.0f, 0.0f, g};
    float max_corrected_error = 0.0f, max_old_error = 0.0f;
    for (int i = 1; i <= 2000; ++i)
    {
        const float theta = i * dt * rate;
        const float raw[3] = {-g * sinf(theta), 0.0f, g * cosf(theta)};
        const float residual = GravityObservationFilter(corrected, gyro, raw,
                                                          dt, tau, 1);
        const float alpha = dt / (tau + dt);
        for (int j = 0; j < 3; ++j)
            old_lpf[j] += alpha * (raw[j] - old_lpf[j]);
        const float error = angle_error_deg(corrected, theta);
        if (error > max_corrected_error) max_corrected_error = error;
        if (i > 500)
        {
            const float old_error = angle_error_deg(old_lpf, theta);
            if (old_error > max_old_error) max_old_error = old_error;
        }
        if (residual > 0.00001f) return 1;
    }
    printf("continuous pitch: old LPF max %.4f deg, transported LPF max %.6f deg\n",
           max_old_error, max_corrected_error);
    if (max_old_error < 2.0f || max_corrected_error > 0.01f) return 2;

    /* A fixed sensor with a large alternating vibration must remain close to
     * the same gravity direction; no motion-induced compensation is invented. */
    const float still[3] = {0.0f, 0.0f, 0.0f};
    float filtered[3] = {0.0f, 0.0f, g};
    for (int i = 0; i < 2000; ++i)
    {
        const float raw[3] = {(i & 1) ? 2.7f : -2.7f, 0.0f, g};
        GravityObservationFilter(filtered, still, raw, dt, tau, 1);
    }
    const float still_error = fabsf(atan2f(filtered[0], filtered[2])) * 57.295779513f;
    printf("stationary vibration: tilt %.5f deg\n", still_error);
    return still_error < 0.2f ? 0 : 3;
}
