#ifndef GRAVITY_OBSERVATION_FILTER_H
#define GRAVITY_OBSERVATION_FILTER_H

/* Transport the previous body-frame acceleration into the current IMU frame
 * before smoothing. For a world-fixed gravity vector, dg_body/dt = -omega x g.
 * A second-order step is sufficient at the 1 kHz INS rate and avoids trig. */
static inline void GravityObservationPredict(const float previous[3],
                                             const float gyro[3], float dt,
                                             float predicted[3])
{
    const float c0 = previous[1] * gyro[2] - previous[2] * gyro[1];
    const float c1 = previous[2] * gyro[0] - previous[0] * gyro[2];
    const float c2 = previous[0] * gyro[1] - previous[1] * gyro[0];
    const float d0 = c1 * gyro[2] - c2 * gyro[1];
    const float d1 = c2 * gyro[0] - c0 * gyro[2];
    const float d2 = c0 * gyro[1] - c1 * gyro[0];
    const float half_dt2 = 0.5f * dt * dt;
    predicted[0] = previous[0] + dt * c0 + half_dt2 * d0;
    predicted[1] = previous[1] + dt * c1 + half_dt2 * d1;
    predicted[2] = previous[2] + dt * c2 + half_dt2 * d2;
}

static inline float GravityObservationFilter(float filtered[3],
                                             const float gyro[3],
                                             const float raw[3], float dt,
                                             float tau, int initialized)
{
    if (!initialized)
    {
        filtered[0] = raw[0];
        filtered[1] = raw[1];
        filtered[2] = raw[2];
        return 0.0f;
    }
    float predicted[3];
    GravityObservationPredict(filtered, gyro, dt, predicted);
    const float e0 = raw[0] - predicted[0];
    const float e1 = raw[1] - predicted[1];
    const float e2 = raw[2] - predicted[2];
    const float alpha = dt / (dt + tau);
    filtered[0] = predicted[0] + alpha * e0;
    filtered[1] = predicted[1] + alpha * e1;
    filtered[2] = predicted[2] + alpha * e2;
    return e0 * e0 + e1 * e1 + e2 * e2;
}

#endif
