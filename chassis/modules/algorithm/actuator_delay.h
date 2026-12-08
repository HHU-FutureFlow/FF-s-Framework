#ifndef ACTUATOR_DELAY_H
#define ACTUATOR_DELAY_H
#include <stdint.h>

/* Nominal acceleration after known feedforward loads have been subtracted.
 * Input delay is modeled separately from measurement transport/age. */
#define ACTUATOR_HISTORY 64U
typedef struct {
    double time_s;
    double issue_time_s[ACTUATOR_HISTORY];
    float acceleration[ACTUATOR_HISTORY];
    uint32_t count;
    double overwritten_time_s;
    float overwritten_acceleration;
} ActuatorHistory;

static inline float ActuatorInputAt(const ActuatorHistory *h, double issue_time)
{
    const uint32_t n = h->count < ACTUATOR_HISTORY ? h->count : ACTUATOR_HISTORY;
    for (uint32_t i = 0U; i < n; ++i) {
        const uint32_t index = (h->count - 1U - i) % ACTUATOR_HISTORY;
        if (h->issue_time_s[index] <= issue_time)
            return h->acceleration[index];
    }
    return 0.0f; /* Before controller activation there was no commanded input. */
}

static inline void ActuatorRemember(ActuatorHistory *h, float acceleration)
{
    const uint32_t index = h->count % ACTUATOR_HISTORY;
    h->overwritten_time_s=h->issue_time_s[index];
    h->overwritten_acceleration=h->acceleration[index];
    h->issue_time_s[index] = h->time_s;
    h->acceleration[index] = acceleration;
    ++h->count;
}

/* Cancel only the most recent attempted enqueue, preserving even the oldest
 * ring entry that the attempt temporarily overwrote. */
static inline void ActuatorForgetLast(ActuatorHistory *h)
{
    const unsigned index=(h->count-1U)%ACTUATOR_HISTORY;
    h->issue_time_s[index]=h->overwritten_time_s;
    h->acceleration[index]=h->overwritten_acceleration;
    --h->count;
}

static inline void ActuatorPredict(const ActuatorHistory *h, float delay_s,
                                  float disturbance, float damping,
                                  float *theta, float *omega)
{
    /* Integrate queued, already-issued commands to the instant when the new
     * command will act. Never assume the new command acted in the past. */
    float t = 0.0f;
    while (t < delay_s) {
        float step = delay_s - t;
        if (step > .001f) step = .001f;
        const float input = ActuatorInputAt(h, h->time_s + t + .5f * step - delay_s);
        const float a = input + disturbance - damping * *omega;
        *theta += *omega * step + .5f * a * step * step;
        *omega += a * step;
        t += step;
    }
}
#endif
