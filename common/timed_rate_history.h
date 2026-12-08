#ifndef TIMED_RATE_HISTORY_H
#define TIMED_RATE_HISTORY_H

#include <stdint.h>

/* Short causal history for a locally measured angular rate.  It is used only
 * to bridge the age of a remote physical-state sample; it is not a heading
 * estimator and must never be integrated indefinitely. */
#define TIMED_RATE_HISTORY_CAPACITY 32U

typedef struct {
    uint32_t time_us;
    float rate_rad_s;
} TimedRateSample;

typedef struct {
    TimedRateSample sample[TIMED_RATE_HISTORY_CAPACITY];
    uint8_t write;
    uint8_t count;
} TimedRateHistory;

static inline void TimedRateHistoryPush(TimedRateHistory *history,
                                        uint32_t time_us,float rate_rad_s) {
    if(history->count) {
        const uint8_t previous=(uint8_t)((history->write+
            TIMED_RATE_HISTORY_CAPACITY-1U)%TIMED_RATE_HISTORY_CAPACITY);
        if((int32_t)(time_us-history->sample[previous].time_us)<=0)return;
    }
    history->sample[history->write]=(TimedRateSample){time_us,rate_rad_s};
    history->write=(uint8_t)((history->write+1U)%TIMED_RATE_HISTORY_CAPACITY);
    if(history->count<TIMED_RATE_HISTORY_CAPACITY)history->count++;
}

static inline TimedRateSample TimedRateHistoryAt(const TimedRateHistory *history,
                                                 uint8_t chronological_index) {
    const uint8_t oldest=(uint8_t)((history->write+
        TIMED_RATE_HISTORY_CAPACITY-history->count)%TIMED_RATE_HISTORY_CAPACITY);
    return history->sample[(oldest+chronological_index)%TIMED_RATE_HISTORY_CAPACITY];
}

static inline float TimedRateInterpolate(TimedRateSample a,TimedRateSample b,
                                         uint32_t time_us) {
    const uint32_t span=b.time_us-a.time_us;
    if(!span)return b.rate_rad_s;
    const float u=(uint32_t)(time_us-a.time_us)/(float)span;
    return a.rate_rad_s+u*(b.rate_rad_s-a.rate_rad_s);
}

static inline int TimedRateHistoryDelta(const TimedRateHistory *history,
        uint32_t from_us,uint32_t to_us,uint32_t maximum_span_us,
        float *angle_delta_rad,float *rate_delta_rad_s) {
    if(!history || history->count<2U || (int32_t)(to_us-from_us)<0 ||
       (uint32_t)(to_us-from_us)>maximum_span_us)return 0;
    const TimedRateSample oldest=TimedRateHistoryAt(history,0);
    const TimedRateSample newest=TimedRateHistoryAt(history,history->count-1U);
    if((int32_t)(from_us-oldest.time_us)<0 ||
       ((int32_t)(to_us-newest.time_us)>0 &&
        (uint32_t)(to_us-newest.time_us)>maximum_span_us))return 0;

    float from_rate=oldest.rate_rad_s,to_rate=newest.rate_rad_s;
    float integral=0.0f;
    uint32_t cursor=from_us;
    float cursor_rate=oldest.rate_rad_s;
    for(uint8_t i=0;i+1U<history->count;i++) {
        const TimedRateSample a=TimedRateHistoryAt(history,i);
        const TimedRateSample b=TimedRateHistoryAt(history,i+1U);
        if((int32_t)(from_us-a.time_us)>=0 && (int32_t)(b.time_us-from_us)>=0)
            from_rate=TimedRateInterpolate(a,b,from_us);
        if((int32_t)(to_us-a.time_us)>=0 && (int32_t)(b.time_us-to_us)>=0)
            to_rate=TimedRateInterpolate(a,b,to_us);
    }
    if((int32_t)(from_us-newest.time_us)>=0)from_rate=newest.rate_rad_s;
    if((int32_t)(to_us-newest.time_us)>=0)to_rate=newest.rate_rad_s;
    cursor_rate=from_rate;
    for(uint8_t i=0;i<history->count;i++) {
        const TimedRateSample point=TimedRateHistoryAt(history,i);
        if((int32_t)(point.time_us-cursor)<=0)continue;
        if((int32_t)(point.time_us-to_us)>=0)break;
        const float dt=(uint32_t)(point.time_us-cursor)*1e-6f;
        integral+=0.5f*(cursor_rate+point.rate_rad_s)*dt;
        cursor=point.time_us;cursor_rate=point.rate_rad_s;
    }
    if((int32_t)(to_us-cursor)>0)
        integral+=0.5f*(cursor_rate+to_rate)*(uint32_t)(to_us-cursor)*1e-6f;
    if(angle_delta_rad)*angle_delta_rad=integral;
    if(rate_delta_rad_s)*rate_delta_rad_s=to_rate-from_rate;
    return 1;
}

#endif
