#include <assert.h>
#include <math.h>
#include "timed_rate_history.h"

int main(void) {
    TimedRateHistory history={0};
    TimedRateHistoryPush(&history,1000U,1.0f);
    TimedRateHistoryPush(&history,2000U,2.0f);
    TimedRateHistoryPush(&history,3000U,3.0f);
    float angle=0.0f,rate_delta=0.0f;
    assert(TimedRateHistoryDelta(&history,1500U,3500U,20000U,
                                 &angle,&rate_delta));
    assert(fabsf(angle-0.004875f)<1e-7f);
    assert(fabsf(rate_delta-1.5f)<1e-7f);
    assert(!TimedRateHistoryDelta(&history,0U,3500U,20000U,&angle,&rate_delta));
    assert(!TimedRateHistoryDelta(&history,1500U,30000U,20000U,
                                  &angle,&rate_delta));
    return 0;
}
