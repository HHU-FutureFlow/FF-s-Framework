#ifndef TIMED_ENCODER_ESO_H
#define TIMED_ENCODER_ESO_H
#include <math.h>
#include "actuator_delay.h"

/* Exact constant-input transition of [position, velocity, residual load].
 * Negative dt rewinds an estimate to the encoder RX epoch; it does not
 * rewrite a measured curve or use a future measurement. */
static inline void TimedEsoTransition(float damping,float dt,float *e,float *g,float *h)
{
    const float x=damping*dt;
    *e=expf(-x);
    if(fabsf(x)<.001f) {
        *g=dt*(1-x*.5f+x*x/6-x*x*x/24);
        *h=dt*dt*(.5f-x/6+x*x/24-x*x*x/120);
    } else {
        *g=-expm1f(-x)/damping;
        *h=(dt-*g)/damping;
    }
}

static inline void TimedEsoMove(float state[3],const ActuatorHistory *history,
                               double from,double to,float delay,float damping)
{
    while(fabs(to-from)>1e-9) {
        double interval=to-from;
        float dt=(float)interval;
        if(dt>.001f)dt=.001f;
        if(dt<-.001f)dt=-.001f;
        float e,g,h;
        TimedEsoTransition(damping,dt,&e,&g,&h);
        const float acceleration=ActuatorInputAt(history,from+.5f*dt-delay)+state[2];
        state[0]+=g*state[1]+h*acceleration;
        state[1]=e*state[1]+g*acceleration;
        if(fabs(interval)<=.0010000001)from=to;
        else from+=dt;
    }
}

/* Discrete output-injection gain: eigenvalues of (I-L*C)*F are all
 * exp(-bandwidth*sample_dt), including the known viscous damping.
 * Unlike 3w/3w^2/w^3, these gains do not silently change pole meanings. */
static inline void TimedEsoGain(float damping,float bandwidth,float dt,float gain[3])
{
    float e,g,h;
    TimedEsoTransition(damping,dt,&e,&g,&h);
    const float rm1=expm1f(-bandwidth*dt);
    gain[0]=-expm1f((damping-3*bandwidth)*dt);
    gain[2]=(rm1*rm1*rm1)/((e-1)*h-g*g);
    gain[1]=((e-1)-gain[0]-3*rm1-h*gain[2])/g;
}
#endif
