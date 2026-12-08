#ifndef GIMBAL_GEOMETRY_H
#define GIMBAL_GEOMETRY_H
#include <math.h>
#include <stdint.h>

typedef struct { float x,y,z; } GVec3;
typedef struct { float w,x,y,z; } GQuat;
typedef struct { float position,velocity,acceleration; } GAxis;
typedef struct { GAxis yaw,pitch; } GAim;
typedef struct { GVec3 position,velocity,acceleration; } GDirection;

static inline GVec3 gv(float x,float y,float z) { return (GVec3){x,y,z}; }
static inline GVec3 gadd(GVec3 a,GVec3 b) { return gv(a.x+b.x,a.y+b.y,a.z+b.z); }
static inline GVec3 gscale(GVec3 a,float s) { return gv(a.x*s,a.y*s,a.z*s); }
static inline GVec3 gcross(GVec3 a,GVec3 b) {
    return gv(a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x);
}
static inline GQuat gconj(GQuat q) { return (GQuat){q.w,-q.x,-q.y,-q.z}; }
static inline GQuat gmul(GQuat a,GQuat b) {
    return (GQuat){a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
      a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
      a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
      a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}
static inline GQuat gunit(GQuat q) {
    float s=1.0f/sqrtf(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z);
    return (GQuat){q.w*s,q.x*s,q.y*s,q.z*s};
}
static inline GVec3 grot(GQuat q,GVec3 v) {
    GVec3 t=gscale(gcross(gv(q.x,q.y,q.z),v),2);
    return gadd(v,gadd(gscale(t,q.w),gcross(gv(q.x,q.y,q.z),t)));
}
static inline GQuat grotvec(GVec3 v) {
    float a=sqrtf(v.x*v.x+v.y*v.y+v.z*v.z);
    float s=a>1e-6f?sinf(.5f*a)/a:.5f;
    return gunit((GQuat){cosf(.5f*a),v.x*s,v.y*s,v.z*s});
}
static inline GVec3 grotation_vector(GQuat q) {
    q=gunit(q);
    if(q.w<0)q=(GQuat){-q.w,-q.x,-q.y,-q.z};
    float n=sqrtf(q.x*q.x+q.y*q.y+q.z*q.z);
    float s=n>1e-6f?2*atan2f(n,q.w)/n:2;
    return gv(q.x*s,q.y*s,q.z*s);
}
static inline GQuat gadvance(GQuat q,GVec3 omega,float dt) {
    return gunit(gmul(q,grotvec(gscale(omega,dt))));
}
static inline GQuat gjoints(float yaw,float pitch) {
    return gmul(grotvec(gv(0,0,yaw)),grotvec(gv(0,-pitch,0)));
}
static inline float gnear(float angle,float reference) {
    return reference+remainderf(angle-reference,6.28318530718f);
}
static inline GAxis gaxis_at(GAxis a,float dt) {
    a.position+=a.velocity*dt+.5f*a.acceleration*dt*dt;
    a.velocity+=a.acceleration*dt;return a;
}
static inline GAim gaim_at(GAim a,float dt) {
    a.yaw=gaxis_at(a.yaw,dt);a.pitch=gaxis_at(a.pitch,dt);return a;
}
static inline GDirection gaim_direction(GAim a) {
    float y=a.yaw.position,p=a.pitch.position,cy=cosf(y),sy=sinf(y),cp=cosf(p),sp=sinf(p);
    GVec3 d=gv(cp*cy,cp*sy,sp),dy=gv(-cp*sy,cp*cy,0),dp=gv(-sp*cy,-sp*sy,cp);
    GVec3 dyy=gv(-cp*cy,-cp*sy,0),dyp=gv(sp*sy,-sp*cy,0),dpp=gscale(d,-1);
    GDirection r={d,gadd(gscale(dy,a.yaw.velocity),gscale(dp,a.pitch.velocity)),
      gadd(gadd(gscale(dy,a.yaw.acceleration),gscale(dp,a.pitch.acceleration)),
      gadd(gadd(gscale(dyy,a.yaw.velocity*a.yaw.velocity),
                gscale(dyp,2*a.yaw.velocity*a.pitch.velocity)),
                gscale(dpp,a.pitch.velocity*a.pitch.velocity)))};
    return r;
}
static inline GDirection gdirection_in_frame(GDirection d,GQuat world_from_frame,
                                             GVec3 omega_frame,GVec3 alpha_frame) {
    GQuat inv=gconj(world_from_frame);
    GVec3 p=grot(inv,d.position),v=grot(inv,d.velocity),a=grot(inv,d.acceleration);
    GDirection r={p,gadd(v,gscale(gcross(omega_frame,p),-1)),
      gadd(gadd(a,gscale(gcross(omega_frame,v),-2)),
      gadd(gscale(gcross(alpha_frame,p),-1),gcross(omega_frame,gcross(omega_frame,p))))};
    return r;
}
static inline GAxis gatan_axis(float x,float z,float vx,float vz,float ax,float az) {
    float n=x*x+z*z,c=x*vz-z*vx,d=x*vx+z*vz;
    return (GAxis){atan2f(z,x),c/n,(x*az-z*ax)/n-2*c*d/(n*n)};
}
/* False only at the yaw singularity: a vertical aim has no defined yaw. */
static inline int gjoint_reference(GDirection body,GAim *out) {
    GVec3 p=body.position,v=body.velocity,a=body.acceleration;
    float r2=p.x*p.x+p.y*p.y;
    if(!(r2>=1e-8f) || !isfinite(r2))return 0;
    float r=sqrtf(r2),rd=(p.x*v.x+p.y*v.y)/r;
    float rdd=(v.x*v.x+v.y*v.y+p.x*a.x+p.y*a.y-rd*rd)/r;
    out->yaw=gatan_axis(p.x,p.y,v.x,v.y,a.x,a.y);
    out->pitch=gatan_axis(r,p.z,rd,v.z,rdd,a.z);
    return isfinite(out->yaw.position) && isfinite(out->yaw.velocity) &&
        isfinite(out->yaw.acceleration) && isfinite(out->pitch.position) &&
        isfinite(out->pitch.velocity) && isfinite(out->pitch.acceleration);
}
/* Remove the measured pitch-joint motion, then solve in the yaw-link frame.
 * Using atan2(z,x) in the current muzzle plane is wrong while yaw is acquiring
 * the target: lateral yaw error would spuriously demand a large pitch change. */
static inline GAxis gpitch_reference(GDirection local,GAxis measured_joint) {
    GDirection yaw_link=gdirection_in_frame(local,gjoints(0,-measured_joint.position),
        gv(0,measured_joint.velocity,0),gv(0,measured_joint.acceleration,0));
    GAim reference;
    if(!gjoint_reference(yaw_link,&reference))
        return (GAxis){measured_joint.position,0,0}; /* vertical yaw singularity */
    return reference.pitch;
}
#endif
