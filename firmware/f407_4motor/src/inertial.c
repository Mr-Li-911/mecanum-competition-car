#include "inertial.h"
#include "imu_mount.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

static float dot(const float *a,const float *b) {
    return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}
static void cross(float *c,const float *a,const float *b) {
    c[0]=a[1]*b[2]-a[2]*b[1];
    c[1]=a[2]*b[0]-a[0]*b[2];
    c[2]=a[0]*b[1]-a[1]*b[0];
}
static bool normal(float *dest,const float *a) {
    float n=sqrtf(dot(a,a));
    if (!(n>0.01f && n<20000)) return false;
    for(int i=0;i<3;i++) dest[i]=a[i]/n;
    return true;
}
static bool gravity(const float *a) {
    float g=sqrtf(dot(a,a));
    return g>=7400 && g<=9000;
}
static bool horizontal(float *dest,const float *v,const float *up) {
    float d=dot(v,up), tmp[3];
    for(int i=0;i<3;i++) tmp[i]=v[i]-d*up[i];
    return normal(dest,tmp);
}

bool inertial_mount(mounting_t *out,const float level[3],const float raised[3]) {
    mounting_t m;
    float n[3];
    if(!gravity(level)||!gravity(raised)||!normal(m.up,level)||!normal(n,raised)) return false;
    float c=dot(n,m.up);
    /* Accept 5..30 deg. Below 8 deg is a bench fallback for installations
       that cannot be raised further; prefer 10..15 deg for best accuracy. */
    if(c<0.866025f || c>0.996195f || !horizontal(m.forward,n,m.up)) return false;
    *out=m;
    return true;
}

void inertial_zero(inertial_t *s) {
    s->x=s->y=s->vx=s->vy=s->ax=s->ay=s->yaw=s->rate=0;
    s->tracking=false;
}

void inertial_begin(inertial_t *s) {
    s->leg_ms=s->quiet_ms=0;
    s->vx=s->vy=s->trim_x=s->trim_y=0;
    s->tracking=true;
}

bool inertial_level(inertial_t *s,const mounting_t *m,const float level[3],const float bias[3]) {
    inertial_t next={0};
    s->ready=false;
    if(!gravity(level)||!normal(next.up,level)||!(dot(m->up,next.up)>0.9962f) ||
       !(fabsf(dot(m->up,m->up)-1)<0.001f && fabsf(dot(m->forward,m->forward)-1)<0.001f &&
         fabsf(dot(m->up,m->forward))<0.001f)) return false;
    if(!horizontal(next.mount.forward,m->forward,next.up)) return false;
    for(int i=0;i<3;i++) {
        if(!(fabsf(bias[i])<=IMU_GYRO_BIAS_LIMIT)) return false;
        next.mount.up[i]=next.up[i]; next.bias[i]=bias[i];
    }
    next.gravity=sqrtf(dot(level,level));
    next.ready=true;
    *s=next;
    return true;
}

bool inertial_restore(inertial_t *s,const mounting_t *m,float gravity,const float bias[3]) {
    inertial_t next={0};
    float up[3],nu,nf;
    if(!s) return false;
    s->ready=false;
    if(!m || !bias || !isfinite(gravity) || gravity<7400.0f || gravity>9000.0f) return false;
    nu=sqrtf(dot(m->up,m->up));
    nf=sqrtf(dot(m->forward,m->forward));
    if(!isfinite(nu) || !isfinite(nf) || fabsf(nu-1.0f)>0.001f || fabsf(nf-1.0f)>0.001f)
        return false;
    if(!normal(up,m->up) || !horizontal(next.mount.forward,m->forward,up)) return false;
    for(int i=0;i<3;i++) {
        if(!isfinite(bias[i]) || fabsf(bias[i])>IMU_GYRO_BIAS_LIMIT) return false;
        next.mount.up[i]=up[i];
        next.up[i]=up[i];
        next.bias[i]=bias[i];
    }
    next.gravity=gravity;
    next.ready=true;
    *s=next;
    return true;
}

bool inertial_relevel(mounting_t *out,const mounting_t *saved,const float gravity[3]) {
    float old_up[3],up[3],forward[3],nu,nf,mag,d;
    if(!out || !saved || !gravity) return false;
    nu=sqrtf(dot(saved->up,saved->up));
    nf=sqrtf(dot(saved->forward,saved->forward));
    if(!isfinite(nu) || !isfinite(nf) || fabsf(nu-1.0f)>0.001f || fabsf(nf-1.0f)>0.001f)
        return false;
    if(!normal(old_up,saved->up)) return false;
    mag=sqrtf(dot(gravity,gravity));
    if(!isfinite(mag) || mag<7400.0f || mag>9000.0f) return false;
    for(int i=0;i<3;i++) up[i]=gravity[i]/mag;
    if(dot(old_up,up)<0.996195f) return false; /* More than about 5 degrees away. */
    d=dot(saved->forward,up);
    for(int i=0;i<3;i++) forward[i]=saved->forward[i]-d*up[i];
    if(!normal(forward,forward)) return false;
    for(int i=0;i<3;i++) {
        out->up[i]=up[i];
        out->forward[i]=forward[i];
    }
    return true;
}

bool inertial_step(inertial_t *s,const int16_t raw[6],unsigned ms,bool neutral) {
    if(!s->ready || !ms || ms>35) return s->ready=false;
    if(!memcmp(s->last,raw,sizeof s->last)) s->repeated_ms+=ms;
    else s->repeated_ms=0;
    memcpy(s->last,raw,sizeof s->last);
    if(s->repeated_ms>=150) return s->ready=false;
    float a[3],w[3],du[3],front[3],left[3],dt=ms*.001f;
    for(int i=0;i<3;i++) {
        if(abs(raw[i])>32000 || abs(raw[i+3])>32000) return s->ready=false;
        a[i]=raw[i]/s->gravity;
        w[i]=(raw[i+3]-s->bias[i])*(0.01745329252f/65.5f);
    }
    /* Propagate world up in sensor coordinates. Do not treat acceleration
       during a drive as a tilt measurement. */
    cross(du,s->up,w);
    for(int i=0;i<3;i++) s->up[i]+=du[i]*dt;
    if(!normal(s->up,s->up)||dot(s->up,s->mount.up)<0.978f||
       !horizontal(front,s->mount.forward,s->up)) return s->ready=false;
    cross(left,s->up,front);
    s->rate=dot(w,s->up)*57.2957795f;
    float mid=(s->yaw+0.5f*s->rate*dt)*0.01745329252f;
    s->yaw+=s->rate*dt;
    s->ax=dot(a,front)*9806.65f; s->ay=dot(a,left)*9806.65f;
    float gx=cosf(mid)*s->ax-sinf(mid)*s->ay;
    float gy=sinf(mid)*s->ax+cosf(mid)*s->ay;
    /* Never zero velocity during a commanded constant-speed segment.
       Only a released command AND quiet inertial samples qualify. */
    bool quiet=neutral && dot(w,w)<0.0006f && fabsf(dot(a,a)-1)<0.05f &&
               s->ax*s->ax+s->ay*s->ay<180.0f*180.0f;
    s->quiet_ms=quiet ? (s->quiet_ms>=1000 ? 1000 : s->quiet_ms+ms) : 0;
    if(s->quiet_ms>=260) {
        if(s->tracking) {
            /* Constant residual acceleration would create a linear
               velocity error. Both ends of a measured leg are at rest. */
            s->trim_x=s->vx*s->leg_ms*.0005f;
            s->trim_y=s->vy*s->leg_ms*.0005f;
            s->x-=s->trim_x; s->y-=s->trim_y;
            s->tracking=false;
        }
        s->vx=s->vy=0;
        for(int i=0;i<3;i++) {
            s->up[i]+=.025f*(a[i]-s->up[i]);
            s->bias[i]+=.003f*(raw[i+3]-s->bias[i]);
        }
        normal(s->up,s->up);
    } else {
        if(s->tracking) s->leg_ms+=ms;
        s->x+=dt*(s->vx+.5f*gx*dt); s->y+=dt*(s->vy+.5f*gy*dt);
        s->vx+=gx*dt; s->vy+=gy*dt;
    }
    if(fabsf(s->vx)>2000 || fabsf(s->vy)>2000 || fabsf(s->x)>50000 ||
       fabsf(s->y)>50000 || fabsf(s->yaw)>36000) return s->ready=false;
    return true;
}
