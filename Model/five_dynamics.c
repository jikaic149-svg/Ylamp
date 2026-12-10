#include "five_dynamics.h"
#include <math.h>
#include <stdint.h>
#include <string.h>

typedef struct { float x, y, z; } Vec;
typedef struct { Vec row[3]; } Mat;
typedef struct {
    Vec origin, com;
    Mat fixed, inertia;
    float mass, armature;
} Link;
#include "five_scene.inc"

static Vec add(Vec a, Vec b) { return (Vec){a.x+b.x,a.y+b.y,a.z+b.z}; }
static Vec scale(Vec a, float s) { return (Vec){a.x*s,a.y*s,a.z*s}; }
static float dot(Vec a, Vec b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
static Vec cross(Vec a, Vec b)
{
    return (Vec){a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};
}
static Vec rotate(const Mat *m, Vec v)
{
    return (Vec){dot(m->row[0],v),dot(m->row[1],v),dot(m->row[2],v)};
}
static Vec inverse_rotate(const Mat *m, Vec v)
{
    return add(add(scale(m->row[0],v.x),scale(m->row[1],v.y)),scale(m->row[2],v.z));
}
static Vec rigid_accel(Vec alpha, Vec omega, Vec r)
{
    return add(cross(alpha,r),cross(omega,cross(omega,r)));
}

static bool inverse(const float q[5],const float v[5],const float a[5],
                    float tau[5],float bending[5])
{
    if (!q || !v || !a || !tau) { return false; }
    Mat rotation[5];
    Vec force[5], moment[5], omega={0}, alpha={0}, acc={0,-9.81f,0};
    float result[5], bend[5];
    for (int i=0; i<5; ++i) {
        if (!isfinite(q[i]) || !isfinite(v[i]) || !isfinite(a[i])) { return false; }
        const Link *l=&links[i];
        const float c=cosf(q[i]), s=sinf(q[i]);
        for (int j=0; j<3; ++j) {  /* parent R child = fixed * Ry(-q) */
            const Vec r=l->fixed.row[j];
            rotation[i].row[j]=(Vec){r.x*c+r.z*s,r.y,-r.x*s+r.z*c};
        }
        acc=inverse_rotate(&rotation[i],add(acc,rigid_accel(alpha,omega,l->origin)));
        omega=inverse_rotate(&rotation[i],omega);
        const Vec rate={0,-v[i],0}, accel={0,-a[i],0};
        alpha=add(inverse_rotate(&rotation[i],alpha),add(accel,cross(omega,rate)));
        omega=add(omega,rate);
        force[i]=scale(add(acc,rigid_accel(alpha,omega,l->com)),l->mass);
        moment[i]=add(cross(l->com,force[i]),add(rotate(&l->inertia,alpha),
                          cross(omega,rotate(&l->inertia,omega))));
    }
    for (int i=4; i>=0; --i) {
        result[i]=-moment[i].y+links[i].armature*a[i];
        if (!isfinite(result[i])) { return false; }
        if (bending) {
            bend[i]=hypotf(moment[i].x,moment[i].z);
            if (!isfinite(bend[i])) { return false; }
        }
        if (i) {
            const Vec f=rotate(&rotation[i],force[i]);
            force[i-1]=add(force[i-1],f);
            moment[i-1]=add(moment[i-1],add(rotate(&rotation[i],moment[i]),cross(links[i].origin,f)));
        }
    }
    memcpy(tau,result,sizeof result);
    if (bending) { memcpy(bending,bend,sizeof bend); }
    return true;
}

bool FiveDynamics_Inverse(const float q[5],const float v[5],const float a[5],float tau[5])
{
    return inverse(q,v,a,tau,NULL);
}

bool FiveDynamics_GravityLoad(const float q[5],float tau[5],float bending[5])
{
    const float zero[5]={0};
    if (!bending) { return false; }
    return inverse(q,zero,zero,tau,bending);
}

bool FiveDynamics_GravityResidual(const float q[5],const float delta[5][4],float tau[5])
{
    if (!q || !delta || !tau) { return false; }
    Mat rotation[5];
    Vec force[5],moment[5],acc={0,-9.81f,0};
    float result[5];
    for (int i=0;i<5;++i) {
        if (!isfinite(q[i])) { return false; }
        for (int k=0;k<4;++k) {
            if (!isfinite(delta[i][k])) { return false; }
        }
        const float c=cosf(q[i]),s=sinf(q[i]);
        for (int j=0;j<3;++j) {
            const Vec r=links[i].fixed.row[j];
            rotation[i].row[j]=(Vec){r.x*c+r.z*s,r.y,-r.x*s+r.z*c};
        }
        acc=inverse_rotate(&rotation[i],acc);
        const Vec first_moment={delta[i][1],delta[i][2],delta[i][3]};
        force[i]=scale(acc,delta[i][0]);
        moment[i]=cross(first_moment,acc);
    }
    for (int i=4;i>=0;--i) {
        result[i]=-moment[i].y;
        if (!isfinite(result[i])) { return false; }
        if (i) {
            const Vec f=rotate(&rotation[i],force[i]);
            force[i-1]=add(force[i-1],f);
            moment[i-1]=add(moment[i-1],add(rotate(&rotation[i],moment[i]),cross(links[i].origin,f)));
        }
    }
    memcpy(tau,result,sizeof result);
    return true;
}

typedef struct { int link; Vec a, b; float radius; } Capsule;
/* Compact inner-core link capsules fitted from Ylamp URDF collision meshes [m].
 * link=-1 is base_link; link=0..4 are link_j1..link_j5. +Y points downward. */
static const Capsule self_capsules[7] = {
    {-1, {0.f, .032f, 0.f},          {0.f, .032f, 0.f},         .085f}, /* 0: base_disc */
    {-1, {0.f, .012f, 0.f},          {0.f, .048f, 0.f},         .036f}, /* 1: base_cyl */
    { 0, {0.f, -.025f, 0.f},         {0.f, -.055f, 0.f},        .028f}, /* 2: j1_body */
    { 1, {-.030f, .022f, .010f},     {-.140f, .016f, .016f},    .032f}, /* 3: j2_arm */
    { 2, {-.010f, .014f, .015f},     {-.045f, .024f, .060f},    .030f}, /* 4: j3_elbow */
    { 3, {-.005f, -.025f, .005f},    {-.012f, -.068f, .012f},   .028f}, /* 5: j4_wrist */
    { 4, {-.010f, .027f, -.045f},    {.006f, .006f, .015f},     .080f}, /* 6: j5_shade */
};
static const uint8_t self_pairs[9][2] = {
    {6,0}, {6,1}, {6,2}, {6,3},
    {5,0}, {5,1}, {5,2},
    {4,0}, {4,1}
};
static Vec sub_v(Vec a, Vec b) { return (Vec){a.x-b.x,a.y-b.y,a.z-b.z}; }
static float clamp01(float v) { return v<0.f ? 0.f : (v>1.f ? 1.f : v); }
static Mat mat_mul(const Mat *a, const Mat *b)
{
    Mat out;
    for (int i=0;i<3;++i) {
        const Vec r=a->row[i];
        out.row[i]=(Vec){
            r.x*b->row[0].x+r.y*b->row[1].x+r.z*b->row[2].x,
            r.x*b->row[0].y+r.y*b->row[1].y+r.z*b->row[2].y,
            r.x*b->row[0].z+r.y*b->row[1].z+r.z*b->row[2].z};
    }
    return out;
}
static float seg_seg_dist2(Vec p1, Vec q1, Vec p2, Vec q2)
{
    const Vec d1=sub_v(q1,p1), d2=sub_v(q2,p2), r=sub_v(p1,p2);
    const float a=dot(d1,d1), e=dot(d2,d2), f=dot(d2,r);
    float s=0.f, t=0.f;
    if (a<=1e-12f && e<=1e-12f) { return dot(r,r); }
    if (a<=1e-12f) {
        t=clamp01(f/e);
    } else {
        const float c=dot(d1,r);
        if (e<=1e-12f) {
            s=clamp01(-c/a);
        } else {
            const float b=dot(d1,d2), denom=a*e-b*b;
            s=denom>1e-12f ? clamp01((b*f-c*e)/denom) : 0.f;
            t=(b*s+f)/e;
            if (t<0.f) { t=0.f; s=clamp01(-c/a); }
            else if (t>1.f) { t=1.f; s=clamp01((b-c)/a); }
        }
    }
    const Vec diff=sub_v(add(p1,scale(d1,s)),add(p2,scale(d2,t)));
    return dot(diff,diff);
}
bool FiveDynamics_SelfCollisionClear(const float q[5])
{
    if (!q) { return false; }
    Mat R={{{1.f,0.f,0.f},{0.f,1.f,0.f},{0.f,0.f,1.f}}}, frame_r[5];
    Vec p={0.f,0.f,0.f}, frame_p[5];
    for (int i=0;i<5;++i) {
        if (!isfinite(q[i])) { return false; }
        p=add(p,rotate(&R,links[i].origin));
        const float c=cosf(q[i]), s=sinf(q[i]);
        Mat local;
        for (int j=0;j<3;++j) {
            const Vec r=links[i].fixed.row[j];
            local.row[j]=(Vec){r.x*c+r.z*s,r.y,-r.x*s+r.z*c};
        }
        R=mat_mul(&R,&local);
        frame_r[i]=R; frame_p[i]=p;
    }
    Vec wa[7], wb[7];
    for (int k=0;k<7;++k) {
        const int idx=self_capsules[k].link;
        if (idx<0) { wa[k]=self_capsules[k].a; wb[k]=self_capsules[k].b; }
        else {
            wa[k]=add(frame_p[idx],rotate(&frame_r[idx],self_capsules[k].a));
            wb[k]=add(frame_p[idx],rotate(&frame_r[idx],self_capsules[k].b));
        }
    }
    for (int k=0;k<9;++k) {
        const unsigned i=self_pairs[k][0], j=self_pairs[k][1];
        const float lim=self_capsules[i].radius+self_capsules[j].radius;
        if (seg_seg_dist2(wa[i],wb[i],wa[j],wb[j])<lim*lim) { return false; }
    }
    /* Table plane clearance (+Y is down; base bottom sits at y=+0.0587 m). */
    for (int k=4;k<=6;++k) {
        const float y_low=(wa[k].y>wb[k].y ? wa[k].y : wb[k].y)+self_capsules[k].radius;
        if (y_low>.058f) { return false; }
    }
    return true;
}
