/* Native test, keep outside EIDE source directories. */
#include "chassis.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static ChWheel a[4];

static void zero_speed(void)
{
    for (int i=0; i<4; ++i) assert(chassis.out[i].rps == 0);
}

static void prepare(void)
{
    memset(a, 0, sizeof a);
    chassis_cmd.enable = 0;
    ChassisStep(a, false, false, false);
    assert(chassis.state == CH_OFF);
    chassis_cmd.enable = 1;
    chassis_cmd.go = 1;
    for (int j=0; j<35; ++j) {
        ChassisStep(a, true, true, true);
        zero_speed();
    }
    assert(chassis.state == CH_READY && !chassis_cmd.go);
}

static void move(float x, float y)
{
    chassis_cmd.x_mm = x;
    chassis_cmd.y_mm = y;
    chassis_cmd.go = 1;
    ChassisStep(a, true, true, true);
}

static void simulate(float x, float y)
{
    prepare();
    move(x,y);
    for (int t=0; t<4100 && chassis.state==CH_RUN; ++t) {
        for (int i=0; i<4; ++i) {
            ChWheel g = chassis.out[i];
            assert(fabsf(g.rps) <= CHASSIS_MAX_RPS);
            float diff = g.deg - a[i].deg;
            assert(fabsf(diff) <= 90.01f);
            if (fabsf(diff)>5.01f) zero_speed();
            a[i].deg += fmaxf(-1.0f, fminf(1.0f, diff));
            a[i].deg = truncf(a[i].deg*10)/10;
            a[i].rps = truncf(g.rps*1000)/1000;
        }
        ChassisStep(a, true, true, true);
    }
    assert(chassis.state==CH_DONE);
    assert(hypotf(x-chassis.x_mm,y-chassis.y_mm)<=CHASSIS_TOL_MM);
    zero_speed();
    printf("goal %.0f %.0f  estimated %.1f %.1f\n",x,y,chassis.x_mm,chassis.y_mm);
}

int main(void)
{
    for(int i=-1;i<=1;i++) for(int j=-1;j<=1;j++)
        simulate(i*707.0f,j*707.0f);
    simulate(1000,500);
    simulate(1500,0);
    ChWheel g[4];
    a[0].deg = 149;
    assert(ChassisInverse(-100,-1.7455f,0,a,g));
    assert(fabsf(g[0].deg-151)<0.01f);
    a[0].deg = 690;
    assert(ChassisInverse(-100,0,0,a,g));
    assert(g[0].deg==690 && g[0].rps<0);
    float vx,vy,w;
    assert(ChassisInverse(30,-50,0,a,g));
    ChassisForward(g,&vx,&vy,&w);
    assert(fabsf(vx-30)<0.01f && fabsf(vy+50)<0.01f);
    if (CHASSIS_HALF_X_MM>0 && CHASSIS_HALF_Y_MM>0) {
        assert(ChassisInverse(10,20,0.1f,a,g));
        ChassisForward(g,&vx,&vy,&w);
        assert(fabsf(vx-10)<0.01f && fabsf(vy-20)<0.01f && fabsf(w-0.1f)<0.001f);
    } else assert(!ChassisInverse(0,0,1,a,g));
    prepare(); move(200,0);
    ChassisStep(a,false,true,true);
    assert(chassis.state==CH_FAULT && chassis.fault==CH_FEEDBACK);
    move(200,0);
    assert(chassis.state==CH_FAULT);
    zero_speed();
    prepare(); move(100,0);
    ChassisStep(a,true,true,false);
    assert(chassis.fault==CH_INTERLOCK);
    zero_speed();
    prepare(); move(NAN,0);
    assert(chassis.fault==CH_TARGET);
    prepare(); move(1501,0);
    assert(chassis.fault==CH_TARGET);
    prepare(); move(100,0);
    for(int i=0;i<4100;++i) ChassisStep(a,true,true,true);
    assert(chassis.fault==CH_STALLED);
    zero_speed();
    prepare(); move(100,0);
    chassis.cycles = 4000;
    ChassisStep(a,true,true,true);
    assert(chassis.fault==CH_TIMEOUT);
    zero_speed();
    puts("PASS");
}
