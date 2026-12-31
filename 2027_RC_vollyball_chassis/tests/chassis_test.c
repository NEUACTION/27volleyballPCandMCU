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

/* 从就绪或到达状态接受下一目标，模拟车轮航向响应和轮向反馈量化。 */
static void follow_yaw(float x, float y, float yaw)
{
    move(x,y);
    assert(chassis.state == CH_RUN && chassis.cycles == 1U);
    assert(chassis.target_x == x && chassis.target_y == y);
    /* 在接受目标后注入里程计偏航，后续仅靠模拟轮反馈闭环复位。 */
    assert(chassis.yaw_rad == 0.0f);
    chassis.yaw_rad = yaw;
    for (int t=0; t<4100 && chassis.state==CH_RUN; ++t) {
        for (int i=0; i<4; ++i) {
            ChWheel g = chassis.out[i];
            assert(fabsf(g.rps) <= CHASSIS_MAX_RPS);
            if (yaw == 0.0f && chassis.yaw_cmd_rad_s == 0.0f) {
                float speed = fabsf(g.rps) * CHASSIS_DIAMETER_MM * 3.14159265f;
                assert(speed <= CHASSIS_MAX_MM_S + 0.01f);
            }
            float diff = g.deg - a[i].deg;
            assert(fabsf(diff) <= 90.01f);
            if (fabsf(diff)>5.01f) zero_speed();
            a[i].deg += fmaxf(-1.0f, fminf(1.0f, diff));
            a[i].deg = truncf(a[i].deg*10)/10;
            a[i].rps = truncf(g.rps*1000)/1000;
        }
        ChassisStep(a, true, true, true);
        assert(fabsf(chassis.yaw_cmd_rad_s) <= CHASSIS_YAW_MAX_RAD_S);
        if (t == 0 && yaw != 0.0f) {
            assert(chassis.state == CH_RUN);
            assert(chassis.yaw_cmd_rad_s * yaw < 0.0f);
        }
    }
    assert(chassis.state==CH_DONE && !chassis.parking);
    const float axis[4] = {15,-15,15,-15};
    for (int i=0; i<4; ++i) {
        assert(fabsf(remainderf(chassis.out[i].deg-axis[i],180.0f)) < 0.01f);
        assert(fabsf(chassis.out[i].deg-a[i].deg) <= 5.0f);
    }
    assert(fabsf(chassis.yaw_error_rad) <= CHASSIS_YAW_TOL_DEG * 0.017453293f);
    assert(chassis.yaw_cmd_rad_s == 0.0f);
    assert(hypotf(x-chassis.x_mm,y-chassis.y_mm)<=CHASSIS_TOL_MM);
    zero_speed();
    printf("goal %.0f %.0f  estimated %.1f %.1f\n",x,y,chassis.x_mm,chassis.y_mm);
}

static void follow(float x, float y)
{
    follow_yaw(x,y,0.0f);
}

static void simulate(float x, float y)
{
    prepare();
    follow(x,y);
}

#if RUN_MODE == CHASSIS_TEST
/* 模拟上电就绪、手动目标和手动停车。 */
static void test_startup(void)
{
    uint32_t now = UINT32_MAX - 1200U;
    chassis_cmd = (ChCommand){.enable=1};
    a[1].rps = CHASSIS_STOP_RPS + 0.01f;
    for (int i=0; i<50; i++,now+=5) {
        ChassisStep(a,true,true,true);
        assert(chassis.state==CH_PREPARE);
        zero_speed();
    }
    a[1].rps = 0;
    for (int i=0; i<20; i++,now+=5) ChassisStep(a,true,true,true);
    assert(chassis.state==CH_READY);
    assert(!chassis_cmd.go);

    chassis_cmd.x_mm=0; chassis_cmd.y_mm=100; chassis_cmd.go=1;
    ChassisStep(a,true,true,true);
    assert(chassis.state==CH_RUN && chassis.target_y==100);
    ChassisTestStop();
    assert(chassis.state==CH_READY && chassis_cmd.x_mm==0 && chassis_cmd.y_mm==0);
    zero_speed();
    ChassisStep(a,true,true,true);
    assert(chassis.state==CH_READY);

    chassis_cmd.x_mm=100; chassis_cmd.y_mm=0; chassis_cmd.go=1;
    ChassisStep(a,true,true,true);
    assert(chassis.state==CH_RUN && chassis.target_x==100);
    ChassisFault(CH_FEEDBACK);
    ChassisStep(a,true,true,true);
    assert(chassis.state==CH_FAULT && chassis.fault==CH_FEEDBACK);
    zero_speed();
}
#endif

int main(void)
{
    printf("CHASSIS_PID_MODE=%u\n", (unsigned)CHASSIS_PID_MODE);
#if RUN_MODE == CHASSIS_TEST
    test_startup();
#endif
    for(int i=-1;i<=1;i++) for(int j=-1;j<=1;j++)
        simulate(i*707.0f,j*707.0f);
    simulate(1000,500);
    simulate(1500,0);
    /* 不重新使能，连续接受短程反向和斜向目标。 */
    follow(-60,0);
    follow(0,80);
    follow(30,-40);
    follow(6,0);
    follow(0,0);
    follow_yaw(0,0,0.25f);
    follow_yaw(0,0,-0.25f);
    follow_yaw(500,0,0.08f);
    follow_yaw(0,-500,-0.08f);
    follow_yaw(300,400,0.12f);
    prepare(); move(0,0);
    /* 跨过整圈时按最短角纠偏，禁用后立即清零。 */
    chassis.yaw_rad = 6.2f;
    ChassisStep(a,true,true,true);
    assert(chassis.yaw_cmd_rad_s > 0.0f);
    chassis_cmd.enable = 0;
    ChassisStep(a,true,true,true);
    assert(chassis.state == CH_OFF && chassis.yaw_cmd_rad_s == 0.0f);
    zero_speed();
    prepare(); move(0,0);
    chassis.yaw_rad = 0.1f;
    for (int i=0;i<405;++i) ChassisStep(a,true,true,true);
    assert(chassis.fault==CH_STALLED);
    zero_speed();
    assert(chassis.yaw_cmd_rad_s==0.0f);
    ChWheel g[4];
    /* 从复位位置向右、左、前、后平移，独立检查车轮航向和轮向正负。 */
    const ChWheel reset[4] = {0};
    const float directions[4][2] = {{100,0},{-100,0},{0,100},{0,-100}};
    const float angles[2][4] = {{15,-15,15,-15},{-75,75,-75,75}};
    const int signs[2][4] = {{1,-1,1,-1},{1,1,1,1}};
    for (int d=0; d<4; ++d) {
        assert(ChassisInverse(directions[d][0],directions[d][1],0,reset,g));
        for (int i=0; i<4; ++i) {
            assert(fabsf(g[i].deg-angles[d/2][i]) < 0.01f);
            assert(g[i].rps*signs[d/2][i]*(d%2 ? -1 : 1) > 0);
        }
        float x,y,wz;
        ChassisForward(g,&x,&y,&wz);
        assert(fabsf(x-directions[d][0])<0.01f && fabsf(y-directions[d][1])<0.01f && fabsf(wz)<0.001f);
    }
    /* 顺时针时前轮向右、后轮向左，右侧轮后退、左侧轮前进。 */
    const float zeroDeg[4] = {-165,-15,-165,-15};
    assert(ChassisInverse(0,0,0.1f,reset,g));
    for (int i=0; i<4; ++i) {
        float angle = (zeroDeg[i]-g[i].deg)*0.017453293f;
        float rollingRps = -g[i].rps; /* 四轮统一反向映射 */
        assert(rollingRps*cosf(angle)*(i<2 ? -1 : 1) > 0);
        assert(rollingRps*sinf(angle)*((i==1 || i==2) ? -1 : 1) > 0);
    }
    /* 车头顺时针转 90°，车体前进应沿起步坐标系 +X。 */
    prepare(); move(100,0);
    chassis.yaw_rad = 1.57079633f;
    assert(ChassisInverse(0,100,0,reset,a));
    ChassisStep(a,true,true,true);
    assert(fabsf(chassis.x_mm-100*CHASSIS_DT)<0.001f && fabsf(chassis.y_mm)<0.001f);
    assert(chassis.yaw_cmd_rad_s < 0);
    memset(a,0,sizeof a);
    /* 1 号轮跨越方向角边界时只转 2°，多圈反馈下也保持就近反转。 */
    a[0].deg = 16;
    assert(ChassisInverse(-100,-1.7455f,0,a,g));
    assert(fabsf(g[0].deg-14)<0.01f);
    a[0].deg = 735;
    assert(ChassisInverse(100,0,0,a,g));
    assert(g[0].deg==735 && g[0].rps>0);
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
    prepare(); move(CHASSIS_MAX_TRAVEL_MM + 1.0f,0);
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
    /* 先停稳再调整航向，单轮未对正时不能报到位，反馈中断要停车。 */
    prepare(); move(0,0);
    /* move 已执行第 1 周期，先推进到第 19 周期。 */
    for (int i=2;i<20;i++) ChassisStep(a,true,true,true);
    assert(!chassis.parking && chassis.out[0].deg==0);
    ChassisStep(a,true,true,true);
    assert(chassis.parking && chassis.out[0].deg==15);
    for (int i=0;i<3;i++) a[i].deg=chassis.out[i].deg;
    for (int i=0;i<40;i++) {
        ChassisStep(a,true,true,true);
        zero_speed();
        assert(chassis.state==CH_RUN && chassis.parking);
    }
    ChassisStep(a,false,true,true);
    assert(chassis.fault==CH_FEEDBACK && !chassis.parking);
    zero_speed();
    puts("PASS");
}
