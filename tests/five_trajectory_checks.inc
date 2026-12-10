static FiveMIT_State trajectory_center(void)
{
    FiveMIT_State x={0};
    for (unsigned i=0;i<5;++i) {
        x.raw_rad[i]=workspace_center_raw(i);
        x.software_deg[i]=(x.raw_rad[i]-g_joint_reference_config[i].zero_rad)/
            .01745329251994329577;
    }
    return x;
}
static void trajectory_stage(FiveTrajectory_State *mode,const FiveMIT_State *x,
                              float displacement,float velocity,float acceleration,uint32_t at)
{
    for (unsigned d=0;d<3;++d) {
        for (unsigned i=0;i<5;++i) {
            const float value=d==0 ? (float)x->software_deg[i]+(i==0 ? displacement : 0) :
                i==0 ? (d==1 ? velocity : acceleration) : 0;
            assert(FiveTrajectory_Set(mode,i,d,value));
        }
    }
    assert(FiveTrajectory_Append(mode,at));
}
static void test_common_progress_mode(void)
{
    static FiveTrajectory_State mode;
    FiveMIT_State x=trajectory_center();
    FiveTrajectory_Program program=g_five_trajectory_common_default,decoded;
    uint8_t bytes[44];FiveTrajectory_EncodeProgram(bytes,&program);
    FiveTrajectory_DecodeProgram(&decoded,bytes);
    assert(!memcmp(&program,&decoded,sizeof program) && FiveTrajectory_ValidateProgram(&decoded));
    assert(FiveTrajectory_ProgramHash(&program)!=2166136261U);
    program.velocity_rad_s=NAN;
    assert(!FiveTrajectory_BeginProgram(&mode,2,&program));
    program=g_five_trajectory_common_default;
    FiveTrajectory_Point point={.at_ms=2};
    for (unsigned i=0;i<5;++i) { point.position_deg[i]=(float)x.software_deg[i];x.velocity_rad_s[i]=.007f; }
    assert(FiveTrajectory_BeginProgram(&mode,2,&program));
    assert(FiveTrajectory_AppendPoint(&mode,&point));
    point.at_ms=14212;
    assert(FiveTrajectory_AppendPoint(&mode,&point));
    assert(FiveTrajectory_PrepareStart(&mode,&x) && FiveTrajectory_Start(&mode,UINT32_MAX-4));
    FiveMIT_Reference previous,sample;
    assert(FiveTrajectory_Sample(&mode,0,&previous));
    for (unsigned i=0;i<5;++i) { assert(previous.velocity_rad_s[i]==.007f); }
    for (uint32_t ms=2;ms<=14212;ms+=2) {
        assert(FiveTrajectory_Sample(&mode,ms,&sample));
        for (unsigned i=0;i<5;++i) {
            const FiveTrajectory_Limit limit=g_five_trajectory_limits[i];
            assert(isfinite(sample.position_deg[i]) && fabsf(sample.velocity_rad_s[i])<=limit.velocity_rad_s);
            assert(fabsf(sample.acceleration_rad_s2[i])<=limit.acceleration_rad_s2);
            assert(fabsf(sample.acceleration_rad_s2[i]-previous.acceleration_rad_s2[i])/.002<=limit.jerk_rad_s3+.002);
        }
        previous=sample;
    }
    for (unsigned i=0;i<5;++i) {
        assert(sample.position_deg[i]==(float)x.software_deg[i] && sample.velocity_rad_s[i]==0 &&
               sample.acceleration_rad_s2[i]==0);
    }
    FiveTrajectory_Cancel(&mode);
    assert(FiveTrajectory_Begin(&mode,1));point.at_ms=1000;
    assert(FiveTrajectory_AppendPoint(&mode,&point) && FiveTrajectory_PrepareStart(&mode,&x));
    assert(FiveTrajectory_Start(&mode,0));FiveTrajectory_Cancel(&mode);
    assert(FiveTrajectory_BeginProgram(&mode,2,&program));point.at_ms=2;
    assert(FiveTrajectory_AppendPoint(&mode,&point));point.at_ms=14212;
    assert(FiveTrajectory_AppendPoint(&mode,&point) && FiveTrajectory_PrepareStart(&mode,&x));
    FiveTrajectory_Cancel(&mode);
}
static void test_csv_completion_observer_reentry(void)
{
    static FiveTrajectory_State mode;
    FiveMIT_State x=trajectory_center();
    const FiveTrajectory_Program program={.kind=FIVE_TRAJECTORY_CSV_RESET,.cycles=1};
    FiveMIT_Reference reference;bool finished=false;
    for (unsigned round=0;round<2;++round) {
        assert(FiveTrajectory_BeginProgram(&mode,2,&program));
        FiveTrajectory_Point point={.at_ms=2};
        for (unsigned i=0;i<5;++i) { point.position_deg[i]=(float)x.software_deg[i]; }
        assert(FiveTrajectory_AppendPoint(&mode,&point));point.at_ms=202;
        assert(FiveTrajectory_AppendPoint(&mode,&point) &&
               FiveTrajectory_PrepareStart(&mode,&x) && FiveTrajectory_Start(&mode,0));
        if (!round) {
            for (unsigned i=0;i<5;++i) { x.velocity_rad_s[i]=.08f; }
            for (uint32_t ms=2;ms<=100;ms+=2) {
                assert(FiveTrajectory_Tick(&mode,ms,&x,&reference,&finished));
                assert(FiveTrajectory_StatusNow(&mode).stage==FIVE_CSV_SETTLE && !finished);
            }
            memset(x.velocity_rad_s,0,sizeof x.velocity_rad_s);
        } else {
            /* Same live engine reused after cancel/prepare: no old filter state. */
            const FiveMIT_State original=x;
            assert(FiveTrajectory_Tick(&mode,2,&x,&reference,&finished));
            assert(FiveTrajectory_StatusNow(&mode).stage==FIVE_CSV_HOLD);
            assert(FiveTrajectory_Tick(&mode,1002,&x,&reference,&finished));
            assert(FiveTrajectory_StatusNow(&mode).stage==FIVE_CSV_PLAY);
            assert(!memcmp(&original,&x,sizeof x)); /* Observer never edits control feedback. */
        }
        FiveTrajectory_Cancel(&mode);
    }
}
static void test_trajectory_mode(void)
{
    test_common_progress_mode();
    test_csv_completion_observer_reentry();
    static FiveTrajectory_State mode; /* Same bounded/static storage as MCU. */
    FiveMIT_State x=trajectory_center();
    FiveMIT_Reference r,before,after,saved_ref;
    const FiveTrajectory_Point template_first={.at_ms=2000,.position_deg={131,-1,19,116,14}};
    FiveTrajectory_Point template_next=template_first,relative;
    template_next.at_ms=2400;template_next.position_deg[0]+=2.f;
    template_next.velocity_rad_s[0]=.01f;template_next.acceleration_rad_s2[0]=.002f;
    assert(FiveTrajectory_RelativePoint(&relative,&template_next,&template_first,x.software_deg));
    for (unsigned i=0;i<5;++i) {
        assert(fabs(relative.position_deg[i]-(x.software_deg[i]+(i ? 0 : 2)))<1e-4);
        assert(relative.velocity_rad_s[i]==template_next.velocity_rad_s[i] &&
               relative.acceleration_rad_s2[i]==template_next.acceleration_rad_s2[i]);
    }
    assert(relative.at_ms==2400);
    FiveTrajectory_Point unchanged=relative;
    double invalid_origin[5]={NAN,0,0,0,0};
    assert(!FiveTrajectory_RelativePoint(&relative,&template_next,&template_first,invalid_origin) &&
           !memcmp(&relative,&unchanged,sizeof relative));
    assert(!FiveTrajectory_Sample(&mode,0,&r));
    assert(!FiveTrajectory_Begin(&mode,0) &&
           !FiveTrajectory_Begin(&mode,FIVE_TRAJECTORY_CAPACITY+1));
    assert(FiveTrajectory_Begin(&mode,3));
    assert(!FiveTrajectory_Set(&mode,5,0,0) && !FiveTrajectory_Set(&mode,0,3,0));
    assert(!FiveTrajectory_Set(&mode,0,0,NAN));
    assert(!FiveTrajectory_Append(&mode,500) && !FiveTrajectory_Start(&mode,0) &&
           !FiveTrajectory_PrepareStart(&mode,&x));
    trajectory_stage(&mode,&x,.5f,.01f,.004f,500);
    trajectory_stage(&mode,&x,1.f,.01f,-.003f,1000);
    trajectory_stage(&mode,&x,1.5f,0,0,1500);
    const uint32_t start=UINT32_MAX-1000;
    assert(FiveTrajectory_PrepareStart(&mode,&x));
    assert(FiveTrajectory_Start(&mode,start));
    const FiveTrajectory_Status status=FiveTrajectory_StatusNow(&mode);
    assert(status.active && !status.uploading && status.count==3 && status.duration_ms==1500);
    assert(status.start_ms==start && status.checksum!=0);
    static FiveTrajectory_State bundled;
    assert(FiveTrajectory_Begin(&bundled,3));
    for (unsigned n=0;n<3;++n) {
        FiveTrajectory_Point point={.at_ms=500U*(n+1)};
        for (unsigned i=0;i<5;++i) {
            point.position_deg[i]=(float)x.software_deg[i]+(i==0 ? .5f*(n+1) : 0.f);
        }
        point.velocity_rad_s[0]=n<2 ? .01f : 0.f;
        point.acceleration_rad_s2[0]=n==0 ? .004f : n==1 ? -.003f : 0.f;
        const FiveTrajectory_Status previous=FiveTrajectory_StatusNow(&bundled);
        FiveTrajectory_Point invalid=point;invalid.acceleration_rad_s2[4]=NAN;
        assert(!FiveTrajectory_AppendPoint(&bundled,&invalid));
        if (n==2) {
            invalid=point;invalid.velocity_rad_s[0]=.01f;
            assert(!FiveTrajectory_AppendPoint(&bundled,&invalid));
        }
        const FiveTrajectory_Status rejected=FiveTrajectory_StatusNow(&bundled);
        assert(rejected.count==previous.count && rejected.checksum==previous.checksum &&
               rejected.duration_ms==previous.duration_ms);
        assert(FiveTrajectory_AppendPoint(&bundled,&point));
    }
    assert(FiveTrajectory_PrepareStart(&bundled,&x) && FiveTrajectory_Start(&bundled,start));
    const FiveTrajectory_Status bundle=FiveTrajectory_StatusNow(&bundled);
    assert(bundle.checksum==status.checksum && !memcmp(bundle.knot_ms,status.knot_ms,sizeof bundle.knot_ms));
    for (uint32_t tick=0;tick<=1500;++tick) {
        assert(FiveTrajectory_Sample(&mode,tick,&r) && FiveTrajectory_Sample(&bundled,tick,&before));
        for (unsigned i=0;i<5;++i) {
            assert(r.position_deg[i]==before.position_deg[i] &&
                   r.velocity_rad_s[i]==before.velocity_rad_s[i] &&
                   r.acceleration_rad_s2[i]==before.acceleration_rad_s2[i]);
        }
    }
    assert(!FiveTrajectory_Begin(&mode,1) && !FiveTrajectory_Set(&mode,0,0,0));
    assert(FiveTrajectory_Sample(&mode,0,&r));
    for (unsigned i=0;i<5;++i) {
        assert(r.position_deg[i]==status.origin_deg[i]);
        assert(r.velocity_rad_s[i]==0 && r.acceleration_rad_s2[i]==0);
    }
    for (unsigned knot=500;knot<=1000;knot+=500) {
        assert(FiveTrajectory_Sample(&mode,knot-1,&before));
        assert(FiveTrajectory_Sample(&mode,knot,&r));
        assert(FiveTrajectory_Sample(&mode,knot+1,&after));
        assert(r.velocity_rad_s[0]==.01f); /* Not a rest-to-rest segment restart. */
        assert(fabsf(before.velocity_rad_s[0]-after.velocity_rad_s[0])<.0001f);
        assert(r.acceleration_rad_s2[0]==(knot==500 ? .004f : -.003f));
        /* Common q/v/a, finite jerk on both sides, no stop at the knot. */
        FiveMIT_Reference left2,right2;
        assert(FiveTrajectory_Sample(&mode,knot-2,&left2));
        assert(FiveTrajectory_Sample(&mode,knot+2,&right2));
        assert(fabsf(before.acceleration_rad_s2[0]-r.acceleration_rad_s2[0])<
            .75f*fabsf(left2.acceleration_rad_s2[0]-r.acceleration_rad_s2[0])+1e-8f);
        assert(fabsf(after.acceleration_rad_s2[0]-r.acceleration_rad_s2[0])<
            .75f*fabsf(right2.acceleration_rad_s2[0]-r.acceleration_rad_s2[0])+1e-8f);
        assert(fabs((after.position_deg[0]-before.position_deg[0])*.0174532925199433/.002-
            r.velocity_rad_s[0])<g_five_trajectory_limits[0].jerk_rad_s3*1e-6/6+1e-8);
    }
    assert(FiveTrajectory_Sample(&mode,1500,&r));
    assert(FiveTrajectory_Sample(&mode,UINT32_MAX,&after));
    assert(!memcmp(&r,&after,sizeof r) && r.velocity_rad_s[0]==0 &&
           r.acceleration_rad_s2[0]==0);
    FiveTrajectory_Cancel(&mode);memcpy(&saved_ref,&r,sizeof r);
    assert(!FiveTrajectory_Sample(&mode,100,&r) && !memcmp(&r,&saved_ref,sizeof r));
    assert(FiveTrajectory_Begin(&mode,3));
    trajectory_stage(&mode,&x,0,0,0,1000);
    assert(!FiveTrajectory_Append(&mode,1000) && !FiveTrajectory_Append(&mode,120001));
    for (unsigned d=0;d<3;++d) {
        for (unsigned i=0;i<5;++i) {
            assert(FiveTrajectory_Set(&mode,i,d,d==0 ? (float)x.software_deg[i] :
                d==1 && i==0 ? 1000.f : 0));
        }
    }
    assert(!FiveTrajectory_Append(&mode,2000) && FiveTrajectory_StatusNow(&mode).count==1);
    float q[5],g[5];
    for (unsigned i=0;i<5;++i) {
        q[i]=(float)((x.software_deg[i]+g_five_mit_hw[i].cad_offset_deg)*.0174532925199433);
        r.position_deg[i]=x.software_deg[i];r.velocity_rad_s[i]=r.acceleration_rad_s2[i]=0;
    }
    r.velocity_rad_s[0]=.01f;
    assert(FiveSupport_GravityModel(q,(float)(x.software_deg[2]*.0174532925199433),g));
    FiveMIT_Output out,saved;
    assert(FiveMIT_SampleReferenceFeedback(&r,1,&x,g,&out));
    float nominal[5],bending[5],friction;
    assert(FiveDynamics_GravityLoad(q,nominal,bending));
    assert(FiveMIT_ActiveFrictionTorque(0,.01f,nominal[0],bending[0],&friction));
    assert(friction>0);
    assert(fabsf(out.motor[0].torque_ff_nm-g[0]-friction)<1e-6f);
    for (unsigned i=0;i<5;++i) {
        assert(out.motor[i].kp==g_five_mit_tracking[i].kp &&
               out.motor[i].kd==g_five_mit_tracking[i].kd);
    }
    /* Every axis/direction: SAME ordinary-Move/Ruckig law, F exactly once.
     * Opposite measured velocity must not reverse its feedforward direction. */
    for (unsigned axis=0;axis<5;++axis) {
        for (int sign=-1;sign<=1;++sign) {
            for (unsigned i=0;i<5;++i) {
                r.velocity_rad_s[i]=i==axis ? sign*.08f : 0;
                x.velocity_rad_s[i]=-sign*.01f;
            }
            assert(FiveMIT_SampleReferenceFeedback(&r,1,&x,g,&out));
            float dynamic[5];
            assert(FiveDynamics_Inverse(q,x.velocity_rad_s,r.acceleration_rad_s2,dynamic));
            for (unsigned i=0;i<5;++i) {
                assert(FiveMIT_ActiveFrictionTorque(i,r.velocity_rad_s[i],
                    nominal[i],bending[i],&friction));
                assert(fabsf(out.motor[i].torque_ff_nm-dynamic[i]-g[i]+nominal[i]-friction)<2e-6f);
                assert(out.motor[i].kp==g_five_mit_tracking[i].kp &&
                       out.motor[i].kd==g_five_mit_tracking[i].kd);
                if (i!=axis || !sign) { assert(friction==0); }
                else { assert(sign*friction>0); }
            }
        }
    }
    /* Including F in the unchanged total budget rejects the whole batch. */
    memset(x.velocity_rad_s,0,sizeof x.velocity_rad_s);
    memset(r.velocity_rad_s,0,sizeof r.velocity_rad_s);
    r.velocity_rad_s[0]=.08f;
    float stressed[5];memcpy(stressed,g,sizeof stressed);
    stressed[0]=g_five_mit_tracking[0].max_nm-.08f*g_five_mit_tracking[0].kd-.01f;
    memcpy(&saved,&out,sizeof saved);
    assert(!FiveMIT_SampleReferenceFeedback(&r,1,&x,stressed,&out) &&
           !memcmp(&out,&saved,sizeof out));
    memcpy(&saved,&out,sizeof saved);r.velocity_rad_s[0]=INFINITY;
    assert(!FiveMIT_SampleReferenceFeedback(&r,1,&x,g,&out) && !memcmp(&out,&saved,sizeof out));
    /* A timing request is a minimum, not permission to exceed v/a/j. */
    FiveTrajectory_Cancel(&mode);
    assert(FiveTrajectory_Begin(&mode,1));
    trajectory_stage(&mode,&x,15,0,0,100);
    assert(FiveTrajectory_PrepareStart(&mode,&x));
    assert(FiveTrajectory_Start(&mode,0));
    const FiveTrajectory_Status retimed=FiveTrajectory_StatusNow(&mode);
    assert(retimed.duration_ms>100 && retimed.duration_ms%2==0);
    FiveMIT_Reference previous;
    assert(FiveTrajectory_Sample(&mode,0,&previous));
    for (uint32_t ms=2;ms<=retimed.duration_ms;ms+=2) {
        assert(FiveTrajectory_Sample(&mode,ms,&r));
        for (unsigned i=0;i<5;++i) {
            const FiveTrajectory_Limit limit=g_five_trajectory_limits[i];
            assert(fabs(r.velocity_rad_s[i])<=limit.velocity_rad_s+1e-6);
            assert(fabs(r.acceleration_rad_s2[i])<=limit.acceleration_rad_s2+1e-6);
            assert(fabs(r.acceleration_rad_s2[i]-previous.acceleration_rad_s2[i])<=
                limit.jerk_rad_s3*.002+1e-6);
        }
        previous=r;
    }
    FiveTrajectory_Cancel(&mode);
}
static void trajectory_control_stage(const FiveMIT_State *x,float displacement,uint32_t at)
{
    for (unsigned d=0;d<3;++d) {
        for (unsigned i=0;i<5;++i) {
            assert(FiveControl_TrajectorySet(i,d,d==0 ?
                (float)x->software_deg[i]+(i==2 ? displacement : 0) : 0)==BSP_CAN_OK);
        }
    }
    assert(FiveControl_TrajectoryAppend(at)==BSP_CAN_OK);
}
static void test_trajectory_control(void)
{
    test_trajectory_mode();
    DM_Motor_t *motors[5];five_setup(motors);
    assert(FiveControl_Init(motors,test_tick));
    assert(FiveControl_TrajectoryBegin(2)==BSP_CAN_NOT_READY);
    for (unsigned i=0;i<5;++i) { plant_sample(i,1); }
    FiveControl_Tick(test_tick+=2);
    const FiveControl_Status *s=FiveControl_StatusNow();
    assert(FiveControl_Drag()==BSP_CAN_OK);FiveControl_Tick(test_tick+=2);
    FiveMIT_State x=trajectory_center();
    assert(FiveControl_TrajectoryBegin(2)==BSP_CAN_OK);
    trajectory_control_stage(&x,.2f,1000);
    assert(s->phase==FIVE_DRAG && !FiveControl_TrajectoryStatus().active);
    FiveControl_Release();
    assert(FiveControl_TrajectoryStart()!=BSP_CAN_OK && !s->fault);
    assert(FiveControl_TrajectoryBegin(2)==BSP_CAN_OK);
    trajectory_control_stage(&x,.2f,1000);trajectory_control_stage(&x,.4f,2000);
    assert(FiveControl_TrajectoryStart()==BSP_CAN_INVALID_ARG);
    assert(s->phase==FIVE_DRAG && !s->fault && !FiveControl_TrajectoryStatus().active);
    assert(FiveControl_TrajectoryBegin(2)==BSP_CAN_OK);
    trajectory_control_stage(&x,4.f,1000);trajectory_control_stage(&x,8.f,2000);
    assert(FiveControl_TrajectoryStart()==BSP_CAN_OK);
    assert(FiveControl_TrajectoryStart()==BSP_CAN_NOT_READY);
    for (unsigned k=0;k<1000;++k) {
        for (unsigned i=0;i<5;++i) { plant_sample(i,1); }
        FiveControl_Tick(test_tick+=2);
        assert(!s->fault && !s->limited && s->submitted==31);
        assert(s->phase==(k==999 ? FIVE_POSITION : FIVE_MOTION));
        for (unsigned i=1;i<=5;++i) {
            const unsigned kp=((motor_last_mit[i][3]&15U)<<8 | motor_last_mit[i][4]);
            const unsigned kd=((unsigned)motor_last_mit[i][5]<<4 | motor_last_mit[i][6]>>4);
            const unsigned expected_kp=(unsigned)(g_five_mit_tracking[i-1].kp/500.f*4095.f);
            const unsigned expected_kd=(unsigned)(g_five_mit_tracking[i-1].kd/5.f*4095.f);
            assert(kp<=expected_kp && kd<=expected_kd);
            if (k>=49) { assert(kp==expected_kp && kd==expected_kd); }
        }
    }
    assert(FiveControl_KeyPress()==BSP_CAN_OK);FiveControl_Tick(test_tick+=2);
    assert(s->phase==FIVE_DRAG && !FiveControl_TrajectoryStatus().active);
    assert_gravity_frames(s,31); /* Native active gains must not leak into drag. */
    assert(FiveControl_TrajectoryBegin(1)==BSP_CAN_OK);
    assert(FiveControl_Impedance()==BSP_CAN_OK);FiveControl_Tick(test_tick+=2);
    assert(s->phase==FIVE_IMPEDANCE && !FiveControl_TrajectoryStatus().uploading);
    FiveControl_Release();FiveControl_Tick(test_tick+=2);
    assert(FiveControl_TrajectoryBegin(1)==BSP_CAN_OK);
    trajectory_control_stage(&x,8.f,2000);
    assert(FiveControl_TrajectoryStart()==BSP_CAN_OK);
    plant_sample(0,0);FiveControl_Tick(test_tick+=2);
    assert(s->phase==FIVE_DEGRADED && s->fault && !FiveControl_TrajectoryStatus().active);
    assert_gravity_frames(s,30);
    for (unsigned i=1;i<=5;++i) { assert(!motor_enable_calls[i] && !motor_disable_calls[i]); }
    puts("PASS: five-axis Ruckig through-states, feedback/hold, KEY/session/fault exits; no enable");
}

static void lookaround_tick(const float raw[5])
{
    for (unsigned i=0;i<5;++i) { plant_sample_at(i,1,raw[i]); }
    FiveControl_Tick(test_tick+=2);
    (void)LookaroundTask_Run(false);
}
static void test_lookaround_task(void)
{
    DM_Motor_t *motors[5];five_setup(motors);
    assert(FiveControl_Init(motors,test_tick));
    float raw[5];
    const float anchor[]={131,-1,19,116,14};
    for (unsigned i=0;i<5;++i) {
        raw[i]=g_joint_reference_config[i].zero_rad+anchor[i]*.0174532925199433f;
    }
    for (unsigned k=0;k<FIVE_TRAJECTORY_RUCKIG_CAPACITY;++k) {
        lookaround_fixture[k]=(FiveTrajectory_Point){.at_ms=(k+1)*500};
        memcpy(lookaround_fixture[k].position_deg,anchor,sizeof anchor);
    }
    const FiveControl_Status *s=FiveControl_StatusNow();
    lookaround_tick(raw);
    assert(s->phase==FIVE_IDLE && !FiveControl_LocalTrajectoryOwned());
    assert(LookaroundTask_Run(true)==BSP_CAN_OK);
    lookaround_tick(raw);
    assert(s->phase==FIVE_DRAG);
    lookaround_loaded=false;
    assert(LookaroundTask_Run(true)==BSP_CAN_NOT_READY && !FiveControl_LocalTrajectoryOwned());
    lookaround_loaded=true;
    raw[0]+=.1f; /* Beyond the removed 3-degree window: use the captured origin. */
    lookaround_tick(raw);
    assert(LookaroundTask_Run(true)==BSP_CAN_OK);
    for (unsigned i=0;i<=FIVE_TRAJECTORY_RUCKIG_CAPACITY;++i) { lookaround_tick(raw); }
    assert(FiveControl_LocalTrajectoryOwned());
    lookaround_tick(raw);
    assert(s->phase==FIVE_MOTION && !s->fault);
    assert(LookaroundTask_Run(true)==BSP_CAN_OK);
    lookaround_tick(raw);
    assert(s->phase==FIVE_IDLE);
    raw[0]-=.1f;
    lookaround_tick(raw);
    assert(LookaroundTask_Run(true)==BSP_CAN_OK);
    lookaround_tick(raw);
    assert(s->phase==FIVE_DRAG);
    assert(FiveControl_TrajectoryBegin(1)==BSP_CAN_OK);
    assert(LookaroundTask_Run(true)==BSP_CAN_NOT_READY);
    FiveControl_Release();
    assert(LookaroundTask_Run(true)==BSP_CAN_OK);
    FiveControl_Release(); /* USB disconnect must not cancel local preparation. */
    assert(FiveControl_TrajectoryStart()==BSP_CAN_NOT_READY);
    assert(!FiveControl_TrajectoryStatus().uploading);
    for (unsigned i=0;i<=FIVE_TRAJECTORY_RUCKIG_CAPACITY;++i) { lookaround_tick(raw); }
    assert(FiveControl_LocalTrajectoryOwned());
    lookaround_tick(raw);
    assert(s->phase==FIVE_MOTION && !s->fault);
    FiveControl_Release();
    for (unsigned i=0;i<8010;++i) { lookaround_tick(raw); assert(!s->fault); }
    assert(s->phase==FIVE_IDLE && !FiveControl_LocalTrajectoryOwned());
    assert_gravity_frames(s,31);
    /* New KEY preset uses the SAME common-progress Mode as active upload.
     * This fixture checks ownership/cancel, not physical tracking. */
    lookaround_program=g_five_trajectory_common_default;
    lookaround_count=2;
    const float common_anchor[]={129.85205f,7.134474f,8.379635f,116.737907f,4.294864f};
    for (unsigned i=0;i<5;++i) {
        raw[i]=g_joint_reference_config[i].zero_rad+common_anchor[i]*.0174532925199433f;
    }
    lookaround_fixture[0]=(FiveTrajectory_Point){.at_ms=2};
    memcpy(lookaround_fixture[0].position_deg,common_anchor,sizeof common_anchor);
    lookaround_fixture[1]=lookaround_fixture[0];lookaround_fixture[1].at_ms=14212;
    assert(LookaroundTask_Run(true)==BSP_CAN_OK);lookaround_tick(raw);
    assert(s->phase==FIVE_DRAG);
    assert(LookaroundTask_Run(true)==BSP_CAN_OK);
    for (unsigned i=0;i<5;++i) { lookaround_tick(raw); }
    assert(s->phase==FIVE_MOTION && FiveControl_LocalTrajectoryOwned() && !s->fault);
    assert(LookaroundTask_Run(true)==BSP_CAN_OK);lookaround_tick(raw);
    assert(s->phase==FIVE_IDLE && !FiveControl_LocalTrajectoryOwned());
    /* Expanded preset takes the actual FiveControl/KEY lifecycle, not only
     * the host bridge. Constant optimized spans isolate hold/time ownership. */
    lookaround_program=(FiveTrajectory_Program){.kind=FIVE_TRAJECTORY_CSV_RESET,.cycles=1};
    lookaround_count=FIVE_TRAJECTORY_CAPACITY;
    for (unsigned k=0;k<lookaround_count;++k) {
        lookaround_fixture[k]=(FiveTrajectory_Point){.at_ms=2+20*k};
    }
    assert(LookaroundTask_Run(true)==BSP_CAN_OK);lookaround_tick(raw);
    assert(s->phase==FIVE_DRAG);
    assert(LookaroundTask_Run(true)==BSP_CAN_OK);
    for (unsigned k=0;k<515;++k) { lookaround_tick(raw);assert(!s->fault); }
    assert(s->phase==FIVE_MOTION && FiveControl_LocalTrajectoryOwned());
    for (unsigned k=0;k<501;++k) { lookaround_tick(raw);assert(!s->fault); }
    assert(s->phase==FIVE_MOTION && FiveControl_LocalTrajectoryOwned());
    /* The encoded "zero" velocity is half an LSB, so RESET is not exactly
     * 2ms. Let its bounded brake finish, without pretending v0 was zero. */
    for (unsigned k=0;k<6000 && FiveControl_LocalTrajectoryOwned();++k) {
        lookaround_tick(raw);assert(!s->fault);
    }
    assert(!FiveControl_LocalTrajectoryOwned());
    /* Local completion cancels after the owner tick; the public phase is
     * published on the following owner tick, exactly as for old presets. */
    lookaround_tick(raw);
    assert(s->phase==FIVE_IDLE && !FiveControl_LocalTrajectoryOwned());
    lookaround_program=(FiveTrajectory_Program){0};lookaround_count=FIVE_TRAJECTORY_RUCKIG_CAPACITY;
    for (unsigned k=0;k<FIVE_TRAJECTORY_RUCKIG_CAPACITY;++k) {
        lookaround_fixture[k]=(FiveTrajectory_Point){.at_ms=(k+1)*500};
        memcpy(lookaround_fixture[k].position_deg,anchor,sizeof anchor);
    }
    assert(LookaroundTask_Run(true)==BSP_CAN_OK);
    lookaround_tick(raw);
    /* Relative playback retains normal travel checks: no endpoint clipping. */
    const float original_raw=raw[0];
    raw[0]=g_joint_reference_config[0].observed_upper_rad-1.1f*.0174532925199433f;
    lookaround_fixture[1].position_deg[0]+=2.f;
    lookaround_tick(raw);
    assert(LookaroundTask_Run(true)==BSP_CAN_OK);
    for (unsigned i=0;i<=FIVE_TRAJECTORY_RUCKIG_CAPACITY+1;++i) { lookaround_tick(raw); }
    assert(s->phase==FIVE_DRAG && !FiveControl_LocalTrajectoryOwned() && !s->fault);
    raw[0]=original_raw;lookaround_fixture[1].position_deg[0]-=2.f;
    lookaround_tick(raw);
    assert(LookaroundTask_Run(true)==BSP_CAN_OK);
    for (unsigned i=0;i<=FIVE_TRAJECTORY_RUCKIG_CAPACITY+1;++i) { lookaround_tick(raw); }
    assert(s->phase==FIVE_MOTION && LookaroundTask_Run(true)==BSP_CAN_OK);
    lookaround_tick(raw);
    assert(s->phase==FIVE_IDLE && !FiveControl_LocalTrajectoryOwned());
    assert_gravity_frames(s,31);
    assert(LookaroundTask_Run(true)==BSP_CAN_OK);
    lookaround_tick(raw);
    assert(LookaroundTask_Run(true)==BSP_CAN_OK);
    for (unsigned i=0;i<=FIVE_TRAJECTORY_RUCKIG_CAPACITY+1;++i) { lookaround_tick(raw); }
    assert(s->phase==FIVE_MOTION);
    plant_sample_at(0,0,raw[0]);
    FiveControl_Tick(test_tick+=2);
    (void)LookaroundTask_Run(false);
    assert(s->phase==FIVE_DEGRADED && s->fault && !FiveControl_LocalTrajectoryOwned());
    assert_gravity_frames(s,30);
    for (unsigned i=1;i<=5;++i) { assert(!motor_enable_calls[i] && !motor_disable_calls[i]); }
    puts("PASS: one local KEY action, no session takeover, normal/cancel IDLE and fault exit");
}
