#include "lookaround_store.h"
#include "lookaround.h"
#include "five_history.h"
#include "five_history_config.h"
#include "bsp_ospi.h"
#include "w25q64.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

FDCAN_HandleTypeDef hfdcan1,hfdcan2;
uint32_t test_ipsr,test_primask,test_tick;
static uint8_t nor[FIVE_HISTORY_BASE+FIVE_HISTORY_BYTES-FIVE_LOOKAROUND_BASE];
static uint32_t program_until,erase_until,erase_at;
static unsigned programs,erases;
static bool wel,fail;
uint32_t HAL_GetTick(void) { return test_tick; }
bool BSP_OSPI_Init(void) { return true; }
bool BSP_OSPI_Command(uint8_t op,uint32_t at,bool addressed,
                      const uint8_t *tx,uint8_t *rx,uint16_t length)
{
    if (erase_until && test_tick>=erase_until) {
        memset(nor+erase_at-FIVE_LOOKAROUND_BASE,255,4096);erase_until=0;
    }
    if (fail) { return false; }
    const bool busy=test_tick<program_until || erase_until;
    if (op==0x9f) { rx[0]=0xef;rx[1]=0x40;rx[2]=0x17;return true; }
    if (op==0x05 || op==0x35) { *rx=op==0x05 ? (uint8_t)(busy|(wel ? 2 : 0)) : 0;return true; }
    if (op==0x06) { assert(!busy);wel=true;return true; }
    assert(addressed && at>=FIVE_LOOKAROUND_BASE &&
           at+length<=FIVE_HISTORY_BASE+FIVE_HISTORY_BYTES);
    assert(!busy);
    if (op==0x03) { memcpy(rx,nor+at-FIVE_LOOKAROUND_BASE,length);return true; }
    assert(wel);wel=false;
    if (op==0x20) { assert(at%4096==0);erase_at=at;erase_until=test_tick+40;++erases;return true; }
    assert(op==0x02 && length && length<=256 && at%256+length<=256);
    for (unsigned i=0;i<length;++i) {
        uint8_t *b=&nor[at-FIVE_LOOKAROUND_BASE+i];assert((*b&tx[i])==tx[i]);*b&=tx[i];
    }
    ++programs;program_until=test_tick+2;return true;
}
static void reboot(void)
{
    program_until=erase_until=0;fail=wel=false;
    FiveHistory_ResetForTest();LookaroundStore_ResetForTest();LookaroundStore_Init();
}
static void empty(void)
{
    memset(nor,255,sizeof nor);test_tick=0;programs=erases=0;reboot();
    assert(LookaroundStore_StatusNow()->flags==LOOKAROUND_READY);
}
static uint32_t upload(float shift)
{
    assert(LookaroundStore_Begin(32));
    const float anchor[]={131,-1,19,116,14};
    uint32_t checksum=2166136261U;
    for (unsigned i=0;i<32;++i) {
        FiveTrajectory_Point point={.at_ms=500*(i+1)};
        memcpy(point.position_deg,anchor,sizeof anchor);point.position_deg[0]+=shift;
        uint8_t bytes[64];FiveTrajectory_EncodePoint(bytes,&point);
        if (!i) {
            bytes[4]=0;bytes[5]=0;bytes[6]=0xc0;bytes[7]=0x7f; /* NaN q, rejected transactionally. */
            assert(!LookaroundStore_Append(0,bytes));
            FiveTrajectory_EncodePoint(bytes,&point);
            assert(!LookaroundStore_Append(1,bytes));
        }
        for (unsigned k=0;k<64;++k) { checksum=(checksum^bytes[k])*16777619U; }
        assert(LookaroundStore_Append(i,bytes));
    }
    assert(!LookaroundStore_Save(checksum^1U));
    assert(LookaroundStore_Save(checksum));
    assert(!LookaroundStore_Begin(1));
    return checksum;
}
static void complete_count(unsigned sequence,unsigned count)
{
    for (unsigned i=0;i<1000 && (LookaroundStore_StatusNow()->flags&LOOKAROUND_SAVING);++i) {
        LookaroundStore_Run(test_tick+=2);
    }
    const LookaroundStore_Status *s=LookaroundStore_StatusNow();
    assert(s->sequence==sequence && s->count==count && s->flags&LOOKAROUND_LOADED &&
           !(s->flags&(LOOKAROUND_SAVING|LOOKAROUND_IO_ERROR)) && !s->errors);
}
static void complete(unsigned sequence)
{
    complete_count(sequence,32);
    for (unsigned i=FIVE_LOOKAROUND_BYTES;i<sizeof nor;++i) { assert(nor[i]==255); }
}
static void persistence(void)
{
    empty();
    assert(!LookaroundStore_Points(NULL) && !LookaroundStore_Begin(33));
    const uint32_t checksum=upload(0);
    assert(W25Q64_TryLock(W25Q64_HISTORY));
    for (unsigned i=0;i<20;++i) { LookaroundStore_Run(test_tick+=2); }
    assert(!programs && !erases);
    W25Q64_Unlock(W25Q64_HISTORY);complete(1);
    assert(LookaroundStore_StatusNow()->checksum==checksum);
    reboot();
    unsigned count=0;const FiveTrajectory_Point *points=LookaroundStore_Points(&count);
    assert(points && count==32 && points[0].position_deg[0]==131 && points[31].at_ms==16000);
    upload(.25f);complete(2);reboot();
    assert(LookaroundStore_StatusNow()->sequence==2 && LookaroundStore_Points(NULL)[0].position_deg[0]==131.25f);
    nor[FIVE_LOOKAROUND_SLOT_BYTES+64+4]^=1;reboot(); /* New body CRC failure selects old commit. */
    assert(LookaroundStore_StatusNow()->sequence==1 && LookaroundStore_Points(NULL)[0].position_deg[0]==131);
    upload(.5f);complete(2); /* Rewrite only the inactive, recognisably owned slot. */
    assert(erases==FIVE_LOOKAROUND_SLOT_BYTES/4096);
}
static void interrupted(void)
{
    empty();upload(0);complete(1);
    upload(.25f);
    LookaroundStore_Run(test_tick+=2); /* Header/body page only, no commit marker. */
    fail=true;LookaroundStore_Run(test_tick+=2);
    assert(LookaroundStore_StatusNow()->flags&LOOKAROUND_IO_ERROR);
    fail=false;reboot();
    assert(LookaroundStore_StatusNow()->sequence==1 && LookaroundStore_Points(NULL)[0].position_deg[0]==131);
    upload(.5f);complete(2);
    /* Power loss at every transaction phase retains a valid old or new commit. */
    for (unsigned cut=0;cut<45;++cut) {
        static uint8_t saved[sizeof nor];memcpy(saved,nor,sizeof nor);
        const uint32_t old=LookaroundStore_StatusNow()->sequence;
        upload(.75f);
        for (unsigned i=0;i<cut;++i) { LookaroundStore_Run(test_tick+=2); }
        reboot();
        assert(LookaroundStore_StatusNow()->flags&LOOKAROUND_LOADED);
        assert(LookaroundStore_StatusNow()->sequence==old ||
               LookaroundStore_StatusNow()->sequence==old+1);
        memcpy(nor,saved,sizeof nor);reboot();
    }
}
static void foreign(void)
{
    empty();nor[0]=0x12;reboot();
    assert(LookaroundStore_StatusNow()->flags&LOOKAROUND_FOREIGN);
    upload(0);complete(1);
    assert(nor[0]==0x12 && !LookaroundStore_Begin(32) && !erases);
    empty();nor[0]=0x12;nor[FIVE_LOOKAROUND_SLOT_BYTES]=0x34;reboot();
    assert(!LookaroundStore_Begin(32) && !programs && !erases);
}
static uint32_t upload_common(void)
{
    static FiveTrajectory_State curve;
    const FiveTrajectory_Program program=g_five_trajectory_common_default;
    const float anchor[]={129.85205f,7.134474f,8.379635f,116.737907f,4.294864f};
    FiveMIT_State measured={0};
    FiveTrajectory_Point point={.at_ms=2};
    memcpy(point.position_deg,anchor,sizeof anchor);
    for (unsigned i=0;i<5;++i) { measured.software_deg[i]=anchor[i]; }
    FiveTrajectory_Cancel(&curve);
    assert(FiveTrajectory_BeginProgram(&curve,2,&program));
    assert(FiveTrajectory_AppendPoint(&curve,&point));point.at_ms=14212;
    assert(FiveTrajectory_AppendPoint(&curve,&point) && FiveTrajectory_PrepareStart(&curve,&measured));
    assert(FiveTrajectory_Start(&curve,0) && LookaroundStore_BeginProgram(32,&program));
    uint32_t checksum=FiveTrajectory_ProgramHash(&program);
    for (unsigned i=0;i<32;++i) {
        point.at_ms=2+(14210*i+15)/31;
        if (i) {
            FiveMIT_Reference r;assert(FiveTrajectory_Sample(&curve,point.at_ms,&r));
            for (unsigned j=0;j<5;++j) {
                point.position_deg[j]=(float)r.position_deg[j];
                point.velocity_rad_s[j]=r.velocity_rad_s[j];
                point.acceleration_rad_s2[j]=r.acceleration_rad_s2[j];
            }
        }
        uint8_t bytes[64];FiveTrajectory_EncodePoint(bytes,&point);
        for (unsigned k=0;k<64;++k) { checksum=(checksum^bytes[k])*16777619U; }
        assert(LookaroundStore_Append(i,bytes));
    }
    assert(LookaroundStore_Save(checksum));FiveTrajectory_Cancel(&curve);return checksum;
}
static void common_persistence(void)
{
    empty();upload(0);complete(1);
    static uint8_t old[sizeof nor];memcpy(old,nor,sizeof nor);
    const uint32_t checksum=upload_common();complete(2);reboot();
    assert(LookaroundStore_StatusNow()->checksum==checksum);
    assert(!memcmp(LookaroundStore_Program(),&g_five_trajectory_common_default,
                   sizeof(FiveTrajectory_Program)));
    /* Flash -> decode -> the actual shared Mode, not a reimplemented mock. */
    static FiveTrajectory_State mode;
    unsigned count;const FiveTrajectory_Point *points=LookaroundStore_Points(&count);
    assert(FiveTrajectory_BeginProgram(&mode,count,LookaroundStore_Program()));
    for (unsigned i=0;i<count;++i) { assert(FiveTrajectory_AppendPoint(&mode,points+i)); }
    FiveMIT_State measured={0};
    for (unsigned i=0;i<5;++i) { measured.software_deg[i]=points[0].position_deg[i]; }
    assert(FiveTrajectory_PrepareStart(&mode,&measured) && FiveTrajectory_Start(&mode,0));
    assert(FiveTrajectory_StatusNow(&mode).checksum==checksum);
    FiveMIT_Reference reference;assert(FiveTrajectory_Sample(&mode,900,&reference));
    assert(reference.velocity_rad_s[0]>.5f);FiveTrajectory_Cancel(&mode);
    nor[FIVE_LOOKAROUND_SLOT_BYTES+64]^=1;reboot(); /* Program CRC damage falls back to old v1. */
    assert(LookaroundStore_StatusNow()->sequence==1 && !LookaroundStore_Program()->kind);
    for (unsigned cut=0;cut<45;++cut) {
        memcpy(nor,old,sizeof nor);reboot();
        upload_common();
        for (unsigned i=0;i<cut;++i) { LookaroundStore_Run(test_tick+=2); }
        reboot();
        const unsigned sequence=LookaroundStore_StatusNow()->sequence;
        assert(sequence==1 || sequence==2);
        assert(LookaroundStore_Program()->kind==(sequence==2 ? 1U : 0U));
    }
}
static void wide_and_legacy(void)
{
    empty();upload(0);complete(1);
    /* Recreate a genuine old 4KiB v1 slot and an independent history marker. */
    const unsigned legacy=FIVE_LOOKAROUND_LEGACY_BASE-FIVE_LOOKAROUND_BASE;
    const unsigned history=FIVE_HISTORY_BASE-FIVE_LOOKAROUND_BASE;
    memcpy(nor+legacy,nor,4096);memset(nor,255,FIVE_LOOKAROUND_BYTES);
    nor[history]=0x5a;
    static uint8_t preserved[FIVE_LOOKAROUND_LEGACY_BYTES+FIVE_HISTORY_BYTES];
    memcpy(preserved,nor+legacy,sizeof preserved);
    reboot();assert(LookaroundStore_StatusNow()->sequence==1 &&
                    LookaroundStore_Points(NULL)[0].position_deg[0]==131);
    const FiveTrajectory_Program optimized={.kind=FIVE_TRAJECTORY_CSV_RESET,.cycles=1};
    assert(!LookaroundStore_BeginProgram(513,&optimized));
    assert(!LookaroundStore_Begin(33));
    for (unsigned round=0;round<3;++round) {
        assert(LookaroundStore_BeginProgram(512,&optimized));
        uint32_t checksum=FiveTrajectory_ProgramHash(&optimized);
        for (unsigned k=0;k<512;++k) {
            FiveTrajectory_Point point={.at_ms=2+k*20,.position_deg={0,-16,-6,0,6}};
            uint8_t bytes[64];FiveTrajectory_EncodePoint(bytes,&point);
            assert(!LookaroundStore_Append(k+1,bytes));
            assert(LookaroundStore_Append(k,bytes));
            for (unsigned i=0;i<64;++i) { checksum=(checksum^bytes[i])*16777619U; }
        }
        assert(LookaroundStore_Save(checksum));complete_count(2+round,512);reboot();
        unsigned count;const FiveTrajectory_Point *points=LookaroundStore_Points(&count);
        assert(count==512 && points[511].at_ms==10222 &&
               LookaroundStore_StatusNow()->checksum==checksum &&
               LookaroundStore_Program()->kind==FIVE_TRAJECTORY_CSV_RESET);
        assert(!memcmp(preserved,nor+legacy,sizeof preserved));
        uint8_t check[224];assert(LookaroundStore_Read(65536,check,sizeof check));
        assert(LookaroundStore_Read(0x80000000U,check,sizeof check));
        assert(!memcmp(check,preserved,sizeof check));
        assert(!LookaroundStore_Read(0x80002000U,check,1));
        assert(!LookaroundStore_Read(FIVE_LOOKAROUND_BYTES-1,check,2));
    }
    assert(erases==16); /* Only the inactive, previously owned 64KiB slot. */
}
int main(void)
{
    persistence();interrupted();foreign();common_persistence();wide_and_legacy();
    puts("PASS: W25Q64 512/32-point CRC/commit/readback/reboot, legacy/history preservation, torn writes");
}
