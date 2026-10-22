#include "host_protocol.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct { unsigned calls; bool reject_motion; hp_context_t *ctx; } adapter_t;
static motion_result_t dispatch(void *u, const hp_command_t *c, hp_reply_t *r, bool *pending) {
    adapter_t *a = u; ++a->calls;
    if (c->opcode == HP_STATUS) { r->flags = 0x1234; return MOTION_OK; }
    if (c->opcode == HP_STOP && a->ctx->active_id)
        assert(hp_complete(a->ctx,a->ctx->active_id,MOTION_TIMEOUT,NULL,NULL));
    if (c->opcode == HP_MOVE_JOINT) {
        if (a->reject_motion) return MOTION_NOT_CONFIGURED;
        *pending = true;
    }
    return MOTION_OK;
}
static void crc(uint8_t *f) {
    uint32_t c = hp_crc32(f,56);
    for (unsigned i=0;i<4;++i) f[56+i]=(uint8_t)(c>>(8*i));
}
static hp_reply_t receive(hp_context_t *ctx, adapter_t *a, hp_command_t c) {
    uint8_t f[64]; hp_reply_t r; assert(hp_encode_command(&c,f));
    assert(hp_receive(ctx,f,sizeof f,dispatch,a,&r)); return r;
}
int main(void) {
    assert(hp_crc32((const uint8_t *)"123456789",9)==0xcbf43926U);
    hp_context_t ctx; hp_init(&ctx,0x12345678);
    adapter_t a={0,false,&ctx}; hp_reply_t r;
    hp_command_t status={.opcode=HP_STATUS};
    r=receive(&ctx,&a,status); assert(r.phase==HP_COMPLETE && r.boot_token==0x12345678 && r.flags==0x1234);
    hp_command_t move={.opcode=HP_MOVE_JOINT,.session=10,.id=2,.boot_token=0x12345678,.arg=1,.value={0.25f}};
    r=receive(&ctx,&a,move); assert(r.detail==HP_DETAIL_BAD_SESSION && a.calls==1);
    hp_command_t open={.opcode=HP_OPEN_SESSION,.session=10,.id=1,.boot_token=0x12345678,.arg=0x12345677};
    r=receive(&ctx,&a,open); assert(r.detail==HP_DETAIL_BAD_BOOT_TOKEN);
    open.arg=0x12345678; r=receive(&ctx,&a,open); assert(r.phase==HP_COMPLETE && ctx.session==10);
    unsigned calls=a.calls;
    r=receive(&ctx,&a,open); assert(a.calls==calls && ctx.duplicate_count==1);
    r=receive(&ctx,&a,move); assert(r.phase==HP_ACCEPTED && ctx.active_id==2);
    calls=a.calls;
    r=receive(&ctx,&a,move); assert(r.phase==HP_ACCEPTED && a.calls==calls);
    move.value[0]=0.5f; r=receive(&ctx,&a,move); assert(r.detail==HP_DETAIL_ID_COLLISION && a.calls==calls);
    move.value[0]=0.25f;
    hp_command_t renewal={.opcode=HP_ARM,.session=10,.id=3,.boot_token=0x12345678,.arg=1000};
    r=receive(&ctx,&a,renewal);assert(r.phase==HP_COMPLETE&&ctx.active_id==2&&a.calls==calls+1);
    calls=a.calls;r=receive(&ctx,&a,renewal);assert(a.calls==calls&&ctx.active_id==2);
    for(uint32_t id=4;id<30;++id) {
        hp_command_t other=move; other.id=id;
        r=receive(&ctx,&a,other); assert(r.result==MOTION_BUSY && a.calls==calls);
    }
    r=receive(&ctx,&a,move); assert(r.phase==HP_ACCEPTED); // active record is never evicted
    hp_command_t stop={.opcode=HP_STOP,.session=10,.id=30,.boot_token=0x12345678};
    r=receive(&ctx,&a,stop); assert(r.phase==HP_COMPLETE && ctx.active_id==0);
    r=receive(&ctx,&a,move); assert(r.phase==HP_COMPLETE && r.result==MOTION_TIMEOUT);
    assert(!hp_complete(&ctx,2,MOTION_OK,NULL,NULL)); // cannot turn a failed action into success
    hp_command_t rejected=move; rejected.id=29;
    r=receive(&ctx,&a,rejected); assert(r.result==MOTION_BUSY); // cached BUSY never starts later
    rejected.id=4; r=receive(&ctx,&a,rejected); assert(r.detail==HP_DETAIL_OLD_ID);
    a.reject_motion=true; move.id=31;
    r=receive(&ctx,&a,move); assert(r.result==MOTION_NOT_CONFIGURED && !ctx.active_id);
    a.reject_motion=false;
    r=receive(&ctx,&a,move); assert(r.result==MOTION_NOT_CONFIGURED && !ctx.active_id);
    move.id=32; r=receive(&ctx,&a,move); assert(r.phase==HP_ACCEPTED);
    hp_reply_t telemetry={.flags=7,.detail=99,.value={1,2,3,4,5,6}};
    assert(hp_complete(&ctx,32,MOTION_OK,&telemetry,&r));
    assert(r.phase==HP_COMPLETE && r.flags==7 && r.value[5]==6);
    r=receive(&ctx,&a,move); assert(r.flags==7 && r.phase==HP_COMPLETE);

    uint8_t f[64], saved[64];
    move.id=33; assert(hp_encode_command(&move,f)); memcpy(saved,f,64); calls=a.calls;
    for(unsigned bit=0;bit<512;++bit) {
        memcpy(f,saved,64);f[bit/8]^=(uint8_t)(1U<<(bit%8));
        assert(!hp_receive(&ctx,f,64,dispatch,&a,&r)&&a.calls==calls);
    }
    memcpy(f,saved,64);
    f[2]=1;crc(f);assert(!hp_receive(&ctx,f,64,dispatch,&a,&r));memcpy(f,saved,64);
    for(unsigned byte=24;byte<52;++byte) {
        memcpy(f,saved,64);f[byte]=0xa5;crc(f);
        assert(!hp_receive(&ctx,f,64,dispatch,&a,&r)&&a.calls==calls);
    }
    memcpy(f,saved,64);
    for(size_t n=0;n<64;++n) assert(!hp_receive(&ctx,f,n,dispatch,&a,&r));
    f[20]^=1; assert(!hp_receive(&ctx,f,64,dispatch,&a,&r)); memcpy(f,saved,64);
    f[13]=1; crc(f); assert(!hp_receive(&ctx,f,64,dispatch,&a,&r)); memcpy(f,saved,64);
    f[24]=1; crc(f); assert(!hp_receive(&ctx,f,64,dispatch,&a,&r)); memcpy(f,saved,64);
    f[60]=1; assert(!hp_receive(&ctx,f,64,dispatch,&a,&r)); memcpy(f,saved,64);
    // A well-framed nonfinite command is rejected and consumes its identity.
    f[20]=0; f[21]=0; f[22]=0x80; f[23]=0x7f; crc(f);
    assert(hp_receive(&ctx,f,64,dispatch,&a,&r)); assert(r.result==MOTION_INVALID && a.calls==calls);
    assert(hp_receive(&ctx,saved,64,dispatch,&a,&r)); assert(r.detail==HP_DETAIL_ID_COLLISION);
    move.id=34; move.value[0]=NAN; assert(!hp_encode_command(&move,f));
    move.value[0]=INFINITY; assert(!hp_encode_command(&move,f));
    move.value[0]=0; move.arg=2; assert(!hp_encode_command(&move,f));
    hp_command_t arm={.opcode=HP_ARM,.session=10,.id=34,.boot_token=0x12345678,.arg=60001};
    assert(!hp_encode_command(&arm,f)); arm.arg=0; assert(!hp_encode_command(&arm,f));
    arm.arg=60000; assert(hp_encode_command(&arm,f));
    f[3]=127; crc(f); assert(hp_receive(&ctx,f,64,dispatch,&a,&r)); assert(r.result==MOTION_UNSUPPORTED);
    move.value[0]=0; move.arg=1; move.id=UINT32_MAX-1U;
    r=receive(&ctx,&a,move); assert(r.phase==HP_ACCEPTED);
    calls=a.calls;
    assert(hp_encode_command(&move,f));memset(f+8,0xff,4);crc(f);
    assert(hp_receive(&ctx,f,64,dispatch,&a,&r));
    assert(r.detail==HP_DETAIL_ID_EXHAUSTED&&ctx.high_id==UINT32_MAX-1U&&a.calls==calls);
    stop.id=UINT32_MAX;assert(hp_encode_command(&stop,f));f[12]=4;crc(f);
    assert(hp_receive(&ctx,f,64,dispatch,&a,&r));
    assert(r.detail==HP_DETAIL_ID_EXHAUSTED&&ctx.active_id==UINT32_MAX-1U&&a.calls==calls);
    r=receive(&ctx,&a,stop);assert(r.phase==HP_COMPLETE&&!ctx.active_id&&ctx.high_id==UINT32_MAX);
    calls=a.calls;r=receive(&ctx,&a,stop);assert(r.phase==HP_COMPLETE&&a.calls==calls);
    r=receive(&ctx,&a,move);assert(r.phase==HP_COMPLETE&&r.result==MOTION_TIMEOUT);
    move.id=1; r=receive(&ctx,&a,move); assert(r.phase==HP_REJECTED);
    open.session=11; r=receive(&ctx,&a,open); assert(ctx.session==11 && ctx.high_id==1);
    open.session=10; r=receive(&ctx,&a,open); assert(r.detail==HP_DETAIL_BAD_SESSION);
    open.session=UINT32_MAX;r=receive(&ctx,&a,open);assert(ctx.session==UINT32_MAX&&r.phase==HP_COMPLETE);
    open.session=1;r=receive(&ctx,&a,open);assert(r.detail==HP_DETAIL_BAD_SESSION);
    open.session=10;
    hp_init(&ctx,0x87654321);
    r=receive(&ctx,&a,open); assert(r.detail==HP_DETAIL_BAD_BOOT_TOKEN);
    // A valid new handshake may reuse the old session number after reboot.
    // Old action bytes must still never dispatch or consume the new IDs.
    open.arg=open.boot_token=ctx.boot_token;
    r=receive(&ctx,&a,open);assert(r.phase==HP_COMPLETE&&ctx.session==10);
    const hp_opcode_t delayed[]={HP_MOVE_JOINT,HP_STOP,HP_ARM,HP_RECOVER};
    for(unsigned i=0;i<sizeof delayed/sizeof delayed[0];++i) {
        hp_command_t old={.opcode=delayed[i],.session=10,.id=2+i,.boot_token=0x12345678,
                          .arg=delayed[i]==HP_ARM?1000:0,.value={0.25f}};
        calls=a.calls;r=receive(&ctx,&a,old);
        assert(r.detail==HP_DETAIL_BAD_BOOT_TOKEN&&a.calls==calls&&ctx.high_id==1&&!ctx.active_id);
    }
    move.id=2;move.boot_token=ctx.boot_token;
    r=receive(&ctx,&a,move);assert(r.phase==HP_ACCEPTED);
    calls=a.calls;move.boot_token=0x12345678;r=receive(&ctx,&a,move);
    assert(r.detail==HP_DETAIL_BAD_BOOT_TOKEN&&a.calls==calls&&ctx.active_id==2);
    move.boot_token=ctx.boot_token;r=receive(&ctx,&a,move);assert(r.phase==HP_ACCEPTED&&a.calls==calls);
    hp_init(&ctx,0); open.arg=0;
    r=receive(&ctx,&a,open); assert(r.phase==HP_REJECTED && r.result==MOTION_NOT_CONFIGURED);
    puts("host protocol v2: 512 bit corruptions, canonical framing, boot-bound replay, sessions, active eviction, async/fault lifecycle passed");
    return 0;
}
