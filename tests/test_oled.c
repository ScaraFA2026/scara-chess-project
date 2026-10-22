/* Actual OLED wrapper and bundled U8g2 execution. Only the GPIO/SPI/HAL adapter
 * is simulated here; bytes transmitted are not evidence of a physical display. */
#include "oled.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static GPIO_TypeDef gpio;
static SPI_HandleTypeDef spi;
static OledBank bank;
static uint8_t allowed_mask;
static unsigned calls, selected_count[3], byte_count[3], data_count[3], command_count[3];
static unsigned reset_pulses, delay_calls, max_chunk, fail_at;
static uint32_t fake_tick, successful_call_ms;
static HAL_StatusTypeDef failure;
static uint8_t data_bytes[3][10000], command_bytes[3][2048];
static OledConfig config={.spi=&spi,.cs={{&gpio,1},{&gpio,2},{&gpio,4}},
    .dc={&gpio,8},.reset={&gpio,16},.timeout_ms=1};

static void all_deselected(void) {
    assert((gpio.odr&7U)==7U);
    assert((gpio.odr&96U)==96U); /* Other shared-bus CS lines remain inactive. */
}
void HAL_GPIO_WritePin(GPIO_TypeDef *port,uint16_t pin,GPIO_PinState state) {
    assert(port==&gpio);
    if(state==GPIO_PIN_SET)port->odr|=pin;else port->odr&=~pin;
    unsigned low=(~port->odr)&7U;
    assert((low&(low-1U))==0U); /* Never select two OLEDs at once. */
    assert(!(low&~allowed_mask));
    assert((gpio.odr&96U)==96U);
    for(unsigned i=0;i<3;++i)if(pin==(1U<<i)&&state==GPIO_PIN_RESET)++selected_count[i];
    if(pin==16&&state==GPIO_PIN_RESET)++reset_pulses;
}
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *handle,uint8_t *bytes,uint16_t size,uint32_t timeout) {
    assert(handle==&spi&&bytes&&size&&timeout==config.timeout_ms);
    unsigned low=(~gpio.odr)&7U;
    assert(low&&!(low&(low-1U))&&!(low&~allowed_mask));
    unsigned id=low==1?0:low==2?1:2;
    ++calls;if(size>max_chunk)max_chunk=size;
    if(fail_at&&calls==fail_at)return failure;
    byte_count[id]+=size;
    if(gpio.odr&8U){
        assert(data_count[id]+size<=sizeof(data_bytes[id]));
        memcpy(data_bytes[id]+data_count[id],bytes,size);data_count[id]+=size;
    }else{
        assert(command_count[id]+size<=sizeof(command_bytes[id]));
        memcpy(command_bytes[id]+command_count[id],bytes,size);command_count[id]+=size;
    }
    fake_tick+=successful_call_ms;
    return HAL_OK;
}
void HAL_Delay(uint32_t ms){assert(ms>0);++delay_calls;}
uint32_t HAL_GetTick(void){return fake_tick;}
static void reset_capture(void) {
    calls=max_chunk=reset_pulses=delay_calls=0;
    memset(selected_count,0,sizeof(selected_count));memset(byte_count,0,sizeof(byte_count));
    memset(data_count,0,sizeof(data_count));memset(command_count,0,sizeof(command_count));
    memset(data_bytes,0,sizeof(data_bytes));memset(command_bytes,0,sizeof(command_bytes));
    fail_at=0;failure=HAL_OK;successful_call_ms=0;
}
static void init_mask(uint8_t mask) {
    gpio.odr=UINT32_MAX;allowed_mask=mask;reset_capture();
    assert(oled_init_mask(&bank,&config,mask)==OLED_OK&&bank.ready&&bank.selected_mask==mask);
    assert(reset_pulses==1);all_deselected();
    for(unsigned i=0;i<3;++i){
        if(mask&(1U<<i))assert(selected_count[i]>0&&data_count[i]==8192);
        else assert(selected_count[i]==0&&byte_count[i]==0);
    }
}
int main(void) {
    gpio.odr=UINT32_MAX;allowed_mask=7;reset_capture();
    assert(oled_refresh_all(NULL)==OLED_INVALID_ARGUMENT);
    assert(oled_refresh_all(&bank)==OLED_NOT_READY&&!calls);
    bank.ready=true;
    assert(oled_refresh_all(&bank)==OLED_NOT_READY&&!calls);
    bank.ready=false;
    assert(oled_refresh(&bank,OLED_1)==OLED_NOT_READY);
    assert(oled_init_mask(&bank,&config,0)==OLED_INVALID_ARGUMENT);
    assert(oled_init_mask(&bank,&config,8)==OLED_INVALID_ARGUMENT);
    OledConfig bad=config;bad.cs[2]=bad.cs[0];
    assert(oled_init_mask(&bank,&bad,1)==OLED_INVALID_ARGUMENT&&!calls);
    bad=config;bad.cs[1].pin=3;
    assert(oled_init_mask(&bank,&bad,1)==OLED_INVALID_ARGUMENT&&!calls);

    // Every individual display and every nonempty subset uses only its own CS.
    for(uint8_t mask=1;mask<8;++mask){
        init_mask(mask);reset_capture();
        for(unsigned i=0;i<3;++i){
            OledStatus wanted=(mask&(1U<<i))?OLED_OK:OLED_NOT_READY;
            assert(oled_refresh_row(&bank,(OledId)i,0)==wanted);
        }
        all_deselected();
        for(unsigned i=0;i<3;++i)assert(data_count[i]==((mask&(1U<<i))?1024U:0U));
        reset_capture();assert(oled_refresh_all(&bank)==OLED_OK);all_deselected();
        for(unsigned i=0;i<3;++i)assert(data_count[i]==((mask&(1U<<i))?8192U:0U));
    }
    init_mask(7);reset_capture();
    assert(bank.displays[0].graphics.tile_buf_ptr==bank.displays[0].framebuffer);
    assert(bank.displays[1].graphics.tile_buf_ptr==bank.displays[1].framebuffer);
    assert(bank.displays[2].graphics.tile_buf_ptr==bank.displays[2].framebuffer);
    for(unsigned i=0;i<3;++i)assert(oled_pixel(&bank,(OledId)i,(uint16_t)i,0,true)==OLED_OK);
    for(unsigned i=0;i<3;++i)for(unsigned x=0;x<3;++x){
        bool on=false;assert(oled_read_pixel(&bank,(OledId)i,(uint16_t)x,0,&on)==OLED_OK);
        assert(on==(i==x));
    }
    assert(!calls); // Drawing and reading RAM do not touch SPI.
    for(unsigned i=0;i<3;++i)assert(oled_refresh_row(&bank,(OledId)i,0)==OLED_OK);
    assert(data_bytes[0][0]==0xf0&&data_bytes[1][0]==0x0f&&data_bytes[2][0]==0&&data_bytes[2][1]==0xf0);
    all_deselected();

    // Actual SSD1362 traffic is one 1024-byte expanded payload per tile row.
    reset_capture();assert(oled_refresh_row(&bank,OLED_2,5)==OLED_OK);
    unsigned row_bytes=byte_count[1],row_calls=calls;
    assert(data_count[1]==1024&&command_count[1]==99&&row_bytes==1123&&max_chunk<=32);
    assert(command_bytes[1][0]==0x75&&command_bytes[1][1]==40&&command_bytes[1][2]==47);
    assert(!delay_calls&&selected_count[1]==1);all_deselected();
    reset_capture();assert(oled_refresh(&bank,OLED_2)==OLED_OK);
    assert(byte_count[1]==8*row_bytes&&calls==8*row_calls&&data_count[1]==8192);
    assert(selected_count[1]==8&&!selected_count[0]&&!selected_count[2]&&!delay_calls);
    reset_capture();assert(oled_refresh_row(&bank,OLED_1,8)==OLED_INVALID_ARGUMENT&&!calls);
    assert(oled_buffer_write(&bank,OLED_1,2048,"x",1)==OLED_INVALID_ARGUMENT);
    assert(oled_pixel(&bank,OLED_1,256,0,true)==OLED_INVALID_ARGUMENT&&!calls);

    // Successful but slow HAL calls cannot accumulate one timeout per chunk.
    const uint32_t starts[]={100U,UINT32_MAX-2U};
    for(unsigned i=0;i<2;++i){
        reset_capture();fake_tick=starts[i];successful_call_ms=1;
        assert(oled_refresh_row(&bank,OLED_2,3)==OLED_SPI_TIMEOUT);
        assert(calls==OLED_ROW_BUDGET_MS&&data_count[1]<1024);
        assert((uint32_t)(fake_tick-starts[i])==OLED_ROW_BUDGET_MS);
        assert(bank.displays[1].transfer_budget_ms==0);all_deselected();
        assert(!selected_count[0]&&!selected_count[2]);
        reset_capture();
        assert(oled_refresh_row(&bank,OLED_2,3)==OLED_OK&&data_count[1]==1024);
        assert(calls==row_calls&&bank.displays[1].transfer_budget_ms==0);all_deselected();
    }
    // An already-started HAL call can finish after the deadline; no next call starts.
    reset_capture();fake_tick=100;successful_call_ms=2;
    assert(oled_refresh_row(&bank,OLED_2,0)==OLED_SPI_TIMEOUT&&calls==3);
    assert(fake_tick==106&&bank.displays[1].transfer_budget_ms==0);all_deselected();
    // Full refresh remains the explicit longer operation used while disarmed.
    reset_capture();successful_call_ms=1;
    assert(oled_refresh(&bank,OLED_2)==OLED_OK&&calls==8*row_calls);all_deselected();

    // Error latching prevents any follow-on bytes; cleanup always releases CS.
    const HAL_StatusTypeDef failures[]={HAL_ERROR,HAL_BUSY,HAL_TIMEOUT};
    const OledStatus expected[]={OLED_SPI_ERROR,OLED_SPI_BUSY,OLED_SPI_TIMEOUT};
    for(unsigned i=0;i<3;++i){
        reset_capture();fail_at=5;failure=failures[i];
        assert(oled_refresh_row(&bank,OLED_3,0)==expected[i]&&calls==5);all_deselected();
        assert(!byte_count[0]&&!byte_count[1]);
        reset_capture();assert(oled_refresh_row(&bank,OLED_3,0)==OLED_OK&&data_count[2]==1024);all_deselected();
        reset_capture();fail_at=1;failure=failures[i];
        assert(oled_set_power(&bank,OLED_1,true)==expected[i]&&calls==1);all_deselected();
        reset_capture();fail_at=1;failure=failures[i];
        assert(oled_set_contrast(&bank,OLED_2,127)==expected[i]&&calls==1);all_deselected();
        reset_capture();fail_at=5;failure=failures[i];
        assert(oled_refresh_all(&bank)==expected[i]&&calls==5);all_deselected();
        assert(!selected_count[1]&&!selected_count[2]);
        reset_capture();fail_at=1;failure=failures[i];
        assert(oled_init_mask(&bank,&config,7)==expected[i]&&!bank.ready&&calls==1);all_deselected();
        assert(!selected_count[1]&&!selected_count[2]);
        assert(oled_refresh(&bank,OLED_1)==OLED_NOT_READY&&calls==1);
        reset_capture();assert(oled_init_mask(&bank,&bank.config,7)==OLED_OK&&bank.ready);all_deselected();
    }
    printf("OLED: actual U8g2, seven selections, exclusive CS, independent buffers, error cleanup, row deadline/recovery/wrap; row=%u bytes/%u calls, full=%u bytes passed\n",row_bytes,row_calls,8*row_bytes);
    return 0;
}
