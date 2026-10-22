/* The checked-in U8g2 subset excludes capture/export and extended kerning.
 * Target section GC discards their unused callers. Some native linkers still
 * resolve those references: abort if a test ever enters an omitted feature. */
#include "u8g2.h"
#include <stdlib.h>

uint8_t u8x8_capture_get_pixel_1(uint16_t x,uint16_t y,uint8_t *p,uint8_t w) {
    (void)x;(void)y;(void)p;(void)w;abort();
}
uint8_t u8x8_capture_get_pixel_2(uint16_t x,uint16_t y,uint8_t *p,uint8_t w) {
    (void)x;(void)y;(void)p;(void)w;abort();
}
void u8x8_capture_write_pbm_pre(uint8_t w,uint8_t h,void (*out)(const char *)) {
    (void)w;(void)h;(void)out;abort();
}
void u8x8_capture_write_xbm_pre(uint8_t w,uint8_t h,void (*out)(const char *)) {
    (void)w;(void)h;(void)out;abort();
}
void u8x8_capture_write_pbm_buffer(uint8_t *b,uint8_t w,uint8_t h,
        uint8_t (*pixel)(uint16_t,uint16_t,uint8_t *,uint8_t),void (*out)(const char *)) {
    (void)b;(void)w;(void)h;(void)pixel;(void)out;abort();
}
void u8x8_capture_write_xbm_buffer(uint8_t *b,uint8_t w,uint8_t h,
        uint8_t (*pixel)(uint16_t,uint16_t,uint8_t *,uint8_t),void (*out)(const char *)) {
    (void)b;(void)w;(void)h;(void)pixel;(void)out;abort();
}
uint8_t u8g2_GetKerning(u8g2_t *g,u8g2_kerning_t *k,uint16_t a,uint16_t b) {
    (void)g;(void)k;(void)a;(void)b;abort();
}
uint8_t u8g2_GetKerningByTable(u8g2_t *g,const uint16_t *k,uint16_t a,uint16_t b) {
    (void)g;(void)k;(void)a;(void)b;abort();
}
