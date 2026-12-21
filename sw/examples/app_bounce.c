/* app_bounce.c — Double-buffered HDMI box animation (160x120 -> 720p) */
#include "libn2ai.h"

#define FB_W 160
#define FB_H 120

static void draw_box(uint32_t *fb, int x0, int y0, int size, uint32_t rgb) {
    for (int y = 0; y < FB_H; y++) {
        for (int x = 0; x < FB_W; x++) {
            int inside = (x >= x0 && x < x0 + size && y >= y0 && y < y0 + size);
            fb[y * FB_W + x] = inside ? rgb : 0x00101820u;
        }
    }
}

int main(void) {
    uint32_t back_addr = sys_vsync_swap();  /* Acquire initial backBuf pointer */
    int x = 10, y = 20, dx = 2, dy = 1;

    for (int frame = 0; frame < 120; frame++) {
        draw_box((uint32_t *)(uintptr_t)back_addr, x, y, 16, 0x000F766Eu);
        back_addr = sys_vsync_swap();       /* Atomic swap only at vsync blank */

        x += dx;
        y += dy;
        if (x <= 0 || x + 16 >= FB_W) dx = -dx;
        if (y <= 0 || y + 16 >= FB_H) dy = -dy;
    }
    return 0;
}
